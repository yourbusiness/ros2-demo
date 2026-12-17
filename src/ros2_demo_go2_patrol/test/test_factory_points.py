"""Go2 厂房巡检的点序、充电点，以及用正式地图做的静态校验。

点序和充电点的检查不需要地图。需要正式地图的那一条在建图并转正之后才有意义：没有地图时跳过并说明原因，
所以“刚还原、还没重新建图”的时期自测仍然能跑到提示先建图的那一步。
"""

from collections import Counter
import importlib.util
import math
import os
from pathlib import Path

import pytest
import yaml

from ros2_demo_go2_mapping.dock_pose import load_dock_pose
from ros2_demo_go2_patrol.patrol_config import load_patrol_config

REPO_ROOT = Path(__file__).resolve().parents[3]
PKG_ROOT = Path(__file__).resolve().parents[1]
GO2_CONFIG = PKG_ROOT / 'config' / 'go2_factory_20x15.yaml'
# 正式地图默认是建图包里已转正的那一张。和巡检脚本用同一个环境变量 GO2_PATROL_MAP，
# 可以在转正之前先拿一张候选图检查。
MAP_YAML = Path(os.environ.get(
    'GO2_PATROL_MAP',
    str(REPO_ROOT / 'src' / 'ros2_demo_go2_mapping' / 'maps' / 'factory_20x15.yaml')))

SEARCH_RADIUS_M = 2.0
INSPECTION_MIN_CLEARANCE_M = 0.85
# 充电点贴墙：到充电桩正面 0.48 m、到门轨转角 0.50 m、到东墙 0.60 m。地图一格是 5 cm，再留一格多的余量
CHARGER_MIN_CLEARANCE_M = 0.40
EXPECTED_FREE_PIXEL = 254
needs_map = pytest.mark.skipif(
    not MAP_YAML.exists(),
    reason=f'还没有正式地图（{MAP_YAML}）：先按 docs/mapping/mapping.md 建图并转正')

_spec = importlib.util.spec_from_file_location(
    'map_check', REPO_ROOT / 'tools' / 'map_check.py')
map_check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(map_check)


def _load_map():
    meta = yaml.safe_load(MAP_YAML.read_text(encoding='utf-8'))
    resolution = float(meta['resolution'])
    origin_x = float(meta['origin'][0])
    origin_y = float(meta['origin'][1])
    pgm_path = MAP_YAML.parent / meta['image']
    width, height, _maxval, pixels = map_check.read_pgm(pgm_path)
    return width, height, resolution, origin_x, origin_y, pixels


def _world_to_pixel(
        x: float,
        y: float,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float) -> tuple[int, int]:
    mx = math.floor((x - origin_x) / resolution)
    my = height - 1 - math.floor((y - origin_y) / resolution)
    return mx, my


def _nearest_occupied_distance_m(
        mx: int,
        my: int,
        width: int,
        height: int,
        resolution: float,
        pixels: bytes,
        search_radius_m: float = SEARCH_RADIUS_M) -> float | None:
    radius_px = math.ceil(search_radius_m / resolution)
    best_sq: int | None = None
    for yy in range(max(0, my - radius_px), min(height, my + radius_px + 1)):
        row = yy * width
        dy = yy - my
        dy_sq = dy * dy
        for xx in range(
                max(0, mx - radius_px), min(width, mx + radius_px + 1)):
            if pixels[row + xx] < map_check.OCCUPIED_MAX:
                dx = xx - mx
                dist_sq = dx * dx + dy_sq
                if best_sq is None or dist_sq < best_sq:
                    best_sq = dist_sq
    if best_sq is None:
        return None
    return math.sqrt(best_sq) * resolution


def test_factory_config_has_six_devices_with_two_points_each():
    config = load_patrol_config(GO2_CONFIG)

    assert len(config.waypoints) == 12
    assert config.charging_point is not None
    counts = Counter(w.device for w in config.waypoints)
    assert '' not in counts
    assert len(counts) == 6
    assert all(count == 2 for count in counts.values())


def test_waypoints_form_one_loop_out_of_the_charger():
    """去程沿南侧车道一路向西看北侧 3 台设备，到西端掉头，回程沿北侧车道一路向东看南侧 3 台设备。

    一趟去、一趟回，不在主干道上来回折返。充电点在主干道东口旁边，所以这样走从它出发、最后回到它。
    """
    config = load_patrol_config(GO2_CONFIG)
    outbound, inbound = config.waypoints[:6], config.waypoints[6:]

    assert [w.device for w in outbound] == ['machine_ne'] * 2 + ['machine_nc'] * 2 + ['machine_nw'] * 2
    assert [w.device for w in inbound] == ['machine_sw'] * 2 + ['machine_sc'] * 2 + ['machine_se'] * 2
    assert all(w.y < 0 < math.sin(w.yaw) for w in outbound), '去程应在南侧车道（y < 0）、朝北拍'
    assert all(w.y > 0 > math.sin(w.yaw) for w in inbound), '回程应在北侧车道（y > 0）、朝南拍'
    assert all(a.x > b.x for a, b in zip(outbound, outbound[1:])), '去程应一路向西（x 递减）'
    assert all(a.x < b.x for a, b in zip(inbound, inbound[1:])), '回程应一路向东（x 递增）'
    west_end = min(w.x for w in config.waypoints)
    assert outbound[-1].x == min(w.x for w in outbound), '去程应在最西端结束'
    assert inbound[0].x == min(w.x for w in inbound), '回程应从最西端附近开始'
    assert abs(outbound[-1].x - west_end) < 1.0 and abs(inbound[0].x - west_end) < 1.0


def test_each_device_gets_two_distinct_randomized_reachable_points():
    """每台设备左右各一个点，且 6 台设备的相对点位模式互不相同（不是复制同一对偏移）。"""
    config = load_patrol_config(GO2_CONFIG)
    centers = {
        'machine_ne': 5.0, 'machine_nc': 0.0, 'machine_nw': -5.0,
        'machine_sw': -5.0, 'machine_sc': 0.0, 'machine_se': 5.0,
    }
    by_device = {}
    for waypoint in config.waypoints:
        by_device.setdefault(waypoint.device, []).append(waypoint)
    assert set(by_device) == set(centers)
    patterns = set()
    for device, points in by_device.items():
        assert len(points) == 2, device
        center_x = centers[device]
        offsets = [round(point.x - center_x, 2) for point in points]
        assert any(offset < 0 for offset in offsets), f'{device} 缺少左侧点：{offsets}'
        assert any(offset > 0 for offset in offsets), f'{device} 缺少右侧点：{offsets}'
        assert offsets[0] != offsets[1], f'{device} 两个点重复：{offsets}'
        pattern = tuple(sorted(
            (round(point.x - center_x, 2), round(abs(point.y), 2)) for point in points))
        assert pattern not in patterns, f'{device} 和其他设备用了完全一样的相对点位：{pattern}'
        patterns.add(pattern)
        for point in points:
            assert -0.5 < point.y < 0.5, f'{point.name} 不在主干道可通行带内：y={point.y}'


def test_charging_point_is_the_spawn_pose():
    """出生点就是充电点：巡检从它出发，结束后回到它。所有巡检点都在它西边，去回都顺路。"""
    config = load_patrol_config(GO2_CONFIG)
    dock = load_dock_pose()

    assert config.charging_point is not None
    assert (config.charging_point.x, config.charging_point.y, config.charging_point.yaw) == (
        dock['x'], dock['y'], dock['yaw'])
    assert all(w.x < dock['x'] for w in config.waypoints)


def test_midrun_low_battery_triggers_after_the_fourth_point():
    """模拟电量不足放在去程第 4 个点 machine_nc_left 之后，后面还有 8 个点可以继续巡检。"""
    config = load_patrol_config(GO2_CONFIG)

    assert config.low_battery is not None
    assert config.low_battery.after_waypoint == 'machine_nc_left'
    assert config.low_battery.battery_percent == 15.0
    assert config.low_battery.threshold_percent == 20.0
    names = [w.name for w in config.waypoints]
    assert names.index(config.low_battery.after_waypoint) == 3
    assert len(names) - names.index(config.low_battery.after_waypoint) - 1 == 8


@needs_map
def test_factory_points_are_free_with_required_clearance():
    config = load_patrol_config(GO2_CONFIG)
    assert config.charging_point is not None

    width, height, resolution, origin_x, origin_y, pixels = _load_map()

    checks = [
        *((wp, INSPECTION_MIN_CLEARANCE_M) for wp in config.waypoints),
        (config.charging_point, CHARGER_MIN_CLEARANCE_M),
    ]
    for point, min_clearance_m in checks:
        mx, my = _world_to_pixel(
            point.x, point.y, height, resolution, origin_x, origin_y)
        assert 0 <= mx < width and 0 <= my < height, (
            f'{point.name} ({point.x}, {point.y}) 超出地图范围 ({mx}, {my})'
        )
        pixel_val = pixels[my * width + mx]
        assert pixel_val >= map_check.FREE_MIN, (
            f'{point.name} 像素值 {pixel_val} < {map_check.FREE_MIN}'
        )
        assert pixel_val == EXPECTED_FREE_PIXEL, (
            f'{point.name} 像素值 {pixel_val} != {EXPECTED_FREE_PIXEL}'
        )
        clearance_m = _nearest_occupied_distance_m(
            mx, my, width, height, resolution, pixels)
        assert clearance_m is not None, (
            f'{point.name} 在 {SEARCH_RADIUS_M:.2f} m 内未找到任何障碍像素'
        )
        assert clearance_m >= min_clearance_m, (
            f'{point.name} 距最近障碍 {clearance_m:.2f} m < '
            f'{min_clearance_m:.2f} m'
        )
