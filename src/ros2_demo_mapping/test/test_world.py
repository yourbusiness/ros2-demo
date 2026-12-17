"""世界自检：展开 xacro、校验 SDF、检查布局约束和自动路线的行驶走廊。

需要先 source ROS（要用到 xacro 和 gz 两个命令）：
  python3 -m pytest src/ros2_demo_mapping/test/test_world.py -q
"""
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG_DIR = Path(__file__).resolve().parents[1]
WORLD = PKG_DIR / 'worlds' / 'factory_60x30.sdf.xacro'
ROUTES = [
    PKG_DIR / 'config' / 'route_factory_60x30.yaml',
    PKG_DIR / 'config' / 'route_factory_60x30_racks.yaml',
]

BUILDING = (-2.2, -2.2, 13.2, 8.2)      # 外墙外沿 x_min, y_min, x_max, y_max
MAIN_AISLE = (-1.0, 1.0)                # 主通道的 y 范围
FREE_CLEARANCE = 0.3                    # 机器人半径 + 余量；小于这个值的格子视为不可通行
FREE_STEP = 0.1                         # 连通性检查的采样步长
SPAWN = (0.0, 0.0)
SPAWN_CLEARANCE = 0.5
ROUTE_CLEARANCE = 0.5                   # 路线上任意一点离最近障碍的距离
CLUTTER_GAP = 0.05                      # 杂物与其它物体之间至少留的缝
SAMPLE_STEP = 0.1


# --------------------------------------------------------------------------
# 几何：把展开后的 SDF 里每个碰撞体变成水平面上的矩形或圆
# --------------------------------------------------------------------------
def _floats(text):
    return [float(v) for v in text.split()]


def _pose(element, default='0 0 0 0 0 0'):
    return _floats(element.findtext('pose', default=default))


def _rotate(x, y, yaw):
    return x * math.cos(yaw) - y * math.sin(yaw), x * math.sin(yaw) + y * math.cos(yaw)


def footprints(sdf_text):
    """返回 [(模型名, 形状)]。形状是 ('rect', cx, cy, hx, hy, yaw) 或 ('circle', cx, cy, r)。"""
    result = []
    for model in ET.fromstring(sdf_text).iter('model'):
        name = model.get('name')
        mx, my, _, mroll, mpitch, myaw = _pose(model)
        assert abs(mroll) < 1e-9 and abs(mpitch) < 1e-9, f'{name}: 模型带 roll/pitch'
        for link in model.findall('link'):
            lx, ly, _, lroll, lpitch, lyaw = _pose(link)
            assert abs(lroll) < 1e-9 and abs(lpitch) < 1e-9, f'{name}: link 带 roll/pitch'
            link_x, link_y = _rotate(lx, ly, myaw)
            for collision in link.findall('collision'):
                croll, cpitch = _pose(collision)[3:5]
                assert abs(croll) < 1e-9 and abs(cpitch) < 1e-9, f'{name}: 碰撞体带 roll/pitch'
                cx, cy, _, _, _, cyaw = _pose(collision)
                part_x, part_y = _rotate(cx, cy, myaw + lyaw)
                px, py = mx + link_x + part_x, my + link_y + part_y
                size = collision.findtext('geometry/box/size')
                radius = collision.findtext('geometry/cylinder/radius')
                if size is not None:
                    sx, sy, _ = _floats(size)
                    result.append((name, ('rect', px, py, sx / 2.0, sy / 2.0,
                                           myaw + lyaw + cyaw)))
                elif radius is not None:
                    result.append((name, ('circle', px, py, float(radius))))
    return result


def point_clearance(shape, x, y):
    """点到形状的距离；点在形状内部时为 0。"""
    if shape[0] == 'circle':
        return math.hypot(x - shape[1], y - shape[2]) - shape[3]
    _, cx, cy, hx, hy, yaw = shape
    u, v = _rotate(x - cx, y - cy, -yaw)
    return math.hypot(max(abs(u) - hx, 0.0), max(abs(v) - hy, 0.0))


def shape_clearance(shape_a, shape_b):
    """两个形状之间的最小距离（在边界上取样后估算）。"""
    if shape_a[0] == 'circle':
        cx, cy, r = shape_a[1:]
        samples = [(cx + r * math.cos(k * math.pi / 16),
                    cy + r * math.sin(k * math.pi / 16)) for k in range(32)]
    else:
        _, cx, cy, hx, hy, yaw = shape_a
        corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        samples = []
        for i in range(4):
            (ax, ay), (bx, by) = corners[i], corners[(i + 1) % 4]
            count = max(2, int(math.hypot(bx - ax, by - ay) / SAMPLE_STEP))
            for k in range(count + 1):
                s = k / count
                u, v = _rotate(ax + (bx - ax) * s, ay + (by - ay) * s, yaw)
                samples.append((cx + u, cy + v))
    return min(point_clearance(shape_b, x, y) for x, y in samples)


def shape_center(shape):
    return shape[1], shape[2]


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def route_points(route):
    """按“理想跟踪”把路线折算成一串点：直行段到达目标坐标，转向段原地转。"""
    x = y = yaw = 0.0
    points = [(x, y)]
    for index, seg in enumerate(route['segments'], start=1):
        if seg['type'] == 'turn':
            yaw = float(seg['target'])
        else:
            heading = float(seg.get('heading', 0.0))
            assert abs(normalize(heading - yaw)) < 0.1, f'第 {index} 段 heading 与朝向不一致'
            if seg['type'] == 'drive_x':
                x = float(seg['target'])
            else:
                y = float(seg['target'])
        points.append((x, y))
    return points


def route_samples(route):
    samples = []
    points = route_points(route)
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        count = max(1, int(math.hypot(bx - ax, by - ay) / SAMPLE_STEP))
        for k in range(count + 1):
            s = k / count
            samples.append((ax + (bx - ax) * s, ay + (by - ay) * s))
    return samples


@pytest.fixture(scope='module')
def world():
    proc = subprocess.run(['xacro', str(WORLD), 'headless:=true'],
                          capture_output=True, text=True)
    assert proc.returncode == 0, f'xacro 展开失败:\n{proc.stderr}'
    return proc.stdout


@pytest.fixture(scope='module')
def shapes(world):
    return footprints(world)


def models_starting_with(shapes, prefix):
    return sorted({name for name, _ in shapes if name.startswith(prefix)})


# --------------------------------------------------------------------------
# 文件层面
# --------------------------------------------------------------------------
def test_world_expands_and_is_valid_sdf(world, tmp_path):
    sdf = tmp_path / 'factory_60x30.sdf'
    sdf.write_text(world)
    proc = subprocess.run(['gz', 'sdf', '-k', str(sdf)],
                          capture_output=True, text=True)
    assert proc.returncode == 0, f'gz sdf -k 没有通过:\n{proc.stdout}{proc.stderr}'


def test_world_file_stays_under_500_lines():
    for path in sorted((PKG_DIR / 'worlds').glob('*.xacro')):
        lines = path.read_text(encoding='utf-8').count('\n')
        assert lines <= 500, f'{path.name} 有 {lines} 行，超过 500 行限制'


def test_expected_models_exist(shapes):
    assert len(models_starting_with(shapes, 'pillar_')) == 0
    assert len(models_starting_with(shapes, 'rack_')) == 0
    assert len([n for n in models_starting_with(shapes, 'door_') if n.endswith('_leaf')]) == 3
    assert len(models_starting_with(shapes, 'clutter_')) == 3
    for prefix, expected in [('machine_', 5), ('cnc_', 0), ('bin_', 4),
                             ('desk_', 3), ('chair_', 3), ('cabinet_', 0)]:
        assert len(models_starting_with(shapes, prefix)) == expected, prefix


# --------------------------------------------------------------------------
# 布局约束
# --------------------------------------------------------------------------
def test_every_obstacle_is_inside_the_building(shapes):
    x_min, y_min, x_max, y_max = BUILDING
    for name, shape in shapes:
        cx, cy = shape_center(shape)
        assert x_min - 0.01 <= cx <= x_max + 0.01, f'{name} 超出厂房 x 范围'
        assert y_min - 0.01 <= cy <= y_max + 0.01, f'{name} 超出厂房 y 范围'


def test_spawn_area_is_clear(shapes):
    for name, shape in shapes:
        assert point_clearance(shape, *SPAWN) >= SPAWN_CLEARANCE, \
            f'出生点 {SPAWN_CLEARANCE} m 内有障碍: {name}'


def test_free_space_is_connected(shapes):
    """从出生点出发，所有可通行格子必须连成一片，防止出现机器人到不了的死角。"""
    x_min, y_min, x_max, y_max = BUILDING
    xs = []
    x = x_min + 0.1
    while x <= x_max - 0.1 + 1e-9:
        xs.append(round(x, 3))
        x += FREE_STEP
    ys = []
    y = y_min + 0.1
    while y <= y_max - 0.1 + 1e-9:
        ys.append(round(y, 3))
        y += FREE_STEP

    free = set()
    for x in xs:
        for y in ys:
            if all(point_clearance(shape, x, y) >= FREE_CLEARANCE
                   for _, shape in shapes):
                free.add((x, y))

    start = min(free, key=lambda p: math.hypot(p[0] - SPAWN[0], p[1] - SPAWN[1]))
    assert math.hypot(start[0] - SPAWN[0], start[1] - SPAWN[1]) < FREE_STEP

    seen = {start}
    queue = [start]
    while queue:
        x, y = queue.pop()
        for dx, dy in ((FREE_STEP, 0), (-FREE_STEP, 0),
                       (0, FREE_STEP), (0, -FREE_STEP)):
            nxt = (round(x + dx, 3), round(y + dy, 3))
            if nxt in free and nxt not in seen:
                seen.add(nxt)
                queue.append(nxt)

    unreachable = sorted(free - seen)
    assert not unreachable, (
        f'有 {len(unreachable)} 个自由格从出生点不可达，例如 {unreachable[:5]}')


def test_clutter_is_on_the_main_aisle(shapes):
    clutter = [(name, shape) for name, shape in shapes if name.startswith('clutter_')]
    assert clutter, '世界里没有杂物'
    for name, shape in clutter:
        _, cy = shape_center(shape)
        assert MAIN_AISLE[0] <= cy <= MAIN_AISLE[1], f'{name} 不在主通道上'


def test_clutter_does_not_touch_anything(shapes):
    clutter = [(name, shape) for name, shape in shapes if name.startswith('clutter_')]
    others = [(name, shape) for name, shape in shapes if not name.startswith('clutter_')]
    for name, shape in clutter:
        for other_name, other in others + clutter:
            if other_name == name:
                continue
            gap = shape_clearance(shape, other)
            assert gap >= CLUTTER_GAP, f'{name} 与 {other_name} 只隔 {gap:.2f} m'


# --------------------------------------------------------------------------
# 自动路线
# --------------------------------------------------------------------------
@pytest.mark.parametrize('route_file', ROUTES, ids=[p.name for p in ROUTES])
def test_route_corridor_is_clear(shapes, route_file):
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    worst = (math.inf, None, None)
    for x, y in route_samples(route):
        for name, shape in shapes:
            gap = point_clearance(shape, x, y)
            if gap < worst[0]:
                worst = (gap, name, (x, y))
    assert worst[0] >= ROUTE_CLEARANCE, \
        f'路线离 {worst[1]} 最近只有 {worst[0]:.2f} m（在 {worst[2]}），要求 {ROUTE_CLEARANCE} m'


@pytest.mark.parametrize('route_file', ROUTES, ids=[p.name for p in ROUTES])
def test_route_starts_and_ends_at_spawn(route_file):
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    points = route_points(route)
    assert points[0] == SPAWN
    assert math.hypot(*points[-1]) < 1e-6
