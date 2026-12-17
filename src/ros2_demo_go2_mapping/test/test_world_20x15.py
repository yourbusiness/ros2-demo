"""20×15 对称厂房的自检：展开 xacro、校验 SDF、检查布局约束、雷达可见性和自动路线。

需要先 source ROS（要用到 xacro 和 gz 两个命令）：
  python3 -m pytest src/ros2_demo_go2_mapping/test/test_world_20x15.py -q
"""
import collections
import itertools
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from ros2_demo_go2_mapping.dock_pose import load_dock_pose

PKG_DIR = Path(__file__).resolve().parents[1]
WORLD = PKG_DIR / 'worlds' / 'factory_20x15.sdf.xacro'
ROUTES = [
    PKG_DIR / 'config' / 'route_factory_20x15.yaml',
    PKG_DIR / 'config' / 'route_factory_20x15_inner.yaml',
]

INTERIOR = (-10.0, -7.5, 10.0, 7.5)    # 内部净范围 x_min, y_min, x_max, y_max
DOCK = load_dock_pose()
SPAWN_POSE = (DOCK['x'], DOCK['y'], DOCK['yaw'])   # 出生点 = 充电点，唯一出处是 config/dock.yaml
ROBOT_TURN_RADIUS = 0.35               # 原地转向扫过的半径：车头在 base_footprint 前方 0.335 m
CHARGER_MODEL = 'charger_dock_east'
SPAWN_TO_CHARGER_M = 0.48              # 充电桩正面到出生点
ASYMMETRIC_MODELS = (CHARGER_MODEL,)   # 厂房主体关于 x=0、y=0 对称；这些是登记在案的例外
ROBOT_CLEARANCE = 0.40                # Go2 机身半对角线约 0.39；净距小于它的格子算走不了
FREE_STEP = 0.1                       # 连通性检查的采样步长
ROUTE_CLEARANCE = 0.45                # 路线上任意一点离最近障碍的距离
LIDAR_Z = 0.44                        # Go2 雷达离地高度（见 urdf/go2_mapping.urdf.xacro）
MAJOR_GAP = 1.15                      # 大件（设备、工位、货架）之间、到外墙的最小净距
SMALL_ITEM_WALL_GAP = 0.30            # 小物品：离墙不超过它算“靠墙”
SMALL_ITEM_MAJOR_GAP = 0.15           # 或者离大件不超过它算“贴着大件”
MAIN_AISLE_EDGE = 1.65                # 主干道净空带的边（到设备正面）
MAX_FILE_LINES = 500

WALL_PREFIXES = ('wall_', 'door_')
MAJOR_PREFIXES = ('machine_', 'rack_', 'desk_', 'chair_')
SMALL_PREFIXES = ('bin_', 'mop_', 'staging_', 'fire_', 'cart_', 'charger_')   # 充电桩按“靠墙小件”检查
EXPECTED_MODELS = {
    'wall_': 6, 'door_': 2, 'rack_': 4, 'machine_': 6, 'desk_': 6, 'chair_': 12,
    'bin_': 6, 'mop_': 4, 'staging_': 4, 'fire_': 4, 'cart_': 4,
    'charger_': 1,
}

Part = collections.namedtuple('Part', 'model link name shape z_min z_max')

# --------------------------------------------------------------------------
# 几何：把 SDF 里的碰撞体 / 外观变成水平面上的矩形或圆
# 形状是 ('rect', cx, cy, hx, hy, yaw) 或 ('circle', cx, cy, r)；mesh、平面是 None
# --------------------------------------------------------------------------
def _floats(text):
    return [float(v) for v in text.split()]


def _pose(element, default='0 0 0 0 0 0'):
    return _floats(element.findtext('pose', default=default))


def _rotate(x, y, yaw):
    return x * math.cos(yaw) - y * math.sin(yaw), x * math.sin(yaw) + y * math.cos(yaw)


def _upright(roll, pitch, what):
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9, f'{what} 带 roll/pitch，这里的检查只支持直立的模型'


def parts(sdf_text, tag):
    """tag 是 'collision' 或 'visual'。"""
    result = []
    for model in ET.fromstring(sdf_text).iter('model'):
        model_name = model.get('name')
        mx, my, mz, mroll, mpitch, myaw = _pose(model)
        _upright(mroll, mpitch, model_name)
        for link in model.findall('link'):
            lx, ly, lz, lroll, lpitch, lyaw = _pose(link)
            _upright(lroll, lpitch, f'{model_name}/{link.get("name")}')
            link_x, link_y = _rotate(lx, ly, myaw)
            for element in link.findall(tag):
                ex, ey, ez, eroll, epitch, eyaw = _pose(element)
                _upright(eroll, epitch, f'{model_name}/{element.get("name")}')
                part_x, part_y = _rotate(ex, ey, myaw + lyaw)
                cx, cy = mx + link_x + part_x, my + link_y + part_y
                z = mz + lz + ez
                box = element.findtext('geometry/box/size')
                radius = element.findtext('geometry/cylinder/radius')
                length = element.findtext('geometry/cylinder/length')
                sphere = element.findtext('geometry/sphere/radius')
                what = f'{model_name}/{element.get("name")}'
                if box is not None:
                    sx, sy, sz = _floats(box)
                    shape = ('rect', cx, cy, sx / 2.0, sy / 2.0, myaw + lyaw + eyaw)
                    result.append(Part(model_name, link.get('name'), element.get('name'),
                                       shape, z - sz / 2.0, z + sz / 2.0))
                elif radius is not None:
                    half = (float(length) if length else 0.0) / 2.0
                    result.append(Part(model_name, link.get('name'), element.get('name'),
                                       ('circle', cx, cy, float(radius)), z - half, z + half))
                elif sphere is not None:
                    r = float(sphere)
                    result.append(Part(model_name, link.get('name'), element.get('name'),
                                       ('circle', cx, cy, r), z - r, z + r))
                # 其它几何（地面平面、mesh）没有水平轮廓，跳过
    return result


def point_clearance(shape, x, y):
    """点到形状的距离；点在形状内部时为负。"""
    if shape[0] == 'circle':
        return math.hypot(x - shape[1], y - shape[2]) - shape[3]
    _, cx, cy, hx, hy, yaw = shape
    u, v = _rotate(x - cx, y - cy, -yaw)
    du, dv = abs(u) - hx, abs(v) - hy
    if du > 0 or dv > 0:          # 在外面：到最近角的距离
        return math.hypot(max(du, 0.0), max(dv, 0.0))
    return max(du, dv)            # 在里面：到最近边的负距离


def outline(shape, step=0.05):
    """形状边界上的一圈点（含四个角）。"""
    if shape[0] == 'circle':
        _, cx, cy, r = shape
        count = max(8, int(2 * math.pi * r / step))
        return [(cx + r * math.cos(2 * math.pi * k / count),
                 cy + r * math.sin(2 * math.pi * k / count)) for k in range(count)]
    _, cx, cy, hx, hy, yaw = shape
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    points = []
    for i in range(4):
        (ax, ay), (bx, by) = corners[i], corners[(i + 1) % 4]
        count = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(count + 1):
            s = k / count
            px, py = _rotate(ax + (bx - ax) * s, ay + (by - ay) * s, yaw)
            points.append((cx + px, cy + py))
    return points


def shape_clearance(a, b):
    """两个形状之间的最小距离（在两者边界上取样后估算；相交时为负）。"""
    both_ways = [min(point_clearance(other, x, y) for x, y in outline(shape))
                 for shape, other in ((a, b), (b, a))]
    return min(both_ways)


def models_starting_with(all_parts, prefix):
    return sorted({part.model for part in all_parts if part.model.startswith(prefix)})


def parts_of(all_parts, prefix):
    return [part for part in all_parts if part.model.startswith(prefix)]


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def route_points(route):
    """按“理想跟踪”把路线折算成一串位姿：从出生点出发，直行段到达目标坐标，转向段原地转。"""
    x, y, yaw = SPAWN_POSE
    points = [(x, y, yaw)]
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
        points.append((x, y, yaw))
    return points


def route_samples(route, step=0.05):
    samples = []
    points = route_points(route)
    for (ax, ay, _), (bx, by, _) in zip(points, points[1:]):
        count = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(count + 1):
            s = k / count
            samples.append((ax + (bx - ax) * s, ay + (by - ay) * s))
    return samples


def _axis_yaw(yaw):
    """把朝向折算到 [0, π)，并且把“差一点到 π”的角（比如写死的 3.14159265）归到 0。"""
    normalized = yaw % math.pi
    if normalized > math.pi - 1e-3:
        normalized = 0.0
    return round(normalized, 3)


def part_key(part, flip_x=False, flip_y=False):
    """用于对称性比较的键：形状、尺寸、高度、位置；flip 表示把这个零件镜像后的键。"""
    if part.shape is None:
        return None
    shape = part.shape
    cx, cy = shape[1], shape[2]
    if flip_x:
        cx = -cx
    if flip_y:
        cy = -cy
    if shape[0] == 'circle':
        form = ('circle', round(shape[3], 4))
    else:
        yaw = shape[5] * (-1 if (flip_x != flip_y) else 1)
        form = ('rect', round(shape[3], 4), round(shape[4], 4), _axis_yaw(yaw))
    return (form, round(part.z_min, 3), round(part.z_max, 3), round(cx, 3), round(cy, 3))


@pytest.fixture(scope='module')
def world():
    proc = subprocess.run(['xacro', str(WORLD), 'headless:=true'],
                          capture_output=True, text=True)
    assert proc.returncode == 0, f'xacro 展开失败:\n{proc.stderr}'
    return proc.stdout


@pytest.fixture(scope='module')
def collisions(world):
    return parts(world, 'collision')


@pytest.fixture(scope='module')
def visuals(world):
    return parts(world, 'visual')


# --------------------------------------------------------------------------
# 文件层面
# --------------------------------------------------------------------------
def test_world_expands_and_is_valid_sdf(world, tmp_path):
    sdf = tmp_path / 'factory_20x15.sdf'
    sdf.write_text(world)
    proc = subprocess.run(['gz', 'sdf', '-k', str(sdf)],
                          capture_output=True, text=True)
    assert proc.returncode == 0, f'gz sdf -k 没有通过:\n{proc.stdout}{proc.stderr}'


def test_world_file_stays_under_500_lines():
    for path in sorted((PKG_DIR / 'worlds').glob('*.xacro')):
        lines = path.read_text(encoding='utf-8').count('\n')
        assert lines <= MAX_FILE_LINES, f'{path.name} 有 {lines} 行，超过 {MAX_FILE_LINES} 行限制'


def test_expected_models_exist(collisions):
    known = set()
    for prefix, expected in EXPECTED_MODELS.items():
        found = models_starting_with(collisions, prefix)
        assert len(found) == expected, f'{prefix}* 应有 {expected} 个，实际 {found}'
        known.update(found)
    # 出现了没登记的障碍物：要么是误加的，要么要补进 EXPECTED_MODELS
    assert {part.model for part in collisions} == known


def test_both_gates_sit_in_the_middle_of_the_side_walls(collisions):
    for name in ('door_east_main_leaf', 'door_west_main_leaf'):
        leaves = [p for p in collisions if p.model == name and p.name == 'leaf']
        assert len(leaves) == 1
        _, cx, cy, hx, hy, _ = leaves[0].shape
        assert abs(cy) < 1e-6, f'{name} 不在墙的正中'
        assert abs(2 * max(hx, hy) - 3.0) < 1e-6, f'{name} 门洞宽不是 3 m'
        assert abs(abs(cx) - 10.17) < 1e-3, f'{name} 没有嵌在东西墙上'


# --------------------------------------------------------------------------
# 对称。厂房主体必须关于两条中线镜像对称；唯一允许不对称的是 ASYMMETRIC_MODELS 里登记的模型
# （充电桩只有一个）。登记的模型必须真的存在，免得这一栏慢慢变成一句空话
# --------------------------------------------------------------------------
def symmetric_parts(parts):
    return [part for part in parts if part.model not in ASYMMETRIC_MODELS]


@pytest.mark.parametrize('tag', ['collision', 'visual'])
def test_registered_asymmetric_models_really_exist(world, tag):
    present = {part.model for part in parts(world, tag)}
    assert set(ASYMMETRIC_MODELS) <= present, f'{ASYMMETRIC_MODELS} 里有模型不在世界里'


@pytest.mark.parametrize('axis', ['x', 'y'])
def test_collisions_are_mirror_symmetric(collisions, axis):
    original = collections.Counter(part_key(p) for p in symmetric_parts(collisions))
    mirrored = collections.Counter(
        part_key(p, flip_x=(axis == 'x'), flip_y=(axis == 'y')) for p in symmetric_parts(collisions))
    assert original == mirrored, (
        f'碰撞体（{ASYMMETRIC_MODELS} 除外）关于 {axis} = 0 不对称：{original - mirrored}')


@pytest.mark.parametrize('axis', ['x', 'y'])
def test_visuals_are_mirror_symmetric(visuals, axis):
    original = collections.Counter(part_key(p) for p in symmetric_parts(visuals))
    mirrored = collections.Counter(
        part_key(p, flip_x=(axis == 'x'), flip_y=(axis == 'y')) for p in symmetric_parts(visuals))
    assert original == mirrored, f'外观（{ASYMMETRIC_MODELS} 除外）关于 {axis} = 0 不对称：{original - mirrored}'


# --------------------------------------------------------------------------
# 布局约束
# --------------------------------------------------------------------------
def test_obstacles_are_inside_the_building(collisions):
    x_min, y_min, x_max, y_max = INTERIOR
    for part in collisions:
        if part.model.startswith('wall_'):
            continue
        if part.model.startswith('door_') and not part.name.startswith('rail'):
            continue  # 门板和过梁嵌在墙里
        for x, y in outline(part.shape):
            assert x_min - 1e-6 <= x <= x_max + 1e-6, f'{part.model}/{part.name} 超出厂房 x 范围'
            assert y_min - 1e-6 <= y <= y_max + 1e-6, f'{part.model}/{part.name} 超出厂房 y 范围'


def test_models_do_not_overlap(collisions):
    worst = (math.inf, None)
    for a, b in itertools.combinations(collisions, 2):
        if a.model == b.model:
            continue
        gap = shape_clearance(a.shape, b.shape)
        if gap < worst[0]:
            worst = (gap, f'{a.model}/{a.name} 与 {b.model}/{b.name}')
    assert worst[0] >= -0.001, f'{worst[1]} 相互穿插 {worst[0]:.3f} m'


def test_major_facilities_leave_enough_passage(collisions):
    groups = collections.defaultdict(list)
    for part in parts_of(collisions, MAJOR_PREFIXES):
        model = part.model
        if model.startswith('chair_'):
            model = 'desk_' + model[len('chair_'):].rsplit('_', 1)[0]   # 椅子算所属工位
        groups[model].append(part)
    assert len(groups) == 16, sorted(groups)
    walls = parts_of(collisions, ('wall_',))

    def gap(parts_a, parts_b):
        return min(shape_clearance(a.shape, b.shape) for a in parts_a for b in parts_b)

    for a, b in itertools.combinations(sorted(groups), 2):
        actual = gap(groups[a], groups[b])
        assert actual >= MAJOR_GAP, f'{a} 和 {b} 之间只有 {actual:.2f} m，要求 ≥ {MAJOR_GAP} m'
    for name, parts in groups.items():
        actual = gap(parts, walls)
        assert actual >= MAJOR_GAP, f'{name} 离外墙只有 {actual:.2f} m，要求 ≥ {MAJOR_GAP} m'


def test_small_items_hug_a_wall_or_a_facility(collisions):
    walls = parts_of(collisions, ('wall_',))
    majors = parts_of(collisions, MAJOR_PREFIXES)
    small_models = sorted({p.model for p in parts_of(collisions, SMALL_PREFIXES)})
    assert len(small_models) == sum(EXPECTED_MODELS[p] for p in SMALL_PREFIXES)
    for model in small_models:
        own = [p for p in collisions if p.model == model]
        to_wall = min(shape_clearance(a.shape, b.shape) for a in own for b in walls)
        to_major = min(shape_clearance(a.shape, b.shape) for a in own for b in majors)
        assert (to_wall <= SMALL_ITEM_WALL_GAP or to_major <= SMALL_ITEM_MAJOR_GAP), (
            f'{model} 既不靠墙（{to_wall:.2f} m）也不贴着设备 / 桌椅 / 货架（{to_major:.2f} m）')


def test_small_items_stay_out_of_the_main_aisle(collisions):
    for part in parts_of(collisions, SMALL_PREFIXES):
        if part.shape[0] == 'circle':
            near_edge = abs(part.shape[2]) - part.shape[3]
        else:
            near_edge = abs(part.shape[2]) - part.shape[4]
        assert near_edge >= MAIN_AISLE_EDGE, f'{part.model} 侵入了主干道净空带'


def _outline_radius(shape):
    """形状中心到轮廓最远处的水平距离，用来圈出它可能影响的格子范围。"""
    return shape[3] if shape[0] == 'circle' else math.hypot(shape[3], shape[4])


def test_free_space_is_connected(collisions):
    """从出生点出发，所有净距 ≥ ROBOT_CLEARANCE 的格子必须连成一片：不能有机器人到不了的死角。"""
    x_min, y_min, x_max, y_max = INTERIOR
    nx = int(round((x_max - x_min) / FREE_STEP)) + 1
    ny = int(round((y_max - y_min) / FREE_STEP)) + 1

    def coordinates(index):
        return x_min + index[0] * FREE_STEP, y_min + index[1] * FREE_STEP

    # 先把每个障碍物周围净距不足的格子涂掉（只看障碍物附近，不用全图逐格判断）
    blocked = set()
    for part in collisions:
        cx, cy = part.shape[1], part.shape[2]
        radius = _outline_radius(part.shape) + ROBOT_CLEARANCE
        i0 = max(0, int(math.floor((cx - radius - x_min) / FREE_STEP)))
        i1 = min(nx - 1, int(math.ceil((cx + radius - x_min) / FREE_STEP)))
        j0 = max(0, int(math.floor((cy - radius - y_min) / FREE_STEP)))
        j1 = min(ny - 1, int(math.ceil((cy + radius - y_min) / FREE_STEP)))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                index = (i, j)
                if index not in blocked and point_clearance(part.shape, *coordinates(index)) < ROBOT_CLEARANCE:
                    blocked.add(index)

    start = (int(round((SPAWN_POSE[0] - x_min) / FREE_STEP)), int(round((SPAWN_POSE[1] - y_min) / FREE_STEP)))
    assert start not in blocked, '出生点周围 0.4 m 内有障碍'

    # 从出生点做一次洪泛填充
    seen = {start}
    queue = [start]
    while queue:
        i, j = queue.pop()
        for neighbor in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if (0 <= neighbor[0] < nx and 0 <= neighbor[1] < ny
                    and neighbor not in blocked and neighbor not in seen):
                seen.add(neighbor)
                queue.append(neighbor)

    isolated = {(i, j) for i in range(nx) for j in range(ny)} - blocked - seen
    assert not isolated, (
        f'有 {len(isolated)} 个自由格从出生点不可达，'
        f'例如 {[coordinates(p) for p in sorted(isolated)[:4]]}')


# --------------------------------------------------------------------------
# 雷达可见性
# --------------------------------------------------------------------------
def spans_lidar_height(part):
    return part.z_min <= LIDAR_Z <= part.z_max


def _contains(shape, x, y):
    return point_clearance(shape, x, y) <= 1e-6


def test_every_obstacle_model_is_visible_to_the_lidar(collisions):
    models = {p.model for p in collisions} - {m for m in {p.model for p in collisions} if m.startswith('wall_')}
    for model in sorted(models):
        assert any(spans_lidar_height(p) for p in collisions if p.model == model), (
            f'{model} 没有任何碰撞体穿过雷达高度 {LIDAR_Z} m，地图上看不到它')


def test_lidar_visible_collisions_have_matching_visuals(collisions, visuals):
    """雷达是 gpu_lidar，看到的是外观不是碰撞体：每个穿过雷达高度的碰撞体，雷达高度上要有外观盖住它的中心。"""
    for part in collisions:
        if not spans_lidar_height(part):
            continue
        shape = part.shape
        center = (shape[1], shape[2])
        covered = any(v.model == part.model and spans_lidar_height(v) and _contains(v.shape, *center)
                      for v in visuals)
        assert covered, f'{part.model}/{part.name} 在雷达高度上没有外观，雷达看不到它'


# --------------------------------------------------------------------------
# 自动路线
# --------------------------------------------------------------------------
@pytest.mark.parametrize('route_file', ROUTES, ids=[p.name for p in ROUTES])
def test_route_corridor_is_clear(collisions, route_file):
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    worst = (math.inf, None, None)
    for x, y in route_samples(route):
        for part in collisions:
            gap = point_clearance(part.shape, x, y)
            if gap < worst[0]:
                worst = (gap, part.model, (round(x, 2), round(y, 2)))
    assert worst[0] >= ROUTE_CLEARANCE, (
        f'路线离 {worst[1]} 最近只有 {worst[0]:.2f} m（在 {worst[2]}），要求 ≥ {ROUTE_CLEARANCE} m')


@pytest.mark.parametrize('route_file', ROUTES, ids=[p.name for p in ROUTES])
def test_route_starts_and_ends_at_the_spawn_pose(route_file):
    """两条路线都从充电点出发，最后停回充电点：位置和朝向（车头朝充电桩）都要和出生时一致。"""
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    points = route_points(route)
    assert points[0] == SPAWN_POSE
    assert points[-1] == pytest.approx(SPAWN_POSE, abs=1e-3)


@pytest.mark.parametrize('route_file', ROUTES, ids=[p.name for p in ROUTES])
def test_route_waits_long_enough_for_its_longest_leg(route_file):
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    points = route_points(route)
    longest = max(math.hypot(bx - ax, by - ay)
                  for (ax, ay, _), (bx, by, _) in zip(points, points[1:]))
    needed = longest / float(route['linear_speed'])
    assert float(route['segment_timeout']) >= 2.0 * needed, (
        f'最长一段 {longest:.1f} m 要走 {needed:.0f} s，segment_timeout 至少要 {2 * needed:.0f} s')
