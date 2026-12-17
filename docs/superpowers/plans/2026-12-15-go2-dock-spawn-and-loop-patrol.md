# Go2 出生点改到充电桩、巡检绕一圈、SLAM 重影修复 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 Go2 的出生点改到东门北侧墙边的充电桩前并作为充电点，建图路线和巡检点序都改成从充电点出发绕一圈回来，
修掉建图重影的 SLAM 参数，并移走旧地图，让用户能从头再走一遍建图和巡检。

**Architecture:** 出生点位姿只有 `config/dock.yaml` 一个出处，launch、路线测试、巡检点测试都读它；世界里加一个贴墙的充电桩模型。
巡检客户端代码不改，只换点序和充电点。SLAM 改两个已用离线回放验证过的参数。

**Tech Stack:** ROS 2 Jazzy、Gazebo Harmonic（SDF xacro）、slam_toolbox、Nav2、bash 3.2、pytest。

设计稿：`docs/superpowers/specs/2026-12-15-go2-dock-spawn-and-loop-patrol-design.md`

约定：

- 两个包都没有进 git，本计划不提交；测试全部通过后由用户决定。
- 跑测试前在仓库根目录 `source src/ros2_demo_go2_mapping/config/runtime.env`。
  用和用户不同的 domain：`ROS_DOMAIN_ID_OVERRIDE=91`（用户平时用 75）。
- 一次只改一个任务，每个任务结束时相关测试必须全绿再进下一个。

---

### Task 1: SLAM 参数与回归测试

**Files:**
- Modify: `src/ros2_demo_go2_mapping/config/slam_params.yaml`
- Modify: `src/ros2_demo_go2_mapping/test/test_go2_model.py`（末尾加一个用例）

- [x] **Step 1: 写失败的测试**

在 `test_go2_model.py` 末尾加：

```python
def test_slam_params_keep_the_settings_that_avoid_ghosting():
    """2026-12-15：默认参数下外圈走完朝向会漂 2.4°，回到起点时没有被修正，地图出现重影。
    这两项是把那次建图的 bag 离线回放、每次只改一项验证出来的，不要顺手改回上游默认值。"""
    params = yaml.safe_load(SLAM.read_text(encoding='utf-8'))['slam_toolbox']['ros__parameters']
    assert params['correlation_search_space_smear_deviation'] == 0.02, '匹配核太宽（默认 0.1）会让位姿一圈漂 2°'
    assert params['coarse_angle_resolution'] == 0.0087, '角度搜索 2° 一档太粗，回到起点时的修正不触发'
```

- [x] **Step 2: 确认它失败**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_go2_model.py -q -k ghosting`
Expected: FAIL，断言信息里出现 0.1

- [x] **Step 3: 改参数**

`slam_params.yaml` 里两项改成 `0.02` 和 `0.0087`，各加一行原因注释；文件头“值和上游默认文件一致，只改了…两项”
改成列出现在和上游不同的四项。

- [x] **Step 4: 确认通过**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_go2_model.py -q`
Expected: 全部通过

---

### Task 2: 出生点位姿的唯一出处

**Files:**
- Create: `src/ros2_demo_go2_mapping/config/dock.yaml`
- Create: `src/ros2_demo_go2_mapping/ros2_demo_go2_mapping/dock_pose.py`
- Test: `src/ros2_demo_go2_mapping/test/test_dock_pose.py`

- [x] **Step 1: 写失败的测试**

```python
"""出生点（充电点）位姿的读取：config/dock.yaml 是唯一出处。"""
import pytest
import yaml

from ros2_demo_go2_mapping.dock_pose import DockPoseError, launch_value, load_dock_pose


def test_installed_dock_file_gives_a_finite_pose():
    pose = load_dock_pose()
    assert set(pose) == {'x', 'y', 'yaw'}
    assert all(isinstance(v, float) for v in pose.values())
    assert 9.0 < pose['x'] < 10.0 and 1.7 < pose['y'] < 2.6 and pose['yaw'] == 0.0


@pytest.mark.parametrize('text', [
    'x: 1\n',                                   # 缺键
    'x: a\ny: 0\nyaw: 0\n',                     # 不是数字
    'x: .inf\ny: 0\nyaw: 0\n',                  # 不是有限数
    'x: 1\ny: 0\nyaw: 0\nz: 0\n',               # 多余的键
    '- 1\n',                                    # 不是映射
])
def test_bad_dock_file_is_rejected_with_a_reason(tmp_path, text):
    path = tmp_path / 'dock.yaml'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(DockPoseError, match='dock.yaml'):
        load_dock_pose(path)


def test_missing_dock_file_is_rejected(tmp_path):
    with pytest.raises(DockPoseError, match='读取出生点配置失败'):
        load_dock_pose(tmp_path / 'nope.yaml')


def test_launch_value_is_a_plain_decimal_string():
    assert launch_value(9.4) == '9.40'
    assert launch_value(0) == '0.00'
```

- [x] **Step 2: 确认它失败**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_dock_pose.py -q`
Expected: FAIL，`ModuleNotFoundError: No module named 'ros2_demo_go2_mapping.dock_pose'`

- [x] **Step 3: 实现**

`config/dock.yaml`：

```yaml
# 充电点 = Go2 的出生点（世界坐标，也就是 odom / map 坐标）。
# Go2 出生时车头朝充电桩，停在东门北侧、门轨和北侧货架端头之间的墙边，不占任何通道。
#
# 这一个文件是出生点的唯一出处：建图和巡检的 launch（放车位置、AMCL 初始位姿）、两条建图路线的
# 起点和终点、测试都从这里读。巡检配置里的 charging_point 必须和它一致，有测试检查。
# 充电桩模型在 worlds/factory_20x15_layout.xacro 里，它的正面必须在这个位姿正前方 0.48 m，也有测试检查。
x: 9.40
y: 2.15
yaw: 0.0
```

`ros2_demo_go2_mapping/dock_pose.py`：

```python
"""出生点（充电点）位姿：从 config/dock.yaml 读。建图和巡检的 launch、路线测试、巡检点测试共用。"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory

DOCK_YAML = os.path.join(get_package_share_directory('ros2_demo_go2_mapping'), 'config', 'dock.yaml')
DOCK_KEYS = ('x', 'y', 'yaw')


class DockPoseError(Exception):
    """dock.yaml 读不到，或者内容不对。"""


def load_dock_pose(path=DOCK_YAML):
    """返回 {'x': float, 'y': float, 'yaw': float}：世界坐标，也就是 odom / map 坐标。"""
    try:
        with open(path, encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise DockPoseError(f'读取出生点配置失败：{path}：{exc}') from exc
    if not isinstance(data, dict):
        raise DockPoseError(f'dock.yaml 的内容必须是“键: 值”：{path}')
    pose = {}
    for key in DOCK_KEYS:
        value = data.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise DockPoseError(f'dock.yaml 的 {key} 必须是有限数字，现在是 {value!r}（{path}）')
        pose[key] = float(value)
    unknown = sorted(set(data) - set(DOCK_KEYS))
    if unknown:
        raise DockPoseError(f'dock.yaml 有不认识的键 {unknown}，只允许 {list(DOCK_KEYS)}（{path}）')
    return pose


def launch_value(value):
    """launch 参数默认值用的字符串。两位小数的舍入误差是 5 mm，不到地图一格的十分之一。"""
    return f'{float(value):.2f}'
```

- [x] **Step 4: 确认通过**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_dock_pose.py -q`
Expected: 全部通过

---

### Task 3: 充电桩、新出生点、两条建图路线和世界测试

**Files:**
- Create: `src/ros2_demo_go2_mapping/worlds/factory_20x15_dock.xacro`
- Modify: `src/ros2_demo_go2_mapping/worlds/factory_20x15.sdf.xacro`（include 和头注释）
- Modify: `src/ros2_demo_go2_mapping/worlds/factory_20x15_layout.xacro`（放充电桩、注释）
- Modify: `src/ros2_demo_go2_mapping/config/route_factory_20x15.yaml`、`route_factory_20x15_inner.yaml`（整体重写）
- Test: `src/ros2_demo_go2_mapping/test/test_world_20x15.py`

- [x] **Step 1: 改测试**

常量：

```python
from ros2_demo_go2_mapping.dock_pose import load_dock_pose

DOCK = load_dock_pose()
SPAWN_POSE = (DOCK['x'], DOCK['y'], DOCK['yaw'])   # 出生点 = 充电点，唯一出处是 config/dock.yaml
ROBOT_TURN_RADIUS = 0.35                # 原地转向扫过的半径：车头在 base_footprint 前方 0.335 m
CHARGER_MODEL = 'charger_dock_east'
SPAWN_TO_CHARGER_M = 0.48               # 充电桩正面到出生点
ASYMMETRIC_MODELS = (CHARGER_MODEL,)    # 厂房主体关于 x=0、y=0 对称；这些是登记在案的例外
```

`SPAWN`、`SPAWN_CLEARANCE` 删除。`EXPECTED_MODELS` 加 `'charger_': 1`；`SMALL_PREFIXES` 末尾加 `'charger_'`
（充电桩按“靠墙小件”检查：贴墙、不进主干道净空带）。

`route_points()` 改成从 `SPAWN_POSE` 出发并返回 `(x, y, yaw)`；`route_samples()` 取前两个分量。

对称的两个用例只比较 `symmetric_parts(...)`，并加一个用例：

```python
def symmetric_parts(parts):
    return [part for part in parts if part.model not in ASYMMETRIC_MODELS]


@pytest.mark.parametrize('tag', ['collision', 'visual'])
def test_registered_asymmetric_models_really_exist(world, tag):
    present = {part.model for part in parts(world, tag)}
    assert set(ASYMMETRIC_MODELS) <= present, f'{ASYMMETRIC_MODELS} 里有模型不在世界里'
```

出生点用例替换成：

```python
def test_spawn_is_parked_in_front_of_the_charger(collisions):
    """出生点就是充电点：车头正对充电桩正面并且左右居中；别的障碍留出路线净距；原地转向碰不到任何东西。"""
    x, y, yaw = SPAWN_POSE
    bodies = [p for p in collisions if p.model == CHARGER_MODEL and p.name == 'body']
    assert len(bodies) == 1
    _, cx, cy, hx, _hy, dock_yaw = bodies[0].shape
    gap = point_clearance(bodies[0].shape, x, y)
    assert gap == pytest.approx(SPAWN_TO_CHARGER_M, abs=1e-3), f'充电桩正面离出生点 {gap:.3f} m'
    u, v = _rotate(x + gap * math.cos(yaw) - cx, y + gap * math.sin(yaw) - cy, -dock_yaw)
    assert u == pytest.approx(-hx, abs=1e-3), '充电桩的正面没有朝向出生点'
    assert abs(v) <= 0.02, f'充电桩相对出生点左右偏了 {v:.3f} m'
    assert gap > ROBOT_TURN_RADIUS, '出生点离充电桩太近，原地转向会撞到它'
    for part in collisions:
        if part.model == CHARGER_MODEL:
            continue
        clearance = point_clearance(part.shape, x, y)
        assert clearance >= ROUTE_CLEARANCE, (
            f'出生点离 {part.model} 只有 {clearance:.2f} m，要求 ≥ {ROUTE_CLEARANCE} m')
```

连通性用例的起点改用 `SPAWN_POSE`。路线起终点用例改成比较完整位姿：

```python
def test_route_starts_and_ends_at_the_spawn_pose(route_file):
    route = yaml.safe_load(route_file.read_text(encoding='utf-8'))
    points = route_points(route)
    assert points[0] == SPAWN_POSE
    assert points[-1] == pytest.approx(SPAWN_POSE)
```

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_world_20x15.py -q`
Expected: 多条失败（缺 `charger_` 模型、路线起点不是出生点）

- [x] **Step 3: 实现**

`worlds/factory_20x15_dock.xacro`（新）：

```xml
<?xml version="1.0"?>
<!--
  充电桩：Go2 的出生点就停在它前面，出生位姿见 config/dock.yaml。

  宏的局部 -x 是正面（朝室内），机器人车头朝局部 +x 停在前面。
  桩体有碰撞体、穿过雷达的 0.44 m 扫描面，地图上看得见；指示灯和地面上的充电位框只有外观。
  全厂房只有这一个充电桩，是布局里唯一不对称的东西（test_world_20x15.py 里登记为 ASYMMETRIC_MODELS）。

  用法：<xacro:charging_dock name="charger_dock_east" x="9.94" y="2.15" yaw="0.0"/>
       桩体中心贴在墙面内侧，正面在 x = 9.88。
-->
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:property name="C_DOCK" value="0.20 0.22 0.26"/>
  <xacro:property name="C_DOCK_PAD" value="0.20 0.62 0.40"/>

  <xacro:macro name="charging_dock" params="name x y yaw:=0.0 depth:=0.12 width:=0.50 height:=0.70">
    <xacro:property name="front" value="${-depth / 2.0}"/>
    <model name="${name}">
      <static>true</static>
      <pose>${x} ${y} 0 0 0 ${yaw}</pose>
      <link name="link">
        <xacro:box_col name="body" x="0" y="0" z="${height / 2.0}"
                       sx="${depth}" sy="${width}" sz="${height}"/>
        <xacro:box_vis name="body" x="0" y="0" z="${height / 2.0}"
                       sx="${depth}" sy="${width}" sz="${height}" color="${C_DOCK}"/>
        <!-- 正面顶部一条绿灯，只有外观 -->
        <xacro:box_vis name="light" x="${front - 0.015}" y="0" z="${height - 0.10}"
                       sx="0.03" sy="${width - 0.16}" sz="0.05" color="${C_BEACON_G}"/>
        <!-- 充电位框：机器人停车的位置，只有外观 -->
        <xacro:floor_patch name="pad" x="${front - 0.40}" y="0" sx="0.70" sy="0.70"
                           color="${C_DOCK_PAD}" z="0.004"/>
      </link>
    </model>
  </xacro:macro>
</sdf>
```

`factory_20x15.sdf.xacro`：在 `factory_20x15_macros.xacro` 之后 include `factory_20x15_dock.xacro`；
头注释的文件清单加一行，并写明原点 (0, 0) 仍是厂房中心和地图原点、出生点在充电桩前。

`factory_20x15_layout.xacro`：大门一节之后加

```xml
  <!-- ==================== 充电桩（1 个） ==================== -->
  <!-- 贴东墙，在大门和北侧货架端头之间的墙边；正面在 x = 9.88。
       Go2 出生在它正前方 (9.40, 2.15)、车头朝它（位姿见 config/dock.yaml）。全厂房只有这一处不对称。 -->
  <xacro:charging_dock name="charger_dock_east" x="9.94" y="2.15" yaw="0.0"/>
```

头注释里“Go2 出生点 (0, 0)”和“地图原点”的十字标注释同步更正。

路线①（`route_factory_20x15.yaml`）19 段：

```
1  turn -1.5708        原地转向朝 -y（背离充电桩一侧，沿东墙下到主干道）
2  drive_y 0.0  (-1.5708)
3  turn 3.1416
4  drive_x -9.4 (3.1416)      沿主干道向西到西墙和货架之间
5  turn 1.5708
6  drive_y 6.45 (1.5708)      贴西墙向北
7  turn 0.0
8  drive_x 9.4 (0.0)          沿北墙向东
9  turn -1.5708
10 drive_y -6.45 (-1.5708)    贴东墙向南（经过充电桩门口，x = 9.4 离它 0.48 m）
11 turn 3.1416
12 drive_x -9.4 (3.1416)      沿南墙向西
13 turn 1.5708
14 drive_y 0.0 (1.5708)       贴西墙向北回到主干道
15 turn 0.0
16 drive_x 9.4 (0.0)          沿主干道向东回到东门口
17 turn 1.5708
18 drive_y 2.15 (1.5708)      向北回到充电点
19 turn 0.0                   转回车头朝充电桩
```

约 103 m、7.5 分钟。路线②（`route_factory_20x15_inner.yaml`）19 段：

```
1  turn -1.5708        2  drive_y 0.0 (-1.5708)      3  turn 3.1416
4  drive_x 2.5 (3.1416)      向西到中间设备和东侧设备之间
5  turn 1.5708         6  drive_y 3.68 (1.5708)      7  turn 3.1416
8  drive_x -2.5 (3.1416)     9  turn -1.5708         10 drive_y -3.68 (-1.5708)
11 turn 0.0            12 drive_x 2.5 (0.0)          13 turn 1.5708
14 drive_y 0.0 (1.5708)      15 turn 0.0             16 drive_x 9.4 (0.0)
17 turn 1.5708         18 drive_y 2.15 (1.5708)      19 turn 0.0
```

约 43 m、3 分钟。其余键（速度、超时）不变。

- [x] **Step 4: 确认通过**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_world_20x15.py -q`
Expected: 全部通过

---

### Task 4: 建图包的 launch 默认值、脚本提示、安装清单

**Files:**
- Modify: `src/ros2_demo_go2_mapping/launch/sim.launch.py`、`launch/mapping.launch.py`
- Modify: `src/ros2_demo_go2_mapping/scripts/_common.sh`、`01_start_sim.sh`、`04_drive.sh`、`00_selftest.sh`
- Test: `src/ros2_demo_go2_mapping/test/test_package_contract.py`（加一个用例）

- [x] **Step 1: 写失败的测试**

```python
def test_launch_files_spawn_the_robot_at_the_dock():
    """放车位置的默认值必须来自 config/dock.yaml：它同时是充电点和巡检的出发点。"""
    dock = load_dock_pose()
    proc = run(['ros2', 'launch', 'ros2_demo_go2_mapping', 'mapping.launch.py', '--show-args'])
    assert proc.returncode == 0, proc.stdout + proc.stderr
    for argument, key in (('x_pose', 'x'), ('y_pose', 'y'), ('yaw', 'yaw')):
        default = re.search(rf"'{argument}':\n\s+Default value: (.+)", proc.stdout).group(1)
        assert float(default) == pytest.approx(dock[key])
```

（`--show-args` 的输出格式先在 Step 2 核对，按实际格式修正正则。）

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_package_contract.py -q -k spawn_the_robot`
Expected: FAIL，默认值还是 0.0

- [x] **Step 3: 实现**

`sim.launch.py`、`mapping.launch.py`：`from ros2_demo_go2_mapping.dock_pose import launch_value, load_dock_pose`，
在 `generate_launch_description()` 里 `dock = load_dock_pose()`，`x_pose` / `y_pose` / `yaw` 的默认值写成
`launch_value(dock['x'])` 等；原来的注释“出生点就是 odom 和 map 坐标系的原点”改成
“出生点就是充电点（config/dock.yaml）。odom 和 map 的原点仍是厂房中心，所以换出生点不会让地图和厂房坐标对不上”。

`_common.sh` 加（只定义，不输出；不依赖 PyYAML，因为 `--help` 要在没有 ROS 的环境下能跑）：

```bash
GO2_DOCK_YAML="$GO2_PKG_DIR/config/dock.yaml"
# 出生点（充电点）的 x / y / yaw，给脚本的提示文字用；launch 的默认值由 dock_pose.py 从同一个文件读
go2_dock_value() { awk -F': ' -v key="$1" '$1 == key {print $2; exit}' "$GO2_DOCK_YAML"; }
```

`01_start_sim.sh`：说明和启动横幅里的“厂房中心 (0, 0)”改成“东门北侧墙边的充电点 (9.40, 2.15)”，数字用
`"$(go2_dock_value x)"`、`"$(go2_dock_value y)"`。`04_drive.sh`：两条路线的长度、用时、“从充电点出发并回到充电点”。
`00_selftest.sh` 的安装产物清单加 `config/dock.yaml worlds/factory_20x15_dock.xacro`。

- [x] **Step 4: 确认通过**

Run: `bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh`
Expected: `自测通过`

---

### Task 5: 巡检点序、充电点、launch 默认值和测试

**Files:**
- Modify: `src/ros2_demo_go2_patrol/config/go2_factory_20x15.yaml`（整体重写）
- Modify: `src/ros2_demo_go2_patrol/launch/patrol.launch.py`、`launch/navigation.launch.py`
- Modify: `src/ros2_demo_go2_patrol/scripts/01_start_sim.sh`
- Test: `src/ros2_demo_go2_patrol/test/test_factory_points.py`（整体重写）、`test_patrol_config.py`、`test_package_contract.py`

- [x] **Step 1: 写失败的测试**

`test_factory_points.py`：

```python
def test_waypoints_form_one_loop_out_of_the_charger():
    """去程沿南侧车道一路向西看北侧 3 台设备，到西端掉头，回程沿北侧车道一路向东看南侧 3 台设备。
    一趟去、一趟回，不在主干道上来回折返。"""
    config = load_patrol_config(GO2_CONFIG)
    outbound, inbound = config.waypoints[:6], config.waypoints[6:]
    assert [w.device for w in outbound] == ['machine_ne'] * 2 + ['machine_nc'] * 2 + ['machine_nw'] * 2
    assert [w.device for w in inbound] == ['machine_sw'] * 2 + ['machine_sc'] * 2 + ['machine_se'] * 2
    assert all(w.y < 0 < math.sin(w.yaw) for w in outbound), '去程应在南侧车道、朝北拍'
    assert all(w.y > 0 > math.sin(w.yaw) for w in inbound), '回程应在北侧车道、朝南拍'
    assert all(a.x > b.x for a, b in zip(outbound, outbound[1:])), '去程应一路向西'
    assert all(a.x < b.x for a, b in zip(inbound, inbound[1:])), '回程应一路向东'
    west_end = min(w.x for w in config.waypoints)
    assert outbound[-1].x == west_end == inbound[0].x, '掉头应发生在最西端'


def test_charging_point_is_the_spawn_pose():
    """出生点就是充电点：巡检从它出发，结束后回到它。所有巡检点都在它西边，去回都顺路。"""
    config = load_patrol_config(GO2_CONFIG)
    dock = load_dock_pose()
    assert config.charging_point is not None
    assert (config.charging_point.x, config.charging_point.y, config.charging_point.yaw) == (
        dock['x'], dock['y'], dock['yaw'])
    assert all(w.x < dock['x'] for w in config.waypoints)
```

同一个文件里：`CHARGER_MIN_CLEARANCE_M = 0.40`，删除 `PINNED_CLEARANCES_M`、`CLEARANCE_TOLERANCE_M` 和
写死基线的三段断言；地图路径改成 `Path(os.environ.get('GO2_PATROL_MAP', 默认路径))`；需要地图的那个用例加
`@pytest.mark.skipif(not MAP_YAML.exists(), reason='还没有正式地图：先按 docs/mapping/mapping.md 建图并转正')`。

`test_patrol_config.py` 第 48 行改成 `Waypoint('charger', dock['x'], dock['y'], dock['yaw'])`（`dock = load_dock_pose()`）。

`test_package_contract.py` 的 `test_both_launch_files_build_their_launch_description` 末尾加：

```python
        dock = load_dock_pose()
        spawn = {'x_pose': 'x', 'y_pose': 'y', 'yaw': 'yaw',
                 'initial_pose_x': 'x', 'initial_pose_y': 'y', 'initial_pose_yaw': 'yaw'}
        for argument, key in spawn.items():
            if argument in defaults:
                assert float(defaults[argument]) == pytest.approx(dock[key]), argument
```

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_go2_patrol/test/test_factory_points.py src/ros2_demo_go2_patrol/test/test_patrol_config.py -q`
Expected: FAIL（点序、充电点）

- [x] **Step 3: 实现**

`go2_factory_20x15.yaml` 的点序：`machine_ne_right, machine_ne_left, machine_nc_right, machine_nc_left,
machine_nw_right, machine_nw_left, machine_sw_left, machine_sw_right, machine_sc_left, machine_sc_right,
machine_se_left, machine_se_right`；`charging_point: {name: charger, x: 9.40, y: 2.15, yaw: 0.0, simulated_light_lux: 300.0}`。
头注释写明出生点、绕一圈的顺序、净距。

`patrol.launch.py`、`navigation.launch.py`：在 `generate_launch_description()` 里读 `load_dock_pose()`（不能放在
文件顶层：契约测试要求顶层赋值只能是字面量），`x_pose` / `y_pose` / `yaw` / `initial_pose_*` 默认值用 `launch_value(...)`。
`01_start_sim.sh` 的说明和横幅同步。

- [x] **Step 4: 确认通过**

Run: `python3 -m pytest src/ros2_demo_go2_patrol/test -q -p no:cacheprovider`
Expected: 旧地图还在时全部通过

---

### Task 6: 移走旧地图

**Files:** 无代码改动；移动 5 个文件

- [x] **Step 1:** 确认 `05_save_map.sh --list` 现在显示 PAIR 和一个候选
- [x] **Step 2:** 建归档目录，移动（路径写死）：

```bash
mkdir -p "/Users/marcuswang/Desktop/ros2-demo_archive/20261215_重新建图前/maps/candidates"
mv /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/factory_20x15.pgm "/Users/marcuswang/Desktop/ros2-demo_archive/20261215_重新建图前/maps/"
mv /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/factory_20x15.yaml "/Users/marcuswang/Desktop/ros2-demo_archive/20261215_重新建图前/maps/"
mv /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/candidates/20261214_142945 "/Users/marcuswang/Desktop/ros2-demo_archive/20261215_重新建图前/maps/candidates/"
rmdir /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/candidates
```

- [x] **Step 3:** `05_save_map.sh --list` 显示 `NONE（还没有正式地图）`、候选和备份都是“无”；
  巡检包 pytest 里需要地图的用例显示 skipped 并带原因

---

### Task 7: 文档

**Files:**
- Modify: `docs/mapping/mapping.md`（同一文件超过 3 处，整体重写后 diff 核对）
- Modify: `docs/patrol/patrol.md`（同上）
- Modify: `docs/patrol/index.md`、`docs/superpowers/specs/2026-12-13-go2-factory-20x15-mapping-design.md`、
  `docs/superpowers/specs/2026-12-14-go2-factory-patrol-design.md`（各加一行指向新设计）
- Modify: `docs/troubleshooting.md`（如有涉及 Go2 出生点的条目）

- [x] **Step 1:** 按设计稿第 6 节逐项更新；流程步骤的命令保持可用
- [x] **Step 2:** Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_package_contract.py -q`
  Expected: 通过（文档登记了每个脚本和 launch）

---

### Task 8: 端到端验证（私有 domain 77、私有 Gazebo 分区、产物在 /tmp）

- [x] **Step 1:** 两个包的 `00_selftest.sh`：建图包 `自测通过`；巡检包停在第 5/6 步并提示先建图（预期）
- [x] **Step 2:** 建图：`GO2_MAPPING_MAPS_DIR=/tmp/go2_dock_verify/maps GO2_MAPPING_BAGS_DIR=/tmp/go2_dock_verify/bags`
  下 `01_start_sim.sh --headless --no-rviz` → `04_drive.sh auto` → `04_drive.sh inner` → `05_save_map.sh` → `07_cleanup.sh`
- [x] **Step 3:** 用 `/tmp/mapghost/eval_exp.py` 的度量评估候选图：墙像素偏离 > 10 cm 的比例、裸墙段厚度
- [x] **Step 4:** 巡检：`GO2_PATROL_MAP=<候选图 yaml>` 下 `01_start_sim.sh --headless --no-rviz` →
  `02_run_patrol.sh --output-dir=/tmp/go2_dock_verify/patrol` → `05_cleanup.sh`
- [x] **Step 5:** 核对：12 个点成功、回到充电点、模拟充电完成；里程计轨迹没有重走；仓库 `maps/` 仍为空
