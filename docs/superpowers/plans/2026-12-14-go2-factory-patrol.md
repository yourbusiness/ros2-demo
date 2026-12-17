# Go2 Factory Patrol Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在现有 `ros2_demo_patrol` 上实现 Go2 厂房 12 点自动巡检、真实 Gazebo 图像存档、失败重试/跳过、自动返航和模拟充电，并提供一键脚本与流程文档。

**Architecture:** 复用 Go2 建图包的仿真 launch、机器人和 RViz，只在机器人上补相机；复用共享 Nav2 参数，通过 launch 重写 Go2 坐标系。巡检客户端逐点调用 `NavigateToPose`，纯 Python 模块负责条件判断、PNG 编码和结果记录，ROS 节点只负责接线与流程。

**Tech Stack:** ROS 2 Jazzy、rclpy、Nav2 Action、Gazebo Harmonic、Python 标准库、PyYAML、pytest、bash 3.2。

**执行约束：** 直接在 `main` 工作区修改，不创建 worktree/分支，不启动 Gazebo。下列 Commit 步骤只有在用户明确要求提交时才执行；本次默认不自动提交。

---

> **完成情况（2026-12-14）：9 个任务全部执行完毕**，步骤按原文或按下面“执行中的变更”完成。验证结果：自测脚本从头跑通，6 个包构建成功，本包 198 条测试、旧包 414 条回归测试通过。Gazebo 实跑验收待用户完成，清单见 `docs/patrol/patrol.md` 第 4 节。没有做任何 git 提交。

## 执行中的变更（和下文任务原文不一致时，以这一节为准）

2026-12-14 执行时确认的调整，设计文档 `docs/superpowers/specs/2026-12-14-go2-factory-patrol-design.md` 已同步：

1. **新建独立包 `src/ros2_demo_go2_patrol`**（用户选择）。下文所有巡检代码、配置、launch、脚本的路径从 `src/ros2_demo_patrol/` 改到 `src/ros2_demo_go2_patrol/`，Python 模块名从 `ros2_demo_patrol` 改到 `ros2_demo_go2_patrol`。旧的 `ros2_demo_patrol`（TB3 教学示例）保持原样，只被复用三个小件：`WaypointConfigError`、`yaw_to_quaternion`、`waypoint_to_pose_stamped`。
2. **配置模型放在新包的 `patrol_config.py`**（表驱动，每个字段一个校验函数），不扩展旧包的 `patrol_logic.py`；配置里不写 `map_yaml`，地图路径只由 launch 的 `map` 参数传入。另加了“顶层未知键报错”。
3. **曝光调整一次到位**：按步长把增益调到刚好满足光照范围，而不是固定只加一步；调不到时先试极限值，仍不够才记录并跳过。
4. **等相机出图是等待，不占重试次数**：判定条件前先等一帧新图像（最多 `image_timeout_s`）。
5. **巡检客户端拆成两个模块**：`navigation.py`（带重试的 `NavigateToPose` 驱动）和 `patrol_client.py`（巡检节点）。任务流程在后台线程执行；tf2 缓冲不加锁，所以查位姿放在执行器线程的定时器里。Ctrl-C 用自装的信号处理器记停止标记，第二次 Ctrl-C 强制退出。
6. **Nav2 参数只改写 5 个值**：`robot_base_frame`、`robot_radius`、`initial_pose.x/.y/.yaw`。原计划里的 `base_frame` 属于用不到的 `docking_server`，不改。
7. **RViz 用本包的 `rviz/patrol.rviz`**：以建图包的 `mapping.rviz` 为底，加代价地图、全局和局部路径、AMCL 粒子、相机画面；除粒子云用 `nav2_rviz_plugins/ParticleCloud`（匹配 Jazzy AMCL 的 `nav2_msgs/ParticleCloud`）外，只用 `rviz_default_plugins`。
8. **录包默认不含相机图像**（约 9 MB/s），加 `--with-camera` 才录。
9. **在线体检 10 项**：建图包判定规则复用 4 项（时钟、雷达、里程计、关节），巡检专用的 TF、地图、相机、定位（AMCL）、Nav2 生命周期（12 个节点都要 active）、Nav2 动作服务器。
10. **最终状态多一个 `failed`**：action 服务器不可用等任务级失败用；`charge_failed` 只用于返航失败。

---

## 文件地图

- 修改 `src/ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro`：在 `front_camera` 上加相机。
- 修改 `src/ros2_demo_go2_mapping/config/go2_bridge.yaml`：桥接 `/front_camera/image_raw`。
- 修改 `src/ros2_demo_go2_mapping/test/test_go2_model.py`：检查相机 SDF 与桥接。
- 修改 `src/ros2_demo_patrol/ros2_demo_patrol/patrol_logic.py`：扩展配置模型，保留原状态机 API。
- 新建 `conditions.py`、`image_io.py`、`reporting.py`：纯业务模块。
- 重写 `patrol_client.py`：逐点导航、检查、拍照、记录、返航充电。
- 新建 `patrol_preflight.py`、`patrol_monitor.py`、`config_summary.py`：在线体检、监控和自测摘要。
- 新建 `launch/navigation.launch.py`、`launch/patrol.launch.py`。
- 新建 `config/go2_factory_20x15.yaml` 和 `scripts/*.sh`。
- 修改 `setup.py`、`package.xml`，安装新资源与入口。
- 新建对应测试，保留并通过原测试。
- 写入 `docs/patrol/patrol.md`。

### Task 1: Go2 仿真相机与桥接

**Files:**
- Modify: `src/ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro`
- Modify: `src/ros2_demo_go2_mapping/config/go2_bridge.yaml`
- Test: `src/ros2_demo_go2_mapping/test/test_go2_model.py`

- [x] **Step 1: 写相机失败测试**

在 `test_go2_model.py` 增加：

```python
def test_sdf_front_camera_publishes_rgb_images(sdf):
    (sensor,) = [s for s in sdf.iter('sensor') if s.get('name') == 'go2_front_camera']
    assert sensor.get('type') == 'camera'
    assert sensor.findtext('topic') == '/front_camera/image_raw'
    assert sensor.findtext('gz_frame_id') == 'front_camera'
    assert float(sensor.findtext('update_rate')) == 10.0
    # gz sdf -p 按 17 位有效数字输出浮点数，所以浮点项转成数值后精确比较
    assert float(sensor.findtext('camera/horizontal_fov')) == 1.745329252
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('camera/image/height') == '480'
    assert sensor.findtext('camera/image/format') == 'R8G8B8'
    assert float(sensor.findtext('camera/clip/near')) == 0.05


def test_bridge_wires_front_camera_image():
    by_ros = {entry['ros_topic_name']: entry for entry in yaml.safe_load(
        BRIDGE.read_text(encoding='utf-8'))}
    entry = by_ros['/front_camera/image_raw']
    assert entry == {
        'ros_topic_name': '/front_camera/image_raw',
        'gz_topic_name': '/front_camera/image_raw',
        'ros_type_name': 'sensor_msgs/msg/Image',
        'gz_type_name': 'gz.msgs.Image',
        'direction': 'GZ_TO_ROS',
    }
```

同时在 `test_bridge_wires_every_model_topic_both_ways` 的 `expected` 中加入：

```python
'/front_camera/image_raw': ('/front_camera/image_raw', 'GZ_TO_ROS'),
```

- [x] **Step 2: 运行测试并确认先失败**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_go2_model.py -q -p no:cacheprovider`

Expected: FAIL，提示找不到 `go2_front_camera` 或桥接缺少 `/front_camera/image_raw`。

- [x] **Step 3: 在现有 front_camera 上实现相机**

在 `go2_mapping.urdf.xacro` 的雷达 `<gazebo reference="base_scan">...</gazebo>` 后增加：

```xml
  <!-- 前置巡检相机：复用原 Go2 模型的 front_camera 坐标系，朝机身 +x。 -->
  <gazebo reference="front_camera">
    <sensor name="go2_front_camera" type="camera">
      <always_on>true</always_on>
      <visualize>true</visualize>
      <update_rate>10</update_rate>
      <topic>/front_camera/image_raw</topic>
      <gz_frame_id>front_camera</gz_frame_id>
      <camera>
        <horizontal_fov>1.745329252</horizontal_fov>
        <image>
          <width>640</width>
          <height>480</height>
          <format>R8G8B8</format>
        </image>
        <clip>
          <near>0.05</near>
          <far>30.0</far>
        </clip>
      </camera>
    </sensor>
  </gazebo>
```

在 `go2_bridge.yaml` 的速度指令前增加：

```yaml
# 前置巡检相机：640×480 RGB，10 Hz
- ros_topic_name: "/front_camera/image_raw"
  gz_topic_name: "/front_camera/image_raw"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
```

把 xacro 顶部“四样东西”改成“五样东西”，补充相机说明；不修改原机器人网格、轮子和控制参数。

- [x] **Step 4: 验证模型和原建图测试**

Run: `python3 -m pytest src/ros2_demo_go2_mapping/test/test_go2_model.py -q -p no:cacheprovider`

Expected: 全部 PASS；SDF 中只有一个 `go2_front_camera`，桥接测试无新增未声明话题。

- [x] **Step 5: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro src/ros2_demo_go2_mapping/config/go2_bridge.yaml src/ros2_demo_go2_mapping/test/test_go2_model.py
git commit -m "feat(mapping): add Go2 inspection camera"
```

### Task 2: Go2 巡检配置与地图静态校验

**Files:**
- Create: `src/ros2_demo_patrol/config/go2_factory_20x15.yaml`
- Modify: `src/ros2_demo_patrol/ros2_demo_patrol/patrol_logic.py`
- Test: `src/ros2_demo_patrol/test/test_patrol_logic.py`
- Test: `src/ros2_demo_patrol/test/test_factory_points.py`

- [x] **Step 1: 写新配置解析失败测试**

```python
from pathlib import Path


def test_load_go2_config_reads_capture_and_charging():
    config = load_patrol_config(
        Path('src/ros2_demo_patrol/config/go2_factory_20x15.yaml'))
    assert config.frame_id == 'map'
    assert len(config.waypoints) == 12
    assert config.charging_point == Waypoint('charger', 0.0, 0.0, 0.0)
    assert config.robot.base_frame == 'base_footprint'
    assert config.robot.camera_topic == '/front_camera/image_raw'
    assert config.retry.max_retries == 1
    assert config.capture.exposure_gain_step == 0.5
    assert config.charging.duration_s == 10.0
    assert len({w.device for w in config.waypoints}) == 6
    assert all(w.device and w.simulated_light_lux > 0 for w in config.waypoints)


def test_waypoint_name_cannot_escape_output_directory(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: ../escape
    x: 0.0
    y: 0.0
""")
    with pytest.raises(WaypointConfigError, match='只能包含'):
        load_patrol_config(path)
```

新增 `test_factory_points.py`，使用 `tools.map_check.read_pgm` 和正式地图 YAML，逐个断言 12 点及充电点在界内、像素值 ≥250；以 2 m 搜索半径计算最近占据格距离，断言巡检点 ≥0.85 m、充电点 ≥1.0 m；同时断言 6 台设备各恰好 2 点。

- [x] **Step 2: 确认测试先失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_patrol_logic.py src/ros2_demo_patrol/test/test_factory_points.py -q -p no:cacheprovider`

Expected: FAIL，提示新配置不存在或 `PatrolConfig` 没有 `robot/capture/charging`。

- [x] **Step 3: 写完整 Go2 配置**

```yaml
frame_id: map
output_dir: patrol_results
robot:
  base_frame: base_footprint
  camera_frame: front_camera
  camera_topic: /front_camera/image_raw
retry:
  max_retries: 1
  server_wait_timeout_s: 30.0
  navigation_timeout_s: 120.0
capture:
  settle_timeout_s: 8.0
  image_timeout_s: 5.0
  stable_linear_speed_mps: 0.03
  stable_angular_speed_rps: 0.05
  illumination_min_lux: 100.0
  illumination_max_lux: 1200.0
  exposure_gain_min: 0.25
  exposure_gain_max: 4.0
  exposure_gain_step: 0.5
charging:
  duration_s: 10.0
  initial_percent: 35.0
waypoints:
  - {name: machine_nw_left,  device: machine_nw, x: -5.65, y: 0.40, yaw: 1.5707963, simulated_light_lux: 220.0}
  - {name: machine_nw_right, device: machine_nw, x: -4.35, y: 0.40, yaw: 1.5707963, simulated_light_lux: 240.0}
  - {name: machine_nc_left,  device: machine_nc, x: -0.65, y: 0.40, yaw: 1.5707963, simulated_light_lux: 80.0}
  - {name: machine_nc_right, device: machine_nc, x: 0.65,  y: 0.40, yaw: 1.5707963, simulated_light_lux: 260.0}
  - {name: machine_ne_left,  device: machine_ne, x: 4.35,  y: 0.40, yaw: 1.5707963, simulated_light_lux: 280.0}
  - {name: machine_ne_right, device: machine_ne, x: 5.65,  y: 0.40, yaw: 1.5707963, simulated_light_lux: 300.0}
  - {name: machine_se_left,  device: machine_se, x: 5.65,  y: -0.40, yaw: -1.5707963, simulated_light_lux: 300.0}
  - {name: machine_se_right, device: machine_se, x: 4.35,  y: -0.40, yaw: -1.5707963, simulated_light_lux: 280.0}
  - {name: machine_sc_left,  device: machine_sc, x: 0.65,  y: -0.40, yaw: -1.5707963, simulated_light_lux: 260.0}
  - {name: machine_sc_right, device: machine_sc, x: -0.65, y: -0.40, yaw: -1.5707963, simulated_light_lux: 240.0}
  - {name: machine_sw_left,  device: machine_sw, x: -4.35, y: -0.40, yaw: -1.5707963, simulated_light_lux: 220.0}
  - {name: machine_sw_right, device: machine_sw, x: -5.65, y: -0.40, yaw: -1.5707963, simulated_light_lux: 200.0}
charging_point:
  {name: charger, x: 0.0, y: 0.0, yaw: 0.0, simulated_light_lux: 300.0}
```

- [x] **Step 4: 扩展配置模型且保留旧 API**

在 `patrol_logic.py` 保留 `Waypoint` 前四个位置参数，新增默认字段；新增嵌套配置：

```python
import re

_NAME_PATTERN = re.compile(r'^[A-Za-z0-9_-]+$')


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    device: str = ''
    simulated_light_lux: float = 300.0


@dataclass(frozen=True)
class RobotConfig:
    base_frame: str = 'base_footprint'
    camera_frame: str = 'front_camera'
    camera_topic: str = '/front_camera/image_raw'


@dataclass(frozen=True)
class RetryConfig:
    max_retries: int = 1
    server_wait_timeout_s: float = 30.0
    navigation_timeout_s: float = 120.0


@dataclass(frozen=True)
class CaptureConfig:
    settle_timeout_s: float = 8.0
    image_timeout_s: float = 5.0
    stable_linear_speed_mps: float = 0.03
    stable_angular_speed_rps: float = 0.05
    illumination_min_lux: float = 100.0
    illumination_max_lux: float = 1200.0
    exposure_gain_min: float = 0.25
    exposure_gain_max: float = 4.0
    exposure_gain_step: float = 0.5


@dataclass(frozen=True)
class ChargingConfig:
    duration_s: float = 10.0
    initial_percent: float = 35.0


@dataclass(frozen=True)
class PatrolConfig:
    frame_id: str
    waypoints: tuple[Waypoint, ...]
    charging_point: Waypoint | None = None
    output_dir: str = 'patrol_results'
    robot: RobotConfig = RobotConfig()
    retry: RetryConfig = RetryConfig()
    capture: CaptureConfig = CaptureConfig()
    charging: ChargingConfig = ChargingConfig()
```

`_parse_waypoint` 在原校验后增加：

```python
    if not _NAME_PATTERN.fullmatch(name):
        raise WaypointConfigError(f'{label} 的 name 只能包含字母、数字、下划线和连字符')
    device = item.get('device', '')
    if not isinstance(device, str):
        raise WaypointConfigError(f'{label} 的 device 必须是字符串')
    light = _require_finite_number(
        item.get('simulated_light_lux', 300.0), f'{label} 的 simulated_light_lux')
    if light <= 0:
        raise WaypointConfigError(f'{label} 的 simulated_light_lux 必须大于 0')
    return Waypoint(name, x, y, yaw, device.strip(), light)
```

`load_patrol_config` 读取可选段，所有数值用 `_require_finite_number`；检查重试/超时/增益为正、`0 < min_gain <= max_gain`、`min_lux < max_lux`、`0 <= initial_percent <= 100`。`charging_point` 存在时复用 `_parse_waypoint`，名称纳入去重。旧配置没有这些段时使用上述默认值。

- [x] **Step 5: 运行配置与地图测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_patrol_logic.py src/ros2_demo_patrol/test/test_factory_points.py -q -p no:cacheprovider`

Expected: 新旧用例全部 PASS，13 个位置均空闲，设备计数为 6×2。

- [x] **Step 6: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/config/go2_factory_20x15.yaml src/ros2_demo_patrol/ros2_demo_patrol/patrol_logic.py src/ros2_demo_patrol/test/test_patrol_logic.py src/ros2_demo_patrol/test/test_factory_points.py
git commit -m "feat(patrol): configure Go2 factory inspection points"
```

### Task 3: 巡检条件判断与曝光调整

**Files:**
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/conditions.py`
- Test: `src/ros2_demo_patrol/test/test_conditions.py`

- [x] **Step 1: 写条件判断失败测试**

```python
import pytest
from ros2_demo_patrol.conditions import ConditionSample, evaluate_conditions
from ros2_demo_patrol.patrol_logic import CaptureConfig


def sample(**changes):
    values = dict(linear_speed=0.0, angular_speed=0.0,
                  image_ready=True, illumination_lux=200.0, exposure_gain=1.0)
    values.update(changes)
    return ConditionSample(**values)


def test_healthy_conditions_pass():
    result = evaluate_conditions(sample(), CaptureConfig())
    assert result.ok and result.next_gain is None
    assert result.effective_lux == pytest.approx(200.0)


def test_moving_robot_does_not_pass():
    result = evaluate_conditions(sample(linear_speed=0.2), CaptureConfig())
    assert not result.ok and '停稳' in result.reason


def test_missing_camera_does_not_pass():
    result = evaluate_conditions(sample(image_ready=False), CaptureConfig())
    assert not result.ok and '相机' in result.reason


def test_low_light_requests_one_exposure_step():
    result = evaluate_conditions(
        sample(illumination_lux=80.0), CaptureConfig())
    assert not result.ok and result.next_gain == pytest.approx(1.5)
    adjusted = evaluate_conditions(
        sample(illumination_lux=80.0, exposure_gain=result.next_gain), CaptureConfig())
    assert adjusted.ok and adjusted.effective_lux == pytest.approx(120.0)


def test_unrecoverable_low_light_has_no_false_success():
    result = evaluate_conditions(
        sample(illumination_lux=1.0, exposure_gain=4.0), CaptureConfig())
    assert not result.ok and result.next_gain is None
```

- [x] **Step 2: 确认模块缺失导致失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_conditions.py -q -p no:cacheprovider`

Expected: FAIL，`ModuleNotFoundError: ros2_demo_patrol.conditions`。

- [x] **Step 3: 实现纯条件模块**

```python
"""巡检条件判定；不依赖 ROS，速度取绝对值。"""
from dataclasses import dataclass
from ros2_demo_patrol.patrol_logic import CaptureConfig


@dataclass(frozen=True)
class ConditionSample:
    linear_speed: float | None
    angular_speed: float | None
    image_ready: bool
    illumination_lux: float
    exposure_gain: float = 1.0


@dataclass(frozen=True)
class ConditionResult:
    ok: bool
    reason: str
    effective_lux: float
    next_gain: float | None = None


def evaluate_conditions(sample: ConditionSample, config: CaptureConfig) -> ConditionResult:
    effective = sample.illumination_lux * sample.exposure_gain
    if sample.linear_speed is None or sample.angular_speed is None:
        return ConditionResult(False, '没有里程计，无法确认停稳', effective)
    if (abs(sample.linear_speed) > config.stable_linear_speed_mps or
            abs(sample.angular_speed) > config.stable_angular_speed_rps):
        return ConditionResult(False, '机器人尚未停稳', effective)
    if not sample.image_ready:
        return ConditionResult(False, '没有可用相机图像', effective)
    if effective < config.illumination_min_lux:
        next_gain = min(config.exposure_gain_max,
                        sample.exposure_gain + config.exposure_gain_step)
        reason = f'模拟光照不足：{effective:.1f} lux'
        return ConditionResult(False, reason, effective,
                               next_gain if next_gain > sample.exposure_gain else None)
    if effective > config.illumination_max_lux:
        next_gain = max(config.exposure_gain_min,
                        sample.exposure_gain - config.exposure_gain_step)
        reason = f'模拟光照过强：{effective:.1f} lux'
        return ConditionResult(False, reason, effective,
                               next_gain if next_gain < sample.exposure_gain else None)
    return ConditionResult(True, '巡检条件满足', effective)
```

- [x] **Step 4: 运行测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_conditions.py -q -p no:cacheprovider`

Expected: 5 条 PASS，包括 80 lux 经增益 1.5 后通过的完整路径。

- [x] **Step 5: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/ros2_demo_patrol/conditions.py src/ros2_demo_patrol/test/test_conditions.py
git commit -m "feat(patrol): add capture condition checks"
```

### Task 4: 无额外依赖的相机 PNG 保存

**Files:**
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/image_io.py`
- Test: `src/ros2_demo_patrol/test/test_image_io.py`

- [x] **Step 1: 写图像转换与 PNG 失败测试**

测试用简单对象模拟 `sensor_msgs/Image` 字段，覆盖：`rgb8` 转 PNG、`bgr8` 通道交换、`rgba8/bgra8` 去 alpha、`mono8` 扩展 RGB、曝光裁剪到 255、错误数据长度、未知 encoding、非正增益。核心用例：

```python
import struct
import zlib
import pytest
from ros2_demo_patrol.image_io import ImageDataError, image_to_rgb, save_image_png


class FakeImage:
    def __init__(self, **fields):
        self.__dict__.update(fields)


def png_idat(data):
    pos = 8
    while pos < len(data):
        length = struct.unpack('>I', data[pos:pos + 4])[0]
        kind = data[pos + 4:pos + 8]
        if kind == b'IDAT':
            return data[pos + 8:pos + 8 + length]
        pos += length + 12
    raise AssertionError('PNG 缺少 IDAT')


def test_rgb_image_becomes_valid_png(tmp_path):
    msg = FakeImage(width=2, height=1, encoding='rgb8', step=6,
                    data=bytes([255, 0, 0, 0, 255, 0]))
    path = tmp_path / 'capture.png'
    save_image_png(msg, path, exposure_gain=1.0)
    data = path.read_bytes()
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    width, height = struct.unpack('>II', data[16:24])
    assert (width, height) == (2, 1)
    raw = zlib.decompress(png_idat(data))
    assert raw == bytes([0, 255, 0, 0, 0, 255, 0])


def test_short_image_data_is_rejected():
    msg = FakeImage(width=2, height=1, encoding='rgb8', step=6, data=b'bad')
    with pytest.raises(ImageDataError, match='数据长度'):
        image_to_rgb(msg)
```

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_image_io.py -q -p no:cacheprovider`

Expected: FAIL，模块不存在。

- [x] **Step 3: 实现图像模块**

实现以下确定的公开接口，消息采用 duck typing，模块不 import ROS：

```python
"""把 sensor_msgs/Image 兼容对象保存为 RGB PNG，只使用标准库。"""
import binascii
from pathlib import Path
import struct
import zlib


class ImageDataError(ValueError):
    pass


def _chunk(kind: bytes, payload: bytes) -> bytes:
    return (struct.pack('>I', len(payload)) + kind + payload +
            struct.pack('>I', binascii.crc32(kind + payload) & 0xffffffff))


def encode_png(width: int, height: int, rgb: bytes) -> bytes:
    if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
        raise ImageDataError('RGB 数据长度与图像尺寸不一致')
    stride = width * 3
    scanlines = b''.join(b'\x00' + rgb[y * stride:(y + 1) * stride]
                         for y in range(height))
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + _chunk(b'IHDR', header) +
            _chunk(b'IDAT', zlib.compress(scanlines)) + _chunk(b'IEND', b''))


def image_to_rgb(message, exposure_gain: float = 1.0) -> tuple[int, int, bytes]:
    formats = {'rgb8': (3, (0, 1, 2)), 'bgr8': (3, (2, 1, 0)),
               'rgba8': (4, (0, 1, 2)), 'bgra8': (4, (2, 1, 0)),
               'mono8': (1, (0, 0, 0))}
    if message.encoding not in formats:
        raise ImageDataError(f'不支持的图像编码: {message.encoding}')
    if not 0 < exposure_gain:
        raise ImageDataError('曝光增益必须大于 0')
    width, height, step = int(message.width), int(message.height), int(message.step)
    channels, order = formats[message.encoding]
    if width <= 0 or height <= 0 or step < width * channels:
        raise ImageDataError('图像尺寸或 step 不合法')
    source = bytes(message.data)
    if len(source) < height * step:
        raise ImageDataError(f'图像数据长度不足：{len(source)} < {height * step}')
    rgb = bytearray(width * height * 3)
    for y in range(height):
        row = y * step
        for x in range(width):
            src = row + x * channels
            dst = (y * width + x) * 3
            for channel in range(3):
                value = int(round(source[src + order[channel]] * exposure_gain))
                rgb[dst + channel] = min(255, value)
    return width, height, bytes(rgb)


def save_image_png(message, path, exposure_gain: float = 1.0) -> Path:
    width, height, rgb = image_to_rgb(message, exposure_gain)
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(destination.suffix + '.tmp')
    try:
        temporary.write_bytes(encode_png(width, height, rgb))
        temporary.replace(destination)
    finally:
        if temporary.exists():
            temporary.unlink()
    return destination
```

- [x] **Step 4: 运行图像与全体现有测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_image_io.py src/ros2_demo_patrol/test/test_patrol_logic.py -q -p no:cacheprovider`

Expected: 全部 PASS；错误输入抛 `ImageDataError`，没有空文件或部分 PNG 被当成成功。

- [x] **Step 5: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/ros2_demo_patrol/image_io.py src/ros2_demo_patrol/test/test_image_io.py
git commit -m "feat(patrol): save camera frames as PNG"
```

### Task 5: 事件、模拟测量与运行总结

**Files:**
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/reporting.py`
- Test: `src/ros2_demo_patrol/test/test_reporting.py`

- [x] **Step 1: 写持久化失败测试**

```python
import json
from ros2_demo_patrol.reporting import RunReporter, simulated_measurements


def test_reporter_appends_events_and_writes_summary(tmp_path):
    reporter = RunReporter(tmp_path, run_id='run-test')
    reporter.emit('point_started', point='a', attempt=1)
    reporter.add_point_result({'name': 'a', 'status': 'succeeded', 'photo': 'images/a.png'})
    reporter.finish('succeeded', {'status': 'charged', 'battery_percent': 100.0})
    events = [json.loads(line) for line in reporter.records_path.read_text().splitlines()]
    summary = json.loads(reporter.summary_path.read_text())
    assert events[0]['run_id'] == 'run-test'
    assert events[0]['event'] == 'point_started'
    assert summary['status'] == 'succeeded'
    assert summary['counts'] == {'succeeded': 1, 'skipped': 0}
    assert summary['charging']['battery_percent'] == 100.0


def test_measurements_are_reproducible_and_explicitly_simulated():
    first = simulated_measurements('run-test', 'machine_nw_left')
    assert first == simulated_measurements('run-test', 'machine_nw_left')
    assert first['simulated'] is True
    assert 30.0 <= first['temperature_c'] <= 55.0
    assert 1.0 <= first['vibration_mm_s'] <= 5.0
    assert 0.45 <= first['pressure_mpa'] <= 0.65
```

另测同名 `run_id` 已存在时抛 `FileExistsError`，避免覆盖旧巡检。

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_reporting.py -q -p no:cacheprovider`

Expected: FAIL，模块不存在。

- [x] **Step 3: 实现报告模块**

```python
"""巡检事件、明确标注的模拟测量和原子总结写入。"""
from datetime import datetime
import json
from pathlib import Path
import random


def wall_time() -> str:
    return datetime.now().astimezone().isoformat()


def simulated_measurements(run_id: str, point_name: str) -> dict:
    rng = random.Random(f'{run_id}:{point_name}')
    return {
        'simulated': True,
        'temperature_c': round(rng.uniform(30.0, 55.0), 2),
        'vibration_mm_s': round(rng.uniform(1.0, 5.0), 3),
        'pressure_mpa': round(rng.uniform(0.45, 0.65), 3),
    }


class RunReporter:
    def __init__(self, output_root, run_id: str):
        self.run_id = run_id
        self.run_dir = Path(output_root) / run_id
        self.run_dir.mkdir(parents=True, exist_ok=False)
        (self.run_dir / 'images').mkdir()
        self.records_path = self.run_dir / 'records.jsonl'
        self.summary_path = self.run_dir / 'summary.json'
        self.point_results = []

    def emit(self, event: str, point: str | None = None,
             attempt: int = 0, **fields) -> dict:
        record = {'run_id': self.run_id, 'timestamp': wall_time(),
                  'event': event, 'point': point, 'attempt': attempt, **fields}
        with self.records_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + '\n')
            stream.flush()
        return record

    def add_point_result(self, result: dict) -> None:
        self.point_results.append(result)

    def finish(self, status: str, charging: dict) -> dict:
        summary = {
            'run_id': self.run_id, 'timestamp': wall_time(), 'status': status,
            'counts': {
                'succeeded': sum(r['status'] == 'succeeded' for r in self.point_results),
                'skipped': sum(r['status'] == 'skipped' for r in self.point_results),
            },
            'points': self.point_results, 'charging': charging,
        }
        temporary = self.summary_path.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n',
                             encoding='utf-8')
        temporary.replace(self.summary_path)
        return summary
```

- [x] **Step 4: 运行测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_reporting.py -q -p no:cacheprovider`

Expected: 全部 PASS，JSONL 每条可独立解析，重复目录不被覆盖，测量带 `simulated: true`。

- [x] **Step 5: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/ros2_demo_patrol/reporting.py src/ros2_demo_patrol/test/test_reporting.py
git commit -m "feat(patrol): record inspection runs"
```

### Task 6: 完整巡检客户端与假 Nav2 集成测试

**Files:**
- Modify: `src/ros2_demo_patrol/ros2_demo_patrol/patrol_client.py`
- Test: `src/ros2_demo_patrol/test/test_patrol_client_integration.py`

- [x] **Step 1: 写完整业务流程测试**

建立 `FakeNav2` action server 和 `FakeSensors` 节点：

- action 根据目标 `x` 对照失败集合，选择 `abort()` 或 `succeed()`；
- 以稳定频率发布零速度 `/odom`、2×1 `rgb8` 相机帧和 `map→base_footprint` TF；
- 测试配置只用 2 个巡检点，动作等待 2 s、图像等待 0.5 s、充电 0.1 s；等待以消息/状态为条件，测试总超时 10 s；
- 客户端与假节点放进私有 `SingleThreadedExecutor` 后台线程，测试线程调用 `client.run_mission()`，符合私有上下文执行器约束。

至少实现以下用例：

```python
def test_success_saves_real_pngs_records_pose_and_charges(client_factory, tmp_path):
    client, reporter = client_factory(fail_x=set(), light_by_x={1.0: 200.0, 2.0: 200.0})
    assert client.run_mission() == 'succeeded'
    summary = json.loads(reporter.summary_path.read_text())
    assert summary['counts'] == {'succeeded': 2, 'skipped': 0}
    assert summary['charging']['status'] == 'charged'
    for point in summary['points']:
        assert (reporter.run_dir / point['photo']).is_file()
        assert point['actual_pose']['frame_id'] == 'map'
        assert point['measurements']['simulated'] is True


def test_navigation_failure_retries_skips_and_continues(client_factory):
    client, reporter = client_factory(fail_x={1.0}, light_by_x={1.0: 200.0, 2.0: 200.0})
    assert client.run_mission() == 'completed_with_skips'
    summary = json.loads(reporter.summary_path.read_text())
    assert [r['status'] for r in summary['points']] == ['skipped', 'succeeded']
    events = reporter.records_path.read_text()
    assert events.count('"event": "navigation_failed"') == 2
    assert summary['charging']['status'] == 'charged'


def test_low_light_is_adjusted_before_photo(client_factory):
    client, reporter = client_factory(fail_x=set(), light_by_x={1.0: 80.0, 2.0: 200.0})
    assert client.run_mission() == 'succeeded'
    first = json.loads(reporter.summary_path.read_text())['points'][0]
    assert first['exposure_gain'] == 1.5
    assert first['condition_adjustments'] == ['模拟光照不足：80.0 lux']


def test_missing_camera_skips_without_fake_photo_or_measurements(client_factory):
    client, reporter = client_factory(publish_camera=False)
    assert client.run_mission() == 'completed_with_skips'
    for point in json.loads(reporter.summary_path.read_text())['points']:
        assert point['status'] == 'skipped'
        assert point['photo'] is None and point['measurements'] is None
```

再加返航失败测试：只让充电点失败，断言最终 `charge_failed` 且没有 `charging_complete` 事件。

- [x] **Step 2: 确认旧客户端不满足行为**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_patrol_client_integration.py -q -p no:cacheprovider`

Expected: FAIL，旧客户端没有 `run_mission()`，且只发布 `photo:` 字符串而不保存文件。

- [x] **Step 3: 实现 ROS 接线和线程模型**

`PatrolClient` 构造函数允许测试传入配置和输出目录，默认仍从 ROS 参数读取：

```python
def __init__(self, config_path=None, output_dir=None):
    super().__init__('patrol_client')
    default_file = os.path.join(get_package_share_directory('ros2_demo_patrol'),
                                'config', 'go2_factory_20x15.yaml')
    configured_path = config_path or self.declare_parameter(
        'waypoints_file', default_file).value
    self.config = load_patrol_config(configured_path)
    configured_output = output_dir or os.environ.get(
        'PATROL_RESULTS_DIR', self.declare_parameter('output_dir', self.config.output_dir).value)
    run_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    self.reporter = RunReporter(configured_output, run_id)
    self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
    self.event_pub = self.create_publisher(String, '/patrol/event', 10)
    self.image_sub = self.create_subscription(
        Image, self.config.robot.camera_topic, self._on_image, qos_profile_sensor_data)
    self.odom_sub = self.create_subscription(Odometry, '/odom', self._on_odom, 10)
    self.tf_buffer = Buffer(node=self)
    self.tf_listener = TransformListener(self.tf_buffer, self)
    self._lock = threading.Lock()
    self._image = None
    self._image_received_at = 0.0
    self._speeds = None
    self._stop_requested = False
    self._goal_handle = None
```

`main()` 在后台线程执行 `run_mission()`，主线程用与节点相同 context 的 `SingleThreadedExecutor.spin_once()` 处理回调。Ctrl-C 设置 `_stop_requested`，取消 `_goal_handle`，等待线程退出并写 `interrupted`；不调用不带 context 的全局 `spin_once`。

`_emit()` 同时写 JSONL 和发布同一个 JSON：

```python
def _emit(self, event, point=None, attempt=0, **fields):
    record = self.reporter.emit(event, point, attempt, **fields)
    self.event_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
```

- [x] **Step 4: 实现可重试导航**

```python
def _wait(self, predicate, timeout):
    deadline = time.monotonic() + timeout
    while not self._stop_requested and time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return bool(predicate())


def _wait_future(self, future, timeout):
    return self._wait(lambda: future.done(), timeout)


def _navigate_once(self, waypoint):
    goal = NavigateToPose.Goal()
    goal.pose = waypoint_to_pose_stamped(waypoint, self.config.frame_id)
    future = self.nav_client.send_goal_async(goal)
    if not self._wait_future(future, self.config.retry.server_wait_timeout_s):
        return False, '发送导航目标超时'
    handle = future.result()
    if not handle.accepted:
        return False, '目标被 Nav2 拒绝'
    self._goal_handle = handle
    result_future = handle.get_result_async()
    if not self._wait_future(result_future, self.config.retry.navigation_timeout_s):
        handle.cancel_goal_async()
        return False, '等待导航结果超时'
    self._goal_handle = None
    result = result_future.result()
    if result.status == GoalStatus.STATUS_SUCCEEDED:
        return True, None
    return False, f'导航失败（status={result.status}）'


def _navigate_with_retry(self, waypoint) -> tuple[bool, str | None]:
    last_reason = '未知导航错误'
    for attempt in range(1, self.config.retry.max_retries + 2):
        self._emit('navigation_started', waypoint.name, attempt,
                   target={'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw})
        try:
            succeeded, reason = self._navigate_once(waypoint)
        except Exception as exc:
            succeeded, reason = False, f'{type(exc).__name__}: {exc}'
        if succeeded:
            self._emit('navigation_succeeded', waypoint.name, attempt)
            return True, None
        last_reason = reason
        self._emit('navigation_failed', waypoint.name, attempt, reason=reason)
        if self._stop_requested:
            break
    self._emit('point_skipped', waypoint.name, reason=last_reason)
    return False, last_reason
```

所有 action future 异常都捕获并记录；不能用空 `except` 继续。

- [x] **Step 5: 实现条件检查、拍照和点结果**

```python
def _condition_sample(self, waypoint, gain):
    with self._lock:
        speeds = self._speeds
        image_ready = (self._image is not None and
                       time.monotonic() - self._image_received_at <=
                       self.config.capture.image_timeout_s)
    linear, angular = speeds if speeds is not None else (None, None)
    return ConditionSample(linear, angular, image_ready,
                           waypoint.simulated_light_lux, gain)


def _speeds_stable(self):
    with self._lock:
        speeds = self._speeds
    if speeds is None:
        return False
    linear, angular = speeds
    return (abs(linear) <= self.config.capture.stable_linear_speed_mps and
            abs(angular) <= self.config.capture.stable_angular_speed_rps)


def _inspect(self, waypoint):
    gain = 1.0
    adjustments = []
    last_reason = '未知条件错误'
    for attempt in range(1, self.config.retry.max_retries + 2):
        self._wait(self._speeds_stable, self.config.capture.settle_timeout_s)
        result = evaluate_conditions(self._condition_sample(waypoint, gain),
                                     self.config.capture)
        if not result.ok:
            last_reason = result.reason
            self._emit('condition_failed', waypoint.name, attempt, reason=result.reason)
            if attempt <= self.config.retry.max_retries and result.next_gain is not None:
                gain = result.next_gain
                adjustments.append(result.reason)
                self._emit('condition_adjusted', waypoint.name, attempt,
                           exposure_gain=gain)
                continue
            if attempt <= self.config.retry.max_retries:
                self._wait(lambda: self._condition_sample(waypoint, gain).image_ready,
                           self.config.capture.image_timeout_s)
                continue
            break
        try:
            transform = self.tf_buffer.lookup_transform(
                self.config.frame_id, self.config.robot.base_frame, Time())
            with self._lock:
                image = self._image
            if image is None:
                raise ImageDataError('拍照时没有相机图像')
            relative_photo = Path('images') / f'{waypoint.name}.png'
            save_image_png(image, self.reporter.run_dir / relative_photo, gain)
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            actual_pose = {
                'frame_id': self.config.frame_id,
                'x': translation.x, 'y': translation.y,
                'orientation': {'x': rotation.x, 'y': rotation.y,
                                'z': rotation.z, 'w': rotation.w},
            }
            measurements = simulated_measurements(self.reporter.run_id, waypoint.name)
            point_result = {
                'name': waypoint.name, 'device': waypoint.device, 'status': 'succeeded',
                'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
                'actual_pose': actual_pose, 'timestamp': wall_time(),
                'photo': relative_photo.as_posix(), 'exposure_gain': gain,
                'effective_lux': result.effective_lux,
                'condition_adjustments': adjustments, 'measurements': measurements,
            }
            self.reporter.add_point_result(point_result)
            self._emit('photo_saved', waypoint.name, attempt, **point_result)
            return True
        except Exception as exc:
            last_reason = f'{type(exc).__name__}: {exc}'
            self._emit('capture_failed', waypoint.name, attempt, reason=last_reason)
    self.reporter.add_point_result({
        'name': waypoint.name, 'device': waypoint.device, 'status': 'skipped',
        'reason': last_reason, 'photo': None, 'measurements': None,
    })
    self._emit('point_skipped', waypoint.name, reason=last_reason)
    return False
```

实现时给 `_inspect` 的拍照失败单独保留一次重试；如果条件已成功而文件/TF 失败，下一次迭代重新检查条件。缺相机时不得生成模拟测量。

- [x] **Step 6: 实现总任务、返航和充电**

```python
def run_mission(self):
    if not self.nav_client.wait_for_server(
            timeout_sec=self.config.retry.server_wait_timeout_s):
        reason = '等待 /navigate_to_pose 超时'
        self._emit('run_failed', reason=reason)
        self.reporter.finish('failed', {
            'status': 'not_reached', 'battery_percent': None, 'reason': reason})
        return 'failed'
    for waypoint in self.config.waypoints:
        if self._stop_requested:
            return self._interrupt()
        self._emit('point_started', waypoint.name)
        navigated, reason = self._navigate_with_retry(waypoint)
        if navigated:
            self._inspect(waypoint)
        else:
            self.reporter.add_point_result({
                'name': waypoint.name, 'device': waypoint.device, 'status': 'skipped',
                'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
                'reason': reason, 'photo': None, 'measurements': None,
            })
    charging = {'status': 'not_reached', 'battery_percent': None}
    if self.config.charging_point is None:
        status = 'completed_with_skips' if any(
            r['status'] == 'skipped' for r in self.reporter.point_results) else 'succeeded'
        return self.reporter.finish(status, charging)['status']
    returned, return_reason = self._navigate_with_retry(self.config.charging_point)
    if not returned:
        charging['reason'] = return_reason
        self.reporter.finish('charge_failed', charging)
        return 'charge_failed'
    initial = self.config.charging.initial_percent
    self._emit('charging_started', self.config.charging_point.name,
               battery_percent=initial, simulated=True)
    for step in range(1, 6):
        if self._stop_requested:
            return self._interrupt()
        time.sleep(self.config.charging.duration_s / 5.0)
        percent = initial + (100.0 - initial) * step / 5.0
        self._emit('charging_progress', self.config.charging_point.name,
                   battery_percent=percent, simulated=True)
    charging = {'status': 'charged', 'battery_percent': 100.0, 'simulated': True}
    self._emit('charging_complete', self.config.charging_point.name, **charging)
    status = 'completed_with_skips' if any(
        r['status'] == 'skipped' for r in self.reporter.point_results) else 'succeeded'
    self.reporter.finish(status, charging)
    return status
```

`_interrupt()` 写 `interrupted` 事件和总结，返航点失败产生的 `point_skipped` 只能记为充电失败原因，不能混入 12 个巡检点的成功/跳过计数。

- [x] **Step 7: 运行业务集成测试和原状态机测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_patrol_client_integration.py src/ros2_demo_patrol/test/test_patrol_logic.py src/ros2_demo_patrol/test/test_conditions.py src/ros2_demo_patrol/test/test_image_io.py src/ros2_demo_patrol/test/test_reporting.py -q -p no:cacheprovider`

Expected: 全部 PASS；成功用例有真实 PNG、实际 TF 位姿和充电总结，失败用例无伪造照片/数据，返航失败无充电完成事件。

- [x] **Step 8: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/ros2_demo_patrol/patrol_client.py src/ros2_demo_patrol/test/test_patrol_client_integration.py
git commit -m "feat(patrol): complete autonomous inspection mission"
```

### Task 7: 在线体检、配置摘要和只读监控

**Files:**
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/patrol_preflight.py`
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/config_summary.py`
- Create: `src/ros2_demo_patrol/ros2_demo_patrol/patrol_monitor.py`
- Test: `src/ros2_demo_patrol/test/test_preflight.py`
- Test: `src/ros2_demo_patrol/test/test_monitor.py`

- [x] **Step 1: 写体检和监控失败测试**

体检测试仿照建图包 `test_pre_drive_check_node.py`，发布时钟、雷达、里程计、12 关节、地图和完整 TF，再增加：

```python
msg = Image(width=1, height=1, encoding='rgb8', step=3, data=b'\x00\x00\x00')
amcl = PoseWithCovarianceStamped()
amcl.header.frame_id = 'map'
self.action_server = ActionServer(
    self, NavigateToPose, '/navigate_to_pose', self._execute_nav)
```

验证数据齐全时 `run_check(timeout=10.0) == 0`；缺相机、缺 AMCL 或缺 action server 时 `run_check(timeout=1.0) == 1`。命令行测试必须覆盖：

```python
args = patrol_preflight.parse_args([
    '--timeout', '2', '--ros-args', '-r', '__node:=patrol_preflight'])
assert args.timeout == 2
```

监控测试发布一条 `/patrol/event` JSON 和 TF，断言格式化输出含点位、事件和 `x/y/yaw`，且监控节点没有发布者或 action client。

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_preflight.py src/ros2_demo_patrol/test/test_monitor.py -q -p no:cacheprovider`

Expected: FAIL，三个新模块不存在。

- [x] **Step 3: 实现在线体检**

复用建图包的判定函数：

```python
from ros2_demo_go2_mapping import check_rules
```

`PatrolPreflight` 收集与建图体检相同的时钟/雷达/里程计/关节/地图/TF，额外订阅 `/front_camera/image_raw` 与 `/amcl_pose`，并创建 `ActionClient(self, NavigateToPose, '/navigate_to_pose')`。`evaluate()` 返回：

```python
basic = [
    check_rules.clock_result(list(self.arrivals['clock'])),
    check_rules.scan_result(self.scan_msg, list(self.arrivals['scan'])),
    check_rules.odom_result(*(self.odom_frames or (None, None)), list(self.arrivals['odom'])),
    check_rules.joints_result(self.joint_count, list(self.arrivals['joints'])),
    check_rules.tf_result(self.tf_buffer.can_transform('base_scan', 'map', Time())),
    check_rules.map_result(self.map_msg),
]
extra = [
    CheckResult('相机', self.image_msg is not None,
                '已收到 640×480 或有效尺寸的巡检图像' if self.image_msg is not None
                else '未收到 /front_camera/image_raw'),
    CheckResult('AMCL', self.amcl_msg is not None,
                '已收到 map 初始定位' if self.amcl_msg is not None else '未收到 /amcl_pose'),
    CheckResult('Nav2', self.nav_client.server_is_ready(),
                '/navigate_to_pose 可用' if self.nav_client.server_is_ready()
                else '等待 /navigate_to_pose action server'),
]
return basic + extra
```

`CheckResult` 从 `ros2_demo_go2_mapping.check_rules` 导入。`run_check()` 使用私有 `rclpy.Context` 和同 context 的 executor，成功打印“巡检体检通过”，失败列出每项原因；`parse_args` 用 `remove_ros_args`。

- [x] **Step 4: 实现配置摘要**

`config_summary.py` 接受配置文件路径，调用 `load_patrol_config` 后打印：

```text
机器人：Go2；base_frame=base_footprint；camera_frame=front_camera
相机话题：/front_camera/image_raw
巡检点：12 个，设备：6 台
  machine_nw_left  (machine_nw)  x=-5.65 y=0.40 yaw=1.571 light=220 lux
  machine_nw_right (machine_nw)  x=-4.35 y=0.40 yaw=1.571 light=240 lux
充电点：charger  x=0.00 y=0.00 yaw=0.000
重试：每阶段最多 1 次；导航结果超时 120 s
拍照：停稳 0.03 m/s / 0.05 rad/s；图像超时 5 s；曝光 0.25–4.0，步长 0.5
充电：模拟 10 s，从 35% 到 100%
结果目录：patrol_results（PATROL_RESULTS_DIR 可覆盖）
```

实际代码遍历点位打印，不能把省略号写进程序输出。`main()` 返回 0，配置异常打印到 stderr 并返回 1。

- [x] **Step 5: 实现只读监控**

`patrol_monitor.py` 只创建 `/patrol/event` 订阅和 TF listener。事件回调打印时间、事件、点位、attempt、reason/photo/battery_percent；2 秒定时器查询 `map→base_footprint`，四元数转 yaw 后打印：

```text
12:01:02 photo_saved point=machine_nc_left attempt=2 photo=images/machine_nc_left.png
12:01:04 pose x=-0.65 y=0.40 yaw=89.8°
```

TF 暂不可用时每周期打印“等待 map→base_footprint”，不能抛 traceback 或发控制指令。

- [x] **Step 6: 运行测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_preflight.py src/ros2_demo_patrol/test/test_monitor.py -q -p no:cacheprovider`

Expected: 全部 PASS；健康检查快速成功，缺关键项等满短超时后失败，launch 附加参数不会导致退出码 2。

- [x] **Step 7: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/ros2_demo_patrol/patrol_preflight.py src/ros2_demo_patrol/ros2_demo_patrol/config_summary.py src/ros2_demo_patrol/ros2_demo_patrol/patrol_monitor.py src/ros2_demo_patrol/test/test_preflight.py src/ros2_demo_patrol/test/test_monitor.py
git commit -m "feat(patrol): add preflight and monitoring tools"
```

### Task 8: Nav2/一键 launch、脚本和安装接线

**Files:**
- Create: `src/ros2_demo_patrol/launch/navigation.launch.py`
- Create: `src/ros2_demo_patrol/launch/patrol.launch.py`
- Create: `src/ros2_demo_patrol/scripts/_common.sh`
- Create: `src/ros2_demo_patrol/scripts/00_selftest.sh`
- Create: `src/ros2_demo_patrol/scripts/01_start_sim.sh`
- Create: `src/ros2_demo_patrol/scripts/02_run_patrol.sh`
- Create: `src/ros2_demo_patrol/scripts/03_monitor.sh`
- Create: `src/ros2_demo_patrol/scripts/04_record_bag.sh`
- Create: `src/ros2_demo_patrol/scripts/05_cleanup.sh`
- Modify: `src/ros2_demo_patrol/setup.py`
- Modify: `src/ros2_demo_patrol/package.xml`
- Test: `src/ros2_demo_patrol/test/test_package_contract.py`
- Test: `src/ros2_demo_patrol/test/test_scripts.py`

- [x] **Step 1: 写安装与脚本失败测试**

包契约测试断言：

```python
def test_patrol_launch_uses_go2_sim_map_and_rewritten_frames():
    nav_source = (PKG / 'launch/navigation.launch.py').read_text()
    patrol_source = (PKG / 'launch/patrol.launch.py').read_text()
    assert "'robot_base_frame': 'base_footprint'" in nav_source
    assert "'robot_radius': 0.35" in nav_source
    assert "ros2_demo_go2_mapping" in patrol_source
    assert "'sim.launch.py'" in patrol_source
    assert "factory_20x15.yaml" in patrol_source
    assert "patrol_preflight" in patrol_source


def test_setup_installs_all_runtime_resources_and_entries():
    setup_source = (PKG / 'setup.py').read_text()
    for resource in ('launch/*.py', 'config/*.yaml', 'scripts/*.sh'):
        assert resource in setup_source
    for entry in ('patrol_client', 'patrol_preflight', 'patrol_monitor', 'config_summary'):
        assert entry in setup_source
```

脚本测试逐个运行 `bash -n`，`--help` 必须返回 0 且不 source ROS；检查自测包含构建、pytest、map_check、`--show-args`，启动/巡检脚本使用 `exec` 转发信号，录包含相机和 `/patrol/event`。

- [x] **Step 2: 确认失败**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_package_contract.py src/ros2_demo_patrol/test/test_scripts.py -q -p no:cacheprovider`

Expected: FAIL，launch 和脚本文件不存在。

- [x] **Step 3: 实现导航 launch**

`navigation.launch.py` 使用与 `tb3_navigation.launch.py` 相同的 `nav2_bringup/bringup_launch.py`，默认参数来自 `ros2_demo_navigation/config/nav2_params.yaml`，关键重写为：

```python
configured_params = RewrittenYaml(
    source_file=params_file,
    param_rewrites={
        'robot_base_frame': 'base_footprint',
        'base_frame': 'base_footprint',
        'robot_radius': 0.35,
        'initial_pose.x': initial_pose_x,
        'initial_pose.y': initial_pose_y,
        'initial_pose.yaw': initial_pose_yaw,
    },
    convert_types=True,
)
```

`use_composition` 沿用现有 PythonExpression 转换，默认 false；传 `slam: False`、`use_localization: True`、`autostart` 和 map。声明 `map/params_file/use_sim_time/autostart/use_composition/initial_pose_*` 参数，不复制整份 Nav2 YAML。

- [x] **Step 4: 实现总 launch**

`patrol.launch.py`：

- 默认 map 为 `get_package_share_directory('ros2_demo_go2_mapping')/maps/factory_20x15.yaml`；
- include Go2 `sim.launch.py`，转发 `world/headless/use_sim_time/x/y/z/yaw`；
- include 本包 `navigation.launch.py`，转发地图、参数和初始位姿；
- RViz 复用 `ros2_demo_go2_mapping/rviz/mapping.rviz`；
- 启动 `patrol_preflight --timeout 90`；
- 默认 `headless=false`、`use_rviz=true`，支持 `--show-args`，不在 import 阶段展开世界或创建临时文件。

- [x] **Step 5: 实现公共脚本和六个入口**

`_common.sh` 计算 `PATROL_PKG_DIR/PATROL_WS_ROOT`，source 建图 `_common.sh` 复用环境和进程函数，然后追加巡检/Nav2 进程模式：

```bash
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|patrol_client|patrol_preflight|patrol_monitor|nav2_|map_server|amcl|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother"
PATROL_CONFIG="$PATROL_PKG_DIR/config/go2_factory_20x15.yaml"
PATROL_MAP="$PATROL_WS_ROOT/src/ros2_demo_go2_mapping/maps/factory_20x15.yaml"
```

脚本行为：

- `00_selftest.sh [--no-build]`：加载环境、检查残留；`colcon build --symlink-install --packages-up-to ros2_demo_patrol`；跑 patrol 与 go2_mapping pytest；`tools/map_check.py "$PATROL_MAP" --waypoints "$PATROL_CONFIG"`；`python3 -m ros2_demo_patrol.config_summary "$PATROL_CONFIG"`；两个 launch `--show-args`；检查安装资源。所有中文变量拼接使用 `${var}`。
- `01_start_sim.sh [--headless] [--no-rviz] [-- <launch参数>]`：无残留检查后 `exec ros2 launch ros2_demo_patrol patrol.launch.py map:="$PATROL_MAP" "headless:=$HEADLESS" "use_rviz:=$USE_RVIZ" ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}`。
- `02_run_patrol.sh [--skip-precheck]`：默认先 `ros2 run ros2_demo_patrol patrol_preflight --timeout 30`，通过后 `exec ros2 run ros2_demo_patrol patrol_client`；`--skip-precheck` 仅供排障，帮助中必须明确它会跳过安全门槛。
- `03_monitor.sh`：`exec ros2 run ros2_demo_patrol patrol_monitor`。
- `04_record_bag.sh`：录到 `bags/go2_factory20x15_patrol_<时间戳>`，关键话题 `/scan /odom /tf /front_camera/image_raw /patrol/event`，可选 `/clock /tf_static /map /cmd_vel /amcl_pose /joint_states`；EXIT trap 用 `ros2 bag info` 验证关键话题计数。
- `05_cleanup.sh [--kill] [--force]`：默认只列残留；显式 kill 才调用复用的停止函数，并打印巡检启动/巡检/监控/录包残余。

`setup.py` 安装 launch/config/scripts，新增 entry points：

```python
'patrol_client = ros2_demo_patrol.patrol_client:main',
'patrol_preflight = ros2_demo_patrol.patrol_preflight:main',
'patrol_monitor = ros2_demo_patrol.patrol_monitor:main',
'config_summary = ros2_demo_patrol.config_summary:main',
'patrol_through_poses = ros2_demo_patrol.patrol_through_poses:main',
```

`package.xml` 增加运行依赖：`sensor_msgs`、`nav_msgs`、`tf2_ros`、`ros2_demo_go2_mapping`、`ros2_demo_navigation`、`nav2_bringup`、`rviz2`；保留原依赖，不添加 Pillow/OpenCV。

- [x] **Step 6: 运行脚本契约与语法检查**

Run: `python3 -m pytest src/ros2_demo_patrol/test/test_package_contract.py src/ros2_demo_patrol/test/test_scripts.py -q -p no:cacheprovider`

Expected: 全部 PASS，所有 `--help` 不需要 ROS 环境。

Run: `for f in src/ros2_demo_patrol/scripts/*.sh; do bash -n "$f" || exit 1; done`

Expected: 无输出，退出码 0。

- [x] **Step 7: 构建并检查 launch 安装接线**

Run: `colcon build --symlink-install --packages-up-to ros2_demo_patrol`

Expected: `Summary: ... finished`，0 个包失败。

Run: `source /opt/homebrew/opt/ros2-jazzy/setup.bash && source install/setup.bash && ros2 launch ros2_demo_patrol navigation.launch.py --show-args && ros2 launch ros2_demo_patrol patrol.launch.py --show-args`

Expected: 两个 launch 都列出地图、仿真、RViz 和体检参数，退出码 0；此命令不启动仿真。

- [x] **Step 8: Commit（仅用户要求时）**

```bash
git add src/ros2_demo_patrol/launch src/ros2_demo_patrol/scripts src/ros2_demo_patrol/setup.py src/ros2_demo_patrol/package.xml src/ros2_demo_patrol/test/test_package_contract.py src/ros2_demo_patrol/test/test_scripts.py
git commit -m "feat(patrol): add one-command Go2 patrol workflows"
```

### Task 9: 流程文档与全量回溯验证

**Files:**
- Write: `docs/patrol/patrol.md`
- Modify if verification exposes a mismatch: only the responsible implementation/test file from Tasks 1–8

- [x] **Step 1: 写 patrol.md**

结构严格参照 `docs/mapping/mapping.md`：一页流程、开工前、巡检步骤、命令速查、验收结果与待确认、排障速查、改东西时改哪里。内容只写：

1. `00_selftest.sh` 做什么、最后标志；
2. T1 `01_start_sim.sh`，看到巡检体检通过再继续；
3. T3 `03_monitor.sh` 和可选 T4 `04_record_bag.sh`；
4. T2 `02_run_patrol.sh` 自动完成 12 点、偏暗点调曝光、失败重试/跳过、返航充电；
5. `patrol_results/<run_id>/` 的照片、JSONL、summary 查看方式；
6. 正常结束、带跳过结束、充电失败和 Ctrl-C 的不同结果；
7. 收尾 `05_cleanup.sh`，默认检查，`--kill` 才停止；
8. 地图/机器人/点位/Nav2/条件/输出目录分别改哪个文件；
9. 明确“构建和自动化已通过；Gazebo 实际导航、相机视野、RViz 和完整充电流程待用户实跑”，不得预写仿真已验收。

- [x] **Step 2: 运行一键自测**

Run: `bash src/ros2_demo_patrol/scripts/00_selftest.sh`

Expected: 构建 0 错误；巡检包、Go2 建图包全部测试通过；正式地图 12 点全部空闲；打印地图、机器人、点位和核心参数；两个 launch 参数可读；最后输出“自测通过”。不启动 Gazebo。

- [x] **Step 3: 独立重跑完整相关测试**

Run: `python3 -m pytest src/ros2_demo_patrol/test src/ros2_demo_go2_mapping/test src/ros2_demo_mapping/test src/ros2_demo_description/test -q -p no:cacheprovider`

Expected: 全部 PASS，无 skip 新增失败用例、无放宽原断言。若有失败，按调试协议先复现和定位，只修根因后重跑。

- [x] **Step 4: 检查代码纪律与接线**

Run: `python3 -I - <<'PY'
from pathlib import Path
roots = [Path('src/ros2_demo_patrol/ros2_demo_patrol')]
for root in roots:
    for path in root.glob('*.py'):
        lines = len(path.read_text(encoding='utf-8').splitlines())
        print(f'{path}: {lines}')
        assert lines <= 500, path
PY`

Expected: 所有模块 ≤500 行。再核对 `setup.py` entry points、launch Node、脚本调用和测试使用同一模块名；地图、相机、点位、输出目录均从配置或环境读取，无硬编码端口/密钥。

- [x] **Step 5: 对照设计逐项验收**

逐项确认：6×2 点、充电点独立、逐点导航、每阶段一次重试、条件调整、真实 PNG、实际位姿、模拟测量、跳过续航、返航、模拟充电、事件监控、录包、四终端流程、文档。检查新建文件不是空实现，配置被客户端实际加载，入口均被安装，报告保存函数在成功路径调用。

- [x] **Step 6: Commit（仅用户要求时）**

```bash
git add docs/patrol/patrol.md docs/superpowers/specs/2026-12-14-go2-factory-patrol-design.md docs/superpowers/plans/2026-12-14-go2-factory-patrol.md
git commit -m "docs(patrol): document Go2 factory inspection workflow"
```

