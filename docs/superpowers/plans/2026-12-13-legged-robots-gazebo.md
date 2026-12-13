# Legged Robots Gazebo Harmonic Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在现有 ROS 2 Jazzy/Gazebo Harmonic 工作空间中实现 Go2、固定基座 PF_TRON1A、Lite3 的统一位置控制仿真，并完成真实验证。

**Architecture:** 新增 `ros2_demo_description` 保存轻量适配后的官方静态 URDF、mesh、控制器与模型清单；现有 bringup 包增加一个统一 launch。每款机器人使用 `gz_ros2_control`、`JointGroupPositionController`、独立命名空间和原生 IMU，控制器激活后自动发布站姿；TB3 文件不改。

**Tech Stack:** ROS 2 Jazzy、Gazebo Harmonic、Xacro/URDF、`gz_ros2_control`、ros2_controllers、launch、pytest、PyYAML。

---

## 文件结构

- `src/ros2_demo_description/robots/<robot>/model.urdf`：官方静态 URDF 的轻量适配副本。
- `src/ros2_demo_description/robots/<robot>/robot.urdf.xacro`：只增加 `ros2_control`、Harmonic 插件和 IMU；TRON1 另加条件固定基座。
- `src/ros2_demo_description/robots/<robot>/{dae,meshes}/`：官方 mesh。
- `src/ros2_demo_description/robots/<robot>/{LICENSE,SOURCE.md}`：许可证、上游 commit、修改记录。
- `src/ros2_demo_description/config/{robots,go2_controllers,tron1_controllers,lite3_controllers}.yaml`：启动清单、站姿与控制器关节顺序。
- `src/ros2_demo_description/test/test_model_descriptions.py`：逐模型增加的静态测试。
- `src/ros2_demo_bringup/launch/legged_gazebo.launch.py`：世界展开、Gazebo、spawn、控制器、IMU/clock 桥和站姿命令。
- `docs/legged_robots_runbook.md`：实际命令、输出、截图路径和限制。

上游固定版本：Go2 `42af0795621533717003885bdcbe1c88266a1ce4`；TRON1 `106a2c6b9549fc9d0d9728d3468ecade141a9991`；Lite3 `d87167d022441480821c5b952781b51ff7521b4c`。不得执行上游脚本或把上游 catkin 包直接放进 colcon。

### Task 1: Go2 与公共骨架

**Files:** 创建上述公共文件及 `go2` 文件；修改 `src/ros2_demo_bringup/{CMakeLists.txt,package.xml}`；创建运行手册。

- [ ] **Step 1: 写 Go2 失败测试**

创建 `test/test_model_descriptions.py`，后续任务复用其中辅助函数并追加参数，不跳过未实现模型：

```python
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CASES = {
    'go2': {
        'joints': [f'{leg}_{joint}_joint' for leg in ('FL', 'FR', 'RL', 'RR')
                   for joint in ('hip', 'thigh', 'calf')],
        'base': 'base', 'imu': 'imu',
    },
}

def expand(robot, *args):
    path = PKG / 'robots' / robot / 'robot.urdf.xacro'
    proc = subprocess.run(
        ['xacro', str(path), f'robot_namespace:={robot}', *args],
        capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    return ET.fromstring(proc.stdout)

def joints(root):
    return [j.get('name') for j in root.findall('joint')
            if j.get('type') in ('revolute', 'continuous', 'prismatic')]

@pytest.mark.parametrize('robot', list(CASES))
def test_model_and_controller_contract(robot, tmp_path):
    case = CASES[robot]
    root = expand(robot)
    assert joints(root) == case['joints']
    assert root.find(f"link[@name='{case['base']}']") is not None
    assert root.find(f"gazebo[@reference='{case['imu']}']/sensor[@type='imu']") is not None
    assert not root.findall(".//plugin[@name='gazebo_ros_control']")
    plugin = root.find(".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
    assert plugin is not None
    assert plugin.findtext('ros/namespace') == robot
    assert plugin.findtext('parameters').endswith(f'config/{robot}_controllers.yaml')
    for mesh in root.iter('mesh'):
        prefix = 'package://ros2_demo_description/'
        assert mesh.get('filename').startswith(prefix)
        assert (PKG / mesh.get('filename')[len(prefix):]).is_file()
    for inertia in root.iter('inertia'):
        assert all(float(inertia.get(k)) > 0 for k in ('ixx', 'iyy', 'izz'))
    config = yaml.safe_load((PKG / 'config' / f'{robot}_controllers.yaml').read_text())
    assert config['position_controller']['ros__parameters']['joints'] == case['joints']
    manifest = yaml.safe_load((PKG / 'config' / 'robots.yaml').read_text())
    assert len(manifest[robot]['stand_positions']) == len(case['joints'])
    urdf = tmp_path / f'{robot}.urdf'
    urdf.write_text(ET.tostring(root, encoding='unicode'))
    checked = subprocess.run(['check_urdf', str(urdf)], capture_output=True, text=True)
    assert checked.returncode == 0, checked.stdout + checked.stderr

@pytest.mark.parametrize('robot', list(CASES))
def test_source_provenance(robot):
    source = (PKG / 'robots' / robot / 'SOURCE.md').read_text()
    assert re.search(r'\b[0-9a-f]{40}\b', source)
    assert (PKG / 'robots' / robot / 'LICENSE').is_file()
```

- [ ] **Step 2: 确认测试先失败**

运行 `python3.11 -I -m pytest src/ros2_demo_description/test/test_model_descriptions.py -q`；预期因模型文件不存在而 FAIL，不能先降低断言。

- [ ] **Step 3: 导入并最小修改 Go2 静态 URDF**

从固定 commit 稀疏克隆到新的 `/tmp` 空目录。复制 `robots/go2_description/urdf/go2_description.urdf` 为 `robots/go2/model.urdf`，复制整个 `dae/` 和根 `LICENSE`。用 `python3.11 -I` 的 ElementTree 完成且只完成这些转换：

```python
for mesh in root.iter('mesh'):
    mesh.set('filename', mesh.get('filename').replace(
        'package://go2_description/dae/',
        'package://ros2_demo_description/robots/go2/dae/'))
for name in ('imu', 'radar'):
    inertia = root.find(f"link[@name='{name}']/inertial/inertia")
    if inertia is not None:
        for key in ('ixx', 'iyy', 'izz'):
            if float(inertia.get(key)) == 0:
                inertia.set(key, '1e-6')
```

`SOURCE.md` 写明上游 URL、上述 commit、原路径、mesh 包路径重写，以及 `imu/radar` 零主惯性改为 `1e-6`；不得使用缺少 `trunk.dae` 的旧 Xacro。

- [ ] **Step 4: 添加 Go2 Xacro 与控制器**

`robot.urdf.xacro` 的根节点带 `xmlns:xacro`，先 `<xacro:include filename="$(find ros2_demo_description)/robots/go2/model.urdf"/>`，再定义并调用：

```xml
<xacro:arg name="robot_namespace" default="go2"/>
<xacro:macro name="position_joint" params="name initial">
  <joint name="${name}">
    <command_interface name="position"/>
    <state_interface name="position"><param name="initial_value">${initial}</param></state_interface>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>
</xacro:macro>
<xacro:macro name="leg" params="prefix">
  <xacro:position_joint name="${prefix}_hip_joint" initial="0.0"/>
  <xacro:position_joint name="${prefix}_thigh_joint" initial="0.9"/>
  <xacro:position_joint name="${prefix}_calf_joint" initial="-1.8"/>
</xacro:macro>
<ros2_control name="GazeboSimSystem" type="system">
  <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  <xacro:leg prefix="FL"/><xacro:leg prefix="FR"/>
  <xacro:leg prefix="RL"/><xacro:leg prefix="RR"/>
</ros2_control>
<gazebo reference="imu">
  <sensor name="imu_sensor" type="imu">
    <always_on>true</always_on><update_rate>100</update_rate>
    <topic>/$(arg robot_namespace)/imu/data</topic>
  </sensor>
</gazebo>
<gazebo>
  <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
    <ros><namespace>$(arg robot_namespace)</namespace></ros>
    <parameters>$(find ros2_demo_description)/config/go2_controllers.yaml</parameters>
  </plugin>
</gazebo>
```

`go2_controllers.yaml`：

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    position_controller:
      type: position_controllers/JointGroupPositionController
position_controller:
  ros__parameters:
    joints: [FL_hip_joint, FL_thigh_joint, FL_calf_joint,
             FR_hip_joint, FR_thigh_joint, FR_calf_joint,
             RL_hip_joint, RL_thigh_joint, RL_calf_joint,
             RR_hip_joint, RR_thigh_joint, RR_calf_joint]
```

`robots.yaml` 的 Go2 条目：`model: robots/go2/robot.urdf.xacro`、`controllers: config/go2_controllers.yaml`、`base_link: base`、`spawn_z: 0.35`、`fixed_base: false`；`stand_positions` 按上述关节顺序为四组 `[0.0, 0.9, -1.8]`。

- [ ] **Step 5: 添加包配置和统一 launch**

`ros2_demo_description` 使用 `ament_cmake`，安装 `robots/`、`config/`，测试依赖 `ament_cmake_pytest`、`python3-pytest`、`python3-yaml`；`BUILD_TESTING` 中用 `ament_add_pytest_test(test_model_descriptions test/test_model_descriptions.py)`。bringup 增加执行依赖 `gz_ros2_control`、`controller_manager`、`position_controllers`、`joint_state_broadcaster`、`ros_gz_bridge`、`python3-yaml`、`rviz2`，继续安装整个 `launch/`。

`legged_gazebo.launch.py` 必须实现以下完整行为，单文件保持 500 行内：

```python
def _setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    desc = get_package_share_directory('ros2_demo_description')
    with open(os.path.join(desc, 'config', 'robots.yaml')) as stream:
        manifest = yaml.safe_load(stream)
    if robot not in manifest:
        raise RuntimeError(f'robot must be one of {sorted(manifest)}, got {robot!r}')
    settings = manifest[robot]
    model = os.path.join(desc, settings['model'])
    controllers = os.path.join(desc, settings['controllers'])
    for path in (model, controllers, LaunchConfiguration('world').perform(context)):
        if not os.path.isfile(path):
            raise RuntimeError(f'required file does not exist: {path}')
    z_pose = LaunchConfiguration('z_pose').perform(context) or str(settings['spawn_z'])
    fd, world_sdf = tempfile.mkstemp(prefix=f'ros2_demo_{robot}_', suffix='.sdf')
    os.close(fd)
    headless = LaunchConfiguration('headless')
    expand = ExecuteProcess(cmd=['xacro', '-o', world_sdf,
                                 ['headless:=', headless],
                                 LaunchConfiguration('world')])
    description_cmd = ['xacro ', model, f' robot_namespace:={robot}']
    if robot == 'tron1':
        fixed = LaunchConfiguration('fixed_base').perform(context)
        description_cmd.append(f" fixed_base:={fixed or settings['fixed_base']}")
    description = Command(description_cmd)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               namespace=robot, output='screen',
               parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                            'robot_description': description}],
               remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    spawn = Node(package='ros_gz_sim', executable='create', namespace=robot,
                 output='screen', arguments=[
                     '-topic', 'robot_description', '-name', robot,
                     '-allow_renaming', 'false',
                     '-x', LaunchConfiguration('x_pose'),
                     '-y', LaunchConfiguration('y_pose'),
                     '-z', z_pose,
                     '-Y', LaunchConfiguration('yaw')])
    gz = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros2_demo_bringup'), 'launch', 'gz_split.launch.py')),
        launch_arguments={'world': world_sdf,
                          'gui': PythonExpression(["'false' if '", headless,
                                                   "'.lower() == 'true' else 'true'"])}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             f'/{robot}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU'])
    manager = f'/{robot}/controller_manager'
    js = Node(package='controller_manager', executable='spawner', output='screen',
              arguments=['joint_state_broadcaster', '-c', manager,
                         '--controller-manager-timeout', '60'])
    position = Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=['position_controller', '-c', manager,
                               '--param-file', controllers,
                               '--controller-manager-timeout', '60'])
    stand = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once',
        f'/{robot}/position_controller/commands', 'std_msgs/msg/Float64MultiArray',
        yaml.safe_dump({'data': settings['stand_positions']}, default_flow_style=True)],
        output='screen')
    rviz = Node(package='rviz2', executable='rviz2', namespace=robot,
                arguments=['-f', settings['base_link']],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
                condition=IfCondition(PythonExpression([
                    "'", LaunchConfiguration('use_rviz'), "'.lower() == 'true'"])))
    def cleanup(_):
        if os.path.exists(world_sdf):
            os.remove(world_sdf)
        return []
    return [expand, RegisterEventHandler(OnProcessExit(target_action=expand,
        on_exit=[gz, rsp, spawn, bridge, rviz])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[js])),
        RegisterEventHandler(OnProcessExit(target_action=js, on_exit=[position])),
        RegisterEventHandler(OnProcessExit(target_action=position, on_exit=[stand])),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]
```

入口函数完整写法如下；其余导入与现有 launch 一致，另加 `yaml`。不得修改 `gz_split.launch.py` 或任何 `tb3_*.launch.py`。

```python
def generate_launch_description():
    bringup = get_package_share_directory('ros2_demo_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='go2'),
        DeclareLaunchArgument('world', default_value=os.path.join(
            bringup, 'worlds', 'factory_12x10.sdf.xacro')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('z_pose', default_value=''),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('fixed_base', default_value=''),
        OpaqueFunction(function=_setup),
    ])
```

- [ ] **Step 6: 构建、静态测试与 Go2 实测**

运行：

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
colcon build --symlink-install --packages-select ros2_demo_description ros2_demo_bringup
source install/setup.zsh
colcon test --packages-select ros2_demo_description ros2_demo_bringup
colcon test-result --verbose
ROS_DOMAIN_ID=42 ros2 launch ros2_demo_bringup legged_gazebo.launch.py \
  robot:=go2 headless:=true use_rviz:=false
```

另开同源终端，先 `ROS_DOMAIN_ID=42 ros2 daemon stop`，再运行 `ROS_DOMAIN_ID=42 ros2 control list_controllers -c /go2/controller_manager`、`ros2 topic echo --once /go2/joint_states`、`ros2 topic hz /go2/imu/data`。预期两个控制器 active、12 个正确关节、位置与四组 `[0,0.9,-1.8]` 的误差均 `<0.05 rad`、IMU 持续发布。再以 `headless:=false` 启动，连续观察 10 秒并截图，确认不倾倒；失败时按调试协议先复现和定位，不通过固定基座伪造 Go2 站立。

- [ ] **Step 7: 记录并原子提交 Go2**

运行手册记录实际命令、构建/测试/topic 输出、截图和限制。只 stage 本任务文件，提交 `feat(description): 接入 Go2 Harmonic 位置控制仿真`，末尾添加规定的 Co-Authored-By 行。

### Task 2: PF_TRON1A 固定基座

**Files:** 增加 `robots/tron1/`、`config/tron1_controllers.yaml`；修改 `robots.yaml`、测试和运行手册。

- [ ] **Step 1: 追加失败测试并确认失败**

在 `CASES` 加 `tron1`，关节严格为 `[abad_L_Joint, hip_L_Joint, knee_L_Joint, abad_R_Joint, hip_R_Joint, knee_R_Joint]`，`base=base_Link`、`imu=limx_imu`。增加：

```python
def test_tron1_fixed_base_default_and_override():
    fixed = expand('tron1')
    joint = fixed.find("joint[@name='base_static_Joint']")
    assert joint is not None and joint.get('type') == 'fixed'
    assert joint.findtext('parent').strip() == 'world'
    assert joint.findtext('child').strip() == 'base_Link'
    released = expand('tron1', 'fixed_base:=false')
    assert released.find("joint[@name='base_static_Joint']") is None
```

运行 pytest，预期因 TRON1 文件不存在而 FAIL。

- [ ] **Step 2: 导入与适配 TRON1**

从固定 commit 复制 `pointfoot/PF_TRON1A/urdf/robot.urdf` 和 `meshes/`。ElementTree 删除 `model.urdf` 根下全部旧 `<gazebo>` 标签，把 `package://robot_description/pointfoot/PF_TRON1A/meshes/` 改为 `package://ros2_demo_description/robots/tron1/meshes/`；不改关节大小写。`SOURCE.md` 记录这两项修改及 Apache-2.0 许可证。

- [ ] **Step 3: 添加固定基座、控制接口和配置**

Xacro 包含 `model.urdf`，声明 `robot_namespace=tron1`、`fixed_base=true`：

```xml
<xacro:if value="$(arg fixed_base)">
  <link name="world"/>
  <joint name="base_static_Joint" type="fixed">
    <origin rpy="0 0 0" xyz="0 0 0.3"/>
    <parent link="world"/><child link="base_Link"/>
  </joint>
</xacro:if>
```

在 Xacro 中加入完整位置接口，宏定义与公共接口字段保持一致：

```xml
<xacro:macro name="position_joint" params="name">
  <joint name="${name}">
    <command_interface name="position"/>
    <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
    <state_interface name="velocity"/><state_interface name="effort"/>
  </joint>
</xacro:macro>
<ros2_control name="GazeboSimSystem" type="system">
  <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  <xacro:position_joint name="abad_L_Joint"/><xacro:position_joint name="hip_L_Joint"/>
  <xacro:position_joint name="knee_L_Joint"/><xacro:position_joint name="abad_R_Joint"/>
  <xacro:position_joint name="hip_R_Joint"/><xacro:position_joint name="knee_R_Joint"/>
</ros2_control>
```

IMU 引用 `limx_imu`，插件参数为 `$(find ros2_demo_description)/config/tron1_controllers.yaml`。控制器文件完整内容：

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    position_controller:
      type: position_controllers/JointGroupPositionController
position_controller:
  ros__parameters:
    joints: [abad_L_Joint, hip_L_Joint, knee_L_Joint,
             abad_R_Joint, hip_R_Joint, knee_R_Joint]
```

`robots.yaml` 加 `tron1`，`model: robots/tron1/robot.urdf.xacro`、`controllers: config/tron1_controllers.yaml`、`base_link: base_Link`、`spawn_z: 0.0`、`fixed_base: true`、`stand_positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]`。

- [ ] **Step 4: 回归与 TRON1 实测**

重跑构建和全部包测试；再以 domain 42 启动 `robot:=tron1 headless:=true use_rviz:=false`。验证控制器 active、6 关节、IMU 持续发布，发送一组仍在关节限位内的非零小幅位置（每条腿 hip 取 `0.1`，其余保持 `0.0`），轮询到误差 `<0.05 rad`。确认 `base_static_Joint` 存在；记录只能声明“固定基座关节控制通过”，不得声明站立或平衡通过。Go2 静态测试也必须继续通过。

- [ ] **Step 5: 原子提交 TRON1**

只 stage 本任务文件，提交 `feat(description): 接入 TRON1 固定基座关节仿真`，添加规定的 Co-Authored-By 行。

### Task 3: Lite3 自由站立

**Files:** 增加 `robots/lite3/`、`config/lite3_controllers.yaml`；修改 `robots.yaml`、测试和运行手册。

- [ ] **Step 1: 追加失败测试并确认失败**

在 `CASES` 加 `lite3`：关节按 `FL、FR、HL、HR` 排列，每腿依次 `HipX_joint、HipY_joint、Knee_joint`，`base=TORSO`、`imu=IMU_LINK`。运行 pytest，预期因 Lite3 文件不存在而 FAIL。

- [ ] **Step 2: 导入与适配 Lite3**

从固定 commit 复制 `Lite3/urdf/Lite3.urdf` 和 `Lite3/urdf/meshes/`。把每个 `./meshes/` 改为 `package://ros2_demo_description/robots/lite3/meshes/`；将 `FL_FOOT、FR_FOOT、HL_FOOT、HR_FOOT` 的零 `ixx/iyy/izz` 改为 `1e-6`。`SOURCE.md` 记录上游 BSD-3-Clause、commit 和这两项修改。

- [ ] **Step 3: 添加控制接口与站姿**

Xacro 包含静态 URDF，并加入以下完整接口；`position_joint` 宏的字段与 Task 2 代码相同，但带 `initial` 参数：

```xml
<xacro:macro name="leg" params="prefix">
  <xacro:position_joint name="${prefix}_HipX_joint" initial="0.0"/>
  <xacro:position_joint name="${prefix}_HipY_joint" initial="-0.9"/>
  <xacro:position_joint name="${prefix}_Knee_joint" initial="1.8"/>
</xacro:macro>
<ros2_control name="GazeboSimSystem" type="system">
  <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  <xacro:leg prefix="FL"/><xacro:leg prefix="FR"/>
  <xacro:leg prefix="HL"/><xacro:leg prefix="HR"/>
</ros2_control>
```

IMU 引用 `IMU_LINK`，插件参数为 `$(find ros2_demo_description)/config/lite3_controllers.yaml`。控制器文件的 `position_controller.ros__parameters.joints` 完整写为 `[FL_HipX_joint, FL_HipY_joint, FL_Knee_joint, FR_HipX_joint, FR_HipY_joint, FR_Knee_joint, HL_HipX_joint, HL_HipY_joint, HL_Knee_joint, HR_HipX_joint, HR_HipY_joint, HR_Knee_joint]`；其余字段为 `update_rate: 100`、`joint_state_broadcaster/JointStateBroadcaster` 和 `position_controllers/JointGroupPositionController`。`robots.yaml` 加 `lite3`，`model: robots/lite3/robot.urdf.xacro`、`controllers: config/lite3_controllers.yaml`、`base_link: TORSO`、`spawn_z: 0.35`、`fixed_base: false`，站姿为四组 `[0.0, -0.9, 1.8]`。

- [ ] **Step 4: 全量回归与 Lite3 实测**

重跑构建、全部静态测试和 Go2/TRON1 冒烟，确保没有回归。Lite3 以 domain 42 headless 启动，验证控制器 active、12 关节、IMU、位置误差 `<0.05 rad`；再以 GUI 连续观察 10 秒并截图，确认不倾倒。若物理不稳定，先检查零惯性修复是否生效、初始关节方向/限位和出生高度，一次只改一处；连续三次失败则停止并报告。

- [ ] **Step 5: 最终核对并原子提交 Lite3**

对照设计逐项检查：三模型统一 launch、TB3 diff 为空、来源与许可证齐全、无行走/Nav2/实机伪功能。运行 `git diff --check`、`colcon test-result --verbose`，把真实输出写入运行手册。只 stage 本任务文件，提交 `feat(description): 接入 Lite3 Harmonic 位置控制仿真`，添加规定的 Co-Authored-By 行。

## 完成判定

只有三次模型提交中的自动测试全部通过、Go2/Lite3 自由站立和 TRON1 固定基座均有实测证据时才报告完成。若仅完成静态接入而运行时未通过，必须明确列出失败模型、实际错误和已尝试假设，不能用构建成功替代功能验收。
