# Go2、TRON1、Lite3 接入 Gazebo Harmonic 设计

- 日期：2026-12-13
- 状态：Go2 代码与配置已实施，最终运行验收未做；TRON1、Lite3 按用户要求暂停
- 目标环境：macOS、ROS 2 Jazzy、Gazebo Harmonic、现有 `ros2-demo` colcon 工作空间

> 2026-12-13 实施变更：Go2 不再采用下文原定的 `gz_ros2_control` 位置控制方案。对照实验确认本机该路径使用 `JointVelocityCmd` 时 Go2 与官方 cart 示例均出现 IMU `NaN`，用户已批准改用 Gazebo 原生 `JointPositionController`。当前接口、关节状态桥接和验证状态以 `docs/legged_robots_runbook.md` 为准；下文保留原始选型与后续两款机器人的计划，不代表已完成实现。

## 1. 目标与边界

将以下三款机器人接入现有 Gazebo 项目：

- 宇树 Unitree Go2：12 个驱动关节，位置控制站立。
- 逐际动力 LimX PF_TRON1A：6 个驱动关节，固定基座的空中关节调试。
- 云深处 DEEP Robotics Lite3：12 个驱动关节，位置控制站立。

三款机器人统一使用 Gazebo Harmonic、`gz_ros2_control` 和 ROS 2 Jazzy。每次只启动一款，通过 `robot:=go2|tron1|lite3` 选择。

本阶段明确不包含：

- `/cmd_vel` 行走、自动步态、主动平衡或强化学习；
- Nav2 建图、定位与导航；
- 三款机器人同时启动；
- 实机 SDK、实机部署；
- 对现有 TB3 启动链和公开启动参数的修改。

TRON1 点足版没有踝关节，仅靠位置控制不能稳定站立。固定基座只用于验证模型和关节控制，不能作为无支撑站立或平衡成功的证据。

## 2. 官方资源与选型理由

| 机器人 | 采用的官方资源 | 已确认的情况 | 本项目用法 |
|---|---|---|---|
| Go2 | [`unitreerobotics/unitree_ros`](https://github.com/unitreerobotics/unitree_ros) 中的 `robots/go2_description` | 有 URDF/Xacro、mesh 和旧 Gazebo 控制配置；原项目面向 ROS 1 / Gazebo Classic | 只提取描述资源，控制层迁移到 `gz_ros2_control` |
| TRON1 | [`limxdynamics/tron1-robot-description`](https://github.com/limxdynamics/tron1-robot-description) | `pointfoot/PF_TRON1A` 有 URDF、Xacro、MJCF、STL mesh 和 `ros2_control` 相关 Xacro；Apache-2.0 | 使用 PF_TRON1A 描述资源，自行提供 Jazzy/Harmonic 控制器配置 |
| TRON1 控制参考 | [`limxdynamics/tron1-gazebo-ros2`](https://github.com/limxdynamics/tron1-gazebo-ros2) | 官方说明面向 Ubuntu 22.04 / ROS 2 Iron，未声明支持 Jazzy/Harmonic；提供 `use_support` 悬挂调试方式 | 仅作接口与固定基座参考，不直接引入其预编译 SDK 和旧 launch |
| Lite3 | [`DeepRoboticsLab/deep_robotics_model`](https://github.com/DeepRoboticsLab/deep_robotics_model) | 提供 Lite3 的 URDF/MJCF、mesh，BSD-3-Clause | 使用低分辨率 URDF 和 mesh，新增 Harmonic 控制配置 |
| Lite3 非仿真接口参考 | [`DeepRoboticsLab/Lite3_ROS`](https://github.com/DeepRoboticsLab/Lite3_ROS) | 是 ROS 2 Foxy 的实机 UDP 消息转换包，不提供 Gazebo 可控模型 | 不接入本阶段仿真 |

不采用以下路线：

- 分别运行厂商原始环境：需要 ROS 1/Gazebo Classic、ROS 2 Iron 等多个环境，且 Lite3 没有对应的官方 Gazebo 可控模型。
- 改用 MuJoCo/Isaac Lab：偏离当前 Gazebo 项目，对关节控制与站立验收属于额外范围。

## 3. 目录与职责

新增一个模型包，启动逻辑继续放在现有 bringup 包：

```text
src/
├── ros2_demo_description/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── robots/
│   │   ├── go2/
│   │   │   ├── urdf/ 或 xacro/
│   │   │   ├── meshes/
│   │   │   ├── LICENSE
│   │   │   └── SOURCE.md
│   │   ├── tron1/
│   │   │   ├── urdf/ 或 xacro/
│   │   │   ├── meshes/
│   │   │   ├── LICENSE
│   │   │   └── SOURCE.md
│   │   └── lite3/
│   │       ├── urdf/ 或 xacro/
│   │       ├── meshes/
│   │       ├── LICENSE
│   │       └── SOURCE.md
│   ├── config/
│   │   ├── go2_controllers.yaml
│   │   ├── tron1_controllers.yaml
│   │   └── lite3_controllers.yaml
│   └── test/
│       └── test_model_descriptions.py
└── ros2_demo_bringup/
    └── launch/
        └── legged_gazebo.launch.py
```

职责划分：

- `ros2_demo_description`：模型、mesh、站姿和控制器配置、来源记录、静态测试。
- `ros2_demo_bringup/launch/legged_gazebo.launch.py`：选择模型、展开 Xacro、启动现有 `gz_split.launch.py`、生成实体、启动 `robot_state_publisher`、控制器 spawner 和桥接。
- 现有 `gz_split.launch.py`：继续负责 Gazebo server/GUI 分进程启动，不为三款机器人另写一套 Gazebo 启停逻辑。
- 现有 `tb3_*.launch.py`：保持不变。

只复制模型运行所需资源，不把厂商旧的 ROS 1 `package.xml`、Gazebo Classic 插件、预编译 SDK 或无关控制节点放入 colcon 构建。

每款模型的 `SOURCE.md` 必须记录：

- 上游仓库 URL 和精确 commit；
- 上游许可证及本地许可证文件；
- 复制的原始路径；
- 本地每一处适配修改及原因。

## 4. 控制与数据流

### 4.1 控制器

三款机器人统一使用：

- `joint_state_broadcaster`：发布关节状态；
- `position_controllers/JointGroupPositionController`：接收一组目标关节位置；
- `gz_ros2_control`：连接 ROS 2 控制器与 Harmonic 关节。

控制器 YAML 中的关节名称和顺序必须与 URDF 完全一致。站姿用各模型自己的位置数组表示，不共用关节顺序，不通过改关节名迎合旧厂商控制器。

第一阶段不引入自定义步态节点。验收命令直接发布 `std_msgs/msg/Float64MultiArray` 到对应位置控制器的话题。

### 4.2 基座策略

- Go2、Lite3：自由基座，出生高度由模型腿长和站姿确定，通过 launch 参数配置。
- TRON1：Xacro 提供 `fixed_base` 选项，默认 `true`，用 `world` 到基座的固定关节约束机身；只有显式设置 `fixed_base:=false` 才解除约束，解除后不在本阶段验收范围内。

不能把整个 TRON1 模型声明为 `static`，否则关节无法运动。

### 4.3 话题和 TF

每款机器人使用自己的命名空间，避免后续扩展时发生话题冲突：

```text
关节位置命令
  → /<robot>/position_controller/commands
  → JointGroupPositionController
  → gz_ros2_control
  → Gazebo Harmonic 关节

Gazebo 关节状态
  → /<robot>/joint_states
  → robot_state_publisher
  → /<robot>/tf 与 /<robot>/tf_static

Gazebo IMU
  → ros_gz_bridge
  → /<robot>/imu/data

Gazebo /clock
  → ros_gz_bridge
  → /clock
```

所有相关 ROS 节点使用 `use_sim_time:=true`。实际桥接名称以生成后的 Gazebo topic 为准，写入运行手册，不凭空假定厂商旧话题名。

### 4.4 启动入口

计划提供：

```bash
ros2 launch ros2_demo_bringup legged_gazebo.launch.py robot:=go2
ros2 launch ros2_demo_bringup legged_gazebo.launch.py robot:=tron1
ros2 launch ros2_demo_bringup legged_gazebo.launch.py robot:=lite3
```

公共 launch 参数至少包括：`robot`、`world`、`headless`、`use_rviz`、`use_sim_time`、出生位置和姿态。TRON1 另接受 `fixed_base`，其默认值只能由 TRON1 配置决定。

## 5. 单款模型迁移顺序

每款机器人都按以下顺序完成，前一步失败时不进入下一步：

1. 展开 Xacro并运行 `check_urdf`，检查连杆、关节、惯性矩阵、关节限位和 mesh 路径。
2. 移除或禁用旧 `gazebo_ros_control` 配置，加入 Harmonic 的 `gz_ros2_control` 描述。
3. 在空世界中生成模型，不启动位置控制器，确认没有模型炸开、异常穿插或错误出生高度。
4. 启动 `joint_state_broadcaster` 和位置控制器，检查均为 `active`。
5. 发送小幅关节位置命令，确认实际关节方向、单位和符号正确。
6. Go2/Lite3 发送完整站姿并做自由站立验收；TRON1 在固定基座下做 6 关节验收。
7. 接入 IMU 桥和 TF，再切换到项目厂房世界复测。
8. 记录实际命令、输出、已知限制和截图。

Go2、TRON1、Lite3 分三个原子提交，每个提交只包含一款模型及其测试和文档，不混入其他修复或依赖升级。

## 6. 错误处理

- `robot` 参数不在允许集合内时，launch 直接报错并列出合法值。
- 模型、控制器 YAML 或必要 mesh 不存在时直接失败，不回退到 TB3，也不生成占位模型。
- Xacro 展开、Gazebo 生成实体、控制器 spawner 和桥接失败均保留原始错误输出。
- 控制器启动超时与 IMU 无数据分别报告，不能合并为“仿真启动成功”。
- 不吞掉关键 IO、进程或 ROS 调用的异常，不使用空 `catch/except`。
- 不用假 `/joint_states`、假 IMU 或固定 TF 代替真实仿真数据。
- 若模型原始惯性参数、碰撞体或站姿导致物理不稳定，先记录并验证根因，一次只修改一处；连续三次失败则停止并汇报。

## 7. 测试与验收

### 7.1 静态自动测试

`test_model_descriptions.py` 至少检查：

1. 三款模型的 Xacro/URDF 能展开并由 URDF 解析器读取；
2. 所有 mesh 引用都能解析到实际文件；
3. Go2、TRON1、Lite3 分别包含 12、6、12 个预期驱动关节；
4. 控制器 YAML 的关节名称、顺序和数量与对应 URDF 一致；
5. 不再引用旧 `gazebo_ros_control` 插件；
6. TRON1 默认展开结果确实存在 `world` 到基座的固定关节，关闭 `fixed_base` 后该约束消失；
7. 每款模型都有许可证和包含精确 commit 的 `SOURCE.md`。

先让缺失模型或错误配置的测试失败，再添加最小实现使测试通过；不能通过放宽断言或跳过用例消除失败。

### 7.2 构建与自动测试

```bash
cd ~/Desktop/ros2-demo
colcon build --symlink-install --packages-select ros2_demo_description ros2_demo_bringup
source install/setup.zsh
colcon test --packages-select ros2_demo_description ros2_demo_bringup
colcon test-result --verbose
```

要求构建 0 错误、全部测试通过。最终回复必须贴出实际结果，不能仅凭静态阅读声称完成。

### 7.3 运行时冒烟与运动验收

每款机器人分别以 `headless:=true use_rviz:=false` 启动，通过状态轮询等待控制器激活和话题出现，不依赖极短固定等待。

共同检查：

- Gazebo 中实体名称正确；
- 位置控制器为 `active`；
- `/joint_states` 持续发布，关节数正确；
- `/imu/data` 持续发布，时间戳随 `/clock` 前进；
- TF 树与 URDF 一致；
- 发送位置命令后，关节实际位置收敛到目标，稳定后误差 `< 0.05 rad`。

Go2/Lite3 额外检查：

- 机器人从无控制器阶段进入站姿时不发生模型炸开；
- 收敛后持续观察 10 秒，不倾倒；
- 机身高度保持在稳定站立高度附近，横滚和俯仰没有持续发散。

TRON1 额外检查：

- 基座在世界中保持固定；
- 6 个关节均能独立按位置数组指令运动；
- 验收记录明确写为“固定基座关节控制通过”，不写“站立通过”。

保留三款机器人的启动日志、关键 topic/controller 输出和 RViz/Gazebo 截图。

## 8. 完成定义

只有同时满足以下条件，才能声明本阶段完成：

1. 三款模型均能由统一 launch 分别启动；
2. 静态测试、构建和 `colcon test` 全部通过；
3. Go2、Lite3 的位置控制站立实测通过；
4. TRON1 固定基座关节控制实测通过；
5. 三款 IMU、关节状态和 TF 实测正常；
6. 来源、许可证、本地修改和限制均已写入文档；
7. 未修改现有 TB3 链路，未加入行走、主动平衡、Nav2 或实机功能。
