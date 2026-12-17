# Go2 20 m × 15 m 对称厂房建图包设计规范

- 日期：2026-12-13；实现与验收更新：2026-12-14
- 2026-12-15 更新：出生点已从厂房中心 (0, 0) 改到东门北侧墙边的充电桩前，世界里多了一个充电桩，两条自动路线相应重排，SLAM 改了两项参数来消除重影。以 `2026-12-15-go2-dock-spawn-and-loop-patrol-design.md` 为准，本文里和这几条有关的描述已经过时，其余继续有效
- 状态：代码、脚本、测试和流程文档已完成；仿真运动、步态、Gazebo 实际渲染已验收。RViz 实际画面仍需人工确认，见第 6 节
- 新增包：`src/ros2_demo_go2_mapping`（独立 `ament_python` 包）。不修改 `ros2_demo_description`、`ros2_demo_mapping`、`ros2_demo_bringup` 和 `tools/` 里已有的任何文件
- 流程文档：`docs/mapping/mapping.md`
- 环境：macOS、自带 bash 3.2、ROS 2 Jazzy、Gazebo Harmonic（gz-sim 8.15.0）、`rmw_cyclonedds_cpp`

## 1. 范围

**做**

- Go2 建图模型封装：在 `ros2_demo_description` 的 Go2 模型上加地面坐标系、2D 激光雷达、平面运动、真实位姿里程计和步态动画。
- 20 m × 15 m 对称厂房世界：左右各一扇大门、贯通的主干道、6 台大型设备、6 排并列办公桌椅、4 排长条货架、若干靠墙或贴设备的小物品。
- 三个 launch（仿真层、SLAM 层、一键建图）和建图专用 RViz 视图。
- 8 个一键脚本，覆盖自测、启动、体检、录包、走图、存图转正、监控、清理。
- 两条自动建图路线；复用已有的 `tools/drive_factory_loop.py`、`tools/map_check.py`、`tools/health_snapshot.sh` 和 `ros2_demo_mapping` 的 `teleop_arrow`。
- 自动化测试和流程文档。

**不做**

- Nav2 巡检。流程文档里 T2 终端留给以后的巡检，本包没有实现。
- 靠腿受力行走、主动平衡、实机部署。步态只是外观动画，机身仍由隐藏轮子驱动。

## 2. 架构与数据流

```text
Gazebo Harmonic
  worlds/factory_20x15.sdf.xacro  +  urdf/go2_mapping.urdf.xacro（模型名 go2，出生在 (0, 0, 0)）
    ├─ /clock                      ─桥接→ /clock
    ├─ /scan  gpu_lidar 360 点 10 Hz ─桥接→ /scan（frame_id = base_scan）
    ├─ /odom  OdometryPublisher 真实位姿 ─桥接→ /odom
    ├─ /model/go2/pose  Pose_V      ─桥接→ /tf（odom → base_footprint）
    ├─ /joint_states  12 关节       ─桥接→ /joint_states → robot_state_publisher → /tf、/tf_static
    ├─ /model/go2/cmd_vel           ←桥接─ /cmd_vel（teleop_arrow、drive_factory_loop）
    └─ /go2/joints/*/cmd_pos        ←桥接─ gait_anim 的 12 路关节目标

slam_toolbox（config/slam_params.yaml）
  └─ 订阅 /scan，使用 TF map → odom → base_footprint → base → base_scan
  └─ 发布 /map（0.05 m/格）和 map → odom
```

TF 链：`map`（slam_toolbox）→ `odom` → `base_footprint`（OdometryPublisher，经桥接）→ `base` → `base_scan`（robot_state_publisher）。

出生点 (0, 0) 是厂房中心，也是 odom 和 map 的原点。`DiffDrive` 只负责驱动轮子；它按轮速推算的里程计和 TF 放到 `/model/go2/wheel_odom`、`/model/go2/wheel_tf`，不供 ROS 使用。真正的 `/odom` 和 `/tf` 来自机身真实位姿，避免轮子原地转向打滑污染走图和 SLAM。

## 3. Go2 建图模型（`urdf/go2_mapping.urdf.xacro`）

直接 `xacro:include` `ros2_demo_description/robots/go2/model.urdf`，不复制网格和连杆。在原模型上只加四样东西：

| 部件 | 做法 | 关键取值 |
|---|---|---|
| `base_footprint` | 固定关节连到 `base` | `base` 在其上方 0.320 m（比原模型抬高 0.030 m） |
| `base_scan` | 固定在 `base` 顶部的 2D 雷达 | 离地 0.44 m，360 点，10 Hz，量程 0.15–25 m |
| 行走 | 两个只有碰撞体的驱动轮 + 前后两个随动轮，用 `DiffDrive` 驱动 | 轮半径 0.030 m，轮距 0.30 m；随动轮比驱动轮高 3 mm |
| 12 个关节 | Gazebo 原生 `JointPositionController` + `JointStatePublisher` + `gait_anim` | 站姿为关节零位，`p_gain=200`、`d_gain=0.5`；四条腿悬空，走动时做对角小跑动画，停下回站姿 |

这是一台“隐藏轮子行走、腿部动画跟随”的 Go2：脚不参与受力。增益 200 / 0.5 是实测定值：100 / 10 在 3 ms 物理步长下数值不稳定并推动机身漂移；30 / 0.3 稳定但腿跟不上目标；200 / 0.5 时机身不漂移且关节能跟随步态目标。不要继续增大。

**不能用 `VelocityControl`。** 它直接给带关节的机身强设速度，曾导致 `invalid poses` 刷屏；换用 `DiffDrive` 后消失。轮子仍会在原地减速转向时打滑，因此不能只靠轮速里程计：曾出现转 180° 多报约 10°、之后斜行撞墙和地图拉弧。最终采用“轮子负责动、OdometryPublisher 负责真实位置”的组合。`test_sdf_does_not_use_velocity_control`、真实位姿里程计及步态接线测试把这些结论固定下来。

URDF 转 SDF 时，固定关节连接的 `base_footprint`、`base`、`base_scan` 和轮子碰撞体会合并，模型出生高度因此为 `z_pose=0`。`DiffDrive` 的 `/cmd_vel` 是机体系语义，桥接话题在 `config/go2_bridge.yaml` 中逐条写全；12 路关节目标不能使用 YAML 锚点继承，因为桥接程序会漏读后 11 路。

## 4. 厂房布局（`worlds/factory_20x15_*.xacro`）

四个文件各一个职责，都低于 500 行：入口（插件、灯光、地面、相机）、宏（形状与配色）、布局（墙、门、货架、设备、桌椅、地面分区）、小物品。

| 项 | 取值 |
|---|---|
| 内部净尺寸 | x ∈ [-10, 10]，y ∈ [-7.5, 7.5]；外墙厚 0.2 m、高 3 m |
| 大门 | 西墙、东墙正中，各宽 3 m、高 2.55 m；门板比墙面凹 0.14 m；导轨向室内凸 0.10 m |
| 主干道 | y ∈ [-1.5, 1.5]，两扇门之间贯通；设备正面之间净空 3.30 m |
| 大型设备 | 6 台，(x, y) = (-5 / 0 / 5, ±2.30)，2.20 × 1.30 × 1.85 m，正面朝主干道；设备之间 2.80 m |
| 办公桌椅 | 6 排双人桌 (x, ±5.35)，2.40 × 0.70 × 0.75 m；每排 2 把椅子在 (x ∓ 0.60, ±4.65) |
| 货架 | 4 排，(±8.40, ±4.25)，3.20 × 0.80 × 2.60 m，长边沿 y；离东西外墙 1.20 m，离南北外墙 1.65 m |
| 垃圾桶 | 6 个：(±6.48, ±5.35) 贴办公桌端；(0, ±7.22) 靠墙 |
| 拖把桶 | 4 组：(±7.20, ±7.29) 靠墙 |
| 摆放区 | 4 处：(±2.50, ±7.23)，地面黄框 + 紫色工具柜 + 料箱 + 锥桶 |
| 消防点 | 4 处：(±4.50, ±7.37) 靠墙 |
| 工具车 | 4 辆：(±6.38, ±2.30)，贴着最外侧 4 台设备 |

约束由 `test_world_20x15.py` 逐项检查：碰撞体和外观镜像对称；模型不互相穿插；大件之间及到外墙的净距不小于 1.15 m；出生点 1.5 m 内无障碍；小物品靠墙或贴大件；净距不小于 0.40 m 的自由空间连通；每个障碍物都有碰撞体和外观穿过雷达扫描面。

## 5. 脚本与终端

全部是 macOS 自带 bash 3.2 可用的写法。公共函数在 `scripts/_common.sh`，环境设置在 `config/runtime.env`（默认私有 `ROS_DOMAIN_ID=75`、`GZ_PARTITION=ros2demo_go2_mapping`，可用 override 环境变量隔离验收实例）。

| 终端 | 脚本 | 职责 |
|---|---|---|
| 开工前 | `00_selftest.sh` | 残留进程检查 → `colcon build` → 本包测试 → 旧包回归 → launch 参数与安装产物 |
| T1 | `01_start_sim.sh` | 一键 launch（Gazebo + Go2 + SLAM + RViz + 自动体检），`exec ros2 launch`，Ctrl-C 行为和直接 launch 一样 |
| T4 | `02_pre_drive_check.sh` | 再做一次体检；`--verbose` 先打健康快照 |
| T3 | `03_record_bag.sh` | 录包；Ctrl-C 后在 EXIT trap 里执行 `ros2 bag info` 并逐话题检查消息数 |
| T2 | `04_drive.sh auto\|inner\|all\|manual` | 自动路线①、②、两者加手动补全、只手动；检查没有另一个遥控或自动路线在跑 |
| T3 / T4 | `05_save_map.sh [--list\|--promote [时间戳]\|--rollback 时间戳]` | 存候选（先体检）并用 `map_check.py` 检查；转正前备份旧图；回退；列出 |
| T4 | `06_monitor.sh [snapshot\|services\|live\|pose]` | 健康快照、节点 / 话题 / 服务清单、实时位姿、单次位姿 |
| 收尾 | `07_cleanup.sh [--kill [--force]]` | 列出残留进程；SIGINT → 8 秒后 SIGTERM → `--force` 时 SIGKILL |

两个自己写的可执行程序（都有单元测试）：

- `pre_drive_check`：7 项体检（仿真时钟、激光雷达、里程计、关节状态、TF、地图、SLAM 状态），全部通过立即返回 0，超时返回 1。判定规则在 `check_rules.py`。
- `map_promote`：候选转正（NONE / PAIR / BROKEN 三种状态；同一候选不转正两次；YAML 的 `image:` 和文件名对不上就拒绝）、回退、列出。

自动路线（`config/route_factory_20x15*.yaml`，起终点都是出生点，离障碍 ≥ 0.45 m）：

- ① 外圈主回环：14 段，约 82 m。贴西墙向北 → 沿北墙向东 → 贴东墙向南 → 沿南墙向西 → 回出生点。
- ② 内侧补盲：14 段，约 30 m。在设备之间和设备背面走一个“日”字。

## 6. 验证

### 构建与自动化测试

2026-12-14 执行 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=184 bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh`：

- `ros2_demo_description`、`ros2_demo_mapping`、`ros2_demo_go2_mapping` 3 包构建成功，0 错误。
- 本包 **355 passed**，覆盖厂房、模型、真实位姿里程计、步态逻辑和 ROS 节点、体检、地图转正、包契约及真实脚本集成流程。
- 两个旧包 **43 passed**。
- 三个 launch 参数、安装产物和依赖检查通过。

本机没有仓库级 Python lint 配置；语法由 pytest 收集和 `compileall` 检查。脚本集成测试要求测试进程与脚本使用相同的 RMW；测试 shell 未设 `RMW_IMPLEMENTATION` 时，假仿真与脚本会因 RMW 不一致而收不到数据，这不是产品代码回归。

### 仿真运动与步态

- 静止时机身不漂移；前进 3 秒实际约 0.755–0.760 m；原地转向约 92°，与指令一致。
- 步态目标正常覆盖 12 个关节，前进和转向时大腿实际摆动约 −0.17～+0.13 rad，停下后回到 −0.002 rad 的站姿零位。
- 迈步开启时前 4 段路线终点真实位置约 (−9.45, 6.51)、朝向 89.9°，与里程计一致。
- 迈步开启的完整路线① 14 段全部完成，终点里程计为 (0.02, 0.07)，回到出生点附近，没有路段超时。

### Gazebo 与 RViz

- Gazebo GUI 和 RViz 进程均能启动，自动体检 7 项通过。
- 通过 Gazebo 自身 `/gui/screenshot` 服务读取了实际渲染图：厂房左右对称、设备/桌椅/货架及小物品布局正确；Go2 网格正常，不是紫色占位模型。
- RViz 日志能创建 407×301 的地图纹理，但 macOS OpenGL 2.1 同时报告 `indexed_8bit_image` GLSL sampler 链接错误。该上游问题在其他平台也有报告，不能仅凭日志判定地图不可见；实际机器人、地图和雷达画面仍需人工截图确认。
- 手动方向键的方向和松开停车尚未单独复测；此前方向键工具本身已经实测可用。

### 路线②与最终地图

- 迈步开启时，路线①和路线②各 14 段均连续完成，没有路段超时；路线①约 6 分钟，路线②约 2.4 分钟。
- 两条路线结束后，位姿为 x=−0.06 m、y=0.06 m、朝向 −3°，速度已回到 0。
- 最终候选图通过文件检查；人工读取 PGM 确认厂房轮廓封闭、设备/货架/桌椅位置正确、主干道贯通，没有拉弧或成组重影。
- `/map` 画布为 957×305 格，但有效像素边界只有 x=[−10.931, 10.169] m、y=[−7.506, 7.594] m；超宽部分全是未知区域，不是厂房被拉宽。厂区外占据像素为 0，只有 10 个自由像素位于西门附近，符合雷达穿过门口的扫描。厂房内部有效覆盖率为 90.6%，其余未知主要是设备内部等不可见区域。
- 候选只保存到 `/tmp/go2_full_route_maps/candidates/20261214_124435` 供验收，没有转正或覆盖正式地图。

## 7. 实施中踩到并修掉的坑

- **`VelocityControl` 驱动带关节的 Go2 会发散**：改用隐藏轮子 + `DiffDrive`。
- **轮速里程计在原地转向时多报**：改用 `OdometryPublisher` 的机身真实位姿，轮速里程计移到备用话题。
- **支撑球让驱动轮吃不到重量**：固定球和球形关节球都排除；随动轮采用同形圆柱并抬高 3 mm。
- **增益不是越大越好**：100 / 10 数值不稳定，30 / 0.3 跟不上步态，最终为 200 / 0.5。
- **桥接不认 YAML 锚点继承**：12 路关节桥接必须逐条写全，否则只创建第一路。
- **步态退出顺序**：节点先在 ROS 上下文中发布站姿，再处理关闭，避免 Ctrl-C 后报错退出。
- **launch 给节点追加 `--ros-args`**：自己写的节点入口必须用 `remove_ros_args` 处理。
- **bash 3.2 中文相邻变量**：必须写 `${var}`，由包契约测试检查。
- **rclpy 私有上下文要配自己的执行器**：不带参数的 `rclpy.spin_once` 在独立进程里可能使用未初始化的默认上下文。
- **`map_saver_cli` 不检查地图数据长度**：保存前先体检；测试假地图必须保证 data 与宽 × 高一致。
- **`runtime.env` 要返回失败**：工作空间未构建时不能让外层脚本误判成功。
- **`ros2 launch --show-args` 会列出 include 的参数**：检查时要覆盖上游 SLAM 参数。
