# 幻尔 ROSDog 采购评估与建图/巡检整合梳理

> 日期：2026-12-15
> 依据：`docs/mapping/mapping.md`、`docs/patrol/patrol.md`、当前仓库 `src/` 下的代码与配置，以及幻尔 ROSDog 的公开产品资料。
> 范围：**只梳理，不实施**；本次没有运行仿真，也没有实机验证。
> 说明：ROSDog 的参数来自公开产品页面/公开搜索摘要，部分字段（里程计、驱动接口、套件清单、充电方式等）公开资料没有说明，
> 文中标【公开资料】表示来自公开页面，标【待厂商确认】表示采购前必须拿到书面答复或样机验证。

---

## 0. 结论摘要

**一句话结论：** ROSDog 在“四足 + 360° 2D 雷达 + 前置相机 + ROS 2 + 板载算力”的方向上和项目目标一致，硬件上具备完成建图—巡检的基础；
但**不能直接套用现有 Go2 仿真包的流程和参数**，需要新建实机包并做一层配置/适配，最大的三个不匹配点是：
**运动学与里程计（仿真用隐藏差速轮 + Gazebo 真值，实机是舵机步态）**、**ROS 2 Jazzy ↔ Humble 环境差异**、
**现有脚本/体检/地图/点位与 Gazebo 强绑定**。另外“自动返回充电”目前是仿真模拟，ROSDog 公开资料里没有自动充电桩。

| 维度 | 匹配度 | 说明 |
|---|---|---|
| 感知硬件（360° 2D 雷达） | 高（需确认规格） | COIN-D6 为 360°、10 Hz、0.9°、约 400 点/圈、0.05–12 m，和仿真雷达 360 点/圈、10 Hz、1° 很接近；量程和安装高度不同需调参 |
| 前置相机 | 中 | 2 MP USB 相机可拍照；但话题/编码/分辨率/视场/安装高度未知，巡检站位与相机几何要重测 |
| 计算平台 | 中高 | Jetson Orin Nano/NX 或 Pi 5 可跑 ROS 2；同时跑雷达+相机+SLAM+Nav2 的负载和续航需实测 |
| OS / ROS 版本 | 方向一致、环境不一致 | ROSDog 为 Ubuntu 22.04 + ROS 2 Humble，正好贴近公司要求的 Humble；但本机开发环境是 macOS + Jazzy + Gazebo Harmonic，Nav2 参数/行为树/节点清单不能跨版本照搬 |
| 运动与里程计 | **低（最大风险）** | 仿真 Go2 是隐藏差速轮 + Gazebo 真值里程计；ROSDog 是 12 DOF 舵机步态，`/odom` 是否存在、精度和发布方式未知，直接影响 SLAM 与 Nav2 |
| 建图/巡检流程代码 | 中 | 逻辑模块（巡检条件、事件、记录、地图检查）可复用；启动脚本、体检规则、地图坐标、巡检点位、充电模拟与仿真强绑定，需要新包和参数化 |
| 充电 | **不匹配** | 现有充电是 10 s 模拟；ROSDog 公开资料没有自动回充/充电桩/电池状态接口，需确认并改为人工换电或另配充电方案 |
| 安全运维 | 低 | 没有仿真界面兜底，需要急停/超时停车/看门狗/远程监控；四足机器人有跌倒风险 |

---

## 1. 目标机型公开参数（ROSDog）

以下为公开资料整理，**采购前以厂商书面参数和样机验收为准**。

| 项目 | 公开参数 | 备注 |
|---|---|---|
| 产品 | ROSDog ROS2 AI 四足机器人，12 DOF 四足底盘 + 3 DOF 机械臂（夹爪开口 147 mm） | 【公开资料】 |
| 尺寸 / 重量 | 337 × 172 × 208 mm；Starter 0.95 kg / Standard 1.03 kg / Advanced 1.14 kg / Ultimate 1.19 kg | 【公开资料】重量随套件不同，具体含什么需确认 |
| 舵机 | 空心杯磁性编码器总线舵机；有资料写 HX-08LCM，但未在官网参数表中核实 | 【待厂商确认】型号、扭矩、寿命、备件 |
| 主控 | Jetson Orin Nano / Jetson Orin NX / Raspberry Pi 5 可选，也有不含控制器的 Starter 版本 | 【公开资料】 |
| 副控 | AT32 机器人控制板 | 【公开资料】 |
| 存储 | Jetson：128 GB SSD；Pi 5：64 GB TF 卡 | 【公开资料】 |
| 系统 / ROS | Ubuntu 22.04.5 LTS + ROS 2 Humble，官方提供 ROS 2 系统镜像 | 【公开资料】 |
| 雷达 | COIN-D6 ToF 激光雷达，360°，0.05–12 m（另写 0.06–12 m），扫描 10 Hz（固定），0.9° 角分辨率，4000 点/s，测距精度 ±10 mm（<1 m）/ ±1% 或 ±40 mm（>1 m），UART 230400 bps，抗环境光 60 klx，52.7×45.2×34.4 mm，约 40 g | 【公开资料】COIN-D6 规格来自同系列页面/说明书；确认是否随 ROSDog 标配、如何安装 |
| 相机 | 2 MP USB 高清广角摄像头 | 【公开资料】分辨率、帧率、视场、焦距、曝光控制、驱动方式【待确认】 |
| IMU | 9 轴：QMI8658（6 轴）+ QMC6309（3 轴） | 【公开资料】是否发布标准 `sensor_msgs/Imu`【待确认】 |
| 电池 / 续航 | 11.1 V 3500 mAh 5C 锂电池；续航约 30 分钟（Jetson）/ 45 分钟（Pi 5） | 【公开资料，容量参数需确认】这是演示续航，跑 SLAM+Nav2 的实际续航需实测 |
| 交互/扩展 | AI 语音交互盒、板载 LCD 屏、Wi-Fi/以太网、PC 上位机、手机 App | 【公开资料】 |
| 软件 | 官方 ROS 2 镜像、开源课程/代码；宣称支持 2D SLAM 建图、路网规划、多点导航、动态避障 | 【公开资料】是否基于 Nav2/AMCL/slam_toolbox、是否暴露标准话题【待确认】 |
| 价格 | 官网 Starter $689.99 起（不含控制器价格档），其他配置价格不同；公开采购公告有单台约 ¥5,000 的记录 | 【公开资料】以正式报价为准，需确认全套含哪些部件 |
| 自动回充 / 充电桩 | 公开资料未提及自动回充、充电触点、充电桩、电池电量话题 | 【待厂商确认】默认按“人工换电/充电”规划 |

---

## 2. 该机型与项目当前技术栈的匹配度

### 2.1 当前技术栈基线（来自代码与配置）

| 层 | 当前实现 |
|---|---|
| 运行环境 | macOS + Homebrew ROS 2 **Jazzy**（`/opt/homebrew/opt/ros2-jazzy`）+ Gazebo Harmonic（gz-sim）+ `rmw_cyclonedds_cpp`；公司要求最终环境是 **Humble**（见 `docs/question.md` Q9.6） |
| 机器人模型 | `ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro` 包装 Go2 模型：`base_footprint → base（高 0.32 m）→ base_scan（再高 0.12 m，离地 0.44 m）`、`front_camera`；12 个腿部关节只由 `gait_anim` 做迈步动画，机身靠两个隐藏差速轮 + 前后随动轮行走 |
| 运动 / 里程计 | Gazebo `DiffDrive`（限速 0.5 m/s、1.5 rad/s）+ `OdometryPublisher` 发布真值 `/odom`（30 Hz，`odom → base_footprint`）；轮速里程计只留在备用话题 |
| 传感器 | `/scan`：2D 雷达，frame `base_scan`，360 点，10 Hz，0.15–25 m，360°；`/front_camera/image_raw`：640×480 RGB，10 Hz，水平视场约 100°；`/joint_states`：12 个腿部关节 |
| 建图 | `slam_toolbox` online async，`slam_params.yaml`（0.05 m/格，`max_laser_range: 25`，实测调过 `correlation_search_space_smear_deviation: 0.02`、`coarse_angle_resolution: 0.0087`）；`tools/drive_factory_loop.py` 只发 `/cmd_vel`、读 `/odom` 走固定路线；`teleop_arrow` 方向键遥控；`map_saver_cli` 存候选图 + `tools/map_check.py` 检查 |
| 建图流程/体检 | `scripts/00–07`；`pre_drive_check` 7 项：仿真时钟 `/clock`、雷达（frame 必须 `base_scan`、360 点、≥5 Hz）、里程计（必须 `odom → base_footprint`、≥10 Hz）、关节（必须 12 个）、TF `map → base_scan`、`/map` 分辨率 0.05、`/slam_toolbox` active |
| 巡检 | `nav2_bringup`（map_server、AMCL `DifferentialMotionModel`、MPPI `DiffDrive`、NavFn、behaviors、velocity_smoother、collision_monitor 等，Jazzy 下 12 个生命周期节点）；`patrol_client` 用 `NavigateToPose` 逐点导航，读 `/odom` 判断停稳、读 TF `map → base_footprint` 记录位姿、订阅相机图存 PNG；条件判定用 `simulated_light_lux` + 软件曝光增益；模拟温度/振动/压力；返航后“模拟充电”10 s 35%→100% |
| 地图/点位的坐标前提 | 仿真世界 20×15 m 厂房，世界原点在厂房中心；出生点 = 充电点固定在 `config/dock.yaml`：`(9.40, 2.15, 0)`；巡检的 `charging_point` 必须与它一致，有测试检查 |
| 环境与脚本假设 | `config/runtime.env` 写死 Homebrew Jazzy 路径、`ROS_DOMAIN_ID=75`、`GZ_PARTITION`；`_common.sh` 用 `pgrep -f 'gz sim'` 判断仿真是否在跑；`07_cleanup.sh` 按 Gazebo/ROS 进程清单清场 |

### 2.2 匹配的地方

- **雷达**：仿真是 360°、10 Hz、360 点；COIN-D6 是 360°、10 Hz、0.9°（约 400 点/圈），点数和频率接近，`/scan` 的结构可以直接被 `slam_toolbox`/Nav2 使用；12 m 量程对 20×15 m 厂房足够做增量建图（单帧看不全，需要走图 + 回环）。
- **相机**：都是普通 RGB 图像，`image_io.py` 支持 `rgb8/bgr8/rgba8/bgra8/mono8`；只要驱动发布标准 `sensor_msgs/Image` 就能复用拍照保存逻辑。
- **ROS 2 / Nav2 路线**：ROSDog 官方是 Ubuntu 22.04 + ROS 2 Humble，和公司最终环境一致；Nav2、slam_toolbox、robot_localization 在 Humble 都有 apt 包，我们的 Python 逻辑（巡检条件、记录、地图检查）本来就是按 Humble 兼容写法写的（见 `docs/question.md` Q9.6 和 `mapping_60x30_plan.md` 第 11 节）。
- **算力**：Jetson Orin Nano/NX 可以承担 SLAM + Nav2 + 相机；Pi 5 理论可行但需实测负载，RViz 不建议在板载跑。
- **尺寸**：ROSDog 337×172×208 mm，比仿真 Go2 小，3 m 主干道、1.85 m 设备前站位在几何上完全放得下。

### 2.3 不匹配点（详细）

按处理优先级分：**P0 = 不解决跑不起来；P1 = 能跑但精度/安全/流程需要改；P2 = 优化项。**

#### P0-1 ROS 2 版本与运行环境不一致

- 本机：macOS + Homebrew **Jazzy** + Gazebo Harmonic；ROSDog：Ubuntu 22.04 aarch64 + **Humble**。
- 现有 `nav2_params.yaml` 是 Jazzy 版本，里面有 Jazzy 才有的 `route_server`、`docking_server`，以及 Jazzy 的生命周期节点集合；`patrol_preflight.py` 写死检查 12 个 Nav2 节点（包含 `docking_server`、`route_server`），在 Humble 上会对不上。
- `config/runtime.env` 写死 `/opt/homebrew/opt/ros2-jazzy/setup.bash|zsh`、`GZ_PARTITION`、`GZ_IP`；脚本注释和逻辑假设 macOS bash 3.2。
- 本机 macOS 工作空间无法直接在机器人（Linux/ARM64）上运行；实机包必须在 Ubuntu 22.04 + Humble 上重新构建。现有 Python 代码虽然尽量写成 Humble 兼容，但 `launch` 参数、`slam_toolbox` 参数键名、Nav2 行为树 XML、`rclpy` 细节都要在 Humble 上逐项验证，不能认为“本机 Jazzy 过 = Humble 过”。

#### P0-2 运动学与里程计完全不同（最大风险）

- 仿真 Go2 的“腿”只是 `gait_anim` 的动画，真正驱动是两个隐藏差速轮；`/odom` 是 Gazebo `OdometryPublisher` 的真值（无漂移、无打滑）。
- ROSDog 是真实的 12 DOF 舵机步态（官方称支持 360° 全向移动、自研逆运动学），没有轮式编码器；`/odom` 是否存在、由什么推算（IMU + 足端运动学？）、频率、frame 名、漂移量全部未知【待厂商确认】。
- 影响：
  - `slam_toolbox` 的扫描匹配以 odom 为初值；没有可靠 odom 或打滑大，实机地图会弯/重影，现有 `smear 0.02 / 角度 0.0087` 是仿真调出来的，不能保证实机有效。
  - `drive_factory_loop.py` 的自动建图路线是开环按 `/odom` 位姿走的（0.25 m/s、0.8 rad/s，离障碍 ≥0.45 m），odom 漂一下就会偏出通道。
  - `patrol_client` 的“停稳判定”直接读 `/odom` 的 twist（0.03 m/s、0.05 rad/s）；步态站立/换步时车身会晃，可能一直判“未停稳”。
  - Nav2 用 `DifferentialMotionModel` + MPPI `DiffDrive`；如果 ROSDog 原生支持横移（全向）或只能前后+原地转，运动模型/速度上限/加速度都要按真实步态改。
- 对策：到货先测 `/odom` 和步态能力；没有可靠 odom 时在实机 bringup 层加 `robot_localization` EKF（IMU + 腿部运动学，或激光里程计）产出标准 `/odometry/filtered` + `odom→base`；所有限速和阈值改为机器人配置。

#### P0-3 官方 ROS 2 软件栈的接口和占用范围未知

- 公开资料只写“支持 2D SLAM、路网规划、多点导航、动态避障”，**没有说明是否基于 Nav2/slam_toolbox/AMCL**，也没有给出话题、消息类型、frame 名、URDF、服务接口。
- 风险：官方镜像可能自启动自己的导航/SLAM 节点，占用 `/cmd_vel`、发布自己的 `map→odom` TF、占用生命周期服务；也可能 `/cmd_vel` 不是标准 `geometry_msgs/Twist`（Humble 默认是 Twist，但如果他们用自定义速度服务/动作，就需要写适配节点）；启动前可能要先“站起/使能步态”服务才能接受速度命令。
- 现有流程假设标准话题：`/scan`、`/odom`、`/tf`、`/joint_states`、`/front_camera/image_raw`、`/cmd_vel`、`/map`；以及标准 Nav2 动作 `/navigate_to_pose` 和 12 个生命周期服务。
- 对策：采购前拿厂商的 `ros2 topic list -t`、`ros2 node list`、`ros2 service list`、URDF、SDK 文档；到货后先禁用官方自启动导航，明确 TF 树和每个话题的归属，再用“新包 + 适配层”接入，不动厂商底层固件和步态。

#### P0-4 现有脚本、体检和 launch 与 Gazebo 强绑定

- `01_start_sim.sh` / `mapping.launch.py` / `patrol.launch.py` 启动 Gazebo、`create` 放车、`ros_gz_bridge`、`gait_anim`、`robot_state_publisher`；实机需要的是“机器人驱动 + 雷达驱动 + 相机驱动 + URDF/TF”，没有 Gazebo、没有 `/clock`，`use_sim_time=false`。
- `_common.sh` 用 `pgrep -f 'gz sim'` 判断“仿真在跑”，`go2_require_sim` 会直接拒绝实机执行；`07_cleanup.sh` 清的是 Gazebo/桥接/仿真 launch 进程；残留进程模式里包含 `parameter_bridge|ros_gz` 等。
- 体检规则写死：`/clock ≥ 5 Hz`、`frame=base_scan`、`odom → base_footprint`、12 个关节、Nav2 12 个生命周期节点。实机没有 `/clock` 这一项会直接 FAIL；frame/关节数/节点数都可能不同。
- 自动建图路线 `route_factory_20x15*.yaml` 的坐标基于仿真世界（厂房中心为原点、充电点 (9.40, 2.15)）；实机开机位置就是 map/odom 原点，坐标完全不同。
- 对策：保留现有 Go2 仿真包不动，新建实机包（见第 4 节）；把 frame、topic、关节数、限速、雷达/相机规格、生命周期节点清单全部做成机器人配置。

#### P0-5 地图、巡检点位、充电点都是仿真厂房坐标

- `dock.yaml` 的 `(9.40, 2.15, 0)` 是相对 20×15 m 世界原点的坐标；实机 `slam_toolbox` 建出的地图原点通常就是机器人开机位置，不能沿用。
- 12 个巡检点、两条自动路线的坐标和朝向全部按仿真厂房重排；实机厂房/样机场地需要重新测绘。
- 巡检站的相机几何是按仿真 Go2 写的：相机在机身前方 0.33 m、离地 0.36 m、垂直视场约 84°，站位离设备正面 1.85 m；ROSDog 尺寸 337×172×208 mm，相机安装位置/高度/视场都不同，**站位和朝向必须按实机相机重新标定**，否则拍不到设备正面和 HMI 屏。
- 仿真世界里的充电桩是装饰模型；实机没有对应充电桩和充电动作（见 P0-6）。
- 对策：实机建图时把机器人停在选定的“充电点/出发点”开机，使该点成为地图原点 `(0,0,0)`（或测出实际位姿写进新的 `dock.yaml`）；重新测绘巡检点和路线；用 `map_check` 检查新地图上的空闲格。

#### P0-6 充电是模拟，ROSDog 没有公开的自动回充能力

- 现有 `patrol_client` 的“充电”只是等 10 s 把电量从 35% 涨到 100%，并标记 `simulated: true`；不读取真实电池，也不控制充电。
- ROSDog 公开资料没有充电桩、充电触点、自动对接、电池电量话题；续航 30 分钟（Jetson）/45 分钟（Pi 5），建图自动路线约 11 分钟 + 手动补全，实机步态更慢，单块电池可能不够一轮完整流程。
- 对策：采购时确认电池接口、充电器、是否可热插拔、有无电量接口/话题；准备 2–3 块备用电池；巡检改为“返航到充电点 → 按真实电量判断 → 人工换电/充电或另配充电桩”；如果厂商提供 `sensor_msgs/BatteryState` 或无自动充电，则把充电结果如实记录为 `manual`/`not_supported`，不要伪装成充满。

#### P1-1 激光雷达参数和安装高度差异

- 仿真：0.15–25 m、360 点、1°、Gaussian 噪声 σ=0.01 m、离地 0.44 m；ROSDog：COIN-D6 0.05–12 m、约 400 点、0.9°、ToF 精度 ±10 mm/±40 mm、10 Hz，安装高度未知（机器总高 208 mm，雷达大概率明显低于 0.44 m）。
- 需改：`slam_params.yaml` 的 `max_laser_range` 25→约 12、`min_laser_range` 按激光盲区（0.05/0.06）设；`navigation`/costmap 的 `laser_max_range`、`obstacle_max_range`、`raytrace_max_range` 要核对（局部 2.5/3 m 仍在量程内）；雷达 frame 名和 TF 外参按实机 URDF/静态 TF 配置。
- 2D 扫描平面高度不同会改变看到的内容（0.44 m 看不到的椅腿/桌腿/低矮物品，在实机更低的高度可能被扫到；反之桌面上方可能扫不到），**实机地图必须在实机高度上重画**，不能拿仿真图当验收依据。
- SLAM 的 `correlation_search_space_smear_deviation: 0.02`、`coarse_angle_resolution: 0.0087` 是针对仿真数据定的；实机要录 bag 用同样的回放方法重新评估（先沿用，观察是否重影，再调）。

#### P1-2 相机规格、驱动与图像格式

- 仿真：640×480 RGB、10 Hz、水平视场 100°、话题 `/front_camera/image_raw`、frame `front_camera`。
- ROSDog：2 MP USB 相机，分辨率（可能 1920×1080）、帧率、视场角、焦距、逆光/低照度、自动/手动曝光、UVC 驱动和 ROS 话题名都未知。
- `image_io.py` 只支持 `rgb8/bgr8/rgba8/bgra8/mono8`；如果驱动发布 `yuv422`/`mjpeg`，需要驱动转 raw 或加 `image_transport`/`usb_cam` 适配，否则拍照会抛“不支持的图像编码”。
- 巡检站位的相机几何要按实机重算；广角畸变和 2 MP 分辨率是否能看清 HMI 屏需用实拍确认，不够时要换相机或靠得更近（同时保证 Nav2 定位精度和避障）。

#### P1-3 TF 树 / URDF / frame 命名

- 现有多处硬编码：`base_footprint`、`base_scan`、`front_camera`、`odom`、`map`（`check_rules.py`、`pre_drive_check.py`、`patrol_preflight.py`、`patrol_config.py`、`navigation.launch.py`）。
- ROSDog 官方 URDF 若存在，frame 名、`base_footprint` 与 `base_link` 的高度关系、雷达/相机外参都可能不同；驱动也可能自己发布 `odom→base` 和传感器 TF，若我们再用 `robot_state_publisher`/静态 TF 重复发布，会出现冲突/抖动。
- 关节数：真实机器有 12 条腿关节 + 3 个机械臂关节 + 夹爪关节（可能还有更多），`/joint_states` 数量不等于 12，`EXPECTED_JOINTS=12` 会误报；机械臂在走图时应锁定在收拢姿态，避免重心和碰撞半径变化。
- 对策：实机包定义一份 `robot.yaml`，明确：TF 由谁发布（推荐驱动发布 `odom→base`，`robot_state_publisher` 按官方 URDF 发布关节/传感器静态 TF）、所有 frame/topic、关节名单、雷达/相机外参；逻辑代码读配置，不写死名字。

#### P1-4 Nav2 参数是按 Go2 仿真调出来的

- `robot_radius: 0.35`（Go2 约 0.7 m 机身）；ROSDog 337×172×208 mm，按外接圆可缩到约 0.25 m（含步态摆动和收拢机械臂后实测决定）。当前参数偏保守，3 m 主干道能跑，但窄处浪费空间；缩小后要重新检查通道净距/巡检站位。
- 速度：MPPI `vx_max: 0.5`、`wz_max: 1.9`、`ax_max: 3.0`、`velocity_smoother max_velocity [0.5, 0, 2.0]` 是轮式仿真值；ROSDog 步态最高速度、加减速响应、能否退后/原地转要实测，必须降到稳定值（例如从 0.2–0.3 m/s、0.6–1.0 rad/s 起），否则步态跟不上、打滑、甚至摔倒。
- 容差和进度检查：`general_goal_checker` 0.25 m / 0.25 rad（约 14°）对拍照对位偏松（代码里已经观察到各点朝向偏 8–12°）；`progress_checker` 要求 10 s 内移动 0.5 m（0.05 m/s），步态慢/转向慢时可能误判失败，需要放宽。
- AMCL：`DifferentialMotionModel` + 固定 alpha（0.2）；实机步态打滑、IMU/足式里程计噪声模式不同，需要按实机调 alpha、`update_min_d/a`、`max_beams`（COIN-D6 一圈约 400 点，当前 60 beams 可用）；`laser_max_range: 100` 应改成实际量程（约 12）。
- `behavior_server` 的 spin/backup、`collision_monitor` 的 footprint/frame、`velocity_smoother` 的 odom 话题都要按实机确认；Humble 默认行为树与 Jazzy 不完全一样，必须用 Humble 的默认参数文件重新生成，不能直接复制 Jazzy 的 `nav2_params.yaml`。
- `docking_server` 当前未使用（`base_frame: base_link`），实机若不做自动回充可去掉。

#### P1-5 巡检条件、测量与“模拟”数据

- `simulated_light_lux` 是配置里的假想光照，不是实机传感器读数；曝光增益是在保存 PNG 时乘像素（`image_io.image_to_rgb`），并不调整真实相机曝光。如果岗位验收要求“根据真实光照自动调曝光”，需要接入真实相机曝光控制（V4L2/UVC 参数）或加光照传感器；否则要明确继续保留 `simulated: true` 标注。
- 温度/振动/压力是 `reporting.simulated_measurements` 随机生成的模拟读数，标了 `simulated: true`；实机若需要真实巡检数据，要另购并接入相应传感器。
- 停稳阈值 `stable_linear_speed_mps=0.03`、`stable_angular_speed_rps=0.05` 和 `settle_timeout_s=8`、`image_timeout_s=5` 要按实机步态停止后的残余晃动重测；图像编码要匹配实机相机。

#### P1-6 自动建图路线和遥控在实机上的适用性

- `drive_factory_loop.py` 是开环里程计驾驶，固定速度 0.25 m/s / 0.8 rad/s，段超时 300 s，离障 ≥0.45 m，依赖 `odom` 位姿和真实厂房尺寸；实机步态更慢、odom 可能滑移，直接套用有撞墙风险。
- `teleop_arrow` 发布标准 `geometry_msgs/Twist` 到 `/cmd_vel`，Humble 也适用；但要确认 ROSDog 是否需要先站起/使能步态、最大速度、松开按键后的停车延迟、驱动自身有没有 cmd_vel 超时保护。
- 建议：实机首轮建图**只用遥控**；等 odom 精度、速度、地图坐标验证后，再按真实地图重写自动路线（降低速度、放大超时、按实机半径做碰撞检查），或改用 Nav2 沿路点走图。

#### P1-7 安全、监控与运维

- 实机没有 Gazebo 界面兜底；巡检无人看守时需要：急停/远程停止、速度指令超时自动停车、低电量返航/停止、跌倒/卡住检测（看厂商固件是否有）、防撞激光盲区（0.05–0.06 m 近距看不到，机身半径内要留余量）。
- RViz 建议放在远程 Ubuntu 22.04 PC 上，不在 Pi 5 上跑；需要确认机器人 Wi-Fi/Ethernet、DDS 发现、跨机时钟同步（实机 `use_sim_time=false`，两机时间差会影响 TF/日志；可用 NTP/chrony）。
- `07_cleanup.sh` 的进程清单和 `_common.sh` 的残留判断是按仿真写的，实机要改成检查我们的 ROS 节点/驱动进程，并确保停车/站姿指令先发再杀进程。

#### P2 其他

- ROSDog 自带 3 DOF 机械臂和语音盒、LCD 屏，当前建图/巡检流程用不到；机械臂要收拢锁定，LCD/语音服务如占用资源可在实机镜像中关闭（需确认不会影响底层）。
- 团队目标是将来切换到量产机型，建议从第一天就把“机器人差异”隔离在实机 bringup/配置层，不让巡检逻辑依赖 ROSDog 专属服务。
- 官方仓库/文档在公开网络没有检索到独立的 ROSDog wiki 页面（找到的多是同系列 ROSPug/PuppyPi 页面），采购时应要求提供完整 ROS2 源码、URDF、话题/服务说明和中文技术支持。

---

## 3. 采购重点关注哪些指标参数

### 3.1 硬指标与必问清单

按“不满足就不要买/要换配置”和“到货必须验收”分组。

#### A. 计算平台与系统（先定版本）

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| 控制器型号 | 至少 **Jetson Orin Nano 8 GB**，或 Orin NX；若选 Pi 5 建议 8 GB/16 GB 并加散热 | 板上要同时跑雷达/相机驱动 + slam_toolbox/AMCL + Nav2 + 巡检节点；Jetson 更稳，Pi 5 续航更长但算力紧 |
| 系统与 ROS | 确认是 **Ubuntu 22.04 + ROS 2 Humble**，提供可恢复的系统镜像（SSD/TF 卡备份） | 与公司 Humble 目标一致；要能装 `ros-humble-navigation2`、`nav2-bringup`、`slam-toolbox`、`robot-localization` 等 |
| 架构/权限 | ARM64；有 sudo、SSH、有线网口；能关闭厂商开机自启动的导航/RViz/App 服务 | 我们要接管 SLAM/Nav2，避免和厂商节点抢话题/TF |
| 存储 | 128 GB SSD（Jetson）或 ≥64 GB 高速 TF；建议另配一张备份镜像卡/SSD | 装 ROS + 录 bag + 存地图/照片 |
| 散热与功耗 | 确认散热片/风扇，实测满载温度与功耗 | 厂房连续巡检不能降频 |

#### B. 激光雷达（建图的核心）

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| 型号与接口 | COIN-D6（中国产 ToF）或同档 360° 2D 雷达；明确 UART/USB 转接、波特率、供电 | 现有 SLAM/Nav2 需要标准 `sensor_msgs/LaserScan` 驱动 |
| 视场/频率/分辨率 | 360°、≥10 Hz、角分辨率 ≤1°（COIN-D6 0.9°/400 点/圈） | 与仿真接近；10 Hz 才能满足扫描匹配 |
| 量程/盲区/精度 | 量程 ≥12 m、盲区 ≤0.1 m、近距离精度 ±10 mm 级 | 20×15 m 厂房需要 12 m；盲区决定机器人周围安全距离 |
| 安装位置/高度 | 明确雷达离地高度、是否水平、扫描平面高度；确认支架可调/可加固 | 2D 切片高度直接决定地图内容，和仿真 0.44 m 不同；需重新标定 |
| 环境适应性 | 抗环境光 60 klx、黑色物体/玻璃/反光地面表现、室内光照下噪点 | 厂房灯光/黑色设备可能影响 ToF 回波 |
| 升级空间 | 能否选配/自行更换更高量程或更好精度的 360° 雷达（如 Slamtec C1 等） | 若 12 m 不够或噪声大，留退路 |

#### C. 相机（巡检拍照的核心）

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| 分辨率/帧率 | ≥2 MP（1920×1080 或同类），≥10 fps，RGB | 拍设备正面/HMI 屏要能看清；2 MP 是否够需实拍确认 |
| 视场/焦距 | 广角但畸变可控；确认水平/垂直视场、对焦距离 | 巡检站位距离和取景范围由此决定，需重算 |
| 接口/驱动 | USB UVC；确认 ROS 2 驱动包、话题名、frame 名、图像编码（raw rgb/bgr 而不是仅 MJPEG） | `image_io.py` 只吃 raw 编码；话题/坐标系要能接入 |
| 曝光/低照度 | 支持自动曝光，最好有手动曝光/增益控制；低照度表现 | 现有“调曝光”是软件模拟，真实场景要能调相机曝光 |
| 安装方式 | 相机在机身还是机械臂上；高度/俯仰角；机械臂动作是否带动相机 | 影响相机外参标定和走动时画面稳定 |
| 加固/升级 | 相机支架牢固、线缆不松；不够可换更高像素 USB 相机 | 步态行走有振动，模组易松动 |

#### D. 运动与底盘（影响 Nav2/巡检可达性）

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| 自由度/舵机 | 12 DOF 腿 + 3 DOF 臂；舵机型号、扭矩、寿命、是否可单独更换/备件 | 磨损/跌倒时维修成本 |
| 速度与步态 | 实测前进/后退/横移/原地转向最大速度；加速度；最小转弯半径；能否原地 360°；步态切换/站起/趴下时间 | 现有 Nav2 速度 0.5 m/s、1.9 rad/s 偏大；要按真实步态重设 |
| 越障/地面 | 台阶/门槛/地毯/地砖缝/斜坡能力；轮式或足式打滑情况 | 厂房门槛和地面材质会影响里程计与通过性 |
| 载荷/重心 | 能否加装传感器/相机；机械臂收拢姿态尺寸 | 影响碰撞半径和额外设备 |
| 关节/IMU 反馈 | `/joint_states`、IMU 数据是否标准 ROS 消息、频率；有无足端力/触地检测 | 体检与里程计融合需要 |
| 跌倒/保护 | 跌倒检测、过流保护、急停/远程停止、命令看门狗 | 无人巡检安全 |

#### E. 里程计与定位（采购前必须问清）

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| `/odom` 是否存在 | 话题、类型、frame（odom→base_?）、发布频率、推算方式（IMU/足端运动学/视觉） | 没有 `/odom` 要自己加 EKF，工作量和风险都增加 |
| 漂移测试 | 样机直线 5 m、原地 360°、绕圈 10 圈的位姿误差 | 决定 SLAM 参数、是否加激光里程计/回环重调 |
| IMU 接口 | `sensor_msgs/Imu` 话题、频率、坐标系、是否已融合 | `robot_localization` 融合需要 |
| 速度控制接口 | 是 `/cmd_vel`（Twist）还是自定义服务/动作；是否必须先站起；超时停车；支持横移与否 | 决定适配层和 Nav2 运动模型 |
| 官方导航栈 | 是否预装/自启动 Nav2 或自研导航；能否关闭或替换 | 避免双 SLAM/双 TF/双 cmd_vel |

#### F. 电池、充电与续航

| 关注项 | 要求/建议 | 原因 |
|---|---|---|
| 电池 | 11.1 V 3500 mAh 5C（容量/接口/尺寸确认）；至少买 2–3 块；热插拔是否支持 | 建图+巡检一轮可能超过单块续航 |
| 充电器 | 是否随套件附带平衡充/电源适配器；充电时间；充电时能否开机 | 现场充电流程 |
| 电量读取 | 是否有 `BatteryState`/SDK 电量/低电压告警接口 | 巡检返航与“充电”流程要基于真实电量 |
| 自动回充 | 是否有充电桩/对接触点/自动充电方案 | 公开资料没有；没有就按人工换电设计 |
| 实际续航 | **带 SLAM+Nav2+相机+雷达负载**实测续航（不要只看演示 30/45 分钟） | 规划建图/巡检轮次和备用电量 |

#### G. 软件开放性与文档

| 关注项 | 要求/建议 |
|---|---|
| 源码/镜像 | 提供完整 ROS 2 工作空间源码、系统镜像、固件版本和恢复方式 |
| URDF/xacro | 提供官方 URDF/xacro（含关节、连杆、mesh、传感器外参、机械臂）；最好有 Gazebo 模型（没有也可接受，仿真先用现有 Go2） |
| 话题/服务/动作清单 | 提供 `ros2 topic list -t`、`ros2 service list`、`ros2 node list`、TF 树；说明哪些话题是标准消息 |
| 二次开发 | 明确允许替换导航/SLAM、修改 launch/自启动、安装第三方 ROS 包；提供 Python/C++ SDK 文档 |
| 中文支持 | 中文教程/技术支持/售后；确认质保、发货周期、发票和可提供的培训 |
| 套件清单 | 每个版本（Starter/Standard/Advanced/Ultimate）是否含：主控、雷达、相机、机械臂、语音盒、LCD、电池、充电器、手柄/遥控、线缆；不要买到不含主控/雷达的版本 |
| 价格 | 要正式人民币报价（公开价 $689.99 为 Starter 不含控制器档，国内采购公告有约 ¥5,000/台记录），确认含税/运费/备件 |

### 3.2 到货样机验收测试（先做，再改代码）

| 测试 | 通过标准 |
|---|---|
| 开机/系统检查 | 能进 Ubuntu 22.04，`ros2 --version` 是 Humble；确认无自启动冲突进程 |
| 话题/节点/TF 盘点 | 记录完整 `ros2 topic list -t`、`node list`、`service list`、`tf2_tools view_frames`；确认 `/scan`、`/odom`（或可补）、相机、IMU、关节状态是否存在 |
| 雷达/相机 | `/scan` 频率 ≥10 Hz、点数/角度范围正常；相机能在 RViz/rqt 出图并确认编码、分辨率、帧率 |
| 手动运动 | 能站起/前进/后退/原地转；实测最大速度、停止延迟、急停/超时停车；遥控方向正确 |
| 里程计噪声 | 静止站立 30 s 看 `/odom` twist 抖动；直线 5 m、360° 原地转的误差记录 |
| 电池与续航 | 记录满电到低电报警的时间（在跑驱动+雷达+相机，最好同时跑 SLAM/Nav2） |
| 网络/远程 | SSH、Wi-Fi/以太网稳定；从外部 PC 能看到机器人 ROS 图并 RViz 显示 |

---

## 4. 与当前建图/巡检流程的整合计划（重点）

### 4.0 总体方案：仿真包不动，新增实机包 + 机器人配置层

建议沿用“每个阶段新建独立包”的约定（见 `docs/superpowers/plans` 及现有包命名），**不修改 Go2 仿真包作为实机入口**，
而是新增三个实机包（名称可按团队习惯调整）：

| 新包 | 职责 | 复用现有内容 |
|---|---|---|
| `ros2_demo_rosdog_bringup` | 实机驱动启动（底盘/雷达/相机）、官方 URDF/TF、静态外参、`robot.yaml` 配置、实机 `runtime.env`、体检规则、清理脚本 | `ros2_demo_go2_mapping` 的 `check_rules.py` 思路、`tools/health_snapshot.sh` |
| `ros2_demo_rosdog_mapping` | 实机建图 launch、脚本 00–07、`slam_params_rosdog.yaml`、`dock.yaml`（实机版）、自动路线（后期） | `tools/map_check.py`、`ros2_demo_mapping` 的 `teleop_arrow`、`tools/drive_factory_loop.py` |
| `ros2_demo_rosdog_patrol` | 实机巡检 launch/脚本、`navigation.launch.py`（Humble 版）、`nav2_params_humble.yaml`、巡检点配置、体检 | 复用 `ros2_demo_go2_patrol` 的 `patrol_client` / `navigation` / `conditions` / `reporting` / `image_io` 逻辑（参数化后 import 或抽取） |

核心原则：
1. **只让差异呆在 bringup 和配置文件里**：雷达 frame、base frame、odom 话题、相机话题、关节数、速度上限、机器人半径、雷达量程、相机几何全部写在 `robot.yaml`，SLAM/Nav2/巡检逻辑读配置。
2. **标准 ROS 2 接口优先**：`/scan`、`/odom`（或 `/odometry/filtered`）、`/tf`、`/tf_static`、`/joint_states`、相机 `sensor_msgs/Image`、`/cmd_vel`；厂商接口不标准时在 bringup 层加薄适配节点并打日志。
3. **实机与仿真双轨**：保留现有 Go2 Gazebo 套件继续回归逻辑/脚本/巡检条件，实机只验证硬件差异；测试仍要求两边全绿。
4. **先手动、后自动**：实机建图第一轮只用遥控，确认里程计和地图质量后再启用自动路线和巡检自动导航。

### 4.1 阶段 0：采购前与到货验收（0.5–2 天）

1. **采购前**：把第 3.1 节的必问清单发给幻尔，拿到书面答复/教程链接/源码仓库路径，重点确认：
   - 底盘运动接口（`/cmd_vel` 类型、是否需要站起服务）、`/odom` 是否存在及推算方式、URDF、TC/TF 话题、相机话题/编码、电池/充电接口；
   - 套件版本包含哪些部件（主控、雷达、相机、臂、电池、充电器）；
   - 是否能关闭官方自启动导航、是否允许安装第三方 ROS 2 包。
2. **采购清单**：完整版机器狗（含主控 + 雷达 + 相机 + 臂 + 电池/充电器）+ 备用电池 ×2–3 + 充电器/安全包 + 备用镜像卡/SSD（详见第 5 节）。
3. **到货当天**：按 3.2 节做验收，保存原始系统镜像（dd 备份）；导出 ROS 图/URDF/话题/TF；录一段 5–10 分钟 bag（含 `/scan /odom /tf /tf_static /imu /joint_states /cmd_vel` 和相机）作为后续离线调参基线。
4. **环境准备**：在机器人上确认 Ubuntu 22.04 + Humble 可 apt 安装 `ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization`；建立独立工作空间（不要覆盖厂商自带工作空间）。准备一台 Ubuntu 22.04 + Humble 的 PC/笔记本做 RViz/监控（或在机器人上接显示器键鼠），Mac 的 Jazzy 仅保留做 Go2 仿真。

**验收门槛**：能拿到标准激光/相机/里程计/IMU 数据（或确认能通过适配层获得），底盘能被 `/cmd_vel` 安全控制，且知道官方自启动进程怎么关。

### 4.2 阶段 1：实机 bringup 与配置抽象（3–5 天）

新建 `ros2_demo_rosdog_bringup`：

1. **`config/robot.yaml`**（实机唯一机器人描述）：
   ```yaml
   robot_name: rosdog
   base_frame: <实机，如 base_footprint/base_link>
   odom_frame: odom
   map_frame: map
   odom_topic: /odom            # 若用 EKF 则指向 /odometry/filtered
   scan_topic: /scan
   scan_frame: <实机，如 laser_link/base_scan>
   camera_topic: <实机，如 /front_camera/image_raw 或 /camera/image_raw>
   camera_frame: <实机>
   joint_names: [...]           # 或只要求数量和前缀
   max_linear_speed: 0.25       # 先保守，实测后调
   max_angular_speed: 0.8
   robot_radius: 0.25           # 含步态摆动与收拢机械臂，实测确认
   lidar: {range_min: 0.05, range_max: 12.0, points: 400}
   camera: {width: 1920, height: 1080, encoding: rgb8}
   battery_topic: /battery_state   # 若有；没有则留空，巡检走人工充电流程
   ```
2. **`launch/robot.launch.py`**：
   - 启动厂商底盘/步态驱动、雷达驱动、相机驱动（具体 launch/命令按厂商提供）；
   - 如果官方 URDF 可用：启动 `robot_state_publisher`（`use_sim_time:=false`）并加雷达/相机的静态 TF（或使用 URDF 自带外参）；
   - 若厂商不发布 odom→base TF 且没有可靠 `/odom`：加 `robot_localization` 的 `ekf_node`，输入 IMU + 可用运动学，输出 `/odometry/filtered` 和 `odom→base_footprint`；
   - 若厂商发布的话题名/类型不同：在 launch 里用 remap 或写薄适配节点（例如 TwistStamped→Twist、相机编码转换、frame 重命名），每个失败都记录日志；
   - **明确禁止重复发布**：关闭厂商自带 SLAM/Nav2/自启动导航，确保只有我们的 `slam_toolbox`/AMCL 发 `map→odom`，只有一个 `/cmd_vel` 接收者。
3. **实机 `config/runtime.env`**：`/opt/ros/humble/setup.bash/zsh`、工作空间路径、`ROS_DOMAIN_ID=75`（沿用私有 domain）、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；去掉 `GZ_PARTITION`/`GZ_IP`/Homebrew 路径；保留 bash/zsh 兼容写法。
4. **体检适配**（在 `check_rules.py` 基础上去掉仿真硬编码）：
   - `/clock` 检查改为可选（实机 `use_sim_time=false`，可不检查或检查系统时钟）；
   - 雷达检查：`frame`、点数/频率/有效率从 `robot.yaml` 读；
   - 里程计：frame 对、频率 ≥10 Hz，增加“静止时 twist 噪声”记录；
   - 关节：从配置读期望关节名单/数量（允许 12 腿 + 臂，或只检查存在与频率）；
   - 相机：分辨率/编码/帧率/话题从配置读；
   - TF：`map→scan`、`map→base`、`camera_frame` 可变换；
   - 地图：沿用 0.05 分辨率检查；
   - 增加：电量检查（有电池话题时，电量低于阈值拒绝出发）、IMU/急停/驱动状态检查（按厂商能力）；
   - 巡检的 Nav2 生命周期检查改为 **Humble 实际节点清单**（不含 Jazzy 的 `route_server`/`docking_server`），清单可配置。
5. **测试**：为 `robot.yaml` 解析、remap 配置、体检规则写单元测试；原有 Go2 测试全部保留并必须继续通过（不得为实机放宽旧断言）。
6. **脚本**：提供实机的 `00_selftest.sh`（构建/测试/残留节点/配置检查）、`01_start.sh`（启动 robot.launch + RViz 可选 + 体检）、`07_cleanup.sh`（先停车/站立再停我们启动的节点；不杀无关系统服务）。

**阶段验收**：实机上能一键起 bringup，RViz 看到雷达点云/相机图/机器人模型/TF；新体检各项 PASS；能用 `teleop_arrow` 让机器狗按方向键安全走动和停下。

### 4.3 阶段 2：建图流程整合（3–5 天 + 实跑）

把 `mapping.md` 的七步逐项映射到实机：

| 原步骤（仿真） | 实机做法 | 需要改/新增 |
|---|---|---|
| 0 自测 | 构建 + 测试 + 检查残留 ROS 节点（不再 `pgrep gz sim`）+ 检查 `robot.yaml`/实机 `dock.yaml` | 新 `00_selftest.sh`、`_common.sh` 改造 |
| 1 T1 启动 Gazebo + Go2 + SLAM + RViz + 体检 | T1 启动 `robot.launch.py` + `slam.launch.py`（`use_sim_time:=false`）+ RViz（远程 PC 可选）+ 实机体检 | 新 `mapping.launch.py`（实机版）、`slam_params_rosdog.yaml` |
| 2 T3 录包 | 录 `/scan /odom /tf /tf_static /cmd_vel /joint_states`（有就录 `/imu`、相机可选）；不再要求 `/clock`；`ros2 bag info` 检查可选话题 | 新 `03_record_bag.sh`、话题清单配置化 |
| 3 T4 监控 | `06_monitor.sh` 显示 TF `map→base` 位姿、速度、话题频率；不依赖 Gazebo | `monitor` 读配置中的 base/odom 话题 |
| 4 T2 走图 | **第一轮仅遥控**：`teleop_arrow`（速度按 `robot.yaml` 限速，例如 0.15–0.25 m/s、0.5–0.8 rad/s），走遍真实场地并回环；自动路线待 odom/速度验证后，用真实地图坐标重写 `route_<site>.yaml`（低速、长超时、避障检查） | 实机 `04_drive.sh`；初期禁用/不启用自动路线 |
| 5 存候选地图 | 实机 `/map` 用 `map_saver_cli` 保存，保持候选目录、`map_check`、不改名规则 | `05_save_map.sh`（检查“有没有在跑”改为实机节点） |
| 6 人工验收转正 | 同现有：sips/预览看图、四项检查、`--promote` | 复用 `05_save_map.sh --promote/--rollback/--list` |
| 7 收尾 | 先发停车/站姿指令，再 Ctrl-C + 实机清理脚本 | 新 `07_cleanup.sh`、`_common.sh` 的进程模式 |

关键改动和标定：

1. **坐标原点与 `dock.yaml`**：实机从选定的充电点/出发点开机并开始建图，此时该点通常就是 map 原点 `(0,0,0)`；建图完成后把实机 `dock.yaml` 设为 `(0,0,0,0)`（若实际位姿有偏移则实测填写）。巡检的 `charging_point` 必须与它一致（沿用现有测试约束）。
2. **`slam_params_rosdog.yaml`**：以现有 `slam_params.yaml` 为底，改：
   - `max_laser_range` → 实测量程（约 12.0）；`min_laser_range` → 盲区（0.05/0.06）；
   - `resolution: 0.05`、`base_frame`/`odom_frame`/`scan_topic` 来自 `robot.yaml`；
   - `transform_timeout`、`tf_buffer_duration` 等根据实机 CPU 负载调；
   - `correlation_search_space_smear_deviation`、`coarse_angle_resolution`、回环参数先用现值和实机 bag 回放验证：用现有方法（录实机 bag，离线回放，比较墙厚/重影/漂移）逐项确认；实机噪声和 odom 不同，不能假设 0.02/0.0087 一定最优。
3. **地图质量验收**：沿用 mapping.md 的四项检查（轮廓/布局/连通/质量），验收对象是**真实场地地图**；“布局/对称/20×15”这些针对仿真厂房的自动测试只用于仿真包，实机地图用 `map_check.py` 检查文件可读、点位空闲格和人工看图验收。
4. **自动建图路线的准备工作**（不阻塞首轮）：
   - 验证 odom 精度和重复性：同一路线走 2–3 圈、起点终点误差、原地转向误差；
   - 在新地图坐标下重画路线（充电点为起点终点，离障 ≥ 机器人半径 + 安全余量），速度降到步态稳定值，段超时按实际速度放大约 2 倍；
   - 改 `drive_factory_loop.py` 的默认参数来源为 `robot.yaml`（不硬编码速度），并增加“odom 丢失/超时停车”保护；
   - 路线验收仍要求终点回到充电点，利用重访做回环修正。

**阶段验收**：实机建图七步走通；候选地图人工验收合格并转正；`map_check` 通过；实机 bag 可离线回放复盘；所有实机与仿真测试通过。

### 4.4 阶段 3：巡检流程整合（5–7 天 + 实跑）

把 `patrol.md` 的六步映射到实机：

| 原步骤（仿真） | 实机做法 | 需要改/新增 |
|---|---|---|
| 0 自测 | 构建/测试/残留检查 + 用实机正式地图检查巡检点与充电点（`map_check`）+ 打印核心参数 | 新 `00_selftest.sh`，地图和点位换成实机配置 |
| 1 T1 启动（Gazebo + Go2 + 地图 + Nav2 + RViz + 体检） | 启动 `robot.launch.py`（取代 `sim.launch.py`）+ `navigation.launch.py`（实机版，Humble）+ 地图/AMCL/Nav2 + RViz 远程可选 + 实机巡检体检 | 新 `patrol.launch.py`；Humble 版 `navigation.launch.py`、`nav2_params_humble.yaml` |
| 2 T3 监控 | 同现有 `patrol_monitor`（读 `/patrol/event`），位姿读 TF `map→base`；只读 | 话题/frame 配置化 |
| 3 T4 录包 | 录 `/scan /odom /tf /amcl_pose /patrol/event` + 可选 `/imu /map /cmd_vel /joint_states /plan`；相机仍可 `--with-camera` | 话题清单按实机存在情况检查 |
| 4 T2 巡检 | 同现有六步流程：12 个点（实机点位/数量可配）逐点导航 → 停稳/相机/光照条件 → 拍照存档 → 返航 → 充电 | 复用 `patrol_client` 逻辑；配置、话题、阈值、充电按实机改 |
| 5 收尾 | 停车/站立 → 停进程 → 实机清理 | 同实机 07 脚本 |

关键改动：

1. **Humble 版导航层**
   - 以机器上 `nav2_bringup/params/nav2_params.yaml`（Humble 自带）为底，重新应用项目修改，不要直接拷 Jazzy 的 `nav2_params.yaml`；
   - 删除/不启用当前不存在的 Jazzy 专有节点（`route_server`、`docking_server` 等；以 Humble 实际安装为准），确认 `collision_monitor`/`velocity_smoother` 在 Humble 可用；
   - `navigation.launch.py` 通过 RewrittenYaml 改写：`robot_base_frame`（实机 frame）、`robot_radius`（实测，如 0.22–0.25 m）、`initial_pose.x/y/yaw`（实机 `dock.yaml`，从原点或实测位姿开始）、`use_sim_time=false`、AMCL/Mppi 的 `scan_topic`、激光量程等；
   - MPPI 若在所选 Humble 小版本不可用或参数键不同，则用 Humble 默认 DWB 作为后备，不要在实机上边跑边试错。
2. **Nav2 参数按实机步态重调**（先保守再放开）：
   - 限速：`vx_max`、`vx_min`、`wz_max`、`ax/az`、velocity_smoother 上下限先取稳定小值（例如 0.2–0.3 m/s、0.6–1.0 rad/s），实测步态能跟随且不打滑后再提；
   - `progress_checker`：放宽移动半径/时间（例如 0.3 m / 15–20 s），避免步态慢被误判卡住；
   - `general_goal_checker`：`xy_goal_tolerance`/`yaw_goal_tolerance` 按拍照对位精度重新定（当前 0.25 m/0.25 rad 会让朝向偏 8–12°，可收紧或到点后原地微调）；
   - AMCL：确认运动模型（默认差速；若 ROSDog 支持横移且 `/cmd_vel` 有 `linear.y` 再考虑 omni）、调 alpha/`update_min_d/a`/`max_beams`、`laser_max_range` 改约 12、`laser_min_range` 改约 0.05；
   - 行为树恢复动作：实测 ROSDog 的原地旋转、后退、等待；若后退/大步转向不稳定，调整 recovery 行为或行为树；
   - costmap：`robot_radius`、inflation、obstacle/raytrace 距离按实机量程和通道净距核对。
3. **巡检点与相机**：
   - 在实机正式地图上重新布点（设备正面、可到达空闲格、离最近障碍 ≥ 机器人半径 + 安全余量），保持“绕一圈不折返”的点序；
   - 按 ROSDog 相机实际高度/位置/视场重算站位距离和朝向，先用实拍确认设备正面对焦、HMI 可读，再固化到配置文件；
   - `patrol_config.py` 的 `RobotConfig` 增加/读取实机话题和 frame（`odom_topic`、`base_frame`、`camera_topic`、`camera_frame`）；`patrol_client.py` 订阅 `/odom` 的地方改为读配置；
   - `image_io.py` 根据实机相机编码检查（编码不受支持时在驱动层转换，不要静默失败）。
4. **巡检条件、曝光、读数与充电**：
   - 保留“停稳 + 相机出图 + 光照/曝光”的条件框架；停稳阈值按实机步态站立/停止实测调整（记录 odom twist 噪声后再定）；
   - `simulated_light_lux` 仍是模拟值；若要真实光照，接入相机实际曝光控制或光照传感器，并把配置/事件中的 `simulated` 标志改对；
   - 温度/振动/压力读数目前是模拟随机数（`simulated: true`），实机若需要真实数据需另配传感器；
   - 充电：若厂商提供电量话题，巡检前检查电量、返航后读真实电量并记录充电状态；若没有自动充电，返航到充电点后记录“到达充电点，等待人工充电/换电”并明确标 `manual`，不要伪造成 100%。低电量阈值触发提前返航/中止。
5. **安全与可观测性**：
   - 巡检前体检增加电量、急停/驱动状态；运动前先确认机器人站立稳定；
   - 所有速度命令在驱动层有超时停车；加一个一键远程停止脚本（发布零速 + 调用厂商停止/趴下服务，若提供）；
   - 先单点、短路线测试，再全圈；全程有人值守；记录 bag 和事件，失败原因可追溯；
   - RViz 在远程 Ubuntu 22.04 PC 上跑，确认两机时间同步（chrony/NTP）。

**阶段验收**：巡检测试全部通过；实机 12 个点（实机配置为准）按序全部成功或按规则跳过、照片可读、回到充电点并如实记录充电/电量状态；结果目录格式（`images/`、`records.jsonl`、`summary.json`）与现有保持一致；Ctrl-C 能取消导航并停车保存。

### 4.5 阶段 4：回归、双轨与量产准备（持续）

- Go2 仿真包保持原样，继续跑全部测试和仿真验证；实机包单独跑自己的测试；两边共享的巡检逻辑改动必须在两边测试通过。
- 把这次新增的机器人差异沉淀为“机器人 profile”机制：以后换量产机型只新增 `robot.yaml` + bringup 驱动适配，建图/巡检流程、地图格式、结果格式不变。
- 车规/量产注意：标定外参（雷达/相机/IMU 安装位置）、速度上限和电池策略写进配置并有版本号；记录硬件序列号和固件版本；不要依赖厂家演示 UI/自启动服务。
- 时间估算（仅供参考，取决于厂商接口开放程度和现场测量）：阶段 0 约 1–2 天；阶段 1 约 3–5 天；阶段 2 约 3–5 天 + 实跑；阶段 3 约 5–7 天 + 实跑；加现场标定/调参，整体约 3 周左右。

### 4.6 现有文件改动清单（实施时对照）

| 现有文件/包 | 是否改动 | 说明 |
|---|---|---|
| `src/ros2_demo_go2_mapping/*`、`src/ros2_demo_go2_patrol/*` | 尽量不动 | 保留仿真入口；若要把公共逻辑抽成参数化，需保证原测试全部通过 |
| `ros2_demo_go2_mapping/ros2_demo_go2_mapping/check_rules.py` | 复用/参数化 | 去掉 `EXPECTED_JOINTS=12`、`base_scan`、`odom→base_footprint`、`/clock` 硬编码，由配置传入 |
| `pre_drive_check.py` / `patrol_preflight.py` | 复用/参数化 | 增加/关闭仿真时钟项，Humble 生命周期节点清单，实机电量/相机编码检查 |
| `patrol_config.py` / `patrol_client.py` | 复用/参数化 | 新增 odom 话题、相机编码、充电/电量回调；阈值可配 |
| `ros2_demo_navigation/config/nav2_params.yaml` | 不直接用于实机 | 新建 `nav2_params_humble.yaml`，按 Humble 默认重建 + 项目修改 |
| `ros2_demo_go2_patrol/launch/navigation.launch.py` | 复用思路 | 实机版改写 frame/radius/initial_pose（从实机 `dock.yaml` 读） |
| `tools/map_check.py`、`ros2_demo_go2_patrol/image_io.py`、`reporting.py`、`conditions.py` | 基本复用 | 只需确认实机地图/相机编码/字段兼容 |
| `tools/drive_factory_loop.py` | 参数化 | 速度/超时从配置读取；新增 odom 超时/丢点保护 |
| `ros2_demo_mapping` 的 `teleop_arrow` | 复用 | 确认 Humble 下 `/cmd_vel` Twist 兼容、限速参数 |
| 新增 | 新建 | `ros2_demo_rosdog_bringup`、`ros2_demo_rosdog_mapping`、`ros2_demo_rosdog_patrol` 及上述配置/脚本/测试 |

---

## 5. 除机器人本体外还需要采购的设备

| 类别 | 物品 | 说明 |
|---|---|---|
| 主控（必选） | Jetson Orin Nano 8 GB（或 Orin NX）或 Raspberry Pi 5 8/16 GB + 散热 | 不要买“不含控制器”的 Starter 档；建议 Jetson Orin Nano 以上，Pi 5 需实测 SLAM+Nav2 负载 |
| 电池/充电（必选） | 同型号 11.1 V 3500 mAh 5C 锂电池 ×2–3、平衡充电器/电源适配器、防爆充电袋、电压测试仪 | 续航 30/45 min 只是演示值；建图+巡检需轮换电池 |
| 充电方案（按需） | 自动充电桩/充电触点（若厂商没有则自行设计或改人工换电流程） | 公开资料未提供自动回充，不能假定 |
| 主控/调试 PC（强烈建议） | Ubuntu 22.04 + ROS 2 Humble 笔记本/工控机（或虚拟机/双系统）；HDMI 线、键鼠 | 跑 RViz、SSH/VNC、录 bag、离线回放调参；Mac 的 Jazzy 仅用于现有仿真，避免与机器人 Humble 混用 |
| 网络 | 独立 Wi-Fi 路由器/AP（2.4/5 GHz）、网线、交换机 | 厂房/实验室 DDS 多机发现与远程监控；必要时用于隔离机器人网络 |
| 存储/备份 | 备用 microSD/SSD、镜像备份盘、USB 移动硬盘 | 备份官方系统镜像、录 bag（几 GB/轮） |
| 相机（按需） | 更高分辨率/更好低照度的 USB 相机、相机支架/延长线 | 2 MP 广角若拍不清 HMI 屏或低照度差，必须升级；机械臂振动大时需加固支架 |
| 真实巡检传感器（按需） | 光照传感器（lux）、红外测温、振动传感器、压力传感器（USB/I2C/串口） | 现有温度/振动/压力是模拟读数、光照靠配置；若验收要求真实数据则要买 |
| 安全/现场 | 急停/遥控停止装置（若本体没有）、安全围栏/锥桶、地面标记胶带、卷尺、水平尺、灭火器 | 首批实机测试和现场测绘；LiPo 电池安全 |
| 工具/备件 | 螺丝刀/内六角、万用表、备用舵机/小腿件、线缆 | 步态磨损、调试磕碰；向厂商确认可单独购买备件 |

提示：相机、激光雷达、主控、电池、充电器是否已含在不同套件版本里，务必在报价单中逐项写清，避免重复购买或漏买（Starter 不含控制器的公开价不能作为完整可用配置的预算）。

---

## 6. 风险与待确认问题清单

### 6.1 风险

1. **里程计/运动接口风险（高）**：若 ROSDog 没有可用 `/odom` 或只提供自定义运动接口，需要额外做 EKF/适配，周期和实机精度风险显著增加；最坏情况要加激光里程计或改造底层。
2. **官方软件黑盒风险（中高）**：若官方 ROS 2 镜像是封装/不可替换的导航栈，需要我们改固件或与厂商服务共存，排障成本高。
3. **续航与充电风险（中高）**：30/45 min 演示续航、无自动回充；一轮完整建图+巡检可能需要换电，现场流程需重新设计。
4. **地图/点位/相机几何重做风险（中高）**：20×15 仿真厂房作业不能直接作为实机验收；真实场地测绘、相机站位重标定是额外工作量。
5. **步态稳定性风险（中）**：四足步态在光滑地面/门槛、载重/机械臂收拢状态下可能打滑或跌倒；导航限速/避障/急停必须实测。
6. **Humble 版本迁移风险（中）**：本机没有 Humble 实测环境（见 Q9.6），Nav2 参数、行为树、生命周期和部分 launch 用法需在机器人上重建并回归。
7. **公开参数误差风险（中）**：ROSDog 部分参数来自公开页面/搜索摘要（舵机型号、电池容量、套件清单、价格），可能随批次变化；以书面规格和样机为准。

### 6.2 采购前发给厂商的问题（可直接复制）

1. ROSDog 当前版本的完整套件清单和价格（含主控/雷达/相机/机械臂/电池/充电器/线缆/遥控）？Starter 不含控制器价是否含雷达和相机？
2. 预装系统是否 Ubuntu 22.04 + ROS 2 Humble？是否提供源码工作空间、URDF/xacro、Gazebo 模型？是否允许安装第三方 ROS 2 包并关闭官方自启动导航？
3. 底盘对外控制接口是什么：`/cmd_vel`（`geometry_msgs/Twist`？）还是服务/动作？是否需要先调用站起/使能步态服务？速度指令超时会不会自动停？支持哪些速度范围（前后/横移/原地转）？
4. `/odom` 是否存在、话题/类型/frame/频率/推算方式？IMU 是否发布标准 `sensor_msgs/Imu`？直线/转向里程计误差量级？
5. 官方 ROS 2 包是否使用 Nav2/AMCL/slam_toolbox？节点/话题/服务列表能否提供？默认跑到多少 Hz？是否自带 map→odom TF？
6. 雷达 COIN-D6 是否标配？扫描话题/坐标系/驱动包？安装高度/是否可换其他 360° 雷达？
7. 相机型号、分辨率、帧率、视场角、接口和 ROS 驱动话题/编码？是否支持曝光/增益控制？安装位置和俯仰角？
8. 12 个腿关节 + 3 个臂关节 + 夹爪的 `/joint_states` 数量和关节名单？机械臂能否收拢锁定？
9. 电池型号/容量/接口、充电器是否标配、是否支持热插拔、是否有电量读取接口/话题/低电压保护？满负载（雷达+相机+SLAM+Nav2）实际续航？
10. 是否支持自动回充/充电桩？如果不支持，是否有预留接口或推荐方案？
11. 舵机型号/扭矩/寿命、是否可单独购买备件？是否支持跌倒保护/过热保护？
12. 计算平台不同配置（Pi 5 / Orin Nano / Orin NX）的价格、重量、续航、内存/存储、能否流畅跑同时 SLAM + Nav2 + 相机？
13. 是否提供中文文档、ROS 2 教程、技术支持、质保和发货周期？是否可提供样机演示或试用？
14. 是否允许我们修改/替换系统镜像与导航栈，固件升级是否影响二次开发？

---

## 7. 参考来源

- 幻尔官方 ROSDog 产品页：<https://www.hiwonder.com/products/rosdog>（中文站 <https://hiwonder.com.cn/product-detail/ROSDog.html>）；本次通过公开搜索摘要引用，未能直接抓取页面正文，采购前以厂商正式规格书为准。
- COIN-D6 激光雷达公开规格与说明书（dToF、0.05–12 m、10 Hz、0.9°、UART 230400 等，来自搜索结果中的产品页/说明书链接）。
- 幻尔同系列 ROS 2 机器人 wiki（ROSPug 激光雷达课程等）：<https://wiki.hiwonder.com/projects/ROSPug/en/latest/docs/8.Lidar_Course.html>；ROSDog 独立 wiki 页面未检索到。
- 本仓库依据：`docs/mapping/mapping.md`、`docs/patrol/patrol.md`、`docs/question.md` Q9.6、`docs/DEVELOPMENT_PLAN.md`、`src/ros2_demo_go2_mapping/`、`src/ros2_demo_go2_patrol/`、`src/ros2_demo_navigation/config/nav2_params.yaml`、`src/ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro`、`tools/`。
