# Go2 厂房巡检仿真 · 15 分钟演示规划

> 依据：`docs/patrol/patrol.md`、`docs/robot/report.md`、`docs/robot/rosdog_bringup.md`、`src/ros2_demo_go2_patrol/`、`src/ros2_demo_go2_mapping/`、`src/ros2_demo_robot_profile/`、`src/ros2_demo_rosdog_bringup/`、`src/ros2_demo_navigation/config/nav2_params.yaml`，以及 2026-12-15 无界面实跑产物 `patrol_results/20261215_140007_139355/`。
> 演示定位：一条命令起仿真、一条命令跑巡检，**自动完成 12 个点位拍照 + 条件不满足自动调曝光 + 返航充电**，全程不需要人工接管。

---

## 目录

1. [演示目标与一句话主线](#1-演示目标与一句话主线)
2. [15 分钟时间轴](#2-15-分钟时间轴)
3. [演示前准备（T-30 分钟）](#3-演示前准备t-30-分钟)
4. [现场操作流程（四终端）](#4-现场操作流程四终端)
5. [界面看什么](#5-界面看什么)
6. [系统架构与核心逻辑](#6-系统架构与核心逻辑)
7. [核心代码地图](#7-核心代码地图)
8. [核心配置](#8-核心配置)
9. [实测数据与验收口径](#9-实测数据与验收口径)
10. [真机采购与接入重点（汇报部分）](#10-真机采购与接入重点汇报部分)
11. [风险与兜底](#11-风险与兜底)
12. [预期提问速答](#12-预期提问速答)
13. [一页速查](#13-一页速查)

---

## 1. 演示目标与一句话主线

**一句话主线**：一台机器狗从充电桩出发，按“绕一圈不折返”的路线依次到 6 台设备正面的 12 个巡检点，每个点判断条件、必要时自动调曝光、拍照存档；最后回到充电点模拟充电。

15 分钟里要让听众带走三件事：

1. **跑得通**：Gazebo 仿真 + RViz 可视化 + 导航 + 巡检全流程自动执行到结束。
2. **讲得清**：三层分工（仿真层 / 导航层 / 巡检层）、单点巡检的“导航 → 停稳 → 判条件 → 拍照 → 记录/跳过”闭环。
3. **有依据**：配置驱动（改 YAML 就能改点位/参数）、结果落盘（照片、事件、总结）、自动化测试覆盖。

---

## 2. 15 分钟时间轴

**推荐做法：会议开始前 5 分钟就把 T1 起好并等到 `巡检体检通过`**，Gazebo 和 RViz 停在初始画面，开场直接指着界面讲，避免现场等启动或加载世界失败。T3 监控也提前开好。

| 时间 | 画面 / 动作 | 讲解要点 |
|---|---|---|
| 0:00 – 1:30 | 展示 Gazebo + RViz 初始画面；切到架构图（第 6.1 节） | 场景：20×15 m 厂房、6 台设备、充电桩；目标：自动巡检；架构：一条命令起三层，巡检客户端通过 `/navigate_to_pose` 驱动 Nav2 |
| 1:30 – 4:00 | **Gazebo 窗口**：指布局、6 台设备、充电桩、出生位姿；**RViz 窗口**：指地图、TF、相机画面、代价地图 | 仿真层：Go2 模型（隐藏轮子 + DiffDrive 行走、雷达、前置相机、步态动画）；地图是建图后转正的 `factory_20x15`；AMCL 初始位姿 = 出生点 = 充电点 (9.40, 2.15, 0°)，唯一出处 `dock.yaml` |
| 4:00 – 4:30 | **T2 终端**运行 `02_run_patrol.sh`，展示 30 秒体检通过 | 巡检前再次体检；解释启动时 10 项体检（时钟/雷达/里程计/关节/TF/地图/相机/AMCL/Nav2 生命周期/动作服务器）是“防呆” |
| 4:30 – 7:30 | 巡检进行中：**T3 监控**滚事件、**RViz** 看红色全局路径 / 蓝色局部路径 / 机器人移动 / 绿色粒子云散开、**Gazebo** 看对角小跑；到 `machine_nc_left` 时停下来讲 | 单点闭环：导航（失败重试 1 次）→ 等停稳（≤0.03 m/s、≤0.05 rad/s）→ 等新图 → 条件判定 → **80 lux 不足 → 曝光 ×1.5 → 重试成功** → 存 PNG + 记录位姿/时间/模拟读数 |
| 7:30 – 9:30 | 巡检结束：T2 打印结果表；打开结果目录 `images/` 看几张 PNG、`summary.json` | 12 个点全部成功、0 跳过；返航充电 35% → 100%；结果目录三件套：`images/`、`records.jsonl`、`summary.json`；模拟读数带 `"simulated": true` |
| 9:30 – 12:00 | 切到代码：先讲三层入口文件，再讲 `patrol_client.py` 主流程、`conditions.py` 判条件、`navigation.py` 重试 | 核心代码路线见第 7 节；强调纯函数可测（条件判定、配置校验、图像保存不依赖 ROS） |
| 12:00 – 13:30 | 切到配置 `go2_factory_20x15.yaml` + `dock.yaml` + `robot_profile` / site 配置 | 配置驱动：点位/光照/重试/阈值/充电在巡检 YAML；机器人 frame/话题/限速在 RobotProfile，地图/点位/仿真真机在 SiteConfig；Nav2 机器人相关值从 profile 改写 |
| 13:30 – 15:00 | 收尾：测试与验收（第 9 节）、**真机采购与接入路线（第 10 节）**、一句话总结、Q&A | 当前巡检包 217 条、建图包 374 条、共享配置/实机 bringup 测试通过；今天无界面实跑全程 2 分 36 秒 |

**如果打算现场从零启动 T1**：把 0:00–1:30 改成“运行 `01_start_sim.sh`”，启动约 7 秒出体检结果（Gazebo 首次加载世界会慢一些），边等边讲架构；后续时间相应压缩到 4:00–7:00 讲界面、7:00–9:00 看结果即可。**不建议压缩“巡检运行中”的观察时间**。

---

## 3. 演示前准备（T-30 分钟）

按顺序做，全部通过再上台：

1. **清残留**
   ```bash
   cd ~/Desktop/ros2-demo
   bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill
   ```
   收尾标准：打印 `没有残留进程`。
2. **自测**（不启动仿真）
   ```bash
   bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh --no-build
   ```
   最后一行应为 `自测通过`；同时会打印地图尺寸、出生点、巡检点和核心参数，**记下实际的地图尺寸**（当前 `maps/factory_20x15.pgm` 是 1127 × 427 格，和 `patrol.md` 示例里的 1082 × 359 不是同一张图，演讲时以终端实际输出为准）。
3. **确认正式地图已就位**：`src/ros2_demo_go2_mapping/maps/factory_20x15.yaml` 和 `.pgm` 都存在。注意 `patrol.md` 第 4 节仍写着“正式地图要你亲手重建并转正”的待办，但当前仓库里已有该地图文件（12-15 13:54 生成）。**演示前必须用这份地图完整走一遍下面的步骤 4–6**，确认体检的“地图”一项和 12 个点都正常。
4. **启动 T1**（建议提前起好）
   ```bash
   bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh
   ```
   等到 `巡检体检通过`（10 项全 `[PASS]`），确认 Gazebo 窗口和 RViz 窗口都正常显示。
5. **开 T3 监控**
   ```bash
   bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh
   ```
   应每 2 秒刷一行位姿，初始 `x=9.40 y=2.15 朝向 0.0°`。
6. **预演一轮 T2**（真实耗时摸底）
   ```bash
   bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh
   ```
   记录 GUI 下的实际总耗时（无界面实测 2 分 36 秒）。跑完看结果表最后一行 `巡检结束：succeeded`，打开一张 PNG 确认拍到设备正面。
7. **准备展示素材**：
   - 终端窗口排版：T1 全屏/大窗显示 Gazebo + RViz，T2 专门跑巡检，T3 监控。
   - 提前在 Finder 打开 `patrol_results/`，方便结束后 `open patrol_results/<时间戳>/images/machine_nc_left.png`。
   - 可选：把本文件第 6 节的架构图放到一页 PPT 或单独窗口，方便 0:00 讲架构。
8. **重要提醒**：`patrol.md` 第 4 节明确列出四项“仍需人工确认”：照片拍到设备、机器狗在 Gazebo 里的姿态、RViz 画面、用正式地图完整跑一轮。**今天这次预演就是把这四项确认掉**；如果预演发现界面问题，优先按第 11 节兜底，不要带着未验证的界面上台。

---

## 4. 现场操作流程（四终端）

四个终端各管一件事，全程不用再开新的；T3/T4 可选。

| 终端 | 管什么 | 命令（均在仓库根目录执行） | 做完标志 |
|---|---|---|---|
| T1 | 地图、仿真、导航 + RViz + 自动体检 | `bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh` | `巡检体检通过` |
| T2 | 巡检 | `bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh` | 结果表 + `巡检结束：succeeded` |
| T3 | 监控（只读） | `bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh` | 每 2 秒刷位姿、事件逐条打印 |
| T4 | 录包（可选，演示不必须） | `bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh` | `Recording...`，Ctrl-C 后 `bag 可用` |

**收尾**：T3 按 Ctrl-C → T1 按 Ctrl-C → 跑 `bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh`，看到 `没有残留进程`。

**手动敲 ros2 命令的终端**（现场 Q&A 想查话题时）先执行：

```bash
source src/ros2_demo_go2_mapping/config/runtime.env
```

否则在别的 ROS domain 里看不到话题和节点（私有 `ROS_DOMAIN_ID=75`、`GZ_PARTITION=ros2demo_go2_mapping`）。

---

## 5. 界面看什么

### 5.1 Gazebo 窗口

- **世界**：20 m × 15 m 横向对称厂房（x ∈ [-10, 10]，y ∈ [-7.5, 7.5]），原点 (0, 0) 在厂房中心。主干道宽 3 m 沿 x 轴贯通东西两扇大门。
- **设备布局**：6 台大型设备在主干道两侧（x = -5 / 0 / +5，北侧 y = +2.30，南侧 y = -2.30，正面都朝主干道）；四角各一排长货架；北侧 3 排、南侧 3 排双人办公桌椅；充电桩一个，贴东墙、东门北侧（桩体正面 x = 9.88）。
- **Go2 出生**：东门北侧墙边、充电桩正前方 `(9.40, 2.15)`，朝向 0°（车头朝充电桩）。出生点在 `src/ros2_demo_go2_mapping/config/dock.yaml`，同时是充电点和巡检出发点。
- **机器狗外观**：真实 Go2 网格 + 12 个关节。**机身靠两个隐藏小轮子行走（DiffDrive），腿由 `gait_anim` 节点按速度做对角小跑步态动画，脚不参与受力**（原因：VelocityControl 驱动带关节的模型会物理发散，改 DiffDrive 后日志 0 条 invalid poses）。行驶时看四腿交替摆动，停下回到站姿。
- **传感器**：顶部 2D 激光雷达 `base_scan`（离地 0.44 m、360°、10 Hz），前置相机 `front_camera`（640×480 RGB、10 Hz，在 RViz 里看画面）。
- 初始相机已设为厂房正南上空俯视，整座厂房入镜。

### 5.2 RViz 窗口（`rviz/patrol.rviz`）

顶视图，Fixed Frame = `map`。左侧 Displays 面板从上到下：

| 显示项 | 话题 | 演示时看什么 |
|---|---|---|
| Grid | — | 参考网格 |
| Map | `/map`（Transient Local / Reliable） | 转正的地图，灰/白/黑 |
| Global Costmap | `/global_costmap/costmap` | 全局代价地图（半透明） |
| Local Costmap | `/local_costmap/costmap` | 局部滚动代价地图 |
| Global Plan | `/plan`（红色线） | Nav2 全局路径，随目标切换 |
| Local Plan | `/local_plan`（蓝色线） | 控制器局部轨迹，跟着机器人走 |
| Amcl Particles | `/particle_cloud`（`nav2_rviz_plugins/ParticleCloud`，绿色箭头） | 机器人开始移动后出现，粒子云散开/收敛表示定位置信度 |
| RobotModel | `/robot_description` | Go2 模型，和 Gazebo 一致 |
| TF | — | `map → odom → base_footprint → base/base_scan` 链路 |
| LaserScan | `/scan`（红色点） | 雷达点云与地图墙体的贴合程度 |
| Front Camera | `/front_camera/image_raw` | 前置相机实时画面；在 Displays 最下面，可拖出来放大；到点拍照时正好是这张图 |

> 注意：粒子云必须用 `nav2_rviz_plugins/ParticleCloud`（旧版 `PoseArray` 会订阅同名话题导致录包时类型冲突），当前配置已是新版。

### 5.3 终端输出

- **T1 体检**：`---------------- 巡检前体检 ----------------`，10 项 PASS，最后一行 `巡检体检通过（用时 x.x s）：10 项全部正常，可以开始巡检了`。
- **T3 监控**（每 2 秒一行位姿 + 事件）：
  ```text
  [15:30:01] 开始巡检：12 个点位，充电点 charger
  [15:30:01] 前往第 1/12 个巡检点 machine_ne_right（machine_ne）
  [15:30:15] 位姿 x=4.80 y=-0.12 朝向 88.4°   进度 1/12（...）   成功 0  跳过 0
  [15:30:17] 已拍照：images/machine_ne_right.png（曝光 ×1，位姿 x=5.62 y=-0.20）
  ```
- **T2 巡检结束**：结果表逐点列出“成功/跳过 + 实际位姿 + 朝向 + 照片路径”，以及 `充电：已回到充电点并充满（模拟充电，35% → 100%）`、`结果目录：...`、`巡检结束：succeeded`。
- **结果目录** `patrol_results/<时间戳>/`：
  - `images/<点位名>.png`：12 张照片（跳过点无文件）；
  - `records.jsonl`：逐条事件（`run_started`、`navigation_started/succeeded/failed`、`condition_failed/adjusted`、`photo_saved`、`point_skipped`、`return_*`、`charging_*`、`run_finished`）；
  - `summary.json`：每点实际位姿、照片路径、曝光增益、有效光照、模拟读数、充电结果。

---

## 6. 系统架构与核心逻辑

### 6.1 分层架构与数据流

```text
┌──────────────────────────── 巡检层 ────────────────────────────┐
│ go2_patrol_client (T2)      go2_patrol_monitor (T3)            │
│   │  /navigate_to_pose (Action)     ▲ /patrol/event (String JSON)│
│   │  订阅 /odom、/front_camera/image_raw、TF(map→base_footprint) │
│   ▼                                 │                          │
│ go2_patrol_preflight（10 项体检）   输出 patrol_results/         │
└───────────────────────────────────────────────────────────────┘
┌──────────────────────────── 导航层 ────────────────────────────┐
│ navigation.launch.py → nav2_bringup（map_server + AMCL + Nav2） │
│   地图 factory_20x15.yaml；共享 nav2_params.yaml 机器人相关值按 profile 改写 │
│   AMCL 发布 map→odom TF，初始位姿来自 dock.yaml                    │
└───────────────────────────────────────────────────────────────┘
┌──────────────────────────── 仿真层 ────────────────────────────┐
│ sim.launch.py（复用建图包）：                                    │
│   gz sim server + GUI ← world/factory_20x15.sdf.xacro            │
│   Go2 URDF（隐藏轮 DiffDrive、雷达、相机、12 关节）← spawn 出生点  │
│   ros_gz_bridge（/clock /scan /odom /tf /joint_states /cmd_vel   │
│                 /front_camera/image_raw、12 路关节指令）          │
│   robot_state_publisher、gait_anim（步态动画）                    │
└───────────────────────────────────────────────────────────────┘
```

**TF 链**：`map →(AMCL) odom →(Gazebo OdometryPublisher) base_footprint →(robot_state_publisher) base / base_scan / front_camera`。

**一键入口**：`patrol.launch.py` = `sim.launch.py` + `navigation.launch.py` + RViz（`rviz/patrol.rviz`）+ `go2_patrol_preflight`。

### 6.2 启动体检（`patrol_preflight.py`）

10 项：仿真时钟 ≥ 5 Hz、激光雷达（360 点、100% 有效）、里程计（odom→base_footprint ≥ 阈值）、12 个关节状态、TF `map→base_scan` 可变换、地图尺寸/分辨率、相机 ≥ 1 Hz、AMCL 位姿、Nav2 生命周期 12 个节点全 active、`/navigate_to_pose` 可用。

- T1 启动时自动跑（最多等 90 s，每 15 s 打一行进度）；T2 开始前再跑一次（30 s）。
- 有一条不过就明确打 `[FAIL]` 和原因，提示先别开始巡检。演示时可把它说成“把隐性故障提前暴露在门口”。

### 6.3 单点巡检流程（核心闭环）

`patrol_client.py` 的 `_execute()` + `_inspect()`，对每个点位：

1. **导航**：`navigation.go_to()` 发 `NavigateToPose` 动作目标；最多 `max_retries + 1 = 2` 次；单次超时 120 s，超时会取消目标；目标接受前超时也会在晚到应答时立即取消（避免无人看管时移动）；失败记录原因并跳过。
2. **等停稳**：订阅 `/odom`，线速度 ≤ 0.03 m/s 且角速度 ≤ 0.05 rad/s，最多等 8 s。
3. **等新图**：`/front_camera/image_raw` 在 5 s 窗口内收到过帧。
4. **条件判定**（`conditions.py:evaluate_conditions`，纯函数）：
   - 没有里程计 → 不通过；
   - 未停稳 → 不通过；
   - 没有可用图像 → 不通过；
   - `有效光照 = simulated_light_lux × exposure_gain`，要求落在 `[100, 1200] lux`；
   - 不通过时 `next_exposure_gain()` 按步长 0.5 算目标增益（夹在 `[0.25, 4.0]`），能调就调、重试一次；已到极限仍不满足 → 跳过并记录。
5. **拍照存档**：`_capture()` 在执行器线程里查 TF 拿 `map→base_footprint` 实际位姿；`image_io.save_image_png()` 把图像按当前曝光增益逐像素缩放并编码 PNG（先写临时文件再改名）；记录点位名、设备名、目标位姿、实际位姿、时间、照片路径、曝光增益、有效光照、模拟读数（温度/振动/压力，带 `"simulated": true`）。
6. **事件落盘**：每一步 `_emit()` 同时写 `records.jsonl`、打日志、发 `/patrol/event`。
7. 任何一步失败：先重试一次；仍失败则 `_skip()` 记录原因并继续下一个点，不中断整轮。

> 演示看点：`machine_nc_left` 配置为 80 lux，第一轮判定 `模拟光照不足：80.0 lux` → 曝光 1 → 1.5 → 100×1.5=120 lux 满足 → 重试第 2 次拍照成功。`summary.json` 里该点 `exposure_gain = 1.5`。

### 6.4 返航、充电与状态机

- 所有点位处理完 → `_return_and_charge()`：用同样带重试的导航回充电点 `(9.40, 2.15, 0°)`。
- 到达后模拟充电 10 s，分 5 步从 35% 走到 100%，每步发 `charging_progress`。
- 最终状态（也是结果表最后一行）：

| 状态 | 含义 | 退出码 |
|---|---|---|
| `succeeded` | 全部点位成功 + 回到充电点并充满 | 0 |
| `completed_with_skips` | 跑完但有点跳过 | 0 |
| `charge_failed` | 点位处理完但没回到充电点 | 1 |
| `failed` | 一开始就没跑起来（如等不到 Nav2） | 1 |
| `interrupted` | 用户 Ctrl-C；已有照片和记录保存，充电未进行 | 130 |

- **线程设计**：巡检流程在后台线程顺序执行；ROS 回调（动作结果、图像、里程计、TF 监听）在主线程执行器；因为 tf2 缓冲不加锁，查位姿放在执行器线程的定时器里，后台线程只取结果。
- **优雅中断**：自定义 `StopFlag` 处理 SIGINT（第一次取消当前目标并保存记录后退出，第二次强制退出）；避免 KeyboardInterrupt 打断收尾。

### 6.5 关键设计点（讲解时各一句即可）

- **配置驱动**：点位、光照、重试、阈值、充电、输出目录全在 YAML；配置校验严格（未知字段、重复点位、非法数值都启动即报错，不建输出目录）。
- **模拟数据显式标注**：光照、曝光、充电、温振压读数都是模拟的，JSON 里明确 `"simulated": true`，不冒充真实传感器数据。
- **纯逻辑与 ROS 解耦**：`conditions.py`、`patrol_config.py`、`reporting.py`、`image_io.py` 不依赖 ROS，可单测；`patrol_client.py` 对外只编排。
- **复用**：仿真层/世界/Go2 模型/体检规则来自建图包；Nav2 参数来自 `ros2_demo_navigation`；`patrol.launch.py` 只做组合。
- **机器人/场地配置分层**：机器人接口差异在 `ros2_demo_robot_profile` 的 RobotProfile，地图/点位/路线/仿真真机在 SiteConfig；换机器狗、换地图或切实机只改配置，不改巡检流程代码（详见第 10 节）。

---

## 7. 核心代码地图

**现场口述版（约 1–2 分钟，挑重点讲这 5 句）：**

1. **启动编排**：`patrol.launch.py` 把机器人 bringup（仿真/实机由 `ROS2_DEMO_SITE` 选择）、`navigation.launch.py`（地图 + AMCL + Nav2）、RViz 和 `go2_patrol_preflight` 组合起来；机器人/场地差异来自 `RobotProfile` 和 `SiteConfig`。
2. **巡检主循环**：`patrol_client.PatrolClient.run_mission()` → `_execute()` 按顺序遍历巡检点 → `navigation.NavigateToPoseDriver.go_to()` 发 `/navigate_to_pose`（失败重试、超时取消、晚到应答取消）→ 到点后 `_inspect()` → 最后 `_return_and_charge()` 返航。
3. **单点闭环**：`_inspect()` 等停稳（里程计速度阈值）→ 等相机新帧 → `conditions.evaluate_conditions()` 纯函数判条件（停稳/出图/光照范围），不满足时 `next_exposure_gain()` 调曝光重试 → `_capture()` 查 TF `map→base` 记录位姿 → `image_io.save_image_png()` 存图 → `reporting.RunReporter` 写 `records.jsonl` / `summary.json` 并发 `/patrol/event`。
4. **防呆与收尾**：`patrol_preflight` 体检话题/frame/频率/Nav2 生命周期；导航失败先重试再记录跳过，不中断整轮；Ctrl-C 通过 `StopFlag` 取消当前目标并保存已有记录；充电按配置走 `simulated` 或实机 `manual`，不伪造数据。
5. **解耦与复用**：`check_rules`、`conditions`、`patrol_config`、`reporting`、`image_io` 不依赖 ROS 可单测；`navigation.launch.py` 用 `RewrittenYaml` 从 profile 改写 Nav2 参数；仿真用 `sim.launch.py`，实机用 `ros2_demo_rosdog_bringup/launch/robot.launch.py`。

**代码地图**：路径均相对 `src/ros2_demo_go2_patrol/`（特别标注的除外）。

| 文件 | 职责 | 演示时重点看 |
|---|---|---|
| `ros2_demo_go2_patrol/patrol_client.py`（484 行） | 巡检主流程、节点、事件、中断处理 | `PatrolClient._execute()` 第 310 行（主循环）、`_inspect()` 第 208 行（单点闭环）、`_return_and_charge()` 第 268 行、`run_mission()` 第 349 行 |
| `ros2_demo_go2_patrol/navigation.py`（127 行） | `NavigateToPose` 封装：重试、超时、取消、晚到应答处理 | `NavigateToPoseDriver.go_to()` 第 55 行、`_go_once()` 第 77 行 |
| `ros2_demo_go2_patrol/conditions.py`（69 行） | 停稳/出图/光照条件判定与曝光增益计算（纯函数） | `evaluate_conditions()` 第 46 行、`next_exposure_gain()` 第 25 行 |
| `ros2_demo_go2_patrol/patrol_config.py`（374 行） | YAML 配置模型、默认值、profile 合并与校验加载 | `Waypoint`/`PatrolConfig` 等 dataclass 第 49–115 行、`load_patrol_config()` 第 305 行 |
| `ros2_demo_go2_patrol/patrol_preflight.py`（379 行） | 巡检前体检（话题/frame/节点来自 profile） | `PatrolPreflight.evaluate()` 第 174 行、`report()` 第 289 行 |
| `ros2_demo_go2_patrol/reporting.py`（187 行） | 事件格式化、`records.jsonl`/`summary.json`、模拟读数 | `RunReporter` 第 67 行、`format_event()` 第 115 行、`simulated_measurements()` 第 36 行 |
| `ros2_demo_go2_patrol/image_io.py`（74 行） | 图像按曝光增益缩放并编码 PNG（纯标准库） | `image_to_rgb()` 第 30 行、`save_image_png()` 第 62 行 |
| `ros2_demo_go2_patrol/patrol_monitor.py`（181 行） | 只读监控：事件 + 定时位姿解析（frame 可配） | `PatrolMonitor` 第 98 行、`MonitorState` 第 36 行 |
| `ros2_demo_go2_patrol/config_summary.py`（90 行） | 自测时打印配置摘要 | `format_summary()` 第 31 行 |
| `launch/patrol.launch.py`（206 行） | 一键组合：仿真/实机 bringup + 导航 + RViz + 体检；地图/出生点从 site 取 | `generate_launch_description()` |
| `launch/navigation.launch.py`（142 行） | 地图 + AMCL + Nav2；机器人相关值从 profile 改写 | `param_rewrites()` / `configured_params` |
| `scripts/00–05_*.sh` | 自测 / 启动 / 巡检 / 监控 / 录包 / 收尾 | 现场只用 `01`、`02`、`03`、`05` |

**复用的建图包核心**（`src/ros2_demo_go2_mapping/`）：

| 文件 | 内容 |
|---|---|
| `launch/sim.launch.py` | 世界展开（xacro→临时 SDF）、`gz sim` server/GUI 分进程、`spawn`、`ros_gz_bridge`、`robot_state_publisher`、`gait_anim` |
| `urdf/go2_mapping.urdf.xacro` | 在 Go2 原模型上加 `base_footprint`、雷达 `base_scan`、隐藏驱动轮 DiffDrive、12 关节位置控制、前置相机 |
| `worlds/factory_20x15*.xacro` | 厂房布局、充电桩、细节物品（6 设备、4 货架、6 排办公桌椅、大门、地面标线） |
| `config/dock.yaml` | 出生点/充电点唯一出处 `(9.40, 2.15, 0.0)` |
| `config/go2_bridge.yaml` | Gazebo ↔ ROS 2 话题桥接清单（方向、类型） |
| `ros2_demo_go2_mapping/check_rules.py` | 时钟/雷达/里程计/关节四项体检规则（巡检体检复用） |
| `ros2_demo_go2_mapping/gait_anim.py` + `gait.py` | 对角小跑步态动画节点与纯角度计算 |
| `ros2_demo_go2_mapping/stand_pose.py` | 把站姿写成关节零位，出生即站姿 |

---

## 8. 核心配置

### 8.1 巡检配置 `config/go2_factory_20x15.yaml`（核心）

| 小节 | 关键字段 / 值 | 说明 |
|---|---|---|
| 顶层 | `frame_id: map`、`robot_profile: go2_sim`、`output_dir: patrol_results` | 结果写到仓库根目录下，按时间戳建子目录 |
| `robot_profile` | `go2_sim`（`ros2_demo_robot_profile/config/go2_sim.yaml`） | robot frame/话题/里程计话题默认来自 profile；需要覆盖时才写 `robot:` 小节 |
| `retry` | `max_retries: 1`、`server_wait_timeout_s: 30`、`navigation_timeout_s: 120` | 单步最多试 2 次 |
| `capture` | `settle_timeout_s: 8`、`image_timeout_s: 5`、`stable_linear_speed_mps: 0.03`、`stable_angular_speed_rps: 0.05`、`illumination_min_lux: 100`、`illumination_max_lux: 1200`、`exposure_gain_min: 0.25`、`max: 4.0`、`step: 0.5` | 停稳判据、光照范围和曝光调节范围 |
| `charging` | `duration_s: 10`、`initial_percent: 35`、`mode` 取自 profile | Go2 仿真为 `simulated` 模拟充电 5 步到 100%；实机 `manual` 只记录需人工充电/换电 |
| `waypoints` | 12 个点，每台设备 2 个（`_right` / `_left`），在主干道可到达空闲格随机抽取且各设备相对点位不同 | 见下方路线；测试检查空闲格 + 离障碍 ≥ 0.85 m + 6 台设备布局不重复 |
| `charging_point` | `{name: charger, x: 9.40, y: 2.15, yaw: 0.0}` | 必须等于 `dock.yaml`，有测试检查 |

**路线（绕一圈不折返）**：

- 去程沿南侧车道 `y < 0`（约 -0.38 到 -0.20）向东→西，朝北（`yaw = +90°`）拍北侧 3 台设备：`ne_right → ne_left → nc_right → nc_left → nw_right → nw_left`。
- 西端掉头，回程沿北侧车道 `y > 0`（约 +0.19 到 +0.36）向西→东，朝南（`yaw = -90°`）拍南侧 3 台设备：`sw_left → sw_right → sc_left → sc_right → se_left → se_right`。
- 返航回充电点 `(9.40, 2.15)`。
- 每个点 `simulated_light_lux` 220–300，**唯独 `machine_nc_left` 是 80**（专门演示“条件不满足 → 调曝光 → 重试”）。

### 8.2 出生点 / 充电点 `src/ros2_demo_go2_mapping/config/dock.yaml`

```yaml
x: 9.40
y: 2.15
yaw: 0.0
```

唯一出处：建图放车位置、建图路线起终点、巡检 launch 的出生位姿和 AMCL 初始位姿、巡检 `charging_point`、测试都从这里读；充电桩模型正面位置也有测试核对（桩正面 x=9.88，机器人车头离桩约 0.48 m）。

### 8.3 运行环境 `src/ros2_demo_go2_mapping/config/runtime.env`

- `ROS_DOMAIN_ID=75`（私有 domain）、`GZ_PARTITION=ros2demo_go2_mapping`、`GZ_IP=127.0.0.1`
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
- ROS 2 Jazzy Homebrew 路径，source 本文件后才加载 workspace
- 脚本自动 source；手动敲 `ros2` 命令的终端需自己 source。

### 8.4 Nav2 参数与机器人相关改写值

- 参数文件复用 `src/ros2_demo_navigation/config/nav2_params.yaml`（原为 TB3 使用）；换机器人/地图时可通过 site 的 `nav2_params_file` 指定自己的参数文件（实机需在 Humble 上重建）。
- `navigation.launch.py` 用 `RewrittenYaml` 从 profile/site 改写机器人相关值：
  - `robot_base_frame` / `base_frame_id` → `profile.frames.base`（Go2 为 `base_footprint`）
  - `robot_radius` → `profile.motion.robot_radius`（Go2 为 0.35）
  - `scan_topic` / `odom_topic` → profile 话题；`laser_max_range` / `laser_min_range` → profile 雷达量程
  - `vx_max` / `wz_max` → profile 速度上限
  - `initial_pose.x / .y / .yaw` → 从 site 的 `dock.yaml` 读
- 重要原参数：`controller_frequency: 20.0`、`xy_goal_tolerance: 0.25`、`yaw_goal_tolerance: 0.25`（约 14.3°），AMCL `min_particles: 500` / `max_particles: 2000`、`update_min_d: 0.25`。**各点到点实际朝向比目标偏 8–12° 是到点容差造成的，不是定位偏了**。
- `use_composition=false`（macOS 上 Nav2 每个服务器独立进程）、`autostart=true`（12 个生命周期节点自动激活）。

### 8.5 仿真与模型配置要点

- **世界** `worlds/factory_20x15.sdf.xacro` + `layout/dock/details/macros`：原点厂房中心；`headless=false` 才有 GUI 与 SceneBroadcaster；物理步长 0.003 s、RTF=1。
- **Go2 模型** `urdf/go2_mapping.urdf.xacro`：`base_footprint` 贴地，机身抬高 0.03 m 给隐藏驱动轮；轮半径 0.03 m、轮距 0.30 m；雷达在顶部 0.44 m；相机 640×480、10 Hz；DiffDrive 只接 `/cmd_vel`，`/odom` 和 TF 由 `OdometryPublisher` 发布真实位姿。
- **桥接** `config/go2_bridge.yaml`：/clock、/scan、/odom、/tf（来自 `/model/go2/pose`）、/joint_states、/front_camera/image_raw、/cmd_vel、12 路 `/go2/joints/<关节>/cmd_pos`。
- **RViz** `rviz/patrol.rviz`：见第 5.2 节。

---

## 9. 实测数据与验收口径

以下数据来自 `docs/patrol/patrol.md` 第 4 节和 `patrol_results/20261215_140007_139355/`（2026-12-15 无界面实跑）：

- **自动化测试**：当前巡检包 217 条通过；建图包 374 条、共享配置包 7 条、实机 bringup 包 4 条、旧包 58 条回归通过。
- **说明**：以上巡检耗时/轨迹是旧固定点位的历史实跑数据；当前 12 个点位已按要求在主干道内随机重排（仍保证绕一圈、空闲格和离障碍 ≥ 0.85 m），演示前请用新点位按第 3 节预演确认实际耗时。
- **点位检查**：12 个巡检点和充电点都在地图空闲格；充电点离最近障碍 ≥ 0.40 m（离桩正面 0.48 m、门轨转角 0.50 m、东墙 0.60 m）。
- **体检**：10 项全过（启动约 7.1 s）；AMCL 初始位姿 `(9.40, 2.15, 0°)`；Nav2 12 节点 active。
- **巡检**：12 点全部成功、0 跳过；`machine_nc_left` 走了一次“80 lux → 曝光 ×1.5 → 重试成功”；回到充电点并充满（35%→100%）；**全程 2 分 36 秒**；单次导航最长约 16 s。
- **路线**：里程计轨迹总长 33.74 m，按点序连目标点最短折线 31.65 m（多 6.6%，转弯和进出充电点的弧线）；去程 96.4% 路程朝西、回程 95.4% 朝东；两趟横向分开约 0.21 m，只在西端掉头一次。
- **定位**：到点时 AMCL 朝向修正 ±1.6° 以内。

**验收口令**：体检 10 项 PASS → 结果表 12 成功 0 跳过 → 照片在 `images/` → `summary.json` 状态 `succeeded` → 充电 100%。

> 注意：以上是**无界面**实跑数据。带有 Gazebo GUI 的实际耗时和画面，必须由第 3 节的预演确认，汇报时使用你当天实测的数字。

---

## 10. 真机采购与接入重点（汇报部分）

> **30 秒汇报口径**：仿真已经跑通建图—巡检闭环；真机方向按幻尔 **ROSDog** 推进，调研结论在 `docs/robot/report.md`。
> 硬件方向匹配（四足 + 360° 2D 雷达 + 前置相机 + ROS 2 板载算力），但**不能直接套用 Go2 仿真参数**；
> 四大不匹配点是：**运动学/里程计、ROS 2 版本（Humble）、地图/点位/相机几何、充电方式**。
> 代码侧已经把机器人和场地差异抽到 `RobotProfile` / `SiteConfig`，实机参数预留好，到货后改配置即可接入。
> 实机配置使用说明见 `docs/robot/rosdog_bringup.md`。

### 10.1 采购一句话结论与四个不匹配点

| 维度 | 评估 | 采购/接入要重点确认 |
|---|---|---|
| 感知硬件 | 高（需确认规格） | COIN-D6 360°、10 Hz、0.9°、约 400 点/圈、0.05–12 m 与仿真 360 点/10 Hz/1° 接近；安装高度/扫描平面和相机几何需到货实测 |
| 计算平台 | 中高 | 建议 Jetson Orin Nano 8 GB 以上或 Orin NX；同时跑雷达+相机+SLAM+Nav2 的负载和续航必须实测 |
| OS / ROS | 方向一致、环境不一致 | ROSDog 为 Ubuntu 22.04 + ROS 2 **Humble**，与公司目标一致；本机开发环境是 macOS + Jazzy，Nav2 参数/行为树不能跨版本照搬 |
| 运动与里程计 | **低（最大风险）** | 仿真是隐藏差速轮 + Gazebo 真值 `/odom`；实机是 12 DOF 舵机步态，`/odom` 是否存在、推算方式、频率、漂移未知 |
| 建图/巡检流程 | 中 | 巡检逻辑、条件判定、记录、地图检查可复用；启动脚本/体检/地图/点位/充电已改为配置驱动，实机需重新测绘和标定 |
| 充电 | **不匹配** | 现有充电是 10 s 模拟；ROSDog 公开资料没有自动回充/充电桩/电池电量话题，按人工换电设计，不伪装充满 |

### 10.2 机器人本体采购重点指标（按优先级）

| 类别 | 重点要求 / 必问 | 原因与验收关注 |
|---|---|---|
| 计算平台与系统 | **不要买不含控制器的 Starter 档**；至少 Jetson Orin Nano 8 GB，或 Orin NX；确认 Ubuntu 22.04 + ROS 2 Humble、ARM64、sudo/SSH/有线网口、能关闭厂商自启动导航/RViz/App；SSD/TF 可备份 | 板上要同时跑驱动 + slam_toolbox/AMCL + Nav2 + 巡检节点；我们要接管 SLAM/Nav2，避免厂商节点抢话题/TF/cmd_vel |
| 激光雷达 | COIN-D6 或同档 360° 2D 雷达；360°、≥10 Hz、角分辨率 ≤1°（COIN-D6 0.9°）、量程 ≥12 m、盲区 ≤0.1 m、近距离精度 ±10 mm 级；明确 UART/USB/供电、安装高度、是否可换更好雷达 | 20×15 m 厂房需要 12 m；扫描平面高度决定地图内容（仿真 0.44 m vs 实机高度未知）；确认抗环境光、黑色物体/玻璃/反光表现 |
| 相机 | ≥2 MP（1920×1080 或同类）、≥10 fps RGB；USB UVC；明确 ROS 2 驱动、话题名、frame、编码（要 raw rgb/bgr，不能只 MJPEG）；支持自动曝光并最好有手动曝光/增益；确认视场/焦距/安装位置和俯仰、机械臂是否带动相机 | `image_io.py` 只接受 raw 编码；巡检站位/相机几何要重新标定；广角畸变和 2 MP 能否看清 HMI 屏需实拍确认 |
| 运动与底盘 | 12 DOF 腿 + 3 DOF 臂；明确 `/cmd_vel` 类型、是否要先站起/使能步态、超时停车、最大前进/后退/横移/原地转速度；最低转弯半径、加减速、站起/趴下时间；跌倒/过流保护、急停/远程停止；机械臂能否收拢锁定 | 现有 Nav2 速度 0.5 m/s、1.9 rad/s 是轮式仿真值；实机先从 0.2–0.3 m/s、0.6–1.0 rad/s 保守起步；横移能力决定运动模型/AMCL 模型 |
| 里程计与定位 | **采购前必须问清** `/odom` 是否存在、消息类型、frame（odom→base_?）、频率、推算方式（IMU/足端运动学/视觉）；IMU 是否标准 `sensor_msgs/Imu`；关节状态清单与频率；样机直线 5 m、原地 360°、绕圈 10 圈误差 | 直接决定 SLAM 初值、Nav2 停稳判定和速度限制；没有可靠 odom 要到货后在 bringup 层加 `robot_localization` EKF（IMU + 腿部运动学/激光里程计）产出 `/odometry/filtered` |
| 电池 / 充电 / 续航 | 11.1 V 3500 mAh 5C 锂电池（容量/接口/尺寸确认），备 2–3 块电池；充电器/平衡充、是否支持热插拔、有无 `BatteryState`/电量接口/低电压保护/充电桩；**满负载（驱动+雷达+相机+SLAM+Nav2）实测续航** | 公开续航 30 min（Jetson）/45 min（Pi 5）只是演示值；建图+巡检一轮可能要换电；没有自动回充就记录“到达充电点，等待人工换电/充电” |
| 软件开放与文档 | 完整 ROS 2 工作空间源码、系统镜像/恢复、固件版本；官方 URDF/xacro、Gazebo 模型（没有也可接受）；`ros2 topic list -t` / `node list` / `service list` / TF 树；明确是否基于 Nav2/AMCL/slam_toolbox、能否关闭自启动导航、是否允许安装第三方 ROS 包；中文教程/技术支持/质保/备件 | 官方软件若是黑盒或封装导航栈，排障和替换成本高；采购前拿到书面答复和源码仓库路径，避免双 SLAM/双 TF/双 cmd_vel |
| 套件清单与报价 | 每个版本（Starter/Standard/Advanced/Ultimate）含哪些部件：主控、雷达、相机、机械臂、语音盒、LCD、电池、充电器、线缆/遥控；**Starter $689.99 起不含控制器，不能当完整预算**；要正式人民币报价（含税/运费/备件/发货周期） | 避免买到不含主控/雷达的版本或重复采购；公开采购公告约 ¥5,000/台仅作参考，以正式报价为准 |

### 10.3 采购前发给厂商的必问清单（可直接复制）

1. ROSDog 当前版本完整套件清单与价格（主控/雷达/相机/机械臂/电池/充电器/线缆/遥控）？Starter 不含控制器价是否含雷达和相机？
2. 预装是否 Ubuntu 22.04 + ROS 2 Humble？是否提供源码工作空间、URDF/xacro、系统镜像恢复？是否允许装第三方 ROS 包并关闭官方自启动导航？
3. 底盘控制接口：`/cmd_vel`（`geometry_msgs/Twist`？）还是服务/动作？是否要先调用站起/使能步态服务？速度超时是否自动停？支持哪些速度范围（前后/横移/原地转）？
4. `/odom` 是否存在、类型/frame/频率/推算方式？IMU 是否发布标准 `sensor_msgs/Imu`？直线/转向里程计误差量级？
5. 官方 ROS 2 包是否基于 Nav2/AMCL/slam_toolbox？能否提供节点/话题/服务/动作清单和默认 TF 树？是否会发 `map→odom`？
6. COIN-D6 雷达是否标配？扫描话题/frame/驱动/安装高度？能否更换其他 360° 雷达？
7. 相机型号、分辨率/帧率/视场/接口和 ROS 驱动话题/编码？是否支持曝光/增益控制？安装位置和俯仰角？机械臂是否带动相机？
8. 12 腿 + 3 臂 + 夹爪的 `/joint_states` 数量和名单？机械臂能否收拢锁定？
9. 电池型号/容量/接口、充电器是否标配、能否热插拔、有无电量接口/低电压保护？满负载实际续航？是否支持自动回充/充电桩？
10. 舵机型号/扭矩/寿命/可单独购买备件？有无跌倒/过热保护？计算平台各配置价格/续航/能否流畅跑 SLAM+Nav2+相机？中文支持/质保/发货周期？是否允许修改系统镜像和导航栈？

### 10.4 除机器人本体外还需要采购/准备的设备

| 类别 | 物品 | 说明 |
|---|---|---|
| 主控与调试 | 完整版机器狗（含主控 + 雷达 + 相机 + 臂）；Ubuntu 22.04 + ROS 2 Humble 笔记本/工控机（或在机器人上接显示器键鼠）；HDMI/键鼠 | 跑 RViz、SSH/VNC、录 bag、离线回放调参；Mac 的 Jazzy 只保留做 Go2 仿真 |
| 电池与充电 | 同型号 11.1 V 3500 mAh 5C 电池 ×2–3、平衡充电器/适配器、防爆充电袋、电压测试仪 | 演示续航不等于实际负载续航；建图+巡检需轮换电池；无自动回充则明确人工换电流程 |
| 网络 | 独立 Wi-Fi 路由器/AP（2.4/5 GHz）、网线、交换机 | DDS 多机发现与远程监控，必要时隔离机器人网络 |
| 存储备份 | 备用 microSD/SSD、镜像备份盘、USB 移动硬盘 | 备份官方系统镜像、录 bag（几 GB/轮） |
| 相机/传感器（按需） | 更高分辨率/低照度 USB 相机、支架/延长线；真实光照 lux、红外测温、振动、压力传感器 | 2 MP 拍不清 HMI 或低照度差需升级；现有温度/振动/压力是模拟读数，若要真实巡检数据需另配传感器 |
| 安全与工具 | 急停/遥控停止装置（若本体没有）、安全围栏/锥桶、地面标记胶带、卷尺、水平尺、灭火器；螺丝刀/内六角、万用表、备用舵机/小腿件/线缆 | 首批实机测试和现场测绘；LiPo 电池安全；向厂商确认备件可单独购买 |

### 10.5 到货样机验收测试（先验收，再改代码）

| 测试 | 通过标准 |
|---|---|
| 开机/系统 | 能进 Ubuntu 22.04，`ros2 --version` 为 Humble；确认无自启动冲突进程；做原始系统镜像备份 |
| 话题/节点/TF 盘点 | 保存完整 `ros2 topic list -t`、`node list`、`service list`、`tf2_tools view_frames`；确认 `/scan`、`/odom`（或可补）、相机、IMU、关节状态是否存在及类型/frame |
| 雷达/相机 | `/scan` ≥10 Hz、点数/角度范围正常；相机在 RViz/rqt 出图，记录编码/分辨率/帧率；录一段 5–10 分钟基线 bag |
| 手动运动 | 站起/前进/后退/原地转/横移（若有）正常；实测最大速度、停止延迟、急停/超时停车；遥控方向正确 |
| 里程计噪声/漂移 | 静止站立 30 s 看 `/odom` twist 抖动；直线 5 m、原地 360°、绕圈误差记录 |
| 电池与续航 | 记录满电到低电报警时间（在驱动+雷达+相机负载下，最好同时跑 SLAM/Nav2）；网络/SSH/外部 PC RViz 显示正常 |

### 10.6 实机接入代码架构（已落地、实机参数预留）

| 层 | 位置 | 作用 |
|---|---|---|
| 机器人配置 `RobotProfile` | `ros2_demo_robot_profile/config/go2_sim.yaml` 与 `ros2_demo_rosdog_bringup/config/robot.yaml` | 管理 frame、话题、体检阈值、雷达/相机规格、限速、半径、Nav2 生命周期节点、`mode: sim/real`、`charging_mode` |
| 场地配置 `SiteConfig` | `ros2_demo_robot_profile/config/sites/go2_factory_20x15_sim.yaml` 与 `ros2_demo_rosdog_bringup/config/site.yaml` | 一套场地绑定：机器人 profile、地图、dock、巡检配置、建图路线、SLAM/Nav2 参数、bringup launch、runtime.env |
| 实机 bringup 预留 | `ros2_demo_rosdog_bringup/` | `robot.yaml`（ROSDog 公开参数 + 待厂商确认占位）、`dock.yaml`、`slam_params_rosdog.yaml`（0.05–12 m）、`runtime.env`（Humble）、`robot.launch.py`（`vendor_launch` / `urdf_file` 预留）、`patrol_rosdog.yaml.template` |
| 现有流程复用 | `ros2_demo_go2_mapping` / `ros2_demo_go2_patrol` | 体检、巡检客户端、监控、launch、脚本全部从 profile/site 读取差异；Go2 仿真行为保持不变 |

**仿真/真机切换方式**：默认 site 是 Go2 仿真；实机在机器人上执行：

```bash
export ROS2_DEMO_SITE=src/ros2_demo_rosdog_bringup/config/site.yaml
# 之后现有脚本/launch 自动使用实机 profile、地图、dock、巡检配置和 Humble runtime.env
```

**已做的实机适配（实机参数待填/待验证）**：
- 体检/建图/巡检的 frame、话题、阈值、关节数、雷达点数、相机编码、Nav2 生命周期节点清单全部配置化；实机 `require_clock: false`（跳过 `/clock`），Humble 生命周期清单暂不含 Jazzy 的 `route_server`/`docking_server`。
- `patrol_client` 里程计话题可配（EKF 时可改 `/odometry/filtered`）；`navigation.launch.py` 按 profile 改写 base frame、半径、扫描/里程计话题、激光量程和速度上限。
- 实机 `charging_mode: manual`：返航到充电点后如实记录 `manual`（等待人工换电/充电），不伪装成 100%；bag/监控/体检脚本从 profile 取话题。
- 实机首轮禁用自动建图路线：site 的 `auto_route`/`inner_route` 留空时脚本拒绝 auto，提示用 `04_drive.sh manual` 遥控。
- 巡检点：Go2 仿真配置已改为 6 台设备各 2 个可到达随机点（各设备布局不同，测试检查空闲格/离障）；实机建图后用 `patrol_rosdog.yaml.template` 在真实地图上重新测绘。

### 10.7 到货后接入路线（约 3 周，取决于厂商接口开放程度）

| 阶段 | 时间 | 工作 | 验收门槛 |
|---|---|---|---|
| 0 采购前与到货验收 | 0.5–2 天 | 发必问清单拿书面答复；到货按 10.5 验收、备份镜像、录基线 bag | 标准激光/相机/里程计/IMU 数据可获得（或确认可适配）；底盘能被 `/cmd_vel` 安全控制；知道如何关闭官方自启动 |
| 1 实机 bringup 与配置 | 3–5 天 | 填 `robot.yaml`（frame/话题/关节/编码）；`robot.launch.py` 填 `vendor_launch`/URDF；无可靠 odom 时加 EKF；在机器人上重建 Humble Nav2 参数；体检通过后用遥控安全走动 | bringup 一键起；RViz 看到雷达/相机/模型/TF；体检通过；方向键遥控安全停车 |
| 2 建图流程整合 | 3–5 天 + 实跑 | 机器人停在充电点开机使该点为 map 原点（或实测写回 dock）；首轮只用遥控走图；存候选/人工验收/转正；录实机 bag 离线回放重调 SLAM smear/角度/回环参数 | 实机建图七步走通；真实地图人工验收 + `map_check` 通过；bag 可复现 |
| 3 巡检流程整合 | 5–7 天 + 实跑 | 在实机正式地图重布巡检点；按实机相机高度/视场重算站位并实拍确认 HMI 可读；先单点短路线再全圈；低电量提前返航；人工充电按 manual 记录；加急停/超时停车/远程监控 | 巡检点按序成功/按规则跳过、照片可读、回到充电点、结果格式与仿真一致（images/records/summary） |
| 4 回归与量产准备 | 持续 | Go2 仿真包保持回归；实机包/配置独立测试；标定雷达/相机/IMU 外参、限速、电池策略并记版本号和序列号；以后换量产机型只新增 profile + bringup 适配 | 仿真与实机双轨测试均通过；配置可版本化，不依赖厂商演示 UI/自启动服务 |

### 10.8 真机接入主要风险与兜底

| 风险 | 兜底方案 |
|---|---|
| 没有可靠 `/odom` 或运动接口不是标准 `/cmd_vel` | 到货先测静止抖动/直线/原地转误差；在 bringup 层加 `robot_localization` EKF（IMU + 腿部运动学/激光里程计）或薄适配节点；速度先用保守值，实测后逐步放开 |
| 官方软件黑盒 / 自启动导航抢占话题、TF、cmd_vel | 关闭厂商自启动 SLAM/Nav2，确保全系统只有一个 `map→odom` 发布者和一个 `/cmd_vel` 接收者；不修改厂商底层步态，只做上层适配 |
| 续航不足 / 没有自动回充 | 配 2–3 块电池轮换；读取真实电量（有接口时），低电量提前返航/中止；巡检返航后如实记录待人工换电/充电，不伪造电量 |
| 真实地图/点位/相机几何都要重做 | 建图以充电点开机为原点；按真实地图重新测绘 12 个点并做空闲格/离障检查；按 ROSDog 相机安装高度/视场重算站位，先实拍确认设备正面和 HMI 可读 |
| 步态稳定性 / 打滑 / 跌倒 | 降速、放大导航超时和进度检查容差；加急停/速度指令超时停车/看门狗/跌倒检测；先单点短路线、全程有人值守，再跑全圈 |
| Humble 迁移风险 | 在机器人 Ubuntu 22.04 + Humble 上用 `nav2_bringup` 自带参数重新生成 Nav2 参数/行为树，不拷 Jazzy 文件；SLAM 参数用实机 bag 回放重新评估 |
| 公开参数与批次差异 | 舵机型号、电池容量、套件清单、价格等以厂商书面规格和样机验收为准；代码侧保留 profile/site 配置项，修正只改 YAML，不改流程 |

---

## 11. 风险与兜底

| 风险 | 现场处理 |
|---|---|
| Gazebo GUI 启动慢/窗口异常/帧率低导致巡检变慢 | 预演确认耗时；T1 提前起好；必要时用演示前已跑完的结果表 + `patrol_results/20261215_140007_139355/` 展示；或加 `--no-rviz` 减负（Gazebo 仍显示） |
| 巡检太长挤占讲解 | 巡检启动后立刻转到架构/代码讲解，让它在后台跑；每隔 30 s 指一下 T3 监控；实在来不及用 Ctrl-C（会自动保存已拍记录），用已有结果目录讲完整产物 |
| 有残留进程，脚本拒绝启动 | `bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill`，再重跑 |
| 手动 `ros2` 命令看不到节点/话题 | 先 source `runtime.env`；仍为空就 `ros2 daemon stop` |
| 体检某项 FAIL | 看 `[FAIL]` 行提示：TF 不行多半等 AMCL 多几秒；Nav2 生命周期不行看 T1 日志 `lifecycle_manager`；相机不行看 `go2_bridge` |
| 结果目录里没有照片 | 看 `summary.json` 该点 `reason`；点被跳过不中断整轮，属设计行为 |
| 演示者想现场展示“跳过” | 把某点 `simulated_light_lux` 改 20.0 重跑（会“调到最大曝光仍不满足 → 跳过”），**演示完改回 80/原值**并跑 `--no-build` 自测；15 分钟标准流程不建议加 |
| RViz 报 `/particle_cloud has more than one type` | 用当前 `patrol.rviz`（`nav2_rviz_plugins/ParticleCloud`），重启 T1 生效 |
| 地图尺寸/内容与文档不一致 | 以 `00_selftest.sh` 打印和 `factory_20x15.yaml` 实际为准；当前 PGM 为 1127×427 格（56.35×21.35 m），和 patrol.md 示例的 1082×359 不同 |

---

## 12. 预期提问速答

**Q1：机器狗是真的用腿走吗？**
不是。仿真里机身在隐藏轮子上用 DiffDrive 行走，四条腿由 `gait_anim` 做对角小跑外观动画（脚离地约 3 cm）。原因是 Gazebo 的 VelocityControl 驱动带关节的 Go2 会物理发散（invalid poses 刷屏），DiffDrive 稳定；步态动画角度计算有单元测试。

**Q2：光照/温度/振动/压力是真实测的吗？**
不是，都是模拟值。光照来自 YAML 的 `simulated_light_lux`，温振压由 `reporting.simulated_measurements()` 按 `run_id:点位名` 生成确定性伪随机数；所有输出都带 `"simulated": true`，演示时主动说明。

**Q3：条件不满足怎么处理？**
`conditions.py` 判停稳、相机出图、有效光照（100–1200 lux）；不满足且能调曝光时按步长 0.5 把增益调到刚好满足并重试一次；到极限仍不行或其它失败，重试一次后记录原因跳过，继续下一点。

**Q4：导航失败/超时怎么办？**
`navigation.py` 每次目标最多试 2 次，单次超时 120 s 会取消目标；目标应答晚到也会立刻取消；失败记录原因跳过该点，不影响后续点位和返航。

**Q5：定位怎么来的？换了出生点会乱吗？**
地图是建图后转正的 `factory_20x15`，定位用 AMCL（500–2000 粒子）+ 地图；初始位姿、放车位置、充电点、巡检返航点全部出自 `dock.yaml` 的 `(9.40, 2.15, 0°)`，有测试防止对不上。

**Q6：为什么到点朝向不是正对设备？**
共享 Nav2 参数的 `yaw_goal_tolerance = 0.25 rad`（约 14°），进入容差即停；照片靠站位距离 1.85 m + 相机 84° 垂直视野覆盖整台设备正面，实际朝向偏差 8–12° 仍在画面内，定位本身修正 ±1.6°。

**Q7：怎么改巡检点/参数？**
巡检点位、光照、重试、超时、阈值、充电时长改 `config/go2_factory_20x15.yaml`；机器人 frame/话题/限速改对应 `RobotProfile`；换地图/仿真真机改 `SiteConfig`（`ROS2_DEMO_SITE`）。改完跑 `00_selftest.sh --no-build`：会校验字段合法性、点位是否在空闲格、是否绕圈不折返。

**Q8：为什么 Nav2 参数不是另写一份？**
复用 `ros2_demo_navigation/config/nav2_params.yaml`，`navigation.launch.py` 用 `RewrittenYaml` 从 profile/site 改写机器人相关值（base frame、半径、扫描/里程计话题、量程、速度上限、初始位姿）；换机器人或真机可在 site 的 `nav2_params_file` 指定独立参数文件，减少重复维护。

**Q9：中途按 Ctrl-C 会怎样？**
取消当前导航目标，已拍照片和记录保留，`summary.json` 状态 `interrupted`，退出码 130（两次 Ctrl-C 强制退出）。

**Q10：测试覆盖什么？**
巡检包 217 条、建图包 374 条、共享配置包 7 条、实机 bringup 包 4 条、旧包 58 条回归：覆盖配置校验、条件判定/曝光计算、图像保存、记录与 summary、巡检客户端（用 fake_robot 做集成）、体检、监控、launch/脚本契约、点位与充电点地图检查。

**Q11：真机准备到什么程度了？**
已按 ROSDog 梳理采购指标、到货验收项和接入路线（第 10 节）；代码侧新增 `ros2_demo_robot_profile`（RobotProfile/SiteConfig）和 `ros2_demo_rosdog_bringup`（实机配置与 bringup 模板），实机参数先预留，到货验收后填 `robot.yaml`/site 即可切换，不改巡检流程代码。

---

## 13. 一页速查

```bash
cd ~/Desktop/ros2-demo

# 演示前
bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill
bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh --no-build

# T1 启动（等到 巡检体检通过）
bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh

# T3 监控（只读）
bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh

# T2 巡检（约 2.6–4 分钟）
bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh

# 看结果
ls patrol_results/<时间戳>/images
open patrol_results/<时间戳>/images/machine_nc_left.png

# 收尾
bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh
```

**关键数字**：厂房 20×15 m · 6 台设备 12 个巡检点 · 充电点/spawn (9.40, 2.15, 0°) · `machine_nc_left` 80 lux ×1.5 → 120 lux · 充电 35%→100% · 无界面全程 2 分 36 秒 · 巡检包 217 条测试。
