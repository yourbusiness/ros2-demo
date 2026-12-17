# 建图流程开发者手册（关卡 09 / Q9）

> **读者**：要亲手跑通、排障或改造建图链路的开发者。
> **本文怎么读**：第一遍只看 **第 0 节** 和 **第 4 节的加粗判定**；要排障再看第 6、7 节；要改代码看第 5 节。
> **验证边界**：构建、自测、启动、遥控、存图命令链已验证；两条自动路线只跑过开头几段，RViz/Gazebo 界面未验证。文中区分“实测”和“按设计/推算”。

---

## 0. 一页纸看懂建图

### 0.1 一句话

**让机器人一边走一边用激光画户型图，走完把图存成 `.pgm` + `.yaml`，验收通过后交给巡检用。**

### 0.2 五个阶段

```text
① 启动            ② 走一圈                ③ 存图              ④ 验收            ⑤ 转正
Gazebo+SLAM  →  自动路线 + 手动补盲  →  存到 candidates/  →  自动检查+人工看  →  覆盖正式图
   T1                  T4                     T2                  T2                T2
```

终端分工：

| 终端 | 职责 | 是否必须 |
|---|---|---|
| T1 | `mapping.launch.py`：Gazebo + 机器人 + SLAM + RViz | 必须 |
| T2 | 健康检查、存图、校验、转正 | 必须 |
| T3 | `ros2 bag record` 留证据 | 建议 |
| T4 | 方向键遥控（必须真终端）或自动路线（不要求终端） | 必须 |

> 每个终端先执行步骤 0 开头的 `export` 和 `source`。两个环境变量是**两套并列的隔离机制**，各管各的：
>
> - `ROS_DOMAIN_ID=73`（**所有终端**）：DDS 的网络分区号，ID 相同的节点才能互相发现；管 ROS 话题/服务。`ros2` 命令共用的后台进程 daemon 也按它区分，别和其它 domain 的 `ros2` 命令并发（daemon、RMW 见步骤 0，症状见 §7）。
> - `GZ_PARTITION=ros2demo_mapping_60x30`（**仅 T1**）：Gazebo 自己的传输层（gz-transport）分区名，同一分区的 gz 进程才互相发现；管 Gazebo server/GUI/spawn，和 ROS 无关。
>
> 为什么要**先**设置：环境变量在进程启动时读取，节点起来后再 `export` 对它无效。

### 0.3 三条硬约定

| 约定 | 为什么 | 违反后的症状 |
|---|---|---|
| 出生点 `(0,0,0)`、朝 +x，**先起 SLAM 再动车** | SLAM 把第一帧位姿定为 `map` 原点 | 巡检航点整体平移，全部对不上 |
| **先候选 → 验收 → 才转正** | 建图不可回滚，正式图覆盖后只能靠备份 | 坏图被带到关卡 11 |
| `.pgm`/`.yaml` 成对，候选也**直接用最终名**保存 | YAML 只写图片文件名，靠同目录找图 | `map_server` 加载失败，`map_check` 查不出 |

### 0.4 主次一览

| 步骤 | 定位 | 一句话 |
|---|---|---|
| 0 构建自测 | 【必做】 | 先证明包和世界没坏 |
| 1 一键启动 | 【必做】 | 等 `Registering sensor` 再动车 |
| 2 健康检查 | 【必做】 | 雷达、TF、SLAM、地图四项都要通 |
| 3 录 bag | 【建议】 | 出错时用来复盘，不参与验收 |
| 4 自动路线 | 【必做·第一步】 | 先跑外圈，路线②可选 |
| 5 手动补全 | 【必做·第二步】 | 补自动路线没扫到的灰色区域 |
| 6 存候选 + 自动检查 | 【必做】 | 先存 `candidates/`，不碰正式图 |
| 7 人工验收 + 转正 | **【必做·最关键】** | 机器查格式，人查图对不对 |
| 8 收尾 | 【必做】 | 停录、停仿真、查残留 |
| §5 原理、§6/§7 排障 | 【选读】 | 第一遍可以跳过 |

### 0.5 三个最容易翻车的点

1. **没看到 `Registering sensor` 就开车** → `map` 原点不是出生点，后面全错。
2. **候选图先存别名再改名** → YAML 的 `image:` 仍指向旧名，导航加载失败。
3. **把 `/map` 的 0.2 Hz 当成“SLAM 卡了”** → 它每 5 秒才发一帧，正常。

---

## 1. 系统全景

### 1.1 谁在跑

```text
xacro → /tmp/*.sdf → gz sim server ─┬─ /clock ~330 Hz
                                    ├─ /scan  5 Hz, 360 点, base_scan
                                    ├─ /odom  27.8 Hz
                                    └─ /tf    odom→base_footprint
                                      │ parameter_bridge（gz ↔ ROS 翻译官）
robot_state_publisher ── /tf_static: base_footprint→base_link→base_scan
slam_toolbox ── 订阅 /scan、查 TF ─┬─ map→odom 50 Hz
                                   └─ /map     0.2 Hz（每 5 秒一帧）
teleop_arrow / drive_factory_loop ── /cmd_vel → bridge → Gazebo DiffDrive
map_saver_cli ── 订阅 /map → factory_60x30.pgm + .yaml
```

### 1.2 TF 账本（务必理解）

TF 不是“当前位置”，而是**一本带时间戳的坐标换算账本**。建图只有三段，每段只能有一个发布者：

```text
map ──(slam_toolbox, 50 Hz)──> odom ──(Gazebo DiffDrive, 27.8 Hz)──> base_footprint
                                                                  └─(robot_state_publisher)─> base_link/base_scan
```

- `odom→base_footprint`：轮子推算，连续但会漂。
- `map→odom`：SLAM 用激光匹配算出的“整体修正量”，不改正下面的链条。机器人在地图中的位姿 = `map→odom` × `odom→base_footprint`；起步时 `map→odom` ≈ 单位阵。
- `base_*`：URDF 里的固定几何，静态不变。**URDF** 是 XML 格式的机器人模型（`link`=刚体，`joint`=连接关系与相对位姿）；本项目 `robot_state_publisher` 读上游的 `turtlebot3_waffle.urdf` 发布这几段，雷达坐标系 `base_scan` 就定义在其中。Gazebo 里的物理模型和雷达是另一份文件（`gz_waffle.sdf.xacro`）。

三段分两条话题发，区别只在“变不变”：

| | `/tf`（动态） | `/tf_static`（静态） |
|---|---|---|
| 哪几段 | `map→odom`、`odom→base_footprint` | `base_footprint→base_link→base_scan` |
| 怎么发 | 持续发布，每次带新时间戳 | 只发一次，晚启动的节点也能收到 |

**建图时绝不能同时启动 AMCL**：两者都发 `map→odom`，机器人位置会来回跳。

### 1.3 三层 launch

| 文件 | 层级 | 启动什么 | 什么时候单独用 |
|---|---|---|---|
| `sim.launch.py` | 第 1 层 | 世界、Gazebo、TB3、桥接、`robot_state_publisher` | 排查仿真/传感器 |
| `slam.launch.py` | 第 2 层 | `slam_toolbox`（读本包参数） | 排查 SLAM |
| `mapping.launch.py` | 一键 | 第 1 层 + 第 2 层 + RViz | 日常建图 |

`mapping.launch.py` 的 RViz 是普通节点，**关 RViz 不会停 Gazebo/SLAM**；不同于 `nav2_bringup` 的“关窗口即整个 launch 退出”。

### 1.4 关键接口与 QoS

| 话题 | 类型 | 频率 | 注意 |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 5 Hz | 默认 sensor data QoS（best effort） |
| `/odom` | `nav_msgs/Odometry` | ~27.8 Hz | 默认 |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 动态/静态 | 区别见 1.2 |
| `/map` | `nav_msgs/OccupancyGrid` | 0.2 Hz | **必须 `transient_local` + `reliable`** |
| `/cmd_vel` | `geometry_msgs/Twist` | 10 Hz | 不能是 `TwistStamped` |
| `/clock` | `rosgraph_msgs/Clock` | ~330 Hz | 所有节点 `use_sim_time: true` |

> 建图阶段**没有 action**。SLAM 是生命周期节点（`/slam_toolbox/change_state`）；存图用服务或 `map_saver_cli`。
>
> `/scan` 的字段就是雷达规格：`angle_min/max` + `angle_increment` 决定视角和点数，`range_min/max` 是量程，发布频率是扫描频率。仿真值写在上游机器人模型 `gz_waffle.sdf.xacro` 的 `gpu_lidar` 里；实机值由雷达驱动决定，以数据手册为准。
>
> `Twist` 是线速度 + 角速度；`TwistStamped` 多一个 Header（时间戳 + 坐标系），用来判断指令是否过期。两者类型不同，**话题名相同也收不到**，实机先用 `ros2 topic info /cmd_vel -v` 核对。（本机 Nav2 Jazzy 的控制器、速度平滑器由参数 `enable_stamped_cmd_vel` 切换，默认发 `Twist`。）

---

## 2. 文件结构

### 2.1 源码树

```text
src/ros2_demo_mapping/
├── ros2_demo_mapping/
│   ├── arrow_keys.py          # 纯逻辑：字节流 → 按键动作 → 速度
│   └── teleop_arrow.py        # 节点：读终端、发布 /cmd_vel
├── launch/{sim,slam,mapping}.launch.py
├── config/
│   ├── slam_params.yaml       # slam_toolbox 参数（上游默认值 + 注释）
│   ├── teleop.yaml            # 速度/超时/频率
│   ├── route_factory_60x30.yaml        # 自动路线①外圈，8 段，约 33 m
│   └── route_factory_60x30_racks.yaml  # 自动路线②补盲，10 段，约 30 m
├── rviz/mapping.rviz
├── worlds/{factory_60x30.sdf,factory_macros,factory_layout,factory_clutter}.xacro
├── maps/                      # candidates/、backup/、正式图
└── test/                      # test_arrow_keys.py + test_world.py
```

通用脚本在包外：`tools/drive_factory_loop.py`、`scan_health.py`、`health_snapshot.sh`、`map_check.py`。

### 2.2 运行时进程

| 进程/节点 | 来源 | 主要接口 | 作用 |
|---|---|---|---|
| `gz sim -s` | Gazebo Harmonic | 发布 `/clock` `/scan` `/odom` `/tf` | 物理与传感器 |
| `gz sim -g` | Gazebo GUI | 无 ROS 接口 | 仅显示，`headless:=false` 才有 |
| `parameter_bridge` | `ros_gz` | gz ↔ ROS 双向桥 | 话题名/类型必须配对 |
| `create` | `nav2_minimal_tb3_sim` | Gazebo create 服务 | 把 TB3 放进世界 |
| `robot_state_publisher` | 上游 | `/tf_static`，订阅 `/joint_states` | URDF 几何 → TF |
| `slam_toolbox` | 上游 | 订阅 `/scan`；发 `/map`、`map→odom` | 在线 SLAM |
| `rviz2` | 上游 | 订阅显示类话题 | 可视化 |
| `teleop_arrow` | 本包 | 发布 `/cmd_vel` | 方向键遥控 |
| `drive_factory_loop` | `tools/` | 订阅 `/odom`，发布 `/cmd_vel` | 自动路线 |
| `map_saver_cli` | `nav2_map_server` | 订阅 `/map` | 写 pgm/yaml |

---

## 3. 流程总览

| 步 | 终端 | 动作 | 产出 | 看到什么才能继续 |
|---|---|---|---|---|
| 0 | 任意 | 构建 + 自测 | `install/` | `41 passed` |
| 1 | T1 | 一键启动 | 仿真 + SLAM | `Registering sensor` |
| 2 | T2 | 健康检查 | 一份体检结果 | SLAM `active`，TF 通 |
| 3 | T3 | 开录 bag | `bags/09_*` | recorder 已启动 |
| 4 | T4 | 自动路线 | 外圈地图 | `建图路线完成，已停车` |
| 5 | T4 | 手动补全 | 完整地图 | 灰色区域补完，车停稳 |
| 6 | T2 | 存候选 + 自动检查 | `candidates/<时间戳>/` | `map_check` 退出码 0 |
| 7 | T2 | 人工验收 + 转正 | `maps/factory_60x30.*` | 人工四项通过 |
| 8 | T2 | 收尾 | 干净环境 | 无残留进程 |

---

## 4. 分步执行

### 步骤 0 · 构建与自测 【必做】

**一句话**：先证明包能装、世界能展开、路线不撞障碍。

**在流程中的位置**：这是整条链的“开机自检”；不过就不要启动仿真。

```bash
export ROS_DOMAIN_ID=73   # 所有终端一致；先设置再启动节点（见 0.2）
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
colcon build --symlink-install --packages-select ros2_demo_mapping
source install/setup.zsh
python3 -m pytest src/ros2_demo_mapping/test -q
```

> **RMW** 是 ROS 2 与底层通信库 DDS 之间的适配层，本机由 `.zshrc` 的 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 指定；节点和 `ros2` 命令要用同一款才互相可见。
> `ros2` 查询命令共用一个后台进程 **daemon**，它的 RMW 和 domain 取自**第一个启动它的终端**，之后不再变。所以别在 IDE、脚本这类没加载 `.zshrc` 的 shell 里敲 `ros2`（会把 daemon 以默认的 `rmw_fastrtps_cpp` 拉起）；`ros2 node list` 为空时先 `ros2 daemon stop`。

**用到的接口**：无 ROS 运行时；测试调用 `xacro`，解析展开后的 SDF 碰撞体。

**关键逻辑**：

- `test_arrow_keys.py` 29 例：方向键字节序列、松键超时、非法参数。
- `test_world.py` 12 例：模型数量、障碍在厂房内、出生点净空、自由空间连通、杂物在主通道内且互不接触、路线每段离障碍 ≥0.5 m、起终点都是出生点、单文件 <500 行。

**看到什么才能继续**：`41 passed`。

> 若 `xacro` 报 `No package metadata was found for xacro`，是环境没 source 好；不要用 `PYTHONPATH=src/...` 绕过，会遮蔽 `importlib.metadata`。

**实机差异**：不跑这个世界自检；改查雷达高度/量程、`base_frame` 与 URDF 一致。

---

### 步骤 1 · T1 一键启动 【必做】

**一句话**：一条命令把“世界→机器人→传感器→TF→SLAM”按依赖顺序拉起来。

**在流程中的位置**：上一步只验证文件；这一步才产生真实数据。启动顺序已保证 SLAM 先于底盘启动；但“就绪”要看下一段的 `Registering sensor`，看到之前仍不要动车。

```bash
export GZ_PARTITION=ros2demo_mapping_60x30
ros2 launch ros2_demo_mapping mapping.launch.py
```

> `GZ_PARTITION` 覆盖了 `.zshrc` 里默认的 `gazebo_marcus`：换成建图专用分区，就不会和别的 Gazebo 会话或上一轮残留的 gz/bridge 进程互相干扰。

**用到的接口**：`gz sim` server、`parameter_bridge`、`create`、`robot_state_publisher`、`slam_toolbox`、`rviz2`；产出 `/clock` `/scan` `/odom` `/tf` `/map`。

**关键逻辑（`sim.launch.py`）**：

1. `xacro -o <tmp> headless:=... world` 先把世界展开成 SDF。
2. `OnProcessExit(expand_world)` 之后才启动其他进程，防止 `gz` 读到半截文件。
3. 启动顺序 `spawn_tb3, gz_server, gz_gui, robot_state_publisher`；`spawn_tb3` 会先设置 `GZ_SIM_RESOURCE_PATH`，所以必须排在 `gz_server` 前。
4. macOS 上 server/GUI 分进程：`gz sim -r -s -v 3 <sdf>` 与 `gz sim -g -v 3`。
5. `slam.launch.py` 只是 include 上游 `online_async_launch.py`，把参数文件换成本包的一份。

**看到什么才能继续**（实测约 6 秒）：

```text
Entity creation successful
[LifecycleLaunch] Slamtoolbox node is activating.
Registering sensor: [Custom Described Lidar]
```

看到 `Registering sensor` **之前不要开车**。

> 两个正常现象：`Requesting list of world names` 是 `create` 在轮询；RViz 初期报 `Fixed Frame [map] does not exist` 是 SLAM 还没发出 `map→odom`，不要改 Fixed Frame。
> `headless:=true` 时世界不加载 `SceneBroadcaster`，运行中再开 Gazebo GUI 会空白。

**实机差异**：不启动 Gazebo，改 `use_sim_time:=false`；SLAM 可复用，但 `scan_topic`/`odom_frame`/`base_frame` 必须与驱动一致；建议单独终端起 SLAM 便于隔离故障。**确认原点**（没有出生点，靠流程保证）：地面贴胶带标出起点和 +x 朝向 → 在标记点静止、确认 `odom` 位姿为 0 → 先起 SLAM → `tf2_echo map base_footprint` 起步位姿 ≈ `(0,0,0)`。标记要保留：以后重建图仍从这里出发，航点才对得上。

---

### 步骤 2 · T2 健康检查 【必做】

**一句话**：动车前做一次体检，确认“雷达有有效点、TF 完整、SLAM 已激活、地图在发”。

**在流程中的位置**：这是第一道健康检查门禁。不过这一步，后面录的 bag 和建出的图都不可信。

```bash
python3 tools/scan_health.py
bash tools/health_snapshot.sh /scan /odom /tf /clock /map
ros2 lifecycle get /slam_toolbox
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map odom       # 看到 Translation 后 Ctrl-C
```

**接口与判定**：

| 检查 | 工具 | 期望 | 失败说明 |
|---|---|---|---|
| 雷达 | `scan_health.py` | `frame_id=base_scan`，`points=360`，`valid>300` | 桥接/世界 Sensors/雷达全 `inf` |
| 频率 | `health_snapshot.sh` | `/scan≈5 Hz`，`/odom≈27.8 Hz` | 桥接或 Gazebo 卡住 |
| SLAM | `lifecycle get` | `active [3]` | 参数/TF 不满足；报 `Node not found` 是 daemon 问题，见 §7 |
| 地图 | `/map --field info` | `0.05`，宽高 >1 | QoS 或 SLAM 未出图 |
| TF | `tf2_echo map odom` | 持续输出 `Translation` | `map→odom` 未发布 |
| 时钟 | 各节点 `use_sim_time` | 全 `true` | 混用会 `extrapolation` |

**关键逻辑**：`scan_health.py` 用 `qos_profile_sensor_data` 统计有限值和量程内有效距离；`health_snapshot.sh` 对 `/map` 采 6 秒（`map_update_interval=5.0`），其余 3 秒。

**为什么盯频率**：`0 Hz` = 链路断了（节点崩、桥接断、QoS 不匹配）；频率掉下来 = 下游会超时（`odom_timeout=15 s`、TF 报 `extrapolation`）；`/clock` 一停，所有 `use_sim_time` 节点的时间就冻结。看的是**是否符合预期值**，不是越高越好（`/map` 0.2 Hz 是正常的）。

> `health_snapshot.sh` 还会列出 13 个生命周期节点；建图阶段 12 个 Nav2 节点显示 `(not running)` 是正常的，只看 `/slam_toolbox` 这一行。

> 已知现象：`/map` 只有 0.2 Hz，快照偶尔显示 `(no data in 6s)`；以 `topic echo --once` 为准，不代表 SLAM 坏了。

**实机差异**：无 `/clock`；`scan_health.py --topic <实机雷达>`；`odom→base_footprint` 来自底盘，确认频率/协方差；`GZ_PARTITION` 不适用。

---

### 步骤 3 · T3 开录 bag 【建议】

**一句话**：把完整数据链录下来，建图失败时能离线复盘。

**在流程中的位置**：不参与验收，但强烈建议开；必须在动车前启动。

```bash
mkdir -p bags
BAG=bags/09_factory60x30_mapping_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" /clock /scan /odom /tf /tf_static /map /cmd_vel
```

**用到的接口**：`ros2 bag record` 订阅上述话题；`/map` 是 latched，录到的是若干帧。

**关键逻辑 / 注意**：

- 按此清单录的 bag，`/tf` 含 SLAM 的 `map→odom`（约 50 条/秒）。回放给新 SLAM/AMCL 会出现两个发布者。
- 想离线重跑建图，**另录一袋**：不开 SLAM/AMCL，只遥控走一遍，录 `/scan /odom /tf /tf_static`。
- 收尾用 `ros2 bag info` 确认 `/map` `/cmd_vel` `/tf` 的 `Count>0`。

**实机差异**：去掉 `/clock`；同样会录进定位节点的 `map→odom`，回放前必须停定位节点。

---

### 步骤 4 · T4 自动路线（第一步） 【必做】

**一句话**：先让程序沿外圈走一圈，建立全局拓扑和回环。

**在流程中的位置**：走图的第一步；跑完不要停 T1/T3，直接进入手动补全。

```bash
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30.yaml
# 可选：中部设备岛补盲
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30_racks.yaml
```

**用到的接口**：订阅 `/odom`，发布 `/cmd_vel`；不调用 action/service。

**关键逻辑（`drive_factory_loop.py`）**：路线是 YAML 数据，每段 `drive_x`/`drive_y`/`turn`；每 0.1 s 读里程计，到坐标或角度就切段；航向误差 >0.30 rad 原地转，否则边走边修；每段 `segment_timeout=300 s`，`odom_timeout=15 s`；结束连发 5 次零速度。

**看到什么才能继续**：

| 输出 | 含义 |
|---|---|
| `第 N/8 段: {...}`（路线①）或 `第 N/10 段`（路线②） | 正在跑第 N 段 |
| `到达目标` / `转向完成` | 该段到位 |
| `建图路线完成，已停车` | 成功，脚本退出 |
| `第 N 段超时 (300s)，已停车` | 被卡住；查第 N 段对应通道 |

> 自动路线与手动遥控**不要同时开**，两者都发 `/cmd_vel`。
> 路线①约 33 m / 2.3 分钟；路线②约 30 m / 2.2 分钟（按 0.25 m/s 推算）。

**实机差异**：更建议 Nav2 或示教路线；轮式里程计打滑会让纯 odom 航向控制偏差变大；必须保留人工急停。

---

### 步骤 5 · T4 手动补全（第二步） 【必做】

**一句话**：自动路线只扫外圈，剩下的灰色区域靠人开过去补。

**在流程中的位置**：走图的第二步；两步都完成、车停稳后才能存图。

```bash
ros2 run ros2_demo_mapping teleop_arrow --ros-args \
  --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
```

**用到的接口**：发布 `/cmd_vel`（`geometry_msgs/Twist`，10 Hz）。

**关键逻辑**：`TeleopState` 把 ↑↓←→ 映射成单位速度，按住时每次重复按键刷新计时，超过 `key_timeout=0.6 s` 归零；`ArrowKeyDecoder` 用状态机解析 `ESC [ A`/`ESC O A`，其它键一律停；`main()` 要求 `isatty()`，用 `tty.setcbreak` 保留 Ctrl-C，退出前连发 3 次零速度并恢复终端。

**看到什么才能继续**：主通道两侧、设备岛之间、办公桌椅后方、设备背面由灰变白；回到走过的地方墙线重合；快速转身无明显重影。

> 地图每 5 秒才更新一次，**车停稳后等 5–10 秒**再判断补没补上。

**实机差异**：遥控要走驱动的速度接口，`Twist`/`TwistStamped` 必须匹配；必须有人盯急停。

---

### 步骤 6 · T2 存候选地图并自动检查 【必做】

**一句话**：把内存里的 `/map` 落盘到 `candidates/`，先用脚本查格式和可加载性。

**在流程中的位置**：走图结束后的第一道关；此时**不要**覆盖正式图。

```bash
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_DIR=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps
STAGE=$MAP_DIR/candidates/$STAMP
mkdir -p "$STAGE"
ros2 run nav2_map_server map_saver_cli -f "$STAGE/factory_60x30"
ls -lh "$STAGE"; cat "$STAGE/factory_60x30.yaml"; echo
python3 tools/map_check.py "$STAGE/factory_60x30.yaml"; echo "exit=$?"
```

**用到的接口**：`map_saver_cli` 订阅 `/map`（transient_local），写 `.pgm` + `.yaml`。

**关键逻辑**：`map_saver_cli -f <前缀>` 生成 `<前缀>.pgm/.yaml`，并把**保存时的文件名**写进 `image:`。所以候选必须直接用 `factory_60x30` 保存；先存别名再 `mv`，YAML 仍指向旧名，`map_server` 加载失败，而 `map_check.py` 按 YAML 名找 `.pgm`，查不出这个错。

**本次实测（候选 `20261210_203344`）**：

```text
size = 304 x 208, resolution = 0.05
origin = [-2.096, -2.227, ...]
free=55300 occupied=2737 unknown=5195 total=63232
free_ratio = 87.5%
```

**看到什么才能继续**：`.pgm/.yaml` 成对；YAML 为 `image: factory_60x30.pgm`、`resolution: 0.050`；`echo $?` 为 0。

> `map_check` 不设“空闲率通过线”；本包没有航点文件，不传 `--waypoints`。

**实机差异**：同样先存候选；大图保存更慢；额外检查雷达噪声造成的孤立黑点。

---

### 步骤 7 · 人工验收后转正 【必做·最关键】

**一句话**：机器只能证明“文件能读”，人才能判断“图对不对”；验收通过才覆盖正式图。

**在流程中的位置**：正式图进入关卡 11 的最后一道门。

**人工四项**：

1. 外墙封闭成圈，三扇外门处各有内凹。
2. 主通道与外圈四条通道连通，没有被断开。
3. 走过的地方墙线无明显重影。
4. 办公桌椅、南侧设备、中部设备岛位置正确；没有机器人到不了的灰色封闭区。

**转正逻辑**（与 runbook 步骤 6 一致）：

| 正式图状态 | 动作 |
|---|---|
| 成对存在 | 先备份到 `backup/<时间戳>/`，再覆盖 |
| 首次建图（两个都没有） | 直接放入 |
| 只有一个文件（`BROKEN`） | 停止，先人工处理，避免半对文件 |
| 变量为空（`NOVARS`） | 什么都不做 |

在步骤 6 的 T2 终端里继续执行（`STAMP` / `MAP_DIR` / `STAGE` 必须还在）：

```bash
# 正式地图当前状态。STAMP / STAGE 有空值时什么都不会做。
# PAIR=成对存在，替换前先备份；NONE=首次建图；BROKEN=不成对，先人工处理
if [ -z "$STAMP" ] || [ -z "$STAGE" ]; then
  MAP_STATE=NOVARS
elif [ -f "$MAP_DIR/factory_60x30.pgm" ] && [ -f "$MAP_DIR/factory_60x30.yaml" ]; then
  MAP_STATE=PAIR
elif [ ! -e "$MAP_DIR/factory_60x30.pgm" ] && [ ! -e "$MAP_DIR/factory_60x30.yaml" ]; then
  MAP_STATE=NONE
else
  MAP_STATE=BROKEN
fi
echo "正式地图状态: $MAP_STATE"

if [ "$MAP_STATE" = NOVARS ]; then
  echo "变量缺失，什么都没做：回到步骤 6 设置变量的那个终端重新执行"
elif [ "$MAP_STATE" = BROKEN ]; then
  echo "正式地图不成对，停止替换；先人工检查 $MAP_DIR/factory_60x30.*"
else
  REPLACE=1
  if [ "$MAP_STATE" = PAIR ]; then
    BACKUP=$MAP_DIR/backup/$STAMP
    mkdir -p "$BACKUP" && cp "$MAP_DIR/factory_60x30.pgm" "$MAP_DIR/factory_60x30.yaml" "$BACKUP/" || REPLACE=0
    [ "$REPLACE" = 1 ] || echo "备份失败，没有替换正式地图"
  fi
  if [ "$REPLACE" = 1 ]; then
    cp "$STAGE/factory_60x30.pgm" "$STAGE/factory_60x30.yaml" "$MAP_DIR/" \
      && echo "已替换正式地图" || echo "替换时拷贝出错：正式地图可能只换了一个文件，见下面的说明"
  fi
fi
```

> 备份失败会停在“备份失败，没有替换正式地图”；拷贝出错会提示正式图可能只换了一个文件，此时从 `backup/<时间戳>/` 恢复或重新拷贝。

转正后再跑一次：

```bash
cat "$MAP_DIR/factory_60x30.yaml"; echo
python3 tools/map_check.py "$MAP_DIR/factory_60x30.yaml"
```

**实机差异**：正式图记录建图日期、场地版本、建图人；场地改造后必须重建设图并重新示教航点。

---

### 步骤 8 · 收尾 【必做】

**一句话**：停录、停仿真、确认没有残留进程。

```bash
# T3
ros2 bag info "$BAG"
# T1: Ctrl-C
# T2
ps aux | grep -E 'gz sim|slam_toolbox|rviz2|parameter_bridge|robot_state_publisher|ros2 launch|ros2 bag|teleop_arrow|drive_factory_loop|tf2_echo|ros2 topic' | grep -v grep
```

**看到什么才能继续**：残留进程检查无输出；若录了 bag，`/map` `/cmd_vel` `/tf` 的 `Count>0`。有输出先 `kill -INT`，不退再 `kill -TERM`，`ps -p` 确认。

**为什么重要**：残留的 SLAM 会继续发 `map→odom`，下次建图/巡检会出现双发布者。

---

## 5. 核心原理（第一遍可跳过）

### 5.1 一帧激光在 SLAM 里发生什么

1. `/scan` 到达，`frame_id=base_scan`，360 个距离，5 Hz。
2. 用 `header.stamp` 查 TF：`base_scan → base_footprint → odom`；查不到就丢弃。
3. 门控（本包 `check_min_dist_and_heading_precisely: false`）：距上次处理 ≥ `minimum_time_interval=0.5 s` **且** 位移 ≥ 约 0.45 m（`0.8 × 0.5²` 的平方根）；`minimum_travel_heading` 只在 precise 模式下参与。
4. 扫描匹配：在 odom 预测位姿附近搜索，选与已有地图重合度最高的位姿。
5. 位姿图加节点/边；回环要求连续 10 个节点匹配（`loop_match_minimum_chain_size`），触发后用 Ceres 全局优化。
6. 发布 `map→odom`（`transform_publish_period=0.02`，50 Hz）。
7. 栅格化并发 `/map`（`map_update_interval=5.0`，0.2 Hz）。

**三个现象由此解释**：

- 原地小幅转圈地图不长：原地不产生位移，默认模式又不用 heading，所以不会触发新帧。
- 走慢一点图更清晰：运动畸变小、打滑少，扫描匹配更容易收敛（处理时的位移阈值仍是约 0.45 m）。
- 回环时地图“跳一下”：全局优化把累积漂移一次性摊平。

### 5.2 地图文件存了什么

`.pgm` 一格一像素：白 254=空闲，黑 0=障碍，灰 205=未知。`.yaml` 记录 `image`、`resolution`、`origin`（图片左下角在世界中的坐标）、阈值。

> `origin` 是图片左下角的坐标，取决于建图范围，**不是 `map` 原点，也不是机器人起点**；所以不是 `[0,0,0]` 很正常，不要为了“好看”改它。
> `serialize_map` 存的是位姿图（`.posegraph`/`.data`），不能给 Nav2 当静态地图。

---

## 6. 数据监控手册

| 监控项 | 命令 | 正常值 | 异常先查 |
|---|---|---|---|
| 节点 | `ros2 node list` | 含 `slam_toolbox`、`robot_state_publisher` | daemon/RMW；先 `ros2 daemon stop` |
| daemon | `ps -o command= -p $(pgrep -f ros2cli.daemon.daemonize)` | 末尾 `--ros-domain-id 73`、`--rmw-implementation rmw_cyclonedds_cpp` | 与终端环境不一致：`ros2 daemon stop` |
| SLAM 状态 | `ros2 lifecycle get /slam_toolbox` | `active [3]` | TF、参数、`/scan` |
| 雷达 | `python3 tools/scan_health.py` | 360 点，`valid>300` | 桥接、世界插件、全 `inf` |
| 频率 | `bash tools/health_snapshot.sh` | `/scan≈5 Hz`，`/odom≈27.8 Hz` | Gazebo 卡住、桥接断 |
| 地图元数据 | `ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable` | `0.05`，宽高 >1 | QoS、SLAM 未 active |
| `map→odom` | `tf2_echo map odom` | 持续、静止稳定 | 未 active / 双发布者 |
| 速度 | `ros2 topic hz /cmd_vel` | 遥控 10 Hz | 终端无焦点、类型不对 |
| 地图质量 | `python3 tools/map_check.py <yaml>` | 退出码 0 | 文件名、origin、三态比例 |
| bag | `ros2 bag info "$BAG"` | 关键话题 Count>0 | 录晚、录错目录 |

**展示建议**：演示时只挑 3 条——`scan_health.py`（雷达）、`lifecycle`（SLAM）、`map_check`（地图质量）；其余放排障时用。

---

## 7. 常见问题分析

| 阶段 | 现象 | 根因 | 处理 |
|---|---|---|---|
| 启动 | `Fixed Frame [map] does not exist` | SLAM 还没发 `map→odom` | 等 `Registering sensor`；不要改 Fixed Frame |
| 启动 | `Requesting list of world names` 刷屏 | `create` 等 Gazebo server | 正常，等到 `Entity creation successful` |
| 启动 | 关 RViz 后 Gazebo 也退出 | 用的是 `nav2_bringup` RViz launch | 确认启动的是 `mapping.launch.py` |
| 环境 | 节点明明在跑，`ros2 node list` 为空或报 `Node not found` | daemon 和节点不在同一环境：`ROS_DOMAIN_ID` 不同，或 daemon 被没加载 `.zshrc` 的 shell 以 Fast DDS 启动 | 在正常终端里 `ros2 daemon stop` 后重试；核对命令见 §6 |
| 时钟 | `extrapolation into the future/past` | `use_sim_time` 不一致 | 全链路 `use_sim_time:=true` |
| SLAM | `/scan` 有数据但地图 1×1 | 雷达全 `inf`（空世界/高度不对） | 看 `scan_health.py` 的 `valid` |
| SLAM | 地图 5 秒才长一次 | `map_update_interval=5.0` | 正常，不是卡住 |
| SLAM | 走回头路墙叠两层 | 回环未触发/匹配差 | 走闭合回路、放慢、别快速原地转 |
| 遥控 | 按方向键车不动 | 非真终端/无焦点/类型不对 | 真终端 `ros2 run`；`topic info /cmd_vel -v` |
| 遥控 | 按住走走停停 | 系统重复延迟 > `key_timeout` | 调大 `key_timeout` 或缩短系统延迟 |
| 自动路线 | `第 N 段超时` | 该段被挡 | 对照路线文件第 N 段 |
| 存图 | `image:` 指向旧文件名 | 先存别名再改名 | 用最终名重存；`map_check` 发现不了 |
| 转正 | 正式目录只剩一个文件 | 拷贝中断/误删 | 从 `backup/<时间戳>/` 恢复成对 |
| 收尾 | 下次启动位置乱跳 | 上次 SLAM/AMCL 残留 | 进程检查 + `kill -INT` |

---

## 8. 实机实施差异

| 环节 | 仿真 | 实机 | 必须确认 |
|---|---|---|---|
| 时间 | `/clock`，`use_sim_time=true` | 系统时间，`false` | 所有节点一致 |
| 传感器 | gpu_lidar，5 Hz，360 点，0–20 m | 真实雷达 | `frame_id`、量程、高度、频率 |
| 里程计 | DiffDrive，几乎无噪声 | 轮速/IMU/编码器 | 协方差、打滑、发布者 |
| SLAM | `slam_toolbox` 在线 | 同样可用 | `scan_topic`/`base_frame`/门控按实车调 |
| 遥控 | `Twist` 到 `/cmd_vel` | 可能是 `TwistStamped` | 类型与安全限速 |
| 地图 | 15×10 规则世界 | 实际场地 | 先勘察、再建图、再验收 |
| 原点 | 出生点 `(0,0,0)`，里程计从 0 开始 | 地面标记起点，里程计手动清零 | 起步 `map→base_footprint ≈ 0`（见步骤 1） |
| 安全 | 软件限速，无硬件急停 | 独立急停/防撞 | 建图前验证急停 |
| 流程 | 一人四终端 | 两人：驾驶 + 地图盯屏 | 通信与口令 |

**实机建图最低检查**：电池、急停、雷达、底盘速度方向、`odom` 正方向、起点标记与里程计清零、`map→odom` 唯一发布者。任一不确定，不要开始。

---

## 9. 验收清单

- [ ] `colcon build` 0 错误，`pytest` 41 passed
- [ ] 出现 `Registering sensor`，`/slam_toolbox` 为 `active [3]`
- [ ] `scan_health.py`：`points=360`，`valid>300`
- [ ] `/map` 元数据 `resolution=0.05`，宽高 >1
- [ ] `tf2_echo map odom` 持续输出
- [ ] 若录了 bag：`/map` `/cmd_vel` `/tf` 的 `Count>0`
- [ ] 候选 `.pgm/.yaml` 成对，`image:` 为最终文件名
- [ ] `map_check.py` 退出码 0
- [ ] 人工四项检查通过
- [ ] 转正后正式图成对，再次 `map_check` 通过
- [ ] 无残留进程
