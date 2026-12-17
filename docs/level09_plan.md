# 关卡 09 · SLAM 建图 —— 开工检查报告与学习计划

> 依据：《ROS 2 + Nav2 从入门到进阶》PDF p.104–106（关卡 09）、p.45–48（第 11 章）、p.36–44（第 8–10 章）。
> 实测环境：macOS 26 / Apple M1 Pro、ROS 2 Jazzy（Homebrew tap）、Gazebo Harmonic 8.15.0、RMW = rmw_cyclonedds_cpp。
> 实测日期：2026-12-07。文中所有"实测值"都是当天在 `~/Desktop/ros2-demo` 上跑出来的，不是照抄书上或官方文档。
> 用法：开工前先读第 0 节建立全景，再读第 1 节做检查；干活时只看第 2 节；理解代码看第 3 节。

---

## 目录

0. [整套系统的运行逻辑](#0-整套系统的运行逻辑)
1. [开工前检查报告](#1-开工前检查报告)
2. [关卡 09 详细学习计划](#2-关卡-09-详细学习计划)
3. [核心代码阅读路线](#3-核心代码阅读路线)
4. [与关卡 10 的衔接](#4-与关卡-10-的衔接)
5. [附录 A · 实测数据](#附录-a--实测数据)
6. [附录 B · 本次检查的覆盖与局限](#附录-b--本次检查的覆盖与局限)

---

## 0. 整套系统的运行逻辑

> 这一节是全景：先把"谁在跑、靠什么连、数据怎么走"讲清楚，再去看第 1 节的检查清单和第 2 节的操作步骤，你会知道每一步在整条链上是哪一环。

### 0.1 心智模型：没有"一个程序"

ROS 2 里没有"一个程序"这回事。你敲的每条 `ros2 launch` / `ros2 run`，拉起的都是若干**互不认识的独立进程**。它们只靠三种公共频道协作：

| 频道 | 大白话 | 本关卡用在哪 |
|---|---|---|
| **话题 topic** | 广播电台，谁想听谁订阅 | 激光、里程计、速度指令、地图 |
| **服务 service** | 打电话点名办事，有请求有回复 | 保存地图、暂停建图 |
| **TF** | 一本"谁在谁坐标系里"的换算账本 | 机器人位姿、雷达位置、地图对齐 |

整套系统可以想成：**一个房间（Gazebo）＋ 一辆车（TB3）＋ 一个翻译官（bridge）＋ 一个拿着激光笔边照边画户型图的人（slam_toolbox）＋ 坐在屏幕前开车的你（teleop）**。

### 0.2 TF 账本：三段，各有唯一主人

TF 是一棵树，每条边回答一个问题："从 A 坐标系看，B 在哪"。关卡 09 里只有三段：

```
map ──(slam_toolbox 算，50 Hz)──→ odom
                                     └──(Gazebo 差速插件算，27.8 Hz)──→ base_footprint
                                                                           └──(robot_state_publisher 从 URDF 算，静态)──→ base_link
                                                                                                                            ├→ base_scan
                                                                                                                            ├→ imu_link
                                                                                                                            └→ wheel_left_link / wheel_right_link
```

| 边 | 谁发 | 频率 | 数据来源 | 特点 |
|---|---|---|---|---|
| `odom → base_footprint` | Gazebo `DiffDrive` 插件（经桥接） | 27.8 Hz | 轮子转速积分 | 连续、平滑，但会慢慢漂 |
| `map → odom` | slam_toolbox | 50 Hz | 扫描匹配结果 | 准确，但回环时会给一下"跳变" |
| `base_footprint → base_link → base_scan` | robot_state_publisher | 静态（一次发布） | URDF 里的几何关系 | 永远不变 |

两条硬规则：

1. **同一条边只能有一个发布者。** slam_toolbox 和 AMCL（关卡 10）绝不能同时发 `map→odom`，否则机器人位置会来回乱跳。
2. **`map` 和 `odom` 之间的修正，不改下面的链条。** 底层 `odom→base_footprint` 保持车轮的真实推算，把"整体歪了多少"单独记在 `map→odom` 这条边上。这样上层导航看 `map` 系永远是准的，而底下的连续性不会被破坏。

**为什么中间要隔一个 `odom`？** 因为轮子推算的位置不能直接改——改了就和你已经画出来的图对不上了。设计成两层：底层负责"连续"，上层负责"准确"。

### 0.3 第 1 步 · 终端 1 的 20 秒：启动顺序

`tb3_gazebo.launch.py` 干的不是"启动仿真"，而是"按严格顺序把 4 样东西拉起来"。这个顺序里有两个**必须等**。

#### 0.3.1 先把世界翻译成 SDF

世界文件 `tb3_sandbox.sdf.xacro` 是 xacro（带宏和变量的模板），而 `gz sim` 只认展开后的 SDF。所以第一步是跑一个 `xacro` 进程，把模板展开到临时文件（`tb3_gazebo.launch.py:48-51`）：

```python
world_sdf = tempfile.mktemp(...)
expand_world = ExecuteProcess(
    cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world])
```

`headless:=` 在这里被塞进世界模板，决定要不要加载 `SceneBroadcaster`（给 GUI 客户端用的系统）。

#### 0.3.2 `OnProcessExit`：必须等世界写完

```python
RegisterEventHandler(OnProcessExit(
    target_action=expand_world,
    on_exit=[spawn_tb3, gz_split, robot_state_publisher, rviz],
))
```

如果不等，Gazebo server 可能去读一个**只写了一半的 SDF**，直接解析失败。所以 launch 把"世界展开完成"当成发令枪，枪响之后才同时拉起后面 4 样东西。

**列表顺序是有讲究的**：`spawn_tb3` 排在 `gz_split` 前面，因为 `spawn_tb3.launch.py` 里有 `AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ...)`。launch 按顺序执行 action，环境变量先设好，后面启动的 gz server 才继承得到。sandbox 世界里的 `<uri>model://turtlebot3_world</uri>` 就靠这个路径解析。

#### 0.3.3 Gazebo：server 和 GUI 分成两个进程

`gz_split.launch.py:59-69` 起两条命令：

```bash
gz sim -r -s -v 3 /tmp/ros2_demo_xxxx.sdf   # server：真正跑物理和传感器
gz sim -g -v 3                              # GUI：只是个"显示器"客户端
```

**真正在算的是 server。** 传感器数据、物理、TF 全是 server 产生的；GUI 只是远程看画面的客户端。macOS 上必须分成两个进程，这是阶段 0 实测过的结论。

#### 0.3.4 把机器人塞进世界：环境变量、桥接、create

`spawn_tb3.launch.py` 同时起两件事：

**① `parameter_bridge`（翻译官）** 读 `turtlebot3_waffle_bridge.yaml`，在 Gazebo 通信层（gz-transport）和 ROS 通信层（DDS）之间建 7 条桥。方向是整套系统的命脉：

| 话题 | 方向 | 类型 |
|---|---|---|
| `/clock`、`/scan`、`/odom`、`/tf`、`/imu`、`/joint_states` | **GZ → ROS** | 传感器 / 状态 |
| `/cmd_vel` | **ROS → GZ** | 控制指令 |

**桥接是"按名字 + 按类型"配对的。** 话题名对、消息类型不对，桥就不转发，而且**不报错**——接收方只是安静地收不到。这就是 `TwistStamped` 遥控车不动的全部原因（见 0.7）。

**② `create`（放置机器人）** 先跑 xacro 展开 `gz_waffle.sdf.xacro`，再通过 Gazebo 的 create 服务把模型放进世界，默认位置 `(-2.0, -0.5, 0.01)`。

`create` 启动时 server 可能还没就绪，它会**反复轮询**世界列表，日志里那串 `Requesting list of world names` 就是它。等 5～20 秒是正常的，不是卡死。

机器人 SDF 里定义了这次建图的全部"感官"和"肌肉"：

| 部件 | 配置 | 产出 |
|---|---|---|
| `hls_lfcd_lds`（gpu_lidar） | 5 Hz，360 点，0～20 m，`gz_frame_id: base_scan` | gz 话题 `/scan` |
| `tb3_imu` | 200 Hz，`imu_link` | gz 话题 `/imu` |
| `DiffDrive` 插件 | 轮距 0.287 m，轮半径 0.033 m，最大 0.46 m/s | 订阅 `/cmd_vel`，发 `/odom`、`/tf` |
| `JointStatePublisher` 插件 | 30 Hz | `/joint_states` |

注意 DiffDrive 的 frame 名是写死的：`<frame_id>odom</frame_id>`、`<child_frame_id>base_footprint</child_frame_id>`。**这两个名字必须和 slam_toolbox 的 `odom_frame` / `base_frame` 一字不差**，否则 TF 树断在中间，SLAM 永远等不到变换。

#### 0.3.5 robot_state_publisher：把 URDF 变成静态 TF

它读 `turtlebot3_waffle.urdf`，往 `/tf_static` 发 `base_footprint→base_link→base_scan/imu_link/轮子` 这些固定关系，同时订阅 `/joint_states` 发轮子的动态 TF。

**为什么必须有它？** 雷达数据说的是"在 `base_scan` 里前方 1.2 m 有堵墙"，SLAM 需要的是"这堵墙在 `odom` 里在哪"。中间缺了 `odom→base_footprint→base_link→base_scan` 这条链就换算不过去。**这条链断一环，SLAM 一帧都处理不了。**

#### 0.3.6 RViz 的报错，以及"关窗口即退出"

RViz 的 Fixed Frame 是 `map`，但此刻 `map` 还不存在——要等 slam_toolbox 起来才有。所以它会持续报：

```
Fixed Frame [map] does not exist
```

**这是设计如此，不是错误。** Map、LaserScan、TF、RobotModel 这些 Display 都已经配好，不需要手动加。

另一个必须知道的行为：`nav2_bringup/launch/rviz_launch.py:99-113` 注册了 `OnProcessExit → Shutdown`。所以**关 RViz 窗口 = 整个 launch 一起退出**，包括 Gazebo。练的时候别手滑。

### 0.4 第 2 步 · 此刻的数据链

跑完第 1 步，你得到一个只"会动、会看"的机器人，还没有"会记路"的大脑：

```
Gazebo server
 ├─ 雷达 ──────────→ gz /scan ────────┐
 ├─ 差速插件 ──────→ gz /odom, /tf ───┤
 ├─ IMU ──────────→ gz /imu ─────────┤
 ├─ 关节发布 ──────→ gz /joint_states ┤
 └─ 世界时钟 ──────→ gz /clock ───────┤
                                       ▼
                              parameter_bridge（翻译官）
                                       │
                                       ▼
        ROS: /scan(5Hz) /odom(27.8Hz) /tf(41.7Hz) /imu(200Hz) /joint_states /clock(330Hz)
                                       │
                    ┌──────────────────┴──────────────────┐
                    ▼                                     ▼
        robot_state_publisher                       slam_toolbox（第 3 步）
        发静态 TF + 轮子 TF                          订阅 /scan，读 TF
```

`/clock` 是仿真世界的"心跳"。所有节点都必须 `use_sim_time: true`，意思是"别用电脑的系统时间，用 `/clock` 的时间戳"。如果 SLAM 用系统时间、Gazebo 用仿真时间，两边的 TF 时间戳会差出一个纪元，tf2 直接报 `extrapolation into the future/past`——**这是以后 90% 排障的入口错误**。

### 0.5 第 3 步 · slam_toolbox 为什么要"配置→激活"两步

`online_async_launch.py` 起的不是普通节点，而是一个**生命周期节点（LifecycleNode）**：

```
unconfigured ──CONFIGURE──→ inactive ──ACTIVATE──→ active
```

1. `online_async_launch.py:62-68` 发 `CONFIGURE`
2. `:70-84` 监听状态，看到进入 `inactive` 就打印 `[LifecycleLaunch] Slamtoolbox node is activating.`，再发 `ACTIVATE`

**为什么不用普通节点？** 因为 `configure` 阶段要先做一堆"准备好才能开始"的事：读参数文件、建 `/scan` 订阅、建 TF 缓冲区并确认 `odom` / `base_footprint` 存在。只有这些都齐了才 `activate`，保证**要么完整可用，要么完全不动**，不会在"半启动"状态下吞掉几帧数据。它还顺带支持了暂停 / 恢复建图——过关挑战③的那几个服务就是基于生命周期状态实现。

要盯的两行日志：

```
[LifecycleLaunch] Slamtoolbox node is activating.
Registering sensor: [Custom Described Lidar]
```

第一行说明状态机走完了，第二行说明它认出了 `/scan`。少任何一行，后面的图都不会长。

### 0.6 第 4 步 · 一帧激光的完整旅程（核心）

这是整个关卡最该想清楚的部分。每 200 ms（5 Hz）有 360 个距离值进来，slam_toolbox 内部依次做这些事。

#### 0.6.1 出生：一帧扫描长什么样

`/scan` 里最重要的是三样：

- `header.frame_id = base_scan`：这些距离是相对于车头雷达坐标系的
- `ranges[360]`：每个角度上的距离，单位米；打不到就是 `inf`
- `header.stamp`：这一帧是什么时候测的（仿真时间）

**空世界为什么建不出图**：雷达装在 z=0.15 m，水平扫一圈；地面在 z=0，射线和地面平行，打不到；周围又没有墙。360 个值全是 `inf`。没有障碍点 = 没有信息 = 地图永远是 1×1 的未知格。

#### 0.6.2 对时：这一帧属于哪个时刻

slam_toolbox 拿 `header.stamp` 去 TF 缓冲区查："在这个时间点，`base_scan` 相对于 `odom` 在哪？"查的是两段链：

```
odom → base_footprint（Gazebo 发，27.8 Hz）
base_footprint → base_scan（robot_state_publisher 发，静态）
```

**TF 不是"当前值"，是带时间戳的历史记录。** 激光帧的时间戳必须落在 TF 缓冲区覆盖的范围内（默认 30 秒）。如果 bridge 停了、TF 不再更新，几秒后新来的扫描就查不到对应变换，报 `extrapolation`，这一帧被丢弃。

#### 0.6.3 门控：不是每一帧都值得记

收到扫描 ≠ 立刻加进地图。要过三道门（`mapper_params_online_async.yaml`）：

| 参数 | 值 | 含义 |
|---|---|---|
| `minimum_time_interval` | 0.5 s | 距上次处理不到 0.5 秒，不看 |
| `minimum_travel_distance` | 0.5 m | 距上次建节点走了不到 0.5 米 |
| `minimum_travel_heading` | 0.5 rad | 且转的角度也不到 0.5 弧度 |

后两条是"或"：**走得够远，或者转得够多**，满足一个就算新节点。两条都不满足，这一帧进缓冲区，不建节点。

这解释了两个现象：

- 原地小幅度转圈，地图不长——确实在动，但没动够 0.5 rad
- 慢慢走地图更清晰——帧间位移小，匹配容易对齐

#### 0.6.4 扫描匹配：不信里程计，自己看一眼

1. 里程计说："你现在应该在 `odom` 的 (0.50, 0.02)。"
2. slam_toolbox 不完全信——它拿这一帧 360 个激光点，在 (0.50, 0.02) 附近一小圈范围里试很多候选位姿（平移 ±0.25 m 左右、旋转 ±20° 左右）。
3. 每个候选位姿都把激光点投到已有地图上，算重合度。
4. 选重合度最高的那个，作为**真正记账用的位姿**。

差值就是这段时间里程计的累计误差。`use_scan_matching: true` 就是开这个；关掉只剩轮子推算，图会越走越歪。

#### 0.6.5 建节点：往位姿图里添一笔

slam_toolbox 内部维护的是**位姿图**，不是一张图：

- **节点** = 机器人某一时刻的位姿 + 那一帧扫描
- **边** = 相邻节点之间的相对位置（来自匹配结果）

每满足一次门控，就加一个新节点、一条新边。

#### 0.6.6 回环检测：走回老地方时"缝合"

当机器人回到走过的地方，slam_toolbox 把当前扫描拿去和历史节点比对（`loop_search_maximum_distance: 3.0`，只在 3 米内找候选）。它不会凭一帧下结论——`loop_match_minimum_chain_size: 10` 要求**连续至少 10 个节点都匹配上**，才认这是一次真正的回环。

认出来之后，它加一条"这两个节点其实是同一个地方"的约束，然后让 Ceres 求解器（`solver_plugin: solver_plugins::CeresSolver`）**重新优化整张位姿图**。

这就是走回起点时地图**突然"缝"一下**的原因——累积漂移被一次性摊平，鬼影（同一堵墙叠两层）也是这么消掉的。

#### 0.6.7 发布 `map→odom`：把修正量交出去

匹配完，slam_toolbox 手里有两个位姿：

- 机器人在 `map` 里应该在的位置（匹配结果，准）
- 机器人在 `odom` 里在哪（里程计，连续但漂）

两者一合，就推出"`map` 和 `odom` 差了多少"，以 **50 Hz**（`transform_publish_period: 0.02`）发布 `map→odom`。**它绝不会改 `odom→base_footprint`**——那条边的主人永远是 Gazebo 的差速插件。

#### 0.6.8 栅格化并发 `/map`：每 5 秒一帧

位姿图只是内部记账，要给人看、给 Nav2 用，还得转成**占据栅格地图**：世界切成 5 cm × 5 cm 的格子。

- 激光射线扫过的格子 → **白（空闲，像素 254）**
- 激光打中的格子 → **黑（障碍，像素 0）**
- 没扫到的 → **灰（未知，像素 205）**

`map_update_interval: 5.0` 决定它**每 5 秒才发一次 `/map`**，所以 `ros2 topic hz /map` 只有 **0.2 Hz**。RViz 里地图一卡一卡地长是正常的。

**为什么 `map→odom` 50 Hz，`/map` 只有 0.2 Hz？** 用途不同：TF 要跟得紧，导航要实时知道机器人在哪；地图是重活（栅格化 + 序列化），5 秒一次够用。**频率不同不代表哪里坏了**——这是最容易误判成"SLAM 卡了"的地方。

### 0.7 第 5 步 · 遥控指令怎么走回去

前面全是上行，现在讲下行：

```
你按键
  → teleop_twist_keyboard 发 geometry_msgs/Twist 到 /cmd_vel
  → bridge 按 yaml 的 ROS_TO_GZ 方向翻译成 gz.msgs.Twist
  → Gazebo 的 DiffDrive 插件收到，换算成左右轮转速
  → 物理引擎让车动
  → 车轮转动 → 里程计更新 → odom→base_footprint 更新
  → 下一帧激光在 odom 里的位置变了 → 回到 0.6 节
```

这是一个**闭环**：控制改变位姿，位姿改变下一帧激光的解读。

**为什么 `turtlebot3_teleop` 在这里纹丝不动**：Jazzy 版它发 `geometry_msgs/msg/TwistStamped`，而桥接配置要的是 `geometry_msgs/msg/Twist`。ROS 2 里**话题名相同、类型不同，消息根本不会投递，而且不报错**。发布方看到"没人订阅"不说，订阅方看到"没数据"也不说。于是终端一切正常，车一动不动。

**为什么一开始要把速度降到 0.15 左右**：两次扫描间隔 200 ms。全速 0.46 m/s 时帧间位移 9 cm，匹配的搜索范围和重叠度都变差；快速转身更糟，激光点会"拖影"。慢一点，匹配更容易收敛。

### 0.8 第 6 步 · 保存地图到底存了什么

`map_saver_cli` 做的事很简单：**订阅 `/map`，拿到一帧，写盘**。产物是两个文件：

**`.pgm`** —— 一张灰度图，**一个格子一个像素**。白 254、黑 0、灰 205。

**`.yaml`** —— 这张图怎么摆到世界坐标里：

```yaml
image: tb3_sandbox.pgm     # 只写文件名，不写路径
mode: trinary
resolution: 0.050          # 一个像素 = 5 cm
origin: [-0.948, -2.072, 0] # 图片左下角像素对应的世界坐标
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

三个必须理解的细节：

1. **`origin` 不是 `[0,0,0]` 是正常的。** 它是"地图图片左下角"在世界里的位置，取决于你从哪出发、图长到哪。书上写 0 只是示例环境不同，别照抄。
2. **`.pgm` 和 `.yaml` 必须同目录、同文件名。** yaml 的 `image` 只有文件名，靠相对目录找图。单独移动或改名其中一个，地图就加载不了。
3. **`resolution` 是"一格几米"，不是图片清晰度。** 改成 0.10 会让同样环境用一半的格数、文件小一半，但墙会变粗、细节丢失——这就是过关挑战②。

**`serialize_map` 存的是完全不同的东西**：它把内部的**位姿图**（节点 + 边）序列化成 `.posegraph` + `.data`，以后可以加载回来接着建图，不能给 Nav2 当静态地图用。别把两者搞混。

### 0.9 第 7 步 · 退出时发生什么

- **Ctrl-C**：launch 给所有子进程发 SIGINT，SLAM 节点走 `deactivate → cleanup → shutdown`。
- **关 RViz 窗口**：`rviz_launch.py` 注册了 `OnProcessExit → Shutdown`，整个 launch 立刻收工，Gazebo 一起退出。
- **终端 2 的 slam_toolbox 崩了**：不影响终端 1，仿真照跑；重新起一次 SLAM 即可（地图会从头开始，除非用 `serialize_map` 存过位姿图）。**这就是分三个终端的价值——故障隔离。**

### 0.10 一张图串完闭环

```
        ┌──────────── 你按键 ────────────┐
        ▼                                │
   /cmd_vel (Twist)                       │
        │ bridge ROS→GZ                   │
        ▼                                │
   Gazebo DiffDrive ──→ 轮子转 ──→ odom→base_footprint 更新
        │                                        │
        │ 雷达扫一圈                              │
        ▼                                        │
   /scan (5Hz, base_scan)                        │
        │                                        │
        └────────────► slam_toolbox ◄────────────┘
                           │  查 TF：base_scan 在 odom 里在哪
                           │  门控：动够 0.5 m 或 0.5 rad 了吗
                           │  匹配：在候选位姿里找最吻合的
                           │  建节点 / 回环时全局优化
                           │
                ┌──────────┴──────────┐
                ▼                     ▼
        map→odom (50Hz)          /map (0.2Hz)
                │                     │
                ▼                     ▼
          Nav2（关卡 10）        RViz 显示 / map_saver 存盘
```

### 0.11 断链症状速查

| 症状 | 最可能断在哪 | 先查什么 |
|---|---|---|
| 车不动，`/cmd_vel` 有数据 | 消息类型不对 | `ros2 topic info /cmd_vel -v` |
| `/scan` 没数据 | bridge 或世界缺 Sensors 插件 | `ros2 topic hz /scan`、bridge 终端日志 |
| `/scan` 有，但地图永远 1×1 | 雷达全 `inf`（空世界） | `ros2 topic echo /scan --once` |
| `/scan` 有，SLAM 不处理 | TF 链断了 | `tf2_echo odom base_footprint` |
| TF 查不到 / 一直 extrapolation | `use_sim_time` 不一致 | 各节点参数 |
| `map→odom` 没有 | SLAM 没到 `active` | `ros2 lifecycle get /slam_toolbox` |
| 地图在长，但 `/map` 5 秒才更新 | 正常 | 看 `map_update_interval` |
| 走回头路墙叠两层 | 回环没触发或匹配差 | 走慢点、走成闭合回路 |

---

## 1. 开工前检查报告

### 1.1 结论

**运行时没有任何阻塞，可以直接开始建图。** 但有 3 件事必须在开工前处理，否则会在 10 分钟内卡住。

### 1.2 逐项结果

| 检查项 | 状态 | 证据 |
|---|---|---|
| `colcon build --symlink-install` | ✅ | `4 packages finished [3.19s]`，0 错误 |
| 分层启动 `tb3_gazebo.launch.py`（空世界） | ✅ | `/scan` 5 Hz、`/odom` 27.8 Hz、`/imu` 200 Hz、`/clock` ≈330 Hz（RTF≈1），TF 四段完整，日志无 error |
| 分层启动（`tb3_sandbox` 世界） | ✅ | 雷达 360/360 点有效，最近障碍 0.49 m |
| `slam_toolbox online_async` | ✅ | `active [3]`，`/map` 0.2 Hz，`map→odom` 正常发布 |
| 键盘遥控 | ⚠️ **必须换工具** | `turtlebot3_teleop` 在这个仿真里不会让机器人动（见 1.4 坑 1） |
| 保存地图 | ✅ | `map_saver_cli`、`/slam_toolbox/save_map`、`serialize_map` 三种都成功 |
| 一键 SLAM `tb3_simulation_launch.py slam:=True` | ✅ | slam_toolbox + 8 个 Nav2 服务器全部 `active [3]`（当时版本；当前 `nav2_bringup` 为 12 个） |
| `colcon test` | ❌ | 4 errors：本机没装 `flake8` / `pydocstyle`；补到临时目录后仍有 225 处风格违规 |
| git | ❌ | 阶段 1–3 的全部代码未提交，只有 `v0.0-env` 一个 tag |
| 计划要求的文件 | ❌ | `demo_world.sdf.xacro`、`docs/tb3_dataflow.md`、`docs/checklist_tb3.md` 都不存在 |
| `.gitignore` | ❌ | 13.2 MB 的书 PDF 没有被忽略（第 9 行锚定在根目录，文件却在 `docs/`） |

### 1.3 开工前必须先做的 3 件事（约 40 分钟）

#### ① 修 .gitignore（5 分钟，最重要）

现在任何一次 `git add -A` / `git add docs` 都会把 13.2 MB 的书 PDF 永久写进 git 历史（删掉需要重写历史）。

把 `.gitignore` 第 9 行改成：

```
docs/ROS2_Nav2_从入门到进阶.pdf
```

再追加两行：

```
frames*.gv
.pytest_cache/
```

验证：

```bash
cd ~/Desktop/ros2-demo
git check-ignore -v docs/ROS2_Nav2_从入门到进阶.pdf frames.gv
```

两行都要命中。这一步要在任何其他 commit **之前**做。

#### ② 把阶段 1–2 落袋（20 分钟）

8 个关卡至今 0 个 commit。用**显式路径**提交（不要用 `git add -A`）：

```bash
cd ~/Desktop/ros2-demo
git add .gitignore
git commit -m "chore(git): 修正参考书 PDF 的忽略路径，忽略 frames*.gv 与 .pytest_cache"

git add src/ros2_demo_tutorial src/pkg_demo \
        src/ros2_demo_bringup/launch/tb3_gazebo.launch.py \
        src/ros2_demo_bringup/package.xml \
        src/ros2_demo_navigation/maps/.gitkeep \
        docs/DEVELOPMENT_PLAN.md
git commit -m "feat: 阶段 1–2 关卡 01–08 代码 + 关卡 09 分层启动入口

- ros2_demo_tutorial：关卡 01–02
- pkg_demo：关卡 02(Twist 挑战)–08
- ros2_demo_bringup：tb3_gazebo.launch.py（分层启动第 1 层）
- 已知遗留：lint 待修（flake8/pep257，见 docs/level09_plan.md 1.5）"

git tag -a v0.1-basics -m "阶段 1：关卡 01–08"
```

**`maps/.gitkeep` 必须提交**：git 不跟踪空目录，换机器 clone 后没有 `maps/`，`colcon build` 会直接 `FATAL_ERROR`。

> 关于你「所有已有测试必须通过才能提交」的规则：严格按它得先清 225 处 lint。建议这次在 commit body 里写明「lint 待修」，然后开一个独立的 `chore(lint)` commit 收尾——先保住代码，风格单独修。**这一条由你定。**

#### ③ 定世界（2 分钟）

`tb3_gazebo.launch.py` 默认世界是 `tb3_empty_world`，而**空世界里雷达 360 个点全是 `inf`**（地面在 z=0、雷达在 z≈0.15 水平扫，打不到任何东西），建出来的图永远是 1×1 格。已实测。

| 方案 | 改动 | 说明 |
|---|---|---|
| **(a) 直接用 sandbox（推荐）** | 0 行代码，启动时加 `world:=...` | 迷宫地形，最适合练习建图和回环 |
| (b) 补 `demo_world` | 新建 `src/ros2_demo_bringup/worlds/`，改 `CMakeLists.txt` | 阶段 2 欠账，可作选做 |

选 (a) 就把地图命名为 `tb3_sandbox_<日期>`，**不要叫 `demo_world`**——名字要和实际加载的世界对得上。

### 1.4 三个本机特有的坑（本次实测发现）

#### 坑 1 · `turtlebot3_teleop` 在这个仿真里不能用

```python
# /opt/homebrew/opt/ros2-jazzy/lib/python3.11/site-packages/turtlebot3_teleop/script/teleop_keyboard.py
:59   TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']   # 没设环境变量就 KeyError 退出
:147  if ROS_DISTRO == 'humble':
:148      pub = node.create_publisher(Twist, 'cmd_vel', qos)
:149  else:
:150      pub = node.create_publisher(TwistStamped, 'cmd_vel', qos)   # Jazzy 走这里
```

桥接配置 `turtlebot3_waffle_bridge.yaml` 要的是 `geometry_msgs/msg/Twist`。Jazzy 下它发 `TwistStamped` → **话题类型对不上，机器人纹丝不动**，而终端里不会有任何报错。

DEVELOPMENT_PLAN.md 第 3 节写的「`export TURTLEBOT3_MODEL=waffle` 不需要」只对 launch 文件成立，对 `turtlebot3_teleop` 不成立。

**正确工具是 `teleop_twist_keyboard`**：它有 `stamped` 参数，默认 `False`，发的是 `Twist`，与桥接匹配。

#### 坑 2 · `headless` 必须写 `True` / `False`，不能写小写

`nav2_bringup/launch/tb3_simulation_launch.py:234-235` 把 `headless` 直接拼进 `PythonExpression`：

```python
condition=IfCondition(PythonExpression([use_simulator, ' and not ', headless]))
```

写 `headless:=true` 会报 `name 'true' is not defined`，launch 直接崩（还会连带一个临时文件清理的 `FileNotFoundError`）。

> 你自己写的 `tb3_gazebo.launch.py` 没有这个问题（它用 `PythonExpression` 比较字符串），但也建议统一写 `true|false` 保持习惯一致。

#### 坑 3 · 空世界建不出图；`/map` 只有 0.2 Hz 是正常的

- 空世界：雷达全 `inf` → 地图 1×1 格
- `/map` 0.2 Hz：`map_update_interval: 5.0`，5 秒一帧，不是卡住

### 1.5 可以延后的（不阻塞开工）

| 项目 | 现状 | 建议 |
|---|---|---|
| lint 225 处 | `pkg_demo` flake8 125 + pep257 60；`ros2_demo_tutorial` flake8 28 + pep257 12 | 纯风格、零逻辑错误：126 处来自 5 个文件的 1–2 空格缩进（书里的代码块就是 1 空格），27 处行内注释前只 1 个空格，72 处中文 docstring 用「。」结尾 |
| `rclpy.shutdown()` 双重关闭 | 9 个节点在 `ros2 launch` 下 Ctrl-C 会吐 `RCLError` + exit code 1 | 全部换成 `rclpy.try_shutdown()`（一行替换）。关卡 09 会频繁 Ctrl-C，红色报错会和真正的 SLAM 报错混在一起 —— **建议开工前顺手改掉** |
| `pkg_demo` 与计划的偏差 | 关卡 03–08 在 `pkg_demo`，计划说都放 `ros2_demo_tutorial` | 现在不合并，只在计划里记一笔；合并作为关卡 09 之后的独立 commit |
| `docs/tb3_dataflow.md` | 不存在（阶段 2 欠账） | 不阻塞，但 SLAM 排障全靠它 —— 放在第 2 节 Day 1 下午 |
| `docs/checklist_tb3.md` | 不存在（9.3 欠账） | 关卡 10 前 2 h 补，直接用本文件附录 A 的实测表填 |

### 1.6 lint 的最省力修复顺序

1. 把 5 个文件改成 4 空格缩进 —— `pkg_demo/pubsub.py`、`action_client.py`、`action_demo.py`、`node_demo.py`、`ros2_demo_tutorial/hello_node.py`。这一步消掉 126/153 处 flake8
2. 这 5 个文件里每处行内 `#` 前补到两个空格 —— 再消 27 处，flake8 归零
3. docstring 结尾的「。」改成 `.`（35 处）+ `pubsub.py` 两处 docstring 后补空行 —— pep257 归零
4. 让 `colcon test` 能收集：`python3.11 -m pip install --user flake8 pydocstyle`（本机 colcon 用的 Python 里没有这两个模块，所以即使 0 违规 `colcon test` 仍是 error）

按「风格变更独立 commit」的原则，这批改动单独一个 `style:` commit，不要和逻辑修复混在一起。每做完一步跑一次，看数字下降。

---

## 2. 关卡 09 详细学习计划

**建议投入：1.5 天 ≈ 7 h**（比 DEVELOPMENT_PLAN.md 的 6 h 多 1 h，因为要补数据链文档）。

### 2.1 书对关卡 09 的原始要求（p.104–106）

> 🎯 **目标**：用 slam_toolbox 建一张环境的地图并保存。这是"从仿真走向真实环境"的关键一步。
>
> 📝 **名词卡片**：SLAM、占据栅格地图、slam_toolbox、map→odom 变换
>
> ▶️ **动手步骤**：4 个终端 —— 机器人接口 → Nav2（不含 AMCL/Map Server）→ SLAM → RViz
>
> 保存：`ros2 run nav2_map_server map_saver_cli -f ~/my_map`
>
> ✅ **过关挑战**：
> 1. 建一张你所在房间/仿真世界的完整地图，检查有没有"鬼影"（重复墙）
> 2. 改变 `resolution`，观察地图精细度与文件大小的权衡
> 3. 用 `ros2 service call /slam_toolbox/...` 探索 slam_toolbox 的服务（暂停/恢复建图）

### 2.2 书上的命令 → 本机替换表

| 书上 | 本机 | 原因 |
|---|---|---|
| `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` | `ros2 launch ros2_demo_bringup tb3_gazebo.launch.py world:=.../tb3_sandbox.sdf.xacro` | 本机无 `turtlebot3_gazebo`（Gazebo Classic 时代的包） |
| `export TURTLEBOT3_MODEL=waffle` | 不需要 | launch 默认就是 waffle |
| `ros2 launch nav2_bringup navigation_launch.py` | **纯建图不需要** | SLAM 只需传感器 + TF；Nav2 是关卡 10 的事。若真要起，本机该 launch 的 `use_sim_time` 默认 `false`，必须显式传 `True` |
| `ros2 run turtlebot3_teleop teleop_keyboard` | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | 见 1.4 坑 1 |
| `rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/...` | 不用敲，launch 已开 RViz | 重复；要自己敲就加 `use_rviz:=false` |
| `-f ~/my_map` | `-f ~/Desktop/ros2-demo/src/ros2_demo_navigation/maps/tb3_sandbox` | 存进项目，别存 home |
| `map.yaml` 示例 `origin: [0.0, 0.0, 0.0]` | 本机实测 `origin: [-0.948, -2.072, 0]` | 正常，origin 随机器人位置变化，别照抄书上的 0 |
| `ros2 topic pub --once /goal_pose` 边走边建 | 本阶段做不到 | 需要 Nav2 的 bt_navigator 在跑；纯 SLAM 阶段只能键盘遥控 |

### 2.3 Day 1 上午（3 h）：先跑通，再理解

#### Step 1 · 准备与提交（30 min）

执行第 1.3 节的 3 件事。开工前重读 `docs/troubleshooting.md` 的：

- **#1**：`ros_gz_sim create` 反复打印 "Requesting list of world names" 约 20 秒是 server 在加载世界，**不是卡死**
- **#3**：不要点 RViz 的 Startup（二次 bringup 会让 `nav2_container` 段错误）

#### Step 2 · 三个终端跑起来（30 min）

**终端 1 · 仿真 + 机器人 + 桥接 + RViz**（会弹 RViz 窗口，不会弹 Gazebo GUI）

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=/opt/homebrew/opt/ros2-jazzy/share/nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro
```

等到日志出现 `Entity creation successful`（约 5–20 秒，首次更慢）。

RViz 里这时会报 `Fixed Frame [map] does not exist` —— **正常**，SLAM 起来就消失。Map、LaserScan、TF、RobotModel 都已配好，**不需要手动加 Display**。

> 关掉 RViz 窗口 = 整个仿真一起退出（上游 by design）。练习时别手滑。

**终端 2 · SLAM**

```bash
source ~/Desktop/ros2-demo/install/setup.zsh
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

看到这两行就成了：

```
[LifecycleLaunch] Slamtoolbox node is activating.
Registering sensor: [Custom Described Lidar]
```

> `use_sim_time` 在本机 launch 里默认就是 `true`，显式写出来是为了让你记住这个参数。

**终端 3 · 遥控**（必须在真终端里敲，键盘输入需要 TTY）

```bash
source ~/Desktop/ros2-demo/install/setup.zsh
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

按键：`i` 前进、`,` 后退、`j`/`l` 左右转、`k` 停、`q`/`z` 加减速度上限。

**先把速度降到 0.15 左右再走** —— 书 p.47：「走得慢一点、转得稳一点，地图更清晰」。

#### Step 3 · 核对数据链（30 min，这是排障的地基）

**终端 4**，逐条敲，把输出记下来：

```bash
ros2 lifecycle get /slam_toolbox              # 期望 active [3]
ros2 topic hz /scan                           # 期望 ≈5 Hz
ros2 topic echo /scan --once                  # header.frame_id 应为 base_scan
ros2 topic echo /map --once                   # 看 width/height/resolution/origin
ros2 run tf2_ros tf2_echo odom base_footprint # 里程计：gz diff-drive 经桥接发
ros2 run tf2_ros tf2_echo map odom            # 定位修正：slam_toolbox 发
ros2 topic info /cmd_vel -v                   # 谁发、谁收
```

对照本机实测值（完整数据见附录 A）：

| 话题 | 本机实测 | 发布者 |
|---|---|---|
| `/clock` | ≈330 Hz | gz → bridge |
| `/scan` | 5 Hz，`base_scan`，360 点 | gz lidar → bridge |
| `/odom` | 27.8 Hz，`odom`→`base_footprint` | gz diff-drive → bridge |
| `/imu` | 200 Hz，`imu_link` | gz imu → bridge |
| `/joint_states` | 27.8 Hz | gz → bridge |
| `/map` | **0.2 Hz** | slam_toolbox |
| `map→odom` | ≈50 Hz | slam_toolbox（`transform_publish_period: 0.02`） |

> ⚠️ `tf2_echo` 和 `topic echo` 是无限运行的。在真终端里 `Ctrl-C` 停就行；**不要在脚本里用 `timeout` / `perl alarm` 包着跑** —— `ros2 run` 外壳收到 SIGTERM 不转发给子进程，会留孤儿进程。

#### Step 4 · 遥控建图（45–60 min）

在 sandbox 迷宫里慢慢走一圈：从出生点 (-2.0, -0.5) 出发 → 贴左侧墙 → 绕外圈 → 穿过中间的圆柱阵 → 回到起点附近。

你会看到 RViz 里白色（空闲 / 像素 254）、黑色（障碍 / 像素 0）、灰色（未知 / 像素 205）三色逐渐铺开。

**三个观察点（这就是过关挑战 1）**：

1. 走回头路时，同一堵墙会不会叠出两层（"鬼影" = 位姿估计漂了）
2. 快速转身时地图会不会糊掉
3. 走到没探索的地方，灰色区域是否如期出现

#### Step 5 · 保存地图（20 min）

```bash
mkdir -p ~/Desktop/ros2-demo/src/ros2_demo_navigation/maps
cd ~/Desktop/ros2-demo
ros2 run nav2_map_server map_saver_cli \
  -f ~/Desktop/ros2-demo/src/ros2_demo_navigation/maps/tb3_sandbox
cat src/ros2_demo_navigation/maps/tb3_sandbox.yaml
```

本机实测输出（注意 `origin` 不是书上写的 `[0,0,0]`，也多了一行 `mode`）：

```yaml
image: tb3_sandbox.pgm
mode: trinary
resolution: 0.050
origin: [-0.948, -2.072, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

三个必须知道的细节：

1. `.pgm` 和 `.yaml` 必须**成对放在同一目录**，`image:` 里永远是文件名（不是路径），不要单独移动或改名其中一个
2. `-f` 的相对路径是相对你**当前终端所在目录**，所以用绝对路径最稳
3. 存完**不要删** —— 关卡 10 要拿它做定位

#### Step 6 · 三个过关挑战（1 h）

| 挑战 | 本机做法 |
|---|---|
| ① 完整地图无鬼影 | 见 Step 4 的三个观察点。走成闭合回路能触发回环检测（`do_loop_closing: true`），观察地图被"缝合"的瞬间 |
| ② 改 resolution | `mapper_params_online_async.yaml` 里 `resolution: 0.05 → 0.10`，重建一次，对比图的精细度与 `.pgm` 文件大小。**不要直接改系统前缀下的文件**：复制到 `src/ros2_demo_navigation/config/` 再 `slam_params_file:=<绝对路径>` |
| ③ 探索 slam_toolbox 服务 | `ros2 service list \| grep slam_toolbox`，逐个试：`/slam_toolbox/pause_new_measurements`（暂停建图）、`/slam_toolbox/clear_changes`、`/slam_toolbox/save_map`、`/slam_toolbox/serialize_map`、`/slam_toolbox/dynamic_map` |

`/slam_toolbox/save_map` 和 `serialize_map` 的请求格式（来自本机 `.srv` 文件）：

```bash
# save_map：请求 std_msgs/String name，响应 uint8 result（0 = 成功）
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '/tmp/my_map'}}"

# serialize_map：保存位姿图（.posegraph + .data），以后可以继续建图
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/tmp/my_posegraph'}"
```

#### Step 7 · 记录与提交（30 min）

在 `docs/troubleshooting.md` 追加本次踩到的坑（沿用现有「现象→诊断→原因→解法」格式）：

- `turtlebot3_teleop` 在 Jazzy 发 TwistStamped，机器人不动
- 空世界雷达全 inf，建不出图
- `/map` 0.2 Hz 是正常的
- `headless:=true` 小写会崩 launch

然后 `git commit` 关卡 09；如果第 1.3 节 ② 还没打 tag，这时补 `v0.1-basics`。

### 2.4 Day 1 下午（2 h）：补数据链文档

按 `docs/DEVELOPMENT_PLAN.md` 第 8 节第 2 条的顺序读，产出 `docs/tb3_dataflow.md`：

```
Gazebo 传感器 → gz 话题 → parameter_bridge → ROS 话题 → slam_toolbox → /map + map→odom
                                                                ↓
                                              Nav2（关卡 10）→ /cmd_vel → 桥 → gz diff-drive → 轮子
```

四个文件、按这个顺序读：

1. `nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro` —— 传感器（`gpu_lidar` / `depth` / `imu`）和 gz 插件（diff-drive、joint-state-publisher）
2. `nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml` —— 哪些 gz 话题被桥到 ROS，方向是什么
3. `nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py` —— 桥接节点怎么起、`create` 怎么从 xacro 生成模型
4. `src/ros2_demo_bringup/launch/tb3_gazebo.launch.py` —— 你自己写的这层怎么把它们串起来

### 2.5 验收清单（过关才进关卡 10）

- [ ] 三个终端能各自独立启动，`/slam_toolbox` 是 `active`
- [ ] 遥控走得动（用 `teleop_twist_keyboard`）
- [ ] RViz 里地图实时生长，走一圈没有明显鬼影
- [ ] `maps/tb3_sandbox.pgm` + `.yaml` 已保存，`cat` 过 yaml，resolution 是 0.05
- [ ] 能不看笔记说出「谁发 `map→odom`、谁发 `odom→base_footprint`、谁发 `base_footprint→base_link`」
- [ ] `docs/tb3_dataflow.md` 写完了
- [ ] `docs/troubleshooting.md` 至少新增 3 条
- [ ] `git log` 有关卡 09 的 commit

---

## 3. 核心代码阅读路线

分三层：**L1 必读、L2 必须认识、L3 选读**。每条都配"带问题读"——没问题地读一遍等于没读。

### L0 · 先画这张图（否则代码看了也串不起来）

```
┌─ Gazebo (gz sim -s) ────────────────────────────────────────┐
│  hls_lfcd_lds (gpu_lidar) ──→ gz topic /scan                │
│  diff_drive plugin ────────→ gz topic /odom, /tf            │
│  imu sensor ───────────────→ gz topic /imu                  │
│  joint_state_publisher ────→ gz topic /joint_states         │
└───────────────────────┬─────────────────────────────────────┘
                        │ ros_gz_bridge/parameter_bridge
                        │ （读 turtlebot3_waffle_bridge.yaml）
                        ▼
   ROS 话题  /scan(5Hz)  /odom(27.8Hz)  /imu(200Hz)  /joint_states  /clock  /tf
                        │
        ┌───────────────┼─────────────────────┐
        ▼               ▼                     ▼
robot_state_publisher  slam_toolbox       （关卡 10：Nav2）
base_footprint→base_link   │ 读 /scan + TF
→base_scan（静态 TF）       ├─→ /map (0.2 Hz)
                            └─→ TF map→odom (50 Hz)
```

一句话记住：**静态 TF 由 `robot_state_publisher` 从 URDF 算，动态 TF `odom→base_footprint` 由 gz 差速插件算，`map→odom` 由 SLAM/AMCL 算。** 这三者绝不能重复发布同一条边。

### L1 · launch 层（必读，约 150 行）

| 文件 | 行 | 看什么 |
|---|---|---|
| `src/ros2_demo_bringup/launch/tb3_gazebo.launch.py` | 48–61 | 世界是 xacro，先展开成临时 SDF 再给 gz —— 为什么必须这样（gz 只吃 SDF 文件） |
| 同上 | 104–108 | `OnProcessExit` 保证世界写完才起 Gazebo，否则 gz 读到半个文件 |
| 同上 | 119–148 | 每个 `DeclareLaunchArgument` 的含义；`use_rviz` 默认 `true` |
| `src/ros2_demo_bringup/launch/gz_split.launch.py` | 59–69 | macOS 上 server 和 GUI 必须分进程 |
| `nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py` | 61–75 | `parameter_bridge` 用 `config_file` 读 yaml 配置 |
| 同上 | 77–89 | `create -string <xacro 展开>` 把机器人放进世界 |
| `slam_toolbox/launch/online_async_launch.py` | 47–60 | 节点名 `slam_toolbox`、可执行文件名 `async_slam_toolbox_node`、参数文件从哪来 |
| 同上 | 62–84 | **生命周期**：`CONFIGURE` → 等 `inactive` → `ACTIVATE`。这就是为什么 `autostart` 和 `use_lifecycle_manager` 互斥 |

**带问题读**：把 `tb3_gazebo.launch.py` 和上游 `tb3_simulation_launch.py` 并排看，回答「多出来的是什么？少了的是什么？」

你会看到它少了：`bringup_cmd`（Nav2 全部）、`gz_client`（GUI 由 `headless` 控制）。这两项正好对应"分层启动"这个设计。

> **更正**：`GZ_SIM_RESOURCE_PATH` 不算少。它由 include 的 `nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py:91-95` 设置（`models/` 和包 share 目录的父目录），而且 `spawn_tb3` 在 `tb3_gazebo.launch.py:105-108` 的 `on_exit` 列表里排在 `gz_split` 之前，所以 gz server 启动时环境变量已经生效。sandbox 里的 `model://turtlebot3_world` 能加载，靠的就是它。

### L2 · 配置层（必须认识每个键，约 40 行 yaml）

`slam_toolbox/config/mapper_params_online_async.yaml`（系统前缀下，**只读，要改就复制到自己包里**）：

| 键 | 值 | 含义 / 什么时候改 |
|---|---|---|
| `mode` | `mapping` | `mapping` 建图 / `localization` 只定位 |
| `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_footprint` | **改了就和 TB3 的 TF 树对不上**。注意是 `base_footprint` 不是 `base_link` |
| `scan_topic` | `/scan` | 雷达话题名变了才改 |
| `resolution` | 0.05 | 每格 5 cm。**过关挑战 ②** 就改这个 |
| `map_update_interval` | 5.0 s | 所以 `/map` 只有 0.2 Hz |
| `transform_publish_period` | 0.02 s | `map→odom` 50 Hz |
| `minimum_travel_distance` | 0.5 m | 走不到 0.5 m 就不处理新扫描 —— 原地小转圈不建图就是这个原因 |
| `minimum_travel_heading` | 0.5 rad | 同上，转不够 0.5 rad 不算新节点 |
| `minimum_time_interval` | 0.5 s | 最快 2 Hz 处理扫描 |
| `use_scan_matching` | true | 关掉只剩里程计推算，图会歪 |
| `do_loop_closing` | true | 回环检测 —— 走回起点时"缝合"地图，消鬼影靠它 |
| `use_map_saver` | true | 决定 `/slam_toolbox/save_map` 服务能否用 |
| `enable_interactive_mode` | true | RViz 里可以手动拖动修正（先别用，会掩盖问题） |
| `solver_plugin` | `solver_plugins::CeresSolver` | 位姿图优化后端 |

`turtlebot3_waffle_bridge.yaml` 要认识的是**方向**：

| 话题 | 方向 | 消息类型 |
|---|---|---|
| `/clock`、`joint_states`、`odom`、`tf`、`imu`、`scan` | `GZ_TO_ROS` | Clock / JointState / Odometry / TFMessage / Imu / LaserScan |
| `cmd_vel` | `ROS_TO_GZ` | Twist |

**这就是为什么遥控发 `Twist` 到 `/cmd_vel` 能让轮子转** —— 反过来，发 `TwistStamped` 就什么都不会发生（坑 1）。

`nav2_params.yaml`（`src/ros2_demo_navigation/config/`）这一阶段只需要看 3 个键，其余留到 9.5：

- `amcl.set_initial_pose` —— 你为绕开段错误加的
- `controller_server` 相关里的 `robot_radius: 0.22`
- `bt_navigator.default_nav_to_pose_bt_xml`

> 这份文件只被 `localization_launch` / `navigation_launch` / `bringup_launch` 读取，**关卡 09 的 slam_toolbox 完全不读它**。现在不用动。

### L3 · 算法层（选读，1–2 h，不着急）

想搞清"一条激光怎么变成一张图"，再去看源码。上游 2.8.5 的源码可以这样拿到：

```bash
mkdir -p /tmp/slam_src && git clone --depth 1 --branch 2.8.5 \
  https://github.com/SteveMacenski/slam_toolbox /tmp/slam_src/slam_toolbox
```

按这个顺序读：

| 顺序 | 文件 | 回答什么问题 |
|---|---|---|
| 1 | `src/slam_toolbox_async.cpp` | `async` 和 `sync` 差在哪？（异步 = 不等优化完成就继续收数据） |
| 2 | `src/slam_toolbox_common.cpp` | 激光回调里做了什么？`minimum_travel_distance` 在哪判断？`/map` 在哪发布？`map→odom` 在哪算？ |
| 3 | `src/slam_mapper.cpp` | Karto 封装层：加节点、扫描匹配 |
| 4 | `lib/karto_sdk/src/Mapper.cpp` | 位姿图、回环检测的原始实现（文件很大，只看 `Mapper::Process`） |
| 5 | `src/map_saver.cpp` | `save_map` 服务怎么落盘 |

**别陷进去**：这一层是"知道门在哪"，不是"必须走进去"。阶段 3 的目标是会用会调，阶段 4 写插件时才需要真读懂。

### L4 · 用你已写的代码做对照（最快的理解方式）

你关卡 06 写的两个文件，正好是这次 SLAM 的显微镜。

**`src/pkg_demo/pkg_demo/tf_broadcaster.py`（21–47 行）** —— 你手写过 `odom→base_link` 和 `base_link→laser_frame`。现在问自己三个问题：

1. 仿真里 `odom→base_footprint` 是 gz 差速插件经桥接发的，你这个节点的 `odom→base_link` **能不能和 slam_toolbox 同时开？**（提示：`odom` 这个父节点会挂上两条子链，TF 树就分叉了）
2. SLAM 要的 `base_frame` 是 `base_footprint`、雷达 frame 是 `base_scan`，你的 `laser_frame` 对得上吗？
3. 静态 TF 和动态 TF 该用哪个 broadcaster？你两个都用了，各是什么理由？

**`src/pkg_demo/pkg_demo/tf_listener.py`（7–25 行）** —— `lookup_transform(target, source, Time())` 里的 `Time()` 零值表示"取最新"。现在问：

1. `tf2_echo odom base_footprint`（27.8 Hz）和 `tf2_echo map odom`（50 Hz）频率不同，为什么？
2. 停掉 bridge 后，哪一个先报 `extrapolation` 错误？报错长什么样？**记住这个报错** —— 它是你以后 90% 的排障入口。

**`src/pkg_demo/pkg_demo/action_client.py`** —— 现在不用改，但记住三条坑，关卡 10–11 写 `NavigateToPose` 客户端时会被原样复制：

- 第 30 行目标被拒用了 `.info`，你自己的规则要求 `warn` / `error`
- 第 41–43 行从不检查 `response.status`，ABORTED 也被当成"最终结果"打印
- 第 26–28 行 `goal_handle is None` 分支在新版 rclpy 里走不到（拒绝走第 29 行）

---

## 4. 与关卡 10 的衔接

| 下一步 | 时间 | 关键差异 |
|---|---|---|
| 9.3 · Ch 10 接入清单 | 关卡 10 前 2 h | 产出 `docs/checklist_tb3.md`，直接用本文件附录 A 的实测表填 |
| 关卡 10 · AMCL 自主导航 | 关卡 09 后 2 天 | 书 p.106–109。`bringup_launch.py map:=<你的yaml> use_sim_time:=True params_file:=<你的副本>`；本机**不要点 RViz 的 Startup**（会段错误），你自己的 `nav2_params.yaml` 已开 `amcl.set_initial_pose` |

两者的本质区别（书 p.47，第 11.4 节）：

| 模式 | 谁发 `map→odom` | 地图 |
|---|---|---|
| SLAM（关卡 09） | slam_toolbox | 实时更新 |
| AMCL（关卡 10） | AMCL | 固定不变，AMCL 只调整这个变换来对齐 |

**两者绝不能同时发 `map→odom`** —— 切换时确保另一个节点停了。TF 树里出现两条 `map→odom` 时，机器人位置会乱跳。

---

## 附录 A · 实测数据

2026-12-07，headless 模式（`headless:=true use_rviz:=false`）实测。

### A.1 频率

| 话题 | 频率 | 说明 |
|---|---|---|
| `/clock` | ≈330 Hz | RTF ≈ 1.0 |
| `/scan` | 5.0 Hz | 360 点，`angle_increment` 0.0175 rad，`range_max` 20 m |
| `/odom` | 27.8 Hz | `frame_id: odom`，`child_frame_id: base_footprint` |
| `/imu` | 200 Hz | `frame_id: imu_link` |
| `/joint_states` | 27.8 Hz | `wheel_left_joint`、`wheel_right_joint` |
| `/tf` | 41.7 Hz（SLAM 起来后 91.7 Hz） | SLAM 额外补上 `map→odom` |
| `/map` | 0.2 Hz | `map_update_interval: 5.0` |

### A.2 TF 树（SLAM 运行中）

```
map ──(slam_toolbox, 50 Hz)──→ odom
                                 └──(gz diff-drive 经桥接, 27.8 Hz)──→ base_footprint
                                                                       └──(robot_state_publisher, 静态)──→ base_link
                                                                                                            ├──→ base_scan  (x = -0.064)
                                                                                                            ├──→ wheel_left_link
                                                                                                            ├──→ wheel_right_link
                                                                                                            └──→ imu_link
```

### A.3 建图结果

| 场景 | 雷达有效点 | 地图 |
|---|---|---|
| `tb3_empty_world`（空世界） | 0 / 360（全 `inf`） | 1×1 格，全未知 |
| `tb3_sandbox`（走约 2.4 m + 转 0.6 rad/s） | 360 / 360，最近 0.22 m | 113×104 格 @ 0.05 m（free 4280 / occupied 337 / unknown 7135） |

### A.4 保存地图的三个入口

| 方式 | 命令 | 产物 |
|---|---|---|
| `map_saver_cli` | `ros2 run nav2_map_server map_saver_cli -f <路径>` | `.pgm` + `.yaml` |
| slam_toolbox 服务 | `ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '<路径>'}}"` | `.pgm` + `.yaml`（`result=0` 表示成功） |
| 位姿图序列化 | `ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '<路径>'}"` | `.posegraph`（约 18 MB）+ `.data`（约 60 KB） |

### A.5 日志里可以忽略的告警

- `Failed to load entry point 'security': No module named 'nodl'` —— launch_ros 的可选安全入口，与本任务无关
- `XML Element[gz_frame_id] ... not defined in SDF. Copying[gz_frame_id] as children of [sensor]` —— gz 的 SDF 扩展，无害
- `Insecure world writable dir /opt/homebrew in PATH` —— 系统 ruby 的 PATH 警告，忽略

---

## 附录 B · 本次检查的覆盖与局限

### B.1 覆盖范围

| 类别 | 内容 |
|---|---|
| 构建 | `colcon build --symlink-install`（4 包） |
| 测试 | `colcon test` + 补 lint 工具后逐包 `pytest` |
| 运行（headless） | 分层启动 × 2 个世界、slam_toolbox、遥控、三种存图、一键 SLAM |
| 静态审查 | 阶段 1–2 的 4 个包（文件存在性 / 实质实现 / 入口接线 / install 结果 / URDF 校验）、launch 接口对照、导航包与 params diff、文档与 git 卫生 |
| 教材 | PDF 第 8–11 章、关卡 09 与关卡 10 原文，逐条对照本机 |
| 工具链 | launch 参数（`--show-args`）、两个遥控工具源码、RViz 配置、`map_saver_cli` 用法、slam_toolbox 服务定义 |

### B.2 未覆盖的部分（如实说明）

- **GUI 模式没跑**：所有运行验证都是 `headless:=true use_rviz:=false`，为了不把窗口弹到你的屏幕上。RViz 里的画面、Gazebo GUI 的鼠标操作、键盘遥控的真实手感，需要你自己在真终端里验证。
- **关卡 01–08 各节点的运行时行为没跑**：只做了静态阅读 + `~/.ros/log` 的历史证据（`multi.launch.py` 有 10 次、`display.launch.py` 有 6 次成功运行记录；service / action / tf / turtle 五类节点没有运行记录可查）。
- **lint 清零后 `colcon test` 是否变绿没验证**：只确认了「缺 flake8 / pydocstyle」和「加上工具后剩 225 处违规」两个事实。
- **`demo_world` 草稿只过了语法校验**（xacro 展开 + `gz sdf -k/-p`），没在 Gazebo 里加载过、没建过图。
- **书的部分内容按页面文本读取**，PDF 里的截图（RViz 按钮位置等）没有逐一核对图像。

### B.3 相关文档

- `docs/DEVELOPMENT_PLAN.md` —— 总计划（阶段 3 = 第 9 节）
- `docs/troubleshooting.md` —— 踩坑记录（本阶段要补 #5–#7）
- `docs/tb3_dataflow.md` —— 待产出（第 2.4 节）
