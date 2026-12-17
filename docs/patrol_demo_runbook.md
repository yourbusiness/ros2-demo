# 关卡 11 · 巡检功能演示 Runbook（周报版）

> 用途：周报现场演示“多点巡检”，从启动、监控、看界面到讲代码，按本文顺序执行即可。
> 环境：macOS / Apple M1 Pro、ROS 2 Jazzy（Homebrew）、Gazebo Harmonic、RMW = `rmw_cyclonedds_cpp`。
> 核对日期：2026-12-09。已核对：两个可执行入口存在、厂房地图已安装且与源码一致、`pytest` 15 passed。
> 完整 GUI 流程未在本轮预演，建议演示前 10 分钟按第 2 节跑一遍。
> **注意**：本文部分数字（245×206、4 个 sandbox 航点、旧航点表、“再等 10 秒”）已被 `docs/patrol_developer_guide.md` 更新，操作以那篇为准。

---

## 目录

0. [演示前检查](#0-演示前检查)
1. [巡检流程一页图](#1-巡检流程一页图)
2. [演示步骤](#2-演示步骤)
3. [命令行看数据手册](#3-命令行看数据手册)
4. [仿真界面看什么](#4-仿真界面看什么)
5. [核心代码查看路线](#5-核心代码查看路线)
6. [可选加分演示：失败重试与跳过](#6-可选加分演示失败重试与跳过)
7. [现场兜底排障](#7-现场兜底排障)
8. [建议讲解词](#8-建议讲解词)
9. [一页纸速查](#9-一页纸速查)

---

## 0. 演示前检查

### 0.1 确认没有残留进程

```bash
cd ~/Desktop/ros2-demo
ps aux | grep -E 'gz sim|slam_toolbox|nav2|rviz2|patrol_client' | grep -v grep
```

有残留就 `Ctrl-C`，或：

```bash
pkill -f ros2_demo_patrol.patrol_client
```

### 0.2 确认演示产物都在

```bash
ls install/ros2_demo_navigation/share/ros2_demo_navigation/maps/factory_12x10.*
ls install/ros2_demo_bringup/share/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro
ls install/ros2_demo_patrol/share/ros2_demo_patrol/config/factory_points.yaml
ros2 pkg executables ros2_demo_patrol
```

期望能看到：

```text
ros2_demo_patrol patrol_client
ros2_demo_patrol patrol_through_poses
```

### 0.3 每个终端先 source

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
```

如果现场还有别的仿真在跑，所有终端统一设置隔离域：

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_patrol_demo
```

### 0.4 三个最容易翻车的点

| 坑 | 后果 | 规避 |
|---|---|---|
| 不传 `waypoints_file` | 默认走 `patrol_points.yaml` 的 4 个 sandbox 航点，不是厂房 | 演示命令显式指向 `factory_points.yaml` |
| Nav2 刚 active 就启动巡检 | 前几个目标被拒绝 | 看到 `Managed nodes are active` 后再等 10 秒 |
| `/patrol/event` 开晚了 | 事件是 VOLATILE，跑完再看是空的 | 先开 T2 的 echo，再跑 T3 |

---

## 1. 巡检流程一页图

### 1.1 三层结构

```text
配置层   factory_points.yaml        7 个航点（纯数据，不改代码就能换路线）
   │
   ▼
业务层   patrol_logic.py            读 YAML、校验、状态机（成功/重试/跳过）
   │
   ▼
通信层   patrol_client.py           NavigateToPose ActionClient
   │                                  到点发布 /patrol/event = photo:<name>
   ▼
导航层   Nav2（bt_navigator → planner_server → controller_server → /cmd_vel）
   │
   ▼
仿真层   Gazebo 差速插件 → 机器人移动
```

### 1.2 状态机

```text
取当前航点 → 发 NavigateToPose → 等结果
                                   │
                    ┌──────────────┴──────────────┐
                 成功                            失败
                    │                              │
             发 photo:<name>               attempts += 1
             idx += 1                            │
                    │                  attempts <= max_retries ?
                    │                    是 │          否 │
                    │                       ▼             ▼
                    │                   重试同一点      跳过该点
                    │                                   idx += 1
                    └──────────────┬────────────────────┘
                                   ▼
                          还有下一个点？有→继续；没有→完成
```

一句话：**成功就下一点；失败重试 1 次，再失败就跳过，整条巡检不中断。**

### 1.3 本次演示的 7 个航点

| 顺序 | 名称 | 坐标 (x, y) | yaw | 场景 |
|---|---|---|---|---|
| 1 | `entrance` | (2.5, 0.5) | 0.00 | 南侧主通道入口 |
| 2 | `west_aisle` | (0.1, 4.0) | 1.57 | 西侧通道 |
| 3 | `north_aisle` | (5.5, 7.5) | 3.14 | 北侧主通道 |
| 4 | `east_aisle` | (10.0, 4.0) | -1.57 | 东侧窄通道 |
| 5 | `central_cross` | (5.5, 4.0) | 0.00 | 中央纵向通道 |
| 6 | `loading_dock` | (5.5, 0.5) | 3.14 | 南侧主通道中央 |
| 7 | `home` | (0.0, 0.0) | 3.14 | 回到出生点 |

路线是“外圈一圈 + 中央通道 + 回起点”。`vx_max: 0.5 m/s`，7 个点大约 2–4 分钟。

### 1.4 为什么巡检用 NavigateToPose

| | `NavigateToPose`（巡检主角） | `NavigateThroughPoses`（对比） |
|---|---|---|
| 一次发几个点 | 1 个 | 一整串 |
| 点之间能否插业务 | 能：拍照、记录、判断、跳过 | 不能 |
| 单点失败怎么办 | 重试/跳过，继续后面 | 整串失败 |
| 适合巡检吗 | 适合 | 只适合纯赶路 |

---

## 2. 演示步骤

### 终端布局

| 终端 | 用途 |
|---|---|
| T1 | 一键启动 Gazebo + Nav2 + RViz |
| T2 | 事件监听（必须先开） |
| T3 | 巡检客户端 |
| T4 | 命令行数据监控 / 录 bag |

### Step 1 · T1 启动仿真和导航

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 launch ros2_demo_bringup tb3_nav2.launch.py
```

不传参数时默认就是：

- 世界：`factory_12x10.sdf.xacro`
- 地图：`maps/factory_12x10.yaml`
- AMCL 初始位姿：`(0, 0, 0)`
- Gazebo GUI：开
- RViz：开

等待日志出现：

```text
Managed nodes are active
```

再等 10 秒，然后介绍界面：

- Gazebo：机器人出生在 `(0,0)`、朝 `+x`；周围 4 面墙、6 条货架、6 个圆柱。
- RViz：`Fixed Frame = map`，能看到地图、机器人、激光、代价地图、全局路径、粒子云。

> 本机铁律：不要点 RViz 里的 Startup，`autostart:=true` 已经负责激活所有生命周期节点。
> 结束演示用终端 `Ctrl-C`，不要直接关 RViz 窗口，否则整个 launch 会一起退出。

### Step 2 · T4 先做一次底座健康快照

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

bash tools/health_snapshot.sh
```

演示时重点念三行：

- 12 个 Nav2 生命周期节点全部 `active [3]`
- `/scan` 约 5 Hz、`/odom` 约 27.8 Hz
- `/cmd_vel` 存在且类型是 `geometry_msgs/msg/Twist`

### Step 3 · T2 先开事件监听

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 topic echo /patrol/event std_msgs/msg/String
```

这一步必须在巡检前做。事件话题是 VOLATILE，跑完再开看不到历史消息。

### Step 4 · T3 启动巡检

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

注意：代码里的默认航点文件是 `patrol_points.yaml`（sandbox 的 4 个点），
所以这里必须显式传 `factory_points.yaml`。

期望 T3 日志：

```text
[INFO] 已加载 7 个航点: entrance, west_aisle, north_aisle, east_aisle,
       central_cross, loading_dock, home
[INFO] 前往航点 entrance (2.50, 0.50, yaw=0.00)
[INFO] 剩余 2.0 m
[INFO] 到达航点 entrance，拍照
...
[INFO] 巡检完成：所有航点已处理
```

期望 T2 收到 7 条：

```text
data: photo:entrance
data: photo:west_aisle
data: photo:north_aisle
data: photo:east_aisle
data: photo:central_cross
data: photo:loading_dock
data: photo:home
```

> 巡检完成后 `patrol_client` 不会自动退出，这是故意的，方便继续查话题。
> 结束用 `Ctrl-C`；如果 `ros2 node list` 还能看到它，用
> `pkill -f ros2_demo_patrol.patrol_client`。

### Step 5 · 运行中同步讲数据（T4）

推荐只挑 3 条，避免终端太乱：

```bash
# 机器人在地图里的实时位姿（最直观）
ros2 run tf2_ros tf2_echo map base_footprint

# 每个导航目标的剩余距离反馈
ros2 topic echo /navigate_to_pose/_action/feedback

# 规划出的全局路径
ros2 topic echo /plan --once
```

### Step 6 · 收尾证据

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

实测输出：

```text
15 passed in 0.04s
```

---

## 3. 命令行看数据手册

### 3.1 通用数据

| 看什么 | 命令 | 期望 | 说明 |
|---|---|---|---|
| 动作服务器 | `ros2 action list -t \| grep navigate` | `NavigateToPose` + `NavigateThroughPoses` | 巡检依赖的动作接口 |
| 生命周期 | `ros2 lifecycle get /amcl`（其余 11 个同理） | `active [3]` | 任何一个不 active 都会导致目标被拒 |
| 地图 | `ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable` | 245×206，`resolution 0.05` | QoS 两个参数都要加 |
| AMCL 位姿 | `ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable` | 有位置和协方差 | 机器人不动时可能没有新消息（`update_min_d=0.25` 门控） |
| 粒子云 | `ros2 topic hz /particle_cloud` | 有更新 | Jazzy 实际话题是 `/particle_cloud`；`factory_09_11_full_flow_plan.md` 里的 `/particlecloud` 是笔误 |
| TF 链 | `ros2 run tf2_ros tf2_echo map base_footprint` | 持续输出 | 同时验证 `map→odom→base_footprint` |
| 巡检事件 | `ros2 topic echo /patrol/event std_msgs/msg/String` | 7 条 `photo:*` | 必须巡检前开 |
| 导航反馈 | `ros2 topic echo /navigate_to_pose/_action/feedback` | `distance_remaining` 逐渐减小 | 比日志更细 |
| 全局路径 | `ros2 topic echo /plan --once` | `nav_msgs/Path` 有 poses | 每发一个目标更新一次 |
| 控制输出 | `ros2 topic hz /cmd_vel` | 约 20 Hz | 没数据机器人就不会动 |
| 控制链 | `ros2 topic hz /cmd_vel_nav`、`/cmd_vel_smoothed` | 约 20 Hz | 定位是哪一段断了 |
| 消息类型 | `ros2 topic info /cmd_vel -v` | `geometry_msgs/msg/Twist` | 不能是 `TwistStamped` |
| 仿真时钟 | `ros2 topic hz /clock` | 约 330 Hz（RTF≈1） | 卡住时先看它 |

### 3.2 录一段可回放的证据（可选）

巡检前在 T4 执行：

```bash
cd ~/Desktop/ros2-demo
ros2 bag record -o bags/11_factory_patrol \
  /clock /scan /odom /tf /tf_static /map /amcl_pose \
  /cmd_vel /patrol/event
```

结束后：

```bash
ros2 bag info bags/11_factory_patrol
```

回放前必须先停掉 Gazebo/Nav2，否则两个 `/clock` 会打架。

### 3.3 QoS 速记

| 话题 | 正确写法 |
|---|---|
| `/map`、`/amcl_pose` | `--qos-durability transient_local --qos-reliability reliable` |
| `/scan`、`/particle_cloud` | 默认即可（best-effort） |
| `/patrol/event`、`/tf` | 默认即可 |

---

## 4. 仿真界面看什么

### 4.1 Gazebo GUI

| 看点 | 演示话术 |
|---|---|
| 机器人从 `(0,0)` 出发 | 出生点就是地图原点，AMCL 初始位姿直接用 `(0,0,0)` |
| 机器人绕货架走 | 7 个点不是直线往返，而是外圈一圈 + 中央通道 |
| 障碍物（货架/圆柱） | 这些是 static 碰撞体，激光靠它们成像 |
| 底部 RTF / 仿真时间 | RTF 接近 1，说明仿真没有卡住 |

### 4.2 RViz 默认视图

配置文件由 launch 指定为 `nav2_bringup/rviz/nav2_default_view.rviz`。

| Display | 话题 | 讲解点 |
|---|---|---|
| Map | `/map` | 厂房栅格图，白=空闲、黑=障碍、灰=未知 |
| LaserScan | `/scan` | 机器人周围实时激光点 |
| RobotModel / TF | `/robot_description`、`/tf` | 机器人模型和坐标树 |
| AMCL Particle Swarm | `/particle_cloud` | 定位粒子，越收敛越集中 |
| Global Costmap | `/global_costmap/costmap` | 全局膨胀后的代价 |
| Local Costmap | `/local_costmap/costmap` | 局部避障窗口 |
| Path | `/plan` | 全局路径，演示重点：看它绕过货架而不是穿墙 |
| Local Plan | `/local_plan` | 控制器实际跟踪的局部路径 |
| Navigation2 面板 | — | 显示导航状态；不要点 Startup |

演示时最值得指的两个画面：

1. 发 `entrance` 时，`/plan` 从起点画到南通道；
2. 发 `east_aisle` 时，全局路径绕过东侧货架 B，而不是直线穿过去。

> `/patrol/event` 是 `std_msgs/String`，RViz 默认视图没有对应 Display。
> 事件用 T2 终端展示即可，不必为它改 RViz。

---

## 5. 核心代码查看路线

### 5.1 文件分工

```text
src/ros2_demo_patrol/
├── config/factory_points.yaml        ← 路线单（演示先打开这个）
├── ros2_demo_patrol/
│   ├── patrol_logic.py               ← 纯逻辑：读 YAML、四元数、状态机
│   ├── pose_utils.py                 ← 航点 → PoseStamped
│   ├── patrol_client.py              ← 主角：逐点导航 + 重试/跳过 + 拍照事件
│   └── patrol_through_poses.py       ← 配角：一次发所有点（对比用）
└── test/test_patrol_logic.py         ← 15 个纯逻辑单元测试
```

设计原则一句话：业务规则和 ROS 通信分开，所以状态机能脱离 Nav2 单测。

### 5.2 建议投影讲解的 4 段代码

#### ① 路线是数据，不是代码

`src/ros2_demo_patrol/config/factory_points.yaml:13-49`

```yaml
frame_id: map
waypoints:
  - name: entrance
    x: 2.5
    y: 0.5
    yaw: 0.0
```

讲解点：加航点、改坐标只动 YAML，不动 Python；`frame_id` 必须是 AMCL 的 `map`。

#### ② 配置校验：坏数据不会带进导航

`src/ros2_demo_patrol/ros2_demo_patrol/patrol_logic.py:72-101`

演示时指出：

- 文件不存在、YAML 解析失败、顶层不是映射、`waypoints` 为空、名字重复、坐标不是数字，全部抛 `WaypointConfigError`；
- `_require_finite_number()` 特意排除了 `bool`，因为 Python 里 `True` 是 `int` 的子类。

#### ③ 状态机：成功/重试/跳过/完成

`src/ros2_demo_patrol/ros2_demo_patrol/patrol_logic.py:104-161`

关键 6 行：

```python
if succeeded:
    self._advance()
    return self.DONE if self.current is None else self.NEXT

self._attempts += 1
if self._attempts <= self._max_retries:
    return self.RETRY
```

讲解点：失败先加 `attempts` 再判断；`_advance()` 会把 `attempts` 清零，
所以“每个点各有 1 次重试机会”。

#### ④ ActionClient 回调链

`src/ros2_demo_patrol/ros2_demo_patrol/patrol_client.py:65-178`

```text
start()
  ├─ load_patrol_config()               读 YAML
  ├─ wait_for_server(30s)               等 Nav2
  └─ _send_current_goal()
        ├─ send_goal_async()            立即返回，不阻塞
        ├─ _on_feedback()               每帧：distance_remaining
        └─ _on_goal_response()
              └─ get_result_async()
                    └─ _on_result()
                          └─ _handle_result()
                                ├─ 成功 → _announce_arrival() → 下一点
                                ├─ 失败 → 重试 / 跳过
                                └─ 没有点 → 巡检完成
```

重点指出三处：

1. `patrol_client.py:148-151`：`STATUS_SUCCEEDED`（值 4）才拍照；
2. `patrol_client.py:157-161`：`_announce_arrival()` 发布
   `String(data=f'photo:{waypoint.name}')`。如果换真相机，改这一行；
3. `patrol_client.py:163-178`：先保存 `waypoint = self._state_machine.current`，
   再调用 `on_result()`，因为调用之后 `current` 已经指向下一个点。

### 5.3 配套的系统接线（被问到再展开）

| 内容 | 位置 |
|---|---|
| 航点 → `PoseStamped` | `src/ros2_demo_patrol/ros2_demo_patrol/pose_utils.py:8-22` |
| 两个可执行入口 | `src/ros2_demo_patrol/setup.py:24-30` |
| 一键启动默认世界/地图/初始位姿 | `src/ros2_demo_bringup/launch/tb3_nav2.launch.py:71-110` |
| AMCL 初始位姿覆盖 | `src/ros2_demo_bringup/launch/tb3_navigation.launch.py:51-73` |
| 目标容差 / 最大速度 | `src/ros2_demo_navigation/config/nav2_params.yaml:104-122`：`xy_goal_tolerance 0.25`、`vx_max 0.5` |

---

## 6. 可选加分演示：失败重试与跳过

如果时间够，用 3 个点的迷你路线，约 1 分钟，比跑完整 7 个点更可控。

```bash
cat > /tmp/demo_fail.yaml <<'EOF'
frame_id: map
waypoints:
  - name: entrance
    x: 2.5
    y: 0.5
    yaw: 0.0
  - name: unreachable
    x: 100.0
    y: 100.0
    yaw: 0.0
  - name: west_aisle
    x: 0.1
    y: 4.0
    yaw: 1.57
EOF
```

巡检前记得 T2 重新开 `/patrol/event`，然后：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/demo_fail.yaml
```

期望：

```text
[INFO] 前往航点 unreachable (100.00, 100.00, yaw=0.00)
[WARN] 导航失败（status=6）
[WARN] 航点 unreachable 第 1 次重试
[INFO] 前往航点 unreachable (100.00, 100.00, yaw=0.00)
[WARN] 导航失败（status=6）
[WARN] 跳过航点 unreachable: 导航失败（status=6）
[INFO] 前往航点 west_aisle ...
[INFO] 到达航点 west_aisle，拍照
[INFO] 巡检完成：所有航点已处理
```

讲解点：`status=6` 是 `STATUS_ABORTED`，规划器找不到路；
一个坏点不会中断整条巡检。

---

## 7. 现场兜底排障

| 现象 | 最可能原因 | 处理 |
|---|---|---|
| 巡检一直“等待 `/navigate_to_pose` 超时” | Nav2 没起 / 命名空间不对 | `ros2 action list -t \| grep navigate`；确认没有 namespace |
| Nav2 刚 active，目标全被拒绝 | `bt_navigator` 还没完全就绪 | 等 10 秒再跑巡检 |
| 目标被接受但机器人不动 | `/cmd_vel` 没数据 / 被 collision_monitor 拦 | `ros2 topic echo /cmd_vel`；离障碍远一点 |
| 每个点都瞬间失败 | 航点在地图外/障碍里，或 AMCL 没定位 | 查 `/amcl_pose`、`/map`、`ros2 lifecycle get /amcl` |
| `/patrol/event` 没消息 | 开晚了（VOLATILE） | 重跑巡检，T2 先开 echo |
| `ros2 node list` 为空 | daemon 的 RMW 不一致 | `ros2 daemon stop && ros2 daemon start` |
| `Ctrl-C` 后节点还在 | `ros2 run` 外壳不转发 SIGINT | `pkill -f ros2_demo_patrol.patrol_client` |
| RViz 报 `Fixed Frame [map] does not exist` | `map→odom` 还没发 | 等 AMCL active；查 `ros2 run tf2_ros tf2_echo map odom` |
| 关 RViz 后整个 launch 退出 | 该 launch 把 RViz 当子进程 | 用终端 `Ctrl-C` 结束 |
| 东侧 1.9 m 窄通道规划失败 | `inflation_radius 0.70` 偏大 | 自测已通过；真失败再把膨胀降到 0.45 |

---

## 8. 建议讲解词

### 30 秒版

> 巡检不是让机器人“自己会走”，而是让程序替人下命令。
> `patrol_client` 按 `factory_points.yaml` 里的 7 个航点，逐个调用 Nav2 的
> `NavigateToPose`；每到一个点发布一条 `photo:<航点名>` 事件。
> 如果某个点规划失败，默认重试 1 次，仍失败就跳过，后面的点继续走。
> 配置、业务状态机、ROS 通信三层是分开的，所以换路线不用改代码。

### 2 分钟版（按演示顺序）

1. 启动：一键起 Gazebo + Nav2，12 个生命周期节点全部 active，地图是厂房 245×206。
2. 定位：AMCL 用 `(0,0,0)` 初始化，RViz 里能看到粒子云和 `map→odom`。
3. 巡检：T3 启动客户端，T2 实时打印 7 条拍照事件；Gazebo 里看机器人绕货架，
   RViz 里看全局路径绕障。
4. 容错：失败注入演示“重试 1 次 → 跳过 → 继续”。
5. 代码：路线是 YAML 数据；`patrol_logic.py` 是状态机；
   `patrol_client.py` 是 ActionClient 回调链；拍照事件就是
   `_announce_arrival()` 里的一行 `publish`。
6. 验证：15 个单元测试通过，事件数、航点数可以逐条对上。

---

## 9. 一页纸速查

所有终端先执行：

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
```

### T1 · 启动

```bash
ros2 launch ros2_demo_bringup tb3_nav2.launch.py
# 等 "Managed nodes are active"，再等 10 秒
```

### T2 · 先开事件（必须）

```bash
ros2 topic echo /patrol/event std_msgs/msg/String
```

### T3 · 巡检

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

### T4 · 监控

```bash
# 底座快照
bash tools/health_snapshot.sh

# 关键数据
ros2 lifecycle get /amcl
ros2 action list -t | grep navigate
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /navigate_to_pose/_action/feedback
ros2 topic echo /plan --once
ros2 topic hz /cmd_vel
ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable
```

### 收尾

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
# 15 passed
```

### 预期关键值

```text
地图           245 x 206 @ 0.05 m，origin [-1.053, -1.131, 0]
生命周期       12 个 Nav2 节点全部 active [3]
巡检事件       7 条 photo:<name>
动作结果       正常 status=4（SUCCEEDED），坏点 status=6（ABORTED）
/cmd_vel       约 20 Hz，geometry_msgs/msg/Twist
```
