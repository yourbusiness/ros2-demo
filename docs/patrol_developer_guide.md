# 巡检流程开发者手册（关卡 11 / Q10）

> **读者**：要用 Nav2 做多点巡检、排障、对接实机的开发者。
> **本文怎么读**：第一遍只看 **第 0 节** 和 **第 4 节的加粗判定**；要排障看第 6、7 节；要改代码看第 5 节。
> **验证边界**：完整 GUI 巡检流程未在本轮重跑；Q10 中标注“本机实测”的耗时、状态码沿用原记录。仓库当前只有候选地图 `maps/candidates/20261210_203344/`，**正式图尚未转正**，启动命令给出候选路径写法。
> **与 runbook 的差异**：`docs/patrol_demo_runbook.md` 里的 245×206、4 个 sandbox 航点、旧航点表和“再等 10 秒”等数字已过时，操作以本文为准。

---

## 0. 一页纸看懂巡检

### 0.1 一句话

**写一个程序，按 YAML 里的航点顺序逐个叫 Nav2 把机器人送过去；每到一个点发一条“拍照”事件；坏点重试一次后跳过，不拖垮整条路线。**

### 0.2 三条路线，先分清主次

```text
主线（必做）      正常巡检 7 点 → 7 条 photo:* → 验收
                         │
分支（必做）      失败注入：坏点重试 1 次 → 跳过 → 其余继续 → 验收
                         │
对比（可选）      NavigateThroughPoses：整串一次发，只看终点
```

**主流程只关心前两条。** 第三条是理解“为什么巡检必须逐点”的对比实验，不参与业务验收。

### 0.3 终端布局

| 终端 | 职责 | 说明 |
|---|---|---|
| T1 | `tb3_nav2.launch.py`：Gazebo + Nav2 | 必须 |
| T2 | `/patrol/event` 监听；健康检查也在这里做 | 必须，且必须在巡检前开 |
| T3 | 运行 `patrol_client` / `patrol_through_poses` | 必须，每轮完成后 Ctrl-C |
| T4 | 录 bag、跑监控命令 | 建议 |

> **每个终端**先 `source /opt/homebrew/opt/ros2-jazzy/setup.zsh` 和 `source install/setup.zsh`，并 `export ROS_DOMAIN_ID=73`（所有终端必须一致）；`GZ_PARTITION` 只需要给 T1。

### 0.4 四条硬约定

| 约定 | 为什么 | 违反后的症状 |
|---|---|---|
| 发巡检前先做健康检查 | Nav2 有 12 个生命周期节点；健康检查要求全 active，实际拒目标主要看 navigator/planner/controller | 目标被拒、空等、AMCL 没定位 |
| `/patrol/event` 必须在巡检前开监听 | 话题是 VOLATILE（像直播，错过不重播） | 跑完再看是空的 |
| 正常/失败场景**分别监听、分别录包、分别验收** | 事件会累计成 14 条，无法用 7 条判据 | 误判成功/失败 |
| 客户端看到“完成”后要 Ctrl-C | 完成后仍在 `rclpy.spin()` | 终端不返回，下一轮被旧节点干扰 |

### 0.5 三个最容易翻车的点

1. **不传 `waypoints_file`** → 代码默认走 `patrol_points.yaml` 的 sandbox 5 个点，不是厂房 7 个点。
2. **监听开晚了** → `/patrol/event` 是 VOLATILE，前面的事件永久丢失。
3. **ThroughPoses 用原始顺序** → 终点是 `home`，机器人正好停在那里，目标一接受就“成功”，一个点都不走。

### 0.6 主次一览

| 步骤 | 定位 | 一句话 |
|---|---|---|
| 0 前置检查 | 【必做】 | 地图在、没有残留进程 |
| 1 启动 | 【必做】 | 两次 `Managed nodes are active` |
| 2 健康检查 | **【必做·最关键】** | 12 节点、2 action、地图、定位、TF |
| 3 开监听 / 录包 | 监听【必做】/ bag【可选】 | 先开监听，再跑客户端 |
| 4 正常巡检 | 【必做】 | 7 点到点，7 条事件 |
| 5 验收正常场景 | 【必做】 | 事件 7 条、bag Count=7 |
| 6 失败注入 | 【必做·验收项】 | 坏点重试 1 次 → 跳过 |
| 7 ThroughPoses | 【可选·对比】 | 先改顺序，看 `status=4` |
| 8 单元测试 | 【必做】 | `15 passed` |
| 9 收尾 | 【必做】 | 所有客户端退出、无残留 |
| §5 代码、§6/§7 排障 | 【选读】 | 第一遍可以跳过 |

### 0.7 验收数字一张表

| 场景 | T2 事件 | T3 日志 / 结果 | bag 里 `/patrol/event` |
|---|---|---|---|
| 正常巡检 | 7 条 `photo:<name>`，顺序同 YAML | 7 次“到达航点 …，拍照”（成功时日志不打印 status；`status=4` 需从 action result/bag 看） | `Count=7` |
| 失败注入 | 7 条有效点事件，**无** `photo:unreachable` | 坏点 `status=6` 两次 → 跳过 → 继续 | `Count=7` |
| ThroughPoses | 不监听（没有业务事件） | `status=4`；剩余从 6 递减到 1 | 不录 |

> 两个 bag 各自 7 条是**故意的**；两轮混录会变成 14 条，不能再用单场景判据。

---

## 1. 系统全景

### 1.1 谁在跑

```text
tb3_nav2.launch.py
├── tb3_gazebo.launch.py     Gazebo + TB3 + 桥接 + robot_state_publisher
└── tb3_navigation.launch.py map_server + AMCL + Nav2 10 个 server
                                   │
        /map (latched) ────────────┤
        /scan ─────────────────────┤ AMCL 订阅 /scan，发 map→odom、/amcl_pose
        /tf ───────────────────────┤
                                   ▼
        patrol_client ── action /navigate_to_pose ──> bt_navigator
                                   │                    │
                                   │                    ├─ planner_server → /plan
                                   │                    ├─ controller_server → /cmd_vel
                                   │                    └─ behavior/smoother/collision_monitor
                                   ▼
                        /patrol/event  photo:<name>
```

### 1.2 三种通信方式，用大白话说

| 方式 | 大白话 | 巡检里用在哪 |
|---|---|---|
| topic | 广播电台，谁订阅谁收；默认 VOLATILE，错过不重播（`/map` 等 latched 话题例外） | `/patrol/event`、`/cmd_vel`、`/scan` |
| action | 打电话叫车：下单、听进度、等到达通知 | `NavigateToPose`、`NavigateThroughPoses` |
| TF | 带时间戳的坐标换算账本 | `map→odom→base_footprint→base_scan` |

### 1.3 TF 链

```text
map ──(AMCL)──> odom ──(底盘)──> base_footprint ──(robot_state_publisher)──> base_link/base_scan
```

- `map→odom` 是 AMCL 用激光和地图比对后给出的“我在图里哪”。
- **只能有一个发布者**：建图的 SLAM 必须已退出，否则位置会乱跳。

### 1.4 12 个生命周期节点

| 分组 | 节点 |
|---|---|
| localization | `map_server`、`amcl` |
| navigation | `controller_server`、`smoother_server`、`planner_server`、`route_server`、`behavior_server`、`bt_navigator`、`waypoint_follower`、`velocity_smoother`、`collision_monitor`、`docking_server` |

巡检主要用 `bt_navigator`/`planner_server`/`controller_server`；但健康检查要求 12 个全 `active [3]`，少一个说明完整启动没达到预期。

---

## 2. 文件结构与接口

### 2.1 源码树

```text
src/ros2_demo_patrol/
├── config/
│   ├── factory_points.yaml     # 15×10 厂房 7 个航点（本文主流程）
│   └── patrol_points.yaml      # tb3_sandbox 的 5 个点（代码默认值）
├── ros2_demo_patrol/
│   ├── patrol_logic.py         # 纯逻辑：读 YAML、校验、yaw→四元数、状态机
│   ├── pose_utils.py           # Waypoint → PoseStamped
│   ├── patrol_client.py        # 主角：逐点导航 + 重试/跳过 + 拍照事件
│   └── patrol_through_poses.py # 对比：一次发整串
├── test/test_patrol_logic.py   # 15 个纯逻辑用例
└── setup.py                    # 两个 console_scripts 入口

src/ros2_demo_bringup/launch/   # tb3_nav2 / tb3_gazebo / tb3_navigation
src/ros2_demo_navigation/config/nav2_params.yaml
tools/health_snapshot.sh
```

> **默认航点文件陷阱**：代码默认 `patrol_points.yaml`；跑厂房必须显式传 `-p waypoints_file:=.../factory_points.yaml`。

### 2.2 当前航点（以 `factory_points.yaml` 为准）

| 顺序 | name | x | y | yaw | 位置 |
|---|---|---|---|---|---|
| 1 | `entrance` | 1.0 | 0.0 | 0.00 | 主通道西段 |
| 2 | `west_aisle` | 0.5 | 4.0 | 1.57 | 西通道 |
| 3 | `north_aisle` | 5.5 | 4.8 | 0.00 | 北通道 |
| 4 | `east_aisle` | 11.3 | 4.0 | -1.57 | 东通道 |
| 5 | `central_cross` | 5.5 | 4.2 | 0.00 | 中部 |
| 6 | `loading_dock` | 6.5 | 0.0 | 3.14 | 主通道东段 |
| 7 | `home` | 0.0 | 0.0 | 3.14 | 出生点 |

> `docs/question.md` Q10.7 的示例日志写的是 `entrance (2.50, 0.50)`，那是旧版航点；实际日志会打印 `(1.00, 0.00)`。

### 2.3 关键接口

| 接口 | 类型 | 方向 | 用途 |
|---|---|---|---|
| `/navigate_to_pose` | action `nav2_msgs/NavigateToPose` | client → Nav2 | 逐点导航 |
| `/navigate_through_poses` | action `nav2_msgs/NavigateThroughPoses` | client → Nav2 | 整串导航 |
| `/patrol/event` | topic `std_msgs/String` | client 发布 | `photo:<name>` 业务事件 |
| `/map` | `nav_msgs/OccupancyGrid` | map_server 发布 | 静态地图，latched |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL 发布 | 定位结果 |
| `/scan` | `sensor_msgs/LaserScan` | 雷达 | AMCL 输入 |
| `/plan`、`/local_plan` | `nav_msgs/Path` | planner/controller | 全局/局部路径 |
| `/cmd_vel` | `geometry_msgs/Twist` | controller | 底盘速度 |
| `/particle_cloud` | `nav2_msgs/ParticleCloud` | AMCL | 粒子云 |

---

## 3. 流程总览

| 步 | 终端 | 动作 | 产出 | 看到什么才能继续 |
|---|---|---|---|---|
| 0 | 任意 | 前置检查 | 干净环境 | 地图成对；无残留 |
| 1 | T1 | 启动 Gazebo + Nav2 | 仿真 + 导航栈 | 两次 `Managed nodes are active` |
| 2 | T2 | 健康检查 | 一份体检结果 | 12 节点、2 action、定位、TF 全通 |
| 3 | T2/T4 | 开监听、可选录包 | 监听就绪 | `ros2 topic echo` 在跑 |
| 4 | T3 | 正常巡检 | 7 条事件 | 7 次到点；随后 Ctrl-C |
| 5 | T2/T4 | 验收正常场景 | 正常 bag（若录） | 事件 7 条、Count=7 |
| 6 | T2/T4/T3 | 失败注入 | 失败 bag（若录） | 重试 1 次 → 跳过 |
| 7 | T3 | ThroughPoses 对比 | `status=4` | 先改 `home` 顺序 |
| 8 | 任意 | 单元测试 | 测试结果 | `15 passed` |
| 9 | 任意 | 收尾 | 干净环境 | 无残留 |

---

## 4. 分步执行

### 步骤 0 · 前置检查 【必做】

**一句话**：确认地图在、没有上次的 Gazebo/SLAM/AMCL/巡检客户端残留。

**在流程中的位置**：整条链的开机自检；不过就不要启动。

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh && source install/setup.zsh

find src/ros2_demo_mapping/maps -maxdepth 3 -name 'factory_60x30.*'
ps aux | grep -E 'gz sim|slam_toolbox|rviz2|nav2_|amcl|ros_gz|robot_state_publisher|ros2 launch|ros2 bag|patrol_client|patrol_through_poses|tf2_echo|ros2 topic|drive_factory_loop' | grep -v grep
```

**用到的接口**：纯文件与进程检查。

**关键逻辑 / 现状**：

- 正式图尚未转正时，`find` 只会在 `candidates/<时间戳>/` 下找到文件；可直接用候选路径启动：`map:=.../candidates/20261210_203344/factory_60x30.yaml`（换成你自己的时间戳）。
- `candidates/`、`backup/` 是建图遗留；导航只使用转正后顶层那对文件。
- 本文假设工作空间已经构建过；若是新 clone 或改过 `ros2_demo_patrol`/`ros2_demo_bringup`，先 `colcon build --symlink-install --packages-select ros2_demo_patrol ros2_demo_bringup` 并重新 source。
- 有 PID 残留时先 `kill -INT`，不退再 `kill -TERM`，`ps -p <PID>` 确认。

**看到什么才能继续**：地图成对存在（正式或候选）；进程检查无输出。

**实机差异**：实机地图必须是实机重建并验收的版本；确认初始位姿来源（固定充电桩或重定位）；先通过急停/防撞检查。

---

### 步骤 1 · T1 启动 Gazebo + Nav2 【必做】

**一句话**：把地图服务、AMCL、规划/控制/行为树拉起来，为巡检提供两个 action。

**在流程中的位置**：上一步只查环境；这一步才产生可导航的系统。

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_patrol
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh && source install/setup.zsh

ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  headless:=true use_rviz:=false \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps/candidates/20261210_203344/factory_60x30.yaml
# 20261210_203344 是本文写时的候选；重新建图后换成你自己的时间戳（ls maps/candidates/）
# 正式图转正后，把 map:= 换成 maps/factory_60x30.yaml
```

**用到的接口**：`map_server`（`/map`）、`amcl`（`/amcl_pose`、`map→odom`）、Nav2 10 个 server（两个 action、`/plan`、`/cmd_vel`）。

**关键逻辑**：

- `tb3_nav2.launch.py` 只是 include `tb3_gazebo.launch.py` + `tb3_navigation.launch.py`。
- `tb3_navigation.launch.py` 调 `nav2_bringup/bringup_launch.py`，参数 `slam:=False`、`use_localization:=True`，并用 `RewrittenYaml` 只覆盖 `initial_pose.x/y/yaw` 为 `(0,0,0)`。
- 为什么是 `(0,0,0)`：建图时 `map` 原点就是出生点；`nav2_params.yaml` 的 `(-2,-0.5)` 是给 stock 地图的，不要直接改。
- `use_composition:=false`：每个 server 独立进程，macOS 上更好排查。

**看到什么才能继续**：

- `Managed nodes are active` 出现**两次**（localization、navigation），不能只看第一次。
- 以步骤 2 的 12 节点、2 action、地图和初始定位为准。
- 客户端自身 `wait_for_server(30 s)`；固定等 10 秒不是就绪保证。

**实机差异**：拆成“实机 bringup + `tb3_navigation.launch.py`”；`use_sim_time:=false`；实机必须先给初始位姿（固定起点或 RViz 2D Pose Estimate），等生命周期/action/定位就绪再发巡检。

---

### 步骤 2 · T2 健康检查 【必做·最关键】

**一句话**：巡检前确认“地图对、定位有、action 在、速度类型对、TF 通”。

**在流程中的位置**：这是整条链最重要的门禁。任何一项不过，发目标只会被拒或空等。

```bash
ros2 action list -t | grep navigate
for n in /map_server /amcl /controller_server /smoother_server /planner_server \
         /route_server /behavior_server /bt_navigator /waypoint_follower \
         /velocity_smoother /collision_monitor /docking_server; do
  printf '%-24s ' "$n"; ros2 lifecycle get "$n"
done
ros2 param get /map_server yaml_filename
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable
ros2 topic info /cmd_vel -v
ros2 run tf2_ros tf2_echo map odom        # 稳定后 Ctrl-C
```

**接口与判定**：

| 检查 | 期望 | 失败先查 |
|---|---|---|
| action | `/navigate_to_pose`、`/navigate_through_poses` 都在 | launch 完整度、namespace |
| lifecycle | 12 个全 `active [3]` | 缺失节点日志；`ros2 daemon stop` 后重试 |
| 地图 | `yaml_filename` 指向本次地图；`/map` 为 `0.05`、尺寸与文件一致 | `map:=` 路径、QoS |
| 定位 | `/amcl_pose` 有初值，约 `(0,0)`、四元数 `(0,0,0,1)` | AMCL 生命周期、初始位姿、`/scan`、TF |
| 速度 | `/cmd_vel` 类型 `geometry_msgs/msg/Twist` | 驱动/桥接要求 |
| TF | `map→odom` 持续输出，静止时基本不变 | 双发布者、AMCL 未 active |

**关键逻辑**：`/map`、`/amcl_pose` 是 latched（transient_local），必须同时加 `--qos-reliability reliable` 才收得到；`/scan` 默认 best-effort。`/amcl_pose` 静止时可能没有新消息（`update_min_d=0.25`、`update_min_a=0.2` 门控）；它是 latched，`--once` 仍能读到最后一帧。

> 已知坑：`ros2 lifecycle get` 报 `Node not found` 不一定是节点没起，先 `ros2 daemon stop`（daemon 会继承首个 shell 的 RMW/domain）。
> `health_snapshot.sh` 还会列出 `/slam_toolbox`；巡检阶段它显示 `(not running)` 是正常的，SLAM 必须已退出。

**实机差异**：额外确认 `footprint`、最大速度、雷达参数与实机一致；`/amcl_pose` 朝向是否稳定；`/cmd_vel` 类型是否符合驱动。

---

### 步骤 3 · 先开监听，可选录包

**一句话**：业务事件是“直播”，必须在巡检前开监听；bag 用来留证据。

**在流程中的位置**：正常场景的第一步；监听没开就不要跑客户端。

```bash
# T2，必须先开
ros2 topic echo /patrol/event std_msgs/msg/String

# T4，可选，必须在巡检前
mkdir -p bags
BAG=bags/11_factory_patrol_success_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event
```

**用到的接口**：订阅 `/patrol/event`（`std_msgs/String`）；bag 订阅 9 个话题。

**关键逻辑 / 注意**：

- `ros2 topic echo` 必须显式写类型：话题此刻不存在时，不带类型会直接报错退出。
- 正常场景验收后先停监听；失败场景重新开，避免 14 条混在一起。
- 按此清单录的 bag，`/tf` 含 AMCL 的 `map→odom`，不能直接回放给新定位节点。

**看到什么才能继续**：T2 的 `topic echo` 正在运行、没有退出。

**实机差异**：事件通常还要进后台/消息总线，先确认网络与上报链路；实机 bag 去掉 `/clock`。

---

### 步骤 4 · T3 正常巡检并退出 【必做】

**一句话**：逐点调用 `NavigateToPose`，成功后发 `photo:<name>`。

**在流程中的位置**：主业务动作；跑完必须先验收，再进入失败注入。

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

**用到的接口**：action `/navigate_to_pose`；反馈 `distance_remaining`；结果 `GoalStatus`；发布 `/patrol/event`。

**关键逻辑（`patrol_client.py`）**：

1. `start()`：读 YAML → 建状态机 → `wait_for_server(30 s)` → 发第一个目标。
2. `_send_current_goal()`：`waypoint_to_pose_stamped()` 把 `(x,y,yaw)` 转成 `PoseStamped`。
3. `send_goal_async(feedback_callback=...)`：异步下单；反馈按 1 m 分桶打印 `剩余 N.N m`，避免刷屏。
4. `_on_goal_response()`：目标被拒 → 失败流程；接受 → `get_result_async()`。
5. `_on_result()`：`STATUS_SUCCEEDED(4)` → `_announce_arrival()` 发事件；其它状态（如 `STATUS_ABORTED(6)`）→ 失败流程。
6. `_handle_result()`：`RETRY` 重发同一点；`SKIP` 跳到下一点；`DONE` 打印完成。

**状态机（`patrol_logic.py`）**：

```text
成功 → index+1，attempts 清零 → NEXT / DONE
失败 → attempts+1 → attempts <= max_retries ? RETRY : (index+1 → SKIP / DONE)
```

`max_retries` 默认 1，所以每个点各有 1 次重试机会；`attempts` 不会跨点累计。

**看到什么才能继续**：

```text
已加载 7 个航点: entrance, west_aisle, north_aisle, east_aisle,
                 central_cross, loading_dock, home
前往航点 entrance (1.00, 0.00, yaw=0.00)
剩余 1.2 m
到达航点 entrance，拍照
...
巡检完成：所有航点已处理
```

看到完成日志后**在 T3 按 Ctrl-C**，确认 `用户中断，停止巡检` 且提示符恢复。若 `ros2 node list` 仍有 `patrol_client`，用 `pkill -f ros2_demo_patrol.patrol_client` 兜底。

**实机差异**：`_announce_arrival()` 里的“拍照”要接真相机/云台/补光/停留/检测/上报；失败策略按业务定（关键点告警、返航、人工接管）。

---

### 步骤 5 · 验收正常场景并停录 【必做】

**一句话**：用“事件 7 条 + 日志 7 次 + bag Count=7”三处对齐，证明正常场景真的跑对了。

**在流程中的位置**：正常场景的关门动作；不通过就不要进入失败注入。

- T2 事件 7 条，名字和顺序与 YAML 一致；
- T3 日志 7 次“到达航点 …，拍照”，客户端已退出；
- T2 停监听；
- 若录了 bag，T4 停录并检查：

```bash
ros2 bag info "$BAG"
```

**看到什么才能继续**：`Topic: /patrol/event` 的 `Count` 为 **7**。

> `bag info` 只给条数，不给内容/顺序；内容与顺序以 T2 为准，两处都要核对。

**实机差异**：不只看“到没到”，还要看照片质量、识别结果、告警上传、失败点可追溯。

---

### 步骤 6 · 失败注入 【必做·验收项】

**一句话**：故意放一个到不了的点，验证“单点失败不拖垮整条巡检”。

**在流程中的位置**：正常场景验收通过后的容错测试；正常场景没过，先别做这一步。

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_fail.yaml
# 在 north_aisle 后插入：
#   - name: unreachable
#     x: 100.0
#     y: 100.0
#     yaw: 0.0
```

T2 重新开监听；若录 bag，T4 用新的输出目录：

```bash
BAG=bags/11_factory_patrol_failure_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event
```

T3 运行：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/factory_fail.yaml
```

**用到的接口**：同正常巡检；坏点会让规划器返回 `status=6`（ABORTED）。

**关键逻辑**：第一次失败 → `attempts=1 <= max_retries=1` → `RETRY`；第二次失败 → `attempts=2` → `SKIP` → 继续下一个有效点。

**看到什么才能继续**：

```text
前往航点 unreachable (100.00, 100.00, yaw=0.00)
导航失败（status=6）
航点 unreachable 第 1 次重试
前往航点 unreachable (100.00, 100.00, yaw=0.00)
导航失败（status=6）
跳过航点 unreachable: 导航失败（status=6）
前往航点 east_aisle ...
...
巡检完成：所有航点已处理
```

**验收**：T3 Ctrl-C 退出；T2 只有 7 条有效点事件，顺序为原 7 个正常点，**无 `photo:unreachable`**；bag 的 `/patrol/event` Count 为 7。

**实机差异**：实机失败原因更多（通道被堵、定位丢失、低电、网络断）；关键点是否告警/返航/人工接管要写进策略。

---

### 步骤 7 · `NavigateThroughPoses` 对比 【可选·对比】

**一句话**：把整串航点一次性交给 Nav2，体会“只看终点、不能插业务”的差别。

**在流程中的位置**：不参与巡检业务验收；做完前两个场景再选做。

**先改航点顺序，否则挑战不会真的走。** ThroughPoses 只拿整条路径的**终点**（最后一个点的位置+朝向）做到达判定。原始 YAML 最后是 `home (0,0)`，而上一轮结束机器人就在 `home`：目标一接受就“成功”，一个点都不走。

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_through.yaml
# 把 home 那 4 行整体剪到 entrance 之前
grep -n 'name:' /tmp/factory_through.yaml
# 期望：home, entrance, west_aisle, north_aisle, east_aisle, central_cross, loading_dock
```

```bash
ros2 run ros2_demo_patrol patrol_through_poses --ros-args \
  -p waypoints_file:=/tmp/factory_through.yaml
```

**用到的接口**：action `/navigate_through_poses`；反馈 `number_of_poses_remaining`；结果 `status`。

**关键逻辑**：

- 一次性把所有 `PoseStamped` 放进 `goal.poses`，没有逐点到点回调，无法插入拍照/跳过业务。
- 反馈每通过一个点减 1；出发时已在第一个点，所以第一条是“还剩 6 个航点”，最后一次通过时直接完成，**没有“还剩 0”**。
- 中间航点只是途经点：实测离 `entrance` 0.70 m、离 `east_aisle` 0.58 m 就转向；只有终点精确停靠。

**看到什么才能继续**：

```text
已加载 7 个航点，一次性发给 Nav2: home, entrance, ...
目标已接受
还剩 6 个航点
...
还剩 1 个航点
NavigateThroughPoses 完成（status=4）
```

判定：出现 `status=4`；客户端 Ctrl-C 退出。中途偶发 `Failed to make progress` 后能继续属正常；若原地反复失败，检查是否用了原始顺序。

**实机差异**：只“走一圈”可用 ThroughPoses；要逐点拍照/检测/上报，用逐点客户端或先设计 ThroughPoses 的业务扩展。

---

### 步骤 8 · 单元测试 【必做】

> 这一步不依赖 Gazebo/Nav2，可以在步骤 7（可选对比）之前先跑。

**一句话**：确认纯逻辑（配置、四元数、状态机）没有回归。

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

**看到什么才能继续**：`15 passed`（2026-12-10 复测）。

**覆盖范围**：YAML 读取/校验（缺文件、空列表、重名、缺坐标、布尔坐标）、yaw→四元数、状态机（成功/重试/跳过/结束/非法参数）。不覆盖 Nav2、驱动、定位。

**实机差异**：实机要另做集成测试（真实底盘、定位、相机、网络）。

---

### 步骤 9 · 收尾 【必做】

**一句话**：确认所有客户端、监听、录制、仿真都已退出。

- 三个客户端（正常/失败/ThroughPoses）都已退出；
- 正常/失败监听与录制都已停止；
- T1 Ctrl-C 停 Gazebo + Nav2；
- 残留进程检查同步骤 0；
- 两个 bag 各自 `Count=7`，不要合并计数。

**看到什么才能继续**：进程检查无输出。

**实机差异**：先停车，再回充、上传事件、检查急停和电量；长期运行要有监控告警。

---

## 5. 核心代码逻辑（第一遍可跳过）

### 5.1 ActionClient 回调链

```text
start()
├─ load_patrol_config()                 读 YAML + 校验
├─ wait_for_server(30 s)                等 /navigate_to_pose
└─ _send_current_goal()
   ├─ send_goal_async(feedback_cb)      立即返回
   ├─ _on_feedback()                    distance_remaining，1 m 分桶
   └─ _on_goal_response()
      └─ get_result_async()
         └─ _on_result()
            └─ _handle_result()          RETRY / SKIP / DONE
```

> 容易看错的一处：`_handle_result()` 先保存 `waypoint = self._state_machine.current`，再调用 `on_result()`；因为调用后 `current` 已经指向下一个点。

### 5.2 为什么把纯逻辑拆出去

`patrol_logic.py` 不 import ROS，所以能脱离 Nav2 单测：

- 文件不存在、YAML 解析失败、顶层不是 map、`waypoints` 为空、名字重复、坐标非数字 → `WaypointConfigError`；
- `_require_finite_number()` 特意排除 `bool`（Python 里 `True` 是 `int` 子类）；
- `frame_id` 默认 `map`，必须与 AMCL 全局坐标系一致。

### 5.3 两个动作的边界

| | `NavigateToPose` | `NavigateThroughPoses` |
|---|---|---|
| 一次发几个点 | 1 | 一串 |
| 点间插业务 | 能 | 不能 |
| 单点失败 | 重试/跳过，继续 | 整串结束 |
| 反馈 | `distance_remaining` | `number_of_poses_remaining` |
| 到达判定 | 每个点 | 只看终点 |
| 适用 | 巡检主角 | 纯赶路/对比 |

---

## 6. 数据监控手册

| 监控项 | 命令 | 正常值 | 异常先查 |
|---|---|---|---|
| 节点 | `ros2 node list` | 含 12 个 Nav2 节点 | daemon/RMW；`ros2 daemon stop` |
| 生命周期 | `ros2 lifecycle get /<node>` | 全 `active [3]` | 缺失节点日志 |
| action | `ros2 action list -t \| grep navigate` | 两个 action 都在 | launch 完整度/namespace |
| 地图元数据 | `ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable` | `0.05`，尺寸与 YAML 一致 | `map:=`、QoS |
| 定位 | `ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable` | 有位置+协方差 | AMCL 生命周期/初始位姿 |
| 粒子云 | `ros2 topic hz /particle_cloud` | 有更新，越跑越集中 | AMCL/`/scan` |
| 定位链 | `tf2_echo map base_footprint` | 持续输出 | `map→odom` 断/双发布者 |
| 导航反馈 | `/navigate_to_pose/_action/feedback` | `distance_remaining` 递减 | 目标未被接受 |
| 全局路径 | `ros2 topic echo /plan --once` | 有 poses，绕障 | 规划器/代价地图 |
| 控制输出 | `ros2 topic hz /cmd_vel` | ~20 Hz，`Twist` | 控制器/碰撞监控 |
| 控制链分段 | `ros2 topic hz /cmd_vel_nav`、`ros2 topic hz /cmd_vel_smoothed` | ~20 Hz | 定位断在哪一段 |
| 仿真时钟 | `ros2 topic hz /clock` | ~330 Hz（RTF≈1） | Gazebo 卡住 |
| 业务事件 | `ros2 topic echo /patrol/event std_msgs/msg/String` | 7 条 `photo:*` | 监听开晚/旧节点 |
| bag 证据 | `ros2 bag info "$BAG"` | Count=7 | 两轮混录/录晚 |
| 单元测试 | `pytest -q` | 15 passed | 逻辑/配置回归 |

**展示建议**：演示时只挑 3 条——`tf2_echo map base_footprint`（位姿）、action feedback（进度）、`/patrol/event`（业务结果）；其余放排障时用。

---

## 7. 常见问题分析

| 类别 | 现象 | 根因 | 处理 |
|---|---|---|---|
| 启动 | 客户端一直等 action server | Nav2 未完整启动/名称或 namespace 不一致 | 看 30 s 等待结果，复查 action 与 12 节点 |
| 启动 | 目标被 Nav2 拒绝 | 服务器在但定位/状态异常 | 查初始位姿、goal frame、Nav2 日志；不要归因“没等够 10 秒” |
| 启动 | `Node not found` | daemon 继承了别的 RMW/domain | `ros2 daemon stop` 后重试 |
| 地图 | `/map` 收不到 | QoS 不对 | 加 `transient_local` + `reliable` |
| 地图 | `/map` 输出特别长 | 没加 `--field info` | 加 `--field info` |
| 定位 | `/amcl_pose` 没初值 | AMCL 未 active、初始位姿/QoS/输入异常 | 查生命周期、初始位姿、`/scan`、TF |
| 定位 | `map→odom` 乱跳 | SLAM 与 AMCL 同时发布 | 停 SLAM，保证唯一发布者 |
| 运行 | 看到完成但终端不返回 | 客户端完成后仍在 `spin()` | T3 Ctrl-C，提示符恢复再继续 |
| 运行 | Ctrl-C 后节点还在 | `ros2 run` 外壳有时不转发 SIGINT | `pkill -f ros2_demo_patrol.patrol_client` |
| 运行 | 漏事件 | 监听开晚/旧监听或客户端残留 | 每个场景先开监听，再起唯一客户端 |
| 验收 | 监听累计 14 条 | 正常场景后没重启 T2 | 停旧监听，重新 `topic echo` |
| 验收 | bag 里 Count=14 | 两轮录进同一个 bag | 分场景重录，不能再用 7 条判据 |
| 验收 | `BAG` 为空或旧目录 | 换终端/忘重新赋值 | 在原 T4 检查，每轮重新 `BAG=...` |
| 验收 | 只有 6 条/少点 | 导航失败被跳过、航点不在空闲格 | 看 T3 的跳过日志；`map_check --waypoints` |
| ThroughPoses | 目标刚接受就“完成”，车没动 | 机器人已在终点 `home` | 改用 `home` 在前的顺序 |
| ThroughPoses | 原地反复 `Failed to make progress` | 终点朝向不一致/原始顺序 | Ctrl-C，改用 `home` 在前 |
| ThroughPoses | 没有“还剩 7/0” | 出发已在第一个点；最后一点直接完成 | 正常，判据是 `status=4` |
| ThroughPoses | 中间点没精确停 | 中间点只是途经点 | 正常；要逐点停靠用 `patrol_client` |
| 控制 | `/cmd_vel` 类型不对 | 用了 `TwistStamped` | 统一为驱动要求类型或显式转换 |
| 控制 | 到点失败 | 朝向差太大/窄处转不过 | 查 goal checker、局部代价地图、`inflation_radius` |

---

## 8. 实机实施差异

| 环节 | 仿真 | 实机 | 必须确认 |
|---|---|---|---|
| 地图 | `factory_60x30.*`（15×10） | 实机重建 | 版本、质量、验收、日期 |
| 定位 | AMCL + `(0,0,0)` | AMCL/NDT/反光板等 | 初始位姿、重定位、`map→odom` 唯一 |
| 航点 | YAML 7 点 | 现场示教 | 可达、朝向、相机视野、离障碍 ≥0.9 m |
| 拍照 | `/patrol/event` 模拟 | 相机/云台/补光 | 触发、照片质量、上传 |
| 任务 | `patrol_client` | 调度系统 + 业务适配 | 重试/跳过/回充/告警 |
| 安全 | 软件限速 + Collision Monitor | 独立急停/防撞/安全传感器/限速 | 自主运行前逐项验证 |
| 时间 | `/clock`，`use_sim_time=true` | 系统时间，`false` | 全链路一致 |
| 记录 | 正常/失败分 bag | 同样分场景，接后台追溯 | 事件、日志、版本对应 |
| 通信 | 单机 DDS | 网络/Wi-Fi/消息总线 | 断连重试与本地缓存 |

**实机巡检前最低检查**：急停可用、定位收敛、`/cmd_vel` 类型正确、航点全部可达、相机视野覆盖点位、后台链路通。

---

## 9. 验收清单

- [ ] `/navigate_to_pose`、`/navigate_through_poses` 存在
- [ ] 12 个生命周期节点全 `active [3]`
- [ ] `yaml_filename` 指向本次地图，`/map` 元数据正确
- [ ] `/amcl_pose` 有初值，静止时 `map→odom` 基本不变
- [ ] 正常巡检 7 点到点，日志 7 次“到达航点 …，拍照”
- [ ] 正常场景 7 条 `photo:<name>` 且顺序正确；若录 bag，Count=7
- [ ] 正常客户端已退出，才启动失败注入
- [ ] 失败注入：`status=6` → 重试 1 次 → 跳过 → 继续
- [ ] 失败场景 7 条有效事件、无 `photo:unreachable`；若录 bag，Count=7
- [ ] `patrol_through_poses` 用 `home` 在前顺序跑完，`status=4`
- [ ] `pytest` 15 passed
- [ ] Gazebo/Nav2/所有客户端退出，无残留进程

---

## 10. 速查

```bash
# 环境
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_patrol
source /opt/homebrew/opt/ros2-jazzy/setup.zsh && source install/setup.zsh

# 启动（候选图；转正后换成 maps/factory_60x30.yaml）
# 候选时间戳按你本次建图替换
ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  headless:=true use_rviz:=false \
  world:=$PWD/src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro \
  map:=$PWD/src/ros2_demo_mapping/maps/candidates/20261210_203344/factory_60x30.yaml

# 监听（先开）
ros2 topic echo /patrol/event std_msgs/msg/String

# 正常巡检（必须显式传厂房航点）
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$PWD/src/ros2_demo_patrol/config/factory_points.yaml

# 健康检查
bash tools/health_snapshot.sh
ros2 action list -t | grep navigate
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /navigate_to_pose/_action/feedback
ros2 topic echo /plan --once

# 测试
cd src/ros2_demo_patrol && python3 -m pytest -q -p no:cacheprovider
```
