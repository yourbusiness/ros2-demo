# 关卡 11 · 多点巡检客户端 —— 详细学习计划（大白话版）

> 依据：《ROS 2 + Nav2 从入门到进阶》PDF p.109–112（关卡 11）、p.62（第 14 章实战）。
> 实测环境：macOS 26 / Apple M1 Pro、ROS 2 Jazzy（Homebrew tap）、Gazebo Harmonic、RMW = rmw_cyclonedds_cpp。
> 日期：2026-12-08。文中标“本机”的数字来自关卡 09 / 10 的实测；标“预期”的是首次运行时你应该看到的现象。
> 用法：先读第 0 节建立全景 → 第 1 节做开工检查 → 干活时只看第 2 节 → 读代码看第 3 节 → 卡住看第 4 节。

---

## 目录

0. [先用 10 分钟看懂：关卡 11 到底在干嘛](#0-先用-10-分钟看懂关卡-11-到底在干嘛)
1. [开工前检查](#1-开工前检查)
2. [关卡 11 详细学习计划](#2-关卡-11-详细学习计划)
3. [核心代码阅读路线](#3-核心代码阅读路线)
4. [排障速查表](#4-排障速查表)
5. [验收清单](#5-验收清单)
6. [与关卡 12 的衔接](#6-与关卡-12-的衔接)
7. [附录 A · 航点坐标与取点方法](#附录-a--航点坐标与取点方法)
8. [附录 B · 航点 YAML 字段说明](#附录-b--航点-yaml-字段说明)
9. [附录 C · 本次交付的验证记录](#附录-c--本次交付的验证记录)

---

## 0. 先用 10 分钟看懂：关卡 11 到底在干嘛

### 0.1 一句话：10 是“人开车”，11 是“写程序开车”

| 关卡 | 谁发导航目标 | 你在干什么 |
|---|---|---|
| 关卡 10 · AMCL 导航 | **你**在 RViz 点 `Nav2 Goal` | 人当司机，一次去一个点 |
| 关卡 11 · 多点巡检 | **程序**调用 ActionClient | 写一份“路线单”，程序按顺序跑完 |

关卡 10 你已经证明了“机器人能听懂目标”；关卡 11 要证明的是“**你的程序能替人下命令**”。这是把 Nav2 从“玩具”变成“应用”（巡检、配送、送餐）的分水岭。

### 0.2 三个新名词，用生活话解释

| 名词 | 大白话 | 在本关里的角色 |
|---|---|---|
| **ActionClient**（动作客户端） | 你打电话叫车：下单、听司机报进度、等到达通知 | 你的巡检程序通过它命令 Nav2 |
| **waypoint**（航点） | 路线单上的一个个地址 | `patrol_points.yaml` 里的 4 个点 |
| **NavigateThroughPoses** | 把整张路线单一次性交给司机，让他连着跑 | 挑战 2 用来和“一个点一个点发”做对比 |

书里还提到“异步回调”：**下单后电话不挂断，但你可以同时干别的**。程序不会卡在“等机器人走到”这一行，而是先去做别的事，等 Nav2 回调你。`send_goal_async` 就是“异步下单”。

### 0.3 巡检程序的状态机（最重要的一张图）

```text
                 ┌─────────────────────────────┐
                 │ 1. 读 patrol_points.yaml     │
                 │    拿到 N 个航点             │
                 └──────────────┬──────────────┘
                                ▼
                 ┌─────────────────────────────┐
                 │ 2. 等 /navigate_to_pose      │
                 │    服务器上线（最多 30 s）   │
                 └──────────────┬──────────────┘
                                ▼
              ┌───────────────────────────────────┐
              │ 3. 取当前航点，发导航目标          │
              └──────────────┬────────────────────┘
                             ▼
                    ┌─────────────────┐
                    │ 4. 等结果        │
                    └───┬─────────┬───┘
                  成功   │         │  失败
                        ▼         ▼
          ┌──────────────────┐  ┌──────────────────────┐
          │ 5a. 发布拍照事件  │  │ 5b. 还有重试次数吗？  │
          │     idx += 1     │  └───────┬──────┬───────┘
          └────────┬─────────┘        有 │      │ 没有
                   │                    ▼      ▼
                   │            ┌──────────┐ ┌──────────────┐
                   │            │ 5c. 重试  │ │ 5d. 跳过该点  │
                   │            │ 同一个点  │ │ idx += 1     │
                   │            └────┬─────┘ └──────┬───────┘
                   │                 │              │
                   └─────────────────┴──────────────┘
                                ▼
                    ┌───────────────────────┐
                    │ 6. 还有下一个点？      │
                    │   有 → 回到第 3 步     │
                    │   没有 → 巡检完成      │
                    └───────────────────────┘
```

**记住这一句**：成功就“下一点”，失败就“重试 1 次，再失败就跳过”。这就是过关挑战 3 的全部内容。

### 0.4 两个动作的区别（挑战 2 的考点）

| | `NavigateToPose` | `NavigateThroughPoses` |
|---|---|---|
| 一次发几个点 | 1 个 | 一串点 |
| 中途能拿到什么反馈 | 剩余距离 `distance_remaining` | 剩余距离 + **还剩几个点** `number_of_poses_remaining` |
| 每个点之间能插业务逻辑吗 | **能**（到点拍照、记录、判断） | **不能**（Nav2 一口气跑完） |
| 适合什么 | 巡检、配送：每个点都要做事 | 纯赶路：只关心终点 |
| 本关用途 | 主角 `patrol_client.py` | 配角 `patrol_through_poses.py`，用来对比 |

**结论**：巡检必须在每个点“拍照/记录”，所以主角是 `NavigateToPose`。`NavigateThroughPoses` 只是让你体会“一次交一整张路线单”的差别。

### 0.5 新增文件地图：谁负责什么

```text
src/ros2_demo_patrol/
├── config/patrol_points.yaml          ← 路线单（改这里就能改路线，不用改代码）
├── ros2_demo_patrol/
│   ├── patrol_logic.py                ← 纯逻辑：读 YAML、yaw→四元数、状态机（可单测）
│   ├── pose_utils.py                  ← 把航点变成 ROS 的 PoseStamped
│   ├── patrol_client.py               ← 主角：逐点导航 + 重试/跳过 + 拍照事件
│   └── patrol_through_poses.py        ← 配角：一次发所有点（挑战 2）
└── test/test_patrol_logic.py          ← 不启动 Nav2 也能跑的单元测试
```

**设计原则**：把“业务规则”（状态机、配置解析）和“ROS 通信”（ActionClient）分开。
这样状态机可以脱离 Nav2 单独测试，改逻辑时不怕把导航栈弄坏。

---

## 1. 开工前检查

### 1.1 前置条件（关卡 10 的产物）

| 检查项 | 期望 | 现状 |
|---|---|---|
| 地图 | `src/ros2_demo_navigation/maps/tb3_sandbox.yaml` + `.pgm` | ✅ 已有 |
| Nav2 参数 | `src/ros2_demo_navigation/config/nav2_params.yaml` | ✅ 已有 |
| 分层启动第 1 层 | `ros2_demo_bringup/launch/tb3_gazebo.launch.py` | ✅ 已有 |
| 分层启动第 2 层 | `ros2_demo_bringup/launch/tb3_navigation.launch.py` | ✅ 已有 |
| 一键启动 | `ros2_demo_bringup/launch/tb3_nav2.launch.py` | ✅ 已有 |
| `/navigate_to_pose` 可用 | 关卡 10 已用 `ros2 action send_goal` 走通 | ✅ 已验证 |

### 1.2 本关新增

| 文件 | 作用 |
|---|---|
| `src/ros2_demo_patrol/` | 新的 ament_python 包 |
| `config/patrol_points.yaml` | 4 个航点（坐标来自关卡 10 附录 A 的实测可用点） |
| `patrol_client.py` | 逐点巡检客户端 |
| `patrol_through_poses.py` | 挑战 2 的对比客户端 |
| `test/test_patrol_logic.py` | 航点加载 / 四元数 / 失败跳过 的单元测试 |

### 1.3 开工三步（约 10 分钟）

**① 先停掉所有仿真和 Nav2**（Gazebo 运行时不要构建同一个工作空间）：

```bash
ps aux | grep -E 'gz sim|slam_toolbox|nav2|rviz2' | grep -v grep
```

有残留就 `Ctrl-C` 或按 PID 停掉。

**② 构建并 source**：

```bash
cd ~/Desktop/ros2-demo
colcon build --symlink-install
source install/setup.zsh
```

**③ 确认新包和入口都在**：

```bash
ros2 pkg prefix ros2_demo_patrol
ros2 pkg executables ros2_demo_patrol
# 期望看到：
# patrol_client
# patrol_through_poses
```

---

## 2. 关卡 11 详细学习计划

**建议投入：1 天 ≈ 6 h。** 比书上的“照着敲一遍”多留了看懂、挑战和测试的时间。

| 时间 | 内容 | 目标 |
|---|---|---|
| 上午 2 h | 跑通第一次巡检 | 机器人自己走完 4 个点，日志出现 4 次“拍照” |
| 上午 1 h | 看懂代码和数据流 | 能说出“谁在读 YAML、谁在发目标、谁在判断失败” |
| 下午 2 h | 过关挑战 1–3 | 拍照事件、ThroughPoses 对比、失败跳过 |
| 下午 1 h | pytest + 记录 + 提交 | 单元测试全过，troubleshooting 有新增 |

### 2.1 书对关卡 11 的原始要求（p.109–112）

> 🎯 **目标**：写一个 Python 程序，让机器人依次访问多个目标点，每个点“停留拍照”。
>
> 📝 **名词**：ActionClient、waypoint、NavigateThroughPoses、异步回调。
>
> ✅ **过关挑战**：
> 1. 在每个点真正触发相机拍照（发布一个话题或调用服务）。
> 2. 改用 NavigateThroughPoses 一次发所有点，对比两种方式的差异。
> 3. 加入“如果某点导航失败则跳过”的容错逻辑。

> 书上还要求航点**不要硬编码**。本项目的做法：航点全部放 `config/patrol_points.yaml`，代码只读配置。

### 2.2 Step 1 · 启动导航底座（终端 1）

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh

ros2 launch ros2_demo_bringup tb3_nav2.launch.py
```

等日志出现：

```text
Managed nodes are active
```

再确认：

```bash
ros2 lifecycle get /amcl
# 期望：active [3]
```

> 本机铁律：**不要点 RViz 的 Startup**（会触发 `nav2_container` 段错误）。
> 我们的 launch 默认 `autostart:=true`，节点会自己激活。
>
> 如果只想省资源、不开 Gazebo 窗口，可以加 `headless:=true use_rviz:=false`；
> 但第一次学习建议保留 GUI，方便看机器人怎么走。

### 2.3 Step 2 · 启动巡检客户端（终端 2）

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh

ros2 run ros2_demo_patrol patrol_client
```

**预期日志**（顺序大致如下）：

```text
[INFO] [patrol_client]: 已加载 4 个航点: meeting_room, north_corner, east_corner, south_corner
[INFO] [patrol_client]: 前往航点 meeting_room (0.16, 0.80, yaw=0.00)
[INFO] [patrol_client]: 剩余 1.2 m
[INFO] [patrol_client]: 剩余 0.1 m
[INFO] [patrol_client]: 到达航点 meeting_room，拍照
[INFO] [patrol_client]: 前往航点 north_corner (1.76, 2.40, yaw=1.57)
...
[INFO] [patrol_client]: 巡检完成：所有航点已处理
```

**成功的样子**：

- [ ] 机器人按顺序动了 4 次；
- [ ] 每次到点日志出现“到达航点 xxx，拍照”；
- [ ] 最后出现“巡检完成”。

> 巡检完成后节点**不会自动退出**，这是故意的：方便你继续点话题、看状态。
> 想结束就 `Ctrl-C`。如果你的业务要求跑完即退出，可以在 `_handle_result` 的 `DONE` 分支加
> `rclpy.shutdown()`，但本关先不这样做。
>
> 本机已知：`ros2 run` 外壳有时**不转发** `Ctrl-C`，按完节点还在。确认一下
> `ros2 node list`；如果 `patrol_client` 还在，用
> `pkill -f ros2_demo_patrol.patrol_client` 收掉。

### 2.4 Step 3 · 看懂日志和拍照事件（30 min）

巡检程序到点后会往 `patrol/event` 发一条字符串，例如 `photo:meeting_room`。开终端 3：

```bash
source ~/Desktop/ros2-demo/install/setup.zsh
ros2 topic echo /patrol/event std_msgs/msg/String
```

**先开这个 echo，再跑巡检**，你应该在每个点看到：

```yaml
data: photo:meeting_room
```

> 事件话题是 `VOLATILE`（只发实时消息，不保存历史）。**巡检跑完再开 echo 是看不到的**，
> 不是程序没发。判断依据：
> - `ros2 node list` 有 `/patrol_client`（它跑完不会自动退出）；
> - `ros2 topic list` 有 `/patrol/event`；
> - 但机器人已经停在最后一个航点、不再动。
>
> 想确认话题在不在：`ros2 topic list | grep patrol`。
> 想事后分析，用 `ros2 bag record /patrol/event -o /tmp/patrol_events` 在巡检前开始录。

### 2.5 Step 4 · 改路线，不改代码（20 min）

打开 `src/ros2_demo_patrol/config/patrol_points.yaml`，把第一个点的 `x` 改大 0.2：

```yaml
  - name: meeting_room
    x: 0.36        # 原来是 0.16
    y: 0.80
    yaw: 0.0
```

重新 `colcon build --symlink-install`（改 YAML 也要让 install 里的副本更新；用 `--symlink-install` 时通常改完就生效，但重构建最稳），再跑一次。

**这一步要体会的是**：路线是数据，不是代码。以后加一个点、改一个坐标，都不需要碰 Python。

> 也可以不构建，直接用参数指向源文件：
> `ros2 run ros2_demo_patrol patrol_client --ros-args -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/patrol_points.yaml`

### 2.6 过关挑战 1 · 每个点真正“拍照”（30 min）

书上的“拍照”是业务比喻。本项目已经用一个**事件话题**代替真相机：

- 到点后发布 `patrol/event`，内容是 `photo:<航点名>`；
- 这等价于“触发了一次拍照动作”。以后接真相机，只要把 `_announce_arrival()` 里的
  `publish(String(...))` 换成调用相机服务即可。

**你要做的事**：

1. 用 `ros2 topic echo /patrol/event` 确认 4 条消息；
2. 在 `patrol_client.py` 里找到 `_announce_arrival()`，说出“如果换真相机，改哪一行”；
3. （可选）写一个 10 行的小订阅者，把事件写进文件，模拟“存档”。

### 2.7 过关挑战 2 · 改用 NavigateThroughPoses（40 min）

```bash
ros2 run ros2_demo_patrol patrol_through_poses
```

**预期日志**：

```text
[INFO] [patrol_through_poses]: 已加载 4 个航点，一次性发给 Nav2
[INFO] [patrol_through_poses]: 还剩 3 个航点
[INFO] [patrol_through_poses]: 还剩 2 个航点
...
[INFO] [patrol_through_poses]: NavigateThroughPoses 完成（status=4）
```

**对比表（自己填一遍）**：

| 观察项 | `patrol_client`（逐点） | `patrol_through_poses`（一次性） |
|---|---|---|
| 每个点能不能插业务 | 能 | 不能 |
| 失败重试/跳过 | 能按点处理 | 整串失败就整串失败 |
| 反馈粒度 | 剩余距离 | 剩余距离 + 剩余点数 |
| 适合巡检吗 | **适合** | 不适合 |

### 2.8 过关挑战 3 · 失败重试与跳过（40 min）

程序默认 `max_retries=1`：失败后重试 1 次，还失败就跳过。

**怎么故意制造失败？** 复制一份航点文件到 `/tmp`，中间插一个地图外的点：

```bash
cp ~/Desktop/ros2-demo/src/ros2_demo_patrol/config/patrol_points.yaml /tmp/patrol_fail.yaml
```

编辑 `/tmp/patrol_fail.yaml`，在第二个点后面加：

```yaml
  - name: unreachable
    x: 100.0
    y: 100.0
    yaw: 0.0
```

然后：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/patrol_fail.yaml
```

**预期日志**：

```text
[WARN] [patrol_client]: 导航失败（status=6）
[WARN] [patrol_client]: 航点 unreachable 第 1 次重试
[WARN] [patrol_client]: 导航失败（status=6）
[WARN] [patrol_client]: 跳过航点 unreachable: 导航失败（status=6）
[INFO] [patrol_client]: 前往航点 ...
```

> `status=6` 是 `STATUS_ABORTED`。规划器找不到路，就会中止。
> 如果它一直“重试”不跳过，检查 `max_retries` 是不是被改大了。

### 2.9 单元测试（20 min）

不需要启动 Gazebo / Nav2，直接测纯逻辑：

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

期望：

```text
15 passed
```

覆盖三块：

- `load_patrol_config`：正常 YAML、缺文件、空列表、重名、缺坐标、默认 yaw；
- `yaw_to_quaternion`：0 度和 90 度；
- `PatrolStateMachine`：成功前进、失败重试 1 次、重试耗尽跳过、最后一个点结束。

### 2.10 记录与提交（20 min）

把本关踩到的坑追加到 `docs/troubleshooting.md`，沿用格式：

```text
## N. 标题
- 现象：
- 诊断：
- 原因：
- 解法：
```

然后提交（只提交本关相关文件）：

```bash
cd ~/Desktop/ros2-demo
git add src/ros2_demo_patrol docs/level11_plan.md
git commit -m "feat(patrol): 关卡 11 多点巡检客户端、航点配置与单元测试"
```

> 如果工作区里还有关卡 09/10 的未提交改动，先确认哪些属于本关，避免把不相关改动混进同一个 commit。

---

## 3. 核心代码阅读路线

分三层：**L1 必读、L2 必须认识、L3 选读**。每条都配“带问题读”。

### 3.1 L1 · `patrol_logic.py`（纯逻辑，约 150 行）

| 看什么 | 带问题读 |
|---|---|
| `load_patrol_config()` | 为什么要检查 `bool`？（Python 里 `True` 是 `int` 的子类，不检查会把 `true` 当坐标） |
| `yaw_to_quaternion()` | 为什么是 `sin(yaw/2)`、`cos(yaw/2)`，不是 `sin(yaw)`？ |
| `PatrolStateMachine.on_result()` | 成功和失败分别改哪两个变量？为什么失败要先加 `attempts` 再判断？ |

**一句话**：这个文件不 import ROS，所以能在没有 Nav2 的机器上跑测试。

### 3.2 L2 · `patrol_client.py`（ROS 通信，约 220 行）

回调链（看懂这张图，代码就通了）：

```text
start()
  └─ wait_for_server()                 等 Nav2 上线
  └─ _send_current_goal()
        └─ send_goal_async()           ← 立即返回，不阻塞
              ├─ _on_feedback()        每帧反馈：剩余距离
              └─ _on_goal_response()   目标是否被接受
                    └─ get_result_async()
                          └─ _on_result()   成功 / 失败
                                └─ _handle_result()
                                      ├─ 成功 → 发事件 → 下一点
                                      ├─ 失败 → 重试 / 跳过
                                      └─ 没有点 → 巡检完成
```

| 看什么 | 带问题读 |
|---|---|
| `start()` | 为什么读配置失败要 `return False`，而不是继续跑？ |
| `_on_goal_response()` | 目标被拒绝和导航失败，为什么要走同一套失败处理？ |
| `_on_result()` | `STATUS_SUCCEEDED` 是 4，`STATUS_ABORTED` 是 6；其他状态怎么处理？ |
| `_handle_result()` | `on_result()` 返回 `SKIP` 时，为什么必须先保存 `waypoint` 再调用？（调用后 `current` 已经变成下一个点） |

### 3.3 L3 · `patrol_through_poses.py`（选读，约 130 行）

| 看什么 | 带问题读 |
|---|---|
| `goal.poses = [...]` | 为什么这里不需要状态机？ |
| `number_of_poses_remaining` | 这个反馈能替代“每点拍照”吗？为什么不能？ |

### 3.4 配置 · `patrol_points.yaml`

```yaml
frame_id: map
waypoints:
  - name: meeting_room
    x: 0.16
    y: 0.80
    yaw: 0.0
```

- `frame_id` 必须是 `map`（AMCL 的全局坐标系）；
- `yaw` 是弧度，0 表示朝 +x；
- 名字必须唯一，日志和事件里都用它。

---

## 4. 排障速查表

| 症状 | 最可能的原因 | 先查什么 | 处理 |
|---|---|---|---|
| 一直打印“等待 /navigate_to_pose 超时” | Nav2 没起来 / 命名空间不对 | `ros2 action list -t \| grep navigate` | 先起 `tb3_nav2.launch.py`；确认没有 namespace |
| 目标被拒绝 | 地图没加载 / AMCL 没 active / 位姿不在图上 | `ros2 lifecycle get /amcl` | 等 `Managed nodes are active`；确认初始位姿 `(0,0,0)` |
| 目标接受了但一直不动 | `/cmd_vel` 没数据 / 被 collision_monitor 拦 | `ros2 topic echo /cmd_vel` | 看关卡 10 排障表；离障碍远一点 |
| 每个点都瞬间失败 | 航点在地图外 / 在障碍里 | `ros2 topic echo /amcl_pose` | 换附录 A 的实测点；用 RViz 的 Publish Point 重新取点 |
| 一直重试不跳过 | `max_retries` 太大 | `ros2 param get /patrol_client max_retries` | 默认 1；改回 1 |
| `waypoints_file` 报不存在 | 相对路径 / 装错位置 | `ros2 param get /patrol_client waypoints_file` | 用绝对路径，或直接指向 `src/.../config/patrol_points.yaml` |
| YAML 解析失败 | 缩进错 / 顶层不是映射 | 报错里的行号 | 用空格不用 Tab；顶层必须有 `waypoints:` |
| 事件话题看不到 | 订阅者开晚了 / 巡检已跑完 | `ros2 topic info /patrol/event -v` 看 `Durability: VOLATILE` | **先开 echo 再跑巡检**；或 `ros2 bag record` 提前录 |
| 巡检跑完了节点还在 | 设计如此（`rclpy.spin` 保活） | 机器人停在最后一个点不动 | 正常；`Ctrl-C` 或 `pkill -f ros2_demo_patrol.patrol_client` |
| 巡检完成后进程不退出 | 设计如此 | — | `Ctrl-C`，或按 2.3 的说明改退出逻辑 |
| `Ctrl-C` 后 `ros2 node list` 还能看到 `patrol_client` | 本机 `ros2 run` 外壳不转发 SIGINT | `ros2 node list` | `pkill -f ros2_demo_patrol.patrol_client` |
| `ros2 node list` 为空 | daemon 的 RMW 不一致 | — | `ros2 daemon stop` 再 `ros2 daemon start` |

---

## 5. 验收清单

- [ ] `colcon build --symlink-install` 0 错误
- [ ] `ros2 pkg executables ros2_demo_patrol` 能看到两个入口
- [ ] `patrol_client` 走完 4 个点，日志出现 4 次“到达航点 …，拍照”
- [ ] `/patrol/event` 收到 4 条 `photo:<name>` 消息
- [ ] 改 YAML 里的坐标后，机器人路线跟着变（不用改代码）
- [ ] 挑战 1：能说清“换真相机改哪一行”
- [ ] 挑战 2：`patrol_through_poses` 能跑完，能说出两种方式的差异
- [ ] 挑战 3：地图外航点触发“重试 1 次 → 跳过”，后面的点继续走
- [ ] `python3 -m pytest` 15 passed
- [ ] `docs/troubleshooting.md` 至少新增 1 条
- [ ] `git log` 有关卡 11 的 commit

---

## 6. 与关卡 12 的衔接

关卡 12 是“自定义控制器插件”，属于阶段 4。本关的哪些东西会继续用：

| 关卡 11 的产物 | 关卡 12 怎么用 |
|---|---|
| `patrol_client.py` | 继续作为业务层；换控制器插件不影响它 |
| `patrol_points.yaml` | 继续作为路线单 |
| `PatrolStateMachine` | 毕业项目的巡检状态机直接复用 |
| `patrol/event` | 毕业项目里扩展成“拍照 + 存档 + 上报” |

**一句话**：关卡 11 是“业务层”，关卡 12 是“控制层”。两层通过 `/navigate_to_pose` 解耦，所以可以各改各的。

---

## 附录 A · 航点坐标与取点方法

### A.1 本机默认 4 个点（来自关卡 10 的实测可用点）

| 名称 | (x, y) | yaw | 说明 |
|---|---|---|---|
| `meeting_room` | (0.16, 0.80) | 0.00 | 离起点最近，第一次测试用 |
| `north_corner` | (1.76, 2.40) | 1.57 | 左前方 |
| `east_corner` | (2.40, 2.40) | 3.14 | 右前方 |
| `south_corner` | (2.36, -1.40) | 0.00 | 右后方 |

> 这些点是按 `tb3_sandbox` 地图（113×104 格 @ 0.05 m，origin `[-0.961, -2.074, 0]`）挑的，
> 周围约 0.5 m 没有障碍。换地图后必须重新取点。

### A.2 怎么自己取一个新点

1. 启动 `tb3_nav2.launch.py`，等地图出现；
2. RViz 工具栏选 **Publish Point**（不是 Nav2 Goal）；
3. 在地图空白处点一下；
4. 终端执行 `ros2 topic echo /clicked_point --once`，读 `point.x` / `point.y`；
5. 把坐标写进 YAML，`yaw` 可以先写 0。

> 取点必须选**空闲格**（地图上白色区域）。点在灰色未知区或黑色障碍里，规划器会拒绝。

---

## 附录 B · 航点 YAML 字段说明

| 字段 | 必填 | 类型 | 说明 |
|---|---|---|---|
| `frame_id` | 否 | 字符串 | 默认 `map`；必须是 AMCL 的全局坐标系 |
| `waypoints` | 是 | 列表 | 至少 1 个点 |
| `waypoints[].name` | 是 | 字符串 | 唯一；日志和事件里用它 |
| `waypoints[].x` | 是 | 数字 | 米 |
| `waypoints[].y` | 是 | 数字 | 米 |
| `waypoints[].yaw` | 否 | 数字 | 弧度，默认 0（朝 +x） |

非法配置会在启动时直接报错并退出，不会带着坏数据去导航。

---

## 附录 C · 本次交付的验证记录

> 记录日期：2026-12-08。以下都是实际跑过的结果。

### C.1 构建

```text
$ colcon build --symlink-install --packages-select ros2_demo_patrol
Starting >>> ros2_demo_patrol
Finished <<< ros2_demo_patrol [2.51s]
Summary: 1 package finished [2.98s]
```

### C.2 单元测试

```text
$ cd src/ros2_demo_patrol && python3 -m pytest -q -p no:cacheprovider
...............                                                          [100%]
15 passed in 0.04s
```

`colcon test --packages-select ros2_demo_patrol` 也通过；本包 15 个用例 0 失败。
（`colcon test-result` 里另外 6 个 error 来自 `pkg_demo` / `ros2_demo_tutorial` 缺 flake8 / pydocstyle，
是阶段 1 的历史欠账，与本包无关。）

### C.3 运行期冒烟（无 Nav2）

```text
$ ros2 run ros2_demo_patrol patrol_client --ros-args -p server_wait_timeout:=2.0
[INFO] 已加载 4 个航点: meeting_room, north_corner, east_corner, south_corner
[INFO] 等待 /navigate_to_pose 服务器（最多 2 秒）...
[ERROR] 等待 /navigate_to_pose 超时：请先启动 Nav2（tb3_nav2.launch.py）

$ ros2 run ros2_demo_patrol patrol_client --ros-args -p waypoints_file:=/tmp/definitely_missing.yaml
[ERROR] 读取航点配置失败: 航点文件不存在: /tmp/definitely_missing.yaml
```

两条错误路径都能给出明确日志并退出，不会静默卡死。

### C.4 端到端（假 Nav2 动作服务器，隔离 DDS 域）

> 验证时你另一个终端里正开着关卡 10 的仿真 + Nav2，所以**没有**动你的会话，
> 也没有往你的机器人发目标。这里用 `/tmp` 下的假动作服务器验证客户端的回调链。

**成功路径**（2 个航点，都成功）：

```text
[INFO] 已加载 2 个航点: first_point, second_point
[INFO] 前往航点 first_point (0.16, 0.80, yaw=0.00)
[INFO] 剩余 3.0 m → 2.0 m → 1.0 m
[INFO] 到达航点 first_point，拍照
[INFO] 前往航点 second_point (1.76, 2.40, yaw=1.57)
[INFO] 到达航点 second_point，拍照
[INFO] 巡检完成：所有航点已处理
EVENT:photo:first_point
EVENT:photo:second_point
```

**失败路径**（前 2 次故意失败，`max_retries=1`）：

```text
[WARN] 导航失败（status=6）
[WARN] 航点 first_point 第 1 次重试
[WARN] 导航失败（status=6）
[WARN] 跳过航点 first_point: 导航失败（status=6）
[INFO] 前往航点 second_point (1.76, 2.40, yaw=1.57)
[INFO] 到达航点 second_point，拍照
[INFO] 巡检完成：所有航点已处理
EVENT:photo:second_point
```

**挑战 2**（NavigateThroughPoses，2 个航点）：

```text
[INFO] 已加载 2 个航点，一次性发给 Nav2: first_point, second_point
[INFO] 目标已接受
[INFO] 还剩 1 个航点
[INFO] 还剩 0 个航点
[INFO] NavigateThroughPoses 完成（status=4）
```

### C.5 还没验证的部分（如实说明）

- **没有在真 Nav2 栈上跑完整 4 点巡检**：你当时正在用那套栈学习关卡 10，我不应该抢占。
  等你方便时，按 2.2 / 2.3 的两条命令自己跑一遍即可；那才是本关的最终验收。
- **没有跑 GUI / RViz**：行为由 launch 和现有关卡 10 配置保证，界面手感需要你亲自看。
- 假服务器只验证“程序逻辑正确”，不验证“路径规划是否绕障”；后者是你跑真栈时要观察的。
