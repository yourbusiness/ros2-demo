# 关卡 10 · Nav2 自主导航 —— 开工检查与详细学习计划（大白话版）

> 依据：《ROS 2 + Nav2 从入门到进阶》PDF p.106–109（关卡 10）、p.45–48（第 10–11 章）、p.36–44（第 8–10 章）。
> 实测环境：macOS 26 / Apple M1 Pro、ROS 2 Jazzy（Homebrew tap）、Gazebo Harmonic 8.15.0、RMW = rmw_cyclonedds_cpp。
> 日期：2026-12-07。文中标“实测”的数字来自本机；标“预期”的是首次运行时你应该看到的现象。
> 用法：先读第 0 节建立全景，再读第 1 节做开工检查；干活时只看第 2 节；读代码看第 3 节；卡住看第 4 节。

---

## 目录

0. [先用 10 分钟看懂：关卡 10 到底在干嘛](#0-先用-10-分钟看懂关卡-10-到底在干嘛)
1. [开工前检查报告](#1-开工前检查报告)
2. [关卡 10 详细学习计划](#2-关卡-10-详细学习计划)
3. [核心代码 / 配置阅读路线](#3-核心代码--配置阅读路线)
4. [排障速查表](#4-排障速查表)
5. [与关卡 11 的衔接](#5-与关卡-11-的衔接)
6. [附录 A · 本机数据与可用目标点](#附录-a--本机数据与可用目标点)
7. [附录 B · 本次检查的覆盖与局限](#附录-b--本次检查的覆盖与局限)

---

## 0. 先用 10 分钟看懂：关卡 10 到底在干嘛

### 0.1 一句话：09 是画图，10 是用图

| 关卡 | 大白话 | 谁在回答“我在哪” |
|---|---|---|
| 关卡 09 · SLAM | 蒙着眼睛边摸边走，顺手把房间画成一张图 | slam_toolbox：边建图边定位 |
| 关卡 10 · AMCL | 拿着画好的图，先抬头看自己在图的哪里，再自己走过去 | AMCL：在已知地图上定位 |

**地图是死的，定位是活的。** 关卡 10 的地图来自一个文件，不会变；机器人每次启动的位置可能有一点偏差，AMCL 的工作就是把这个偏差算出来。

### 0.2 两个主角：map_server 和 AMCL

| 角色 | 干什么 | 发什么 |
|---|---|---|
| **map_server** | 把 `.pgm + .yaml` 读进来，告诉所有人“地图长这样” | `/map` |
| **AMCL** | 拿激光 + 地图 + 里程计，猜“机器人在图的哪里” | `map→odom`、`/amcl_pose`、`/particlecloud` |

你可以把 AMCL 想成**一群“可能位置的候选人”**（粒子）：

1. 一开始在初始位姿附近撒一大把候选人；
2. 每个候选人拿“如果我在这个位置，激光应该看到什么”去和真实 `/scan` 对比；
3. 像的留下，不像的淘汰；
4. 剩下的候选人越来越集中，它们的位置就是 AMCL 的估计。

这就是“粒子滤波”。`max_particles: 2000` 就是最多同时保留 2000 个候选人。

### 0.3 一次导航的完整闭环（最重要的一张图）

```text
                  ┌──────────────────────────────┐
                  │ 你在 RViz 点 Nav2 Goal        │
                  │ 或 ros2 action send_goal      │
                  └──────────────┬───────────────┘
                                 ▼
                      ┌─────────────────────┐
                      │ bt_navigator        │  ← 行为树“大脑”
                      │ 先规划，再跟踪，     │
                      │ 卡住就恢复           │
                      └──────┬──────┬───────┘
                             │      │
              调 /compute_path_to_pose
                             │      │
                             ▼      │
                  ┌─────────────────┐│
                  │ planner_server  ││  ← 全局规划
                  │ 用 global_costmap││
                  └────────┬────────┘│
                           │         │
                      全局路径       │
                           │         │
                           ▼         │
                  ┌─────────────────┐│
                  │ controller_server││  ← 局部控制
                  │ 用 local_costmap ││
                  └────────┬────────┘│
                           │         │
                     /cmd_vel_nav    │
                           ▼         │
                  ┌─────────────────┐│
                  │ velocity_smoother││  ← 限速、限加速度
                  └────────┬────────┘│
                           │         │
                  /cmd_vel_smoothed  │
                           ▼         │
                  ┌─────────────────┐│
                  │ collision_monitor││  ← 最后一道安全闸
                  └────────┬────────┘│
                           │         │
                       /cmd_vel      │
                           ▼         │
                  ┌─────────────────┐│
                  │ parameter_bridge ││  ← ROS → Gazebo
                  └────────┬────────┘│
                           ▼         │
                  ┌─────────────────┐│
                  │ Gazebo 差速插件  ││
                  │ 轮子转 → 车动    ││
                  └────────┬────────┘│
                           │         │
                    /odom + 新 /scan │
                           ▼         │
                  ┌─────────────────┐│
                  │ AMCL            ││  ← 更新 map→odom
                  └────────┬────────┘│
                           └─────────┘
                     机器人移动后，数据回流，形成闭环
```

**看懂这张图，关卡 10 就懂了一半。** 剩下的另一半是：地图和传感器从哪来。

```text
地图文件 (.pgm + .yaml)
        │
        ▼
   map_server ──→ /map ──→ global_costmap 的静态层
                              │
Gazebo 雷达 ──→ /scan ──→ AMCL + local/global costmap 的障碍层
Gazebo 里程计 ──→ /odom + odom→base_footprint
```

### 0.4 谁发哪条 TF（背下来）

TF 是一本“谁在谁坐标系里”的账本。关卡 10 里只有三段：

```text
map
└── odom                    ← 关卡 10：AMCL 发
    └── base_footprint      ← Gazebo 差速插件（经桥接）发
        └── base_link       ← robot_state_publisher 从 URDF 发
            ├── base_scan
            ├── imu_link
            └── wheel_left_link / wheel_right_link
```

| 边 | 关卡 09（SLAM） | 关卡 10（AMCL） | 数据来源 |
|---|---|---|---|
| `map → odom` | slam_toolbox 发 | **AMCL 发** | 定位修正量 |
| `odom → base_footprint` | gz 差速插件 | gz 差速插件 | 轮子转速积分 |
| `base_footprint → base_link → base_scan` | robot_state_publisher | robot_state_publisher | URDF 几何关系 |

**两条铁律：**

1. **同一条边只能有一个发布者。** SLAM 和 AMCL 不能同时发 `map→odom`。
2. **AMCL 不改 `odom→base_footprint`。** 它只改 `map→odom`，把“整体歪了多少”记在账上；底下的轮子推算保持连续。

### 0.5 为什么初始位姿是 (0, 0, 0)

这是本关**最容易踩的坑**，先讲清楚。

AMCL 的初始位姿是在 **`map` 坐标系**里说的，不是 Gazebo 世界坐标。

用 slam_toolbox 建图时：

- `map` 坐标系的原点 = 机器人**开始建图时**的位置；
- 机器人每次都在同一个出生点（`tb3_gazebo.launch.py` 默认 `x=-2.0, y=-0.5`）；
- 所以机器人在 `map` 里的初始位姿是 `(0, 0, 0)`。

本机保存的地图可以证明这一点（实测）：

| 检查 | 结果 |
|---|---|
| 地图尺寸 | 113 × 104 格，分辨率 0.05 m（约 5.65 m × 5.20 m） |
| 地图原点 | `[-0.961, -2.074, 0]` |
| `map(0, 0)` 这个格子 | 像素值 254 = **空闲**（机器人站得下） |
| `map(-2.0, -0.5)` 这个点 | **在地图图片外面**（没有这个格子） |

所以：如果把 `initial_pose.x/y` 写成 `(-2.0, -0.5)`，AMCL 会把机器人初始化到地图外面，定位直接废掉。

**本项目的处理：**

- `nav2_params.yaml` 里保留 `(-2.0, -0.5)`，是给 `nav2_bringup` 自带 stock 地图用的（那张图是世界坐标系，origin 是 `-10,-10`）；
- 新增的 `tb3_navigation.launch.py` 会在启动时用 `RewrittenYaml` 把这三个值覆盖成 `(0, 0, 0)`；
- 你不需要手改 YAML，也不需要在 RViz 里点 2D Pose Estimate（想点也可以）。

**什么时候会变？** 如果你先开车、后启动 SLAM，`map` 原点就不在出生点了，`(0,0,0)` 就不对。那时要么用 RViz 的 **2D Pose Estimate**，要么给 launch 传 `initial_pose_x:=... initial_pose_y:=... initial_pose_yaw:=...`。

### 0.6 三层启动 vs 一键启动

| 方式 | 起什么 | 命令 | 什么时候用 |
|---|---|---|---|
| 终端 1 | 世界 + 机器人 + 传感器 + 桥接 + TF + RViz | `ros2 launch ros2_demo_bringup tb3_gazebo.launch.py world:=.../tb3_sandbox.sdf.xacro` | 排障、学习 |
| 终端 2 | 地图 + AMCL + 规划 + 控制 + 行为树 | `ros2 launch ros2_demo_bringup tb3_navigation.launch.py` | 排障、学习 |
| 一键 | 上面两层一起 | `ros2 launch ros2_demo_bringup tb3_nav2.launch.py` | 日常练习 |

**为什么还要分层？** 因为出问题时能一眼看出是哪一层坏了：

- 终端 1 没起来 → Gazebo / 机器人 / 传感器 / TF 的问题；
- 终端 1 正常、终端 2 起不来 → 地图 / AMCL / Nav2 参数的问题。

一键启动适合“已经跑通、只想练导航”的日子。

### 0.7 本机硬约定（务必遵守）

1. **不要点 RViz 的 Startup。** 本机点它会让 `nav2_container` 段错误（troubleshooting #3）。我们的 launch 默认 `autostart:=true`，节点会自己激活。
2. **`params_file` 必须传。** 我们的 launch 已经默认指向项目里的 `nav2_params.yaml`，不需要你手敲。
3. **初始位姿用 `(0,0,0)`**（针对本项目自己 SLAM 的地图）。原因见 0.5。
4. **`headless` 写 `True` / `False`，不要写小写 `true` / `false`。** 这是 `nav2_bringup/tb3_simulation_launch.py` 的坑；我们自己的 launch 虽然做了字符串比较，但养成大写习惯更稳。
5. **关 RViz 窗口 = 整个 launch 退出。** 上游 `rviz_launch.py` 注册了 `OnProcessExit → Shutdown`，别手滑。
6. **SLAM 和 AMCL 不能同时开。** 两个都发 `map→odom`，机器人会乱跳。

---

## 1. 开工前检查报告

### 1.1 结论

**可以开始关卡 10。** 地图、参数、launch 都已就位；代码层面已验证编译和参数解析。运行时的 AMCL 全栈需要你在真终端里跑第一次（原因见附录 B）。

### 1.2 逐项结果

| 检查项 | 结果 | 证据 |
|---|---|---|
| 地图文件成对存在 | ✅ | `src/ros2_demo_navigation/maps/tb3_sandbox.yaml` + `.pgm` |
| 地图内容可用 | ✅ | 113×104 格 @ 0.05 m；空闲 7836 / 障碍 820 / 未知 3096（本次分析） |
| 机器人出生点在图上 | ✅ | `map(0,0)` 像素 254 = 空闲（本次分析） |
| Nav2 参数文件 | ✅ | `config/nav2_params.yaml`，AMCL / MPPI / NavFn / 代价地图齐全 |
| AMCL 初始位姿键名 | ✅（已修） | `initial_pose.a` → `initial_pose.yaw`（Jazzy 的键名是 `yaw`） |
| 分层第 2 层 launch | ✅（新建） | `tb3_navigation.launch.py` |
| 一键启动 launch | ✅（新建） | `tb3_nav2.launch.py` |
| 代码编译 | ✅ | 临时目录 `colcon build`：2 packages finished，0 错误 |
| launch 参数解析 | ✅ | 两个 launch 的 `--show-args` 都正常输出 |
| 初始位姿覆盖 | ✅ | 用 `RewrittenYaml` 实测：`initial_pose.x/y/z/yaw = 0.0` |
| AMCL 全栈运行（headless） | ✅ | 2026-12-07 隔离 domain 实测：AMCL `active [3]`、地图 113×104、`/navigate_to_pose` 到 `(0.16, 0.80)` 返回 `SUCCEEDED` |
| `colcon test` | ☐ 未跑 | 本次没有新增 Python 节点 / 测试；launch 按计划只做人工冒烟 |

### 1.3 开工前必须做的 3 件事（约 20 分钟）

#### ① 停掉现在的 Gazebo + SLAM

关卡 09 的建图如果还开着，先在各终端 `Ctrl-C`。**不要**同时留 SLAM 和 AMCL 在跑。

确认没有残留：

```bash
ps aux | grep -E 'gz sim|slam_toolbox|nav2|rviz2' | grep -v grep
ros2 node list
```

如果 `ros2 node list` 报 `Node not found` 或为空，先 `ros2 daemon stop`（见 memory 里的记录），再重新 `ros2 daemon start`。

#### ② 构建并 source

```bash
cd ~/Desktop/ros2-demo
colcon build --symlink-install
source install/setup.zsh
```

> Gazebo 运行时不要构建同一个工作空间（`install/` 会被替换）。所以先停仿真，再构建。

#### ③ 确认用的是哪张地图

```bash
ls -l src/ros2_demo_navigation/maps/
cat src/ros2_demo_navigation/maps/tb3_sandbox.yaml
```

关卡 09 如果你还做过 `resolution: 0.10` 的挑战图，注意**不要拿错文件**。本计划默认使用 `tb3_sandbox.yaml`（0.05 m 那张）。

### 1.4 本机特有的坑（本次检查发现）

| # | 坑 | 现象 | 解法 |
|---|---|---|---|
| 1 | 点 RViz Startup | `nav2_container` 段错误，整个栈退出 | **不点**；`autostart:=true` 已经接管 |
| 2 | 初始位姿用了世界坐标 | AMCL 粒子撒到地图外，定位不收敛 | 本项目用 `(0,0,0)`；launch 已覆盖 |
| 3 | `initial_pose.a` 不是 Jazzy 的键名 | yaw 参数被忽略（默认 0，碰巧没坏） | 已改成 `initial_pose.yaw` |
| 4 | 地图 `.pgm` 和 `.yaml` 分家 | map_server 加载失败 | 两个文件必须同目录、同主文件名 |
| 5 | 以为 AMCL 的 `/map` 也 0.2 Hz | `ros2 topic hz /map` 没读数，以为没加载 | AMCL 模式是一次性发布，用 `ros2 topic echo /map --once --qos-durability transient_local` |
| 6 | 关 RViz 窗口 | 整个 launch 退出 | 用 `Ctrl-C` 停终端，或接受“关窗即退出” |
| 7 | `headless:=true` 小写 | 上游 `tb3_simulation_launch.py` 直接崩 | 写 `True` / `False` |
| 8 | SLAM + AMCL 同时开 | `map→odom` 两个发布者，位置乱跳 | 只开一个 |
| 9 | launch 里写小写 `false` | 启动即报 `name 'false' is not defined` | 已在 `gz_split` / `tb3_gazebo` / `tb3_navigation` 归一化；上游 launch 写 `True`/`False` |

### 1.5 可以延后的（不阻塞关卡 10）

| 项目 | 说明 |
|---|---|
| Groot2 看行为树 | 文本读 XML 足够；阶段 4 写插件再深入 |
| MPPI 深度调参 | 关卡 12 的事；本关先跑通、会看现象 |
| 动态障碍 | `tb3_sandbox` 是静态圆柱，动态障碍留到调试阶段 |
| 多机器人 | 阶段 5（Ch 18）的事 |
| 实机 | 阶段 7 的事 |

---

## 2. 关卡 10 详细学习计划

**建议投入：1.5 天 ≈ 8 h。** 比书上的“半天跑通”多留了理解、挑战和记录的时间。

| 时间 | 内容 | 目标 |
|---|---|---|
| Day 1 上午（3 h） | 跑通 AMCL + 单点导航 | 在 RViz 里发一个目标，机器人自己走过去 |
| Day 1 下午（2 h） | 看懂数据流 + 过关挑战 1–3 | 能说出每个节点的作用，能录 bag |
| Day 2 上午（2 h） | 过关挑战 4 + 参数小实验 | 故意设错位姿看 AMCL 收敛；改一个参数看效果 |
| Day 2 下午（1 h） | 记录 + 提交 | troubleshooting / 实验记录 / git commit |

### 2.1 书对关卡 10 的原始要求（p.106–109）

> 🎯 **目标**：加载建好的地图，用 AMCL 定位，让机器人自主导航到目标点。
>
> 📝 **名词**：AMCL、粒子滤波、Map Server、全局路径、局部规划 / 控制器、恢复行为。
>
> ▶️ **步骤**：终端 1 机器人接口 → 终端 2 `bringup_launch.py`（带地图）→ RViz 设初始位姿 → 发目标。
>
> ✅ **过关挑战**：
> 1. 导航到“墙后面”的点，观察全局规划如何绕路。
> 2. 走到一半设新目标，观察抢占。
> 3. 用 `ros2 bag record /scan /odom /cmd_vel /amcl_pose` 录一次导航，回放分析。
> 4. 故意把初始位姿设错，观察 AMCL 能否自我修正。

### 2.2 书上的命令 → 本机替换表

| 书上 | 本机 | 原因 |
|---|---|---|
| `ros2 launch your_robot_bringup robot.launch.py` | `ros2 launch ros2_demo_bringup tb3_gazebo.launch.py world:=.../tb3_sandbox.sdf.xacro` | 本机没有你的真机 bringup；用仿真 |
| `ros2 launch nav2_bringup bringup_launch.py map:=... params_file:=...` | `ros2 launch ros2_demo_bringup tb3_navigation.launch.py` | 封装好默认地图 / 参数 / 初始位姿 |
| RViz 左下角点 **Startup** | **不要点** | 本机段错误；`autostart` 已接管 |
| RViz 点 **2D Pose Estimate** | 可选 | 初始位姿已预设；想练手可以点 |
| `initial_pose_x / y / a` | `initial_pose.x / y / yaw` | Jazzy 的键名 |
| `map:=~/my_map.yaml` | `src/ros2_demo_navigation/maps/tb3_sandbox.yaml` | 用项目里的图，别用 home |
| `use_sim_time:=True` | `use_sim_time:=true` | 我们的 launch 默认就是 true |
| `ros2 topic pub --once /initialpose ...`（书上是截断的） | 见 2.3 Step 6 的完整命令 | 需要补全协方差 |
| `ros2 launch turtlebot3_gazebo ...` | 不适用 | 本机没有 Gazebo Classic 时代的包 |

### 2.3 Day 1 上午（3 h）：先跑通

#### Step 1 · 清理与构建（20 min）

按 1.3 的 ① ② 做。构建完成后确认：

```bash
ros2 pkg prefix ros2_demo_bringup
ros2 pkg prefix ros2_demo_navigation
```

两个路径都要指向 `~/Desktop/ros2-demo/install/...`。

#### Step 2 · 终端 1：仿真 + 机器人 + 传感器 + RViz（5–20 秒）

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=/opt/homebrew/opt/ros2-jazzy/share/nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro
```

等日志出现：

```text
Entity creation successful
```

> `create` 启动时会反复打印 `Requesting list of world names`，等 5–20 秒是正常的（troubleshooting #1）。
>
> RViz 此时可能报 `Fixed Frame [map] does not exist` —— 正常，AMCL 起来就消失。

#### Step 3 · 终端 2：地图 + AMCL + Nav2（10–20 秒）

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_navigation.launch.py
```

等日志出现：

```text
Managed nodes are active
```

并确认：

```bash
ros2 lifecycle get /amcl
# 期望：active [3]
```

> 我们默认 `use_composition:=false`，所以每个 Nav2 服务器是**独立进程**。
> 好处：`ros2 node list` 能直接看到 `/amcl`、`/planner_server` 等，适合学习；
> 也避开了本机组合容器重复启动时的段错误。

#### Step 4 · 核对数据链（20 min）

新开终端 3：

```bash
source ~/Desktop/ros2-demo/install/setup.zsh

ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator

ros2 topic echo /map --once --qos-durability transient_local
ros2 topic echo /amcl_pose --once --qos-durability transient_local
ros2 topic echo /particlecloud --once

ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic hz /scan
```

期望：

| 检查 | 期望 |
|---|---|
| 生命周期 | 全部 `active [3]` |
| `/map` | 113×104，`resolution: 0.05`，origin 约 `[-0.961, -2.074, 0]` |
| `/amcl_pose` | 有位置和协方差（机器人不动时可能没有新消息） |
| `/particlecloud` | 有粒子（机器人不动时可能没有新消息） |
| `map→odom` | 持续更新（AMCL 更新时发布，不是固定 50 Hz） |
| `/scan` | 约 5 Hz，`base_scan`，360 点 |

> AMCL 的 `/amcl_pose` 和 `/particlecloud` 受 `update_min_d` / `update_min_a` 门控：
> 机器人站着不动时可能**没有新消息**。如果 `--once` 一直没输出，先发一个导航目标让车动一下；
> `/amcl_pose` 的 QoS 是 transient_local，加 `--qos-durability transient_local` 可以看到最后一次。

> `tf2_echo` 和 `topic echo` 是无限运行的，在真终端里 `Ctrl-C` 停即可。
> 不要在脚本里用 `timeout` 包着跑：`ros2 run` 外壳收到 SIGTERM 不转发，会留孤儿进程。

#### Step 5 · RViz：发第一个目标（20 min）

RViz 已经由终端 1 打开，配置是 `nav2_default_view.rviz`，Map / LaserScan / TF / RobotModel / ParticleCloud / 代价地图都已配好。

1. **不要点 Startup。**
2. 地图应该已经出现（AMCL 的 `/map` 是 transient_local，晚订阅也能收到）。
3. 点工具栏的 **Nav2 Goal**（不是 2D Pose Estimate）。
4. 在地图上的**空白区域**点一下，按住拖动方向，松开。
5. 观察：
   - 绿色/彩色的**全局路径**出现；
   - 机器人开始移动；
   - 局部代价地图（机器人周围的小窗口）跟着滚；
   - 到达后目标消失，日志出现 `Goal succeeded`。

**第一次建议选一个近一点、空旷一点的目标**，比如 `(0.16, 0.80)` 或 `(2.40, 2.40)`（map 坐标系，见附录 A）。远目标留给挑战 1。

> 如果点下去没反应：先看终端 2 有没有 `Goal accepted`；再看 `/cmd_vel` 有没有数据；再看机器人是不是被 `collision_monitor` 拦住了。

#### Step 6 · 命令行方式（20 min）

书上也给了命令行方式。完整命令如下。

**设初始位姿（可选；launch 已预设）**

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}"
```

**发目标**

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.4, y: 2.4}, orientation: {w: 1.0}}}}" \
--feedback
```

观察：

- `Goal accepted` → 目标被接受；
- `distance_remaining` 逐渐减小；
- 最后 `Result: status=4`（SUCCEEDED）。

> `--feedback` 会持续打印反馈。`Ctrl-C` 只是退出客户端，目标可能还在服务端继续跑；
> 想取消：在 RViz 的 **Navigation 2** 面板点取消，或者直接发一个新目标把它抢占掉（挑战 2 就是这个现象）。

#### Step 7 · 成功的样子

- [ ] 终端 2 出现 `Managed nodes are active`
- [ ] RViz 里地图、机器人、激光、粒子云都正常
- [ ] `ros2 lifecycle get /amcl` = `active [3]`
- [ ] 点 Nav2 Goal 后，机器人自己规划路径、避障、到达
- [ ] 日志里没有持续的 `extrapolation` / `TF` 报错

### 2.4 Day 1 下午（2 h）：看懂它

#### 2.4.1 把节点和动作对上号（30 min）

```bash
ros2 node list | sort
ros2 action list -t
ros2 topic list -t | grep -E 'cmd_vel|scan|odom|amcl|map|costmap|plan|particle'
```

填这张表（自己写一遍，比看十遍强）：

| 节点 | 角色 | 关键接口 |
|---|---|---|
| `/map_server` | 加载静态地图 | 发 `/map` |
| `/amcl` | 在图上定位 | 订 `/scan`，发 `/amcl_pose`、`map→odom` |
| `/bt_navigator` | 行为树大脑 | 动作 `/navigate_to_pose` |
| `/planner_server` | 全局规划 | 动作 `/compute_path_to_pose` |
| `/controller_server` | 局部控制 | 动作 `/follow_path`，发 `/cmd_vel_nav` |
| `/behavior_server` | 恢复行为 | 动作 `/spin`、`/backup`、`/wait` |
| `/velocity_smoother` | 限速 / 平滑 | `/cmd_vel_nav` → `/cmd_vel_smoothed` |
| `/collision_monitor` | 最后一道安全闸 | `/cmd_vel_smoothed` → `/cmd_vel` |

#### 2.4.2 在 RViz 里加两个代价地图（20 min）

左下角 **Add** → 搜 `Costmap` → 加：

- `Global Costmap`（全局代价地图）：整张地图 + 静态障碍 + 膨胀；
- `Local Costmap`（局部代价地图）：机器人周围 3 m × 3 m 的滑动窗口。

观察：

- 全局代价地图里，墙和圆柱外面有一圈“渐变色”，这是**膨胀层**（`inflation_radius: 0.70`）；
- 局部代价地图跟着机器人滚动，雷达新看到的障碍会实时加进来。

#### 2.4.3 看 AMCL 的“自信程度”（20 min）

```bash
ros2 topic echo /amcl_pose
```

看 `pose.covariance`：

- 数值大 → AMCL 不确定，粒子散；
- 数值小 → 收敛了，粒子集中；
- 机器人走一段后，协方差通常会变小。

#### 2.4.4 过关挑战 1–3（50 min）

**挑战 1 · 墙后面的点**

在 RViz 里选一个被圆柱/障碍挡住的远点（例如 `(2.40, 2.40)`），观察全局路径怎么绕。

- 预期：路径不是直线，而是绕过障碍的折线/曲线；
- 如果规划失败：换近一点的点，或看终端 2 的规划器日志。

**挑战 2 · 中途改目标**

机器人走一半时，再点一个新的 Nav2 Goal。

- 预期：旧目标被取消（preempted），新路径立刻出现；
- 观察日志里的 `Goal preempted` / 新目标 `accepted`。

**挑战 3 · 录 bag**

```bash
mkdir -p ~/bags
ros2 bag record /scan /odom /cmd_vel /amcl_pose -o ~/bags/nav1
```

发一个目标，走完，`Ctrl-C` 停录。然后：

```bash
ros2 bag info ~/bags/nav1
```

回放分析时注意：**先停掉 Gazebo 和 Nav2**，否则回放的 `/clock` 会和仿真时钟打架。可以只开 RViz，`ros2 bag play ~/bags/nav1 --clock` 看曲线。

### 2.5 Day 2 上午（2 h）：挑战 4 + 参数小实验

#### 挑战 4 · 故意把初始位姿设错

先让机器人站好，然后发一个明显错误的 `/initialpose`（比如 `x: 2.0, y: 2.0`），观察：

- 粒子云是不是瞬间散到错误位置；
- 机器人是不是“以为自己在那里”，路径变得很奇怪；
- 再发一个正确的 `/initialpose`（`0,0,0`）或点 2D Pose Estimate，看粒子是否重新聚拢。

如果 AMCL 完全迷失，可以用全局重定位：

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

> 这个服务会让 AMCL 把粒子撒满整张地图，再靠激光慢慢收敛。地图大时会比较慢。

#### 参数小实验（选 1–2 个就够）

改参数前先备份，改完重启 Nav2 才生效：

| 实验 | 改哪里 | 观察什么 |
|---|---|---|
| AMCL 粒子数 | `amcl.max_particles` 2000 → 500 / 4000 | CPU 占用、粒子云聚拢速度 |
| AMCL 更新门控 | `amcl.update_min_d` 0.25 → 0.10 | `/amcl_pose` 更新更频繁，CPU 更高 |
| 控制器速度 | `controller_server.FollowPath.vx_max` 0.5 → 0.3 | 机器人变慢，转弯更稳 |
| 膨胀半径 | `local/global_costmap.inflation_radius` 0.70 → 0.35 | 窄通道能不能过；太小会擦墙 |

结果写进 `docs/params_experiments.md`（如果还没有，就新建）。每项记：改前值、改后值、现象、结论。

### 2.6 Day 2 下午（1 h）：记录与提交

在 `docs/troubleshooting.md` 追加本关踩到的坑，沿用现有格式：

```text
## N. 标题
- 现象：
- 诊断：
- 原因：
- 解法：
```

然后提交：

```bash
cd ~/Desktop/ros2-demo
git add src/ros2_demo_bringup/launch/tb3_navigation.launch.py \
        src/ros2_demo_bringup/launch/tb3_nav2.launch.py \
        src/ros2_demo_bringup/package.xml \
        src/ros2_demo_navigation/config/nav2_params.yaml \
        docs/checklist_tb3.md docs/level10_plan.md
git commit -m "feat(nav2): 关卡 10 AMCL 导航 launch、TB3 接入清单与学习计划"
```

### 2.7 关卡 10 验收清单

- [ ] 终端 1 + 终端 2 能各自独立启动
- [ ] `ros2 lifecycle get /amcl` = `active [3]`，`/map_server`、`/planner_server`、`/controller_server` 也都是 `active`
- [ ] RViz 里地图、机器人、激光、粒子云正常
- [ ] 点 Nav2 Goal，机器人自主到达，日志 `Goal succeeded`
- [ ] 挑战 1：墙后目标能绕路
- [ ] 挑战 2：中途改目标能抢占
- [ ] 挑战 3：bag 录下来了，`ros2 bag info` 能看到四个话题
- [ ] 挑战 4：故意设错位姿能观察到粒子发散 / 收敛
- [ ] `docs/checklist_tb3.md` 五组检查全部打勾
- [ ] `docs/troubleshooting.md` 至少新增 1 条
- [ ] `git log` 有关卡 10 的 commit

---

## 3. 核心代码 / 配置阅读路线

分三层：**L1 必读、L2 必须认识、L3 选读**。每条都配“带问题读”。

### L0 · 先画这张图

```text
┌─ Gazebo (gz sim -s) ───────────────────────────────────────┐
│  雷达 → /scan    差速插件 → /odom + /tf    世界时钟 → /clock │
└──────────────────────────┬────────────────────────────────┘
                           │ parameter_bridge
                           ▼
        ROS: /scan(5Hz) /odom(27.8Hz) /tf /clock
                           │
        ┌──────────────────┼──────────────────┐
        ▼                  ▼                  ▼
 robot_state_publisher   AMCL             local/global
 静态 TF + 轮子 TF    /scan + /map        costmap
        │             + odom→base         (障碍 / 膨胀)
        │                  │
        │                  ├──→ map→odom
        │                  └──→ /amcl_pose
        │
        └──────────────→ bt_navigator ←── Nav2 Goal
                              │
                    planner_server ──→ 全局路径
                              │
                    controller_server ──→ /cmd_vel_nav
                              │
                    velocity_smoother ──→ /cmd_vel_smoothed
                              │
                    collision_monitor ──→ /cmd_vel
                              │
                    bridge（ROS→GZ）──→ Gazebo 差速插件
```

一句话记住：**map_server 管图，AMCL 管位置，planner 管路线，controller 管轮子，BT 管顺序和异常。**

### L1 · launch 层（必读，约 200 行）

| 文件 | 看什么 | 带问题读 |
|---|---|---|
| `src/ros2_demo_bringup/launch/tb3_navigation.launch.py` | `RewrittenYaml` 覆盖 `initial_pose.x/y/yaw`；`bringup_launch.py` 的参数 | 为什么要覆盖？不覆盖会怎样？ |
| `src/ros2_demo_bringup/launch/tb3_nav2.launch.py` | 两层 include 的顺序 | 为什么先 robot 后 nav2？反过来行不行？ |
| `nav2_bringup/launch/bringup_launch.py` | `slam=False`、`use_localization=True` 时分别 include 谁 | localization 和 navigation 是两个 lifecycle manager 吗？ |
| `nav2_bringup/launch/localization_launch.py` | `map_server` + `amcl` + `lifecycle_manager_localization` | AMCL 的初始位姿从哪来？ |
| `nav2_bringup/launch/navigation_launch.py` | `cmd_vel` 的重映射：`cmd_vel → cmd_vel_nav` | 为什么控制器不直接发 `/cmd_vel`？ |

### L2 · 配置层（必须认识每个键）

`src/ros2_demo_navigation/config/nav2_params.yaml`：

| 段 | 关键值 | 含义 / 什么时候改 |
|---|---|---|
| `amcl` | `max_particles: 2000`、`min_particles: 500` | 粒子数越多越准、越吃 CPU |
| `amcl` | `update_min_d: 0.25`、`update_min_a: 0.2` | 走 0.25 m / 转 0.2 rad 才更新一次 |
| `amcl` | `laser_model_type: likelihood_field` | 推荐的激光模型，比 beam 鲁棒 |
| `amcl` | `set_initial_pose: true` + `initial_pose.*` | 启动时就有初始位姿；本机靠它避开 Startup |
| `bt_navigator` | `global_frame: map`、`robot_base_frame: base_link` | 行为树在哪个坐标系里工作 |
| `controller_server` | `controller_frequency: 20.0` | 控制频率 |
| `controller_server.FollowPath` | `plugin: MPPIController`、`vx_max: 0.5` | Jazzy 默认 MPPI；`vx_max` 是最大前进速度 |
| `local_costmap` | `global_frame: odom`、`rolling_window: true`、`width/height: 3` | 3 m × 3 m 滑动窗口 |
| `global_costmap` | `global_frame: map`、`track_unknown_space: true` | 整张地图；未知区域是否可规划 |
| `planner_server` | `NavfnPlanner`、`allow_unknown: true` | 全局规划器；允许走未知区域 |
| `behavior_server` | `spin`、`backup`、`wait` | 卡住时的恢复动作 |
| `velocity_smoother` | `max_velocity: [0.5, 0.0, 2.0]` | 线速度 / 角速度上限 |
| `collision_monitor` | `cmd_vel_in_topic: cmd_vel_smoothed`、`cmd_vel_out_topic: cmd_vel` | 最后一道安全闸 |

> 这份文件只被 `localization_launch` / `navigation_launch` / `bringup_launch` 读取。
> `slam_toolbox` 不读它；SLAM 用 `mapper_params_online_async.yaml`。

### L3 · 行为树与算法（选读）

| 文件 | 看什么 |
|---|---|
| `nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` | 行为树怎么“先规划、再跟踪、卡住就恢复” |
| `nav2_amcl` 源码 / 头文件 | AMCL 的 `laserReceived`、粒子更新、`map→odom` 发布 |
| `nav2_mppi_controller` | MPPI 怎么从一堆候选轨迹里选一条 |

**别陷进去**：这一层是“知道门在哪”，不是“必须走进去”。阶段 4 写插件时再深入。

---

## 4. 排障速查表

| 症状 | 最可能的原因 | 先查什么 | 处理 |
|---|---|---|---|
| RViz 一直报 `Fixed Frame [map] does not exist` | AMCL 没起来 / 没发 `map→odom` | `ros2 lifecycle get /amcl` | 等 autostart 完成；查初始位姿 |
| 地图不显示 | map_server 没加载 / RViz 没订阅 | `ros2 topic echo /map --once --qos-durability transient_local` | 查地图路径、`.pgm/.yaml` 是否成对 |
| 机器人位置在地图外 | 初始位姿用了世界坐标 | `initial_pose.x/y` | 用 `(0,0,0)` 或 2D Pose Estimate |
| 粒子云不收敛 | 初始位姿差太远 / 地图和世界不符 | `/amcl_pose` 协方差 | 重设初始位姿；确认地图是这个世界的 |
| 有目标但规划失败 | 目标在障碍里 / 未知区域 | 终端 2 的 planner 日志 | 换一个空白点；看 `allow_unknown` |
| 有路径但车不动 | `/cmd_vel` 没数据 / 类型不对 | `ros2 topic echo /cmd_vel`、`ros2 topic info /cmd_vel -v` | 查 `collision_monitor`、桥接、消息类型 |
| 车动一下就停 | `collision_monitor` 拦了 | 终端 2 日志、`/cmd_vel` | 离障碍远一点；看 `FootprintApproach` |
| 车走一半卡住 | 控制器 / 恢复行为 | 终端 2 日志 | 等 `Spin` / `Backup`；检查代价地图 |
| `extrapolation into the future/past` | `use_sim_time` 不一致 / TF 断了 | `ros2 param get /amcl use_sim_time` | 所有节点统一 `true`；查 `/clock` |
| `map→odom` 有两个发布者 | SLAM 和 AMCL 同时开 | `ros2 topic info /tf -v` | 停掉 SLAM |
| 点 Startup 后段错误 | 本机组合容器的问题 | 终端 2 日志 | **不要点**；重启栈 |
| `headless:=true` 直接崩 | 上游 launch 的 PythonExpression | 启动日志 | 写 `True` / `False` |
| `ros2 node list` 为空 | daemon 的 RMW 不一致 | `ros2 daemon stop` | 重新 `ros2 daemon start` |

---

## 5. 与关卡 11 的衔接

关卡 11 是“把导航接入业务逻辑”：写 `patrol_client.py`，用 ActionClient 依次访问多个点。

| 关卡 10 的产物 | 关卡 11 怎么用 |
|---|---|
| `tb3_nav2.launch.py` / `tb3_navigation.launch.py` | 作为巡检程序的运行底座 |
| `maps/tb3_sandbox.yaml` | 巡检地图 |
| `/navigate_to_pose` 动作 | 每个航点调一次 |
| `/navigate_through_poses` 动作 | 也可以一次发一串航点 |
| `/amcl_pose` | 判断到点误差 |

**关键差异**：关卡 10 是“人发目标”，关卡 11 是“程序发目标”。程序要处理：

- 等待 action server；
- 目标被拒绝；
- 失败重试 1 次后跳过；
- 到点后发布“拍照”事件。

这些逻辑在关卡 11 的 `patrol_client.py` 里写，不要提前塞进关卡 10。

---

## 附录 A · 本机数据与可用目标点

### A.1 地图实测（2026-12-07）

| 项目 | 值 |
|---|---|
| 文件 | `src/ros2_demo_navigation/maps/tb3_sandbox.yaml` + `.pgm` |
| 尺寸 | 113 × 104 格 |
| 分辨率 | 0.05 m/格 |
| 原点 | `[-0.961, -2.074, 0]` |
| 空闲格 | 7836 |
| 障碍格 | 820 |
| 未知格 | 3096 |
| `map(0,0)` | 254（空闲） |
| `map(-2.0,-0.5)` | 在地图外 |

### A.2 关卡 09 基线频率（供对比）

| 话题 | 频率 |
|---|---|
| `/clock` | 约 330 Hz |
| `/scan` | 5.0 Hz |
| `/odom` | 27.8 Hz |
| `/imu` | 200 Hz |
| `/joint_states` | 27.8 Hz |

### A.3 可用的导航目标点（map 坐标系）

这些点是从 `.pgm` 的空闲格里挑出来的，周围约 0.5–0.6 m 没有障碍。第一次测试建议用近点，挑战 1 用远点。

| 目标点 (x, y) | 特点 | 适合 |
|---|---|---|
| `(0.16, 0.80)` | 离起点近，约 0.8 m | 第一次测试 |
| `(1.76, 2.40)` | 左前方远处 | 挑战 1 |
| `(2.40, 2.40)` | 右前方远处 | 挑战 1（绕障碍） |
| `(2.36, -1.40)` | 右后方远处 | 挑战 1 |
| `(3.76, 1.20)` | 更远，通道较窄 | 进阶 |

> 这些点是按 0.05 m 地图算的，受代价地图膨胀影响，个别点可能规划失败。
> 规划失败就换一个点，不要把“点选得不好”误判成“Nav2 坏了”。

### A.4 日志里可以忽略的告警

- `Failed to load entry point 'security': No module named 'nodl'` —— launch_ros 的可选安全入口，与本任务无关。
- `XML Element[gz_frame_id] ... not defined in SDF` —— gz 的 SDF 扩展，无害。
- `Insecure world writable dir /opt/homebrew in PATH` —— 系统 ruby 的 PATH 警告，忽略。

---

## 附录 B · 本次检查的覆盖与局限

### B.1 覆盖范围

| 类别 | 内容 |
|---|---|
| 文件 | 地图 `.pgm/.yaml`、`nav2_params.yaml`、新建的两个 launch |
| 静态分析 | 地图尺寸 / 原点 / 空闲格统计；机器人出生点是否在图上 |
| 构建 | 临时目录 `colcon build`：`ros2_demo_navigation` + `ros2_demo_bringup`，0 错误 |
| launch | 两个 launch 的 `--show-args` 全部正常 |
| 参数覆盖 | `RewrittenYaml` 实测：`initial_pose.x/y/z/yaw = 0.0` |
| 运行（headless，隔离 domain） | `tb3_nav2.launch.py headless:=true use_rviz:=false`：`/amcl`、`/map_server`、`/controller_server` 全部 `active [3]`；地图 113×104；`/navigate_to_pose` 到 `(0.16, 0.80)` 返回 `SUCCEEDED`；`/odom` 到 `(0.167, 0.790)`；`/amcl_pose` 到 `(0.177, 0.823)` |
| 教材 | PDF p.106–109（关卡 10）、p.45–48（Ch 10–11） |

### B.2 未覆盖的部分（如实说明）

- **没有跑 GUI / RViz。** 端到端冒烟用的是 `headless:=true use_rviz:=false`，并在独立的 `ROS_DOMAIN_ID=42` / `GZ_PARTITION=ros2demo_r10_test` 下运行，避免影响你的会话。RViz 的按钮位置、Gazebo GUI 的手感需要你在真终端里确认。
- **没有跑 `colcon test`。** 本次只改了 launch 和 YAML，没有新增 Python 节点 / 测试；工作空间原有的 lint 欠账另记，不在本关范围。
- **只验证了一个目标点。** 端到端冒烟只发了 `(0.16, 0.80)`；更远的点和挑战 1–4 需要你按第 2 节亲手做。
- **地图目标点是按 PGM 计算的**，实际能否规划通过还受代价地图膨胀影响；以第一次运行为准。

### B.3 相关文档

- `docs/DEVELOPMENT_PLAN.md` —— 总计划（阶段 3）
- `docs/level09_plan.md` —— 关卡 09 的建图逻辑与数据链
- `docs/checklist_tb3.md` —— 本关的接入清单（逐项打勾）
- `docs/troubleshooting.md` —— 踩坑记录
- `docs/params_experiments.md` —— 参数实验记录（还没有就新建）
