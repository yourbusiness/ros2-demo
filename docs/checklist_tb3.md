# 关卡 10 · TB3 仿真接入清单（对应书 10.8）

> 用途：逐项确认“仿真里的机器人接口”是否接好。这张表在关卡 09 就该补，关卡 10 开工前必须过一遍。
> 做法：终端 1 起仿真（`tb3_gazebo.launch.py`），终端 2 起 Nav2（`tb3_navigation.launch.py`），然后逐条执行下面的命令。
> 环境：macOS / ROS 2 Jazzy / Gazebo Harmonic / TB3 waffle 仿真。
> 记录日期：__________（第一次跑关卡 10 时填）

---

## 0. 先确认两件事

- [ ] 终端 1 已出现 `Entity creation successful`（机器人放进世界了）
- [ ] 终端 2 已出现 `Managed nodes are active`，并且 `ros2 lifecycle get /amcl` 返回 `active [3]`

如果 `amcl` 不是 active，后面的 TF / 定位检查都不用做，先去排 Nav2 的生命周期。

---

## 1. 五组验证（书 10.8）

### 1.1 TF 树：谁在谁里面

```bash
ros2 run tf2_tools view_frames -o frames
open frames.pdf
```

期望的树（关卡 10 / AMCL 模式）：

```
map
└── odom                    ← AMCL 发布（建图时是 slam_toolbox 发布）
    └── base_footprint      ← Gazebo 差速插件经桥接发布
        └── base_link       ← robot_state_publisher 发布
            ├── base_scan
            ├── imu_link
            ├── wheel_left_link
            └── wheel_right_link
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| `map → odom` 存在 | 有 | ☐ | 没有 = AMCL 没 active / 没初始位姿 |
| `odom → base_footprint` 存在 | 有 | ☐ | 没有 = Gazebo / 桥接 / 机器人没起来 |
| `base_footprint → base_link` 存在 | 有 | ☐ | 没有 = `robot_state_publisher` 没起 |
| `base_link → base_scan` 存在 | 有 | ☐ | 没有 = URDF 里雷达 link 名不对 |

**一句话**：TF 是一条链，断一环，AMCL 就不知道“这帧激光是从哪打的”，地图和机器人就会错位。

### 1.2 里程计：轮子转了多少

```bash
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_link
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| `/odom` 有数据 | 有 | ☐ | 频率约 27.8 Hz（关卡 09 实测） |
| `frame_id` | `odom` | ☐ | |
| `child_frame_id` | `base_footprint` | ☐ | |
| `tf2_echo odom base_link` | 持续输出，数值随车动 | ☐ | 停着时也会有小抖动，正常 |

### 1.3 激光：眼睛有没有睁开

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| 频率 | 约 5 Hz | ☐ | 关卡 09 实测 5.0 Hz |
| `header.frame_id` | `base_scan` | ☐ | |
| `ranges` 长度 | 360 | ☐ | |
| 有效距离 | 不是全 `inf` | ☐ | 空世界会全是 `inf`，建不出图也定不了位 |

### 1.4 控制：发速度，轮子动不动

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| 机器人向前动一下 | 动 | ☐ | 周围要有空间；撞到东西会被 `collision_monitor` 拦下 |
| `/cmd_vel` 的发布者 | `collision_monitor` | ☐ | `ros2 topic info /cmd_vel -v` 看 |
| `/cmd_vel` 的订阅者 | `parameter_bridge` | ☐ | 桥接把 ROS 的 Twist 翻译成 gz 的 Twist |

> 如果 `/cmd_vel` 有数据但车不动，先看消息类型是不是 `geometry_msgs/msg/Twist`。
> `TwistStamped` 和 `Twist` 话题名一样也不会投递，而且不报错（关卡 09 的坑 1）。

### 1.5 Nav2 生命周期：大脑有没有醒

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /behavior_server
```

| 节点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| `/map_server` | `active [3]` | ☐ | 加载地图 |
| `/amcl` | `active [3]` | ☐ | 定位 |
| `/planner_server` | `active [3]` | ☐ | 全局规划 |
| `/controller_server` | `active [3]` | ☐ | 局部控制 |
| `/bt_navigator` | `active [3]` | ☐ | 行为树 |
| `/behavior_server` | `active [3]` | ☐ | 恢复行为 |

> 我们的 `tb3_navigation.launch.py` 默认 `autostart:=true`，所以不需要在 RViz 里点 **Startup**。
> 在本机**千万不要点 Startup**：会触发 `nav2_container` 段错误（troubleshooting #3）。

---

## 2. 关卡 10 额外必查（AMCL 模式）

这四项不在书的 10.8 里，但关卡 10 一定会用到。

### 2.1 地图加载了吗

```bash
ros2 topic echo /map --once --qos-durability transient_local
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| `width × height` | 对应你的地图（本项目为 113 × 104） | ☐ | |
| `resolution` | 0.05 | ☐ | |
| `origin` | 约 `[-0.961, -2.074, 0]` | ☐ | 不是 `[0,0,0]` 是正常的 |

> AMCL 模式下 `/map` 是**一次性**发布的静态地图（QoS 是 transient_local），`ros2 topic hz /map` 可能没有读数。
> 用 `ros2 topic echo /map --once --qos-durability transient_local`，不要以为“没频率 = 地图没加载”。

### 2.2 AMCL 定位了吗

```bash
ros2 topic echo /amcl_pose --once --qos-durability transient_local
ros2 run tf2_ros tf2_echo map odom
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| `/amcl_pose` | 有位置 + 协方差 | ☐ | 协方差越小越自信 |
| `map → odom` | 持续更新 | ☐ | AMCL 更新时发布，不是固定 50 Hz |
| 机器人不动时 | 可能不更新 | ☐ | `update_min_d` / `update_min_a` 在门控，正常 |

### 2.3 粒子云在不在

```bash
ros2 topic echo /particlecloud --once
```

| 检查点 | 期望 | 实测 | 备注 |
|---|---|---|---|
| 粒子云 | 有（`PoseArray`） | ☐ | 机器人不动时可能没有新消息 |

> 想立刻看到粒子云：在 RViz 点 **2D Pose Estimate**，或发一个导航目标让车动起来。
> `/amcl_pose` 同理：机器人不动时可能没有新消息；加 `--qos-durability transient_local` 看最后一次。

### 2.4 没有两个 `map→odom` 发布者

```bash
ros2 topic info /tf -v
```

或者直接看 TF 树：`map → odom` 只能有一条边。

- [ ] 确认 **slam_toolbox 已停**（关卡 10 用 AMCL，不用 SLAM）
- [ ] 确认 RViz 里没有同时出现两套地图/两个粒子云

**为什么**：SLAM 和 AMCL 都发 `map→odom`，同时开会让机器人位置来回跳。

---

## 3. 本机基线（关卡 09 实测，供对比）

2026-12-07 在 `tb3_sandbox` 世界、headless 模式下实测：

| 话题 / TF | 参考值 | 发布者 |
|---|---|---|
| `/clock` | 约 330 Hz | gz → bridge |
| `/scan` | 5.0 Hz，360 点，`base_scan` | gz lidar → bridge |
| `/odom` | 27.8 Hz，`odom`→`base_footprint` | gz diff-drive → bridge |
| `/imu` | 200 Hz，`imu_link` | gz imu → bridge |
| `/joint_states` | 27.8 Hz | gz → bridge |
| `/map`（SLAM 模式） | 0.2 Hz | slam_toolbox |
| `map→odom`（SLAM 模式） | 约 50 Hz | slam_toolbox |

关卡 10 的 `/map`、`map→odom` 由 **map_server / AMCL** 负责，频率会不一样，别拿 SLAM 的值硬套。

---

## 4. 结论

- [ ] 五组检查全部通过
- [ ] AMCL 四项额外检查全部通过
- [ ] 能在 RViz 里发一个 **Nav2 Goal**，机器人自主走到目标

如果全部打勾，可以进入关卡 10 的正式练习；否则先把失败的那一项记到 `docs/troubleshooting.md`，按“现象 → 诊断 → 原因 → 解法”写清楚。

---

## 5. 相关文件

- 详细学习计划：`docs/level10_plan.md`
- 排障记录：`docs/troubleshooting.md`
- 分层启动第 1 层：`src/ros2_demo_bringup/launch/tb3_gazebo.launch.py`
- 分层启动第 2 层：`src/ros2_demo_bringup/launch/tb3_navigation.launch.py`
- 一键启动：`src/ros2_demo_bringup/launch/tb3_nav2.launch.py`
- 地图：`src/ros2_demo_navigation/maps/tb3_sandbox.yaml` + `.pgm`
- 参数：`src/ros2_demo_navigation/config/nav2_params.yaml`
