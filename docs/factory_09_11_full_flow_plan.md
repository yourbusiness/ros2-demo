# 关卡 09–11 · 厂房地图全流程方案（建图 → 导航 → 巡检）

> 状态：**代码已落地，09/10/11 全流程自测通过（2026-12-08）**。
> 实测：静态构建 5 包 0 错误；建图 245×206、7 个航点全空闲；导航 12/12 active（2026-12-09 复核；2026-12-08 首次实测为 8/8）、3 个目标全 `SUCCEEDED`；巡检 7 个航点全到达、7 条事件全匹配、失败注入按预期跳过、`pytest 15 passed`。
> 环境：macOS 26 / Apple M1 Pro、ROS 2 Jazzy（Homebrew tap）、Gazebo Harmonic 8.15.0、RMW = `rmw_cyclonedds_cpp`。
> 用法：先读第 0 节确认范围，再读第 2 节审地图设计；跑流程时只看第 4–6 节，排障看第 10 节，自测结果看第 13 节。

---

## 目录

0. [方案结论与已采纳决定](#0-方案结论与已采纳决定)
1. [总体架构：三个阶段如何串起来](#1-总体架构三个阶段如何串起来)
2. [新厂房地图设计](#2-新厂房地图设计)
3. [文件改动清单](#3-文件改动清单)
4. [阶段 A · 建图（关卡 09）](#4-阶段-a--建图关卡-09)
5. [阶段 B · 导航（关卡 10）](#5-阶段-b--导航关卡-10)
6. [阶段 C · 巡检（关卡 11）](#6-阶段-c--巡检关卡-11)
7. [完整数据监控手册](#7-完整数据监控手册)
8. [一页命令清单](#8-一页命令清单)
9. [验收标准](#9-验收标准)
10. [风险与已知坑](#10-风险与已知坑)
11. [实施顺序与工作量](#11-实施顺序与工作量)
12. [附录](#12-附录)
13. [实施自测清单与结果](#13-实施自测清单与结果)

---

## 0. 方案结论与已采纳决定

### 0.1 一句话方案

新建一个 **12 m × 10 m 的方形厂房世界** `factory_12x10.sdf.xacro`：四面围墙，内部用 **6 条长条形货架** 和 **6 个圆柱形设备/立柱** 做障碍物；机器人出生在 `(0, 0, 0)`，朝向 `+x`。

然后严格按三个阶段走：

| 阶段 | 关卡 | 干什么 | 关键产物 |
|---|---|---|---|
| A · 建图 | 09 | 遥控机器人绕厂房一圈，slam_toolbox 建图并保存 | `maps/factory_12x10.pgm` + `.yaml` |
| B · 导航 | 10 | 加载这张图，AMCL 定位，命令行发目标让机器人自己走 | 能到达 `(5.5, 7.5)` 等目标点 |
| C · 巡检 | 11 | 巡检程序按 7 个航点依次导航，到点发“拍照”事件 | `/patrol/event` 7 条 `photo:<name>` |

**所有步骤都可以只在终端里完成**：导航用 `ros2 action send_goal`，巡检用 `ros2 run`，监控用 `ros2 topic` / `tf2_echo` / `ros2 bag`，不依赖 RViz 或 Gazebo GUI。

### 0.2 本方案复用什么、新建什么

| 类别 | 内容 | 是否新建 |
|---|---|---|
| 上游节点 | `slam_toolbox`、`map_server`、`amcl`、`planner_server`、`controller_server`、`bt_navigator` 等 | 复用，不重写 |
| 本项目节点 | `robot_state_publisher`、`parameter_bridge`、`patrol_client`、`patrol_through_poses` | 复用，只加配置 |
| 世界 | `factory_12x10.sdf.xacro` | **新建** |
| 地图 | `factory_12x10.pgm` + `.yaml` | **运行 SLAM 后生成** |
| 航点 | `factory_points.yaml` | **新建** |
| launch | 3 个已有 launch 的默认值改为厂房 | **小改** |
| 监控 | `health_snapshot.sh`、`scan_health.py`、`map_check.py`、`drive_factory_loop.py` | **已新建** |

**不新建算法节点。** 本方案的重点是“换一个可复现的厂房 + 把 09→10→11 的命令链和数据监控固定下来”，不是在 SLAM/Nav2 内部再写一套节点。

### 0.3 已采纳的 3 个决定

1. **厂房尺寸**：12 m × 10 m（内部净尺寸），主通道 2.2–3.4 m。已经按这个尺寸落地世界文件。
2. **launch 默认值**：`tb3_gazebo.launch.py` 的默认世界、出生点，以及 `tb3_navigation.launch.py` / `tb3_nav2.launch.py` 的默认地图都已切到厂房。旧的 sandbox 仍可通过命令行参数覆盖。
3. **监控脚本**：已新增 `health_snapshot.sh`、`scan_health.py`、`map_check.py`，另外加了一个可选的 `drive_factory_loop.py`，用 odom 反馈自动走建图路线，方便无人工干预地自测。

### 0.4 已落地文件（2026-12-08）

| 文件 | 状态 |
|---|---|
| `src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro` | 已写 |
| `src/ros2_demo_bringup/CMakeLists.txt` | 已改（安装 `worlds/`） |
| `src/ros2_demo_bringup/launch/tb3_gazebo.launch.py` | 已改（默认厂房 + 出生点 0,0,0） |
| `src/ros2_demo_bringup/launch/tb3_navigation.launch.py` | 已改（默认厂房地图） |
| `src/ros2_demo_bringup/launch/tb3_nav2.launch.py` | 已改（默认厂房世界/地图） |
| `src/ros2_demo_patrol/config/factory_points.yaml` | 已写（7 个航点） |
| `src/ros2_demo_navigation/maps/factory_12x10.pgm` + `.yaml` | 已由 SLAM 实测生成（245×206 @0.05 m） |
| `tools/health_snapshot.sh` | 已写 |
| `tools/scan_health.py` | 已写 |
| `tools/map_check.py` | 已写 |
| `tools/test_map_check.py` | 已写（4 个纯逻辑用例） |
| `tools/drive_factory_loop.py` + `tools/factory_loop.yaml` | 已写（可选自动建图路线） |
| `tools/static_selftest.sh` | 已写（构建 + xacro + 单测 + launch 参数一键自测） |

> 地图已经由 slam_toolbox 实际建图后保存，不是手写或示例数据：`factory_12x10.pgm` 49 KB，245×206 格 @0.05 m，`origin [-1.053, -1.131, 0]`。

---

## 1. 总体架构：三个阶段如何串起来

### 1.1 三个阶段的边界

```text
阶段 A · 建图（09）                        阶段 B · 导航（10）                    阶段 C · 巡检（11）
┌──────────────────────────┐          ┌──────────────────────────┐          ┌──────────────────────────┐
│ Gazebo 厂房               │          │ Gazebo 厂房               │          │ Gazebo 厂房               │
│  /scan /odom /tf /clock   │          │  /scan /odom /tf /clock   │          │  /scan /odom /tf /clock   │
│        │                  │          │        │                  │          │        │                  │
│  slam_toolbox             │          │  map_server + AMCL        │          │  map_server + AMCL        │
│  发 /map + map→odom       │          │  发 /map + map→odom       │          │  发 /map + map→odom       │
│        │                  │          │        │                  │          │        │                  │
│  遥控 /cmd_vel            │          │  bt_navigator             │          │  patrol_client            │
│        │                  │          │  planner/controller       │          │  逐点调 NavigateToPose     │
│        ▼                  │          │        │                  │          │        │                  │
│  map_saver_cli 存盘        │          │  /cmd_vel → Gazebo        │          │  /patrol/event 发事件      │
└──────────────────────────┘          └──────────────────────────┘          └──────────────────────────┘
         产物：factory_12x10.yaml/.pgm ──────────────► 输入
```

### 1.2 TF 账本：三个阶段只有 `map→odom` 的主人变了

```text
map
└── odom                    ← 阶段 A：slam_toolbox 发；阶段 B/C：AMCL 发
    └── base_footprint      ← Gazebo 差速插件（经桥接）发
        └── base_link       ← robot_state_publisher 从 URDF 发
            ├── base_scan
            ├── imu_link
            └── wheel_left_link / wheel_right_link
```

| 边 | 阶段 A | 阶段 B/C | 频率 / 特点 |
|---|---|---|---|
| `map → odom` | slam_toolbox | AMCL | SLAM 约 50 Hz；AMCL 在更新时发布 |
| `odom → base_footprint` | Gazebo 差速插件 | 同左 | 约 27.8 Hz，连续但有漂移 |
| `base_footprint → base_link → base_scan` | robot_state_publisher | 同左 | 静态，来自 URDF |

**铁律：阶段 A 和阶段 B/C 绝不能同时开。** 两个节点同时发 `map→odom`，机器人位置会来回跳。

### 1.3 三个阶段的数据流

```text
Gazebo 厂房
 ├─ 雷达 ──────────→ gz /scan ────────┐
 ├─ 差速插件 ──────→ gz /odom, /tf ───┤
 ├─ IMU ──────────→ gz /imu ─────────┤
 ├─ 关节发布 ──────→ gz /joint_states ┤
 └─ 世界时钟 ──────→ gz /clock ───────┤
                                       ▼
                              parameter_bridge
                                       │
                                       ▼
        ROS: /scan(5Hz) /odom(27.8Hz) /tf(41.7Hz) /imu(200Hz) /joint_states /clock(≈330Hz)
                                       │
                    ┌──────────────────┴──────────────────┐
                    ▼                                     ▼
        robot_state_publisher                      阶段 A：slam_toolbox
        静态 TF + 轮子 TF                          阶段 B/C：map_server + AMCL
                                                           │
                                                ┌──────────┴──────────┐
                                                ▼                     ▼
                                        map→odom (TF)            /map (栅格)
                                                │                     │
                                                ▼                     ▼
                                        阶段 B/C：Nav2          RViz / map_saver
                                                │
                                                ▼
                                          /cmd_vel
                                                │
                                       bridge ROS→GZ
                                                ▼
                                        Gazebo 差速插件
```

### 1.4 为什么出生点必须固定在 `(0, 0, 0)`

用 slam_toolbox 建图时，**`map` 坐标系的原点 = 机器人开始建图时的位姿**。

- 厂房出生点固定为 `(0, 0, 0)`，朝向 `+x`；
- 建图一开始就启动 SLAM，**先起 SLAM，再动车**；
- 所以机器人每次在 `map` 里的初始位姿都是 `(0, 0, 0)`；
- 阶段 B/C 的 AMCL 直接用 `(0, 0, 0)` 初始化，不需要在 RViz 点 `2D Pose Estimate`。

如果先开车、后启动 SLAM，`map` 原点就不在出生点了，`(0,0,0)` 会错。那时要么重新建图，要么用 `initial_pose_x/y/yaw` 显式传真实位姿。

---

## 2. 新厂房地图设计

### 2.1 尺寸与坐标约定

| 项目 | 值 |
|---|---|
| 内部净尺寸 | 12.0 m（x）× 10.0 m（y） |
| 内部范围 | x ∈ [-1.0, 11.0]，y ∈ [-1.0, 9.0] |
| 围墙厚度 | 0.2 m |
| 围墙高度 | 1.5 m |
| 货架尺寸 | 长 2.2–2.6 m × 宽 0.4 m × 高 1.2 m |
| 圆柱设备 | 半径 0.30 m × 高 1.2 m |
| 机器人出生点 | `(0.0, 0.0, 0.0)`，yaw = 0（朝 `+x`） |
| 地图分辨率 | 0.05 m/格（沿用 slam_toolbox 默认） |

**坐标约定：出生点在世界坐标 `(0,0)`，yaw=0，所以建图完成后 `map` 坐标 ≈ Gazebo 世界坐标。** 这样写导航目标、写航点、看图都不用做坐标换算。

### 2.2 俯视布局

```text
 y=9  ┌────────────────────────────────────────────────────────┐ 北墙
      │                                                        │
 y=8  │          ○ C5(3,8)              ○ C6(8,8)              │
      │                                                        │
 y=6  │   ┌──── A3 ────┐                ┌── B3 ──┐             │
      │   │  2.5,5.8   │                │ 8.0,5.8│             │
 y=4  │   ┌──── A2 ────┐                ┌── B2 ──┐             │
      │   │  2.5,4.0   │                │ 8.0,4.0│             │
 y=2  │   ┌──── A1 ────┐                ┌── B1 ──┐             │
      │   │  2.5,2.2   │                │ 8.0,2.2│             │
      │  ○ C1(1.3,1.3)                  ○ C3(6.9,1.3)          │
 y=0  │  S(0,0)  → +x                                          │
      └────────────────────────────────────────────────────────┘
    x=-1                                                      x=11

  S  = 出生点 / map 原点
  A1–A3 = 西侧货架（长 2.6 m，x 范围 1.2–3.8）
  B1–B3 = 东侧货架（长 2.2 m，x 范围 6.9–9.1）
  C1–C4 = 货架四角的圆柱设备
  C5–C6 = 北侧通道的独立圆柱设备
```

通道宽度（给 Nav2 留的余量）：

| 通道 | 范围 | 净宽 |
|---|---|---|
| 南侧主通道 | y ∈ [-1.0, 2.0] | 3.0 m |
| 北侧主通道 | y ∈ [6.0, 9.0] | 3.0 m |
| 西侧通道 | x ∈ [-1.0, 1.2] | 2.2 m |
| 东侧通道 | x ∈ [9.1, 11.0] | 1.9 m |
| 中央纵向通道 | x ∈ [3.8, 6.9] | 3.1 m |

东侧通道 1.9 m 是全场最窄的一条；现有 `inflation_radius: 0.70` 仍能通过，但这是后面最值得观察的“窄通道”场景。如果实测规划失败，优先把膨胀半径降到 0.45，而不是改地图。

### 2.3 围墙（4 个）

| 名称 | pose `(x, y, z)` | 尺寸 `(sx, sy, sz)` | 颜色 |
|---|---|---|---|
| `wall_south` | `(5.0, -1.1, 0.75)` | `(12.4, 0.2, 1.5)` | 灰 0.55 |
| `wall_north` | `(5.0, 9.1, 0.75)` | `(12.4, 0.2, 1.5)` | 灰 0.55 |
| `wall_west` | `(-1.1, 4.0, 0.75)` | `(0.2, 10.4, 1.5)` | 灰 0.55 |
| `wall_east` | `(11.1, 4.0, 0.75)` | `(0.2, 10.4, 1.5)` | 灰 0.55 |

### 2.4 长条形货架（6 个）

| 名称 | pose `(x, y, z)` | 尺寸 `(sx, sy, sz)` | 颜色 |
|---|---|---|---|
| `rack_a1` | `(2.5, 2.2, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 0.85, 0.45, 0.15 |
| `rack_a2` | `(2.5, 4.0, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 0.85, 0.45, 0.15 |
| `rack_a3` | `(2.5, 5.8, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 0.85, 0.45, 0.15 |
| `rack_b1` | `(8.0, 2.2, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 0.20, 0.45, 0.80 |
| `rack_b2` | `(8.0, 4.0, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 0.20, 0.45, 0.80 |
| `rack_b3` | `(8.0, 5.8, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 0.20, 0.45, 0.80 |

货架之间在 y 方向的中心距 1.8 m，净空 1.4 m。**这 1.4 m 比机器人直径 + 两侧膨胀小，所以 Nav2 不会穿货架，只能绕行**——这正是厂房想要的“障碍物”，不是可通行货架。

### 2.5 圆柱形设备 / 立柱（6 个）

| 名称 | pose `(x, y, z)` | 半径 × 高 | 颜色 |
|---|---|---|---|
| `pillar_c1` | `(1.3, 1.3, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |
| `pillar_c2` | `(3.7, 6.7, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |
| `pillar_c3` | `(6.9, 1.3, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |
| `pillar_c4` | `(9.1, 6.7, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |
| `pillar_c5` | `(3.0, 8.0, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |
| `pillar_c6` | `(8.0, 8.0, 0.6)` | `0.30 × 1.2` | 黄 0.90, 0.75, 0.20 |

C1–C4 贴在货架四角，像设备基础；C5–C6 独立放在北侧通道，给北侧通道制造两个绕行点。它们都避开默认航点。

### 2.6 巡检航点（`factory_points.yaml`）

| 顺序 | name | `(x, y)` | yaw | 位置说明 | 最近障碍 / 余量 |
|---|---|---|---|---|---|
| 1 | `entrance` | `(2.5, 0.5)` | 0.00 | 南侧主通道入口 | 南墙 1.5 m；A1 货架 1.5 m |
| 2 | `west_aisle` | `(0.1, 4.0)` | 1.57 | 西侧通道中段 | 西墙 1.1 m；A 货架 1.1 m |
| 3 | `north_aisle` | `(5.5, 7.5)` | 3.14 | 北侧主通道中央 | 北墙 1.5 m；A3/B3 1.5 m |
| 4 | `east_aisle` | `(10.0, 4.0)` | -1.57 | 东侧通道中段 | 东墙 1.0 m；B 货架 0.9 m |
| 5 | `central_cross` | `(5.5, 4.0)` | 0.00 | 中央纵向通道中央 | A 货架 1.7 m；B 货架 1.4 m |
| 6 | `loading_dock` | `(5.5, 0.5)` | 3.14 | 南侧主通道中央 | 南墙 1.5 m；A1 货架 1.5 m |
| 7 | `home` | `(0.0, 0.0)` | 3.14 | 回到出生点 | 西墙 1.0 m；南墙 1.0 m |

**路线设计意图：**

- 1→2→3→4 绕厂房外圈一圈，覆盖四条主通道；
- 4→5 必须绕过东侧货架 B，是天然的“墙后目标”挑战；
- 5→6 从中央通道直下，验证南北向通行；
- 6→7 沿南侧通道回起点，形成闭环。

### 2.7 SDF / xacro 结构

新文件 `src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro`，结构如下：

```xml
<?xml version="1.0"?>
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="headless" default="true"/>

  <world name="factory_12x10">
    <!-- 1. 与 tb3_sandbox.sdf.xacro 相同的插件 -->
    <!-- Physics / UserCommands / SceneBroadcaster(unless headless) -->
    <!-- Sensors(ogre2) / Imu -->

    <!-- 2. 阳光、地面、physics、scene -->

    <!-- 3. 通用宏：长条货架 / 圆柱设备 / 围墙 -->
    <xacro:macro name="box_obstacle" params="name x y z sx sy sz r g b">
      <model name="${name}">
        <static>true</static>
        <pose>${x} ${y} ${z} 0 0 0</pose>
        <link name="link">
          <collision name="collision">
            <geometry><box><size>${sx} ${sy} ${sz}</size></box></geometry>
          </collision>
          <visual name="visual">
            <geometry><box><size>${sx} ${sy} ${sz}</size></box></geometry>
            <material>
              <ambient>${r} ${g} ${b} 1</ambient>
              <diffuse>${r} ${g} ${b} 1</diffuse>
            </material>
          </visual>
        </link>
      </model>
    </xacro:macro>

    <xacro:macro name="cylinder_obstacle" params="name x y radius height r g b">
      <model name="${name}">
        <static>true</static>
        <pose>${x} ${y} ${height / 2.0} 0 0 0</pose>
        <link name="link">
          <collision name="collision">
            <geometry><cylinder><radius>${radius}</radius><length>${height}</length></cylinder></geometry>
          </collision>
          <visual name="visual">
            <geometry><cylinder><radius>${radius}</radius><length>${height}</length></cylinder></geometry>
            <material>
              <ambient>${r} ${g} ${b} 1</ambient>
              <diffuse>${r} ${g} ${b} 1</diffuse>
            </material>
          </visual>
        </link>
      </model>
    </xacro:macro>

    <!-- 4. 按第 2.3–2.5 节的表逐个实例化 -->
  </world>
</sdf>
```

要点：

- **不用外部 mesh**，全部用 `box` / `cylinder` 基础几何，`gz sim` 直接加载，换机器不会缺模型。
- 每个模型必须同时有 `collision` 和 `visual`：`gpu_lidar` 靠 collision 产生回波，RViz / Gazebo 靠 visual 显示。
- 所有障碍物 `static=true`，不参与物理运动，SLAM 建图更稳定。
- 插件和地面直接沿用 `tb3_sandbox.sdf.xacro` 的写法，避免 macOS 上换插件出问题。
- `headless:=true` 时不加载 `SceneBroadcaster`，与现有 launch 的行为一致。

### 2.8 建图完成后的预期

| 项目 | 预期值 | 说明 |
|---|---|---|
| 地图尺寸 | 约 250 × 210 格（本次实测 245×206） | 12.5 m × 10.5 m @ 0.05 m，含墙外一点余量 |
| 分辨率 | `0.050` | 沿用 `mapper_params_online_async.yaml` |
| `origin` | 约 `[-1.25, -1.25, 0]`（本次实测 `[-1.053, -1.131, 0]`） | 地图左下角在世界坐标的位置；**不是 `[0,0,0]`，正常** |
| 空闲 / 障碍 / 未知 | 以实测为准 | 不应出现大面积未知；四条主通道应连通 |
| 地图文件 | `maps/factory_12x10.pgm` + `.yaml` | 两个文件必须同目录、同主文件名 |

> `origin` 的具体数值取决于建图时的起点和地图边界，**不要照抄**；以 `map_saver_cli` 生成的 yaml 为准。

---

## 3. 文件改动清单

### 3.1 新增

| 文件 | 作用 |
|---|---|
| `src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro` | 厂房世界（第 2 节的全部几何） |
| `src/ros2_demo_navigation/maps/factory_12x10.pgm` | SLAM 运行后生成 |
| `src/ros2_demo_navigation/maps/factory_12x10.yaml` | SLAM 运行后生成 |
| `src/ros2_demo_patrol/config/factory_points.yaml` | 7 个巡检航点（第 2.6 节） |
| `tools/health_snapshot.sh` | 一条命令打印节点、生命周期、关键话题频率 |
| `tools/scan_health.py` | 打印 `/scan` 的 frame_id、点数、有效点数、最近/最远距离 |
| `tools/map_check.py` | 解析 PGM + YAML，统计空闲/障碍/未知，按 `--waypoints` 检查航点是否在空闲格 |
| `tools/test_map_check.py` | `map_check.py` 的纯逻辑单元测试（不依赖 ROS） |
| `tools/drive_factory_loop.py` | 按 odom 反馈自动走建图路线（可选，替代手工遥控） |
| `tools/factory_loop.yaml` | 自动建图路线的坐标和速度配置 |
| `tools/static_selftest.sh` | 不启动 Gazebo 的一键静态自测（构建 + xacro + 单测 + launch 参数） |

### 3.2 修改

| 文件 | 已改什么 | 为什么 |
|---|---|---|
| `src/ros2_demo_bringup/CMakeLists.txt` | `install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})` | 让 `bringup_dir/worlds/...` 在 install 后存在 |
| `src/ros2_demo_bringup/launch/tb3_gazebo.launch.py` | 默认 `world` 改为 `bringup_dir/worlds/factory_12x10.sdf.xacro`；`x_pose/y_pose/yaw` 默认改为 `0.0`；更新 docstring | 一键启动就是厂房 + `(0,0,0)` 出生 |
| `src/ros2_demo_bringup/launch/tb3_navigation.launch.py` | 默认 `map` 改为 `demo_nav_dir/maps/factory_12x10.yaml` | 阶段 B 默认加载新图 |
| `src/ros2_demo_bringup/launch/tb3_nav2.launch.py` | 默认 `world` 改为厂房；默认 `map` 改为 `factory_12x10.yaml`；移除不再使用的 `sim_dir` | 阶段 C 一键启动 |
| `docs/troubleshooting.md` | 跑完后追加本关踩到的坑 | 沿用现有“现象→诊断→原因→解法”格式 |

### 3.3 不改

- `nav2_params.yaml`：先沿用现有参数（AMCL 2000 粒子、MPPI、`inflation_radius: 0.70`）。只有东侧 1.9 m 窄通道实测规划失败时，才复制一份 `nav2_params_factory.yaml` 把膨胀半径降到 0.45；不要直接改共享文件。
- `patrol_client.py` / `patrol_logic.py`：逻辑不变，只新增航点配置，用 `-p waypoints_file:=...` 指向新文件。
- `slam_toolbox` 的上游参数文件：不修改系统前缀下的文件；要调就复制到 `src/ros2_demo_navigation/config/`。

---

## 4. 阶段 A · 建图（关卡 09）

### 4.1 前置检查

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh

# 1. 确认没有上一轮的残留
ps aux | grep -E 'gz sim|slam_toolbox|nav2|rviz2' | grep -v grep

# 2. 如果 ros2 node list 为空或报 Node not found
ros2 node list
# 必要时：
ros2 daemon stop && ros2 daemon start
```

构建（先停仿真，再构建）：

```bash
colcon build --symlink-install
source install/setup.zsh

# 3. 确认世界文件能被 xacro 展开
xacro src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro headless:=true > /tmp/factory_12x10.sdf
gz sdf -k /tmp/factory_12x10.sdf
gz sdf -p /tmp/factory_12x10.sdf | head -40
```

期望：

- `gz sdf -k` 无报错；
- `gz sdf -p` 能看到 `factory_12x10` 里的 `wall_south`、`rack_a1`、`pillar_c1` 等模型名。

### 4.2 终端布局

| 终端 | 作用 | 是否必须 |
|---|---|---|
| T1 | Gazebo 厂房 + 机器人 + 桥接 + robot_state_publisher | 必须 |
| T2 | slam_toolbox | 必须 |
| T3 | `teleop_twist_keyboard` 遥控 | 必须（建图时要开） |
| T4 | 数据监控 + bag 录制 | 必须（本方案要求） |

为了“每一步都可命令行操作”，T1 默认用 `headless:=true use_rviz:=false`，不弹任何窗口。想边建图边看，再把 `headless` 改成 `false` 或单独开 RViz。

### 4.3 启动命令

**T1 · 仿真**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  headless:=true use_rviz:=false \
  x_pose:=0.0 y_pose:=0.0 yaw:=0.0
```

等待日志出现：

```text
Entity creation successful
```

`create` 启动时会反复打印 `Requesting list of world names`，等 5–20 秒是正常的。

**T2 · SLAM**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

等待两行关键日志：

```text
[LifecycleLaunch] Slamtoolbox node is activating.
Registering sensor: [Custom Described Lidar]
```

**T3 · 遥控**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.15 -p turn:=0.5 -p stamped:=false
```

按键：`i` 前进、`,` 后退、`j`/`l` 左右转、`k` 停。

> 本机不能用 `turtlebot3_teleop`：Jazzy 下它发 `TwistStamped`，桥接配置要的是 `Twist`，机器人不动且不报错。必须用 `teleop_twist_keyboard`，并确保 `stamped:=false`。

**T4 · 监控 + 录 bag**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
mkdir -p bags
ros2 bag record -o bags/09_factory_mapping \
  /clock /scan /odom /tf /tf_static /map /cmd_vel
```

另开一个监控终端（或在 T4 录 bag 前先跑一遍一次性检查）：

```bash
ros2 lifecycle get /slam_toolbox
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
```

### 4.4 建图路线

出生点在 `(0,0)`，朝 `+x`。按下面的顺序慢慢开，速度保持 `0.15 m/s` 左右：

```text
1. 从 (0,0) 沿南侧通道向东，开到 x≈9.5（南墙与 A/B 货架之间）
2. 左转，沿东侧通道向北，开到 y≈7.5（东墙与 B 货架之间）
3. 左转，沿北侧通道向西，开到 x≈0.5（北墙与 A/B 货架之间）
4. 左转，沿西侧通道向南，回到 y≈0.5
5. 左转，回到起点附近，完成闭合回路（触发回环检测）
6. 可选：从南侧进入中央纵向通道，开到 (5.5, 7.5) 再退回
```

**判断走到哪了：**

```bash
ros2 topic echo /odom --once --field pose.pose.position
```

或者用 RViz（如果开了）看机器人位置。不要凭感觉开太快。

**要观察的三件事：**

1. 走回起点附近时，地图有没有“缝合”一下（回环检测生效）；
2. 快速转身时，地图有没有糊掉；
3. 灰色未知区域是否随着走过的地方变白。

**可选：用脚本自动走同一条路线**（不需要人工按键，适合自测）：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
python3 tools/drive_factory_loop.py --route tools/factory_loop.yaml
```

脚本只发布 `/cmd_vel`、读取 `/odom`，按 `factory_loop.yaml` 的 11 段路线走：南通道→东通道→北通道→西通道→中央通道。速度默认 0.15 m/s、0.5 rad/s；每段有 180 秒超时，走完自动停车。它不依赖 Nav2，可以和 slam_toolbox 同时跑。

> 如果手工遥控，就不要同时跑这个脚本；两者都会发 `/cmd_vel`。

### 4.5 建图阶段的监控表

| 对象 | 命令 | 期望 | 异常时先查 |
|---|---|---|---|
| SLAM 生命周期 | `ros2 lifecycle get /slam_toolbox` | `active [3]` | T2 日志、`use_sim_time` |
| 激光频率 | `ros2 topic hz /scan` | 约 5 Hz | bridge、世界 Sensors 插件 |
| 激光帧 | `ros2 topic echo /scan --once --field header.frame_id` | `base_scan` | URDF / 桥接 |
| 里程计 | `ros2 topic hz /odom` | 约 27.8 Hz | 差速插件、桥接 |
| TF 链 | `ros2 run tf2_ros tf2_echo odom base_footprint` | 持续输出 | 差速插件、`/clock` |
| 地图 TF | `ros2 run tf2_ros tf2_echo map odom` | 持续输出 | SLAM 是否 active |
| 地图频率 | `ros2 topic hz /map` | **约 0.2 Hz** | `map_update_interval: 5.0`，慢是正常的 |
| 地图内容 | `ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable` | `width` / `height` 逐渐变大 | 激光是否全 `inf`、TF 是否断 |
| 仿真时钟 | `ros2 topic hz /clock` | 约 330 Hz（RTF≈1） | Gazebo 是否卡住 |

### 4.6 保存地图

建图完成后，先在 T3 按 `k` 停车，再在 T4 保存：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10
```

检查：

```bash
cat src/ros2_demo_navigation/maps/factory_12x10.yaml
ls -lh src/ros2_demo_navigation/maps/factory_12x10.*
```

期望 yaml 形如：

```yaml
image: factory_12x10.pgm
mode: trinary
resolution: 0.050
origin: [-1.25, -1.25, 0]   # 具体值以实测为准
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

**三个必须注意的点：**

1. `.pgm` 和 `.yaml` 必须同目录、同主文件名；yaml 的 `image` 只写文件名。
2. `origin` 不是 `[0,0,0]` 是正常的，它取决于地图边界。
3. 存完不要删；阶段 B/C 直接用它。

### 4.7 地图校验（在进入阶段 B 之前必须做）

用附录 12.1 的 `map_check.py` 或内联 Python 检查：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh

python3 tools/map_check.py \
  src/ros2_demo_navigation/maps/factory_12x10.yaml \
  --waypoints src/ros2_demo_patrol/config/factory_points.yaml
```

期望输出包含：

```text
size       = 250 x 210 ...
resolution = 0.05 m/格
free=... occupied=... unknown=... total=...
name                     pixel  value  free_0.3m   status
entrance             (70,190)    254       100%       OK
west_aisle           (22,100)    254       100%       OK
north_aisle         (130, 30)    254       100%       OK
east_aisle          (220,100)    254       100%       OK
central_cross       (130,100)    254       100%       OK
loading_dock        (130,190)    254       100%       OK
home                 (25,199)    254       100%       OK
结果：所有航点在空闲格。
```

> 上面的像素坐标只是示例，实际值取决于 `origin` 和地图尺寸；关键是 `value` 必须是 254 左右、`status` 必须是 `OK`。

**7 个航点必须全部是空闲格（`pixel >= 250`）**，且周围 0.3 m 内大部分是空闲。如果某个点在灰色未知区或黑色障碍里，先不要进阶段 B；重新建图或换点。

### 4.8 建图验收清单

- [ ] `gz sdf -k` 通过，世界里有 4 面墙、6 个货架、6 个圆柱
- [ ] `/scan` 约 5 Hz，`frame_id=base_scan`，有效点不是全 `inf`
- [ ] `/slam_toolbox` 是 `active [3]`
- [ ] `map→odom` 和 `odom→base_footprint` 都能查到
- [ ] 地图从 1×1 长到约 250×210，四条主通道连通
- [ ] 走闭合回路时能看到回环“缝合”
- [ ] `factory_12x10.pgm` + `.yaml` 已保存
- [ ] 7 个航点在地图上都是空闲格
- [ ] `bags/09_factory_mapping` 录制成功，`ros2 bag info` 有 7 个话题

---

## 5. 阶段 B · 导航（关卡 10）

### 5.1 前置检查

1. 阶段 A 的 T1/T2/T3 全部 `Ctrl-C` 停掉；
2. 确认没有 SLAM 残留：

```bash
ps aux | grep -E 'gz sim|slam_toolbox|rviz2' | grep -v grep
ros2 lifecycle get /slam_toolbox 2>/dev/null   # 应该没有这个节点
```

3. 确认地图文件成对存在：

```bash
ls -l src/ros2_demo_navigation/maps/factory_12x10.*
```

### 5.2 终端布局

| 终端 | 作用 | 是否必须 |
|---|---|---|
| T1 | Gazebo 厂房 + 机器人 + 桥接 + TF | 必须 |
| T2 | map_server + AMCL + Nav2 全部服务器 | 必须 |
| T3 | 监控（生命周期、TF、AMCL、代价地图、cmd_vel） | 必须 |
| T4 | 发导航目标 | 必须 |

### 5.3 启动命令

**T1 · 仿真**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  headless:=true use_rviz:=false \
  x_pose:=0.0 y_pose:=0.0 yaw:=0.0
```

等 `Entity creation successful`。

**T2 · Nav2 + AMCL**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_navigation.launch.py \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml
```

> 这里显式传 `map:=` 指向源码目录，避免 `install/` 里还没有新地图。若想让默认值（不传 `map`）也能用，建图后在**停掉仿真**的前提下再跑一次 `colcon build --symlink-install`，把 `maps/factory_12x10.*` 安装到 `install/ros2_demo_navigation/share/ros2_demo_navigation/maps/`。

等日志出现：

```text
Managed nodes are active
```

> 本机铁律：**不要点 RViz 的 Startup**。本方案默认不开 RViz；`autostart:=true` 已经负责激活所有生命周期节点。

**T3 · 监控**

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /behavior_server
ros2 lifecycle get /velocity_smoother
ros2 lifecycle get /collision_monitor
ros2 lifecycle get /smoother_server
ros2 lifecycle get /route_server
ros2 lifecycle get /waypoint_follower
ros2 lifecycle get /docking_server
```

期望全部 `active [3]`。

```bash
ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

**T4 · 发第一个目标**

先发近点 `entrance (2.5, 0.5)`：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.5, y: 0.5}, orientation: {w: 1.0}}}}" \
--feedback
```

期望：

- `Goal accepted`；
- `distance_remaining` 逐渐减小；
- 最后 `Result: status=4`（`SUCCEEDED`）。

再发远点 `east_aisle (10.0, 4.0)`，观察全局路径绕开东侧货架：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 10.0, y: 4.0}, orientation: {w: 1.0}}}}" \
--feedback
```

### 5.4 导航阶段的监控表

| 对象 | 命令 | 期望 | 异常时先查 |
|---|---|---|---|
| 生命周期 | `ros2 lifecycle get /amcl` 等 | 全部 `active [3]` | T2 日志、地图路径 |
| 地图 | `ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable` | 约 250×210，`resolution=0.05` | map_server、`.pgm/.yaml` 是否成对 |
| AMCL 位姿 | `ros2 topic echo /amcl_pose --qos-durability transient_local --qos-reliability reliable` | 有位置和协方差 | 机器人不动时可能没有新消息，先发目标 |
| 粒子云 | `ros2 topic hz /particlecloud`、`ros2 topic bw /particlecloud` | 有更新 | 初始位姿、地图是否匹配世界 |
| `map→odom` | `ros2 run tf2_ros tf2_echo map odom` | 机器人移动时持续变化 | AMCL 是否 active |
| 全局路径 | `ros2 topic echo /plan --once` | `nav_msgs/Path`，有 poses | planner 日志、目标是否在障碍里 |
| 全局代价地图 | `ros2 topic hz /global_costmap/costmap` | 有更新 | global_costmap 参数 |
| 局部代价地图 | `ros2 topic hz /local_costmap/costmap` | 约 5–20 Hz | local_costmap 参数 |
| 控制输出 | `ros2 topic hz /cmd_vel_nav` | 约 20 Hz | controller_server |
| 平滑输出 | `ros2 topic hz /cmd_vel_smoothed` | 约 20 Hz | velocity_smoother |
| 最终输出 | `ros2 topic hz /cmd_vel` | 约 20 Hz | collision_monitor、桥接 |
| 消息类型 | `ros2 topic info /cmd_vel -v` | `geometry_msgs/msg/Twist` | 不能是 `TwistStamped` |
| 仿真时间 | `ros2 param get /amcl use_sim_time` | `True` | 所有节点必须统一 |

### 5.5 录 bag

在发目标前开始录：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 bag record -o bags/10_factory_nav \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /particlecloud /plan \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel
```

发目标、走完、`Ctrl-C` 停录。然后：

```bash
ros2 bag info bags/10_factory_nav
```

### 5.6 导航阶段的两个必做挑战

1. **墙后目标**：发 `(10.0, 4.0)`，观察 `/plan` 是否绕过 B 货架，而不是直线穿墙。
2. **中途改目标**：机器人走一半时，直接发一个新目标。旧目标会被抢占，日志出现 `Goal preempted` / 新目标 `accepted`。

### 5.7 导航验收清单

- [ ] `/map_server`、`/amcl`、`/planner_server`、`/controller_server`、`/bt_navigator` 全部 `active [3]`
- [ ] `/map` 是厂房图，约 250×210，`resolution=0.05`
- [ ] `/amcl_pose` 有数据，协方差随移动收敛
- [ ] `map→odom` 持续更新
- [ ] `entrance (2.5, 0.5)` 返回 `status=4`
- [ ] `east_aisle (10.0, 4.0)` 能绕开货架到达
- [ ] `/cmd_vel` 类型是 `geometry_msgs/msg/Twist`
- [ ] `bags/10_factory_nav` 录制成功

---

## 6. 阶段 C · 巡检（关卡 11）

### 6.1 前置检查

阶段 B 的 Nav2 栈可以继续用；如果已经停了，重新启动。确认：

```bash
ros2 action list -t | grep navigate_to_pose
ros2 lifecycle get /amcl
```

### 6.2 终端布局

| 终端 | 作用 | 是否必须 |
|---|---|---|
| T1 | 一键启动 Gazebo + Nav2（或沿用阶段 B 的 T1/T2） | 必须 |
| T2 | 先开 `/patrol/event` echo | 必须（事件是 VOLATILE，开晚看不到） |
| T3 | 巡检客户端 | 必须 |
| T4 | 监控 / bag（可选） | 建议 |

### 6.3 启动命令

**T1 · 一键启动**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml \
  headless:=true use_rviz:=false
```

等 `Managed nodes are active`。

**T2 · 先开事件监听**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 topic echo /patrol/event std_msgs/msg/String
```

**T3 · 巡检**

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

**T4 · 录 bag（可选）**

```bash
ros2 bag record -o bags/11_factory_patrol \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event
```

### 6.4 预期日志

```text
[INFO] [patrol_client]: 已加载 7 个航点: entrance, west_aisle, north_aisle, east_aisle, central_cross, loading_dock, home
[INFO] [patrol_client]: 前往航点 entrance (2.50, 0.50, yaw=0.00)
[INFO] [patrol_client]: 剩余 1.2 m
[INFO] [patrol_client]: 到达航点 entrance，拍照
...
[INFO] [patrol_client]: 巡检完成：所有航点已处理
```

T2 应看到 7 条：

```yaml
data: photo:entrance
data: photo:west_aisle
data: photo:north_aisle
data: photo:east_aisle
data: photo:central_cross
data: photo:loading_dock
data: photo:home
```

### 6.5 失败重试与跳过（过关挑战 3）

复制一份航点文件，在中间插入一个地图外的点：

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_fail.yaml
```

编辑 `/tmp/factory_fail.yaml`，在 `north_aisle` 后面加：

```yaml
  - name: unreachable
    x: 100.0
    y: 100.0
    yaw: 0.0
```

运行：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/factory_fail.yaml
```

期望：

```text
[WARN] 导航失败（status=6）
[WARN] 航点 unreachable 第 1 次重试
[WARN] 导航失败（status=6）
[WARN] 跳过航点 unreachable: 导航失败（status=6）
[INFO] 前往航点 east_aisle ...
```

后面的点继续走，最后 `巡检完成`。

### 6.6 挑战 2 · NavigateThroughPoses

```bash
ros2 run ros2_demo_patrol patrol_through_poses --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

观察 `number_of_poses_remaining` 从 6 递减到 0，最后 `status=4`。对比：这种方式每个点之间不能插“拍照”业务，所以巡检主角仍然是 `patrol_client`。

### 6.7 单元测试

航点配置变了，但纯逻辑测试不受影响：

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

期望：

```text
15 passed
```

### 6.8 巡检验收清单

- [ ] `ros2 action list -t` 有 `/navigate_to_pose`
- [ ] `patrol_client` 走完 7 个点，日志出现 7 次“到达航点 …，拍照”
- [ ] `/patrol/event` 收到 7 条 `photo:<name>`
- [ ] 挑战 1：能说清“换真相机改 `_announce_arrival()` 的哪一行”
- [ ] 挑战 2：`patrol_through_poses` 跑完，能说出两种方式的差异
- [ ] 挑战 3：地图外航点触发“重试 1 次 → 跳过”，后面的点继续走
- [ ] `python3 -m pytest` 15 passed
- [ ] `bags/11_factory_patrol` 录制成功（如果录了）

---

## 7. 完整数据监控手册

### 7.1 一次性的“健康快照”

每进入一个新阶段，先跑这一组，确认底座没问题：

```bash
cd ~/Desktop/ros2-demo
source install/setup.zsh

# 节点 + 生命周期 + 关键话题 + /scan /odom /tf /clock /cmd_vel 频率
bash tools/health_snapshot.sh

# 雷达细节：frame_id、点数、有效点数、距离范围
python3 tools/scan_health.py

# 想指定要采频率的话题
bash tools/health_snapshot.sh /scan /odom /tf /clock /map
```

`health_snapshot.sh` 的输出顺序是：

```text
=== nodes ===
=== lifecycle ===
=== key topics ===
=== use_sim_time ===
=== rates ===
```

> `ros2 lifecycle get` 对不存在的节点会报错，脚本用 `2>/dev/null || echo '(not running)'` 兜住；这是监控脚本里唯一允许“吞掉”的错误，因为它只表示“这个节点本阶段不该在”。
>
> 频率采样：普通话题 3 秒，`/map` 6 秒（因为 SLAM 的 `map_update_interval: 5.0`）。如果 3 秒内没有数据，会打印 `(no data in 3s)`。

### 7.2 分阶段监控矩阵

| 阶段 | 看什么 | 命令 | 期望值 | 异常的第一反应 |
|---|---|---|---|---|
| 公共 | 仿真时钟 | `ros2 topic hz /clock` | ≈330 Hz（RTF≈1） | Gazebo 卡住 / 物理步长 |
| 公共 | 激光 | `ros2 topic hz /scan` | 5 Hz | 桥接 / Sensors 插件 |
| 公共 | 里程计 | `ros2 topic hz /odom` | 27.8 Hz | 差速插件 / 桥接 |
| 公共 | TF | `ros2 topic hz /tf` | 41.7 Hz（SLAM 时 91.7 Hz） | 看是哪条边断了 |
| 公共 | 时间基准 | `ros2 param get /amcl use_sim_time` | `True` | 所有节点统一 |
| A 建图 | SLAM 状态 | `ros2 lifecycle get /slam_toolbox` | `active [3]` | 看 T2 日志 |
| A 建图 | 地图频率 | `ros2 topic hz /map` | **0.2 Hz** | 正常，不是卡住 |
| A 建图 | 地图尺寸 | `ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable` | width/height 逐渐变大 | 激光全 inf / TF 断 |
| A 建图 | `map→odom` | `tf2_echo map odom` | 持续输出 | SLAM 未 active |
| B 导航 | 生命周期 | 12 个服务器 `lifecycle get` | 全部 `active [3]` | 地图路径 / 参数 |
| B 导航 | 地图 | `topic echo /map --once`（带 QoS） | 约 250×210 | `.pgm/.yaml` 不成对 |
| B 导航 | AMCL 位姿 | `topic echo /amcl_pose`（带 QoS） | 有协方差 | 初始位姿 / 地图不匹配 |
| B 导航 | 粒子云 | `topic hz /particlecloud` | 有更新 | 同上 |
| B 导航 | 全局路径 | `topic echo /plan --once` | 有 poses | 目标在障碍里 |
| B 导航 | 代价地图 | `topic hz /global_costmap/costmap`、`/local_costmap/costmap` | 有更新 | 代价地图参数 |
| B 导航 | 控制链 | `topic hz /cmd_vel_nav`、`/cmd_vel_smoothed`、`/cmd_vel` | ≈20 Hz | 看是哪一段断了 |
| B 导航 | 消息类型 | `topic info /cmd_vel -v` | `geometry_msgs/msg/Twist` | 不能是 TwistStamped |
| C 巡检 | 事件 | `topic echo /patrol/event` | 7 条 `photo:*` | 开晚了（VOLATILE） |
| C 巡检 | 动作状态 | `patrol_client` 日志 | `status=4` 或 `status=6` | 看 Nav2 日志 |
| C 巡检 | 重试 | `patrol_client` 日志 | 1 次重试后跳过 | `max_retries` 被改大 |

### 7.3 QoS 规则（本机最容易踩）

| 话题 | 正确写法 | 原因 |
|---|---|---|
| `/map` | `--qos-durability transient_local --qos-reliability reliable` | map_server / SLAM 用 latched 发布；Jazzy 的 `topic echo` 默认 best-effort，只加 durability 收不到 |
| `/amcl_pose` | 同上 | AMCL 也以 transient_local 发布 |
| `/scan` | 默认即可（best-effort） | 传感器数据 |
| `/particlecloud` | 默认即可；没输出时加 `--qos-reliability best_effort` | 传感器数据 |
| `/tf` / `/tf_static` | 默认即可 | — |

### 7.4 bag 录制矩阵

| 阶段 | 文件名 | 话题 |
|---|---|---|
| A 建图 | `bags/09_factory_mapping` | `/clock /scan /odom /tf /tf_static /map /cmd_vel` |
| B 导航 | `bags/10_factory_nav` | `/clock /scan /odom /tf /tf_static /map /amcl_pose /particlecloud /plan /cmd_vel_nav /cmd_vel_smoothed /cmd_vel` |
| C 巡检 | `bags/11_factory_patrol` | `/clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event` |

回放注意：

- **先停掉 Gazebo 和 Nav2**，否则回放的 `/clock` 会和仿真时钟打架；
- 只开 RViz 时：`ros2 bag play bags/10_factory_nav --clock`；
- 只看数据不上 RViz：`ros2 bag info` + 重新 `ros2 topic echo` 回放中的话题。

### 7.5 日志里该关注的错误模式

```bash
ros2 topic echo /rosout --field msg | grep -Ei 'error|warn|fail|timeout|extrapolat|not exist'
```

| 日志片段 | 含义 | 处理 |
|---|---|---|
| `extrapolation into the future/past` | `use_sim_time` 不一致或 TF 断了 | 所有节点统一 `true`；查 `/clock`、桥接 |
| `Fixed Frame [map] does not exist` | AMCL/SLAM 还没发 `map→odom` | 等 autostart；查生命周期 |
| `Goal preempted` | 新目标抢占了旧目标 | 正常（挑战 2） |
| `Goal aborted` / `status=6` | 规划失败或控制器失败 | 看 `/plan`、目标是否在障碍里 |
| `Message Filter dropping message` | TF 时间戳对不上 | 查 `use_sim_time`、TF 频率 |
| `Two publishers for transform map -> odom` | SLAM 和 AMCL 同时开 | 停掉一个 |
| `Timed out waiting for transform` | TF 链断 | `tf2_echo` 逐段查 |
| `Failed to load entry point 'security'` | launch_ros 可选入口 | 忽略 |
| `Insecure world writable dir /opt/homebrew` | 系统 ruby PATH 警告 | 忽略 |

---

## 8. 一页命令清单

以下命令默认 `cd ~/Desktop/ros2-demo && source install/setup.zsh`。

### 8.1 建图

```bash
# T1
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  headless:=true use_rviz:=false x_pose:=0.0 y_pose:=0.0 yaw:=0.0

# T2
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true

# T3
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.15 -p turn:=0.5 -p stamped:=false

# T4
ros2 bag record -o bags/09_factory_mapping \
  /clock /scan /odom /tf /tf_static /map /cmd_vel

# 存图
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10
```

### 8.2 导航

```bash
# T1
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  headless:=true use_rviz:=false x_pose:=0.0 y_pose:=0.0 yaw:=0.0

# T2
ros2 launch ros2_demo_bringup tb3_navigation.launch.py \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml

# T3 监控
ros2 lifecycle get /amcl
ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map odom

# T4 发目标
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.5, y: 7.5}, orientation: {w: 1.0}}}}" \
--feedback
```

### 8.3 巡检

```bash
# T1
ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml \
  headless:=true use_rviz:=false

# T2 先开事件
ros2 topic echo /patrol/event std_msgs/msg/String

# T3 巡检
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

---

## 9. 验收标准

### 9.1 阶段 A

- [ ] 厂房世界能被 `xacro` 展开，`gz sdf -k` 通过
- [ ] `/scan` 5 Hz、`base_scan`、有效点 > 300/360
- [ ] `map→odom`、`odom→base_footprint` 都能查到
- [ ] 地图约 250×210，0.05 m，四条主通道连通
- [ ] 走闭合回路能看到回环缝合
- [ ] `factory_12x10.pgm` + `.yaml` 已保存
- [ ] 7 个航点全部在空闲格

### 9.2 阶段 B

- [ ] 12 个 Nav2 生命周期节点全部 `active [3]`
- [ ] `/map` 正确加载
- [ ] `/amcl_pose` 有数据，协方差收敛
- [ ] `entrance` 和 `east_aisle` 都能到达，返回 `status=4`
- [ ] `/cmd_vel` 是 `geometry_msgs/msg/Twist`
- [ ] 墙后目标能绕路

### 9.3 阶段 C

- [ ] 7 个航点全部“到达 + 拍照”
- [ ] `/patrol/event` 7 条消息
- [ ] 地图外航点触发“重试 1 次 → 跳过”
- [ ] `patrol_through_poses` 能跑完
- [ ] `pytest` 15 passed

### 9.4 文档与提交

- [ ] `docs/troubleshooting.md` 至少新增 3 条本流程的坑
- [ ] `docs/checklist_tb3.md` 更新厂房相关项
- [ ] `git log` 有三个独立 commit：world、mapping、nav+patrol
- [ ] 不把 `frames.gv`、`bags/`、书 PDF 提交进 git

---

## 10. 风险与已知坑

| # | 风险 / 坑 | 现象 | 预防 / 解法 |
|---|---|---|---|
| 1 | 出生点不是 `(0,0)` | 地图 `origin` 偏移，AMCL `(0,0,0)` 错 | launch 显式传 `x_pose:=0 y_pose:=0 yaw:=0` |
| 2 | 先开车、后起 SLAM | `map` 原点不在出生点 | 先起 SLAM，再动车；否则重设初始位姿 |
| 3 | `turtlebot3_teleop` 发 `TwistStamped` | 车不动，终端无报错 | 用 `teleop_twist_keyboard`，`stamped:=false` |
| 4 | `use_sim_time` 不一致 | `extrapolation into the future/past` | 所有节点统一 `true` |
| 5 | `/map` echo 收不到 | 只加了 `transient_local` | 同时加 `--qos-reliability reliable` |
| 6 | AMCL 的 `/map` 不是 0.2 Hz | `ros2 topic hz /map` 没读数 | 一次性发布，用 `echo --once` |
| 7 | `/amcl_pose` 一直没输出 | 机器人站着不动，被 `update_min_d/a` 门控 | 先发一个目标让车动 |
| 8 | SLAM + AMCL 同时开 | `map→odom` 两个发布者，位置乱跳 | 阶段 A 和 B 之间必须停 SLAM |
| 9 | RViz Startup 段错误 | `nav2_container` 崩溃 | 不点；`autostart:=true` 已接管 |
| 10 | 关 RViz 窗口 = 整个 launch 退出 | Gazebo 一起退出 | 用 `Ctrl-C` 停终端；或 `use_rviz:=false` |
| 11 | `headless:=true` 小写崩上游 launch | `name 'true' is not defined` | 写 `True`/`False`；本项目 launch 已做字符串比较 |
| 12 | `ros2 run` 不转发 SIGINT | `Ctrl-C` 后节点还在 | `pkill -f ros2_demo_patrol.patrol_client` |
| 13 | `ros2 node list` 为空 | daemon 的 RMW 不一致 | `ros2 daemon stop && ros2 daemon start` |
| 14 | 东侧 1.9 m 窄通道规划失败 | 全局规划无解或贴墙 | 复制 params，把 `inflation_radius` 0.70 → 0.45 |
| 15 | 货架间隙 1.4 m 被误判为可通行 | 规划穿货架 / 卡住 | 这是设计如此；不要在货架间放航点 |
| 16 | `origin` 照抄书上的 `[0,0,0]` | 地图错位 | 以 `map_saver_cli` 生成的 yaml 为准 |
| 17 | bag 回放和仿真时钟打架 | TF 乱跳 | 回放前停 Gazebo / Nav2 |
| 18 | 地图文件 `.pgm` / `.yaml` 分家 | map_server 加载失败 | 同目录、同主文件名 |

---

## 11. 实施顺序与工作量

| 步骤 | 内容 | 预计 | 验证 |
|---|---|---|---|
| 1 | 新建 `factory_12x10.sdf.xacro`，加入 4 墙 + 6 货架 + 6 圆柱 | 1 h | `xacro` + `gz sdf -k/-p` |
| 2 | 改 `CMakeLists.txt` 和 3 个 launch 默认值，构建 | 0.5 h | `colcon build` 0 错误；`--show-args` 正常 |
| 3 | 阶段 A 建图，保存 `factory_12x10` | 2 h | `/scan` 5 Hz、地图约 250×210、航点全空闲 |
| 4 | 阶段 B 导航，发 `entrance` / `east_aisle` | 1.5 h | `status=4`、`/plan` 绕障 |
| 5 | 阶段 C 巡检 + 失败注入 + ThroughPoses | 1.5 h | 7 条事件、重试跳过、`pytest 15 passed` |
| 6 | 补 `tools/` 监控脚本、troubleshooting、checklist、commit | 1 h | 脚本可跑、文档齐全 |
| **合计** | | **约 7.5 h** | |

> **2026-12-08 进度**：第 1–6 步全部完成。静态构建 5 包 0 错误；建图、导航、巡检均实际跑通，结果见第 13.6 / 13.7 节。

**提交拆分（原子 commit）：**

1. `feat(world): 新增 12x10 厂房世界与障碍物`
2. `feat(bringup): 默认世界/地图切换到厂房`
3. `docs(mapping): 厂房建图记录与地图校验`
4. `feat(patrol): 厂房巡检航点与运行记录`

不要把这几个混在一个 commit 里；`bags/`、`frames*.gv`、书 PDF 不要提交。

---

## 12. 附录

### 12.1 地图校验脚本

> 实际实现见 `tools/map_check.py`：它支持用 `--waypoints` 从巡检 YAML 读取航点，并有 `tools/test_map_check.py` 的 4 个单元测试。下面保留一个最小版本，便于理解“PGM 像素 ↔ map 坐标”的校验原理；日常请直接用 `tools/map_check.py`。

```python
#!/usr/bin/env python3
"""检查 PGM/YAML 地图，并确认巡检航点是否在空闲格。"""
from pathlib import Path
import sys

import yaml

WAYPOINTS = [
    ('entrance', 2.5, 0.5),
    ('west_aisle', 0.1, 4.0),
    ('north_aisle', 5.5, 7.5),
    ('east_aisle', 10.0, 4.0),
    ('central_cross', 5.5, 4.0),
    ('loading_dock', 5.5, 0.5),
    ('home', 0.0, 0.0),
]


def read_pgm(path: Path):
    data = path.read_bytes()
    if not data.startswith(b'P5'):
        raise ValueError(f'{path} 不是二进制 PGM (P5)')
    idx = 2
    vals = []
    while len(vals) < 3:
        while idx < len(data) and data[idx] in b' \t\r\n':
            idx += 1
        if data[idx:idx + 1] == b'#':
            while idx < len(data) and data[idx:idx + 1] != b'\n':
                idx += 1
            continue
        start = idx
        while idx < len(data) and data[idx] not in b' \t\r\n':
            idx += 1
        vals.append(int(data[start:idx]))
    idx += 1
    width, height, maxval = vals
    return width, height, maxval, data[idx:idx + width * height]


def main(yaml_path: str) -> int:
    meta = yaml.safe_load(Path(yaml_path).read_text())
    pgm_path = Path(yaml_path).with_suffix('.pgm')
    width, height, maxval, pixels = read_pgm(pgm_path)
    total = width * height
    occupied = sum(1 for p in pixels if p < 50)
    free = sum(1 for p in pixels if p >= 250)
    unknown = total - occupied - free

    print(f'file={pgm_path}')
    print(f'size={width}x{height} maxval={maxval}')
    print(f'free={free} occupied={occupied} unknown={unknown} total={total}')
    print(f'resolution={meta["resolution"]} origin={meta["origin"]}')

    res = float(meta['resolution'])
    origin_x, origin_y = meta['origin'][0], meta['origin'][1]
    radius = max(1, int(0.3 / res))

    bad = 0
    for name, x, y in WAYPOINTS:
        mx = int((x - origin_x) / res)
        my = height - 1 - int((y - origin_y) / res)
        if not (0 <= mx < width and 0 <= my < height):
            print(f'{name:14s} OUT_OF_MAP pixel=({mx},{my})')
            bad += 1
            continue
        value = pixels[my * width + mx]
        free_n = 0
        total_n = 0
        for yy in range(max(0, my - radius), min(height, my + radius + 1)):
            for xx in range(max(0, mx - radius), min(width, mx + radius + 1)):
                total_n += 1
                if pixels[yy * width + xx] >= 250:
                    free_n += 1
        ok = value >= 250
        print(f'{name:14s} pixel=({mx},{my}) value={value} '
              f'free_in_0.3m={free_n}/{total_n} {"OK" if ok else "NOT_FREE"}')
        if not ok:
            bad += 1

    return 0 if bad == 0 else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
```

### 12.2 坐标换算

PGM 的行 0 是地图顶部（y 最大），所以：

```text
mx = int((x - origin_x) / resolution)
my = height - 1 - int((y - origin_y) / resolution)
```

反向：

```text
x = origin_x + (mx + 0.5) * resolution
y = origin_y + (height - 1 - my + 0.5) * resolution
```

### 12.3 目标点命令模板

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: <X>, y: <Y>}, orientation: {w: 1.0}}}}" \
--feedback
```

带 yaw 时，把 `orientation` 换成四元数：

```text
yaw = 0     → w=1.0
yaw = 1.57  → z=0.7071, w=0.7071
yaw = 3.14  → z=1.0, w=0.0
yaw = -1.57 → z=-0.7071, w=0.7071
```

### 12.4 巡检配置模板

```yaml
frame_id: map

waypoints:
  - name: entrance
    x: 2.5
    y: 0.5
    yaw: 0.0

  - name: west_aisle
    x: 0.1
    y: 4.0
    yaw: 1.57

  - name: north_aisle
    x: 5.5
    y: 7.5
    yaw: 3.14

  - name: east_aisle
    x: 10.0
    y: 4.0
    yaw: -1.57

  - name: central_cross
    x: 5.5
    y: 4.0
    yaw: 0.0

  - name: loading_dock
    x: 5.5
    y: 0.5
    yaw: 3.14

  - name: home
    x: 0.0
    y: 0.0
    yaw: 3.14
```

### 12.5 相关文档

- `docs/level09_plan.md` —— 建图逻辑、TF 账本、slam_toolbox 生命周期
- `docs/level10_plan.md` —— AMCL、Nav2 节点、初始位姿
- `docs/level11_plan.md` —— 巡检状态机、ActionClient、失败重试
- `docs/troubleshooting.md` —— 本机踩坑记录
- `docs/checklist_tb3.md` —— TB3 接入清单

---

## 13. 实施自测清单与结果

> **当前状态**：2026-12-08 全部自测通过。下面的命令既是复现步骤，也是本次实际执行的顺序。
> 过程中遇到并已解决两个环境问题：bash 必须 source `setup.bash`（否则 `ament_package` 缺失）；`ros2 bag record` 收到 SIGINT 不退出（脚本需 TERM/KILL 兜底）。
>
> 所有运行命令都建议用隔离的 DDS 域，避免影响你正在开的仿真：
>
> ```bash
> export ROS_DOMAIN_ID=73
> export GZ_PARTITION=ros2demo_factory_selftest
> ```
>
> 每一行命令都要在同一个终端环境里先 `source /opt/homebrew/opt/ros2-jazzy/setup.zsh` 和 `source install/setup.zsh`。

### 13.1 静态自测（不启动 Gazebo）

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

bash tools/static_selftest.sh
```

脚本依次做：

1. `colcon build --symlink-install`
2. `xacro` 展开 `factory_12x10.sdf.xacro`，`gz sdf -k` 校验
3. `py_compile` 所有新增 Python + 3 个 launch
4. `pytest tools/test_map_check.py`，期望 `4 passed`
5. 三个 launch 的 `--show-args`
6. 检查 `install/ros2_demo_bringup/share/ros2_demo_bringup/worlds/` 和 `install/ros2_demo_patrol/share/ros2_demo_patrol/config/` 里的新文件

期望最后一行：

```text
静态自测通过。
```

如果 `colcon build` 报 `worlds` 目录不存在，确认 `CMakeLists.txt` 里是：

```cmake
install(DIRECTORY launch worlds
  DESTINATION share/${PROJECT_NAME}
)
```

### 13.2 世界几何自测

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
xacro src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro headless:=true > /tmp/factory_12x10.sdf
gz sdf -k /tmp/factory_12x10.sdf

# 应能看到 wall_south / rack_a1 / pillar_c1 等名字
gz sdf -p /tmp/factory_12x10.sdf | grep -E 'name="(wall_|rack_|pillar_)'

# 模型数量：1 个 ground_plane + 4 面墙 + 6 条货架 + 6 个圆柱 = 17
gz sdf -p /tmp/factory_12x10.sdf | grep -c '<model name='
```

预期：`gz sdf -k` 无输出（成功），`grep -c` 输出 `17`。

### 13.3 建图自测

**T1 · Gazebo**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  headless:=true use_rviz:=false \
  x_pose:=0.0 y_pose:=0.0 yaw:=0.0
```

等 `Entity creation successful`。

**T2 · SLAM**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

等 `Slamtoolbox node is activating.` 和 `Registering sensor: [Custom Described Lidar]`。

**T3 · 雷达与底座的健康检查**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 lifecycle get /slam_toolbox
python3 tools/scan_health.py
bash tools/health_snapshot.sh /scan /odom /tf /clock /map
```

预期：

```text
active [3]
frame_id        = base_scan
points          = 360
valid           = 300+（厂房里几乎不可能是 0）
/scan            average rate: 5.0...
/odom            average rate: 27.8...
/tf              average rate: 41.7...
/clock           average rate: 330...
/map             (0.2 Hz；6 秒采样可能只看到 1 条)
```

**T4 · 自动走建图路线**（不接键盘）

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
python3 tools/drive_factory_loop.py --route tools/factory_loop.yaml
```

预期日志按 11 段推进，最后：

```text
建图路线完成，已停车
```

如果想手工开，改用：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.15 -p turn:=0.5 -p stamped:=false
```

**T5 · 存图与校验**

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 run nav2_map_server map_saver_cli \
  -f $HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10

cat src/ros2_demo_navigation/maps/factory_12x10.yaml

python3 tools/map_check.py \
  src/ros2_demo_navigation/maps/factory_12x10.yaml \
  --waypoints src/ros2_demo_patrol/config/factory_points.yaml
```

预期最后一行：

```text
结果：所有航点在空闲格。
```

**T6 · 停掉建图栈**

各终端 `Ctrl-C`。确认：

```bash
ps aux | grep -E 'gz sim|slam_toolbox|rviz2' | grep -v grep
```

### 13.4 导航自测

**T1 · Gazebo**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
  headless:=true use_rviz:=false \
  x_pose:=0.0 y_pose:=0.0 yaw:=0.0
```

**T2 · Nav2**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_navigation.launch.py \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml
```

**T3 · 监控**

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

for n in /map_server /amcl /planner_server /controller_server /bt_navigator /behavior_server /velocity_smoother /collision_monitor; do
  printf '%-24s ' "$n"; ros2 lifecycle get "$n"
done

ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable
ros2 topic info /cmd_vel -v
```

预期：12 个节点全部 `active [3]`；`/map` 约 250×210；`/cmd_vel` 类型是 `geometry_msgs/msg/Twist`。

**T4 · 发目标**

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.5, y: 0.5}, orientation: {w: 1.0}}}}" \
--feedback
```

预期 `Result: status=4`。再发远点：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 10.0, y: 4.0}, orientation: {w: 1.0}}}}" \
--feedback
```

预期同样 `status=4`，且 `/plan` 不穿 B 货架。

### 13.5 巡检自测

**T1 · 一键启动**

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_selftest
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  headless:=true use_rviz:=false
```

**T2 · 先开事件监听**

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 topic echo /patrol/event std_msgs/msg/String
```

**T3 · 巡检**

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

> **等 10 秒再跑。** `Managed nodes are active` 出现后，`bt_navigator` 的 action server 可能还要几秒才能接收目标；第一次自测在 active 后 5 秒启动，7 个目标全部被拒绝。等 10 秒后重跑，7 个点全部正常。

预期：T3 出现 7 次“到达航点 …，拍照”；T2 收到 7 条 `photo:*`。

**T4 · 失败注入**

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_fail.yaml
# 在 north_aisle 后插入 unreachable (100,100)
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/factory_fail.yaml
```

预期：`status=6` → 第 1 次重试 → 跳过 → 继续后面的点。

**T5 · 单元测试**

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

预期 `15 passed`。

### 13.6 自测结果回填表

| # | 项目 | 命令 / 检查 | 期望 | 实际 | 状态 |
|---|---|---|---|---|---|
| 1 | colcon build | `bash tools/static_selftest.sh` | 0 错误 | 5 packages finished [3.82s]，0 错误 | ✅ |
| 2 | 世界 SDF | `gz sdf -k` | 无报错 | `Valid.` | ✅ |
| 3 | 模型数量 | `grep -c '<model name='` | 17 | 17（ground + 4 墙 + 6 货架 + 6 圆柱） | ✅ |
| 4 | map_check 单测 | `pytest tools/test_map_check.py` | 4 passed | `4 passed in 0.01s` | ✅ |
| 5 | launch 参数 | `--show-args` × 3 | 正常 | 三个都正常 | ✅ |
| 6 | `/scan` | `scan_health.py` + `topic hz` | 5 Hz，300+ 有效点 | **5.00 Hz**，360/360 有效，min 0.917 m，max 11.910 m | ✅ |
| 7 | SLAM | `lifecycle get /slam_toolbox` | `active [3]` | `active [3]` | ✅ |
| 8 | 建图 | `map_check.py --waypoints` | 7 个 OK | 245×206 @0.05 m，空闲率 86.5%，7 个 OK | ✅ |
| 9 | Nav2 | 12 个 lifecycle | 全部 `active [3]` | 12/12 `active [3]`（2026-12-09 复核；2026-12-08 为 8/8） | ✅ |
| 10 | 近点导航 | `(2.5, 0.5)` | `status=4` | `SUCCEEDED` | ✅ |
| 11 | 远点导航 | `(10.0, 4.0)`、`(5.5, 7.5)` | `status=4` | 两个都 `SUCCEEDED` | ✅ |
| 12 | 巡检 | `patrol_client` | 7 条事件 | 7 个航点全部到达，7 条 `photo:*` 全匹配 | ✅ |
| 13 | 失败跳过 | `unreachable` | 重试 1 次后跳过 | `status=6` → 第 1 次重试 → 跳过 → 继续走完 7 个点 | ✅ |
| 14 | 巡检单测 | `pytest` | 15 passed | `15 passed in 0.02s` | ✅ |

> 2026-12-08 建图实测：地图 `factory_12x10.pgm` 49 KB，`origin [-1.053, -1.131, 0]`；空闲 43654 / 障碍 2821 / 未知 3995。自动路线 11 段全部完成（`drive_rc=0`），7 个航点全部 `OK`。
>
> 2026-12-08 导航实测：8 个 lifecycle 全部 `active [3]`；`/map` 245×206、`resolution 0.05`；`/cmd_vel` 类型 `geometry_msgs/msg/Twist`；`entrance (2.5,0.5)`、`east_aisle (10,4)`、`north_aisle (5.5,7.5)` 三个目标全部 `SUCCEEDED`；`/amcl_pose` 有位置和协方差。
>
> 2026-12-09 复核：当前 `nav2_bringup` 的 `navigation_launch.py` 为 10 个 navigation lifecycle + 2 个 localization = 12 个；上面的 8 个是 2026-12-08 当时版本的记录。
>
> 2026-12-08 巡检实测（第一次）：Nav2 `Managed nodes are active` 后 5 秒启动 `patrol_client`，7 个目标全部被拒绝；晚 1 分钟再跑就正常。原因是 `bt_navigator` 的 action server 刚上线、行为树还没完全就绪。测试脚本已改为 active 后等 10 秒，并加了“到达数必须等于 7”的硬校验；重跑后 7 个航点全部到达、7 条事件全匹配。详见 `troubleshooting.md` 第 10 条。
>
> 第 6 项的频率是单独起 Gazebo 后用 `ros2 topic hz /scan` 采的，连续三行 `average rate: 5.009 / 5.002 / 5.004`，确认是 **5 Hz**。
>
> 建图过程中的 `ros2 bag record` 收到 SIGINT 后没有退出，脚本的 `wait` 被卡住，最后手动 `kill -TERM` 才继续；这属于 bag CLI 的已知行为，不影响地图结果。详见 `troubleshooting.md` 第 8 条。
>
> `patrol_client` 被 SIGINT 关闭时，日志里会有一条 `Failed to publish log message to rosout: publisher's context is invalid`；这是 context 先关闭、异常处理里又写 rosout 导致的无害告警，不影响巡检结果。

### 13.7 最终结果汇总

| 阶段 | 实测结果 |
|---|---|
| 静态构建 | `colcon build --symlink-install`：5 packages finished，0 错误 |
| 世界 | `gz sdf -k`：`Valid.`；17 个 model（ground + 4 墙 + 6 货架 + 6 圆柱） |
| 单元测试 | `map_check` 4 passed；`ros2_demo_patrol` 15 passed |
| 建图 | 地图 245×206 @0.05 m，`origin [-1.053, -1.131, 0]`，空闲率 86.5%；自动路线 11 段全部完成；7 个航点全部 `OK` |
| 导航 | 12/12 lifecycle `active [3]`（当前版本；2026-12-08 为 8/8）；`/map` 245×206；`/cmd_vel` 为 `geometry_msgs/msg/Twist`；3 个目标全部 `SUCCEEDED`；`/amcl_pose` 有数据 |
| 巡检 | 7/7 航点到达；`/patrol/event` 7 条且 7 个名字全匹配；失败注入 `status=6 → 重试 1 次 → 跳过 → 继续`；15 个单测通过 |
| 数据监控 | `/scan` 5.00 Hz、360/360 有效；SLAM `active [3]`；`map→odom`、`odom→base_footprint` 正常；`/cmd_vel` 类型正确 |

**这次实际踩到并修掉的问题：**

1. 世界文件注释里用 `--` 分隔线会让 XML 非法 → 改成 `===`。
2. bash 里 source `setup.zsh` 导致 `ament_package` 缺失 → 静态脚本改为总是 source `setup.bash`。
3. `ros2 bag record` 收到 SIGINT 不退出，脚本 `wait` 卡住 → 手动 TERM/KILL；文档记录。
4. Nav2 刚 active 时 `bt_navigator` 会拒绝目标 → 巡检前等 10 秒；测试加“到达数必须 7”的硬校验。
5. `patrol_client` 被 SIGINT 关闭时抛 `ExternalShutdownException` → 已捕获，traceback 消失；残余的 rosout context 告警已记录为无害。

**日志位置（临时，不在仓库里）：**

- 建图：`/tmp/factory_mapping_20261208_212511/`
- 导航：`/tmp/factory_navigation_20261208_213250/`
- 巡检：`/tmp/factory_patrol_20261208_213719/`

> 地图文件已写入 `src/ros2_demo_navigation/maps/factory_12x10.pgm` + `.yaml`，是真实 SLAM 产物，不是示例数据。
