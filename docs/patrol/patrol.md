# Go2 厂房巡检流程（factory_20x15 地图）

> 状态（2026-12-15）：出生点改到东门北侧墙边的充电桩前（出生点 = 充电点），巡检点序改成绕一圈；代码、脚本、测试和本文档已同步，
> 在私有 domain、私有 Gazebo 分区里无界面端到端跑通（12 个点全部成功、回到充电点、模拟充电完成），结果见第 4 节。
> **还没有在 Gazebo 界面里确认，也没有在正式地图上跑过**：旧的正式地图已移出仓库，要你按 [建图流程](../mapping/mapping.md) 重新建图并转正，
> 照片内容、Gazebo 里的机器狗姿态、RViz 画面也需要你按第 2 节跑一遍确认，清单在第 4 节。
> 状态（2026-12-16）：新增中途模拟电量不足：默认在 `machine_nc_left` 拍完后触发（模拟电量 15% < 20%），
> 先写 `progress.json` 和事件记录进度，再返回充电点模拟充电（15% → 100%），充满后从 `machine_nw_right` 继续巡检；
> 自动测试和无界面端到端实跑已通过，还没在 Gazebo 界面里确认（见第 4 节）。
> 本文只写流程。每一步敲什么、看什么、产物在哪，都在步骤里。

一条命令自测，四个终端，六步，从空工作空间到一轮带照片和记录的巡检。

---

## 目录

0. [一页流程](#0-一页流程)
1. [开工前](#1-开工前)
2. [巡检六步](#2-巡检六步)
3. [命令速查](#3-命令速查)
4. [验收结果与待确认](#4-验收结果与待确认)
5. [排障速查](#5-排障速查)
6. [改东西时改哪里](#6-改东西时改哪里)

---

## 0. 一页流程

| 步骤 | 做什么 | 终端 | 命令（都在仓库根目录执行） | 做完的标志 |
|---|---|---|---|---|
| 0 | 自测：残留进程、构建、测试、点位检查、核心参数 | 任意 | `bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh` | 最后一行是 `自测通过` |
| 1 | 启动 Gazebo + Go2 + 地图 + Nav2 + RViz，自动体检 | T1 | `bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh` | 出现 `巡检体检通过` |
| 2 | 打开监控（可选） | T3 | `bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh` | 每 2 秒刷一行位姿 |
| 3 | 录包（可选） | T4 | `bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh` | 出现 `Recording...` |
| 4 | 巡检：逐点拍照、中途模拟电量不足返航充电、继续巡检、返航、模拟充电 | T2 | `bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh` | 打印结果表，最后一行是 `巡检结束：succeeded` 或 `巡检结束：completed_with_skips` |
| 5 | 收尾 | 各终端 | T3、T4、T1 依次按 Ctrl-C，再跑 `bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh` | `没有残留进程` |

四个终端各管一件事，全程不用再开新的：

| 终端 | 管什么 | 跑哪些脚本 |
|---|---|---|
| T1 | 地图、仿真和导航 | `01_start_sim.sh` |
| T2 | 巡检 | `02_run_patrol.sh` |
| T3 | 监控 | `03_monitor.sh` |
| T4 | 数据 | `04_record_bag.sh` |

T3 和 T4 都是可选的。不开的话，T2 加上 T1 就够了。

---

## 1. 开工前

### 1.1 自测

```bash
cd ~/Desktop/ros2-demo
bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh
```

它依次做六件事，任何一件不过都会停下来并说明原因：

1. 检查有没有上一轮留下的 Gazebo / Nav2 / 巡检进程。有就先清掉：`bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill`。
2. 构建本包和它依赖的包。
3. 跑本包的全部测试：配置与巡检点、条件判定、图像保存、记录、巡检客户端、体检、监控、launch 与脚本。
4. 跑旧包的测试，确认没被带坏。
5. 用正式地图检查每个巡检点和充电点，并把地图、机器人、点位和核心参数打印出来。
6. 检查两个 launch 的参数和安装产物。

自测不启动 Gazebo。改过本包里的任何文件之后，重跑一遍。只想重跑测试加 `--no-build`。
还没有正式地图时，自测会停在第 5 步并提示先按 [建图流程](../mapping/mapping.md) 建图，这是预期行为；
与地图有关的 2 条测试也会跳过并说明原因。

### 1.2 手动敲 ros2 命令的终端

脚本会自己配好环境。只有要手敲 `ros2 topic list` 这类命令时，先在那个终端执行：

```bash
cd ~/Desktop/ros2-demo
source src/ros2_demo_go2_mapping/config/runtime.env
```

巡检和建图用同一个私有 `ROS_DOMAIN_ID=75` 和 `GZ_PARTITION`。没执行它的终端在另一个 domain 里，看不到这里的话题和节点。

### 1.3 前提

正式地图已经转正：`src/ros2_demo_go2_mapping/maps/factory_20x15.yaml` 和它的 `.pgm` 都在。没有的话先按 [建图流程](../mapping/mapping.md) 做完。
旧的正式地图和候选地图已经移到 `~/Desktop/ros2-demo_archive/20261215_重新建图前/`，不要再用。

---

## 2. 巡检六步

### 步骤 1 · T1 启动

```bash
bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh
```

默认同时打开 Gazebo 界面和 RViz。先打印一段环境信息，然后是各进程的日志。启动内容包括：Gazebo、Go2（带前置相机）、话题桥接、`robot_state_publisher`、步态动画、地图、AMCL、Nav2、RViz 和一次自动体检。

Go2 出生在东门北侧墙边的充电点 (9.40, 2.15)，车头朝充电桩（朝向 0°），这个点就是充电点，也是巡检的出发点和终点；
位姿只写在建图包的 `config/dock.yaml` 里。地图和 odom 坐标系的原点仍是厂房中心 (0, 0)。
充电点贴墙：离充电桩正面 0.48 m、离门轨转角 0.50 m、离东墙 0.60 m，不占通道。

**做完的标志**：终端里出现体检结果，10 项全是 `[PASS]`：

```text
---------------- 巡检前体检 ----------------
[PASS] 仿真时钟：337.0 Hz（要求 ≥ 5）
[PASS] 激光雷达：frame=base_scan，360 点，有效 360（100%），9.9 Hz
[PASS] 里程计：odom → base_footprint，27.3 Hz
[PASS] 关节状态：12 个关节，27.3 Hz
[PASS] TF：map → base_scan 可以变换（AMCL、里程计、机器人模型三段 TF 都通）
[PASS] 地图：1082 × 359 格，0.05 m/格，54.1 × 18.0 m
[PASS] 相机：640 × 480，rgb8，9.9 Hz
[PASS] 定位（AMCL）：x=9.40  y=2.15  朝向 -0.0°
[PASS] Nav2 生命周期：12 个节点都是 active
[PASS] Nav2 动作服务器：/navigate_to_pose 可用
巡检体检通过（用时 7.1 s）：10 项全部正常，可以开始巡检了
```

（地图尺寸是这次实跑那张候选图的，你自己重新建的地图可能差几格，以实际输出为准。）

- **看到 `巡检体检通过` 之前不要开始巡检。** 体检最多等 90 秒，每 15 秒打一行进度；超时会列出哪几项没过和原因，这时看第 5 节。
- `create` 打印的几行 `Requesting list of world names` 是正常的。Nav2 启动时会打出一批加载插件的日志，也是正常的。
- 地图的画布比厂房大，是因为四周有没扫到的灰色边距，不是地图有问题。

RViz 是顶视图，在原来看建图的那套显示（网格、地图、机器人、TF、雷达点）之外，多了四样：红色的全局路径、蓝色的局部路径、两张半透明的代价地图、绿色的 AMCL 粒子（机器人开始移动后出现）。相机画面在左侧 Displays 面板最下面的 `Front Camera`，可以拖出来放大。

常用开关：`--headless` 不开 Gazebo 界面；`--no-rviz` 不开 RViz。带 launch 参数的写法：`01_start_sim.sh -- x_pose:=1.0`，日常巡检不要改出生点。

### 步骤 2 · T3 监控（可选）

```bash
bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh
```

巡检事件来一条打一条，另外每 2 秒刷一行位姿和进度：

```text
[15:30:01] 开始巡检：12 个点位，充电点 charger
[15:30:01] 前往第 1/12 个巡检点 machine_ne_right（machine_ne）
[15:30:01]   导航（第 1 次）→ x=5.65 y=-0.20 朝向 90°
[15:30:15] 位姿 x=4.80 y=-0.12 朝向 88.4°   成功 0  跳过 0
[15:30:17]   到点（第 1 次，用时 16.5 s）
[15:30:17]   已拍照：images/machine_ne_right.png（曝光 ×1，位姿 x=5.62 y=-0.20）
```

全部只读，不发任何指令。仿真没起来时位姿那一行显示“等待定位”。Ctrl-C 退出。

### 步骤 3 · T4 录包（可选）

必须在 T2 开始巡检之前：

```bash
bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh
```

录 `/scan /odom /tf /amcl_pose /patrol/event`，有就录 `/clock /tf_static /map /cmd_vel /joint_states /plan`，存到 `bags/go2_factory20x15_patrol_<时间戳>/`。这个终端之后被占住。

相机图像默认不录：640×480、10 Hz，约 9 MB/s，一轮下来有好几个 GB，而每个点拍下的照片本来就单独存成了 PNG。确实需要时加 `--with-camera`。

### 步骤 4 · T2 巡检

先确认 T1 已经 `巡检体检通过`，再执行：

```bash
bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh
```

它先做一次体检（最多 30 秒），通过后自动跑完整条巡检，中途不需要你操作。

**巡检怎么走。** 12 个巡检点（6 台设备各 2 个点，从主干道可到达空闲格随机抽取、各设备相对点位不同）
按配置里的顺序绕一圈，不来回折返：

- **去程**沿南侧车道 y < 0 一路向西，朝北拍北侧 3 台设备：
  `machine_ne_right → machine_ne_left → machine_nc_right → machine_nc_left → machine_nw_right → machine_nw_left`
- **西端掉头**：`machine_nw_left` 原地转向到北侧车道 y > 0
- **回程**沿北侧车道 y > 0 一路向东，朝南拍南侧 3 台设备：
  `machine_sw_left → machine_sw_right → machine_sc_left → machine_sc_right → machine_se_left → machine_se_right`
- **返航**：回到充电点 (9.40, 2.15)，模拟充电 10 秒（35% → 100%）

**中途电量不足（模拟）**：默认配置在 `machine_nc_left`（去程第 4 个点）处理完后触发一次：模拟电量 15% 低于
20% 阈值 → 写 `progress.json` 记录已完成点位、剩余点位和下一个点位 → 返回充电点模拟充电 10 秒（15% → 100%）
→ 从下一个未完成点 `machine_nw_right` 继续按原顺序巡检。已巡检点位不重复，最后一个点跑完仍按原流程返航充电。
触发点被跳过时也会照常触发；电量不足的触发点位、电量和阈值在 `config/go2_factory_20x15.yaml` 的 `low_battery` 里改，
删掉这一节就不触发。

> 点位坐标见 `config/go2_factory_20x15.yaml`；换地图/不同机器狗/切实机用 `ROS2_DEMO_SITE` 切换场地配置，
> 机器人 frame/话题放在 `robot_profile` 指向的配置里，不在巡检配置中重复（见 `docs/robot/rosdog_bringup.md`）。

每个点做四件事：

1. 导航到点。没到就再试一次，还不行就记录原因、跳过，去下一个点。
2. 等机器人停稳、等相机出一帧新图。
3. 判断巡检条件。默认配置里 `machine_nc_left` 是故意调暗的（80 lux），用来看“条件不满足 → 自动调曝光 → 重试”这一段：

   ```text
   [WARN] … 巡检条件不满足（第 1 次）：模拟光照不足：80.0 lux
   [INFO] … 调整曝光增益：1 → 1.5，重试
   [INFO] … 已拍照：images/machine_nc_left.png（曝光 ×1.5，位姿 x=-0.61 y=-0.06）
   ```

4. 把相机拍到的画面存成 PNG，记下机器人实际位姿、时间和模拟读数（温度、振动、压力）。拍照失败同样先重试一次。

到 `machine_nc_left` 拍完后，终端会多打这几行（T3 监控也能看到）：

```text
[WARN] … 电量不足（模拟）：15% < 20%，先记录进度再返回充电
[INFO] … 已记录巡检进度：已完成 4/12，剩余 8 个点，下一个 machine_nw_right（progress.json）
[INFO] … 中途返航充电：返回充电点 charger
[INFO] … 已回到充电点 charger
[INFO] … 开始充电（模拟）：电量 15%
[INFO] … 充电完成（模拟）：电量 100%
[INFO] … 继续巡检：从 machine_nw_right（第 5/12 个点）开始，剩余 8 个点
```

所有点处理完后返回充电点，模拟充电 10 秒（35% → 100%）。

**做完的标志**：T2 打印一张结果表，然后自己退出。下面是表的格式（数值是这次实跑 2026-12-15 的，以你的实际输出为准）：

```text
---------------- 巡检结果 ----------------
点位：12 个，成功 12 个，跳过 0 个
  machine_ne_right  成功  位姿 x=5.62 y=-0.20 朝向 98.5°  照片 images/machine_ne_right.png
  machine_ne_left   成功  位姿 x=4.38 y=-0.09 朝向 99.6°  照片 images/machine_ne_left.png
  …
  machine_nc_left   成功  位姿 x=-0.61 y=-0.06 朝向 100.2°  照片 images/machine_nc_left.png（曝光 ×1.5：模拟光照不足：80.0 lux）
  …
  machine_se_right  成功  位姿 x=5.59 y=0.07 朝向 -77.9°  照片 images/machine_se_right.png
中途充电：machine_nc_left 后电量不足（模拟 15% < 20%），已记录进度，返回充电点充满（15% → 100%），从 machine_nw_right 继续巡检
充电：已回到充电点并充满（模拟充电，35% → 100%）
结果目录：/Users/<你>/Desktop/ros2-demo/patrol_results/20261215_153000_123456
  照片在 images/，逐条事件在 records.jsonl，总结在 summary.json
巡检结束：succeeded
```

各点朝向比目标偏 8–12° 是正常的：共享 Nav2 参数里 `yaw_goal_tolerance` 是 0.25 rad（约 14°），进入容差就停，不再转到正对；定位没有偏。

最后一行说明这一轮的结局：

| 最后一行 | 意思 |
|---|---|
| `巡检结束：succeeded` | 12 个点全部拍成，已回到充电点并充满 |
| `巡检结束：completed_with_skips` | 跑完了，但有点位被跳过。原因在结果表和 `summary.json` 里 |
| `巡检结束：charge_failed` | 点位处理完了，但没能回到充电点，没有充电 |
| `巡检结束：recharge_failed` | 中途电量不足返航充电失败，剩余点位没有巡检；剩余点位在 `progress.json` 和 `summary.json` 的 `recharge` 里 |
| `巡检结束：failed` | 一开始就没跑起来（比如 Nav2 没起来）。上面有一行 `巡检中止：` 写了原因 |
| `巡检结束：interrupted` | 你按了 Ctrl-C。已拍的照片和记录都保存了，充电没有进行 |

**中途按 Ctrl-C**：取消当前导航目标，保存已有的照片和记录后退出，退出码 130。再按一次会立刻强制退出。

**结果目录**在 `patrol_results/<时间戳>/`：

```text
images/<点位名>.png    每个点拍下的照片；跳过的点没有文件
records.jsonl          逐条事件，每行一个 JSON：到点、条件不满足、调曝光、拍照、跳过、电量不足、进度、返航充电、继续巡检、返航、充电
summary.json           总结：每个点的结果、实际位姿、照片路径、模拟读数、最终充电结果、中途充电结果（recharge）
progress.json          中途电量不足时写下的进度检查点：已完成点位、剩余点位、下一个点位、电量和阶段（recharging → resumed）
```

```bash
ls patrol_results/<时间戳>/images
open patrol_results/<时间戳>/images/machine_ne_right.png
```

模拟读数在 `summary.json` 的 `measurements` 里，都带着 `"simulated": true`，它们不是真实传感器数据。

**想亲眼看“跳过”**：把 `src/ros2_demo_go2_patrol/config/go2_factory_20x15.yaml` 里某个点的 `simulated_light_lux` 改成 `20.0`（最大曝光也补不到），重跑一遍。日志里会是“光照不足 → 调到最大曝光重试 → 仍不满足 → 跳过”。看完改回去。

**想改中途电量不足**：改 `config/go2_factory_20x15.yaml` 的 `low_battery`：`after_waypoint` 指定触发点位
（必须是巡检点且不能是最后一个），`battery_percent` 和 `threshold_percent` 指定模拟电量和阈值
（必须 `battery_percent < threshold_percent`）；删掉这一节就不触发。改完跑 `00_selftest.sh --no-build`。

### 步骤 5 · 收尾

1. T3、T4 按 Ctrl-C。T4 停录后会自动检查 bag，打印 `bag 可用` 或 `bag 不完整`。
2. T2 正常会自己退出；还在跑就按 Ctrl-C。
3. T1 按 Ctrl-C，停掉 Gazebo、Nav2、RViz。
4. 任意终端：

   ```bash
   bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh
   ```

   打印 `没有残留进程` 才算收尾完成。有残留就加 `--kill` 停掉，再查一遍。

`patrol_results/` 和 `bags/` 不会自动清理，占地方时手动删旧的。

---

## 3. 命令速查

脚本都在 `src/ros2_demo_go2_patrol/scripts/` 下，在仓库根目录执行。每个脚本加 `--help` 看完整用法。

```bash
# 0 自测
bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh

# 1 T1 启动（Gazebo 界面 + RViz + 地图 + Nav2 + 自动体检）
bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh

# 2 T3 监控
bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh

# 3 T4 录包，Ctrl-C 停录并自动检查
bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh

# 4 T2 巡检
bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh

# 5 收尾
bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh
```

单独排查某一层时不用 `01_start_sim.sh`，直接起 launch：

```bash
ros2 launch ros2_demo_go2_mapping sim.launch.py                        # 只有仿真：Gazebo + Go2 + 桥接 + TF
ros2 launch ros2_demo_go2_patrol navigation.launch.py                  # 只有导航层：地图 + AMCL + Nav2
ros2 launch ros2_demo_go2_patrol patrol.launch.py                      # 一键 = 上面两个 + RViz + 体检
```

`--show-args` 看参数：`ros2 launch ros2_demo_go2_patrol patrol.launch.py --show-args`。

---

## 4. 验收结果与待确认

2026-12-15 出生点改到充电点、巡检点序改成绕一圈后，自动测试通过；并在私有 domain、私有 Gazebo 分区里无界面实跑了一遍（不手动补全，用当天新建的候选地图，产物都在 `/tmp`，没有写进仓库）：

1. **自动化测试**：建图包自测通过（本包 371 条、旧包 43 条回归）；巡检包 204 条测试通过或按设计跳过（没有正式地图时 202 条通过、2 条与地图有关的用例跳过并说明原因）。
2. **点位**：用候选地图（1082 × 359 格）检查，12 个巡检点和充电点都在空闲格上。充电点贴墙：离充电桩正面 0.48 m、门轨转角 0.50 m、东墙 0.60 m（测试要求离最近障碍 ≥ 0.40 m）。
3. **启动体检**：10 项全过（7.1 s）；AMCL 初始位姿 (9.40, 2.15, 0°)，Nav2 的 12 个节点都是 active。
4. **巡检**：12 个点全部成功、0 个跳过，按配置点序各到达一次；`machine_nc_left` 走了一次“光照不足 → 曝光 ×1.5 → 重试”的流程；回到充电点并充满（模拟充电 35% → 100%），全程 2.7 分钟；单次导航最长 15.9 s。
5. **路线没有重走**：里程计轨迹总长 33.74 m，按点序连目标点的最短折线是 31.65 m（多 6.6%，是转弯和进出充电点的弧线）；去程 96.4% 的路程朝西、回程 95.4% 朝东；去程在 y 负侧、回程在 y 正侧，两趟横向分开约 0.21 m，只在西端掉头一次。
6. **定位**：到各点时 AMCL 朝向修正都在 ±1.6° 以内。各点实际朝向比目标偏 8–12°，是共享 Nav2 参数 `yaw_goal_tolerance = 0.25 rad`（约 14°）到点即停的原有容差，不是定位偏了，也和这次改动无关。

2026-12-16 新增中途模拟电量不足（`machine_nc_left` 后 15% < 20% → 记录进度 → 返回充电点模拟充电 15% → 100% →
从 `machine_nw_right` 继续）：自动测试通过（巡检包 251 条，含假 Nav2 的完整中途充电流程：事件顺序、`progress.json`、
`summary.recharge`、触发点被跳过、返航失败、充电中断）；并在私有 domain、私有 Gazebo 分区里无界面实跑了一遍
（默认配置，产物在 `/tmp/go2_e2e_results/`，没有写进仓库）：`machine_nc_left` 后触发 1 次，`progress.json` 记录
4/12 已完成、剩余 8 个点，返回充电点用时 25.7 s，模拟充电 15% → 100%（10 s），从 `machine_nw_right` 继续，
12 个点全部成功、0 跳过，最后仍返航充电（35% → 100%），`巡检结束：succeeded`。**还没在 Gazebo 界面里确认**，见下表。

这次实跑的产物（候选地图、录包、日志、照片、记录）都在 `/tmp` 下，没有写进仓库：**正式地图还没有，要你按 [建图流程](../mapping/mapping.md) 亲手建并转正**。旧的正式地图和候选地图已归档在 `~/Desktop/ros2-demo_archive/20261215_重新建图前/`。

仍需人工确认，不能当成已通过：

| 要确认的 | 怎么看 | 合格的样子 |
|---|---|---|
| 照片拍到了设备 | 打开结果目录 `images/` 里的 PNG | 每张正对设备正面，看得到操作面板；`machine_nc_left` 那张偏亮（曝光 ×1.5） |
| 机器狗的姿态 | Gazebo 界面 | 迈步正常，不漂移，不卡在充电桩或墙边；出生时车头朝充电桩，离桩约 15 cm |
| RViz | 窗口 | 看得到机器人、地图、路径、代价地图、相机画面；一开到位姿在充电点 (9.40, 2.15) |
| 正式跑一轮 | 按第 2 节，用你亲手建并转正的地图 | 体检通过；12 个点成功、回到充电点、模拟充电完成 |
| 中途电量不足流程 | T2/T3 日志、结果目录 `progress.json` 和 `summary.json` 的 `recharge` | `machine_nc_left` 后出现“电量不足 → 记录进度 → 返回充电点充到 100% → 继续巡检”，从 `machine_nw_right` 接着跑，12 个点都成功 |

---

## 5. 排障速查

| 现象 | 先看哪里 | 处理 |
|---|---|---|
| 自测或 T1 第 1 步报上一轮的进程还在 | 它列出的进程 | `05_cleanup.sh --kill`，再重跑。以前跑 TB3 留下的 Nav2 节点也算残留 |
| 自测停在第 5 步，报找不到正式地图 | 那一行里的地图路径 | 正常：旧地图已移出仓库。先按 [建图流程](../mapping/mapping.md) 建图并转正，再跑自测 |
| 体检某一项是 `[FAIL]` | 那一行后面写的原因 | 没收到某个话题：看 T1 日志里对应的进程有没有报错；TF 变换不了：多半是 AMCL 还没发 `map→odom`，等几秒再跑一次 `02_run_patrol.sh`（它会重新体检） |
| `Nav2 生命周期` 没过，写着哪些节点还不是 active | T1 日志里 `lifecycle_manager` 的报错 | 多半是参数文件有问题，或某个节点启动即退；按它上面的报错处理 |
| 体检一直是 `0/10 项通过` | Gazebo 起来了没有 | 看 T1 日志里 `gz_server` 的报错；首次加载世界会慢一些 |
| T2 打印 `巡检中止`，原因是一直等不到 `/navigate_to_pose` | T1 的体检过了没有 | Nav2 没起来。回到步骤 1 |
| 所有点都被跳过，原因里有“没有可用的相机图像” | T1 日志里 `go2_bridge` 和 Sensors 的报错 | 相机没出图。手敲 `ros2 topic hz /front_camera/image_raw` 看有没有数据 |
| 点被跳过，原因里有“导航超时” | 机器人在 Gazebo 里是不是卡住了 | 通道被挡就清掉；只是走得慢，把 `retry.navigation_timeout_s` 调大 |
| 点被跳过，原因里有“机器人尚未停稳” | 里程计速度 | 机器人到点后还在晃：把 `capture.stable_linear_speed_mps`、`stable_angular_speed_rps` 稍微放宽 |
| 调曝光之后仍然“模拟光照不足” | 这个点的 `simulated_light_lux` | 最大曝光也补不到。把它的光照调到 60 lux 以上，或者接受它被跳过 |
| 最后一行是 `charge_failed` | 结果表和 `return_failed` 那一行 | 没能回到充电点 (9.40, 2.15)。看路径上有没有东西挡着，重跑一轮 |
| 最后一行是 `recharge_failed` | 结果表的中途充电行和 `summary.json` 的 `recharge` | 中途电量不足返航充电点失败，剩余点位没巡检。看 `recharge.reason` 和 `progress.json` 的 `remaining`，解决后重跑一轮 |
| 启动时报 `low_battery` 配置错误 | 那一行里的字段名 | `after_waypoint` 必须在 `waypoints` 里且不能是最后一个；`battery_percent < threshold_percent`；必须配置充电点且 `charging.mode: simulated`。改完跑 `00_selftest.sh --no-build` |
| `巡检没有启动：航点文件不存在` 或 `包含未知字段` | 那一行里的文件和字段名 | 配置文件路径写错，或者字段名拼错了；改完跑 `00_selftest.sh --no-build` |
| T2 说已经有一个巡检客户端在运行 | 另一个终端 | 等它结束，或在那里按 Ctrl-C |
| 按 Ctrl-C 后退出码是 130，`summary.json` 里是 `interrupted` | — | 正常：这是中断的记录方式 |
| `ros2 node list` 是空的，或报 `Node not found` | 这个终端是否 source 过 `runtime.env` | 先 source；还不行就 `ros2 daemon stop`，下一条 `ros2` 命令会自动重新拉起 |
| `04_record_bag.sh` 结束后打印 `bag 不完整` | 哪个话题是 0 条 | 录包时仿真、Nav2 或巡检没在跑，或 domain 不一致；这次的数据不能用来复盘 |
| 录包时报 `/particle_cloud has more than one type associated` | RViz 是否还在用旧的 `patrol.rviz`（`rviz_default_plugins/PoseArray` 订阅了 `/particle_cloud`） | 重启 T1 让更新后的 RViz 配置生效；新版粒子云显示用 `nav2_rviz_plugins/ParticleCloud` |
| `05_cleanup.sh` 报有残留 | 它列出的进程 | `--kill`；8 秒没退会自动改发 SIGTERM，还不行再 `--kill --force` |

本节没列到的现象，先查 [troubleshooting.md](../troubleshooting.md)。

---

## 6. 改东西时改哪里

| 想改什么 | 改哪个文件 | 改完要做什么 |
|---|---|---|
| 换机器人/地图/仿真真机 | 新建或修改 site（`ros2_demo_robot_profile/config/sites/*.yaml` 或 `ros2_demo_rosdog_bringup/config/site.yaml`），用环境变量 `ROS2_DEMO_SITE` 指定 | 看 `docs/robot/rosdog_bringup.md` |
| 机器人 frame、话题、限速、充电方式 | 对应机器人 profile（`ros2_demo_robot_profile/config/go2_sim.yaml` 或 `ros2_demo_rosdog_bringup/config/robot.yaml`） | `00_selftest.sh` |
| 巡检点位、每个点的模拟光照 | `config/go2_factory_20x15.yaml`（`robot_profile` 已指向 `go2_sim`） | `00_selftest.sh --no-build`。测试会用正式地图检查每个点是否在空闲格 |
| 重试次数、各超时、停稳判定、光照范围、曝光范围、充电时长、结果目录 | 同上 | 同上 |
| 中途电量不足触发点位、模拟电量、阈值 | 同上（`low_battery` 小节；删掉就不触发） | `00_selftest.sh --no-build` |
| 增删配置字段 | `ros2_demo_go2_patrol/patrol_config.py` | `00_selftest.sh` |
| 巡检条件怎么判、曝光怎么调 | `ros2_demo_go2_patrol/conditions.py` | 同上 |
| 导航的重试和超时 | `ros2_demo_go2_patrol/navigation.py` | 同上 |
| 每个点的流程、事件和结果表的内容 | `ros2_demo_go2_patrol/patrol_client.py`、`reporting.py` | 同上 |
| 体检的通过条件 | `ros2_demo_go2_patrol/patrol_preflight.py`。时钟、雷达、里程计、关节四项的规则在建图包的 `check_rules.py` | 同上 |
| 监控显示什么 | `ros2_demo_go2_patrol/patrol_monitor.py`、`reporting.py` | 同上 |
| 自测时打印的参数摘要 | `ros2_demo_go2_patrol/config_summary.py` | 同上 |
| RViz 显示 | `rviz/patrol.rviz` | 同上 |
| Nav2 参数 | 共享的 `ros2_demo_navigation/config/nav2_params.yaml`；只和 Go2 有关的 5 个值在 `launch/navigation.launch.py` 里改写 | 同上 |
| 一键启动的内容 | `launch/patrol.launch.py` | 同上 |
| 相机参数 | 建图包的 `urdf/go2_mapping.urdf.xacro` 和 `config/go2_bridge.yaml` | 同上 |
| domain、Gazebo 分区、ROS 安装位置 | 建图包的 `config/runtime.env` | 不用构建 |

路径没写全的都相对 `src/ros2_demo_go2_patrol/`。`launch/`、`config/`、`rviz/`、`scripts/` 里的文件是安装之后才被用到的，改完要重新构建；`00_selftest.sh` 会代劳。

本包用到的现成东西（不在本包里）：建图包的仿真 launch、世界、Go2 模型、体检判定规则；`ros2_demo_patrol` 的配置错误类型、四元数转换和航点转位姿；`ros2_demo_navigation` 的 Nav2 参数文件；`nav2_bringup` 的启动文件；`nav2_rviz_plugins` 的粒子云显示；`tools/map_check.py` 检查地图和点位。
