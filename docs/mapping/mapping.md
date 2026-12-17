# Go2 厂房建图流程（20 m × 15 m）

> 状态（2026-12-15）：出生点改到东门北侧墙边的充电桩前，SLAM 换了两个参数来消除重影，两条自动路线相应重排；
> 旧的正式地图和候选地图已移出仓库，可以从头重新建图。代码、脚本、测试和本文档已同步，无界面端到端跑通，结果见第 4 节。
> RViz 实际画面、充电桩在 Gazebo 界面里的样子、手动方向键方向和松开停车，仍需人工确认。
> 本文只写流程。每一步敲什么、看什么、产物在哪，都在步骤里。

一条命令自测，四个终端，七步，从空工作空间到一张转正的地图。

---

## 目录

0. [一页流程](#0-一页流程)
1. [开工前](#1-开工前)
2. [建图七步](#2-建图七步)
3. [命令速查](#3-命令速查)
4. [验收结果与待确认](#4-验收结果与待确认)
5. [排障速查](#5-排障速查)
6. [改东西时改哪里](#6-改东西时改哪里)

---

## 0. 一页流程

| 步骤 | 做什么 | 终端 | 命令（都在仓库根目录执行） | 做完的标志 |
|---|---|---|---|---|
| 0 | 自测：残留进程、构建、测试 | 任意 | `bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh` | 最后一行是 `自测通过` |
| 1 | 启动 Gazebo + Go2 + SLAM + RViz，自动体检 | T1 | `bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh` | 出现 `体检通过` |
| 2 | 开录 bag | T3 | `bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh` | 出现 `Recording...` |
| 3 | 打开监控（可选） | T4 | `bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh live` | 每 2 秒刷一行位姿 |
| 4 | 走图：自动两圈，再手动补全 | T2 | `bash src/ros2_demo_go2_mapping/scripts/04_drive.sh all` | 两次 `建图路线完成，已停车`，遥控已退出 |
| 5 | 存候选地图并检查 | T3 或 T4 | `bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh` | `候选地图已保存并通过文件检查` |
| 6 | 人工验收（转成 PNG 看图），通过后转正 | 同上 | `bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --promote` | `已转正` |
| 7 | 收尾 | 各终端 | T3、T1 依次按 Ctrl-C，再跑 `bash src/ros2_demo_go2_mapping/scripts/07_cleanup.sh` | `没有残留进程` |

四个终端各管一件事，全程不用再开新的：

| 终端 | 管什么 | 跑哪些脚本 |
|---|---|---|
| T1 | 地图和仿真 | `01_start_sim.sh` |
| T2 | 走图（以后的巡检也放这里） | `04_drive.sh` |
| T3 | 数据 | `03_record_bag.sh`、`05_save_map.sh` |
| T4 | 服务和话题监控 | `06_monitor.sh`、`02_pre_drive_check.sh` |

录包会占住 T3，所以存图可以在 T4 做；不开监控的话，T3 和 T4 合成一个。

---

## 1. 开工前

### 1.1 自测

```bash
cd ~/Desktop/ros2-demo
bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh
```

它依次做五件事，任何一件不过都会停下来并说明原因：

1. 检查有没有上一轮留下的 Gazebo / ROS 进程。有就先清掉：`bash src/ros2_demo_go2_mapping/scripts/07_cleanup.sh --kill`。
2. 构建本包和它依赖的 `ros2_demo_description`、`ros2_demo_mapping`。
3. 跑本包的测试：厂房布局、充电桩与出生点、Go2 模型、体检节点、地图转正、脚本。
4. 跑上面两个旧包的测试，确认没被带坏。
5. 检查三个 launch 的参数和安装产物。

改过本包里的任何文件之后，重跑一遍。只想重跑测试加 `--no-build`。

### 1.2 手动敲 ros2 命令的终端

脚本会自己配好环境。只有要手敲 `ros2 topic list` 这类命令时，先在那个终端执行：

```bash
cd ~/Desktop/ros2-demo
source src/ros2_demo_go2_mapping/config/runtime.env
```

这一行除了加载 ROS 和工作空间，还设了本项目私有的 `ROS_DOMAIN_ID=75` 和 `GZ_PARTITION`。没执行它的终端在另一个 domain 里，看不到这里的话题和节点。

---

## 2. 建图七步

### 步骤 1 · T1 启动

```bash
bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh
```

默认同时打开 Gazebo 界面和 RViz。先打印一段环境信息（出生点坐标就在这一段里），然后是各进程的日志。启动内容包括：Gazebo、Go2、话题桥接、`robot_state_publisher`、`slam_toolbox`、RViz、步态动画和一次自动体检。

Go2 出生在东门北侧墙边的充电桩前，坐标 (9.40, 2.15)，车头朝充电桩。这个点同时是充电点，也是以后巡检的出发点和终点，位姿只写在 `src/ros2_demo_go2_mapping/config/dock.yaml` 里，不要改。odom 和 map 坐标系的原点仍是厂房中心，所以建出来的地图还是以厂房中心为原点，厂房主体左右、上下对称（充电桩是唯一例外）。

**做完的标志**：终端里出现体检结果，7 项全是 `[PASS]`：

```text
---------------- 动车前体检 ----------------
[PASS] 仿真时钟：… Hz
[PASS] 激光雷达：frame=base_scan，360 点，…
[PASS] 里程计：odom → base_footprint，…
[PASS] 关节状态：12 个关节，…
[PASS] TF：map → base_scan 可以变换…
[PASS] 地图：… 格，0.05 m/格，…
[PASS] SLAM：/slam_toolbox 状态 active
体检通过（用时 … s）：7 项全部正常，可以动车了
```

- **看到 `体检通过（用时` 这一行之前不要动车。**（启动横幅里也有一句“看到体检通过再动车”，那只是提示。）体检最多等 90 秒，每 15 秒打一行进度；超时会列出哪几项没过和原因，这时看第 5 节。
- `create` 打印的几行 `Requesting list of world names` 是正常的。
- RViz 刚打开时报 `Fixed Frame [map] does not exist` 是正常的，SLAM 一起来自动消失，不要改 Fixed Frame。
- macOS 上 RViz 可能报告 `indexed_8bit_image` GLSL sampler 链接错误。这条日志本身不能证明地图不可见，必须看实际画面，见第 4 节。

常用开关：`--headless` 不开 Gazebo 界面；`--no-rviz` 不开 RViz；`--sim-only` 只起仿真（排障用）。带 launch 参数的写法：`01_start_sim.sh -- check_timeout:=120.0`。日常建图不要改出生点。

### 步骤 2 · T3 开录

必须在动车之前。

```bash
bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh
```

录 `/clock /scan /odom /tf /tf_static /map /cmd_vel /joint_states`，存到 `bags/go2_factory20x15_mapping_<时间戳>/`。这个终端之后被占住。

### 步骤 3 · T4 监控（可选）

```bash
bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh live
```

每 2 秒刷一行 `位姿 x= y= 朝向` 和 `速度`。一开头位姿应该是充电点 (9.40, 2.15)、朝向 0°。其它用法：

| 想看什么 | 命令 |
|---|---|
| 节点、生命周期、各话题频率的一次性快照 | `06_monitor.sh`（或 `06_monitor.sh snapshot`） |
| 有哪些节点、话题、服务，各自是什么类型 | `06_monitor.sh services` |
| 只看一次位姿 | `06_monitor.sh pose` |
| 再做一次体检 | `02_pre_drive_check.sh` |

全部只读，不发任何指令。

### 步骤 4 · T2 走图

先确认 T1 已经 `体检通过`，再执行：

```bash
bash src/ros2_demo_go2_mapping/scripts/04_drive.sh all
```

`all` 是一条命令走完全程：先跑自动路线①，再跑自动路线②，最后进入方向键遥控。不想一次走完可以选别的：

| 命令 | 做什么 | 用时 |
|---|---|---|
| `04_drive.sh auto` | 自动路线①：外圈主回环，先沿主干道到西门，贴墙绕厂房一圈，再沿主干道回来。约 105 m | 实测约 7.7 分钟 |
| `04_drive.sh inner` | 自动路线②：设备之间和设备背面的“日”字，约 43 m | 实测约 3.5 分钟 |
| `04_drive.sh all` | 路线① + 路线② + 手动补全 | 约 11 分钟 + 手动 |
| `04_drive.sh manual` | 只手动遥控 | 自己掌握 |
| `04_drive.sh` | 出菜单选 | — |

**自动路线**：两条都从充电点（出生点）出发、回到充电点，停回原位、车头仍朝充电桩。各 19 段，第一段都是在充电点原地转向，最后一段转回车头朝充电桩。路线上离任何障碍至少 0.45 m（测试里逐点检查过）；最窄的一段是路线①贴东墙经过充电桩门口，离充电桩 0.48 m。

- 成功：打印 `建图路线完成，已停车`，自己退出，接着跑下一条。
- 卡住：打印 `第 N/M 段超时 (300s)，已停车`，脚本退出。对照 `config/route_factory_20x15*.yaml` 里第 N 段，看那条通道里有什么。

**为什么两条路线都要回到充电点**：SLAM 的扫描匹配会一点点累积位姿漂移。回到走过的地方时，它拿新扫描和旧节点重新对齐，把漂移修正掉。所以路线最后一段不要省，也不要中途改路线。

**Go2 的运动和迈步是分开的**：机身由下方两个看不见的驱动轮带动，`gait_anim` 按 `/odom` 速度给 12 个关节发目标，前进和转向时做对角小跑，停下回站姿。腿不受力，迈步只是外观动画。`/odom` 和 `odom→base_footprint` 来自 Gazebo 的机身真实位姿，不用容易在原地转向时打滑的轮速积分。

**手动遥控**：自动路线跑完后自动进入，也可以用 `manual` 单独进。

| 按键 | 动作 |
|---|---|
| ↑ | 前进 |
| ↓ | 后退 |
| ← | 原地左转 |
| → | 原地右转 |
| 空格或其它任意键 | 立即停 |
| Ctrl-C | 停车并退出 |

按住才走，松开约 0.6 秒停车。遥控窗口要有点击过、有焦点。

去把还是灰色的地方走白：办公桌后面、货架和外墙之间、各处小物品旁边。**RViz 里灰色 = 未知，不是空闲**；红色点是雷达实时看到的障碍物。地图每 5 秒才更新一次，停稳后等 5–10 秒再判断补没补上。

回走过的地方时留意：墙线重新重合、没有错位；快速转身后没有重影。

自动路线和手动遥控不要同时开，脚本会检查并拒绝后启动的那个。

### 步骤 5 · 存候选地图

遥控退出（或按过空格）之后，在 T3 或 T4 执行：

```bash
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh
```

它先确认没有遥控或自动路线在跑，做一遍体检（和步骤 1 相同的 7 项；不通过就带着原因退出，不会去存），等 8 秒让最后一帧扫描进入地图，然后存到：

```text
src/ros2_demo_go2_mapping/maps/candidates/<时间戳>/factory_20x15.pgm
src/ros2_demo_go2_mapping/maps/candidates/<时间戳>/factory_20x15.yaml
```

存完自动跑 `tools/map_check.py` 检查文件，并打印转正要用的命令。这时候**还没有**动正式地图。

候选地图是直接用最终文件名保存的，不要改它的文件名：YAML 里记着 pgm 的名字，改名后 `map_server` 加载不了。

### 步骤 6 · 人工验收，通过后转正

**1. 打开地图。** macOS 的“预览”打不开 `.pgm`，先用系统自带的 `sips` 转成 PNG（`<时间戳>` 是步骤 5 那个目录名）：

```bash
cd src/ros2_demo_go2_mapping/maps/candidates/<时间戳>
sips -s format png factory_20x15.pgm --out factory_20x15.png
open factory_20x15.png
```

白 = 能走，黑 = 障碍，灰 = 没扫到。

**2. 对照四项检查。**

| 检查 | 合格的样子 |
|---|---|
| 轮廓 | 有效黑、白像素围成大约 20×15 的长方形；左右两面墙正中各有一小段缺口（大门）；东墙大门的北侧贴着墙有一个小凸起（充电桩） |
| 布局 | 中间上下各 3 个大黑块（共 6 台设备）；最左、最右各两条竖向长条（货架）；设备旁有细线（办公桌）和小黑点（椅子）；除了充电桩，左右、上下对称 |
| 连通 | 正中间一条白色通道从左门通到右门，没有被黑线截断 |
| 质量 | 黑线是清楚的单线，粗 1–2 格，没有重影、错位；通道上没有成片的灰色 |

画布可能比 20×15 大很多。只要多出来的部分是灰色未知边距、有效黑白区域仍符合厂房尺寸，就不是地图拉宽；不要用整张 PNG 的外框判断厂房大小。

重影的样子：同一面墙出现两条平行的黑线（相隔 2–5 格），或者一段墙线比别处粗一倍。

**3. 判定。**

| 结果 | 怎么做 |
|---|---|
| 四项都合格 | 转正，用下面的命令 |
| 有灰色没扫到 | 回步骤 4 用遥控补扫，再存一份新的候选 |
| 墙线重影或通道被截断 | 这张不要。先跑一遍 `00_selftest.sh` 确认 SLAM 参数没被改掉，再回步骤 4 把两条自动路线完整重走，存一份新的候选 |

转正：

```bash
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --promote <时间戳>
```

时间戳不写则取最新的一份候选。

- 第一次建图：候选直接成为正式地图 `maps/factory_20x15.pgm` 和 `.yaml`。
- 已经有正式地图：先把旧的备份到 `maps/backup/<时间戳>/`，再替换。
- 同一份候选不会转正两次，避免覆盖当时备份的旧图。

2026-12-14 那张有重影的旧图没有删，归档在 `~/Desktop/ros2-demo_archive/20261215_重新建图前/maps/`，不建议再用。

不符合就回到步骤 4 重走，再存一份新的候选。转正后想换回某一份旧图：

```bash
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --list                    # 看有哪些候选和备份
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --rollback <备份的时间戳>
```

`--list`、`--promote`、`--rollback` 只做文件操作，仿真停了也能用。

### 步骤 7 · 收尾

1. T3 按 Ctrl-C 停录。脚本自动执行 `ros2 bag info`，逐个话题检查消息数，最后打印 `bag 可用` 或 `bag 不完整`。
2. T4 的监控按 Ctrl-C。
3. T1 按 Ctrl-C，停掉 Gazebo、SLAM、RViz。
4. 任意终端：

   ```bash
   bash src/ros2_demo_go2_mapping/scripts/07_cleanup.sh
   ```

   打印 `没有残留进程` 才算收尾完成。有残留就加 `--kill` 停掉，再查一遍。

---

## 3. 命令速查

脚本都在 `src/ros2_demo_go2_mapping/scripts/` 下，在仓库根目录执行。每个脚本加 `--help` 看完整用法。

```bash
# 0 自测
bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh

# 1 T1 启动（Gazebo 界面 + RViz + SLAM + 自动体检）
bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh

# 2 T3 录包，Ctrl-C 停录并自动检查
bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh

# 3 T4 监控
bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh live

# 4 T2 走图
bash src/ros2_demo_go2_mapping/scripts/04_drive.sh all

# 5 存候选地图
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh

# 6 转正 / 回退 / 列出
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --promote
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --rollback <时间戳>
bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --list

# 再做一次体检
bash src/ros2_demo_go2_mapping/scripts/02_pre_drive_check.sh

# 7 收尾
bash src/ros2_demo_go2_mapping/scripts/07_cleanup.sh
```

单独排查某一层时不用 `01_start_sim.sh`，直接起 launch：

```bash
ros2 launch ros2_demo_go2_mapping sim.launch.py       # 只有仿真：Gazebo + Go2 + 桥接 + TF
ros2 launch ros2_demo_go2_mapping slam.launch.py      # 只有 SLAM
ros2 launch ros2_demo_go2_mapping mapping.launch.py   # 一键 = 上面两个 + RViz + 体检
```

`--show-args` 看参数：`ros2 launch ros2_demo_go2_mapping mapping.launch.py --show-args`。

---

## 4. 验收结果与待确认

2026-12-15 改完出生点、路线和 SLAM 参数后，在私有 domain、私有 Gazebo 分区里无界面实跑了一遍（不手动补全），结果如下：

1. **自动化测试**：本包 371 条、两个旧包 43 条通过，3 包构建成功；新出生点上体检 7 项全过。
2. **两条自动路线**：都从充电点出发，19 段全部走完，没有路段超时。路线① 7.7 分钟，停回 (9.46, 2.16)；路线② 3.5 分钟，停回 (9.45, 2.17)；朝向都是 0°，车头朝充电桩。
3. **SLAM 位姿漂移**：和真值里程计比，全程朝向误差不超过 0.7°，位置误差不超过 0.105 m；结束时 0.05°、0.015 m。旧参数下最大是 2.97°、0.189 m。
4. **候选地图**：和真实墙面对比（把之前录包里的雷达扫描按真实位姿摆出来当作真实墙面），偏离真实墙面超过 10 cm 的墙像素占 0.0%，和真实墙面重合 100%，裸墙段厚达 3 格以上的占 6.4%，充电桩在图里。旧地图这三项是 24.4%、86%、21%。墙线是单线。

这次实跑的产物（候选图、录包、日志）都在 `/tmp` 下，没有写进仓库：**正式地图还没有，要你按第 2 节亲手建**。

仍需人工确认，不能当成已通过：

- **RViz 实际画面**：机器人模型、地图和雷达是否可见；一开到位姿是不是充电点 (9.40, 2.15)。
- **Gazebo 界面**：充电桩贴在东墙大门北侧，正面顶部一条绿灯，地面上有一块绿色的充电位框；Go2 出生时车头朝它、离它约 15 cm。
- **手动遥控**：`04_drive.sh manual` 下 ↑ / ↓ / ← / → 的方向，以及松开按键后的停车。

---

## 5. 排障速查

| 现象 | 先看哪里 | 处理 |
|---|---|---|
| `00_selftest.sh` 第 1 步报上一轮的进程还在 | 它列出的进程 | `07_cleanup.sh --kill`，再重跑自测 |
| 体检某一项是 `[FAIL]` | 那一行后面写的原因 | 没收到某个话题：看 T1 日志里对应的进程有没有报错；TF 变换不了：多半是 SLAM 还没发 `map→odom`，等几秒再跑一次 `02_pre_drive_check.sh` |
| T1 日志里 `create` 一直打印 `Requesting list of world names` | 是否超过 1 分钟 | 首次加载世界会慢一些；一直这样说明 `gz_server` 没起来，往上翻它的报错 |
| Gazebo 界面里 Go2 的网格是紫色方块 | `GZ_SIM_RESOURCE_PATH` | launch 已经把 `ros2_demo_description` 的 share 目录加进去了；确认跑过 `00_selftest.sh`、`ros2 pkg prefix ros2_demo_description` 有输出 |
| Go2 没出生在充电点，或者车头没朝充电桩 | 启动横幅里打印的出生点坐标 | 出生点只在 `config/dock.yaml` 里改；launch 的默认值、巡检的出发点都跟着它走。不要用 `x_pose:=` 这类 launch 参数去改 |
| 自动路线第 1 段（在充电点原地转向）就超时，或者车头蹭到充电桩 | 充电桩和出生点是不是对不上 | 挪过 `config/dock.yaml` 就要同时挪 `worlds/factory_20x15_layout.xacro` 里的 `charging_dock`，然后跑 `00_selftest.sh`，`test_world_dock.py` 会指出差多少 |
| 按方向键车不动 | 终端是否打印“标准输入不是终端” | 在真的终端窗口里跑 `04_drive.sh manual`，并点一下窗口 |
| 按方向键车不动 | 体检的“激光雷达 / 里程计”是否通过 | 没通过说明桥接没通；通过后还不动，把 T1 日志里含 `DiffDrive` 的行发给我 |
| T1 终端被 `[gz_server] Some links in model 'go2' have invalid poses` 刷屏 | 模型里是不是又用上了 `VelocityControl` | 它驱动带关节的 Go2 会让物理发散。本包已改用 `DiffDrive`，重跑 `00_selftest.sh` 会拦住这种改法 |
| 没给指令，Go2 自己往后滑；或者里程计报的位移和 Gazebo 里实际走的不一致 | 模型里这几处有没有被改：关节控制器增益 `p_gain` / `d_gain` 是不是 200 / 0.5；随动轮是不是比驱动轮高 3 mm；`/odom` 是否来自 `OdometryPublisher` 的真实位姿 | 100 / 10 会数值不稳定并推动机身，30 / 0.3 则跟不上步态；恢复为实测的 200 / 0.5，不要继续增大。轮速里程计只留在备用话题，不供走图和 SLAM 使用 |
| 原地转向转不动（里程计说转了，机身没转），或前进只走到指令的一小部分 | 随动轮（`front_wheel` / `back_wheel`）是不是贴地了，或者驱动轮没接地 | 驱动轮最低点在地面、随动轮高 3 mm 时实测：前进 3 秒约 0.755–0.760 m，原地转向约 92°。按 `urdf/go2_mapping.urdf.xacro` 里的注释恢复 |
| Go2 的腿不迈步 | 12 路 `/go2/joints/*/cmd_pos` 桥接和 `gait_anim` 日志 | 迈步由 `gait_anim` 驱动，腿不受力。12 路桥接必须逐条写全，不能用 YAML 锚点继承；再检查 `/odom` 和 `/joint_states` 是否通过体检 |
| 墙线是两条平行的黑线，或者一段墙线比别处粗一倍（重影） | `config/slam_params.yaml` 里两项的值 | `correlation_search_space_smear_deviation` 必须是 0.02、`coarse_angle_resolution` 必须是 0.0087（跑 `00_selftest.sh` 会拦住被改回去的值）。参数没问题就回步骤 4 把两条自动路线完整重走：重影是 SLAM 位姿漂移没被修正造成的，回到走过的地方那一段正是修正漂移的，不要省 |
| 按 ↑ 车不走直线、或方向不对 | `06_monitor.sh pose` 和实际运动方向 | 这项尚未单独人工验收；记录按键、实际方向和位姿变化后再排查 |
| 手动和自动同时想开，被拒绝 | 另一个终端的遥控或自动路线 | 先在那个终端按空格、Ctrl-C 退出 |
| `ros2 node list` 是空的，或报 `Node not found` | 这个终端是否 source 过 `runtime.env` | 先 source；还不行就 `ros2 daemon stop`，下一条 `ros2` 命令会自动重新拉起 |
| `/map` 那一行显示 `(no data in 6s)` | 体检的“地图”一项 | `/map` 5 秒才发一帧，以体检结果为准 |
| 自动路线打印 `第 N/M 段超时` | 路线文件里第 N 段 | 那条通道被挡住了；确认没有手动改过世界文件 |
| `05_save_map.sh` 存图时体检没过 | 它打印的 `[FAIL]` 行 | 和体检不过的处理一样；修好再重跑 `05_save_map.sh` |
| `map_check` 没通过，或 `--promote` 被拒绝 | 脚本打印的原因 | 改过名的候选不能转正；回到步骤 4 重走，重新存一份 |
| `05_save_map.sh --list` 显示 `NONE（还没有正式地图）`，或者巡检包的自测提示先建图 | — | 正常：2026-12-15 把旧地图移出了仓库。走完建图七步并转正后就是 `PAIR` |
| 录包结束后打印 `bag 不完整` | 哪个话题是 0 条 | 录包时仿真没在跑，或 domain 不一致；这次的数据不能用来复盘 |
| `07_cleanup.sh` 报有残留 | 它列出的进程 | `--kill`；8 秒没退会自动改发 SIGTERM，还不行再 `--kill --force` |

本节没列到的现象，先查 [troubleshooting.md](../troubleshooting.md)。

---

## 6. 改东西时改哪里

路径没写全的都相对 `src/ros2_demo_go2_mapping/`。

| 想改什么 | 改哪个文件 | 改完要做什么 |
|---|---|---|
| 加、挪一件小物品 | `worlds/factory_20x15_details.xacro` | 跑 `00_selftest.sh --no-build`。测试会检查它靠墙或贴着大件、不进主干道、不挡路线 |
| 改设备、货架、办公桌椅的位置 | `worlds/factory_20x15_layout.xacro` | 同上。测试会检查除充电桩外对称、通道净距 ≥ 1.15 m、没有到不了的死角 |
| 挪充电点（出生点） | `config/dock.yaml`，同时挪 `worlds/factory_20x15_layout.xacro` 里的 `charging_dock` | `00_selftest.sh`。测试会检查两者对得上、出生后能原地转向、两条路线仍从它出发；巡检包里的 `charging_point` 也要跟着改，它的测试会拦住不一致 |
| 充电桩的外观 | `worlds/factory_20x15_dock.xacro` | 同上 |
| 加一种新形状 | `worlds/factory_20x15_macros.xacro` | 同上。碰撞体和外观都要穿过雷达的 0.44 m 扫描面 |
| 改自动路线 | `config/route_factory_20x15*.yaml` | 同上。测试会检查离障碍 ≥ 0.45 m、起点和终点（位置、朝向）都是出生点 |
| 改机器人模型（轮子、控制器增益、雷达高度） | `urdf/go2_mapping.urdf.xacro`；步态在 `ros2_demo_go2_mapping/gait_anim.py` 和 `gait.py` | `00_selftest.sh`。测试会拦住让模型不稳定的改法，文件里的注释写了每个取值的原因和实测数据 |
| 改遥控速度 | `ros2_demo_mapping` 包里的 `config/teleop.yaml` | `colcon build` 后重新启动 |
| 改 SLAM 参数 | `config/slam_params.yaml` | `00_selftest.sh`（会重新构建）。其中匹配核宽 0.02 和角度分辨率 0.0087 有测试守着，原因写在文件里 |
| 改一键启动的内容 | `launch/mapping.launch.py`、`launch/sim.launch.py` | `00_selftest.sh` |
| 改 RViz 显示 | `rviz/mapping.rviz` | `00_selftest.sh` |
| 改体检的通过条件 | `ros2_demo_go2_mapping/check_rules.py` | `00_selftest.sh --no-build` |
| 改 domain、Gazebo 分区、ROS 安装位置 | `config/runtime.env` | 不用构建 |

`launch/`、`config/`、`rviz/`、`worlds/`、`urdf/` 里的文件是安装之后才被用到的，改完要重新构建；`00_selftest.sh` 会代劳。

本包用到的现成工具（不在本包里）：`tools/drive_factory_loop.py` 走自动路线，`tools/map_check.py` 检查地图文件，`tools/health_snapshot.sh` 健康快照，`ros2_demo_mapping` 包的 `teleop_arrow` 方向键遥控。
