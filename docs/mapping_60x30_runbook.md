# 15×10 横向厂房建图 Runbook（接口与操作步骤）

> 你要做的：按第 2 节的七个步骤，在 15 m × 10 m 的横向仿真厂房里建出一张地图。
> 说明：文件名和 `GZ_PARTITION` 里的 `60x30` 是历史名称，实际尺寸是 15 m × 10 m。
> **建图分两步：第一步先跑自动路线，第二步由你手动补全；两步都做完再存图。**
> 本文写清每一步敲什么命令、看什么现象、产物放在哪里。
> 设计说明和厂房坐标表见 `docs/mapping_60x30_plan.md`；问答见 `docs/question.md` 的 Q9.1–Q9.6。
>
> **数值标注**：“实测”是 2026-12-10 在无界面模式下跑出来的；“预计”是按速度和时间推算的，没有完整跑过。
> **两条自动路线各只跑过开头几段，没有跑到终点；完整的建图流程留给你执行。**

---

## 目录

0. [这个包给你的接口](#0-这个包给你的接口)
1. [开工前检查](#1-开工前检查)
2. [建图步骤](#2-建图步骤)
3. [命令速查](#3-命令速查)
4. [界面里看什么](#4-界面里看什么)
5. [想改东西时改哪里](#5-想改东西时改哪里)
6. [排障速查](#6-排障速查)
7. [代码阅读路线](#7-代码阅读路线)

---

## 0. 这个包给你的接口

### 0.1 命令

| 你想做什么 | 命令 |
|---|---|
| 一键启动：Gazebo + 机器人 + SLAM + RViz | `ros2 launch ros2_demo_mapping mapping.launch.py` |
| 只起仿真（排障用） | `ros2 launch ros2_demo_mapping sim.launch.py` |
| 只起 SLAM（排障用） | `ros2 launch ros2_demo_mapping slam.launch.py` |
| 方向键遥控 | `ros2 run ros2_demo_mapping teleop_arrow`，完整命令见 2.4 |
| 自动建图路线①（外圈主回环） | `python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30.yaml` |
| 自动建图路线②（中部设备岛和内圈补盲，可选） | `python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30_racks.yaml` |
| 自测 | `python3 -m pytest src/ros2_demo_mapping/test -q` |

### 0.2 launch 参数

三个 launch 的参数如下，都有默认值，不带参数直接启动就是 15×10 横向厂房建图。

| 参数 | 默认 | 含义 |
|---|---|---|
| `world` | 本包的 `worlds/factory_60x30.sdf.xacro` | 世界的 xacro 文件 |
| `headless` | `true` | `true` 不打开 Gazebo 界面；`false` 同时打开界面 |
| `use_rviz` | `true`（只有 `mapping.launch.py` 有） | 是否打开 RViz |
| `use_sim_time` | `true` | 仿真用 `true`；实机用 `false` |
| `slam_params_file` | 本包的 `config/slam_params.yaml` | slam_toolbox 的参数文件 |
| `x_pose` `y_pose` `yaw` | `0.00` | 机器人的出生位置和朝向 |

查看某个 launch 的参数：`ros2 launch ros2_demo_mapping mapping.launch.py --show-args`。

出生点就是地图坐标的原点。启动后不要改这三个值，否则建出来的图和以后导航用的坐标对不上。

### 0.3 遥控按键

| 按键 | 动作 |
|---|---|
| ↑ | 前进 |
| ↓ | 后退 |
| ← | 原地左转 |
| → | 原地右转 |
| 空格，或其它任何键 | 立即停 |
| Ctrl-C | 停车并退出 |

按住才走，松开后约 0.6 秒停车。

### 0.4 可以调的参数

| 文件 | 参数 | 默认 |
|---|---|---|
| `config/teleop.yaml` | `linear_speed`（m/s） | 0.25 |
| | `angular_speed`（rad/s） | 0.8 |
| | `key_timeout`（松键后多久停车，秒） | 0.6 |
| | `publish_rate`（Hz） | 10.0 |
| `config/slam_params.yaml` | slam_toolbox 的全部参数，值与上游默认一致，带中文注释 | — |
| `config/route_factory_60x30*.yaml` | `linear_speed`、`angular_speed`、`segment_timeout` 和路线本身 | 0.25、0.8、300 |

### 0.5 产物放在哪里

| 产物 | 位置 |
|---|---|
| 候选地图 | `src/ros2_demo_mapping/maps/candidates/<时间戳>/factory_60x30.pgm` 和 `.yaml` |
| 正式地图 | `src/ros2_demo_mapping/maps/factory_60x30.pgm` 和 `.yaml`（你转正之后才有） |
| 被替换的旧图 | `src/ros2_demo_mapping/maps/backup/<时间戳>/` |
| bag | `bags/09_factory60x30_mapping_<时间戳>/` |

`.pgm` 和 `.yaml` 必须成对、同目录、同主文件名。候选地图要直接用最终名 `factory_60x30` 保存，不要存成别的名字再改，原因见 `docs/question.md` 的 Q9.3。

---

## 1. 开工前检查

### 1.1 没有残留进程

```bash
ps aux | grep -E 'gz sim|slam_toolbox|rviz2|parameter_bridge|robot_state_publisher|ros2 launch|ros2 bag|teleop_arrow|drive_factory_loop|tf2_echo|ros2 topic' | grep -v grep
```

没有输出才能继续。有输出就先结束：对列出的 PID 执行 `kill -INT <PID>`，仍不退出再用 `kill -TERM <PID>`。

### 1.2 每个终端先执行

下面每一步都默认终端已经执行过这一段；新开终端要重新执行。

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
```

### 1.3 构建与自测

改过这个包里的任何文件之后都要重做一遍。Gazebo 运行时不要执行 `colcon build`。

```bash
colcon build --symlink-install --packages-select ros2_demo_mapping
source install/setup.zsh
python3 -m pytest src/ros2_demo_mapping/test -q
ros2 launch ros2_demo_mapping mapping.launch.py --show-args
```

期望（实测）：构建 `1 package finished`、0 错误；`pytest` 输出 `41 passed`（29 个遥控逻辑测试 + 12 个世界自检）；`--show-args` 列出 0.2 节的参数。

---

## 2. 建图步骤

### 终端布局

| 终端 | 跑什么 | 必须 |
|---|---|---|
| T1 | `mapping.launch.py`：Gazebo + 机器人 + slam_toolbox + RViz | 是 |
| T2 | 健康检查、存图、校验、转正 | 是 |
| T3 | `ros2 bag record` | 是 |
| T4 | 方向键遥控，或自动路线 | 是（二选一） |

T4 必须是一个真的终端窗口：遥控节点要从键盘读输入，放进 launch、管道或后台都不行。

### 步骤 1 · T1 启动

```bash
export GZ_PARTITION=ros2demo_mapping_60x30
ros2 launch ros2_demo_mapping mapping.launch.py
```

等到日志里出现下面三行再继续。实测从敲命令到 SLAM 开始工作约 6 秒。

```text
Entity creation successful
[LifecycleLaunch] Slamtoolbox node is activating.
Registering sensor: [Custom Described Lidar]
```

启动时打印的 `Requesting list of world names` 是正常的。

RViz 会自动打开。SLAM 激活之前它报 `Fixed Frame [map] does not exist`，这是预期现象，不要改 Fixed Frame。

刚开始 Map 全是灰色是正常的：**灰色=未知，不是空闲**。红色 LaserScan 点是雷达实时看到的障碍物（20 m 量程），按它避障；想直接看整个厂房，可以在启动时加 `headless:=false` 打开 Gazebo 界面。

三点注意：

- SLAM 随这一条命令一起启动。看到 `Registering sensor` 之前不要开车。
- 关掉 RViz 窗口不会停 Gazebo 和 SLAM。想重开，在另一个终端执行下面这条（命令本身和视图的显示效果都没有实测）：
  ```bash
  rviz2 -d "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/rviz/mapping.rviz" --ros-args -p use_sim_time:=true
  ```
- 想看 Gazebo 界面，要在启动时加 `headless:=false`。无界面模式下世界没有加载场景广播插件，运行中再开界面是空白的。

### 步骤 2 · T2 健康检查

```bash
python3 tools/scan_health.py
bash tools/health_snapshot.sh /scan /odom /tf /clock /map
ros2 lifecycle get /slam_toolbox
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map odom            # 看到 Translation 后按 Ctrl-C
```

期望（机器人停在出生点时；新厂房的具体数值以本次输出为准）：

| 检查 | 期望 |
|---|---|
| `scan_health.py` | `frame_id = base_scan`、`points = 360`、`valid` 以本次实测为准（验收要求 >300）、最近障碍距离以输出为准 |
| `health_snapshot.sh` 的 rates 段 | 频率以本次输出为准；`/scan` 应约 5 Hz |
| `ros2 lifecycle get /slam_toolbox` | `active [3]` |
| `/map` 的 `info` | `resolution: 0.05`，`width` 和 `height` 大于 1 |
| `tf2_echo map odom` | 持续输出 `Translation` |

两点说明：

- 新厂房是 15 m × 10 m，出生点附近的墙、生产设备和垃圾桶都会影响 `valid` 和最近障碍距离；以 `scan_health.py` 的输出为准，不要套用旧厂房的 319。
- `/map` 每 5 秒才发一次。实测 `health_snapshot.sh` 里 `/map` 那一行出现过 `(no data in 6s)`。这不代表地图没起来，以下一条 `echo --once` 的输出为准。

### 步骤 3 · T3 开录（必须在动车之前）

```bash
mkdir -p bags
BAG=bags/09_factory60x30_mapping_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" /clock /scan /odom /tf /tf_static /map /cmd_vel
```

保留这个终端，收尾时还在这里停录和检查。时间戳避免重跑时覆盖旧 bag。

### 步骤 4 · 两步走：先自动，再手动

建图分两步，都在 T4 做，中间不要停 T1 和 T3。

#### 第一步：自动路线

先跑路线①（外圈主回环）：

```bash
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30.yaml
```

跑完如果想再让自动程序补一圈中部设备岛，再跑路线②（可选）：

```bash
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30_racks.yaml
```

| | 路线① | 路线② |
|---|---|---|
| 走法 | 沿主通道 y=0 向东 → 东通道 x=11.5 向北 → 北通道 y=5 向西 → 西通道 x=0 向南 | 主通道 → 中部设备岛之间 → 北通道 → 回主通道 |
| 长度 | 约 33 m | 约 30 m |
| 用时（按 0.25 m/s 推算） | 约 2.3 分钟 | 约 2.2 分钟 |
| 起点、终点 | 出生点 (0, 0) | 出生点 (0, 0) |

成功的标志：终端打印 `建图路线完成，已停车`，脚本自己退出。如果打印 `第 N/8 段超时 (300s)，已停车`（路线①是 8 段，路线②是 10 段），说明车在某一段被卡住了；记下第几段，对照路线文件里同序号的段。

自动路线跑完**不要停 T1 和 T3**，直接做第二步。

#### 第二步：手动补全

自动路线脚本退出后，T4 空出来。启动方向键遥控：

```bash
ros2 run ros2_demo_mapping teleop_arrow --ros-args \
  --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
```

启动后打印：

```text
方向键遥控已启动：linear 0.25 m/s，angular 0.80 rad/s，松键 0.6 s 停车
方向键遥控：↑ 前进  ↓ 后退  ← 左转  → 右转  空格 停  Ctrl-C 退出
按住才走，松开后约 0.6 s 停车。
```

手感（旧参数 0.15/0.5 下实测）：按住 ↑ 约 1.7 秒，车走 0.35 m；按住 ← 约 1.4 秒，车转约 1 rad。改成 0.25/0.8 后未重新实测，按速度推算按住 ↑ 1.7 秒约走 0.43 m。

开去自动路线没覆盖的灰色区域：

- 主通道两侧、两台中部设备岛之间。
- 北侧办公桌椅后面和北墙附近。
- 南侧设备背面。

判断走到哪了（在 T2 执行）：

```bash
ros2 topic echo /odom --once --field pose.pose.position
```

RViz 里的红色 LaserScan 点是实时障碍物；地图每 5 秒才更新一次，车停稳后等 5–10 秒再判断补没补上。走完按空格停车，再按 Ctrl-C 退出遥控。

主通道上有 3 件杂物，要绕着走。每件杂物离主通道中心线 y = 0 至少 0.6 m。

手动遥控和自动路线不要同时开，两者都发 `/cmd_vel`。

**在 RViz 里看三件事**

- 回到走过的地方时，墙线是否重新重合，有没有明显错位。
- 快速转身时，地图有没有重影。
- 灰色未知区是否随着走过变白，通道是否连通。

### 步骤 5 · T2 存候选地图并自动检查

两步都走完，确认 T4 已经退出、车已停稳，并等 5–10 秒（让最后几帧扫进地图），再在 T2 执行：

```bash
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_DIR=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps
STAGE=$MAP_DIR/candidates/$STAMP
mkdir -p "$STAGE"

ros2 run nav2_map_server map_saver_cli -f "$STAGE/factory_60x30"
ls -lh "$STAGE"
cat "$STAGE/factory_60x30.yaml"; echo

python3 tools/map_check.py "$STAGE/factory_60x30.yaml"
echo "exit=$?"
```

期望：

- `map_saver` 打印 `Map saved successfully`。
- 目录下有 `factory_60x30.pgm` 和 `factory_60x30.yaml` 两个文件。
- YAML 里是 `image: factory_60x30.pgm`、`resolution: 0.050`。
- `map_check.py` 之后紧跟的 `echo "exit=$?"` 输出 `exit=0`。

`map_check.py` 打印的尺寸、`origin`、空闲率只记录，不设通过线。参考值：15×10 厂房按 0.05 m/格建满约 300×200 格，加上边界余量会略大；实际尺寸以本次建图为准。

保留 T2 里的 `STAMP`、`MAP_DIR`、`STAGE` 三个变量，下一步要用。换了终端就得重新设置。

### 步骤 6 · 人工验收后转正

先做人工验收。`.pgm` 可以直接用图片查看器打开（白 = 空闲，黑 = 障碍，灰 = 未知），对照 `docs/question.md` Q9.4 的分区表看：

- 外墙是封闭的一圈，三扇外门处各有一段内凹。
- 主通道和外圈四条通道连通，没有被断开。
- 走过的地方墙线没有明显重影。
- 北侧办公桌椅、南侧三台设备和中部两个设备岛在地图上位置正确。
- 地图上没有机器人到不了的灰色封闭区域（世界里也没有内隔墙）。

自动检查和人工验收都通过，才执行下面的替换；否则回到步骤 1 重新建图。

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
  echo "变量缺失，什么都没做：回到步骤 5 设置变量的那个终端重新执行"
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

这段在沙盒目录里按四种状态各验证过一遍（bash 和 zsh 都试了）：

| 显示 | 含义 | 处理 |
|---|---|---|
| `正式地图状态: NOVARS` | 变量没设置，什么都没做 | 回到设置变量的终端，或重新设置 `STAMP`、`MAP_DIR`、`STAGE` |
| `正式地图状态: NONE` | 首次建图 | 已直接把候选放进正式位置 |
| `正式地图状态: PAIR` | 已有正式图 | 已先备份到 `backup/<时间戳>/`，再替换 |
| `正式地图状态: BROKEN` | `maps/` 顶层只有一个文件 | 从 `backup/<时间戳>/` 拷回缺的那个，或删掉落单的那个，然后重跑 |
| `备份失败，没有替换正式地图` | 备份目录建不出来 | 排除原因后重跑 |
| `替换时拷贝出错` | 可能只换了一个文件 | 有旧图时从 `backup/$STAMP/` 恢复；首次建图时删掉顶层落单的文件。排除原因后重跑 |

替换之后，对正式文件再检查一次：

```bash
cat "$MAP_DIR/factory_60x30.yaml"; echo
python3 tools/map_check.py "$MAP_DIR/factory_60x30.yaml"
```

想回退到某一份旧图：

```bash
ls "$MAP_DIR/backup/"          # 每个时间戳目录是一份旧图
TS=20261210_234156             # 换成要回退到的时间戳
cp "$MAP_DIR/backup/$TS/factory_60x30.pgm" "$MAP_DIR/backup/$TS/factory_60x30.yaml" "$MAP_DIR/"
```

### 步骤 7 · 收尾

1. 在 T3 按 Ctrl-C 停录，然后在同一个终端检查：
   ```bash
   ros2 bag info "$BAG"
   ```
   `/map`、`/cmd_vel`、`/tf` 三行的 `Count` 都应大于 0。
2. 在 T1 按 Ctrl-C，停掉 Gazebo、SLAM 和 RViz。实测从 Ctrl-C 到全部退出约 0.4 秒。
3. 再做一次 1.1 节的残留进程检查，没有输出才算收尾完成。

---

## 3. 命令速查

每个终端先执行 1.2 节那四行。

```bash
# T1 启动
export GZ_PARTITION=ros2demo_mapping_60x30
ros2 launch ros2_demo_mapping mapping.launch.py

# T3 录包
BAG=bags/09_factory60x30_mapping_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" /clock /scan /odom /tf /tf_static /map /cmd_vel

# T4 方向键遥控
ros2 run ros2_demo_mapping teleop_arrow --ros-args \
  --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"

# T4 自动路线
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30.yaml
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30_racks.yaml

# T2 存候选
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_DIR=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps
mkdir -p "$MAP_DIR/candidates/$STAMP"
ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/candidates/$STAMP/factory_60x30"
STAGE=$MAP_DIR/candidates/$STAMP
python3 tools/map_check.py "$STAGE/factory_60x30.yaml"

# 自测
python3 -m pytest src/ros2_demo_mapping/test -q
```

---

## 4. 界面里看什么

### 4.1 RViz 建图视图

视图文件是 `rviz/mapping.rviz`，内容如下。**我没有在界面上验证过这个视图的显示效果**，因为无界面模式跑不出 RViz；显示项的写法是从上游 `nav2_default_view.rviz` 复制的。打开后如果和下表不符，告诉我现象。

| 项 | 设置 | 说明 |
|---|---|---|
| Fixed Frame | `map` | |
| 视图 | 正交俯视（TopDownOrtho），中心 (28, 13)，比例 10 像素/米 | 厂房中心在画面中央，机器人出生点 (0, 0) 在左下角 |
| 显示项 | Grid、RobotModel、TF、LaserScan、Map | 没有 Navigation 2 面板，没有 Startup 按钮，没有代价地图 |
| LaserScan 颜色 | 橙色，6 像素方块 | 地图的空闲区是白色，白色的激光点会看不见 |

地图的颜色：白 = 空闲，黑 = 障碍，灰 = 未知。

### 4.2 Gazebo 界面

启动时加 `headless:=false` 才有。世界文件里预设了初始相机：在厂房南侧上空朝北俯视。**这个相机位置同样没有在界面上验证过。**

---

## 5. 想改东西时改哪里

| 想做什么 | 改哪个文件 | 改完要做什么 |
|---|---|---|
| 加一件杂物，或挪动杂物 | `worlds/factory_clutter.xacro` | 跑 `pytest`。名字要以 `clutter_` 开头。测试会检查它在主通道内、不压到别的东西、不挡自动路线 |
| 改设备、家具的位置 | `worlds/factory_layout.xacro` | 跑 `pytest` |
| 加一种新形状 | `worlds/factory_macros.xacro` | 跑 `pytest` |
| 改遥控速度、松键停车时间 | `config/teleop.yaml` | 重新 `colcon build` |
| 改 SLAM 参数 | `config/slam_params.yaml` | 重新 `colcon build` |
| 改自动路线 | `config/route_factory_60x30*.yaml` | 跑 `pytest`。测试会检查每一段离障碍至少 0.5 m、起点终点都是出生点 |
| 改一键启动启动了什么 | `launch/mapping.launch.py` | 重新 `colcon build`，再 `--show-args` |
| 改 RViz 显示项 | `rviz/mapping.rviz` | 重新 `colcon build` |

三条规则：

- 四个世界文件每个不超过 500 行，`pytest` 会检查。
- `launch/`、`config/`、`rviz/`、`worlds/` 里的文件是安装到 `install/` 之后才被用到的，改完要重新 `colcon build`。Python 节点代码用 `--symlink-install` 构建，改完不用。
- 不要改 `/opt/homebrew/opt/ros2-jazzy/` 下的任何系统文件。

---

## 6. 排障速查

| 现象 | 先看哪里 | 处理 |
|---|---|---|
| 按方向键车不动 | 启动遥控的终端是不是打印了“标准输入不是终端” | 在真的终端窗口里用 `ros2 run` 启动，不要放进 launch 或管道 |
| 按方向键车不动 | 终端窗口有没有焦点 | 点一下遥控所在的终端窗口 |
| 按住方向键车走走停停 | 系统设置的按键重复延迟是否调得很长 | 把 `config/teleop.yaml` 里的 `key_timeout` 调大，或在系统设置里缩短延迟 |
| SLAM 没起来就开了车 | T1 有没有 `Registering sensor` | 地图原点会不在出生点，回到步骤 1 重新来 |
| `ros2 node list` 为空或报 `Node not found` | ROS 命令行工具的后台进程 | 先执行 `ros2 daemon stop`，下一条 `ros2` 命令会自动把它重新拉起来，再重试 |
| `/map` 那一行显示 `(no data in 6s)` | `ros2 topic echo /map --once ...` 有没有输出 | 每 5 秒才发一次，以 `echo --once` 为准 |
| 自动路线打印 `第 N/8 段超时`（路线①）或 `第 N/10 段`（路线②） | 路线文件里第 N 段 | 那条通道里有东西挡路；检查是不是手动放进了新的杂物 |
| 关了 RViz | — | 不影响仿真和 SLAM，按步骤 1 的命令单独重开 |
| 关了遥控终端窗口 | 车还在走 | 这种情况下遥控发不出停车指令。最稳的办法是在 T1 按 Ctrl-C 停掉整个仿真；不想停仿真，就到 T2 发一条零速度：`ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"` |

最后一条里的 `ros2 topic pub --once` 我没有在本包里实测过，它是 ROS 的通用命令；发不出去就直接 Ctrl-C 停掉 T1。

本节没列到的现象，先查 `docs/troubleshooting.md`，其中 #13–#16 是做这个包时新加的。

---

## 7. 代码阅读路线

按这个顺序读，每个文件只做一件事：

| 顺序 | 文件 | 看什么 |
|---|---|---|
| 1 | `ros2_demo_mapping/arrow_keys.py` | 两个纯逻辑类：`ArrowKeyDecoder` 把字节流解码成按键动作，`TeleopState` 把按键动作变成速度 |
| 2 | `ros2_demo_mapping/teleop_arrow.py` | 节点本体：读终端、调上面两个类、发布 `/cmd_vel`；Ctrl-C 的处理 |
| 3 | `test/test_arrow_keys.py` | 上面两个类的行为清单 |
| 4 | `launch/mapping.launch.py` → `sim.launch.py` → `slam.launch.py` | 一键启动怎么由两层拼起来 |
| 5 | `worlds/factory_60x30.sdf.xacro` | 入口：插件、灯光、地面，然后 include 另外三个文件 |
| 6 | `worlds/factory_layout.xacro` | 厂房里每样东西的坐标 |
| 7 | `worlds/factory_macros.xacro` | 每种形状怎么搭 |
| 8 | `test/test_world.py` | 世界自检和路线走廊检查是怎么算的 |
