# 实机对接与配置解耦设计（2026-12-15）

依据：`docs/robot/report.md` 第 4 节，以及本次需求：以对接 ROSDog 实机为主、实机参数可预留、抽出机器人/地图/点位/仿真真机切换的公共层、调整巡检航点。

## 1. 分层

| 层 | 落点 | 说明 |
|---|---|---|
| 机器人配置 | `ros2_demo_robot_profile` 的 `RobotProfile` YAML | 坐标系、话题、体检阈值、雷达/相机规格、运动限速、Nav2 生命周期节点、充电能力；`mode: sim/real` |
| 场地配置 | `ros2_demo_robot_profile` 的 `SiteConfig` YAML（扁平键，bash 也能读） | 地图、出生/充电点、巡检配置、建图路线、SLAM/Nav2 参数、bringup launch、runtime.env |
| 现有流程 | `ros2_demo_go2_mapping` / `ros2_demo_go2_patrol` | 通过 site/profile 读配置，不在代码里写死 Go2 的 frame/topic/地图/点位 |
| 实机入口 | 新包 `ros2_demo_rosdog_bringup` | ROSDog 的 `robot.yaml`（已知参数 + 待厂商确认的预留项）、site、dock、SLAM 参数、Humble runtime.env、`robot.launch.py` 模板 |

## 2. 切换方式

- 默认 site：`src/ros2_demo_robot_profile/config/sites/go2_factory_20x15_sim.yaml`（保持现有 Go2 仿真行为不变）。
- 用 `ROS2_DEMO_SITE=<site.yaml>` 切换地图/机器人/仿真真机；脚本会导出 `ROS2_DEMO_PROFILE`、`ROS2_DEMO_WS_ROOT`，launch 和节点读取同一份配置。
- 地图路径、巡检配置、dock、路线、runtime.env 都来自 site，不再写死在脚本或 launch 的代码里。

## 3. 现有代码改动

1. `check_rules.py`：判定函数接受可选 `RobotProfile`，旧调用默认行为不变。
2. `pre_drive_check.py` / `patrol_preflight.py`：话题、frame、阈值、生命周期节点、是否需要 `/clock` 来自 profile。
3. `patrol_config.py`：支持 `robot_profile` 引用、`robot.odom_topic`、`charging.mode=simulated|manual`；实机用 `manual` 如实记录“需人工充电/换电”。
4. `patrol_client.py` / `patrol_monitor.py`：里程计话题、位姿 frame 来自配置/profile。
5. `navigation.launch.py` / `patrol.launch.py` / `mapping.launch.py`：从 site/profile 取地图、dock、base frame、半径、量程、限速、bringup 层，支持 sim/real 分流。
6. 脚本：site 驱动地图/巡检配置/路线/运行模式；实机无自动路线时拒绝 auto，提示用 manual。

## 4. 巡检航点

- 6 台设备各 2 个点，共 12 个；每个点从地图上可到达的空闲候选区域按固定随机种子选取，左右各一点，lane 偏移随机。
- 6 台设备的相对点位模式互不相同；点序仍为绕一圈；地图检查要求空闲格且离最近障碍 ≥ 0.85 m。
