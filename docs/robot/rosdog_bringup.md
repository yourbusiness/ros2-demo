# ROSDog 实机接入说明（预留）

> 依据：`docs/robot/report.md`。实机接口参数在到货验收后填写，流程代码不再写死 Go2 的 frame、话题和地图。

## 1. 配置分层

| 配置 | 位置 | 改什么 |
|---|---|---|
| 机器人 | `src/ros2_demo_rosdog_bringup/config/robot.yaml` | frame/话题（待厂商确认）、关节数、雷达量程、运动限速、Nav2 生命周期节点、充电方式 |
| 场地 | `src/ros2_demo_rosdog_bringup/config/site.yaml` | 地图、dock、巡检配置、SLAM/Nav2 参数、bringup launch、runtime.env |
| 公共 profile/site 加载 | `src/ros2_demo_robot_profile/` | 多机型/多地图复用的配置模型与校验 |
| bringup 模板 | `src/ros2_demo_rosdog_bringup/launch/robot.launch.py` | `vendor_launch`（厂商驱动 launch）、`urdf_file`（官方 URDF） |

默认（不设环境变量）继续走 Go2 仿真场地 `go2_factory_20x15_sim`。
切实机时在同一个终端里先设：

```bash
export ROS2_DEMO_SITE=src/ros2_demo_rosdog_bringup/config/site.yaml
```

之后建图/巡检脚本和 launch 都会读这份 site（地图、dock、巡检配置、运行模式自动切换）。
现有脚本入口不变，仍用 `src/ros2_demo_go2_patrol/scripts/` 和 `src/ros2_demo_go2_mapping/scripts/`。

## 2. 到货后按顺序补的预留项

1. **验机**：按 report 第 3.2 节记录 `ros2 topic list -t`、`node list`、`service list`、`tf2_tools view_frames`。
2. **填 `robot.yaml`**：确认/修改 `frames.*`、`topics.*`（里程计若用 EKF 改为 `/odometry/filtered`）、
   `joints_expected_count`、`scan_expected_points`、`camera_encoding`、`nav2.lifecycle_nodes`。
3. **填驱动**：`robot.launch.py` 的 `vendor_launch:=<厂商驱动 launch>`、`urdf_file:=<官方 URDF>`；
   若厂商不发布 `odom→base` TF 或 `/odom` 不可用，在 bringup 层加 `robot_localization` EKF / 适配节点，
   只通过配置和 launch 接入，不改巡检流程代码。
4. **Humble 环境**：`config/runtime.env` 默认 `/opt/ros/humble/setup.bash`；
   Nav2 参数在机器人上用 Humble 自带 `nav2_params.yaml` 重建（不要拷 Jazzy 版本），
   改 `site.yaml` 的 `nav2_params_file` 指向新文件。
5. **建图**：`config/dock.yaml` 先按原点预留；实机从选定的充电点开机建图，必要时实测后改 dock 和
   `patrol_rosdog.yaml` 的 `charging_point`。SLAM 参数在 `config/slam_params_rosdog.yaml`（已按
   0.05–12 m 量程预留），到货后用实机 bag 回放重调匹配/回环参数。
6. **首轮巡检**：实机 `site.yaml` 的 `auto_route`/`inner_route` 留空，自动路线脚本会拒绝启动并提示用
   `04_drive.sh manual`；测绘好真实地图和点位后再写新路线。
7. **充电**：`robot.yaml` 的 `charging_mode: manual`；返航到充电点后结果里如实记录为
   `manual`（等待人工换电/充电），不会伪装成 100%。有厂商 `BatteryState` 时先填 `topics.battery` 预留字段。

## 3. 配置校验

```bash
bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh
python3 -m pytest src/ros2_demo_robot_profile/test src/ros2_demo_rosdog_bringup/test -q
```

`00_selftest.sh` 默认验证 Go2 仿真场地；实机场地在到货补齐 `maps/factory.yaml` 和
`config/patrol_rosdog.yaml` 后，也可以用 `ROS2_DEMO_SITE=...` 跑同一套脚本。
