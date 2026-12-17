# Findings: 关卡 09 开工前检查

> 记录格式：事实 + 证据（命令输出 / 文件路径）。外部来源（PDF、网页、上游源码）的内容只写入本文件。

## 1. 仓库状态（2026-12-07 摸底）

- 分支 `main`，HEAD = `acc7d4b`；tag 只有 `v0.0-env`（`v0.1-basics`、`v0.1.5-modeling` 未打）。
- 最近 5 个 commit 全部属于阶段 0；阶段 1 / 2 / 3 的改动**全部未提交**。
- 已修改未提交：`docs/DEVELOPMENT_PLAN.md`（翻译表、节奏、tag 计划等细化）、`src/ros2_demo_bringup/package.xml`（新增 4 个 exec_depend：nav2_minimal_tb3_sim、nav2_bringup、robot_state_publisher、xacro）。
- 未跟踪：
  - `src/ros2_demo_tutorial/`：只有关卡 01（`hello_node.py`）、02（`pubsub.py`）+ 模板测试
  - `src/pkg_demo/`：关卡 03–08 的全部代码（service / action / param / tf / urdf / turtle）+ 额外文件（`node_demo.py`、`pubsub.py`、`turtle_square.py`、`action_client.py`、`urdf/my_bot.urdf.xacro`、`config/params.yaml`、`launch/display.launch.py`、`launch/multi.launch.py`）
  - `src/ros2_demo_bringup/launch/tb3_gazebo.launch.py`（148 行，12-07 11:14，文件头写"关卡 09 · 分层启动第 1 层"）
  - `src/ros2_demo_navigation/maps/.gitkeep`（12-07 11:14，maps 目录为空）
  - `docs/ROS2_Nav2_从入门到进阶.pdf`（13.2 MB，已从根目录移到 docs/，未被 .gitignore 忽略）
  - `frames.gv`（根目录；.gitignore 只忽略了 `frames*.pdf`）
- 临时文件 `/var/folders/.../T/` 下有 6 个 12-03 留下的 `nav2_*.sdf`（用户此前启动未清理的临时世界文件，每个 2.5 KB，无害）。

## 2. 文件清单 vs 计划要求

| 计划要求 | 实际 | 结论 |
|---|---|---|
| 关卡 01–08 代码全放 `ros2_demo_tutorial` | 01–02 在 `ros2_demo_tutorial`，03–08 在 `pkg_demo` | 命名与计划不一致 |
| `docs/tb3_dataflow.md`（阶段 2 产出） | 不存在 | 缺失 |
| `docs/checklist_tb3.md`（9.3 产出） | 不存在 | 缺失（关卡 09 之后、Ch 10 时补） |
| `ros2_demo_bringup/worlds/demo_world.sdf.xacro`（阶段 2 步骤 5） | 不存在（没有 `worlds/` 目录） | 缺失 |
| `ros2_demo_navigation`：`config/` `maps/` `behavior_trees/` | `config/nav2_params.yaml` 478 行；`maps/` 只有 `.gitkeep`；无 `behavior_trees/` | config 就绪，maps 待建图，BT 目录到 Ch 13 再建 |
| `ros2_demo_bringup/launch/tb3_gazebo.launch.py`（9.4 分层第 1 层） | 存在，默认世界 `tb3_empty_world.sdf.xacro` | 运行验证通过 |

## 3. 环境

- 工具 shell：`which ros2` 可用，但 `ROS_DISTRO` / `RMW_IMPLEMENTATION` / `GZ_PARTITION` / `GZ_IP` / `CYCLONEDDS_URI` / `AMENT_PREFIX_PATH` 均为空 → 需要 source。
- `~/.zshrc` 第 59–71 行：source ros2-jazzy、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、CycloneDDS `lo0` + `ParticipantIndex none`、`GZ_IP=127.0.0.1`、`GZ_PARTITION=gazebo_marcus`。
- `pdftotext` 可用（/opt/homebrew/bin/pdftotext）；python3 = 3.11.9。
- 已安装且可执行（`ros2 pkg executables`）：
  - `teleop_twist_keyboard` → `teleop_twist_keyboard`
  - `turtlebot3_teleop` → `teleop_keyboard`
  - `slam_toolbox` → `async_slam_toolbox_node`、`sync_slam_toolbox_node`、`lifelong_slam_toolbox_node`、`localization_slam_toolbox_node`、`map_and_localization_slam_toolbox_node`、`merge_maps_kinematic`
  - `nav2_map_server` → `map_server`、`map_saver_cli`、`map_saver_server`、`costmap_filter_info_server`
- slam_toolbox share 目录：`launch/`（online_async、online_sync、localization、offline、merge_maps_kinematic）、`config/`（mapper_params_lifelong / localization / offline / online_async / online_sync + slam_toolbox_default.rviz）、`srv/`（AddSubmap、Clear、ClearQueue、DeserializePoseGraph、LoopClosure、MergeMaps、Pause、Reset、SaveMap、SerializePoseGraph、ToggleInteractive）。

## 4. 构建与测试（15:07–15:12）

- `colcon build --symlink-install` → `Summary: 4 packages finished [3.19s]`，0 错误。
- `colcon test` → `Summary: 4 tests, 4 errors`：pkg_demo 与 ros2_demo_tutorial 的 `test_flake8`、`test_pep257` 都是 collection failure，日志里是 `ModuleNotFoundError: No module named 'flake8'` / `'pydocstyle'`（本机没装这两个 lint 工具，也没有 pyflakes / pycodestyle）。
- 把 `flake8==7.0.0 pycodestyle==2.11.0 pyflakes==3.2.0 mccabe==0.7.0 pydocstyle==6.3.0`（与 Ubuntu 24.04 / Jazzy 同版本）装到 `/tmp/ros2demo_check/pydeps` 后，在包目录直接跑 `python3 -m pytest -q`：
  - `pkg_demo`：2 failed, 1 skipped。flake8 **125 处**：E111 缩进 76、E261 行内注释 18、E114 注释缩进 10、E302 9、E122 6、E301 4、E305 2；按文件：`pubsub.py` 44、`action_demo.py` 30、`node_demo.py` 28、`action_client.py` 23。pep257 **60 处**。
  - `ros2_demo_tutorial`：2 failed, 1 skipped。flake8 **28 处**，全在 `hello_node.py`。pep257 **12 处**。
  - `test_copyright` 在两个包里都是 skipped。
- 完整输出：`/tmp/ros2demo_check/pytest_pkg_demo.log`、`/tmp/ros2demo_check/pytest_ros2_demo_tutorial.log`。

## 5. 运行冒烟（15:13–15:50，全部 headless、不开 RViz）

环境：`/tmp/ros2demo_check/env.zsh`（复刻 ~/.zshrc 的 ROS / GZ / CycloneDDS 变量）。检查脚本：`/tmp/ros2demo_check/check_topics.py`。

| 步骤 | 命令 | 实测结果 |
|---|---|---|
| 分层第 1 层（空世界） | `ros2 launch ros2_demo_bringup tb3_gazebo.launch.py headless:=true use_rviz:=false` | `/clock` 327 Hz（RTF≈1）、`/scan` 5 Hz（frame `base_scan`，360 点，全是 inf）、`/odom` 27.7 Hz（`odom`→`base_footprint`）、`/imu` 200 Hz（`imu_link`）、`/joint_states` 27.7 Hz；TF `odom→base_footprint`、`base_footprint→base_link`、`base_link→base_scan`（x=-0.064）；日志无 error |
| SLAM 层 | `ros2 launch slam_toolbox online_async_launch.py` | `Configuring → Activating → Registering sensor: [Custom Described Lidar]`；`/slam_toolbox` active [3]；`use_sim_time` True；`mode` mapping；`/map` 0.2 Hz；`map→odom` TF 约 50 Hz |
| 遥控 | 向 `/cmd_vel` 发 Twist（x=0.15，z=0.6）| 机器人可走；odom 路径范围 x∈[-0.277, 1.18]、y∈[0, 1.366] |
| 保存地图 | `map_saver_cli -f …`；`/slam_toolbox/save_map`；`/slam_toolbox/serialize_map` | 三者都成功（result=0）；生成 `.pgm` + `.yaml`；serialize 另生成 `.data`（60 KB）+ `.posegraph`（18 MB） |
| 分层第 1 层（sandbox） | 同上 + `world:=…/tb3_sandbox.sdf.xacro` | `/scan` 360/360 有效，最近障碍 0.49 m；其余频率同上 |
| sandbox 建图 | SLAM + 遥控 | 地图 113×104 格 @ 0.05 m（free 4280 / occupied 337 / unknown 7135）；`map→odom` = (-0.123, -0.028, yaw -6.4°)，SLAM 在修正里程计 |
| 一键 SLAM | `ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False slam:=True` | `/slam_toolbox`、`/bt_navigator`、`/controller_server`、`/planner_server`、`/behavior_server`、`/smoother_server`、`/waypoint_follower`、`/velocity_smoother`、`/collision_monitor` 全部 active [3]；`/map` 113×104；TF 链完整；日志无 error |

保存出来的 `map_sandbox.yaml`（map_saver_cli）：
```
image: map_sandbox.pgm
mode: trinary
resolution: 0.050
origin: [-0.948, -2.072, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```
PGM 像素值：0 = 占据、205 = 未知、254 = 空闲。地图图像（`/tmp/ros2demo_check/map_sandbox.png`）是 sandbox 的八边形围墙 + 若干方形障碍，结构连贯。

日志里只有两类无害告警：`Failed to load entry point 'security': No module named 'nodl'`（launch_ros 的可选入口）和 gz 的 `XML Element[gz_frame_id] … not defined in SDF`。

## 6. 上游 launch 里读到的本机事实（/opt/homebrew/opt/ros2-jazzy/share/）

- `nav2_bringup/launch/tb3_simulation_launch.py`：
  - 第 86–88 行 `slam` 默认 `'False'`；第 90–93 行 `map` 默认 `nav2_bringup/maps/tb3_sandbox.yaml`（自带现成地图）；第 95–99 行 `use_sim_time` 默认 `'true'`；第 107–111 行 `autostart` 默认 `'true'`；第 113–117 行 `use_composition` 默认 `'True'`（所以本机会有 `nav2_container`）；第 143–149 行 `use_rviz` 默认 `'True'`、`headless` 默认 `'True'`；第 151–155 行 `world` 默认 `tb3_sandbox.sdf.xacro`。
  - 第 214–216 行：`tempfile.mktemp(prefix='nav2_', suffix='.sdf')` + `xacro -o <tmp> headless:=<值> <world>`（用户的 tb3_gazebo.launch.py 就是照这段写的，并多了 `os.path.exists` 判断）。
  - 第 223–226 行：`OnShutdown` 里直接 `os.remove(world_sdf)`，文件不存在会抛 `FileNotFoundError`。
  - **第 234–235 行：`IfCondition(PythonExpression([use_simulator, ' and not ', headless]))`** → `headless:=true`（小写）会报 `name 'true' is not defined`，启动直接崩；必须写 `True` / `False`。
- `nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py`：参数 `namespace`、`robot_name`、`robot_sdf`、`x_pose`、`y_pose`、`z_pose`、`roll`、`pitch`、`yaw`；第 61–75 行桥接节点用 `configs/turtlebot3_waffle_bridge.yaml`、`expand_gz_topic_names: True`、`use_sim_time: True`；第 77–89 行 `create -string <xacro gz_waffle.sdf.xacro>`。
- `nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml`：`/clock`、`joint_states`、`odom`、`tf`、`imu`、`scan`（GZ→ROS）、`cmd_vel`（ROS→GZ，`geometry_msgs/Twist`）。
- `slam_toolbox/launch/online_async_launch.py`：参数 `autostart`（默认 true）、`use_lifecycle_manager`（默认 false）、`use_sim_time`（**默认 true**）、`slam_params_file`（默认 `config/mapper_params_online_async.yaml`）；节点名 `slam_toolbox`，可执行文件 `async_slam_toolbox_node`。
- `slam_toolbox/config/mapper_params_online_async.yaml`：`odom_frame: odom`、`map_frame: map`、`base_frame: base_footprint`、`scan_topic: /scan`、`use_map_saver: true`、`mode: mapping`、`throttle_scans: 1`、`transform_publish_period: 0.02`、`map_update_interval: 5.0`、`resolution: 0.05`、`minimum_time_interval: 0.5`、`transform_timeout: 0.2`、`enable_interactive_mode: true`、`use_scan_matching: true`、`minimum_travel_distance: 0.5`、`minimum_travel_heading: 0.5`、`do_loop_closing: true` 等。
- `slam_toolbox/srv/SaveMap.srv`：请求 `std_msgs/String name`，响应 `uint8 result`（0 = SUCCESS）；`SerializePoseGraph.srv`：请求 `string filename`，响应 `uint8 result`。
- `map_saver_cli` 用法（`--help`）：`-t <map_topic>`、`-f <mapname>`、`--occ`、`--free`、`--fmt`、`--mode trinary(默认)/scale/raw`。

## 7. 遥控工具（本机实测，2026-12-07）

- `turtlebot3_teleop/script/teleop_keyboard.py`：
  - 第 59 行 `TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']` —— 环境变量没设时直接 `KeyError` 退出。
  - 第 144–150 行：`ROS_DISTRO == 'humble'` 才发 `Twist`，否则发 **`TwistStamped`** 到 `cmd_vel`。本机是 Jazzy → 发 TwistStamped。
  - 桥接配置 `turtlebot3_waffle_bridge.yaml` 第 41–44 行要的是 `geometry_msgs/msg/Twist` → **用 turtlebot3_teleop 机器人不会动**。
- `teleop_twist_keyboard`（模块 `teleop_twist_keyboard.py`）：第 143 行 `stamped` 参数默认 `False` → 默认发 `geometry_msgs/Twist` 到 `cmd_vel`，与桥接匹配。**这是本机该用的遥控工具。**
- `rqt_robot_steering` 可执行文件存在（发布 Twist）。
- `nav2_default_view.rviz` 已内置 Map Display（第 191–203 行，Topic `/map`），Fixed Frame=map，SLAM 时无需手动加 Display。

## 8. 书 → 本机 的关键差异（第 11 章 / 关卡 09，PDF p.104–106）

| 书上的写法 | 本机实际 | 后果 / 替代 |
|---|---|---|
| `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` | 本机无 `turtlebot3_gazebo` | 用 `ros2 launch ros2_demo_bringup tb3_gazebo.launch.py world:=…/tb3_sandbox.sdf.xacro` |
| `export TURTLEBOT3_MODEL=waffle` | launch 不需要；但 `turtlebot3_teleop` 需要 | 用 teleop_twist_keyboard 就不用设 |
| `ros2 run turtlebot3_teleop teleop_keyboard` | Jazzy 下发 TwistStamped | 改用 `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| `ros2 launch nav2_bringup navigation_launch.py` | 本机该 launch `use_sim_time` 默认 false | 纯建图不需要 Nav2；若启动必须传 `use_sim_time:=True` |
| `rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/…` | tb3_gazebo.launch.py 默认已开 RViz | 二者重复；要么跳过，要么 `use_rviz:=false` |
| `map.yaml` 示例 `origin: [0.0, 0.0, 0.0]` | 本机实测 origin 随机器人位置变化（如 `[-0.948, -2.072, 0]`） | 正常，别照抄书上的 0 |
| `ros2 topic pub --once /goal_pose` 边走边建 | 需要 Nav2 的 bt_navigator 在跑 | 纯 SLAM 阶段只能键盘遥控 |

## 9. 巡检包对照 index.md 审查发现（2026-12-14）

对照 `docs/patrol/index.md` 检查 `docs/patrol/patrol.md` 与 `src/ros2_demo_go2_patrol/` 的代码、配置、脚本、launch、RViz，发现以下问题（按影响排序）：

| # | 问题 | 证据 / 影响 | 处理 |
|---|---|---|---|
| A | 巡检前体检的生命周期状态查询只查一次并永久缓存 | `patrol_preflight.py` 的 `poll_lifecycle()` 把第一次 `get_state` 结果存进 `lifecycle_states` 后就不再查；Nav2 刚启动时节点可能还是 inactive/unconfigured，体检会一直等到超时判 `Nav2 生命周期` 失败（单元测试里的假节点直接返回 active，测不出来） | 未 active 的节点按间隔重查，直到 active |
| B | 体检的 `定位（AMCL）` 依赖收到一次 `/amcl_pose`，巡检前第二个体检会收不到 | 用真实 `nav2_amcl` + `map_server`（domain 76，无 Gazebo）实测：机器人静止时 `/amcl_pose` 只在激活时发布 1 条，之后不再发；而 `map→odom` TF 6 秒内发了 85 条。T2 的 `02_run_patrol.sh` 启动体检时 AMCL 已激活、机器人静止，体检会报“没收到 /amcl_pose”而拒绝巡检 | 改用 TF 的 `map→base_footprint` 验证 AMCL 定位并打印位姿 |
| C | RViz 的 AMCL 粒子话题名不对 | `patrol.rviz` 和 `test_package_contract.py` 写的是 `/particlecloud`；本机 Jazzy 的 `nav2_amcl` 二进制和 `nav2_default_view.rviz` 都是 `/particle_cloud`，粒子不会显示 | 改成 `/particle_cloud` 并同步测试 |
| D | `03_monitor.sh` 与自己的帮助和文档矛盾 | 脚本调用 `go2_require_sim`，仿真没起时直接失败退出；但帮助和 `patrol.md` 说“仿真没起来时位姿那一行显示等待定位”（监控节点的 `waiting_line()` 正是为此写的） | 去掉 `go2_require_sim`，监控保持只读可独立启动 |
| E | 巡检客户端中断时仍可能继续下一步（不满足“Ctrl-C 取消当前导航、保存已有记录”） | 最后一个点的 `_inspect()` 里被中断返回后，`_execute()` 会继续进入 `_return_and_charge()`，发出 `return_started` 并发送去充电点的导航目标；`_inspect()` 等待停稳/出图后也没有再查中断，极端情况下还会继续判断/拍照 | 在关键点补中断检查；补集成测试 |
| F | 监控进度跨轮次不清零 | `MonitorState.update()` 不处理 `run_started`；同一个监控终端看着跑第二轮时，成功/跳过计数累加、状态仍是上一轮的 | `run_started` 时清空计数/状态/电量；补测试 |
| G | 点位离设备太近，照片拍不到 HMI 操作屏 | 相机在 `base_footprint` 上方 0.363 m、前伸 0.327 m，水平 FOV 100°（垂直约 83.6°）；原点位 y=±0.40 时相机到操作屏平面约 0.89 m，画面上沿约 1.16 m，而 HMI 屏在 1.21–1.45 m，完全在画面外；且 Nav2 `xy_goal_tolerance=0.25 m`，实际可能更近。与 `patrol.md` 验收“看得到操作面板”矛盾 | 北侧点位改 y=-0.20、南侧 y=+0.20（离设备正面 1.85 m，相机到屏面 1.49 m；最坏情况下机器人朝设备多停 0.25 m，画面上沿 1.471 m，仍覆盖屏幕顶 1.45 m）；同步锚定测试和文档 |
| H | `tools/map_check.py --waypoints` 只检查 `waypoints`，忽略 `charging_point` | `00_selftest.sh` 第 5 步和 `patrol.md` 都声称用正式地图检查了巡检点和充电点；实际第 5 步输出里没有充电点（充电点只被第 3 步 `test_factory_points.py` 覆盖）。`load_waypoints()` 只读 `data.get('waypoints')` | `map_check.py` 识别可选 `charging_point` 并一起检查；补 `tools/test_map_check.py` |

另：`patrol.md` 第 3 节声称的“198 条本包测试 / 414 条旧包测试”是修复前的数字，修复和补测试后按实际自测输出更新。

### 验证结果（2026-12-14）

- `python3 -m pytest tools/test_map_check.py -q -p no:cacheprovider`：5 passed。
- 受影响的本包测试（preflight、monitor、scripts、factory_points、package_contract）：52 passed；巡检客户端集成测试：15 passed。
- `bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh`：从头跑通。6 个包构建成功；本包 **202 passed**（原 198，新增 4 条测试）；旧包 **414 passed**；地图检查输出包含 `charger (567,177) 254 100% OK`；配置摘要显示新点位；两个 launch 参数可读、安装产物齐全，最后输出 `自测通过`。
- 清理：开工前发现并停掉了上一轮遗留的 `map_server`（PID 81438，指向 20261210 的候选地图），自测第 1 步才通过。
- 仍未在 Gazebo 实跑：12 个点的实际导航、照片画面（新点位 y=∓0.20 是否拍到完整操作屏）、RViz 画面和整轮用时，按 `patrol.md` 第 2 节和第 4 节人工确认。

