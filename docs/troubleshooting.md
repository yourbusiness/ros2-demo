# 排障记录（问题 → 诊断 → 原因 → 解法）

> 按书 p.117"调试五步法"记录：TF 先看 → 数据再验 → 日志细读 → 录制回放 → 最小复现。

## 1. `ros_gz_sim create` 卡在 "Requesting list of world names"

- **日期**：2026-12-02 遇到，2026-12-03 诊断
- **现象**：用 launch 一键启动时，`[create-8] [INFO] [ros_gz_sim]: Requesting list of world names.` 之后无任何输出，机器人不出现在 Gazebo。手动两个终端 `gz sim -v 4 -s empty.sdf` / `gz sim -v 4 -g` 可以跑空世界。
- **诊断**（计划 0.3 三步法）：
  1. server `gz sim -r -v 3 -s empty.sdf` 正常：日志出现 `Serving world controls on [/world/empty/control]`、`World [empty] initialized`。
  2. 独立进程 `gz topic -l` 能看到 `/clock`、`/world/empty/...` 全部话题；`gz service -l | grep world` 有 `/gazebo/worlds`；`gz service -s /gazebo/worlds --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V` 返回 `data: "empty"` → **gz-transport 跨进程发现正常**，`.zshrc` 里的 `GZ_PARTITION=gazebo_marcus` + `GZ_IP=127.0.0.1` 组合可用，不必改。
  3. `ros2 run ros_gz_sim create -world empty -name test_box -string '<sdf…>'` 立即返回 `Entity creation successful.`（<1 s），`gz service -s /world/empty/scene/info … | grep test_box` 能查到 → **create 节点本身正常**。
- **结论**：卡住不是 create / transport 的问题，而是**那次 launch 里的 gz server 没有成功服务世界**（server 启动失败、世界文件未就绪或加载中崩溃），create 等不到 `/gazebo/worlds` 响应就一直重试。`[create-8]` 的前缀与 `nav2_bringup/launch/tb3_simulation_launch.py` 内 `spawn_tb3.launch.py` 的 create 节点一致，待 0.4 用真实 TB3 launch 复现并读 server 日志定位。
- **附带发现**：手动跑 server 必须加 `-r`，否则世界是暂停的——不影响 create，但接 ROS 后 `/clock` 不走、TF 时间戳全坏。
- **超时保护技巧**：诊断 create 时用 `perl -e 'alarm 25; exec @ARGV' ros2 run ros_gz_sim create …`，卡住时 25 秒自动退出（exit 142），避免无限等待。
- **2026-12-03 复现结论（真实 TB3 launch）**：`ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False` 中，`[create-3] Requesting list of world names.` 每 5 秒重复一次，**20 秒后**返回 `Entity creation successful.`。原因：这台 Mac 上 gz server 加载 TB3 世界（sandbox 模型 + 雷达/相机/IMU 传感器 + 首次着色器编译）约需 20 秒，create 在轮询等待。**这不是故障，是等待。** 首次启动更慢（着色器缓存为空）。server 侧仅报 `gz_frame_id not defined in SDF` 警告，无害。
- **附带结论**：server-only 模式下 TB3 的 gpu_lidar/IMU 无头渲染在本机可用（`/scan` 5 Hz 有真实距离、`/imu` 200 Hz）。

## 2. Nav2 启动报 "Failed to bring up all requested nodes. Aborting bringup."

- **现象**：`lifecycle_manager_navigation` 日志：`Failed to activate global_costmap because transform from base_link to map did not become available before timeout` → `planner_server`、`bt_navigator` 停在 inactive。
- **原因**：AMCL 默认 `set_initial_pose: false`，收到 `/initialpose` 前不发布 `map→odom`，`base_link→map` 不存在，全局代价地图激活超时。书第 8.1 节："如果 RViz 左下角没有自动变绿，点 Startup"就是指这个。
- **解法**：RViz 里 `2D Pose Estimate` 在机器人真实位置（TB3 默认出生点 x=-2.0, y=-0.5, 朝向 +x）点一下并拖出朝向 → AMCL 发 `map→odom` → 面板里点 `Startup`（或 `ros2 lifecycle manager` 自动重试）。阶段 3 做自己的参数文件时可设 `amcl.set_initial_pose: true` + `initial_pose` 跳过手动步骤。**⚠ 但在本机不要走"二次 Startup"这条路，见 #3。**

## 3. 点 RViz "Startup" 重新 bringup 后，整个 nav2_container 段错误崩溃（本机特有）

- **现象**（2026-12-03）：首次 autostart 因 #2 失败后，在 RViz 面板点 `Startup` → 日志 `Failed to change state for node: controller_server / map_server` → 随后 `[component_container_isolated-8] Magick: abort due to signal 11 (SIGSEGV)` → `process has died [exit code -6]`。amcl / map_server / controller_server / lifecycle_manager 全部消失，`/initialpose` 再无订阅者。
- **原因**：二次 bringup 会重新 configure 各节点，map_server 第二次用 ImageMagick（Magick++）加载地图时在本机 Homebrew 构建里崩溃；所有 Nav2 节点都在同一个组合容器进程里，所以全军覆没。Linux 上没有此问题。
- **解法（已采用）**：用 `ros2_demo_navigation/config/nav2_params.yaml`（官方文件副本）打开 `amcl.set_initial_pose: true` 并设 `initial_pose.x/y/a` = TB3 出生位姿，启动时传 `params_file:=`。这样**第一次** autostart 就全部 active（日志出现两行 `Managed nodes are active`），不再需要点 Startup。
- **备用方案**：启动时加 `use_composition:=False` 让每个节点独立进程（一个节点崩溃不拖垮全部）；若必须重启 Nav2，直接重启整个 launch，不要点 Startup。
- **验证**：2026-12-03 用 `ros2 action send_goal /navigate_to_pose` 发 (1.5, -0.5)：`Goal finished with status: SUCCEEDED`；再发回 (-2.0, -0.5)，14 s 内 `/cmd_vel` 281 条（峰值 0.50 m/s、0.96 rad/s），`/amcl_pose` 从 (1.33,-0.56) 到 (-2.04,-0.48)，`number_of_recoveries: 0`。

## 4. rqt_graph 等工具启动报 `Could not find Qt binding` / `No module named 'pydot'` / `'dot' not found`

- **现象**（2026-12-03）：`ros2 run rqt_graph rqt_graph` 抛 `ImportError: Could not find Qt binding (looked for: 'pyqt', 'pyside')`。tap 的 ROS 包是预编译树，**不含 Python 侧的 Qt 绑定和若干纯 Python 依赖**（RViz/Gazebo 是 C++ Qt，所以它们没事）；tap README 也没列这些。
- **解法（已执行，都可逆）**，装到 python.org 3.11 的用户目录：
  ```bash
  python3.11 -m pip install --user PyQt5 pydot pyqtgraph   # PyQt5 5.15.11 / pydot 4.0.1 / pyqtgraph 0.14.0
  brew install graphviz                                      # 提供 dot 可执行文件，rqt_graph 用它做图布局
  ```
  - `PyQt5`：所有 Python Qt 工具的硬依赖（rqt_*、joint_state_publisher_gui）。PySide2 没有 Python 3.11 的 arm64 轮子，所以只能 PyQt5。
  - `pydot` + `graphviz(dot)`：rqt_graph / rqt_tf_tree（qt_dotgraph）画图用。
  - `pyqtgraph`：rqt_plot 用。
- **验证**：`python3.11 -c "from python_qt_binding import QT_BINDING; print(QT_BINDING)"` → `pyqt 5.15.11`；rqt_graph / rqt_plot / joint_state_publisher_gui 各做 10 s 冒烟测试：存活、0 Traceback。
- **仍会看到的无害警告（忽略）**：`ros2 launch` 开头的 `Failed to load entry point 'security'`（nodl 0.0.22 轮子里的目录名叫 `nODL`，Python 区分大小写导入失败，pip 修不了）、`'nodl_to_policy'`、`'behavior'`（auto_apms_ros2behavior 用了 Python 3.12 的 f-string 语法）、`'yasmin'`（缺 yasmin_pybind_bridge）。均与本项目无关。
- **教训**：这个 Homebrew 包的 Python 依赖要"用到再补"；每遇到 `ModuleNotFoundError`，按报错里的模块名 `pip install --user` 即可。

## 5. launch 里小写布尔值 `true` / `false` 导致 `name 'false' is not defined`

- **现象**（2026-12-07）：`ros2 launch ros2_demo_bringup tb3_nav2.launch.py headless:=true use_rviz:=false` 在任何节点启动前就退出，日志最后一行：
  `[ERROR] [launch]: Caught exception in launch (see debug for traceback): name 'false' is not defined`。
- **原因**：`IfCondition` 会把收到的字符串当 Python 表达式执行。`IfCondition('false')` → `eval('false')` → `NameError`。
  上游 `nav2_bringup/launch/bringup_launch.py` 的 `IfCondition(use_composition)` 也一样，所以 `use_composition:=false` 会踩。
- **解法（已改）**：在 `gz_split.launch.py`、`tb3_gazebo.launch.py`、`tb3_navigation.launch.py` 里先把布尔参数归一化成
  `'True'` / `'False'` 再交给 `IfCondition`；`true/True/false/False` 四种写法都接受。
  直接调上游 launch 时仍建议写 `True` / `False`。
- **验证**：`tb3_nav2.launch.py headless:=true use_rviz:=false` 起栈成功；`/amcl`、`/map_server`、`/controller_server`
  都是 `active [3]`；`/navigate_to_pose` 发 `(0.16, 0.80)` 返回 `SUCCEEDED`，`/odom` 到 `(0.167, 0.790)`。

## 6. xacro 世界文件里用 `--` 做注释分隔线会破坏 XML

- **日期**：2026-12-08 实现厂房世界时发现
- **现象**：`xacro` 或 `gz sdf -k` 解析 `factory_12x10.sdf.xacro` 时报 XML 语法错误，指向注释行。
- **诊断**：XML 注释内容里不允许出现连续两个减号 `--`；用一整排 `-----` 做分隔线会直接让 XML 非法。
- **原因**：XML 规范把 `--` 保留给注释的结束标记 `-->`，解析器看到注释内部的 `--` 就报错。
- **解法（已改）**：世界文件里的注释分隔线全部改成 `===`；以后写 xacro / SDF / URDF 时，注释里不要用 `--` 做装饰线。
- **验证**：`xacro ... headless:=true > /tmp/factory.sdf && gz sdf -k /tmp/factory.sdf` 无报错。

## 7. 新地图保存后，默认 `map:=` 路径仍找不到

- **日期**：2026-12-08 设计厂房流程时预判
- **现象**：`map_saver_cli` 已经把 `factory_12x10.pgm/.yaml` 写进 `src/ros2_demo_navigation/maps/`，但用 `tb3_navigation.launch.py` 的默认地图启动时，map_server 报找不到文件。
- **诊断**：launch 的默认路径是 `install/ros2_demo_navigation/share/ros2_demo_navigation/maps/factory_12x10.yaml`，不是源码目录。
- **原因**：`install/` 是上次 `colcon build` 的产物；`--symlink-install` 对构建之后才出现的新文件不一定立即生效。
- **解法**：
  1. 运行阶段 B/C 时显式传 `map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml`；或
  2. 停掉 Gazebo 后重新 `colcon build --symlink-install`，让新地图进入 `install/ros2_demo_navigation/share/ros2_demo_navigation/maps/`。

## 8. `ros2 bag record` 收到 SIGINT 不退出，脚本的 `wait` 卡住

- **日期**：2026-12-08 建图自测时遇到
- **现象**：建图脚本在 `kill -INT <bag_pid>` 后执行 `wait <bag_pid>`，一直不返回；`ps` 里 `ros2 bag record` 仍在运行，地图保存步骤没有开始。
- **诊断**：`ros2 bag record` 的 CLI 外壳没有把 SIGINT 转发给真正的录制进程；`wait` 等的是外壳，所以永远不返回。
- **原因**：和 `ros2 run` 不转发 SIGINT 是同一类问题。
- **解法**：
  1. 手动 `kill -TERM <bag_pid>`，必要时再 `kill -KILL`；
  2. 脚本里不要无条件 `wait`，先轮询 `kill -0`，超时后升级信号；
  3. 建图结果不受影响，bag 文件可能缺少最后几秒。
- **本次验证**：手动 TERM 后脚本继续，地图保存和 `map_check` 都成功（`map_saver_rc=0`、`map_check_rc=0`）。

## 9. `colcon build` 报 `ModuleNotFoundError: No module named 'ament_package'`

- **日期**：2026-12-08 静态自测时遇到
- **现象**：在 zsh 里 source 过 `setup.zsh`，再在 bash 脚本里跑 `colcon build`，CMake 调 `templates_2_cmake.py` 时找不到 `ament_package`。
- **诊断**：`which python3` 指向 python.org 的 Python 3.11，`PYTHONPATH` 为空；`setup.zsh` 设置的环境没有带进 bash 子进程。
- **原因**：bash 应该 source `setup.bash`，不是 `setup.zsh`；`ament_package` 在 Homebrew ROS 的 `lib/python3.11/site-packages` 里。
- **解法（已改）**：`tools/static_selftest.sh` 现在**总是** `source /opt/homebrew/opt/ros2-jazzy/setup.bash`，并在 source 前后临时 `set +u` / `set -u`。手动跑时也用：
  ```bash
  source /opt/homebrew/opt/ros2-jazzy/setup.bash
  ```
- **验证**：`bash tools/static_selftest.sh` 输出 `5 packages finished [3.82s]`，`ament_package` 不再报错。

## 10. 巡检客户端在 Nav2 刚激活时发出目标，全部被拒绝

- **日期**：2026-12-08 巡检自测时遇到
- **现象**：`tb3_nav2.launch.py` 日志出现 `Managed nodes are active` 后约 5 秒启动 `patrol_client`，7 个航点全部瞬间 `目标被 Nav2 拒绝`，`/patrol/event` 0 条；同一套栈晚 1 分钟再跑就全部正常。
- **诊断**：`ActionClient.wait_for_server()` 返回只说明 `/navigate_to_pose` action server 已经存在，不说明 `bt_navigator` 的行为树、插件和代价地图已经能接收并处理目标。
- **原因**：Nav2 的生命周期节点（当时版本 8 个；当前 `nav2_bringup` 为 12 个）虽然都是 `active [3]`，但 `bt_navigator` 的 action server 在启动瞬间会拒绝新目标，属于启动竞争。
- **解法**：
  1. 测试/脚本里在 `Managed nodes are active` 之后额外等 **10 秒**再发目标；
  2. 不要只检查 `wait_for_server()`，还要检查 `bt_navigator` 的 lifecycle 和实际目标是否被接受；
  3. 失败注入测试已经证明：等栈稳定后，`east_aisle → central_cross → loading_dock → home` 都能正常到达。
- **验证**：重跑巡检时加 10 秒等待，7 个航点全部到达并发出 7 条 `photo:*`。

## 11. `patrol_client` 被 SIGINT 关闭时打印 `Failed to publish log message to rosout`

- **日期**：2026-12-08 巡检自测收尾时遇到
- **现象**：巡检完成后脚本 `kill -INT` 停止 `patrol_client`，日志出现：
  `Failed to publish log message to rosout: publisher's context is invalid`
- **诊断**：`rclpy` 的 signal handler 先关闭 context，异常处理里再调用 `node.get_logger().info()`，此时 rosout publisher 已经失效。
- **原因**：这是关闭顺序问题，不是业务错误；巡检结果和事件都已经完成。
- **解法（已缓解）**：`patrol_client.py` 已捕获 `ExternalShutdownException`，不会再打印整段 traceback；残余这一行 rosout 告警可以忽略。
- **验证**：重跑巡检 7/7 到达、7/7 事件，`pytest 15 passed`；该告警只出现在进程退出瞬间。

## 12. `parameter_bridge` 启动几秒后 SIGBUS，导致没有 `/odom` / `/scan` / `/tf`

- **日期**：2026-12-09 用户手动跑 `tb3_nav2.launch.py` 时遇到
- **现象**：`/map` 看起来没起来，`controller_server` 日志反复报
  `Invalid frame ID "odom" ... frame does not exist`，导航栈卡在 `Activating controller_server`。
- **诊断**：
  1. `~/.ros/log/map_server_*.log` 显示地图已成功加载：`245 X 206 map @ 0.05 m/cell`；
  2. launch 日志显示 `parameter_bridge ... process has died [exit code -10]`；
  3. 因此 `/odom`、`/scan`、`/tf` 都没发布，`controller_server` 的 local_costmap 等不到 `odom` 帧。
- **原因**：`parameter_bridge` 在 macOS 上偶发 SIGBUS（-10），常见诱因是同一 `GZ_PARTITION` 下还有上一轮残留的 `gz sim` / bridge 进程，或 Gazebo 传输层状态不干净。不是地图问题。
- **解法**：
  1. 启动前确认没有残留：`ps aux | grep -E 'gz sim|parameter_bridge' | grep -v grep`；
  2. 必要时给本轮一个独立分区：`export GZ_PARTITION=ros2demo_$(date +%s)`；
  3. 先确认底座，再等 Nav2：
     ```bash
     ros2 topic hz /scan          # 约 5 Hz
     ros2 topic hz /odom          # 约 27.8 Hz
     ros2 run tf2_ros tf2_echo odom base_footprint
     ```
  4. 如果 bridge 又死，换 `headless:=true use_rviz:=false` 复测；本轮用 `gazebo_marcus` + `GZ_IP=127.0.0.1` 分别跑了 headless 和 Gazebo GUI，bridge 都正常，说明是偶发/残留问题。
- **验证**：清理残留后，headless 和 GUI 两种模式 `/scan` 都有 `base_scan`、`/odom` 都有 `odom`，`controller_server` 能正常激活。
- **`/map` 的正确检查方式**：它是 latched topic，`ros2 topic hz /map` 没读数不代表没起来：
  ```bash
  ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable
  ```
  应看到 `width: 245`、`height: 206`、`resolution: 0.05`。

## 13. `teleop_twist_keyboard` 按方向键，车不动也不报错

- **日期**：2026-12-10 把建图遥控换成方向键时确认
- **现象**：在 `ros2 run teleop_twist_keyboard teleop_twist_keyboard` 里按 ↑ ↓ ← →，车不动，终端没有任何提示；按 `i` 才走。
- **诊断**：在私有 domain 里订阅 `/cmd_vel`，往伪终端写入方向键的字节 `ESC [ A`：收到的是一条零速度。
- **原因**：方向键在终端里是三个字节的序列（`ESC [ A` 或 `ESC O A`）。`teleop_twist_keyboard` 的源码用 `sys.stdin.read(1)` 一次读一个字节，键位表写死在脚本里、没有配置项。三个字节都被当成"其它键"，而它对"其它键"的处理就是停车。
- **解法（已采用）**：用建图包自己的方向键遥控节点，两种编码都认：
  ```bash
  ros2 run ros2_demo_mapping teleop_arrow --ros-args \
      --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
  ```
  本机另有一个现成的 `key_teleop` 也能用方向键，但它默认话题是 `key_vel`、默认发 `TwistStamped`，和 TB3 桥接对不上，命令必须写全：
  ```bash
  ros2 run key_teleop key_teleop --ros-args -p twist_stamped_enabled:=false \
      -p forward_rate:=0.15 -p backward_rate:=0.15 -p rotation_rate:=0.5 -r key_vel:=/cmd_vel
  ```
- **验证**：`teleop_arrow` 在伪终端里实测——按住 ↑ 发 0.15 m/s，按住 → 发 -0.5 rad/s，按住 ↓ 发 -0.15 m/s，松开后 0.6 s 内归零，Ctrl-C 后退出码 0 且最后一条是零速度；放进仿真后按住 ↑ 约 1.7 s，车走了 0.345 m（按速度和时间推算应为 0.34 m）。详见 `docs/mapping_60x30_plan.md`。

## 14. `gz sdf -k` 报 `Non-unique names detected in <link name='link'>`

- **日期**：2026-12-10 写 60×30 厂房世界时遇到
- **现象**：`xacro` 展开成功，但 `gz sdf -k` 返回 255，并打印出几百段 `Non-unique names`。
- **诊断**：每段报错里成对出现的是 `<collision name='lintel'>` 和 `<visual name='lintel'>`。
- **原因**：gz 要求同一个 link 里 collision 和 visual 的名字也不能重复。我在宏里给"一个碰撞体 + 对应的外观"起了同一个名字。
- **解法（已改）**：`factory_macros.xacro` 的 `box_vis` / `cyl_vis` 给外观名自动加 `_vis` 后缀；以后在同一个 link 里起名，碰撞体和外观也要错开。
- **验证**：`gz sdf -k` 输出 `Valid.`、返回 0；`python3 -m pytest src/ros2_demo_mapping/test/test_world.py -q` 通过。

## 15. xacro 展开报 `XML parsing error: unbound prefix`

- **日期**：2026-12-10 把世界拆成多个 xacro 文件时遇到
- **现象**：`xacro factory_60x30.sdf.xacro` 返回 2，报 `XML parsing error: unbound prefix: line 3, column 2 when processing file: sub/macros.xacro, included from: world.sdf.xacro`，并提示检查 `xmlns:xacro`。
- **诊断**：入口文件声明了 `xmlns:xacro`，被 `<xacro:include>` 的文件没有。
- **原因**：每个 XML 文件独立解析，命名空间声明不会从入口文件"继承"到被 include 的文件；被 include 的文件只要用了 `xacro:` 前缀，就得自己声明。
- **解法**：每个 xacro 文件的根元素都写上 `xmlns:xacro="http://www.ros.org/wiki/xacro"`。另外被 include 的文件路径是相对"包含它的那个文件"解析的，所以可以写相对路径。
- **验证**：`xacro src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro headless:=true > /tmp/f.sdf` 返回 0。

## 16. 节点一启动就退出：`TypeError: RcutilsLogger.info() takes 2 positional arguments`

- **日期**：2026-12-10 写 `teleop_arrow` 时遇到
- **现象**：节点启动后立刻退出，退出码 1，`/cmd_vel` 上没有任何消息。
- **诊断**：把节点的标准错误接到伪终端里才看到 traceback：`TypeError: RcutilsLogger.info() takes 2 positional arguments but 5 were given`，位置是节点构造函数里的一行日志。
- **原因**：rclpy 的 `get_logger().info()` 只接受一个字符串，不支持 C++ 里 `RCLCPP_INFO(logger, "格式", 参数...)` 那种写法。
- **解法（已改）**：日志消息改用 f-string 拼好再传入。
- **验证**：节点启动时打印 `方向键遥控已启动：linear 0.15 m/s，angular 0.50 rad/s，松键 0.6 s 停车`，并按 10 Hz 发布。
- **教训**：节点"没有输出就退出"时，先确认标准错误真的被看到了，再下结论。
