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
