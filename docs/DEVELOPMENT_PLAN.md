# ROS 2 + Nav2 仿真项目 · 开发流程（4 周冲刺版）

> 依据：《ROS 2 + Nav2 从入门到进阶》（122 页）+ 本机实测环境（2026-12-02）。
> 路线：**混合**——阶段 0–3 用 Nav2 自带的 TurtleBot3 仿真跑通全链路；阶段 4 起自建带雷达的差速机器人替换 TB3，跑同一套 Nav2。
> 节奏：每周约 28–30 h（最低 20 h；若只能 20 h/周，按 5–6 周顺延），主线约 110–120 h ≈ 4 周，第 5 周作缓冲 / 选做。
> 用法（书的"三遍法"）：先通读本计划建立框架；执行时每天只看"今天"的小节；每阶段末对照验收清单打勾，不过关不进下一阶段。

---

## 1. 毕业标准（PDF p.115，最终要能独立做到）

- [ ] 从零搭环境、建图、配置导航，让仿真机器人自主到达任意目标
- [ ] 遇到问题时用分层排查法（TF → 传感器 → 定位 → 规划 → 控制 → 执行；p.115 原文 5 层，17.1 为 7 层）独立定位
- [ ] 读懂并修改 `nav2_params.yaml` 和行为树 XML
- [ ] 写节点 / launch / ActionClient 把导航接入业务逻辑
- [ ] 开发 C++ 自定义插件扩展 Nav2
- [ ] 用 rosbag + RViz + rqt / PlotJuggler 做数据分析与调试

## 2. 本机环境事实（已验证，2026-12-02）

| 项目 | 实际情况 | 对计划的影响 |
|---|---|---|
| 硬件 / 系统 | Apple M1 Pro · 32 GB · macOS 26.5.2 | Gazebo Harmonic + RViz + Nav2 可同时跑；多机器人时关注 RTF |
| ROS 2 | **Jazzy**，Homebrew tap `idesign0/ros2`，formula `ros2-jazzy 26.11.23.13`（keg-only，1998 个包，10.7 GB，预编译 colcon 树） | 没有 `apt`/`rosdep`；装包 = `brew upgrade` 整体升级，平时**不要**动 |
| 环境加载 | `~/.zshrc` 已 `source /opt/homebrew/opt/ros2-jazzy/setup.zsh` | 每个新终端自动可用；工作空间的 `install/setup.zsh` 需手动 source |
| Gazebo | **Harmonic**，`gz sim 8.15.0`，内嵌于 keg（`gz` 是 ruby 包装脚本，系统 ruby 的 PATH 警告可忽略） | `gz sim -s` + `gz sim -g` 分进程已跑通 `empty.sdf`；`ros_gz_sim create` 曾卡住（阶段 0 解决） |
| DDS | `rmw_cyclonedds_cpp`，`lo0` 组播，`ParticipantIndex none` | tap README 明确：Mac 上跑 Nav2 仿真的**必需**配置，已就绪，不要改 |
| gz 传输 | `GZ_IP=127.0.0.1`、`GZ_PARTITION=gazebo_marcus`（非 tap 文档来源） | 所有 gz 进程必须一致；`ros2 launch` 继承环境所以一致。阶段 0 验证它是否真的需要 |
| 工具链 | cmake 4.5.1、Apple clang、Python 3.11.9（python.org）+ colcon | C++/Python 包都能自己编译；无 ninja（用默认 make 即可） |
| Python 库 | 有：rclpy、nav2_msgs、rosbag2_py、numpy、yaml；缺：matplotlib、transforms3d、tf_transformations | 缺的只在数据分析时需要，按需 `python3.11 -m pip install --user` |
| 项目目录 | `~/Desktop/ros2-demo` 已是 colcon 工作空间 + git（main 分支），阶段 0 已完成 | 直接进入阶段 1；新终端记得 `source install/setup.zsh` |

**已确认内置、可直接用的关键包**：Nav2 1.3.14 全家桶（含 MPPI / Smac 2D·Hybrid·Lattice / RPP / nav2_route / collision_monitor / loopback_sim）、slam_toolbox 2.8.5、robot_localization 3.8.4、ros2_control 4.50 + gz_ros2_control 1.2.20 + gz_ros2_control_demos、ros_gz 1.0.25（sim / bridge / image）、**TB3 仿真 `nav2_minimal_tb3_sim`**（waffle SDF/URDF、sandbox 与 empty 两个世界、桥接配置）、TurtleBot4 仿真全套、behaviortree_cpp 4.11.1、turtlebot3_description、turtlesim、demo_nodes、example_interfaces、tf2_tools（`view_frames`）、`check_urdf`、rviz2、rqt_graph / rqt_plot / rqt_robot_steering / rqt_tf_tree、plotjuggler(+ros)、foxglove_bridge、rosbag2（mcap）、launch_testing、nav2_core 头文件（可写插件）。

## 3. 书 → 本机 翻译表（书里的 `sudo apt install` 在本机都不需要）

| 书中写法 | 本机对应 | 备注 |
|---|---|---|
| `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox` | 已内置 | 用 `ros2 pkg list \| grep -E 'nav2\|slam_toolbox'` 核对 |
| `sudo apt install ros-jazzy-turtlebot3* ros-jazzy-gazebo-ros-pkgs` | 已内置 `turtlebot3_description`、`nav2_minimal_tb3_sim`、`ros_gz_*` | `turtlebot3_gazebo` 不存在也不需要（Gazebo Classic 时代） |
| `export TURTLEBOT3_MODEL=waffle` | **不需要** | `tb3_simulation_launch.py` 默认就是 waffle |
| `sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control` | 已内置 | — |
| `sudo apt install ros-jazzy-robot-localization` | 已内置 | — |
| `sudo apt install ros-jazzy-tf2-tools` | 已内置 `tf2_tools` | `view_frames` 默认生成 `frames_<时间戳>.pdf`；用 `-o frames` 后 `open frames.pdf` |
| `sudo apt install ros-jazzy-behaviortree-cpp-v3` + `groot`（1662 端口） | 内置的是 BT.CPP **v4**；Groot2 可选 | 书是 Humble 时代写法；文本读 XML 足够，Groot2 不强求 |
| `sudo apt install liburdfdom-tools` / `brew install urdfdom` | 已内置 `check_urdf` | — |
| `source /opt/ros/jazzy/setup.bash` / `install/setup.bash` | `setup.zsh` | macOS 用 zsh，书 p.79 已提醒 |
| 第 11 章 / 关卡 09 的 `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` | 换成 `ros2 launch nav2_bringup tb3_simulation_launch.py …` 或本计划的分层启动 | 书中此处与 Jazzy 不一致 |
| 第 11 章"终端 1：`turtlebot3_bringup robot.launch.py`（真实 TB3）" | 本计划用 `ros2_demo_bringup` 里的 `tb3_gazebo.launch.py`（只起 Gazebo + 机器人 + 桥接，不起 Nav2） | 真机启动文件不适用仿真 |
| 第 12 章 `nav2_params.yaml` 示例（DWB、`max_vel_x`、`inflation_radius: 0.55`；规划器插件名用 `/`） | 本机 Jazzy 默认 MPPI（`vx_max`）、`inflation_radius: 0.70`、插件名统一 `::` | 以本机 `nav2_params.yaml` 为准；书只作概念参考 |
| 第 16 章 `ros2 launch robot_localization ekf.launch.py`（书里直接给了 YAML，但没说怎么加载） | 该 launch **无参数**（`--show-args` 输出 `No arguments`），固定加载包内 `params/ekf.yaml`（`odom0: example/odom` 是占位） | 自写 launch 或 `ros2 run robot_localization ekf_node --ros-args --params-file <你的 ekf.yaml>` |
| 第 18 章 `bringup_launch.py … odom_frame:=… base_frame:=…` | `bringup_launch.py` 没有这两个参数 | 改用 `unique_multi_tb3_simulation_launch.py use_sim_time:=True autostart:=True` |
| 第 12 章 `default_nav_to_pose_bt_xml` 示例写成 `$(find-pkg-share …)` | YAML 不会展开 launch substitution | 在 `nav2_params.yaml` 里用**绝对路径**指向 BT XML |

## 4. 工程约定（贯穿全程，对齐你的全局规则）

**目录结构**（阶段 0 建立，后续按阶段填充）：

```
~/Desktop/ros2-demo/
├── README.md                      # 项目说明 + 快速启动（阶段 6 完成）
├── docs/
│   ├── DEVELOPMENT_PLAN.md        # 本文件
│   ├── troubleshooting.md         # 问题 → 原因 → 解法（阶段 0 起持续记录）
│   ├── tb3_dataflow.md            # TB3 仿真数据链（阶段 2）
│   ├── checklist_tb3.md / checklist_my_robot.md   # Ch10 接入清单核对结果
│   ├── params_experiments.md      # Ch12 调参实验记录
│   └── project-design.md          # 毕业项目设计（阶段 6）
├── src/
│   ├── ros2_demo_tutorial/        # ament_python  关卡 01–08 的代码
│   ├── ros2_demo_bringup/         # ament_cmake   launch / worlds / 桥接与控制器配置
│   ├── ros2_demo_navigation/      # ament_cmake   nav2 参数、地图、行为树 XML、EKF 配置
│   ├── ros2_demo_description/     # ament_cmake   自建机器人 URDF/Xacro（阶段 4）
│   ├── ros2_demo_patrol/          # ament_python  导航客户端 / 巡检业务（关卡 11 → 毕业项目）
│   └── ros2_demo_nav_plugins/     # ament_cmake   自定义控制器插件（关卡 12）
├── build/ install/ log/           # colcon 产物，不进 git
└── ROS2_Nav2_从入门到进阶.pdf
```

- **git**：`main` 分支直接提交，不另建分支；**一关一个 commit**（原子、可回滚）；每阶段结束打 tag（`v0.0-env`、`v0.1-basics`、`v0.1.5-modeling`、`v0.2-nav2-core`、`v0.3-custom-robot`、`v0.4-debug-multi`、`v1.0-graduate`）。
- **配置**：所有可变参数走 YAML / launch 参数，不在代码里硬编码话题名、路径、速度、半径。
- **构建**：只用 `colcon build --symlink-install`（Python 改完免编译，C++ 需重编）；构建后 `source install/setup.zsh`。构建失败先修构建再继续。
- **验证口径**：说"完成"前必须贴出：`colcon build` 0 错误 → 验收命令实际输出 → `colcon test`（有测试的包）全部通过。
- **测试**：业务逻辑（航点加载、状态机、四元数换算）写 pytest；launch 只做冒烟验证（人工按验收清单跑），不为了测试而测试。
- **日志**：节点里所有关键失败（等待服务器超时、目标被拒、地图加载失败）必须 `get_logger().error/warn`，禁止空 `except`。
- **不改 `~/.zshrc`**：本计划不需要新增环境变量；若你想把工作空间 source 加进 zshrc，自己手动加（建议用别名 `alias ros2demo='source ~/Desktop/ros2-demo/install/setup.zsh'`，避免切换工作空间时叠加污染）。
- **不动系统环境**：不 `brew upgrade`/`brew link --overwrite ros2-jazzy`（tap README 明确警告），不 `pip install` 到系统 Python（用 `python3.11 -m pip install --user`）。

## 5. 总览：阶段 · 周次 · 里程碑

| 阶段 | 天 | 小时 | 对应章节 / 关卡 | 里程碑（过关标准见各阶段末） |
|---|---|---|---|---|
| 0 打通 ROS2 ↔ Gazebo 链路 | Day 1 | 6–8 | 关卡 00，Ch 7 前置 | TB3 一键仿真在 GUI 里跑起来，`/scan` `/odom` `/clock` 正常；`create` 卡住问题有结论 → tag `v0.0-env` |
| 1 ROS 2 基础 | Day 2–4 | ~15 | Ch 0–5，关卡 01–08 | 8 个关卡的过关挑战全部完成，`ros2_demo_tutorial` 构建通过 → tag `v0.1-basics` |
| 2 建模与仿真剖析 | Day 5 | ~6 | Ch 6–7 精读，Ch 7 练习 | 能画出 TB3 数据链；自建世界可用 → tag `v0.1.5-modeling` |
| 3 Nav2 核心 | Day 6–11 | ~25 | Ch 8–14，关卡 09–11 | 建图 → 定位 → 单点导航 → 多点巡检客户端 → tag `v0.2-nav2-core` |
| 4 自建机器人 + 进阶开发 | Day 12–17 | ~30 | Nav2 官方 First-Time Robot Setup，Ch 15–16，关卡 12 | 自建差速机器人接入 Nav2 能导航；自定义控制器插件可用；EKF 融合跑通 → tag `v0.3-custom-robot` |
| 5 调试调优 + 多机器人 | Day 18–20 | ~12 | Ch 17–18 | 自己的排障清单成形；双机仿真各自动起来 → tag `v0.4-debug-multi` |
| 6 毕业项目 | Day 21–25 | ~25 | 关卡 13（项目 A 为主，吸收 C 的 1–2 项） | 自主巡检机器人端到端跑通 3 次 + 文档 → tag `v1.0-graduate` |
| 7（选做）从仿真到实机 | 第 5 周 | — | Ch 19 | 写出"实机首次测试清单"；有实机再做 |

周次（按 28–30 h/周）：**第 1 周** = 阶段 0+1+2；**第 2 周** = 阶段 3；**第 3 周** = 阶段 4；**第 4 周** = 阶段 5 + 阶段 6 的前 3 天；**第 5 周** = 阶段 6 收尾 + 缓冲 / 选做。若只能 20 h/周，整体按 5–6 周顺延。

---
## 6. 阶段 0 · 打通 ROS 2 ↔ Gazebo 链路（Day 1，6–8 h）

**目标**：把"两个终端跑 empty.sdf"升级为"一条命令跑起 TB3 + Nav2"，并弄清 `create` 为什么卡住。对应关卡 00 + Ch 7 前置。

### 0.1 初始化仓库与目录（30 min）

```bash
cd ~/Desktop/ros2-demo
git init -b main
mkdir -p src docs
cat > .gitignore <<'EOF'
build/
install/
log/
__pycache__/
*.pyc
.DS_Store
frames*.pdf
EOF
brew pin ros2-jazzy            # 防止 brew upgrade 意外升级 ROS（升级是独立决策）
```

`README.md` 先写 3 行（项目是什么、环境、状态），阶段 6 再补全。

### 0.2 环境自检 = 关卡 00（30 min）

```bash
echo $ROS_DISTRO $RMW_IMPLEMENTATION $GZ_PARTITION $GZ_IP
# 期望：jazzy rmw_cyclonedds_cpp gazebo_marcus 127.0.0.1
ros2 pkg list | wc -l                                   # ≈ 1998
# 终端 A / B
ros2 run demo_nodes_cpp talker
ros2 run demo_nodes_py listener                         # 能互通
ros2 run turtlesim turtlesim_node                       # 窗口出现
ros2 run turtlesim turtle_teleop_key                    # 方向键能动
ros2 run rqt_graph rqt_graph                            # 能看到 talker/listener 连线
rviz2                                                    # 首次启动可能 10–20 s，正常
ros2 doctor                                              # 记录 warning，不修（macOS 常见网络类提示）
python3 -c "import rclpy, numpy, yaml, rosbag2_py; print('py ok')"
```

**构建链验证**（书里没写但必须做，确认能在 Homebrew ROS 上编译自己的包）：

```bash
mkdir -p /tmp/ros2_build_test/src && cd /tmp/ros2_build_test/src
ros2 pkg create hello_check --build-type ament_python --dependencies rclpy
cd .. && colcon build --symlink-install && source install/setup.zsh
ros2 run hello_check talker 2>/dev/null || ros2 pkg executables hello_check   # 能运行示例节点
rm -rf /tmp/ros2_build_test
```

过关挑战（书 p.80）：1 不看教程跑通 talker/listener；2 说清 source / shell / 环境变量关系；3 rqt_graph 看到连线。

### 0.3 Gazebo 链路三步诊断（2–3 h）—— 解决 `create` 卡住

> 关键提醒：你现在的命令 `gz sim -v 4 -s empty.sdf` **没有 `-r`**，世界是暂停的。接 ROS 时必须加 `-r`（或在 GUI 点播放），否则 `/clock` 不走、TF 时间戳全坏。

**第 1 步：server + GUI（已知可行，补 `-r`）**

```bash
# 终端 A
gz sim -r -v 3 -s empty.sdf
# 终端 B
gz sim -v 3 -g
```

**第 2 步：第三个终端验证 gz-transport 跨进程发现**

```bash
# 终端 C
gz topic -l | head                 # 期望看到 /world/empty/... 一堆话题、/clock、/stats
gz service -l | grep worlds        # 期望：/gazebo/worlds
gz service -s /gazebo/worlds --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V --timeout 5000 --req ''
# 期望返回 data: "empty"
```

**第 3 步：spawn 一个方块（`create` 节点本身）**

```bash
# 终端 C
ros2 run ros_gz_sim create -world empty -name test_box -string '<?xml version="1.0"?><sdf version="1.9"><model name="test_box"><pose>0 0 0.5 0 0 0</pose><link name="link"><collision name="collision"><geometry><box><size>0.5 0.5 0.5</size></box></geometry></collision><visual name="visual"><geometry><box><size>0.5 0.5 0.5</size></box></geometry></visual></link></model></sdf>'
# 期望：... Entity creation OK；GUI 中出现一个方块
```

**决策树**（把结论写进 `docs/troubleshooting.md`）：

| 现象 | 结论 | 处理 |
|---|---|---|
| 第 2 步 `gz topic -l` 为空 / 没有 `/gazebo/worlds` | gz-transport 发现没通 | 核对 A/B/C 三终端 `echo $GZ_PARTITION $GZ_IP` 一致；三边同时 `unset GZ_PARTITION GZ_IP` 再试；`gz topic -l -v 4` 看发现日志；哪个组合能通就固定到 `.zshrc`（你手动改） |
| 第 2 步正常，第 3 步卡在 `Requesting list of world names` | `create` 进程的问题 | 在终端 C `env \| grep -E 'GZ_\|RMW'` 与 A 比较；试 `ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=empty entity_name:=test_box model_string:='<上面的 sdf>'`；仍卡住 → 记录为已知问题，用第 2 步的 `gz service -s /world/empty/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 --req 'sdf: "…", allow_renaming: true'` 直接调用作为绕过 |
| 第 1 步 server 起不来 | 世界 / 渲染问题 | 看 server 终端日志；换 `empty.sdf` 以外的世界前先用 TB3 的 `tb3_empty_world.sdf.xacro` |

### 0.4 时钟桥 + TB3 一键启动（Ch 7.2，1–2 h）

先用最小的桥验证 ROS 能拿到仿真时钟（终端 D，server 仍在跑）：

```bash
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
ros2 topic hz /clock              # 期望接近仿真步频（如 ~50–1000 Hz，看 RTF）
```

然后跑 Nav2 官方一键仿真（这就是书 7.2 / 8.1 的命令，本机不需要 export TURTLEBOT3_MODEL）：

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

> 本机若复现阶段 0 记录中的配置，请加上 `params_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/config/nav2_params.yaml`（`amcl.set_initial_pose: true`），并且**不要点 RViz 的 Startup**（见 0.6 的段错误记录）。用 stock 参数时，启动后先在 RViz 设 2D Pose Estimate。

启动后核对（另开终端）：

```bash
ros2 topic list -t | grep -E 'scan|odom|cmd_vel|tf|clock|map|imu'
ros2 topic hz /scan               # TB3 雷达约 5 Hz（以 SDF 的 update_rate 为准）
ros2 topic hz /odom
ros2 run tf2_tools view_frames -o frames && open frames.pdf     # odom→base_footprint→base_link→base_scan 已有；map→odom 要设初始位姿后才出现
ros2 lifecycle get /bt_navigator  # active（autostart 默认 true）
```

RViz 操作（细节留到阶段 3）：`2D Pose Estimate` 在机器人位置点一下拖出朝向 → `Nav2 Goal` 点一个目标 → 机器人过去。**看到这一幕 = 阶段 0 的核心目标达成**。

### 0.5 封装"一键启动" `ros2_demo_bringup`（1–2 h）

把两终端模式变成一个 launch，作为之后所有自建 launch 的模板：

```bash
cd ~/Desktop/ros2-demo/src
ros2 pkg create ros2_demo_bringup --build-type ament_cmake
```

写 `launch/gz_split.launch.py`（≈40 行）：`DeclareLaunchArgument('world', default='empty.sdf')` + `ExecuteProcess(cmd=['gz','sim','-r','-v','3','-s', world], name='gz_server')` + `ExecuteProcess(cmd=['gz','sim','-v','3','-g'], name='gz_gui')`；`CMakeLists.txt` 里 `install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})`。用它复现 0.3 第 3 步的方块 spawn（launch 内加 `ros_gz_sim create` 节点）作为验证。

### 0.6 阶段 0 验收

- [x] `gz_split.launch.py` 一条命令起 server + GUI，`test_box` 能 spawn（headless 变体已验证；GUI 变体与你手动的 `gz sim -g` 同一条命令）
- [x] `tb3_simulation_launch.py headless:=False` 跑通，RViz 里发目标机器人会动（2026-12-03 用户用 Nav2 Goal 确认）
- [x] `docs/troubleshooting.md` 记录了 `create` 卡住的真实原因与解法
- [x] `git log` 有阶段 0 的 commit，打 tag `v0.0-env`

**阶段 0 执行记录（2026-12-02 ～ 12-03）**
- `create` "卡住" = server 加载 TB3 世界约 20 s，create 在轮询等待，不是故障（troubleshooting #1）。
- 本机特有：点 RViz Startup 二次 bringup → `nav2_container` 段错误。解法：用 `ros2_demo_navigation/config/nav2_params.yaml`（`amcl.set_initial_pose: true`），启动命令见 README；**以后不要点 Startup**（troubleshooting #3）。
- 首次 autostart 因无初始位姿而失败是标准行为（troubleshooting #2），上面的参数已绕开。
- `ros2 pkg create` 模板是空包（无示例节点）；构建链（ament_python / ament_cmake、cmake 4.5）已验证可用。
- rviz2 在本机用 OpenGL 2.1 上下文，地图着色器报 GLSL 链接错误但地图仍可见；若以后显示异常，优先换 Foxglove/PlotJuggler 或查 RViz 渲染设置。

---
## 7. 阶段 1 · ROS 2 基础（Day 2–4，~15 h）

对应 Ch 0–5 + 关卡 01–08。读与做交替：每天 1 h 读章节、3 h 做关卡、0.5 h 过关挑战、0.5 h 记录 + commit。所有代码放 `ros2_demo_tutorial`（ament_python）。

```bash
cd ~/Desktop/ros2-demo/src
ros2 pkg create ros2_demo_tutorial --build-type ament_python \
  --dependencies rclpy std_msgs geometry_msgs example_interfaces turtlesim tf2_ros
```

| 天 | 读 | 做（关卡） | 包内产出 | 本机注意 | 过关标准 |
|---|---|---|---|---|---|
| Day 2 上午 | Ch 0（全局认知、0.4 路线图） | — | — | 书说"先跑通再理解"，你阶段 0 已经跑通了一次 | 能向别人解释 0.3 的五层拼图（感知/状态估计/定位建图/Nav2 决策/执行；TF 是贯穿线） |
| Day 2 上午 | Ch 1 | 对照 `ros2 pkg list \| grep -E 'nav2\|slam_toolbox\|turtlebot3'` | — | 用第 3 节翻译表替代 apt | 1.6 清单除 apt 项外全勾 |
| Day 2 下午 | Ch 2.1 + Ch 4.1–4.2、4.4（节点、包、工作空间、Python 节点、编译运行） | 关卡 01 Hello World | `hello_node.py` + `setup.py` 入口 | `colcon build --symlink-install` 后 `source install/setup.zsh` | 挑战 1–3（p.83） |
| Day 2 下午 | Ch 2.2 + Ch 4.2（话题、发布/订阅） | 关卡 02 发布订阅 | `pubsub.py`（`talker`/`listen` 两种入口） | `ros2 topic hz` / `rqt_graph` 验证 | 挑战 1–3（p.86） |
| Day 3 上午 | Ch 2.3 + Ch 4.5（服务） | 关卡 03 服务 | `service_demo.py`、`service_client.py` | — | 挑战 1–2（p.89） |
| Day 3 上午 | Ch 2.4 + Ch 4.6（动作） | 关卡 04 动作 | `action_demo.py` | 这关是理解 Nav2 接口的钥匙，别赶 | 挑战 1–3（p.92） |
| Day 3 下午 | Ch 2.5 + Ch 4.7 + Ch 5.2–5.3（参数、launch、YAML） | 关卡 05 参数与 launch | `param_node.py`、`launch/multi.launch.py` | `data_files` 要装 launch 目录；参数走 YAML | 挑战 1–3（p.94–95） |
| Day 4 上午 | Ch 5.4（TF2） | 关卡 06 TF2 | `tf_broadcaster.py`、`tf_listener.py` | `view_frames -o frames` 后 `open frames.pdf` | 挑战 1–3（p.98） |
| Day 4 下午 | Ch 6.1–6.3（URDF/Xacro；6.4 footprint 阶段 2 再精读） | 关卡 07 URDF | `urdf/my_bot.urdf`、`launch/display.launch.py` | `check_urdf` 已内置；RViz 用 RobotModel | 挑战 1–3（p.101） |
| Day 4 下午 | Ch 3（CLI 复习） | 关卡 08 小海龟闭环 | `turtle_auto.py` | `turtlesim` 已内置；思考题：这就是 P 控制器 | 挑战 1–3（p.104） |

Ch 4 的 C++ 节点（4.3）建议 Day 3 下午用 1 h 做一遍（若当天已满，移到 Day 4 上午）：`ros2 pkg create ros2_demo_cpp_hello --build-type ament_cmake --dependencies rclcpp std_msgs`（可放同工作空间，用完删或保留），验证 C++ 编译链，为关卡 12 铺路。

**阶段 1 验收**：`colcon build` 0 错误；8 个关卡的 `ros2 run`/`ros2 launch` 入口全部可运行（关卡 05/07 用 launch）；每关一个 commit；tag `v0.1-basics`。

---

## 8. 阶段 2 · 建模与仿真剖析（Day 5，~6 h）

对应 Ch 6–7；Ch 6.1–6.3 已在阶段 1 为关卡 07 读过，本阶段重点 6.4 footprint、6.5 官方示例和 Ch 7 仿真剖析。目标：**看懂 TB3 仿真是怎么拼起来的**，这决定你阶段 4 自建机器人怎么做。

1. **Ch 6 精读**（1 h）：重点 6.4 footprint——TB3 的 `robot_radius: 0.22` 从哪来（`nav2_params.yaml`），以及 6.5 官方 TB3 description 的组织方式。
2. **解剖 TB3 仿真**（2 h），按顺序读并写进 `docs/tb3_dataflow.md`：
   - `$(ros2 pkg prefix nav2_minimal_tb3_sim)/share/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro`：传感器（`gpu_lidar` / `depth` / `imu`）、`gz-sim-diff-drive-system`（订阅 `/cmd_vel`，发布 `/odom`、`/tf`）、`gz-sim-joint-state-publisher-system`
   - `worlds/tb3_sandbox.sdf.xacro`、`worlds/tb3_empty_world.sdf.xacro`：世界级系统插件（physics / user-commands / scene-broadcaster / sensors / imu；scene/sensors/imu 仅在非 headless 时加载）
   - `configs/turtlebot3_waffle_bridge.yaml`：哪些 gz 话题被桥到 ROS（scan / odom / tf / joint_states / imu / clock …）
   - `launch/spawn_tb3.launch.py` 与 `nav2_bringup/launch/tb3_simulation_launch.py`：server 进程 + GUI 进程 + `create -string "$(xacro …)"` + 桥接 + robot_state_publisher + bringup_launch
   - 画出 Ch 7.3 的数据链：Gazebo 传感器 → gz 话题 → `parameter_bridge` → ROS 话题 → Nav2 → `/cmd_vel` → 桥 → gz diff-drive → 轮子
3. **Ch 7 练习**（1 h）：练习 1 用 `rqt_graph` 和 `ros2 topic info /cmd_vel -v` 找出 `/cmd_vel` 的实际发布者与订阅者；Jazzy 默认链路里 `controller_server` 发 `cmd_vel_nav`，`/cmd_vel` 由 `velocity_smoother`/`collision_monitor` 输出，不要预设答案；练习 2 `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` 让 TB3 直行，`Ctrl-C` 停；练习 3 `mkdir -p ~/bags && ros2 bag record /scan /odom /cmd_vel -o ~/bags/tb3_run1`。
4. **use_sim_time 实验**（Ch 7.4，30 min）：`ros2 param get /controller_server use_sim_time` 为 true；停掉 bridge 看 Nav2 的 TF 报错长什么样——记住这个报错。
5. **自建世界**（1.5 h）：复制 `tb3_empty_world.sdf.xacro` 到 `ros2_demo_bringup/worlds/demo_world.sdf.xacro`，用 `<model><link><geometry><box>`（或单独的模型文件）加 2 个 box 和 1 面墙作障碍；`<include>` 只用于引用模型 URI；用 `ros2 launch nav2_bringup tb3_simulation_launch.py world:=<绝对路径>` 启动，RViz 里看到障碍。

**验收**：`docs/tb3_dataflow.md` 能让你自己复述数据链；`demo_world` 可用；tag `v0.1.5-modeling`。

---

## 9. 阶段 3 · Nav2 核心（Day 6–11，~25 h）

对应 Ch 8–14 + 关卡 09–11。全程用 TB3 仿真（`tb3_simulation_launch.py` 或分层启动）。

### 9.1 Ch 8 初体验（Day 6，3 h）
- `tb3_simulation_launch.py headless:=False`；RViz：`2D Pose Estimate`（发 `/initialpose`，看粒子云）→ `Nav2 Goal`（发 `/navigate_to_pose`）。
- 本机若沿用阶段 0 记录的 `nav2_params.yaml`（`amcl.set_initial_pose: true`），启动时加 `params_file:=<绝对路径>`；不要点 Startup，避免 `nav2_container` 段错误。
- 命令行发目标（8.4）：`ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.5}, orientation: {w: 1.0}}}}" --feedback`
- 观察数据流（8.5）：`ros2 topic echo /cmd_vel`、`/amcl_pose`、`ros2 run tf2_ros tf2_echo map odom`、`ros2 topic hz /scan`
- 边玩边想（8.6）：在 GUI 里拖一个箱子挡路看避障/恢复；目标设在墙后看绕路；连点两个目标看抢占
- 练习 1–3（p.38）

### 9.2 Ch 9 架构（Day 6，2 h）
- `ros2 node list`、`ros2 action list -t`，把 9.1/9.2 表格里的每个服务器对应到节点名和动作名（`/compute_path_to_pose`、`/follow_path`、`/spin`、`/backup`、`/wait`、`/smooth_path`、`/follow_waypoints`）
- RViz 添加 `Global Costmap` / `Local Costmap` 显示，理解 9.4（全局 = 整图 + 静态层，局部 = 3 m 滑动窗口 + odom 系）
- 练习 1–3（p.41）

### 9.3 Ch 10 接入清单（Day 7，2 h）
- 对 TB3 仿真逐项跑 10.8 的 5 组验证命令，结果写入 `docs/checklist_tb3.md`（这张表阶段 4 对自建机器人重做一遍）
- 理解 10.2 的 TF 树：TB3 实际是 `map`（AMCL/SLAM 发）→ `odom`（diff-drive 插件经桥接发）→ `base_footprint` → `base_link` → `base_scan`（本机 AMCL 的 `base_frame_id` 也是 `base_footprint`）；自建机器人再换成你自己的 `base_link`/`laser_frame`
- 练习 1–3（p.45）在仿真里做

### 9.4 Ch 11 SLAM 与 AMCL（Day 7–8，6 h）
先建导航包：`cd src && ros2 pkg create ros2_demo_navigation --build-type ament_cmake`（装 `config/`、`maps/`、`behavior_trees/`）。

**建图（11.2）**——先一键，再分层：
- 一键：`ros2 launch nav2_bringup tb3_simulation_launch.py slam:=True headless:=False`
- 分层（书推荐，真正理解每一层）：
  1. 写 `ros2_demo_bringup/launch/tb3_gazebo.launch.py`：`gz_split`（world 默认 `demo_world`）+ `IncludeLaunchDescription(nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py)`，**不含 Nav2**
  2. `ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True`
  3. `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true`
  4. `rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz`
  - 遥控：`ros2 run teleop_twist_keyboard teleop_twist_keyboard`（或 `ros2 run turtlebot3_teleop teleop_keyboard`），慢走稳转，走遍 `demo_world`
  - 保存：`ros2 run nav2_map_server map_saver_cli -f src/ros2_demo_navigation/maps/demo_world` → 检查 `.yaml` 的 `resolution` / `origin`
- 书中此处用 `turtlebot3_gazebo`，Jazzy 下按上面替换（见第 3 节）

**定位（11.3–11.5）**：
- `ros2 launch nav2_bringup localization_launch.py map:=<maps/demo_world.yaml> use_sim_time:=True` + `navigation_launch.py` + RViz
- 设初始位姿；`ros2 topic echo /amcl_pose` 看协方差收敛；`tf2_echo map odom` 持续更新
- 读 `nav2_params.yaml` 的 `amcl:` 段（`max_particles`、`laser_model_type`、`update_min_d/a`）
- 全局重定位：`ros2 service call /reinitialize_global_localization std_srvs/srv/Empty`
- 练习 1–4（p.48）：在仿真里做；练习 3 故意设错初始位姿看能否收敛
- 对比 11.4：SLAM 模式 `map→odom` 由 slam_toolbox 发；AMCL 模式由 AMCL 发；**二者绝不同时开**

### 9.5 Ch 12 参数详解（Day 9–10，5 h）
- 复制 `/opt/homebrew/opt/ros2-jazzy/share/nav2_bringup/params/nav2_params.yaml` → `ros2_demo_navigation/config/nav2_params.yaml`，之后所有启动都传 `params_file:=` 指向它
- 对照书逐段读（12.1–12.7），在文件里加中文注释
- 本机 Jazzy 默认 `FollowPath.plugin` 是 `nav2_mppi_controller::MPPIController`，书 12.1–12.7 的 DWB 参数（`max_vel_x` 等）是 Humble 示例；以下实验按 MPPI 改写。若想按书做 DWB，先把插件换成 `dwb_core::DWBLocalPlanner` 并补齐 DWB 参数。
- 三个实验，结果写 `docs/params_experiments.md`（每项录一段 bag 作证据）：
  1. `inflation_radius` 减半（本机默认 0.70 → 0.35；书里示例是 0.55），看窄通道表现（练习 1）
  2. `ros2 param set /controller_server FollowPath.vx_max 0.4` 在线调速（练习 2；MPPI 用 `vx_max`；若换回 DWB 则是 `max_vel_x`），满意再写回 YAML
  3. 控制器 MPPI → `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`（练习 3；若按书做 DWB，则 DWB → RPP；参数体系不同，对照 `ros2 param describe /controller_server` 看名字），有余力再对比 MPPI 与 RPP 的表现
- 书里的"调参心法"（p.53）抄进你的 `troubleshooting.md`

### 9.6 Ch 13 行为树（Day 10，3 h）
- 读 `$(ros2 pkg prefix nav2_bt_navigator)/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`，对照 13.3 逐句读懂
- 复制到 `ros2_demo_navigation/behavior_trees/`，把 `RateController hz="1.0"` 改成 `0.5`，在 `nav2_params.yaml` 的 `bt_navigator.default_nav_to_pose_bt_xml` 用**绝对路径**指向它（书 p.49 的 `$(find-pkg-share …)` 是 launch substitution，YAML 不会展开），重启对比对动态障碍的反应（练习 2）
- 练习 1、3：Groot2 可选（BT.CPP v4，端口参数以 `ros2 param describe /bt_navigator groot_server_port` 为准）；不做 Groot 也能过关

### 9.7 Ch 14 实战 + 关卡 11（Day 11，5 h）
- 命令行多点：`ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses "{poses: […]}" --feedback`（14.2 方式 A）
- 建包：`cd src && ros2 pkg create ros2_demo_patrol --build-type ament_python --dependencies rclpy nav2_msgs geometry_msgs`
- `nav_client.py`：书 14.3 的健壮 NavigateToPose 客户端（等待服务器、反馈、结果、日志）
- `patrol_client.py`（关卡 11）：航点从 `config/patrol_points.yaml` 读（不硬编码）；逐点导航；到点发布 `patrol/event`（"拍照"事件）；**失败重试 1 次后跳过**（过关挑战 3）
- pytest：航点 YAML 加载、yaw→四元数、状态机的"失败跳过"分支（纯逻辑，不依赖 Nav2）
- 过关挑战 1–3（p.112）；练习 1–3（p.62）：练习 3 用 `ros2 bag record` 录全程，`plotjuggler` 打开看 `/cmd_vel` 曲线

**阶段 3 验收**：纯命令行完成"分层启动 → SLAM 建图保存 → AMCL 定位 → `patrol_client` 走完 4 个点并打印事件"；`colcon build` 0 错误、`colcon test` 通过；tag `v0.2-nav2-core`。

---

## 10. 阶段 4 · 自建机器人 + 进阶开发（Day 12–17，~30 h）

### 10.1 自建差速机器人（Day 12–13，10 h）
参考：Nav2 官方 **First-Time Robot Setup Guide**（书 7.5 / 10 提到）+ 本机 `gz_ros2_control_demos` 的 `urdf/test_diff_drive.xacro.urdf` 和 `config/diff_drive_controller.yaml`（它们没有雷达，正好练手）。

- `ros2 pkg create ros2_demo_description --build-type ament_cmake --dependencies urdf xacro`：`urdf/my_robot.urdf.xacro`（底盘 + 两驱动轮 + 万向轮 + 雷达 + IMU；`xacro:property` 管尺寸；`<gazebo>` 标签里 `gpu_lidar` 与 `imu` 传感器、`<plugin filename="gz_ros2_control-system">` 的 ros2_control 标签）
- `ros2_demo_bringup`：
  - `config/controllers.yaml`：`joint_state_broadcaster` + `diff_drive_controller`（左右轮关节名、`wheel_separation`、`wheel_radius`、`enable_odom_tf`、`use_stamped_vel: false`；`gz_ros2_control_demos` 自带配置是 `true`，复制后要同步改成 `false`，与 Nav2 默认的 `Twist` 一致）
  - `config/my_robot_bridge.yaml`：只桥 `/clock`、`/scan`、`/imu`（有相机再加相机话题）。**不要桥 `/odom`、`/joint_states`、`/tf`**：`/odom` 和 odom→base_link 由 `diff_drive_controller` 发，`/joint_states` 由 `joint_state_broadcaster` 发，TF 由 `robot_state_publisher` 发；参考 `diff_drive_example.launch.py` 只桥 `/clock`
  - `launch/my_robot.launch.py`：`robot_state_publisher`（xacro）+ `gz_split`（`demo_world`）+ `create -topic robot_description` + `parameter_bridge` + 两个 `spawner`（用 `OnProcessExit` 串起来，照 `diff_drive_example.launch.py`）
- 调试到能用：`ros2 topic pub -r 10 /cmd_vel …` 机器人在 Gazebo 里走直线并转弯；`/scan` `/odom` `/joint_states` 有数据；`view_frames` 树完整；`gz stats` 看 RTF ≈ 1.0
- 常见坑：轮子惯量/碰撞体设错导致抖动或下陷；`gazebo` 标签里的 `<parameters>` 路径要用 launch 替换而不是相对路径；每个节点都要 `use_sim_time: true`；激光 `frame_id` 必须与 URDF 里的 link 名一致

### 10.2 自建机器人接入 Nav2（Day 14，4 h）
- 对自建机器人重做 Ch 10 清单 → `docs/checklist_my_robot.md`
- `nav2_params.yaml` 复制一份为 `config/nav2_params_my_robot.yaml`，按实际尺寸改 `robot_radius`/`footprint`、速度上限
- SLAM 建图 → `maps/demo_world_my_robot`；AMCL + 导航；对比 TB3 的表现差异并记录原因

### 10.3 关卡 12 自定义控制器插件（Day 15–16，6 h）
- `ros2 pkg create ros2_demo_nav_plugins --build-type ament_cmake --dependencies rclcpp nav2_core nav2_costmap_2d pluginlib geometry_msgs nav_msgs tf2_ros`
- 按书 15.1/15.3 + 关卡 12 骨架（15.2 是全局规划器示例 `createPlan`，不是控制器）：`MyController : nav2_core::Controller`（`configure/activate/deactivate/cleanup/computeVelocityCommands/setPlan`），先恒速 → 过关挑战 1 按距离减速 → 过关挑战 2 用 lookahead 真正跟踪路径
- 插件 XML + `pluginlib_export_plugin_description_file(nav2_core …)` + `install(FILES … DESTINATION share)`；`nav2_params_my_robot.yaml` 里 `FollowPath.plugin: "ros2_demo_nav_plugins::MyController"`
- 编译：`colcon build --packages-select ros2_demo_nav_plugins --event-handlers console_direct+`；若链接报错先查 `ament_target_dependencies` 是否漏了 `nav2_core`/`nav2_costmap_2d`
- 过关挑战 3（恢复插件：卡住时原地转 90°）选做
- 用 Groot2 看 BT 不是必需；用 `ros2 control` 与 RViz 的 Path 显示验证

### 10.4 Ch 16 EKF 多传感器融合（Day 17，4 h）
- 在自建机器人上做（TB3 的 `odom→base_link` 由 gz 插件发，改它要拷 xacro，不值得）
- `diff_drive_controller` 设 `enable_odom_tf: false`；`config/ekf.yaml` 以 `$(ros2 pkg prefix robot_localization)/share/robot_localization/params/ekf.yaml` 为模板复制修改：
  - `odom0: /odom`；书 16.2 的 `odom0_config` 实际是 **x, y, vyaw**（数组第 0、1、11 位为 true；书上把第 12 位注释成 az 是错的）。若想融合姿态 yaw，把第 5 位设 true，并注意不要与 IMU 的 vyaw 重复融合。
  - `imu0: /imu` 用第 11 位 vyaw（角速度 z）。
  - `two_d_mode: true`。
- `ros2 launch robot_localization ekf.launch.py` **没有 `ekf_yaml` 参数**（`--show-args` 输出 `No arguments.`，且固定加载包内 `params/ekf.yaml`，其中 `odom0: example/odom` 只是占位）。自己写一个 launch（`Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', parameters=[<你的 ekf.yaml>])`），或 `ros2 run robot_localization ekf_node --ros-args --params-file <你的 ekf.yaml>`。
- 验证：`rqt_plot` 对比融合前后 `/odom` 的 yaw 抖动；练习 2 故意把 IMU 装反看异常，再改回

**阶段 4 验收**：自建机器人在 `demo_world` 里 SLAM → AMCL → 自主导航到目标；用自定义控制器也能到点；EKF 节点运行且 TF 无冲突；`colcon build`/`colcon test` 通过；tag `v0.3-custom-robot`。

---

## 11. 阶段 5 · 调试调优 + 多机器人（Day 18–20，~12 h）

### 11.1 Ch 17 分层排查演练（Day 18，6 h）
- 按书 17.1 七层，对自建机器人**故意制造故障并记录现象**：停 bridge（scan 消失）→ 某节点 `use_sim_time` 设 false（TF extrapolation 报错）→ footprint 设成 2 倍（窄道卡住）→ 停 odom（规划器拿不到位姿）
- rosbag 工作流（17.3）：`mkdir -p ~/bags && ros2 bag record -a -o ~/bags/debug1` → `ros2 bag play ~/bags/debug1 --clock` → PlotJuggler 打开 mcap 看 `/cmd_vel` 与 `/scan`
- 可选：`python3.11 -m pip install --user matplotlib transforms3d`，写 `scripts/plot_bag.py` 读 `/cmd_vel` 画曲线（rosbag2_py 已有）
- 产出：`docs/troubleshooting.md` 正式版 = 你自己的 17.5 速查表 + 书 p.117 的"调试五步法"
- 练习 1–3（p.68）

### 11.2 Ch 18 多机器人（Day 19，4 h）
- `ros2 launch nav2_bringup unique_multi_tb3_simulation_launch.py use_sim_time:=True autostart:=True`（`autostart` 默认 false、`use_sim_time` 默认 false，必须显式打开；先 `--show-args` 看其他参数；两台 TB3、`robot1`/`robot2` 命名空间、两套 Nav2，参数在 `nav2_multirobot_params_1/2.yaml`）
- `rqt_graph` 确认话题隔离；`view_frames` 看 `map → robot1/odom → robot1/base_footprint → robot1/base_link`（以实际输出为准；本机多机参数里 AMCL 用 `base_footprint`）；分别给 `/robot1/navigate_to_pose`、`/robot2/navigate_to_pose` 发目标
- 观察 `gz stats` 的 RTF 与 CPU；低于 0.7 就改 headless
- 练习 1–3（p.70）

### 11.3 性能调优（Day 20，2 h）
- 按 17.6：AMCL 粒子数、代价地图更新频率、headless、关掉不用的可视化，各改一项记一次 RTF/CPU，写进 `params_experiments.md`

**验收**：`troubleshooting.md` 覆盖至少 5 个你亲手复现的故障；双机各自动起来；tag `v0.4-debug-multi`。

---

## 12. 阶段 6 · 毕业项目：自主巡检机器人（Day 21–25，~25 h）

关卡 13 项目 A 为主，吸收项目 C 的 1–2 项（自定义控制器已在阶段 4 完成；可选加一个自定义 BT 节点"到点后原地转一圈"）。

| 天 | 内容 | 产出 |
|---|---|---|
| Day 21 | 需求与设计：功能（SLAM 建图 → 定位 → 按航点巡检 → 到点记录事件/可选保存相机帧 → 失败重试/跳过 → 回起点 → 循环 N 圈）、非功能（到点误差 ≤ `xy_goal_tolerance`、成功率、单圈用时）、节点图、话题/动作表、配置文件清单 | `docs/project-design.md` |
| Day 22–23 | 实现：扩展 `ros2_demo_patrol`（状态机 + 参数 + 事件日志 + 可选相机帧保存）；`config/patrol_points.yaml`；`ros2_demo_bringup/launch/patrol.launch.py` 一键起 Gazebo + 机器人 + Nav2（AMCL 加载地图）+ 巡检节点 | 代码 + 配置 + launch |
| Day 24 | 测试：pytest 覆盖状态机全部分支（到达 / 失败重试 / 跳过 / 取消）；端到端连跑 3 次并统计到点误差、用时、成功率；`ros2 bag record` 全程 | `test/` + `docs/acceptance.md` |
| Day 25 | 文档与收尾：`README.md`（架构图、一键启动、验收数据、排障入口）、对照第 1 节毕业标准逐条打勾、tag `v1.0-graduate` | README + tag |

**验收**：从一条 `ros2 launch ros2_demo_bringup patrol.launch.py` 开始，无需 RViz 手动操作，机器人自主完成一圈巡检并在日志里出现每个点的事件；`colcon build` 0 错误；`colcon test` 全过；README 让另一个人能复现。

---

## 13. 阶段 7（选做）· 从仿真到实机（第 5 周）

- 读 Ch 19，完成练习 1：写出你自己的"实机首次测试清单"（含安全项）→ `docs/real_robot_checklist.md`
- 练习 2（仿真里给里程计加噪声看鲁棒性）可以在毕业项目后做
- 只有真有实机才做 19.3 的六步流程；安全铁律照书执行

---

## 附录 A · 每日节奏（冲刺版，4–5 h/天）

| 时段 | 内容 |
|---|---|
| 0:00–1:00 | 读当天章节（第一遍通读，不抠细节） |
| 1:00–3:30 | 做关卡 / 实验，边做边把命令敲进终端 |
| 3:30–4:00 | 过关挑战 |
| 4:00–4:30 | 写记录（`troubleshooting.md` / 实验记录）+ `colcon build` + commit |

遇到卡壳 > 45 分钟：按"调试五步法"（TF → 数据 → 日志 → 录制回放 → 最小复现）走一遍，仍不行就记入 `troubleshooting.md`，用回退梯子（附录 B）绕过继续，晚上再回头攻。

## 附录 B · Gazebo 回退梯子（任一步失败就降一级，学习不停）

1. **GUI 模式**：`tb3_simulation_launch.py headless:=False`（便于观察）
2. **headless**：默认 `headless:=True`（只有 server + RViz，省渲染）
3. **更轻的世界**：`world:=…/tb3_empty_world.sdf.xacro` 或你的 `demo_world`
4. **手动分层**：`gz_split.launch.py` + `spawn_tb3.launch.py` + `parameter_bridge` + `navigation_launch.py`（定位哪一层坏）
5. **无 Gazebo**：`ros2 launch nav2_bringup tb3_loopback_simulation.launch.py use_sim_time:=True`（`nav2_loopback_sim` 生成假 odom/scan，Nav2 全部概念照学，关卡 09–11 不受影响；本机该 launch 默认 `use_sim_time=false`）
6. 把问题写进 `troubleshooting.md`，回到 1 继续攻

## 附录 C · macOS 速查（排障先看这里）

- `ros2: command not found` / 找不到包 → 新终端没 source；确认 `~/.zshrc` 里 `source /opt/homebrew/opt/ros2-jazzy/setup.zsh` 在 `PATH` 设置之后
- `ros2 run` 找不到自己包里的节点 → 没 `source install/setup.zsh`，或 `setup.py` 没注册入口
- `ros2 run tf2_tools view_frames` 默认生成 `frames_<时间戳>.pdf`，不是 `frames.pdf`；用 `-o frames` 固定文件名
- Gazebo GUI 空白 3D 视图 → tap README：`echo $GZ_CONFIG_PATH | tr ':' '\n' | head -3` 应指向 `…/opt/gz_*_vendor/share/gz`；若 `.zshrc` 里有旧的 `GZ_*`/`QML2_IMPORT_PATH` 导出，删掉重新 source
- `gz` 命令出现 `Insecure world writable dir` 警告 → 系统 ruby 的 PATH 警告，忽略
- 两个 gz 进程互相看不见 → `GZ_PARTITION`/`GZ_IP` 不一致（见 0.3 决策树）
- Gazebo 起来了但机器人不动、TF 报 extrapolation → 世界没在跑（没 `-r` / 没点播放）或 `/clock` 没桥接
- `create` 卡在 `Requesting list of world names` → 0.3 决策树
- 首次启动 RViz / Gazebo 很慢、RTF 低 → 正常，关掉浏览器等重应用；稳定后 RTF 应接近 1.0
- CycloneDDS 报 participant index → 配置里已是 `ParticipantIndex none`，确认 `.zshrc` 生效（`echo $CYCLONEDDS_URI`）
- `catkin_pkg` not found / `python3` 版本不对 → `which python3` 应是 `/Library/Frameworks/Python.framework/Versions/3.11/bin/python3`
- rqt_* / joint_state_publisher_gui 报 `Could not find Qt binding` / `No module named 'pydot'` / `'dot' not found` → 2026-12-03 已补装 `PyQt5 pydot pyqtgraph`（pip --user）和 `graphviz`（brew）；再有 `ModuleNotFoundError` 就按模块名补装（troubleshooting #4）
- 想 `brew upgrade` / `brew link ros2-jazzy` → 不要（tap 明确警告）；已 `brew pin ros2-jazzy`
- Gazebo 运行时不要 `colcon build` 同一工作空间（`install/` 会被替换）

## 附录 D · 过关总清单（全部打勾 = 毕业）

- [ ] 关卡 00 环境自检（阶段 0）
- [ ] 关卡 01 Hello World · 02 发布订阅 · 03 服务 · 04 动作 · 05 参数与 launch · 06 TF2 · 07 URDF · 08 小海龟闭环（阶段 1）
- [ ] 关卡 09 SLAM 建图 · 10 Nav2 自主导航 · 11 多点巡检客户端（阶段 3）
- [ ] 关卡 12 自定义控制器插件（阶段 4）
- [ ] 关卡 13 毕业项目（阶段 6）
- [ ] Ch 17 调试演练 + Ch 18 双机仿真（阶段 5）
- [ ] 第 1 节毕业标准六条全部能独立做到
