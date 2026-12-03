# ros2-demo

基于 ROS 2 Jazzy + Gazebo Harmonic + Nav2 的机器人仿真学习/开发项目（macOS，Homebrew ROS `idesign0/ros2/ros2-jazzy`）。

- 开发计划：docs/DEVELOPMENT_PLAN.md
- 排障记录：docs/troubleshooting.md（遇到问题先查这里）
- 状态：阶段 0 完成（TB3 仿真 + Nav2 自主导航在本机跑通）

## 环境

每个新终端都会通过 `~/.zshrc` 自动加载 `/opt/homebrew/opt/ros2-jazzy/setup.zsh`。
Homebrew 的 ROS 包不含 Python 侧 Qt 工具的依赖，rqt_* / rqt_plot 需要（已装）：
`python3.11 -m pip install --user PyQt5 pydot pyqtgraph` 和 `brew install graphviz`。
`ros2 launch` 开头几条 `Failed to load entry point …` 警告是包内无关组件的问题，忽略即可。
构建本工作空间后，再叠加一层：

```bash
cd ~/Desktop/ros2-demo
colcon build --symlink-install
source install/setup.zsh
```

## 快速启动

一键启动 TB3 仿真 + Nav2（带 Gazebo GUI 与 RViz）。必须传本项目的参数文件：
它打开了 `amcl.set_initial_pose`，让 Nav2 第一次 autostart 就成功——在本机**不要**再点 RViz 的 Startup（会触发容器段错误，见 troubleshooting #3）。

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False \
  params_file:=$(ros2 pkg prefix ros2_demo_navigation)/share/ros2_demo_navigation/config/nav2_params.yaml
```

启动后约 20 秒（server 加载世界）看到 `Managed nodes are active`，在 RViz 里用 **Nav2 Goal** 发目标即可。

只起 Gazebo（server 与 GUI 分进程，macOS 的可靠方式），可选 spawn 一个模型：

```bash
ros2 launch ros2_demo_bringup gz_split.launch.py                       # empty.sdf + GUI
ros2 launch ros2_demo_bringup gz_split.launch.py gui:=false            # 仅 server
ros2 launch ros2_demo_bringup gz_split.launch.py model_topic:=robot_description entity_name:=my_robot
```

## 工作空间

```
src/
├── ros2_demo_bringup/      # launch：gz_split.launch.py
└── ros2_demo_navigation/   # Nav2 参数（config/nav2_params.yaml）、地图
```
