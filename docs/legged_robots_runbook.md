# Go2 Gazebo Harmonic 运行手册

## 范围

当前只接入 Go2；PF_TRON1A 和 Lite3 暂停。Go2 使用自由基座、Gazebo 原生关节位置控制器、关节状态发布器和原生 IMU，不包含行走、主动平衡、Nav2 或实机连接。

本机 `gz_ros2_control` 位置控制会经过 `JointVelocityCmd`。对照实验中该路径使 Go2 和官方 cart 示例的 IMU 出现 `NaN`，改用原生位置控制后 IMU 恢复有限值，因此当前代码采用原生控制插件。

## 启动

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup legged_gazebo.launch.py robot:=go2
```

无界面启动：

```bash
ROS_DOMAIN_ID=42 GZ_PARTITION=gazebo_legged_go2 \
  ros2 launch ros2_demo_bringup legged_gazebo.launch.py \
  robot:=go2 headless:=true use_rviz:=false
```

12 个关节的初始目标按 FL、FR、RL、RR 排列，每条腿为 `[0.0, 0.9, -1.8]`，出生高度为 `0.35 m`。初始目标由各原生位置控制器直接保持，不再启动 `ros2_control` spawner。

## ROS 2 接口

- `/<robot>/joints/<joint>/cmd_pos`：`std_msgs/msg/Float64`，单个关节的位置命令，单位 rad。
- `/go2/joint_states`：`sensor_msgs/msg/JointState`，由 Gazebo 关节状态发布器桥接。
- `/go2/imu/data`：`sensor_msgs/msg/Imu`。
- `/go2/tf`、`/go2/tf_static`：由 `robot_state_publisher` 根据真实关节状态发布。

例如，将左前腿 hip 关节目标改为 `0.1 rad`：

```bash
ros2 topic pub --once /go2/joints/FL_hip_joint/cmd_pos \
  std_msgs/msg/Float64 '{data: 0.1}'
```

## 验证状态

已完成：

- Xacro 展开、URDF 解析、mesh、惯性矩阵、12 个原生位置控制器和关节状态发布器的静态契约测试：`2 passed`。
- `ros2_demo_description`、`ros2_demo_bringup` 构建：`2 packages finished`，0 错误。
- 临时对照模型使用原生位置控制时，IMU 输出有限值；该模型翻倒，不能作为站立成功记录。

按用户要求，最终代码未启动仿真，以下项目均尚未验收：

- 12 关节小幅位置命令及方向；
- `/go2/joint_states`、IMU 和 TF 的最终端到端数据；
- 自由基座连续 10 秒站立和 GUI 截图。
