# Go2 模型来源

- 上游仓库：https://github.com/unitreerobotics/unitree_ros
- 固定 commit：`42af0795621533717003885bdcbe1c88266a1ce4`
- 上游许可证：BSD-3-Clause，原文见同目录 `LICENSE`。
- 原始模型：`robots/go2_description/urdf/go2_description.urdf`
- 原始 mesh：`robots/go2_description/dae/`

本地适配：

1. 将 `package://go2_description/dae/` 重写为 `package://ros2_demo_description/robots/go2/dae/`。
2. 将 `imu`、`radar` 连杆惯性矩阵中为零的 `ixx/iyy/izz` 改为 `1e-6`，避免 Harmonic 物理引擎接受零主惯性。
3. `robot.urdf.xacro` 是本项目新增的 Harmonic 适配层，使用 Gazebo 原生关节位置控制器、关节状态发布器和原生 IMU；没有使用上游旧 Xacro，因为其引用的 `meshes/trunk.dae` 在固定 commit 中不存在。
4. 2026-12-13 的对照实验中，本机 `gz_ros2_control` 位置控制路径会产生 `JointVelocityCmd`，Go2 与未修改的官方 cart 示例均出现 IMU `NaN`；相同 Go2 改用原生位置控制后 IMU 恢复有限值，因此最终配置不使用 `gz_ros2_control`。该对照不构成自由站立验收。

未复制上游 ROS 1 launch、Gazebo Classic 插件、控制器节点或 catkin 构建文件。
