# Go2 厂房自动巡检设计

日期：2026-12-14  
状态：已实现，自测脚本跑通；尚未在 Gazebo 里实跑验收  
范围：新建独立包 `ros2_demo_go2_patrol`（Go2 巡检）、Go2 仿真相机接入、巡检脚本和 `docs/patrol/patrol.md`；不启动 Gazebo 做开发验证。

旧的 `ros2_demo_patrol`（TB3 教学示例，关卡 11）保持原样：它的文档和流程继续有效。

> 2026-12-15 更新：第 4 节里“充电点为 (0, 0)，世界内不增加充电桩”的约定已经作废。充电点改为出生点所在的充电桩（东门北侧墙边），巡检点序改成从充电点出发绕一圈再回去。以 `2026-12-15-go2-dock-spawn-and-loop-patrol-design.md` 为准，本文其余内容继续有效。

## 1. 目标与边界

使用已转正的 `ros2_demo_go2_mapping/maps/factory_20x15.yaml` 和现有 Go2 仿真模型，完成：

- 6 台生产设备各 2 个巡检点，共 12 个点，逐点自主导航；
- 到点后检查巡检条件，必要时自动调整并重试；
- 条件满足后保存 Gazebo 相机实际渲染的 PNG，并记录实际机器人位姿、时间和模拟巡检数据；
- 导航、条件检查或拍照失败时先重试，仍失败则记录并跳过；
- 全部巡检点处理后自动返回充电点，模拟充电；
- 自测、启动、巡检、监控和录包均封装为一键脚本；
- 最终人工操作保持为：T1 地图与仿真、T2 巡检、T3 监控、T4 可选录包。

不包含真实缺陷识别、真实电池驱动、Nav2 docking server、实机部署和自动回充夹具控制。本次开发不运行仿真，实际导航和画面由用户后续验收。

## 2. 方案与复用边界

采用逐点 `NavigateToPose`。每个目标独立返回结果，因此能在点与点之间执行条件检查、拍照、记录和跳过。`NavigateThroughPoses` 只保留为旧教学示例，不用于本次任务。

复用：

- `ros2_demo_go2_mapping/launch/sim.launch.py`：Gazebo、Go2、桥接、TF、步态；
- `ros2_demo_go2_mapping/rviz/mapping.rviz`：以它为底做本包的 `rviz/patrol.rviz`，加上 Nav2 的全局路径、局部路径、代价地图、AMCL 粒子和相机画面；
- `ros2_demo_bringup` 现有 Nav2 bringup 的组织方式及 `ros2_demo_navigation/config/nav2_params.yaml`；
- `tools/map_check.py` 的 PGM 读取方式和空闲格检查约定；
- `ros2_demo_patrol` 里的通用小件：`WaypointConfigError`、`yaw_to_quaternion`、`waypoint_to_pose_stamped`。巡检配置模型本身放在新包的 `patrol_config.py`，不扩展旧包。

在现有 Go2 xacro 的 `front_camera` 坐标系上增加相机传感器，并在现有桥接配置中增加图像话题。不复制 Go2 模型、世界文件或 Nav2 全量参数。

Go2 专用导航 launch 通过 `RewrittenYaml` 覆盖共享参数中的 `robot_base_frame`、碰撞检查使用的 `base_frame`、`robot_radius` 和 AMCL 初始位姿。`robot_base_frame` 使用实际存在的 `base_footprint`，初始位姿为 `(0, 0, 0)`。

## 3. 启动与终端结构

### T1：一键启动

`src/ros2_demo_go2_patrol/scripts/01_start_sim.sh` 启动 `launch/patrol.launch.py`，内容包括：

1. 现有 Go2 仿真；
2. 正式地图、AMCL 和 Nav2；
3. RViz；
4. 一次巡检前自动体检。

看到“体检通过”后才允许在 T2 开始巡检。

### T2：一键巡检

`02_run_patrol.sh` 先做一次短体检，再启动 `patrol_client`。正常完成后客户端自行退出，不需要手动逐点操作。

### T3：核心监控

`03_monitor.sh` 启动只读监控节点，持续打印：

- 当前巡检事件、点位和尝试次数；
- 拍照、调参、跳过和错误原因；
- 每 2 秒一次机器人 map 位姿；
- 返航和模拟充电进度。

### T4：可选录包

`04_record_bag.sh` 录制 `/clock`、`/scan`、`/odom`、`/tf`、`/tf_static`、`/map`、`/cmd_vel`、`/amcl_pose` 和 `/patrol/event`。相机图像默认不录（640×480、10 Hz 约 9 MB/s，一轮下来几个 GB），需要时加 `--with-camera`；每个点拍下的照片本来就单独存成了 PNG。Ctrl-C 后检查关键话题消息数。

### 自测与清理

- `00_selftest.sh`：残留进程检查、构建、测试、旧包回归、launch 参数检查、安装产物检查、地图点位静态检查和核心参数摘要；
- `05_cleanup.sh`：只清理本项目使用的进程模式，默认检查，显式 `--kill` 才停止。

脚本自动加载 ROS、工作空间、私有 domain 和 Gazebo partition。手敲 ROS 命令时 source 现有 `runtime.env`。

## 4. 点位配置

新增 `config/go2_factory_20x15.yaml`，旧 TB3 示例配置保留。配置包含：

- `frame_id: map`；
- `robot`：`base_frame`、`camera_frame`、`camera_topic`；
- `waypoints`：12 个巡检点，每项含名称、设备名、`x/y/yaw`、模拟光照；
- `charging_point`：独立充电点，不计入 12 个巡检点；
- `retry`：导航、条件检查和拍照共用的单次重试策略及等待超时；
- `capture`：停稳阈值、图像超时、光照范围、曝光增益范围和步长；
- `charging`：模拟充电时长；
- `output_dir`：结果根目录，支持环境变量覆盖。

地图路径不写在巡检配置里：由 launch 的 `map` 参数传入，脚本默认指向正式地图 `ros2_demo_go2_mapping/maps/factory_20x15.yaml`，避免两处配置不一致。

点位命名采用 `machine_<北/南><西/中/东>_<left/right>`。北侧设备点前缘位于 `y=0.40`，yaw 为 `+π/2`；南侧位于 `y=-0.40`，yaw 为 `-π/2`。每个设备的两个点分别位于设备中心线左右约 0.65 m，对准左右操作区域。

2026-12-14 已使用正式地图 PGM 做过静态检查：13 个位置（12 个巡检点加充电点）均落在值为 254 的空闲格；巡检点距最近占据格为 0.90–1.41 m。该结果不代替 Nav2 实跑验收。

充电点为 `(0, 0, yaw=0)`，复用世界原点已有的绿色十字地面标记。世界内不增加实体充电桩，避免挡住出生点和主干道。

## 5. 巡检状态流

### 5.1 导航

对每个巡检点：

1. 发布 `point_started` 事件并发送 `NavigateToPose`；
2. 成功则进入条件检查；
3. 发送失败、目标拒绝、动作异常或非成功状态均视为一次导航失败；
4. 失败后按配置重试一次；仍失败则写入原因和事件，标记 `skipped`，继续下一点。

所有巡检点处理完后，无论是否有跳过，都尝试返回充电点。返航也重试一次；仍失败则记录 `charge_failed` 并结束，不伪造充电成功。

### 5.2 条件检查与自动调整

每次到点后检查：

- 里程计线速度、角速度低于停稳阈值；
- 在超时前收到有效相机图像；
- 当前模拟光照乘曝光增益后处于允许范围。

未停稳时先等待，超过停稳超时记为失败。图像无效或条件不满足时进行一次重试。光照不足或过高时自动调整本次拍照的曝光增益，再用调整后的条件重试。

默认配置中设置一个可恢复的偏暗点，用来走过“发现偏暗 → 自动增加曝光 → 重试成功”的路径；不默认注入不可恢复失败。不可恢复路径由自动化测试覆盖。

曝光增益同时用于保存时的像素亮度缩放，使保存的 PNG 能体现本次虚拟曝光调整；它不是对 Gazebo 相机驱动参数的动态改写。

### 5.3 拍照与记录

条件满足后：

1. 获取最新相机帧；
2. 读取拍照时刻 `map → base_footprint` 的实际位姿；
3. 将图像编码为 PNG，支持相机常用的 `rgb8`、`bgr8`、`rgba8`、`bgra8`、`mono8`；
4. 文件写入成功后才生成该点的模拟温度、振动、压力等数据；
5. 写入一条包含照片相对路径、实际位姿、目标位姿、墙钟时间、ROS 时间、曝光、模拟数据和条件的记录；
6. 发布 `photo_saved` 事件，再进入下一点。

图像编码使用 Python 标准库，不新增 Pillow/OpenCV 依赖。图像格式不支持、数据长度不一致、TF 不可用或文件写入失败均记为拍照失败；重试一次仍失败则跳过，不生成虚假照片或巡检数据。

### 5.4 模拟充电

返航成功后，按配置的短时长模拟充电，发布开始、进度和完成事件，记录起止时间与电量。完成后写最终总结并退出。电量是明确标注的模拟值，不从 Gazebo 或真实电池读取。

用户 Ctrl-C 时取消当前导航目标、记录 `interrupted` 并停止，不把人工中断描述成正常返航充电。

## 6. ROS 接口与结果产物

### 接口

- 输入：`/scan`、`/odom`、`/tf`、`/tf_static`、`/map`、相机图像、`/navigate_to_pose` action；
- 输出：`/cmd_vel` 由 Nav2 输出，`/patrol/event` 发布 JSON 字符串事件；
- 巡检节点不直接发布速度指令。

事件公共字段：`run_id`、墙钟时间、事件类型、点位名称、尝试次数和详情。拍照及位姿事件附实际位姿；错误事件附原因；充电事件附模拟电量。

### 文件

默认在仓库根目录生成 `patrol_results/<run_id>/`：

```text
images/<点位名>.png
records.jsonl
summary.json
```

`records.jsonl` 是逐事件追加记录，节点异常退出时已发生的事件仍保留。`summary.json` 包含运行状态、成功/跳过数量、各点结果、失败原因、照片路径、模拟数据、返航和充电结果。

最终状态只使用：`succeeded`、`completed_with_skips`、`charge_failed`、`failed`、`interrupted`。`failed` 用于 action server 不可用等任务级失败；启动前配置或体检失败不创建“巡检成功”总结。

## 7. 自动体检与参数摘要

自测阶段打印：

- 地图 YAML/PGM 路径、像素尺寸、分辨率、原点；
- Go2 模型、`base_footprint`、`front_camera` 和相机话题；
- 12 个巡检点名称与坐标、充电点；
- 重试次数、停稳/图像超时、曝光范围、模拟充电时长和输出目录；
- ROS domain 与 Gazebo partition。

启动后的在线体检检查仿真时钟、雷达、里程计、关节、地图、`map → base_scan` TF、相机图像、AMCL 位姿和 `/navigate_to_pose` action server。任何关键项未通过都不启动巡检，并打印具体失败项。

## 8. 预计代码组织

新包 `ros2_demo_go2_patrol` 按职责拆分，单文件不超过 500 行：

- `patrol_config.py`：巡检配置模型、校验和读取（表驱动，每个字段一个校验函数）；
- `conditions.py`：停稳、图像和模拟光照判定及曝光调整；
- `image_io.py`：ROS Image 校验、曝光缩放和 PNG 编码；
- `reporting.py`：事件追加、模拟测量数据、事件和总结的终端格式化；
- `navigation.py`：带重试的 `NavigateToPose` 驱动，不知道巡检流程；
- `patrol_client.py`：巡检节点。任务流程在后台线程顺序执行，ROS 回调由主线程执行器处理；tf2 缓冲不加锁，所以查位姿放在执行器线程的定时器里做。Ctrl-C 用自装的信号处理器记一个停止标记，避免异常落在底层调用里打断收尾；
- `patrol_preflight.py`：在线体检；
- `patrol_monitor.py`：只读事件与位姿监控；
- `launch/navigation.launch.py`、`launch/patrol.launch.py`：导航和一键启动；
- `scripts/`：一键入口；
- `test/`：纯逻辑、ROS 接口替身和包契约测试。

Go2 建图包只改相机传感器、桥接及相应测试，保留原建图行为。

## 9. 验证与交付

开发阶段执行但不启动 Gazebo：

1. 新逻辑先写失败测试，再写最小实现；
2. `python3 -m pytest` 跑巡检包及受影响的建图包测试；
3. `colcon build --symlink-install --packages-up-to ros2_demo_patrol`，要求 0 错误；
4. `ros2 launch ... --show-args` 检查 launch 参数；
5. `bash -n` 检查所有脚本；
6. 用正式地图和地图检查工具检查所有点位；
7. 用假的 Nav2 action、相机、TF/里程计验证完整业务流程，包括成功、重试、跳过、照片落盘和充电；
8. 重跑已有相关测试，确认没有回归。

交付 `docs/patrol/patrol.md`，结构参照 `docs/mapping/mapping.md`，只写实际操作流程、产物、验收和排障，不展开概念教程。文档明确区分“静态/自动化已验证”和“需要用户实跑确认”。
