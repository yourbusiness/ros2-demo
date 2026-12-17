# 问题记录（Q&A）

> 本文件按顺序沉淀学习和调试中问过的问题，方便回查。
> **编号规则：只追加、不重排。** 新问题接着当前最大编号写，下一条是 **Q11**。
> 每条固定结构：一句话答案 → 详解 → 涉及文件 / 命令。
> 文中路径均相对仓库根目录 `~/Desktop/ros2-demo`。

## 编号索引

| 编号 | 问题 |
|---|---|
| Q1 | `nav2_params.yaml`、`factory_12x10.sdf.xacro`、`factory_12x10.pgm`、`factory_12x10.yaml`、`factory_points.yaml` 各是什么？ |
| Q2 | “Nav2/AMCL 只在 map 坐标系里算相对关系；map→odom 由 AMCL 修正”是什么意思？ |
| Q3 | “出生点固定 `(0,0)` + 先起 SLAM”白拿“原点=起点”是什么意思？真机怎么办？ |
| Q4 | RViz 的 2D Pose Estimate 是干嘛的？什么时候用？ |
| Q5 | 为什么建图用 SLAM、导航用 AMCL？能不能都用 SLAM 或都用 AMCL？ |
| Q6 | yaw 与四元数是干嘛的？有什么用？在哪些地方用？ |
| Q7 | 真实巡检项目是不是也“先建图、再设点”？完整流程是什么？ |
| Q8 | 仿真和实机怎么对接？具体流程、对接重点是什么？ |
| Q9 | 本地仿真建图（关卡 09）的具体方案是什么？（15×10 横向建图专用包 `ros2_demo_mapping`，Q9.1–Q9.6；文件名沿用 `factory_60x30`） |
| Q10 | 本地仿真巡检（关卡 11）的具体方案是什么？实机对接点在哪？ |

---

## Q1 五个文件各自的作用（详细版）

**一句话答案**：它们分别回答“怎么调参数”“厂房长什么样”“地图的像素数据”“像素怎么换算成坐标”“巡检去哪儿”。

### Q1.0 先建立全景

这五个文件可以分成三层：

| 层 | 文件 | 角色 |
|---|---|---|
| 输入（人为维护） | `factory_12x10.sdf.xacro` | 仿真世界：厂房几何 |
| 输入（人为维护） | `nav2_params.yaml` | Nav2 各节点的运行参数 |
| 输入（人为维护） | `factory_points.yaml` | 巡检路线：7 个航点 |
| 产物（建图生成） | `factory_12x10.pgm` | 地图像素 |
| 产物（建图生成） | `factory_12x10.yaml` | 地图元数据 |

它们串起来是这样：

```text
[世界] factory_12x10.sdf.xacro
   │ xacro 展开成 SDF → gz sim（server / GUI 两个进程）
   ▼
Gazebo 世界 + TB3 机器人
   │ ros_gz_bridge（turtlebot3_waffle_bridge.yaml）
   ├─ /scan /odom /tf /imu /joint_states /clock   GZ → ROS
   └─ /cmd_vel                                    ROS → GZ
   │
   ├─ 建图：slam_toolbox → /map → map_saver_cli
   │        └─► [地图] factory_12x10.pgm + factory_12x10.yaml
   │
   └─ 导航：map_server 读 [地图] → /map
            → AMCL + global_costmap → Nav2 规划/控制
[参数] nav2_params.yaml ─────────────────► Nav2 各节点
[航点] factory_points.yaml ─► patrol_client → NavigateToPose → Nav2
```

### Q1.1 `src/ros2_demo_navigation/config/nav2_params.yaml`（Nav2 的旋钮表）

#### （1）文件性质与生效方式

- 482 行的 YAML。顶层键是**节点名**，每个节点只读自己那一段：

  ```yaml
  amcl:                 # 节点 /amcl
    ros__parameters: ...
  controller_server:    # 节点 /controller_server
    ros__parameters: ...
  ```

- `tb3_navigation.launch.py` / `tb3_nav2.launch.py` 把整个文件路径通过 `params_file:=` 传给 `nav2_bringup` 的 `bringup_launch.py`，bringup 再把它发给所有 Nav2 节点；每个节点按自己的名字取段。
- **`use_sim_time` 不在这个文件里**，由 launch 统一注入（`tb3_navigation.launch.py` 默认 `use_sim_time:=true`）。
- `tb3_navigation.launch.py` 用 `RewrittenYaml` **只覆盖三行** `initial_pose.x/y/yaw`，把 stock 地图用的 `(-2.0, -0.5)` 换成本项目需要的 `(0.0, 0.0, 0.0)`。所以文件里保留的 `(-2.0, -0.5)` 不是错的，是给另一张图用的默认值，**不要直接改**。

#### （2）逐段说明

| 段 | 读它的节点 | 作用 | 本项目关键值 / 备注 |
|---|---|---|---|
| `amcl` | `/amcl` | 粒子滤波定位，发 `map→odom` | 500–2000 粒子；差速模型；`likelihood_field` 激光模型 |
| `bt_navigator` | `/bt_navigator` | 行为树入口，提供两个 action | `/navigate_to_pose`、`/navigate_through_poses` |
| `controller_server` | `/controller_server` | 跟踪局部路径，生成速度 | MPPI，20 Hz，`vx_max=0.5`、`wz_max=1.9` |
| `local_costmap` | `/local_costmap` | 机器人周围 3×3 m 的局部代价地图 | `odom` 系、滚动窗口、体素层 + 膨胀层 |
| `global_costmap` | `/global_costmap` | 整张地图的全局代价地图 | `map` 系、静态层 + 障碍层 + 膨胀层 |
| `map_saver` | `/map_saver`（生命周期节点） | 存图服务端参数 | 注意：命令行 `map_saver_cli` 不走这一段 |
| `planner_server` | `/planner_server` | 全局路径规划 | NavFn，`allow_unknown=true` |
| `smoother_server` | `/smoother_server` | 路径平滑 | SimpleSmoother |
| `behavior_server` | `/behavior_server` | 恢复行为 | spin / backup / drive_on_heading / wait |
| `waypoint_follower` | `/waypoint_follower` | 批量航点跟随 | 本项目巡检用 `patrol_client`，不走它 |
| `route_server` | `/route_server` | 路线图导航（新功能） | 本项目未使用 |
| `velocity_smoother` | `/velocity_smoother` | 速度平滑/限幅 | 20 Hz，线速度上限 0.5 |
| `collision_monitor` | `/collision_monitor` | 防碰撞，可强制停车 | 输入 `cmd_vel_smoothed`，输出 `cmd_vel` |
| `docking_server` | `/docking_server` | 自动充电对接 | 本项目未使用 |
| `loopback_simulator` | `/loopback_simulator` | 无 Gazebo 的回环仿真 | 本项目未使用 |

#### （3）几个重点参数展开

**AMCL**

| 参数 | 值 | 含义 / 调了会怎样 |
|---|---|---|
| `min_particles` / `max_particles` | 500 / 2000 | 粒子数。越大越稳、越费 CPU；太小容易定位丢失 |
| `robot_model_type` | `DifferentialMotionModel` | 差速底盘运动模型，和 TB3 一致 |
| `laser_model_type` | `likelihood_field` | 激光打分模型；厂房这种结构化环境常用 |
| `max_beams` | 60 | 每帧最多取 60 条激光参与打分，控制计算量 |
| `update_min_d` / `update_min_a` | 0.25 m / 0.2 rad | 移动小于这个量就不更新 → 站着不动时 `/amcl_pose` 可能没有新消息 |
| `transform_tolerance` | 1.0 s | `map→odom` 的时间戳容差 |
| `tf_broadcast` | true | 允许 AMCL 发布 `map→odom`（建图时必须关掉 SLAM 的那个） |
| `set_initial_pose` | true | 启动时直接用 `initial_pose.*` 初始化粒子 |
| `initial_pose.x/y/yaw` | 被 launch 覆盖为 `0/0/0` | 本项目地图原点是出生点，所以初始位姿就是 `(0,0,0)` |

**Controller（MPPI）**

| 参数 | 值 | 含义 |
|---|---|---|
| `controller_frequency` | 20.0 | 控制循环 20 Hz |
| `progress_checker` | 0.5 m / 10 s | 10 秒内移动不足 0.5 m 判定卡住 |
| `general_goal_checker` | 0.25 m / 0.25 rad | 到点判定容差 |
| `vx_max` / `vx_min` | 0.5 / -0.35 | 最大前进/后退速度 |
| `wz_max` | 1.9 | 最大角速度 |
| `critics` | 8 个 | MPPI 的多个代价项：贴障碍、偏离路径、朝向、倒车惩罚等 |

**两张代价地图**

| 项目 | local_costmap | global_costmap |
|---|---|---|
| 坐标系 | `odom` | `map` |
| 范围 | 3×3 m 滚动窗口 | 整张地图 |
| 更新频率 | 5 Hz | 1 Hz |
| 插件 | `voxel_layer` + `inflation_layer` | `static_layer` + `obstacle_layer` + `inflation_layer` |
| 障碍来源 | 实时 `/scan` | 静态地图 + 实时 `/scan` |
| 膨胀半径 | 0.70 m | 0.70 m |
| 备注 | 文件里有一段 `static_layer` 配置，但 `plugins` 列表没包含它，**这段当前不生效** | `track_unknown_space: true`，未知区域按未知处理 |

**速度流水线**（理解监控话题的关键）

```text
controller_server
   └─► /cmd_vel_nav
        └─► velocity_smoother
             └─► /cmd_vel_smoothed
                  └─► collision_monitor
                       └─► /cmd_vel → 桥接 → Gazebo 差速插件
```

所以 `ros2 topic hz` 查哪一段断了，就能判断是控制器、平滑器还是防碰撞环节的问题。

#### （4）怎么确认参数真的生效

```bash
ros2 param get /amcl max_particles
ros2 param get /amcl initial_pose.x
ros2 param get /controller_server FollowPath.vx_max
ros2 param dump /amcl
```

#### （5）一句话

它只负责“怎么开车”，不包含地图、不包含世界、不包含航点。

### Q1.2 `src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro`（仿真厂房）

#### （1）xacro 和 SDF 的关系

- Gazebo 只认 **SDF**；`.xacro` 是带宏和变量的 XML，需要先展开。
- `tb3_gazebo.launch.py:53-56` 会执行：

  ```bash
  xacro -o /tmp/ros2_demo_XXXX.sdf headless:=true <world.xacro>
  ```

- 展开完成后才启动 `gz sim`，避免读到写了一半的文件；退出时删除临时 SDF（同文件 `118-125` 行）。
- `headless` 是 xacro 参数：`true` 时不生成 `SceneBroadcaster` 插件，Gazebo GUI 也不启动；`false` 时两者都启用。

#### （2）世界里的 5 个插件

| 插件 | 作用 | 缺了会怎样 |
|---|---|---|
| `gz-sim-physics-system` | 物理引擎 | 机器人不掉落、不碰撞 |
| `gz-sim-user-commands-system` | 提供 spawn/delete 服务 | `ros_gz_sim create` 无法生成机器人 |
| `gz-sim-scene-broadcaster-system` | 把场景同步给 GUI | 无 GUI 画面；headless 时故意不加载 |
| `gz-sim-sensors-system` | 渲染激光/相机（ogre2） | `/scan` 没有数据 |
| `gz-sim-imu-system` | IMU 传感器 | `/imu` 没有数据 |

#### （3）基础场景

| 元素 | 内容 |
|---|---|
| 阳光 | 方向光，`pose 0 0 10`，方向 `-0.5 0.1 -0.9` |
| 地面 | `ground_plane`，100×100 m 平面，`static`，带 collision + visual |
| 阴影 | `<scene><shadows>0</shadows>`，关掉省性能 |
| 物理 | ODE，`max_step_size=0.003`（3 ms），`real_time_factor=1` |

#### （4）两个几何宏

| 宏 | 参数 | 关键点 |
|---|---|---|
| `box_obstacle` | `name x y z sx sy sz r g b` | `pose` 的 z 是**几何中心**；墙/货架要自己给 `z = sz/2` |
| `cylinder_obstacle` | `name x y radius height r g b` | 宏内部自动用 `z = height/2`，保证底面贴地 |

两个宏都同时生成 `collision` 和 `visual`：

- `collision`：让 `gpu_lidar` 有回波、让物理引擎能碰撞；
- `visual`：只负责 Gazebo 里看起来是什么颜色。

模型全部 `static=true`：不参与物理运动，SLAM 建图更稳定。

#### （5）几何布局

**围墙**（内部净范围 x∈[-1,11]、y∈[-1,9]）

| 名称 | pose `(x,y,z)` | 尺寸 `(sx,sy,sz)` |
|---|---|---|
| `wall_south` | `(5.0, -1.1, 0.75)` | `(12.4, 0.2, 1.5)` |
| `wall_north` | `(5.0, 9.1, 0.75)` | `(12.4, 0.2, 1.5)` |
| `wall_west` | `(-1.1, 4.0, 0.75)` | `(0.2, 10.4, 1.5)` |
| `wall_east` | `(11.1, 4.0, 0.75)` | `(0.2, 10.4, 1.5)` |

**货架**

| 名称 | pose `(x,y,z)` | 尺寸 `(sx,sy,sz)` | 颜色 |
|---|---|---|---|
| `rack_a1` | `(2.5, 2.2, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 |
| `rack_a2` | `(2.5, 4.0, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 |
| `rack_a3` | `(2.5, 5.8, 0.6)` | `(2.6, 0.4, 1.2)` | 橙 |
| `rack_b1` | `(8.0, 2.2, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 |
| `rack_b2` | `(8.0, 4.0, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 |
| `rack_b3` | `(8.0, 5.8, 0.6)` | `(2.2, 0.4, 1.2)` | 蓝 |

货架在 y 方向中心距 1.8 m，净空 1.4 m。这个宽度**故意小于**“机器人直径 + 两侧膨胀”，所以 Nav2 不会把货架间隙当通道，只能绕行。

**圆柱**

| 名称 | pose `(x,y)` | 半径 × 高 | 说明 |
|---|---|---|---|
| `pillar_c1` | `(1.3, 1.3)` | 0.30 × 1.2 | 贴 A1 角 |
| `pillar_c2` | `(3.7, 6.7)` | 0.30 × 1.2 | 贴 A3 角 |
| `pillar_c3` | `(6.9, 1.3)` | 0.30 × 1.2 | 贴 B1 角 |
| `pillar_c4` | `(9.1, 6.7)` | 0.30 × 1.2 | 贴 B3 角 |
| `pillar_c5` | `(3.0, 8.0)` | 0.30 × 1.2 | 北侧通道独立立柱 |
| `pillar_c6` | `(8.0, 8.0)` | 0.30 × 1.2 | 北侧通道独立立柱 |

**通道宽度**

| 通道 | 范围 | 净宽 |
|---|---|---|
| 南侧主通道 | y∈[-1.0, 2.0] | 3.0 m |
| 北侧主通道 | y∈[6.0, 9.0] | 3.0 m |
| 西侧通道 | x∈[-1.0, 1.2] | 2.2 m |
| 东侧通道 | x∈[9.1, 11.0] | 1.9 m（全场最窄） |
| 中央纵向通道 | x∈[3.8, 6.9] | 3.1 m |

#### （6）世界怎么变成 ROS 数据

`spawn_tb3.launch.py` 启动 `ros_gz_bridge/parameter_bridge`，配置文件是上游的 `turtlebot3_waffle_bridge.yaml`：

| 话题 | 类型 | 方向 |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | GZ → ROS |
| `/joint_states` | `sensor_msgs/msg/JointState` | GZ → ROS |
| `/odom` | `nav_msgs/msg/Odometry` | GZ → ROS |
| `/tf` | `tf2_msgs/msg/TFMessage` | GZ → ROS |
| `/imu` | `sensor_msgs/msg/Imu` | GZ → ROS |
| `/scan` | `sensor_msgs/msg/LaserScan` | GZ → ROS |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → GZ |

这就是为什么 `cmd_vel` 必须是 `Twist` 而不是 `TwistStamped`——桥接配置写死了类型。

#### （7）改动这个文件的影响

- 改了几何（墙、货架、立柱）→ 旧地图不再匹配，必须重新建图，并用 `tools/map_check.py` 重新确认航点。
- 改了出生点 `x_pose/y_pose/yaw` → `map` 原点不再等于出生点，AMCL 的 `(0,0,0)` 初始位姿失效。
- 改完先做静态校验：

  ```bash
  xacro src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro headless:=true > /tmp/f.sdf
  gz sdf -k /tmp/f.sdf
  gz sdf -p /tmp/f.sdf | grep -c '<model name='   # 期望 17
  ```

### Q1.3 `src/ros2_demo_navigation/maps/factory_12x10.pgm`（地图像素）

#### （1）文件格式

二进制 PGM（`P5`），文件头实测为：

```text
P5
245 206
255
```

后面紧跟 `245 × 206 = 50470` 个字节，按**行优先**排列：第 0 行是地图最上面一行（y 最大），第 0 列是 x 最小。

#### （2）像素值含义与统计

`negate: 0` 时：

| 像素值 | 含义 | 显示 |
|---|---|---|
| `0` | 障碍 | 黑 |
| `205` | 未知 | 灰 |
| `254` | 空闲 | 白 |

实测统计：

| 类别 | 像素数 | 占比 |
|---|---|---|
| 空闲 | 43654 | 86.5% |
| 未知 | 3995 | 7.9% |
| 障碍 | 2821 | 5.6% |
| 合计 | 50470 | 100% |

> 空闲写 `254` 而不是 `255` 是 `map_saver_cli` 的惯例；`map_check.py` 用 `>= 250` 判断空闲，兼容 254/255 两种写法。

#### （3）像素 ↔ 坐标

```text
mx = floor((x - origin_x) / resolution)
my = height - 1 - floor((y - origin_y) / resolution)

反向（格中心）：
x = origin_x + (mx + 0.5) * resolution
y = origin_y + (height - 1 - my + 0.5) * resolution
```

用本项目实际数据验证：

| 航点 | map 坐标 | 像素 | 反算坐标 |
|---|---|---|---|
| `entrance` | `(2.5, 0.5)` | `(71, 173)` | `(2.522, 0.494)` |
| `home` | `(0.0, 0.0)` | `(21, 183)` | `(0.022, -0.006)` |

差值是半个格子（0.025 m）的正常量化误差。

#### （4）它是怎么生成的

```bash
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10
```

`map_saver_cli` 订阅 `/map` 话题（`transient_local`），把 `OccupancyGrid` 写成 PGM + 同名 YAML。建图完成后跑一次即可，不是手写的。

#### （5）怎么检查这张图

```bash
# 统计三态、校验航点
python3 tools/map_check.py \
  src/ros2_demo_navigation/maps/factory_12x10.yaml \
  --waypoints src/ros2_demo_patrol/config/factory_points.yaml
```

实测输出：

```text
size       = 245 x 206  (maxval=255)
resolution = 0.05 m/格
free=43654 occupied=2821 unknown=3995 total=50470
free_ratio = 86.5%
entrance             (71,173)    254        100%       OK
west_aisle           (23,103)    254        100%       OK
north_aisle         (131, 33)    254        100%       OK
east_aisle          (221,103)    254        100%       OK
central_cross       (131,103)    254        100%       OK
loading_dock        (131,173)    254        100%       OK
home                 (21,183)    254        100%       OK
结果：所有航点在空闲格。
```

#### （6）常见坑

- **不能单独用**：必须和同名 `.yaml` 同目录、同主文件名。
- **不要手改**：改了像素但 `origin/resolution` 不变，坐标换算就对不上了。
- **行序容易搞反**：PGM 第 0 行是地图顶部，写代码时记得 `height - 1 - my`。
- **205 不是空闲**：它是未知；`free_thresh: 0.196` 刚好把 205 排除在空闲之外。

### Q1.4 `src/ros2_demo_navigation/maps/factory_12x10.yaml`（地图说明书）

#### （1）逐字段解释

```yaml
image: factory_12x10.pgm
mode: trinary
resolution: 0.050
origin: [-1.053, -1.131, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

| 字段 | 详细含义 |
|---|---|
| `image` | PGM 文件名，只写文件名，和 YAML 同目录 |
| `mode` | `trinary`：只分空闲/障碍/未知；另有 `scale`（按概率灰度）和 `raw`（原始值） |
| `resolution` | 每像素 0.05 m |
| `origin` | **图像左下角**在地图坐标系里的位姿 `[x, y, yaw]`；不是地图中心，也不是 `[0,0,0]` |
| `negate` | 0：白=空闲、黑=障碍；1：黑白含义反过来 |
| `occupied_thresh` | 占据概率 > 0.65 判为障碍 |
| `free_thresh` | 占据概率 < 0.196 判为空闲；介于两者之间是未知 |

#### （2）`map_server` 如何把像素变成 `/map`

对每个像素 `p`（`negate=0`）：

```text
占据概率 occ = (255 - p) / 255
occ > occupied_thresh (0.65)      → 障碍（data = 100）
occ < free_thresh (0.196)         → 空闲（data = 0）
其余                               → 未知（data = -1）
```

代入实际像素：

| p | occ | 结果 |
|---|---|---|
| 0 | 1.000 | 障碍 |
| 205 | 0.196078… | 未知（刚好不小于 0.196） |
| 254 | 0.0039… | 空闲 |

然后 `map_server` 发布 `nav_msgs/msg/OccupancyGrid`：

- `info.width = 245`、`info.height = 206`、`info.resolution = 0.05`
- `info.origin = (x=-1.053, y=-1.131, yaw=0)`
- `data` 是 `int8[]`，按行优先，取值 `-1/0/100`

AMCL 和全局代价地图都订阅这个 `/map`（`transient_local`）。

#### （3）坐标换算的完整例子

```text
entrance (2.5, 0.5)
  mx = floor((2.5 - (-1.053)) / 0.05) = floor(71.06) = 71
  my = 206 - 1 - floor((0.5 - (-1.131)) / 0.05) = 205 - 32 = 173

反向像素 (71, 173)
  x = -1.053 + (71 + 0.5) * 0.05 = 2.5225
  y = -1.131 + (206 - 1 - 173 + 0.5) * 0.05 = 0.494
```

#### （4）为什么 `origin` 不是 `[0,0,0]`

- `map` 坐标系的原点 = 建图起点（出生点）；
- 但 `origin` 是**整张栅格图的左下角**，它取决于 SLAM 探索到的边界，通常会落在起点左下方一点；
- 所以 `origin` 出现 `[-1.053, -1.131, 0]` 完全正常，**不要照抄书上的 `[0,0,0]`**，以 `map_saver_cli` 实际写出的为准。

重新建图时，如果起点不变，`map` 坐标系原点仍≈出生点，航点坐标通常仍可用；但地图边界可能略有变化，`origin` 的数值可能不同——这时只需重新跑 `map_check.py` 确认航点，不需要因为 `origin` 变了就重标航点。真正会让航点失效的是**起点变了**（`map` 原点跟着变）或 SLAM 漂移过大。

#### （5）两个文件必须成对

- `.pgm` 和 `.yaml` 同目录、同主文件名；
- `.yaml` 里的 `image` 只写文件名，不写路径；
- 少一个，`map_server` 启动就会报错。

### Q1.5 `src/ros2_demo_patrol/config/factory_points.yaml`（巡检路线）

#### （1）文件结构

```yaml
frame_id: map
waypoints:
  - name: entrance
    x: 1.0
    y: 0.0
    yaw: 0.0
  ...
```

- `frame_id`：航点所在坐标系，必须是 `map`；
- `waypoints`：非空列表，顺序就是巡检顺序；
- 每个点的 `name` 会出现在事件 `photo:<name>` 里，必须唯一、非空；
- `x/y/yaw` 必须是有限数字。

这些规则由 `patrol_logic.load_patrol_config()` 实际校验：文件不存在、YAML 解析失败、`name` 重复、数字非法，都会直接报错退出，不会带着坏配置继续走。

#### （2）从 YAML 到导航目标的完整链路

```text
factory_points.yaml
   │ patrol_client.declare_parameter('waypoints_file', ...)
   │ load_patrol_config()
   ▼
PatrolConfig(frame_id, [Waypoint(name,x,y,yaw), ...])
   │ PatrolStateMachine 逐个取点
   ▼
waypoint_to_pose_stamped()
   │ yaw_to_quaternion(): (0, 0, sin(yaw/2), cos(yaw/2))
   ▼
NavigateToPose.Goal → /navigate_to_pose action
   │ 成功：发 /patrol/event  photo:<name>
   │ 失败：重试 max_retries 次，仍失败则跳过
   ▼
下一个航点
```

`patrol_client` 的几个参数：

| 参数 | 默认值 | 作用 |
|---|---|---|
| `waypoints_file` | 包内 `config/patrol_points.yaml` | 航点文件；跑厂房时用 `-p` 指向 `factory_points.yaml` |
| `max_retries` | 1 | 单点失败后的重试次数 |
| `event_topic` | `patrol/event` | 拍照事件话题 |
| `server_wait_timeout` | 30.0 s | 等 Nav2 action server 的超时 |

#### （3）7 个航点与校验

| 顺序 | name | `(x, y)` | yaw | 到最近障碍 | 路线作用 |
|---|---|---|---|---|---|
| 1 | `entrance` | `(1.0, 0.0)` | 0.00 | 0.93 m | 主通道西段入口 |
| 2 | `west_aisle` | `(0.5, 4.0)` | 1.57 | 2.50 m | 西侧通道中段 |
| 3 | `north_aisle` | `(5.5, 4.8)` | 0.00 | 0.95 m | 北侧通道，办公桌前方 |
| 4 | `east_aisle` | `(11.3, 4.0)` | -1.57 | 1.29 m | 东侧通道 |
| 5 | `central_cross` | `(5.5, 4.2)` | 0.00 | 1.03 m | 中部两个设备岛之间 |
| 6 | `loading_dock` | `(6.5, 0.0)` | 3.14 | 1.00 m | 主通道中段 |
| 7 | `home` | `(0.0, 0.0)` | 3.14 | 1.12 m | 回出生点 |

> “到最近障碍”是按 `worlds/factory_layout.xacro` 的几何算的，不是 PGM 像素检查。建出新地图后仍要跑一次 `map_check.py --waypoints` 确认每个点落在空闲格。

路线设计：

- 1→2→3→4 绕外圈，覆盖主通道、西侧、北侧、东侧；
- 4→5 从东侧回到中部，验证东西向通行；
- 5→6 从中部回到主通道；
- 6→7 沿主通道回起点，形成闭环。

#### （4）yaw 与四元数

`yaw_to_quaternion()` 的公式：

```text
x = 0
y = 0
z = sin(yaw / 2)
w = cos(yaw / 2)
```

| yaw | 四元数 `(z, w)` | 朝向 |
|---|---|---|
| 0 | `(0, 1)` | +x |
| 1.57 | `(0.7068, 0.7074)` | +y（精确 π/2 时是 0.7071/0.7071） |
| 3.14 | `(1.0, ≈0.0008)` | -x |
| -1.57 | `(-0.7068, 0.7074)` | -y |

#### （5）改航点时的规则

1. 新点必须在**空闲格**，且周围 0.3 m 大部分空闲；
2. 改完必须重跑校验：

   ```bash
   python3 tools/map_check.py \
     src/ros2_demo_mapping/maps/factory_60x30.yaml \
     --waypoints src/ros2_demo_patrol/config/factory_points.yaml
   ```

3. 不要在办公桌之间（约 1.1 m）或两个设备岛之间（约 1.5 m）的缝隙里放点——Nav2 的 `inflation_radius=0.70` 会把这类窄缝判成高代价或不可通行；
4. 换地图后先校验，再跑巡检；
5. `name` 会进入事件消息，改名会改变 `/patrol/event` 的内容。

#### （6）失败注入

复制一份，在中间插入地图外的点：

```yaml
- name: unreachable
  x: 100.0
  y: 100.0
  yaw: 0.0
```

预期流程：`status=6` → 第 1 次重试 → 仍失败 → 跳过 → 继续后面的点，最终仍能“巡检完成”。

### Q1.6 五个文件的关系与改动影响

| 文件 | 回答什么问题 | 谁产生 | 谁使用 | 改了会影响什么 |
|---|---|---|---|---|
| `factory_12x10.sdf.xacro` | 仿真厂房长什么样 | 手写 | `tb3_gazebo.launch.py` → `gz sim` | 旧地图失效，需重建图；出生点改动会破坏 `(0,0)` 约定 |
| `factory_12x10.pgm` | 地图的像素数据 | `slam_toolbox` + `map_saver_cli` | `map_server` | 定位、全局代价地图、航点校验 |
| `factory_12x10.yaml` | 像素怎么换算成坐标 | `map_saver_cli` | `map_server` | 同上；必须与 PGM 成对 |
| `nav2_params.yaml` | Nav2 各节点怎么调 | 手写（基于上游模板） | `nav2_bringup` | 定位/规划/控制行为；`initial_pose` 由 launch 覆盖 |
| `factory_points.yaml` | 巡检去哪几个点 | 手写 | `patrol_client` | 只影响巡检路线和事件内容 |

**验证“每个文件都真的被加载了”的命令**

```bash
# 世界：模型数量应为 17
gz sdf -p /tmp/f.sdf | grep -c '<model name='

# 地图：确认尺寸/分辨率/origin
ros2 topic echo /map --once \
  --qos-durability transient_local --qos-reliability reliable \
  | grep -E 'width|height|resolution|origin' -A4

# 参数：确认 AMCL 生效值（initial_pose 应为 0）
ros2 param get /amcl max_particles
ros2 param get /amcl initial_pose.x

# 航点：巡检启动日志会打印已加载的航点列表
# [INFO] [patrol_client]: 已加载 7 个航点: entrance, west_aisle, ...
```

---

## Q2 “Nav2/AMCL 只在 map 坐标系里算相对关系；map→odom 由 AMCL 修正”是什么意思？

**一句话答案**：系统里没有“地图之外的绝对世界”，所有导航计算只关心帧与帧之间的相对位姿；车轮里程计会漂移，AMCL 用激光把 `map→odom` 这条变换不断校准回来。

### Q2.1 先看 TF 链

```text
map                                   ← 地图坐标系（原点=建图起点）
 └── odom          ← 建图时由 slam_toolbox 发；导航时由 AMCL 发
      └── base_footprint   ← 轮式里程计 / Gazebo 差速插件发，会漂移
           └── base_link   ← robot_state_publisher 从 URDF 发
                ├── base_scan
                ├── imu_link
                └── wheel_left_link / wheel_right_link
```

两条关键边：

| 边 | 谁发布 | 特点 |
|---|---|---|
| `odom → base_footprint` | 轮式里程计（仿真里是 Gazebo 差速插件） | 连续、平滑，但积分误差会累积 |
| `map → odom` | 建图时 SLAM；导航时 AMCL | 把里程计漂移“校准”掉 |

### Q2.2 “只在 map 坐标系里算相对关系”的含义

- Nav2 的输入输出都在 `map` 系：目标位姿、全局路径、全局代价地图、机器人在图上的位置。
- 它关心的是“机器人相对障碍物在哪、目标相对机器人在哪”，**不关心这张图在某个更大的世界里摆在什么位置**。
- 没有 `world → map` 这条 TF。Gazebo 世界坐标和 `map` 坐标数值上接近，只是因为出生点固定 `(0,0)` 且 SLAM 从原点开始，属于数值巧合，不是硬连接。
- 更细地说：全局部分（目标、全局路径、全局代价地图）用 `map` 系；局部部分（局部代价地图、控制器）用 `odom` 系。局部用 `odom` 是为了控制平滑，不被 AMCL 的小幅修正干扰。

### Q2.3 “map→odom 由 AMCL 修正”的过程

AMCL 是一个粒子滤波器：

1. 用里程计运动模型预测机器人位姿；
2. 用当前激光 `scan` 和已知地图做匹配打分；
3. 选出置信度最高的位姿，估计机器人在 `map` 里的位姿 `T_map_base`；
4. 用估计值反推发布的变换：

```text
T_map_odom = T_map_base（AMCL 估计） × T_odom_base（里程计）⁻¹
```

**例子**：机器人实际向前走了 1.00 m，轮子打滑让里程计报 1.02 m。

- `odom→base` 仍然是 1.02 m（这条边不改，保持连续）；
- 激光和地图匹配后，AMCL 认为机器人在 `map` 里是 1.00 m；
- 于是 `map→odom` 被设成 `-0.02 m` 的偏置；
- 结果：机器人在 `map` 里的位姿是 1.00 m，局部控制仍然用平滑的 `odom`。

所以 AMCL **不会**把机器人“拉回去”，它只调整两条坐标系之间的偏置。每次修正时 `map→odom` 会有小幅跳变，这是正常的。

### Q2.4 两个实用推论

1. **`/amcl_pose` 站着不动时可能没有新消息**：AMCL 有 `update_min_d: 0.25`、`update_min_a: 0.2` 门控，移动不够就不更新。想看数据先发个目标让车动起来。
2. **SLAM 与 AMCL 不能同时开**：两者都发布 `map→odom`，同时开会看到位置来回跳。建图（阶段 A）和导航（阶段 B/C）必须分开。

**相关命令**

```bash
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /amcl_pose --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /particlecloud --once
```

---

## Q3 “出生点固定 `(0,0)` + 先起 SLAM”白拿“原点=起点”是什么意思？真机怎么办？

**一句话答案**：`slam_toolbox` 把“开始建图时机器人的位姿”定义为 `map` 原点。仿真里出生点是确定值 `(0,0,0)`，且规定先起 SLAM 再动车，所以 `map` 原点自动等于出生点，AMCL 的初始位姿直接填 `(0,0,0)` 就能用。真机没有“确定的出生点”，要么固定物理起点，要么每次启动告诉 AMCL 它在哪。

### Q3.1 仿真里“白拿”的具体链条

1. `tb3_gazebo.launch.py` 默认 `x_pose=0, y_pose=0, yaw=0` → 机器人每次都在世界 `(0,0)`、朝 `+x`。
2. 先启动 `slam_toolbox`，此时机器人还没动 → 第一帧激光对应的位姿就是 `(0,0,0)`。
3. SLAM 把 `map` 原点定在这里 → 机器人初始 `map` 位姿 `(0,0,0)`。
4. 导航阶段 AMCL 的 `set_initial_pose: true`，launch 又把 `initial_pose.x/y/yaw` 覆盖成 `(0,0,0)` → 一开始就定位正确，不需要人工点初始位姿。

**两个前提缺一不可**：

- 出生点固定；
- **先起 SLAM，再动车**。如果先开车后起 SLAM，`map` 原点就不在出生点了，`(0,0,0)` 会错。

注意：`map` 原点不是“厂房中心”，也不是任何地理坐标，它只是**建图起点**。本项目把它碰巧放在出生点，是为了让 `map` 坐标 ≈ Gazebo 世界坐标，写航点时不用换算。

### Q3.2 真机上的两种做法

**做法 A：固定物理起点（推荐，最稳）**

- 选一个可重复到达的位置，比如充电桩或地面标记点；
- 第一次在那里开始建图，保存地图；
- 以后每次开机都把机器人放回同一位置、同一朝向；
- 这样 `map` 原点仍然等于这个起点的位姿，初始位姿可以写死（如果建图时就是在这里起步，通常仍是 `(0,0,0)`）。

**做法 B：起点不固定，每次启动告诉 AMCL 初始位姿**

任选一种方式：

1. 启动参数：

   ```bash
   ros2 launch ros2_demo_bringup tb3_navigation.launch.py \
     map:=/abs/path/factory_12x10.yaml \
     initial_pose_x:=3.2 initial_pose_y:=1.5 initial_pose_yaw:=0.0
   ```

2. RViz 的 **2D Pose Estimate**（本质是发 `/initialpose` 话题，见 Q4）；
3. 调用 AMCL 的 `SetInitialPose` 服务（`nav2_msgs/srv/SetInitialPose`，本机 Jazzy 构建里有）；
4. 完全不知道在哪时，调用 `reinitialize_global_localization` 让粒子撒满整张地图，再让机器人走一段收敛（全局重定位）。

**风险**：初始位姿给错，且环境存在对称/相似区域时，AMCL 可能收敛到错误位置。所以“固定起点 + 给对初始位姿”比“随便放 + 全局重定位”更可靠。

### Q3.3 真机接入还要顺带确认的事

- 激光雷达安装位置/朝向与建图时一致（否则 `base_scan` 到 `base_link` 的静态 TF 不对，定位会偏）；
- 地图、航点、初始位姿三者配套版本管理：重新建图后 `origin` 可能变，旧航点要重新校验；
- 真机 `odom` 的质量（轮距、编码器标定）会直接影响 AMCL 的预测。

**相关文件 / 命令**

- `src/ros2_demo_bringup/launch/tb3_navigation.launch.py`（`initial_pose_x/y/yaw` 参数与 `RewrittenYaml`）
- `src/ros2_demo_navigation/config/nav2_params.yaml:43`（`set_initial_pose: true`）
- `ros2 service list | grep -E 'initial|localization'`

---

## Q4 RViz 的 2D Pose Estimate 是干嘛的？什么时候用？

**一句话答案**：它是给 **AMCL 设置初始位姿**的工具——在地图上点一个位置、拖一个朝向，RViz 把结果发到 `/initialpose` 话题，AMCL 收到后把粒子滤波器重置到那附近。

### Q4.1 它到底做了什么

- RViz 工具栏按钮 `2D Pose Estimate`（快捷键通常是 `P`）。
- 在地图上**左键点住并拖动**：点的位置 = 机器人位置，拖的方向 = 机器人朝向。
- RViz 发布 `geometry_msgs/msg/PoseWithCovarianceStamped` 到 `/initialpose`。
- AMCL 订阅该话题，把粒子云重新撒到给定位姿附近，然后用激光一步步收敛。
- 它**只影响定位**，不会让机器人移动，也不等同于导航目标。

### Q4.2 什么时候用

1. **真机启动位置不固定**，不知道自己在图上的哪；
2. **机器人被搬动/严重打滑**（kidnapped robot），里程计和地图对不上、定位丢失；
3. **粒子云发散**，`/amcl_pose` 明显跳到错误位置；
4. **换了新地图**，`map` 原点变了，旧的初始位姿失效；
5. **仿真里做重定位实验**（比如故意给一个错误初始位姿，再点 2D Pose Estimate 纠正）。

### Q4.3 什么时候不用

- 本项目当前的仿真流程：`set_initial_pose: true` + launch 覆盖 `(0,0,0)`，已经自动完成初始化，**不需要点**。
- 注意不要和 **Nav2 Goal / 2D Goal Pose** 混淆：那个才是“发导航目标”，走 `/navigate_to_pose` action。

### Q4.4 怎么确认生效

```bash
ros2 topic echo /amcl_pose --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /particlecloud --once
ros2 run tf2_ros tf2_echo map odom
```

点完之后：`/amcl_pose` 应贴近你点的位置；粒子云先散开再收敛；`map→odom` 随之变化。如果一直不收敛，先检查地图与真实环境是否一致、激光 TF 是否正确。

---

## Q5 为什么建图用 SLAM、导航用 AMCL？能不能都用 SLAM 或都用 AMCL？

**一句话答案**：SLAM 解决“没有地图时，边定位边建图”；AMCL 解决“已有地图时，只做定位”。建图时没有地图，只能用 SLAM；导航时地图已经固定，用 AMCL 更稳、更省。反过来“都用 AMCL”做不到，“都用 SLAM”能做但不适合巡检。

### Q5.1 两者分工

| | SLAM（`slam_toolbox`） | AMCL |
|---|---|---|
| 目标 | 同时定位 + 建图 | 在已知地图上定位 |
| 需要先有地图 | 不需要 | 需要 |
| 地图会不会变 | 会增长，回环时会整体优化，坐标可能跳变 | 只读，不变 |
| 主要输出 | `/map` + `map→odom` | `map→odom`、`/amcl_pose`、粒子云 |
| 典型阶段 | 第一次进新环境（阶段 A） | 日常导航/巡检（阶段 B/C） |

### Q5.2 为什么建图必须用 SLAM

建图阶段还没有地图，AMCL 没有可匹配的对象，无从定位。SLAM 用激光同时估计轨迹和地图，走完一圈就能输出 PGM + YAML。

### Q5.3 为什么导航用 AMCL 而不是继续 SLAM

1. **地图必须固定**：巡检航点写在 `map` 系里。SLAM 的回环优化会让地图整体“缝合”、坐标跳变，旧航点可能落到墙里。
2. **定位更稳**：AMCL 专门为“已知静态地图”设计，粒子滤波收敛后精度和稳定性通常优于持续建图。
3. **开销更小**：不用持续扩展/优化地图，也不用反复发布整张地图。
4. **全局代价地图稳定**：`map_server` 只加载一次，静态层不会反复变化，规划结果可复现。
5. **避免 TF 冲突**：SLAM 和 AMCL 都发布 `map→odom`，同时开会导致位置乱跳。

**例外**：探索未知区域（frontier exploration）时，确实会“边 SLAM 边导航”，因为目标就是去没建过图的地方。巡检是“已知地图重复走”，用 AMCL 更合适。

### Q5.4 能不能都用 SLAM？

技术上可以：

- 让 `slam_toolbox` 一直在线，Nav2 照样能导航；
- 但地图不是固定的，航点/目标可能随回环失效；
- 定位稳定性、计算开销都不如 AMCL；
- 若同时再开 AMCL，会变成两个 `map→odom` 发布者，直接冲突。

所以：**探索阶段可以，正式巡检不建议。**

### Q5.5 能不能都用 AMCL？

不行。AMCL 只做定位，不具备建图能力；没有地图时它没有参照物，属于“鸡生蛋”问题。必须先有一次 SLAM 建图产出地图。

### Q5.6 环境变了怎么办

AMCL 假设地图是静态的。货架被移动、通道被封住时：

- 静态地图会过时，AMCL 的匹配会变差，定位可能漂移；
- 代价地图的障碍层只能处理**临时**障碍（人、纸箱），不能修正静态地图；
- 正确做法是重新建图（重跑阶段 A），并用 `tools/map_check.py` 重新校验航点。

---

## Q6 yaw 与四元数：干嘛的、有什么用、在哪用

**一句话答案**：机器人的位姿由“在哪”（position）和“朝哪”（orientation）组成；`yaw` 是“朝哪”在人话里的写法，四元数 `(x, y, z, w)` 是它在 ROS 消息里的写法。平面机器人只用一个 yaw，换算只有两行：`z = sin(yaw/2)`、`w = cos(yaw/2)`。

### Q6.0 先讲清楚：它是干嘛的

#### （1）它解决的是“朝哪边”的问题

| 位姿的组成部分 | 回答的问题 | 2D 表示 |
|---|---|---|
| position | 机器人在哪 | `(x, y)` |
| orientation | 机器人朝哪边 | `yaw` |

只有 `(x, y)` 是不够的：同一个点，机器人可以面朝东、西、南、北。对差速机器人来说，车头朝哪直接影响它怎么转弯、怎么到达；对巡检来说，“到点拍照”还要求相机朝向某个方向——这个方向就是 yaw。

#### （2）yaw 和四元数是同一条信息的两种写法

| 写法 | 长什么样 | 给谁看 | 本项目在哪出现 |
|---|---|---|---|
| yaw | 一个角度，如 `3.14` | 人写配置、看日志 | `factory_points.yaml` |
| 四元数 | 四个数，如 `(0, 0, 1.0, 0.0008)` | ROS 消息 / TF | `PoseStamped.orientation` |

平面机器人只有 yaw 一个旋转自由度，所以四元数里只有 `z`、`w` 两项非零，`x`、`y` 永远是 0。**四元数不是“四个角度”**，它只是旋转的另一种编码。

#### （3）一个航点的完整故事

以 `north_aisle` 为例：

1. 你在 YAML 里写：

   ```yaml
   - name: north_aisle
     x: 5.5
     y: 7.5
     yaw: 3.14
   ```

   意思是：开到 `(5.5, 7.5)`，**到点后面朝 -x（西）**。

2. `patrol_client` 把它换成四元数：

   ```text
   z = sin(3.14 / 2) = 1.0
   w = cos(3.14 / 2) = 0.0008
   → (0, 0, 1.0, 0.0008)
   ```

3. Nav2 收到的目标是：

   ```text
   position    = (5.5, 7.5)
   orientation = (0, 0, 1.0, 0.0008)
   ```

4. 机器人开到 `(5.5, 7.5)`，然后原地转到车头朝西。
5. Nav2 检查：位置误差 < 0.25 m、朝向误差 < 0.25 rad（约 14.3°），才算 `SUCCEEDED`。如果它到点后面朝东（yaw≈0），朝向误差约 π，远大于 0.25，会继续转或最终失败。

**所以 yaw 不是装饰**：它决定“到点后脸朝哪”，也参与“是否算到达”的判定。

#### （4）它在项目里实际出现的 6 个地方

| 位置 | 形式 | 作用 |
|---|---|---|
| `factory_points.yaml` | yaw | 人写：每个航点到点后的朝向 |
| `patrol_logic.yaw_to_quaternion()` | 转换 | 把 yaw 打包成消息要的四元数 |
| `NavigateToPose` 目标 | 四元数 | 告诉 Nav2 终点位置和终点朝向 |
| `general_goal_checker` | yaw tolerance | 判定朝向是否达标（0.25 rad ≈ 14.3°） |
| 控制器 / 代价地图 / 规划器 | 当前位姿四元数 | 知道车头朝哪，决定前进/转弯；规划起点也含朝向 |
| TF / AMCL / odom / RViz | 四元数 | 坐标系姿态；RViz 拖拽方向直接变成四元数 |

#### （5）三个最容易误解的点

1. **`orientation: {w: 1.0}` 不是“朝向随便”**——它表示 yaw = 0，即朝 +x。
2. **四元数不是四个角度**——它描述“绕某根轴转多少角度”，平面下只有 `z`、`w` 有意义。
3. **yaw 不只影响最后转个身**——它还决定 goal 是否判定成功；朝向差太多会一直转甚至失败。

#### （6）怎么用：从“想让它朝哪”到“写进配置”

**步骤**

1. 在 RViz 的地图上找到航点，确定到点后希望机器人（或相机）朝哪。
2. 把方向换成弧度：0 = +x，1.57 = +y，3.14 = -x，-1.57 = -y；斜向用 `角度 × π / 180`。
3. 写进 `factory_points.yaml` 的 `yaw`。
4. 跑一次巡检，看最后朝向：`tf2_echo` 的 RPY，或 RViz 里的箭头。
5. 如果朝向不对或一直失败，先核对 yaw 和 goal checker 容差。

> `map_check.py` 只检查“点在空闲格”，**不检查 yaw 是否合理**；朝向要自己确认。

**常用方向速查**

| 想朝向 | yaw | 四元数 `(z, w)` |
|---|---|---|
| +x（东） | 0 | `(0, 1)` |
| +y（北） | 1.5708 | `(0.7071, 0.7071)` |
| -x（西） | 3.1416 | `(1, 0)` |
| -y（南） | -1.5708 | `(-0.7071, 0.7071)` |
| 东北 45° | 0.7854 | `(0.3827, 0.9239)` |

**发一个带朝向的命令行目标**（到 `(5.5, 7.5)` 后面朝西）：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.5, y: 7.5}, orientation: {z: 1.0, w: 0.0008}}}}" \
--feedback
```

**把四元数读回 yaw**：

```bash
python3 -c "import math; z,w=1.0,0.0008; print(2*math.atan2(z,w))"
```

#### （7）结合实际场景怎么看

1. **巡检拍照**：`yaw` 就是相机要拍的方向。相机不在车头正前方时，要把安装偏置算进去（例如相机朝右 90°，车头就要比目标方向多转 +1.57）。
2. **窄通道**：把 `yaw` 设成通道走向，到点后不用在窄处掉头；东侧 1.9 m 通道尤其要注意。
3. **充电桩/对接**：目标 `yaw` 朝桩，docking server 负责最后一段，但接近方向会影响成功率。
4. **真机**：`map` 的 +x 不是地理东，而是**建图开始时车头的方向**。所有 yaw 都相对 `map` 坐标系，不要拿指南针换算。
5. **差速车**：同样的 `(x, y)`、不同 `yaw`，路径和耗时可能不同——车头朝向决定了它要转多少。
6. **到点后原地转很久**：先看目标 yaw 和当前 yaw 差多少；差接近 π 本来就要转半圈，属正常。
7. **一直失败**：检查 `yaw_goal_tolerance`（0.25 rad）、目标点附近有没有转身空间、AMCL 朝向是否漂移。
8. **重新建图**：如果建图起点朝向变了，`map` 坐标系整体旋转，所有航点的 `(x, y, yaw)` 都要重新标定。

> 下面 Q6.1 起是公式和细节；日常使用记住上面这几条就够了。

### Q6.1 为什么配置里用 yaw

- 本项目机器人是差速底盘，只在二维平面运动：位置 `(x, y)` + 朝向 `yaw` 就能完整描述位姿。
- `factory_points.yaml` 里的 `yaw` 是**到达该航点时的最终朝向**，单位是**弧度**，不是角度。
- 相比四元数，一个角度数字更适合人写和检查。

### Q6.2 yaw 的定义与符号

ROS 使用右手坐标系（REP-103）：x 向前、y 向左、z 向上。

- `yaw` 是绕 +z 轴的旋转角，从上方看**逆时针为正**（右手定则）。
- `yaw = 0` 朝 +x；`yaw = π/2` 朝 +y；`yaw = π` 朝 -x；`yaw = -π/2` 朝 -y。
- 常用范围 `(-π, π]`；`θ` 和 `θ + 2π` 表示同一个朝向。

本项目对照：

| yaw | 朝向 |
|---|---|
| 0 | +x（东） |
| 1.57 | +y（北） |
| 3.14 | -x（西） |
| -1.57 | -y（南） |

### Q6.3 为什么 ROS 消息里用四元数

`geometry_msgs/msg/Quaternion` 的字段是 `x, y, z, w`。即使只做平面运动，Nav2、TF、AMCL 也统一用四元数，原因：

1. **没有万向节锁**：欧拉角（roll/pitch/yaw）在 pitch = ±90° 时会有奇异；
2. **组合旋转方便**：两个旋转相乘即可，不需要处理角度回绕；
3. **插值平滑**：SLERP 可以沿最短路径插值；
4. **统一格式**：2D/3D、机械臂、无人机都用同一套消息。

### Q6.4 四元数基础

单位四元数：

```text
q = w + xi + yj + zk，且 x² + y² + z² + w² = 1
```

表示“绕单位轴 `(ax, ay, az)` 旋转角度 θ”：

```text
x = ax * sin(θ/2)
y = ay * sin(θ/2)
z = az * sin(θ/2)
w =     cos(θ/2)
```

注意是**半角** θ/2，这是最容易写错的地方。

平面机器人只绕 z 轴转，所以轴是 `(0, 0, 1)`：

```text
x = 0
y = 0
z = sin(yaw/2)
w = cos(yaw/2)
```

### Q6.5 yaw ↔ 四元数换算

**yaw → 四元数**（本项目 `patrol_logic.yaw_to_quaternion()` 的实现）：

```text
x = 0
y = 0
z = sin(yaw / 2)
w = cos(yaw / 2)
```

**四元数 → yaw**：

```text
yaw = atan2(2*(w*z + x*y), 1 - 2*(y² + z²))
```

平面情况下 `x = y = 0`，可简化为：

```text
yaw = 2 * atan2(z, w)
```

用 `atan2` 而不是 `asin`，才能正确处理四个象限。

**本项目数值对照**：

| yaw | `(x, y, z, w)` | 说明 |
|---|---|---|
| 0 | `(0, 0, 0, 1)` | 单位四元数，朝 +x |
| 1.57 | `(0, 0, 0.7068, 0.7074)` | 朝 +y（精确 π/2 时是 0.7071/0.7071） |
| 3.14 | `(0, 0, 1.0000, 0.0008)` | 朝 -x；`w≈0.0008` 不是 0，因为 3.14 ≠ π |
| -1.57 | `(0, 0, -0.7068, 0.7074)` | 朝 -y |

> `3.14` 与真正的 π（3.14159265…）差 0.00159 rad ≈ 0.09°，对巡检没有影响；如果要求严格朝 -x，可以写 `3.14159265`。

**旋转矩阵（帮助理解）**：

yaw-only 的旋转矩阵是：

```text
R = [ cos(yaw)  -sin(yaw)  0 ]
    [ sin(yaw)   cos(yaw)  0 ]
    [    0          0      1 ]
```

四元数只是这个旋转的另一种紧凑表示。

### Q6.6 在本项目里的调用链

```text
factory_points.yaml 里的 yaw
   │ load_patrol_config()
   ▼
Waypoint(name, x, y, yaw)
   │ waypoint_to_pose_stamped()
   │ yaw_to_quaternion(): (0, 0, sin(yaw/2), cos(yaw/2))
   ▼
PoseStamped.pose.orientation
   │ NavigateToPose action
   ▼
Nav2 goal checker：yaw_goal_tolerance = 0.25 rad（≈14.3°）
```

两个实践要点：

1. **Nav2 的最终朝向要求**由 `nav2_params.yaml` 的 `general_goal_checker.yaw_goal_tolerance: 0.25` 决定。到点后机器人必须落在目标 yaw 的 ±0.25 rad 内，否则不算成功。
2. **`orientation: {w: 1.0}` 不是“朝向随便”**，它表示 yaw = 0（朝 +x）。用 `ros2 action send_goal` 手动发目标时，如果不关心朝向，也要意识到 goal checker 仍会要求最终朝向接近这个值。

### Q6.7 常见坑

| 坑 | 说明 |
|---|---|
| 角度当弧度 | ROS 全用弧度；90° 要写 1.5708，不是 90 |
| 忘记半角 | `z=sin(yaw)`、`w=cos(yaw)` 是错的，必须除以 2 |
| 字段顺序 | ROS 消息是 `(x, y, z, w)`，`w` 在最后；数学教材常写 `(w, x, y, z)` |
| 符号约定 | yaw 正方向是俯视逆时针（绕 +z），和某些 2D 图像坐标系的顺时针相反 |
| 四元数未归一化 | 手工构造时要保证 `x²+y²+z²+w²=1`，否则旋转会缩放/错误 |
| 全零四元数 | `(0,0,0,0)` 不是合法旋转；单位旋转是 `(0,0,0,1)` |
| `q` 与 `-q` | 两者表示同一旋转，比较四元数时不能直接比数值 |
| 只看 `w` 判朝向 | 不对；平面朝向由 `z` 和 `w` 共同决定 |

### Q6.8 验证命令

```bash
# 手工验算 yaw=1.57 的四元数
python3 -c "import math; y=1.57; print((0, 0, math.sin(y/2), math.cos(y/2)))"

# TF 会同时显示四元数和 RPY（roll/pitch/yaw）
ros2 run tf2_ros tf2_echo map base_link

# 看 AMCL 输出的朝向
ros2 topic echo /amcl_pose --once \
  --qos-durability transient_local --qos-reliability reliable \
  --field pose.pose.orientation
```

### Q6.9 一句话总结

**yaw 是给人用的平面朝向；四元数是给 ROS 用的旋转格式。平面场景的换算只有两条：`z = sin(yaw/2)`、`w = cos(yaw/2)`，其余两项为 0。**

---

## Q7 真实巡检项目是不是也“先建图、再设点”？完整流程是什么？

**一句话答案**：是。绝大多数基于地图导航的巡检项目都按“现场勘察 → 标定 → 建图 → 地图验收 → 定位验证 → 点位示教 → 任务编排 → 试运行 → 版本化运维”推进。但“建图”和“设点”通常由不同角色、在不同阶段完成，中间还有地图清理、定位验证和点位动作配置，不是建完图随手点几个坐标就结束。

### Q7.1 和本项目 demo 的对应关系

| 阶段 | 本项目 demo | 真实项目 |
|---|---|---|
| 建图 | 遥控 + `slam_toolbox` + `map_saver_cli` | 专业建图流程 + 地图清理 + 验收 |
| 地图 | 一张 PGM + YAML | 2D 栅格 +（可选）3D 点云 + 虚拟墙/语义 |
| 定位 | AMCL + 固定出生点 `(0,0,0)` | AMCL / NDT / 反光板 / 二维码 / 多传感器融合 |
| 点位 | `factory_points.yaml` 的 `(x,y,yaw)` | 示教点位 + 动作/停留/云台/检测项 |
| 任务 | `patrol_client` 顺序执行 | 调度系统编排：定时、循环、回充、异常处理 |
| 验证 | `map_check.py` + 跑一遍 | 到达率、拍照成功率、误报率、长时间稳定性 |

### Q7.2 完整流程（8 个阶段）

#### 阶段 0 · 现场勘察

- 确认巡检对象、路线、通道宽度、地面材质、坡道、电梯/门、充电位、网络、光照、人流和叉车。
- 输出：点位清单、路线草图、风险清单。
- 重点看：最窄通道、转弯半径、反光/玻璃、动态障碍、GPS 是否有覆盖。

#### 阶段 1 · 标定

- 激光/相机外参、IMU、轮径/轮距、时间同步、TF 树。
- 输出：标定参数和 TF 配置。
- 检查：`base_link → base_scan` 正确、直线行驶里程计误差可接受、所有节点时间戳一致。

#### 阶段 2 · 建图

- 方式：遥控建图最常见；也有自动探索建图、多楼层/多区域分段建图。
- SLAM 选择：
  - 2D 激光：`slam_toolbox`、Cartographer；
  - 3D 激光：LIO-SAM、FAST-LIO 等；
  - 视觉 SLAM：光照稳定、纹理丰富的场景。
- 要点：慢速、走闭合回路、尽量避免人或叉车入镜、覆盖所有通道、记录建图起点。
- 输出：原始地图（PGM/YAML 或点云）。

#### 阶段 3 · 地图后处理与验收

- 清理动态物体留下的“鬼影”、补洞、调整占据阈值、加虚拟墙/禁行区/限速区。
- 大场地或多楼层：分图、地图拼接、拓扑路网。
- 检查：通道连通、不穿墙、没有大面积未知、定位特征足够。
- 输出：**冻结版本**的地图 + 版本号。

#### 阶段 4 · 定位验证

- 加载冻结地图，验证初始定位、重定位、长距离漂移和重复性。
- 场景要覆盖：不同时间、有人/无人、货物变动、灯光变化。
- 重复货架/对称通道是难点：AMCL 可能在相似区域跳变，需要反光板、二维码、3D 特征或多传感器融合。
- 输出：定位验收记录。

#### 阶段 5 · 点位示教

- 两种方式：
  1. 把机器人开到点位，记录当前位姿（示教）；
  2. 在地图/后台界面上点选坐标和朝向。
- 每个点记录的不只是 `(x, y, yaw)`，还包括动作和策略（见 Q7.3）。
- 检查：可达、点在空闲区、有转身空间、相机视野不被遮挡、朝向正确。
- 输出：点位表/任务配置。

#### 阶段 6 · 任务编排

- 巡检顺序、循环/定时、回充、跳过/重试、电梯/门、交通管制、限速区。
- 真实项目通常用调度系统或任务编辑器，不是手写 YAML。
- 输出：任务计划。

#### 阶段 7 · 试运行与验收

- 空载 → 带载；白天/夜间；故障注入（堵路、定位丢失、低电、断网）。
- 指标：到达率、拍照成功率、识别准确率/误报率、平均耗时、MTBF。
- 输出：验收报告。

#### 阶段 8 · 上线运维与地图更新

- 环境变化（货架移动、改造）会让地图失效，需要重建图并重新校验/示教点位。
- 地图、点位、任务三者要**版本绑定**。
- 多机器人：共用同一地图坐标系，统一初始定位方式（充电桩、二维码等）。
- 输出：运维流程和变更记录。

### Q7.3 真实点位不只是 `(x, y, yaw)`

| 字段 | 例子 | 作用 |
|---|---|---|
| `pose` | `(5.5, 7.5, 3.14)` | 到哪、朝哪 |
| `dwell` | 3 s | 停留时间 |
| `action` | 拍照 / 测温 / 读表 | 巡检动作 |
| `gimbal` | pan/tilt/zoom 预置位 | 云台控制 |
| `speed` | 0.3 m/s | 该段限速 |
| `retry/skip` | 重试 1 次 / 跳过 | 异常策略 |
| `detection` | 仪表读数、温度阈值 | 业务判定 |
| `upload` | 图片、事件、告警 | 后台对接 |

### Q7.4 真实建图与 demo 的关键差异

1. **传感器更多、标定更严**：2D/3D 激光、IMU、轮速、相机，外参错一点定位就偏。
2. **地图要清理和验收**：SLAM 原始输出通常不能直接上线。
3. **定位方案不一定用 AMCL**：重复货架、长走廊、大场地可能用 3D 定位、反光板或二维码。
4. **点位带业务动作**：拍照、云台、测温、读表、告警阈值，不是纯坐标。
5. **任务由调度系统编排**：定时、循环、回充、电梯、门禁、多机避让。
6. **安全要求更高**：急停、防撞条、安全激光、限速区、人员检测。
7. **地图会过期**：环境变化后必须重建图并重新标定点位。

### Q7.5 最常见的坑

| 坑 | 后果 | 预防 |
|---|---|---|
| 建图时有人/叉车走动 | 地图出现鬼影、假障碍 | 清场建图，或后期清理 |
| 地图版本和点位版本不一致 | 点位落到墙里/漂移 | 地图、点位、任务绑定版本号 |
| 重复货架/对称通道 | AMCL 跳到相似位置 | 加反光板/二维码/3D 特征 |
| 点位朝向没考虑相机/云台 | 照片拍偏、漏检 | 示教时按实际视野确认 |
| 窄通道没有转身空间 | 到点后转不过去 | 勘察时验证转弯半径 |
| 环境变了不重标定 | 定位漂移、任务失败 | 建立地图更新流程 |
| 多机器人坐标系不一致 | 同一任务在不同车上表现不同 | 统一地图和初始定位 |
| 只测一次就上线 | 长时间运行才发现问题 | 试运行覆盖多时段和故障注入 |

### Q7.6 角色、工具与交付物

真实项目通常不是一个人从头做到尾。小项目 1–2 人兼多角色，大项目会拆成实施、应用、算法、运维。

| 阶段 | 主要角色 | 常用工具 | 交付物 |
|---|---|---|---|
| 现场勘察 | 实施/售前 | 测距仪、卷尺、现场检查表 | 点位清单、路线草图、风险清单 |
| 标定 | 实施 | 标定板、ROS 标定工具、卷尺 | 标定参数、TF 配置 |
| 建图 | 实施 | 遥控器/手柄、SLAM、`rosbag` | 原始地图、bag、建图记录 |
| 地图后处理 | 实施/算法 | 地图编辑器、脚本 | 冻结地图 + 版本号 |
| 定位验证 | 算法/实施 | RViz、脚本、地面标记 | 定位验证报告 |
| 点位示教 | 应用 | 示教器/后台、相机预览 | 点位表、样例照片 |
| 任务编排 | 应用 | 调度系统/FMS | 任务配置 |
| 试运行 | 项目/客户 | 监控平台、报表 | 验收报告 |
| 运维 | 客户运维/厂商 | 监控、版本管理 | 变更记录、运维手册 |

关键点：**建图完成后的地图是“冻结资产”**，后面的点位示教、任务编排都以这一版地图为准；地图一变，点位必须复核。

### Q7.7 分阶段操作细节与验收指标

> 下面的指标是常见目标值，具体项目按合同/现场调整。

#### 阶段 0 · 现场勘察

| 检查项 | 典型要求 |
|---|---|
| 通道净宽 | ≥ 机器人宽度 + 0.6 m，建议留 1.0 m 余量 |
| 门宽/电梯门 | 大于机器人宽度 + 0.3 m |
| 坡道 | 坡度 < 5°，机器人不溜坡 |
| 台阶/缝隙 | 高度差 < 2 cm |
| 地面 | 环氧/水泥/油污/水渍，是否打滑 |
| 反光/玻璃 | 玻璃门、镜面、不锈钢，会干扰激光 |
| 网络 | WiFi RSSI ≥ -70 dBm，漫游切换正常 |
| 充电位 | 尺寸、电源、回充路径 |
| 人车混行 | 叉车/人员高峰时段、限速要求 |

输出模板至少包含：点位 ID、位置描述、巡检项、期望朝向、停留时间、动作、备注。

#### 阶段 1 · 标定

| 项目 | 方法 | 典型验收 |
|---|---|---|
| 轮径/轮距 | 直线 5 m、原地转 360° | 直线误差 < 1%，回正误差 < 1° |
| 激光外参 | 对着已知墙面/角点 | 墙面与地图重合 |
| 相机内参 | 棋盘格 | 重投影误差 < 1–2 px |
| 相机外参 | 手眼标定/标定板 | 目标点在图像中的位置误差可接受 |
| IMU | 静止零偏、转动一致性 | 零偏稳定 |
| 时间同步 | PTP/NTP、时间戳检查 | 传感器间偏差 < 10 ms |
| TF | `tf2_echo` 逐段检查 | 所有 frame 可查、无断链 |

失败信号：地图重影、直线走偏、激光与地图错位、照片与激光点云对不上。

#### 阶段 2 · 建图

操作要点：

1. 清场，电量 > 80%，确认遥控/键盘可用；
2. 开始录 `rosbag`（至少 `/scan /odom /tf /clock`）；
3. 速度 0.2–0.5 m/s，转角放慢，避免原地快速旋转；
4. 路线：外圈 → 主通道 → 支路 → 回到起点闭合；
5. 每个区域至少走一遍，避免漏扫；
6. 记录建图起点、朝向、时间、参数、软件版本。

2D SLAM 常用参数：`resolution: 0.05`、`map_update_interval`、`minimum_travel_distance/angle`、回环检测开关。

质量判据：

- 墙线直，没有明显弯曲/重影；
- 通道连通，没有“假墙”；
- 闭环误差 < 1 个格子（约 5 cm）；
- 未知区域可控，不影响导航。

输出：原始地图 + bag + 建图记录。

#### 阶段 3 · 地图后处理

- 清理人/叉车留下的鬼影、拖尾、玻璃反射；
- 补洞要谨慎，不要把真实障碍“补没”；
- 加虚拟墙、禁行区、限速区、充电区；
- 给区域/通道/房间做语义命名；
- 与实际尺寸对比，误差 < 1%；
- 生成版本号和 checksum。

失败信号：点位落在未知区、通道被膨胀层堵死、虚拟墙把巡检路线切断。

#### 阶段 4 · 定位验证

测试矩阵：

| 场景 | 目的 |
|---|---|
| 冷启动 | 确认初始定位可用 |
| 充电桩出发 | 固定起点的一致性 |
| 任意点重定位 | 被搬动/丢失后的恢复 |
| 长距离往返 | 累积漂移 |
| 动态遮挡 | 人/叉车挡住激光 |
| 灯光变化 | 相机方案必测 |
| 人流高峰 | 动态环境稳定性 |

典型指标：重复到点误差 < 5 cm、重定位时间 < 10 s、定位成功率 > 99%、无频繁跳变。

失败处理：加反光板、二维码、3D 特征，或改用 3D 激光/融合定位。

#### 阶段 5 · 点位示教

两种方式：

1. **示教**：把车开到点，停车，记录当前位姿；
2. **地图点选**：在后台地图上点坐标和朝向。

每个点至少确认：

- 位置在空闲区，周围有转身空间；
- `yaw` 与相机/云台视野匹配；
- 拍照预览无遮挡、距离合适、补光够；
- 到点路径可规划、可实际开过去；
- 停留时间、动作、检测项、重试/跳过策略。

输出：点位表 + 每个点的样例照片。

#### 阶段 6 · 任务编排

调度系统通常要配置：

- 巡检顺序、循环/定时、优先级；
- 回充策略、断点续跑；
- 到点失败重试/跳过/告警；
- 电梯、门禁、交通管制；
- 多机器人避让、限速区、禁行区；
- 人工接管和急停。

上线前用 bag 回放或仿真跑一遍，确认不会在窄通道/门口卡死。

#### 阶段 7 · 试运行

按顺序推进：

1. 空载单点；
2. 空载全线；
3. 带载全线；
4. 夜间/高峰时段；
5. 故障注入。

故障注入清单：堵路、移走地图障碍、强光、遮挡激光、断网、低电、急停、定位丢失。

典型验收指标：到达率 ≥ 99%、拍照成功率 ≥ 99%、单圈时间达标、人工干预次数可接受、MTBF 达标。

#### 阶段 8 · 运维与地图更新

触发重建图的情况：货架移动、施工改造、地面变化、传感器更换/移位。

标准流程：

```text
评估影响 → 备份旧版本 → 重建图/局部更新 → 地图验收
→ 点位复核/重新示教 → 回归测试 → 发布新版本 → 监控
```

地图、点位、任务、软件版本要能对应；出问题能回滚到上一版。

### Q7.8 技术路线怎么选

| 路线 | 适用场景 | 优点 | 缺点 |
|---|---|---|---|
| 2D 激光 + AMCL | 单层、结构稳定、通道清晰 | 成本低、成熟、算力小 | 重复区域易混，动态影响大 |
| 3D 激光 + LIO/NDT | 大场地、重复结构、3D 特征丰富 | 稳定、精度高 | 成本高、算力高、标定复杂 |
| 反光板定位 | 工业环境、高精度重复停靠 | 精度高、稳定 | 需要布设和维护反光板 |
| 二维码/标签 | 充电、对接、关键点位 | 绝对定位、部署简单 | 需要维护标签、易脏污 |
| 磁条/色带/示教复现 | 固定路线、改造少的产线 | 简单可靠 | 不灵活、改线成本高 |

选择原则：**先看环境特征（是否重复、是否动态、是否有玻璃），再看精度要求，最后看预算和运维能力。**

### Q7.9 示例：5000 m² 厂房、20 个点位

> 下表是示例排期，不是标准答案；实际取决于现场复杂度、机器人数量和验收要求。

| 阶段 | 典型工作量 |
|---|---|
| 现场勘察 | 1–2 天 |
| 标定 | 0.5–1 天 |
| 建图 | 1–2 天 |
| 地图后处理 | 1–2 天 |
| 定位验证 | 1–2 天 |
| 点位示教 | 1–2 天 |
| 任务编排 | 1–2 天 |
| 试运行 | 5–10 天 |
| 验收 | 1–2 天 |
| **合计** | **约 3–5 周** |

多楼层、100+ 点位、多机器人项目会显著更长，还要增加地图拼接、电梯联动、车队调度和安全评估。

### Q7.10 交付物清单

一个可验收的项目通常要交付：

- 地图文件 + 版本号 + checksum；
- 点位表（CSV/YAML/JSON）+ 样例照片；
- 任务配置/调度配置；
- 标定参数和 TF 配置；
- 定位验证报告；
- 试运行/验收报告；
- 运维手册、地图更新流程、回滚方案；
- 培训记录和备件清单。

### Q7.11 一句话总结

**“先建图、再设点”是对的，但真实项目是一条工程链：建图 → 地图验收 → 定位验证 → 点位示教 → 任务编排 → 试运行 → 版本化运维。地图和点位必须绑定版本，定位方案要按现场特征选，不能照搬 demo 的 AMCL。**

---

## Q8 仿真和实机怎么对接？具体流程、对接重点是什么？

**一句话答案**：把 ROS 接口当成“合同”。在实际 topic 名称（含 remap）、消息类型、frame、单位/轴向、频率、时间戳和 QoS 兼容的前提下，实机驱动提供 `/scan`、`/odom`、`/tf`（`/imu`、`/joint_states` 视平台），并消费 `/cmd_vel`，上层的 SLAM、AMCL、Nav2 和巡检状态机就可以复用。真正要换的是最底层 bringup（Gazebo/桥接 → 实机驱动）和平台参数；实机的相机、后台、电量与安全联锁仍需单独接入。

### Q8.1 先分层：哪些换、哪些不换

| 层 | 仿真里是什么 | 实机上是什么 | 要不要改 |
|---|---|---|---|
| 应用层 | `patrol_client`、`factory_points.yaml`、模拟拍照事件 | 导航任务状态机可复用；接入真相机、后台和调度 | 重标航点，并按实机接入业务 I/O |
| 导航层 | Nav2（AMCL/planner/controller/costmap） | 同一套 | 改 footprint/速度等参数 |
| 建图层 | `slam_toolbox` | 同一套 | 改雷达参数 |
| 地图 | `factory_12x10.pgm/yaml` | 实机重建的地图 | **必须重建** |
| TF/URDF | TB3 URDF + Gazebo 差速插件 | 实机 URDF + 底盘驱动 | 换成实机模型 |
| 传感器 | Gazebo `gpu_lidar` / IMU | 实机雷达 / IMU 驱动 | 换驱动，按接口合同对齐 |
| 时钟 | Gazebo `/clock`，`use_sim_time=true` | 系统时间，`use_sim_time=false` | **必须改** |
| 执行器 | 桥接 `/cmd_vel` → 差速插件 | `/cmd_vel` → 电机驱动 | 换驱动；类型不同就显式适配 |

核心原则：**算法和任务状态机尽量复用，下层驱动可换，中间用接口合同对齐；实机业务与安全能力不能因为 topic 同名就被视为已经接好。**


### Q8.2 接口合同（最重要的一张表）

| 接口 | 类型 | 方向 | 关键字段 | 仿真来源 | 实机来源 |
|---|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | 发布 | `frame_id`、`angle_min/max`、`range_min/max` | Gazebo lidar + bridge | 雷达驱动 |
| `/odom` | `nav_msgs/msg/Odometry` | 发布 | `frame_id=odom`、`child_frame_id=base_footprint`、协方差 | Gazebo 差速插件 + bridge | 轮速/融合里程计 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 发布 | `odom→base_footprint` | Gazebo 插件 | 底盘驱动 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | 发布 | `base_footprint→base_link→传感器` | `robot_state_publisher` | 实机 URDF + `robot_state_publisher` |
| `/imu` | `sensor_msgs/msg/Imu` | 发布 | `frame_id`、角速度/加速度 | Gazebo IMU + bridge | IMU 驱动 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 | 轮子关节 | Gazebo + bridge | 底盘驱动 / `ros2_control` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅 | `linear.x`、`angular.z` | bridge → 差速插件 | 电机驱动；若要求 `TwistStamped`，显式转换或统一配置 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 发布 | 仿真时间 | Gazebo | **实机正常运行没有** |
| `map→odom` | TF | 发布 | 定位结果；同一时间只能有一个权威来源 | SLAM / AMCL | 同一套 |
| `/navigate_to_pose` | Action | 服务端 | `NavigateToPose` | Nav2 | 同一套 |

对接时逐项核对：**名字/remap、类型、方向、frame、单位与轴向、频率、时间戳、QoS 兼容性**。QoS 是“兼容”而不是每项取值完全相同；topic/frame 也可以通过 remap 或参数适配，但适配必须显式、可检查，不能靠两边碰巧一致。

> 当前项目的 SLAM/Nav2 主链路硬需求是 `/scan`、`/odom`、`/tf`、`/cmd_vel`；`/imu`、`/joint_states` 按平台提供（接 EKF/融合或需要轮子 TF 时才有意义），没有它们不影响本项目的建图/导航。

### Q8.3 具体对接流程（10 步，第 0–9 步）

#### 第 0 步 · 准备

- 实机 URDF、底盘驱动、雷达/IMU 驱动、遥控方式、**独立硬件急停**；
- 确认 ROS 2 版本、DDS 实现、`ROS_DOMAIN_ID`；
- 准备一份“仿真接口清单”（从 `ros2 topic list -t`、`ros2 topic info -v` 导出）；
- 在车辆移动前定义限速、watchdog、断网/低电/定位丢失的降级行为，并准备空旷测试区；
- 预先填写验收口径：直线/转角误差、单点超时、长稳圈数 N、成功率和允许的人工接管次数。

#### 第 1 步 · 只起实机驱动

- 不启动 Nav2、不启动 SLAM；
- 确认 `/scan`、`/odom`、`/tf`、`/tf_static` 都有数据；`/imu`、`/joint_states` 按平台确认（非主链路硬需求）；
- `ros2 topic list -t` 对比仿真的类型；
- `ros2 topic hz` 对比频率，同时检查单位、轴向和数值范围。

#### 第 2 步 · 检查时间

- 实机全部节点 `use_sim_time=false`，并确认没有 `/clock` 依赖；
- 残留 `use_sim_time=true` 的定时器、TF 或消息处理可能停住或报 extrapolation，不能只看进程是否还活着；
- 确认雷达/里程计/TF 的时间戳基于同一时间基准；跨主机时用 NTP/PTP 等做时钟同步；
- 固定延迟不要求绝对为零，但必须已测量、稳定，并在需要时补偿；`use_sim_time=false` 不代表传感器时间戳自动对齐。

#### 第 3 步 · 检查 TF 树

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_footprint base_scan
ros2 topic info /tf -v
```

确认 frame 名字、父子关系和传感器外参正确。**`/tf` 有多个发布者是正常现象**；要排除的是同一个 `parent→child` 变换被多个节点同时作为权威来源发布，尤其 `map→odom` 和 `odom→base_footprint`。不能仅凭 `/tf` 的发布者总数判断冲突，要结合 `view_frames`、各变换的实际来源和随时间变化的数值判断。

#### 第 4 步 · 检查当前阶段的 QoS

- 此时只有驱动，先查 `/scan`、`/odom`、`/cmd_vel` 的 publisher/subscriber QoS；
- `/scan` 常见 sensor data（best effort），但也可能是 reliable，以实际端点是否兼容为准；
- 用 `ros2 topic info -v` 检查 QoS，不用“必须与仿真完全相同”作为判据；
- `/map` 此时还不存在，留到第 6 步 SLAM 启动后检查；`/amcl_pose` 留到第 7 步 AMCL 启动后检查。

#### 第 5 步 · 安全门槛与遥控验证

- 先架空或围出安全区域，确认独立硬件急停、软件限速和驱动 watchdog 有效；
- 用 `teleop_twist_keyboard` 发 `/cmd_vel`，确认前进/后退/左转/右转方向正确；
- 确认速度尺度（命令 0.2 m/s 实际走多快），停发命令和关闭遥控进程后都能自动停车；
- 上述项目未通过时，不进入 SLAM 和自主导航。

#### 第 6 步 · 实机建图

- 先起 SLAM，再动车；
- 速度先慢后快：建议 0.1–0.2 m/s 起步（仿真建图路线用 0.15 m/s），确认不打滑、地图不糊再逐步提高；走闭合回路；
- 保存候选地图，跑 `map_check.py` 检查地图可读性；地图质量另做人工验收；
- 此时再检查 `/map` 的 transient local + reliable QoS；
- 记录建图起点/朝向。

#### 第 7 步 · 实机定位与导航

- 加载已验收的实机地图，起 AMCL/Nav2；
- 给初始位姿（固定起点或 2D Pose Estimate），确认 `/amcl_pose` 有初始输出且定位稳定；
- 此时检查 `/amcl_pose` 的 transient local + reliable QoS；
- 先发近点，再发远点；检查 `/amcl_pose`、`map→odom`、`/plan`、`/cmd_vel`；
- 定位尚未确认时，不用“发一个自主导航目标”代替 TF、激光和初始位姿排查。

#### 第 8 步 · 实机巡检

- 重新示教航点（不要直接复用仿真坐标），用 `map_check.py` 做空闲格初筛，再实车验证可达性、朝向和相机视野；
- 跑 `patrol_client`，按场景区分正常巡检与失败注入的事件记录；
- 接入真相机/云台、照片质量检查、后台上报；关键点失败时的告警、返航或人工接管策略按业务确认。

#### 第 9 步 · 长稳与运维验收

- 在急停、防撞、限速和降级策略已经通过前置测试后，再连续跑预先约定的 N 圈；
- 记录成功率、单圈耗时、失败点、人工接管、低电/断网/定位丢失事件；
- 保存日志和 bag，确认回充、告警、事件上传和地图/航点版本追溯链路可用。

### Q8.4 参数要改什么

| 参数 | 仿真值 | 实机怎么定 |
|---|---|---|
| `use_sim_time` | true | **false** |
| `robot_radius` / footprint | 0.22 | 实机实测尺寸，最好用 footprint 多边形 |
| `vx_max` / `wz_max` | 0.5 / 1.9 | 按实机安全和机械上限 |
| 加速度限制 | MPPI / velocity_smoother 默认 | 按电机和负载 |
| `inflation_radius` | 0.7 | 按通道宽度和定位误差 |
| AMCL `max_beams` / `laser_max_range` | 60 / 100 | 按实机雷达参数（这两个是 AMCL 参数，不是雷达硬件参数） |
| local costmap 尺寸/分辨率 | 3×3 / 0.05 | 按实机场地和算力；global costmap 跟随静态地图，无固定宽高 |
| 地图 | 仿真图 | **实机重建** |
| 初始位姿 | `(0,0,0)` | 固定充电桩或每次重定位 |
| `cmd_vel` 类型 | `Twist` | 按驱动要求；`Twist` 或 `TwistStamped` 必须显式转换或统一配置 |

### Q8.5 launch 怎么组织

仓库里现在有两个仿真 launch 入口，外加一个共用的巡检进程；实机需要自己补一个 bringup 入口（下表中的 `real_robot_bringup.launch.py` 只是示意名，仓库里还没有）：

```text
sim:     tb3_gazebo.launch.py          # 第 1 层：Gazebo + bridge + robot_state_publisher（+ 可选 RViz）；旧 12×10 建图流程用
sim:     tb3_nav2.launch.py            # 一键 = 第 1 层 + 第 2 层；Q10 用
nav:     tb3_navigation.launch.py      # 第 2 层：Nav2 + map + AMCL，不启动 Gazebo；仿真/实机共用
real:    real_robot_bringup.launch.py  # 实机驱动 + robot_state_publisher（示意名，待新建）
patrol:  patrol_client                 # 巡检状态机共用，实机业务 I/O 另接
```

关键：**不要让实机 launch 去启动 Gazebo，也不要把仿真参数写死在 nav launch 里。** 用 `params_file`、`map`、`use_sim_time`、`initial_pose_*` 参数区分。仿真里图省事可以用 `tb3_nav2.launch.py` 一键启动；实机没有 Gazebo，要拆成“实机 bringup + `tb3_navigation.launch.py`”两步。

### Q8.6 对接重点

下面是技术对接中最常出问题的检查点。**安全项不在这张清单里排先后：急停、防撞、watchdog、限速和断联停车是车辆移动的准入条件，必须在第 5 步验证通过之后才能动车。**

1. **TF 树**：frame 名字、父子关系、同一变换是否有多个权威发布者。
2. **时间**：`use_sim_time`、`/clock`、跨主机时钟同步、时间戳来源和固定延迟。
3. **`/cmd_vel` 类型**：`Twist` vs `TwistStamped`；转换或配置必须显式。
4. **里程计质量**：方向、尺度、漂移、协方差。
5. **雷达安装**：高度、角度、`frame_id`、扫描方向、盲区。
6. **footprint / kinematics**：轮距、半径、最大速度、转弯半径。
7. **地图与初始位姿**：实机地图必须重建，航点必须重标。
8. **QoS**：当前阶段的 `/scan`、`/odom`、`/cmd_vel`，以及后续 `/map`、`/amcl_pose`。
9. **网络 / DDS**：`ROS_DOMAIN_ID`、WiFi 漫游、多机发现；daemon 重启不能替代网络排障。

### Q8.7 分级上电（推荐顺序）

| 级别 | 做什么 | 通过标准 |
|---|---|---|
| L0 | 纯仿真 | 仿真全流程通过 |
| L1 | 实机架空（轮子悬空） | 急停/watchdog/限速有效；轮子和 `/odom` 方向正确 |
| L2 | 实机落地、遥控 | 直线/转向误差在项目预先填写的容差内；停车、急停有效 |
| L3 | 实机建图 | `map_check` 通过，且地图质量人工验收通过 |
| L4 | 实机定位/导航 | 近点/远点在约定超时和到点容差内成功，无碰撞、无非预期接管 |
| L5 | 实机巡检 | 全点位、失败注入和预先约定的 N 圈长稳达到目标成功率 |

不要跳级；每一级都留下日志/bag。N、成功率、超时和误差不能留到测试结束后临时解释。

### Q8.8 常见故障对照

| 现象 | 可能原因 | 先查 |
|---|---|---|
| 机器人不动 | `/cmd_vel` 类型不对、驱动没订阅、急停 | `ros2 topic info -v /cmd_vel`，再查急停和 watchdog |
| 位置乱跳 | SLAM 和 AMCL 同时发 `map→odom`，或同一 odom 变换重复发布 | `view_frames` + 变换实际来源；不要只看 `/tf` 发布者总数 |
| extrapolation into the future | `use_sim_time`、时钟基准或时间戳不一致 | 各节点 `use_sim_time`、传感器时间戳和主机同步状态 |
| TF 断链 | 雷达 `frame_id` 不在树里 | `tf2_echo base_link base_scan` |
| 地图加载失败 | pgm/yaml 不成对、路径错 | `ros2 param get /map_server yaml_filename` |
| `/amcl_pose` 完全没有初始输出 | AMCL 未 active、初始位姿未设置、QoS 或输入数据异常 | 先查生命周期、初始位姿、QoS、`/scan` 和 TF，不要先发导航目标 |
| `/amcl_pose` 有初始值但静止时不更新 | `update_min_d/a` 门控 | 定位正常且环境安全时，用低速遥控小幅移动验证 |
| 到点失败 | 朝向差太大、窄处转不过 | 看 goal checker 和局部代价地图 |
| CLI 看不到节点 | daemon 缓存了旧 RMW/domain | `ros2 daemon stop` 后再查；以 launch 日志和实际节点为准 |
| 网络断连 | WiFi、IP/路由、DDS 发现或多播失败 | 查网络接口、信号、IP/路由、`ROS_DOMAIN_ID`、RMW 和 `ros2 doctor`；daemon 重启只处理 CLI 缓存问题 |

### Q8.9 仿真在实机阶段还有什么用

- **回归测试**：实机采的 bag 可用于离线分析或仿真，但**不要把含有控制指令的 bag 直接放给实机**。实机 bag 通常没有 `/clock`，仿真 bag 才可能有；两者都可能包含 `/cmd_vel` 和 `/tf`。

离线回放之前要先定三件事：

1. **话题**：`ros2 bag play` 的 `--topics` 是白名单，只列需要的话题，不要把 `/cmd_vel` 列进去；也可以用 `--exclude-topics /cmd_vel` 明确排除。回放前先停掉在线底盘、Gazebo、Nav2/SLAM 等可能消费命令或发布同一变换的节点。
2. **时钟**：要离线重新运行 SLAM/AMCL 这类按时间处理数据的节点，回放必须加 `--clock`，并让这些离线节点使用仿真时间（例如离线 SLAM 的启动命令 `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true`，其中 `use_sim_time:=true` 就是这个作用）；不要再回放袋子里旧的 `/clock`。只做离线统计、画图这类直接读文件的分析时，不需要 `--clock`。
3. **TF**：袋子的 `/tf` 里可能已经录进了 `map→odom`——录制时 SLAM 或 AMCL 在运行就会录进去，按 Q9.3、Q10.6 的清单录出来的 bag 都属于这种。把这种 bag 回放给新启动的 SLAM/AMCL，会出现同一变换的两个发布者：本机实测 `map→odom` 从每秒 50 条变成 100 条，一半是录制的，一半是新节点发的。`--topics` 只能按话题筛选，删不掉 `/tf` 里的某一个变换，本文也不提供过滤步骤。所以想离线重跑建图，请用下面“另录一袋”的做法。

**离线重跑 SLAM 的可行做法**（本机在仿真里按同样步骤验证过，实机未验证）：

1. **另录一袋**：不开 SLAM/AMCL，只开遥控走一遍，录 `/scan /odom /tf /tf_static`。录制时没有建图/定位节点在跑，这袋的 `/tf` 里就没有 `map→odom`（实测 0 条/秒；按 Q9.3 清单录的 bag 回放时是 50 条/秒）。
2. **先起离线 SLAM**：命令用 `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true`。没有 `/clock` 时它不会开始处理数据，回放一开始才开始。
3. **从头回放**，不要加 `--start-offset` 从中途开始：

   ```bash
   ros2 bag play bags/REAL_BAG --clock \
     --topics /scan /odom /tf /tf_static
   ```

   `/tf_static` 在 bag 里只有开头的一条；跳过开头后离线 SLAM 找不到雷达外参，会把激光全部丢掉（本机实测：日志反复出现 `Message Filter dropping message`，20 秒内一帧都没有处理）。
4. **回放结束后存图**。先建目录：目录不存在时 `map_saver_cli` 会直接失败。

   ```bash
   mkdir -p bags/offline_map
   ros2 run nav2_map_server map_saver_cli -f bags/offline_map/factory
   ```

本机实测结果：约一分半的路线数据，离线 SLAM 建出 245×203 的地图并存盘成功。

- **参数预调**：先在仿真里试 footprint、速度、膨胀半径；
- **故障注入**：堵路、动态障碍、定位丢失；
- **CI**：每次改代码先跑仿真自测，再上实机。

但仿真不能替代实机：摩擦、打滑、传感器噪声、延迟、光照、动态障碍都不同，**最终参数以实机为准**。

### Q8.10 对接检查清单

- [ ] 实机 `/scan`、`/odom`、`/tf`、`/tf_static` 都有数据；`/imu`、`/joint_states` 按平台确认（非本项目主链路硬需求）；
- [ ] topic 名称/remap、类型、单位、轴向、frame 和频率满足当前节点要求；
- [ ] TF 树完整；同一个 `parent→child` 没有多个权威发布者；
- [ ] 所有实机节点 `use_sim_time=false`，时间戳基准一致，固定延迟已测量并按需补偿；
- [ ] `/cmd_vel` 类型和方向正确，停发命令/关闭遥控后 watchdog 能停车；
- [ ] 雷达 `frame_id` 在 TF 树里；
- [ ] 各阶段 QoS 兼容：驱动阶段查 `/scan`/`/odom`/`/cmd_vel`，SLAM 后查 `/map`，AMCL 后查 `/amcl_pose`；
- [ ] 实机地图已重建；`map_check.py` 和人工地图质量验收均通过；
- [ ] 航点已重新示教，并实车验证可达性、朝向和相机视野；
- [ ] 自主运行前，独立急停、防撞、限速和断联停车均已验证；
- [ ] 断网/低电/定位丢失有降级策略；
- [ ] 长稳圈数 N、成功率、单点超时、误差和人工接管上限已预先填写并验收；
- [ ] 离线回放前已确认：话题白名单不含 `/cmd_vel`、是否需要 `--clock`、`/tf` 里有没有冲突的 `map→odom`、回放是否从头开始。

### Q8.11 一句话总结

**仿真和实机对接的本质是“兼容且可验证的接口合同”：topic/type/frame/单位/QoS/时间对齐，算法与任务状态机复用，驱动和实机业务显式适配；流程按“准备 → 驱动 → 时间/TF/QoS → 安全门槛与遥控 → 建图 → 定位导航 → 巡检 → 长稳运维”分级推进，其中安全项是车辆移动前的准入条件。**

---

## Q9 本地仿真建图（关卡 09）具体方案

**一句话答案**：用独立的 `ros2_demo_mapping` 包，在 15 m × 10 m 的横向仿真厂房里建图。`ros2 launch ros2_demo_mapping mapping.launch.py` 一条命令拉起 Gazebo、机器人、`slam_toolbox` 和 RViz；出生点固定在 `(0,0,0)`，先起 SLAM 再动车，让 `map` 坐标系原点=出生点；方向键遥控或自动路线走一圈后，先存候选地图，自动检查和人工验收都通过，再备份并替换正式地图。

三条约定：

1. **出生点就是地图原点**：机器人从 `(0,0,0)`、朝 +x 出生，并且先起 SLAM 再动车。这样 `map` 坐标系的原点就是出生点，后续航点不用做平移。
2. **先候选、再验收、最后转正**：地图先存到 `maps/candidates/<时间戳>/`，自动检查和人工验收都通过后才覆盖正式文件；不通过就保留候选和 bag 排障。
3. **`.pgm` 和 `.yaml` 必须成对**：同目录、同主文件名；候选地图要直接用最终文件名保存，不能先存成别的名字再改名。

> **本节怎么读**
>
> - **Q9.1**：这个包是什么，目标、产物和前置条件。
> - **Q9.2**：包结构和文件清单。
> - **Q9.3**：一键建图的完整流程（主操作步骤）。
> - **Q9.4**：15×10 厂房里放了什么，怎么加杂物。
> - **Q9.5**：方向键遥控 `teleop_arrow`。
> - **Q9.6**：本机技术栈与公司 Humble 环境的差异。
>
> 逐条操作细节和排障见 `docs/mapping_60x30_runbook.md`；实机对接的通用说明见 Q8。

### Q9.1 建图专用包 `ros2_demo_mapping`

**一句话答案**：`ros2_demo_mapping` 把 15×10 厂房、SLAM 参数、RViz 视图和方向键遥控收在一个 `ament_python` 包里；`ros2 launch ros2_demo_mapping mapping.launch.py` 一条命令就能开始建图。它不依赖 `ros2_demo_bringup` 和 `ros2_demo_navigation`，地图存到本包的 `maps/`，文件名是 `factory_60x30`。

**为什么要单独建包**：把建图要用的世界、SLAM 参数、RViz 视图、遥控节点和地图目录收在一个包里。换厂房或单独验证建图时，不用改 bringup 和 navigation 两个包，也不会把关卡 10、11 的流程绑在一起。

| 项 | 内容 |
|---|---|
| 目标 | 不依赖 `ros2_demo_bringup` 和 `ros2_demo_navigation`，用一条命令启动仿真和 SLAM，在 15×10 横向厂房里建图 |
| 产物 | `src/ros2_demo_mapping/maps/candidates/<时间戳>/factory_60x30.pgm` + `.yaml`；人工验收后转正为 `maps/factory_60x30.*` |
| 前置 | 已 `colcon build`；世界 xacro 可展开；无残留 Gazebo/SLAM/Nav2（AMCL）；`ROS_DOMAIN_ID` 统一；`python3 -m pytest src/ros2_demo_mapping/test -q` 输出 `40 passed` |
| 关键约定 | 出生点 `(0,0,0)`、朝 +x 不变；看到 SLAM 的 `Registering sensor` 之后再动车；正式地图只在人工验收后替换 |
| 逐条操作步骤 | `docs/mapping_60x30_runbook.md` |
| 设计说明、厂房坐标表 | `docs/mapping_60x30_plan.md` |

> 各终端的输出只显示在屏幕上，不会自动存成文件。想保存整段输出，可以在命令后面加 `2>&1 | tee 文件名`。

**这个包的四个特点**：

- RViz 是 launch 里的一个普通节点，关掉 RViz 窗口不会连 Gazebo、SLAM 一起停；视图里没有 Navigation 2 面板，没有 Startup 按钮可误点。
- SLAM 随仿真一起启动，不需要在另一个终端里单独起 `slam_toolbox`。
- SLAM 读的是本包自己的参数副本，不改系统前缀下的文件。
- 地图存到本包的 `maps/` 下，文件名是 `factory_60x30`。

> **验证边界（2026-12-10，无界面模式）**：构建 0 错误；`pytest` 40 passed；一键启动约 6 秒就绪；方向键遥控在仿真里把车开动；存图和校验的命令链可用。**两条自动路线各只跑过开头几段，完整的建图流程、RViz 和 Gazebo 界面都没有验证过。**

### Q9.2 包结构与文件清单

“专门的建图包”由三类东西组成：

| 类别 | 内容 |
|---|---|
| 自己写的节点 | 只有 `teleop_arrow`（方向键遥控） |
| 复用的上游节点 | `slam_toolbox`、`gz sim`、`parameter_bridge`、`create`、`robot_state_publisher`、`rviz2` |
| 把它们按顺序拉起来的 launch | `sim.launch.py`、`slam.launch.py`、`mapping.launch.py` |

SLAM 算法没有自己写，仍然用 `slam_toolbox`。“专用”指的是建图要用的节点、参数、世界、地图都收在一个包里。

新建的包 `src/ros2_demo_mapping/`（`ament_python`）：

| 路径 | 干什么 |
|---|---|
| `package.xml`、`setup.py`、`setup.cfg`、`resource/ros2_demo_mapping` | 包声明、依赖、安装规则；节点入口 `teleop_arrow` 注册在 `setup.py` |
| `ros2_demo_mapping/arrow_keys.py` | 纯逻辑：终端字节流 → 按键动作 → 速度指令 |
| `ros2_demo_mapping/teleop_arrow.py` | 节点本体：读终端、调 `arrow_keys`、发布 `cmd_vel` |
| `launch/sim.launch.py` | 第 1 层：Gazebo + TB3 + 桥接 + `robot_state_publisher` |
| `launch/slam.launch.py` | 第 2 层：`slam_toolbox`，读本包的参数文件 |
| `launch/mapping.launch.py` | 一键 = 第 1 层 + 第 2 层 + RViz |
| `config/slam_params.yaml` | `slam_toolbox` 参数，值与上游默认一致，加了中文注释 |
| `config/teleop.yaml` | 遥控速度、松键停车时间、发布频率 |
| `config/route_factory_60x30.yaml` | 自动建图路线①：外圈主回环，约 33 m |
| `config/route_factory_60x30_racks.yaml` | 自动建图路线②：中部设备岛和内圈补盲，约 30 m |
| `rviz/mapping.rviz` | 建图视图：Grid、RobotModel、TF、LaserScan、Map |
| `worlds/factory_60x30.sdf.xacro` | 世界入口：插件、灯光、地面，再 include 下面三个 |
| `worlds/factory_macros.xacro` | 形状：墙、门、立柱、货架、设备、桌椅、垃圾桶、杂物 |
| `worlds/factory_layout.xacro` | 坐标：厂房里每样东西放在哪 |
| `worlds/factory_clutter.xacro` | 主通道上的杂物 |
| `maps/` | 建图产物：`candidates/<时间戳>/`、`backup/<时间戳>/`、正式地图 |
| `test/test_arrow_keys.py`、`test/test_world.py` | 自测，共 40 个用例 |

世界拆成四个文件，是为了守住单文件 500 行的限制；形状和坐标分开，改位置时不用碰形状。

运行时的进程：

| 进程 | 来自 | 谁启动 |
|---|---|---|
| `gz sim` server（GUI 可选） | Gazebo Harmonic | `sim.launch.py` |
| `parameter_bridge`、`create` | ros_gz | 上游 `spawn_tb3.launch.py` |
| `robot_state_publisher` | 上游 | `sim.launch.py` |
| `slam_toolbox` | 上游 | `slam.launch.py` |
| `rviz2` | 上游 | `mapping.launch.py` |
| `teleop_arrow` | 本包 | 在单独的终端里 `ros2 run` |
| `ros2 bag record`、`map_saver_cli` | 上游命令行 | 手动 |

新包的 launch 和节点不依赖现有的三个 ROS 包。流程里的自动路线和检查脚本复用了 `tools/` 下四个通用脚本：`drive_factory_loop.py`、`scan_health.py`、`health_snapshot.sh`、`map_check.py`。

### Q9.3 一键建图完整流程

终端布局：SLAM 已经在 `mapping.launch.py` 里，不需要单独的 SLAM 终端。

| 终端 | 跑什么 |
|---|---|
| T1 | `mapping.launch.py`：Gazebo + 机器人 + SLAM + RViz |
| T2 | 健康检查、存图、校验、转正 |
| T3 | `ros2 bag record` |
| T4 | 方向键遥控，或自动路线 |

每个终端先执行下面这四行；新开终端要重新执行。

```bash
export ROS_DOMAIN_ID=73
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
```

`GZ_PARTITION` 只要在 T1 设置（步骤 1 的 `ros2demo_mapping_60x30`）；其它终端只跑 ROS 节点/工具，不需要。

T4 必须是真终端窗口——遥控节点要从键盘读输入，放进 launch、管道或后台都不行。

完整命令和每一步的期望输出见 `docs/mapping_60x30_runbook.md`；下面是骨架和关键判断点。

建图按**两步**走：**第一步先跑自动路线，第二步由你手动补全**；两步都做完再存图。

| 步 | 终端 | 做什么 | 要点 |
|---|---|---|---|
| 0 | 任意 | 构建与自测 | `colcon build --symlink-install --packages-select ros2_demo_mapping`；`pytest` 输出 `41 passed` |
| 1 | T1 | 一键启动 | `export GZ_PARTITION=ros2demo_mapping_60x30`；`ros2 launch ros2_demo_mapping mapping.launch.py`；等 `Registering sensor` |
| 2 | T2 | 健康检查 | 见下面的步骤 2；包括 `/map` 元数据和 `tf2_echo map odom` |
| 3 | T3 | 开录 bag | `ros2 bag record -o bags/09_factory60x30_mapping_$(date +%Y%m%d_%H%M%S) /clock /scan /odom /tf /tf_static /map /cmd_vel` |
| 4 | T4 | **第一步：自动建图** | 先跑路线①；路线②可选，见下面的步骤 4 |
| 5 | T4 | **第二步：手动补全** | 方向键遥控，补自动路线没覆盖的灰色区域 |
| 6 | T2 | 存候选并校验 | `map_saver_cli -f "$STAGE/factory_60x30"`；`python3 tools/map_check.py "$STAGE/factory_60x30.yaml"` |
| 7 | T2 | 人工验收后转正 | 用 `docs/mapping_60x30_runbook.md` 步骤 6 的片段（文件名已是 `factory_60x30`） |
| 8 | T2 | 收尾 | 停录、停 T1、检查残留进程，见下面的步骤 8 |

步骤 0（任意终端）：

```bash
colcon build --symlink-install --packages-select ros2_demo_mapping
source install/setup.zsh
python3 -m pytest src/ros2_demo_mapping/test -q     # 期望 41 passed
ros2 launch ros2_demo_mapping mapping.launch.py --show-args
```

步骤 1（T1）：

```bash
export GZ_PARTITION=ros2demo_mapping_60x30
ros2 launch ros2_demo_mapping mapping.launch.py
```

等到日志里出现 `Entity creation successful`、`Slamtoolbox node is activating.`、`Registering sensor: [Custom Described Lidar]` 再继续；实测约 6 秒。默认 `headless:=true` 只关 Gazebo GUI；想同时看 Gazebo 界面，启动时加 `headless:=false`。

刚开始 RViz 的 Map 全是灰色是正常的：**灰色=未知，不是空闲**。红色 LaserScan 点是雷达实时看到的障碍物（20 m 量程），按它避障；想直接看整个厂房，可以在启动时加 `headless:=false` 打开 Gazebo 界面。

步骤 2（T2）：

```bash
python3 tools/scan_health.py
bash tools/health_snapshot.sh /scan /odom /tf /clock /map
ros2 lifecycle get /slam_toolbox
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map odom            # 看到 Translation 后按 Ctrl-C
```

期望（机器人停在出生点；新厂房的具体数值以本次输出为准）：

| 检查 | 期望 |
|---|---|
| `python3 tools/scan_health.py` | `frame_id = base_scan`、`points = 360`、`valid` 以本次实测为准（验收要求 >300）、最近障碍距离以输出为准 |
| `/scan`、`/odom`、`/tf`、`/clock` | 频率以 `health_snapshot.sh` 输出为准；`/scan` 应约 5 Hz |
| `ros2 lifecycle get /slam_toolbox` | `active [3]` |
| `/map` 的 `info` | `resolution: 0.05`，`width` 和 `height` 大于 1 |

新厂房的 `valid` 和最近障碍距离以 `scan_health.py` 输出为准；出生点附近有墙、生产设备和垃圾桶，数值会和旧的 60×30 厂房不同。

步骤 3（T3）：

```bash
mkdir -p bags
BAG=bags/09_factory60x30_mapping_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" /clock /scan /odom /tf /tf_static /map /cmd_vel
```

步骤 4（T4）· 第一步：自动建图

先跑路线①（外圈主回环）：

```bash
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30.yaml
```

跑完如果想再让自动程序补一圈中部设备岛，再跑路线②：

```bash
python3 tools/drive_factory_loop.py --route src/ros2_demo_mapping/config/route_factory_60x30_racks.yaml
```

| | 路线① | 路线② |
|---|---|---|
| 走法 | 沿主通道 y=0 向东 → 东通道 x=11.5 向北 → 北通道 y=5 向西 → 西通道 x=0 向南 | 主通道 → 中部设备岛之间 → 北通道 → 回主通道 |
| 长度 | 约 33 m | 约 30 m |
| 用时 | 约 2.3 分钟（按 0.25 m/s 推算） | 约 2.2 分钟（同左） |
| 起点、终点 | 出生点 `(0, 0)` | 出生点 `(0, 0)` |

成功的标志是终端打印 `建图路线完成，已停车`。跑完**不要停 T1 和 T3**，直接进入第二步。只跑自动路线时，主通道两侧、办公桌椅之间、设备背面仍是灰色未知区。

步骤 5（T4）· 第二步：手动补全

自动路线脚本退出后，T4 空出来。启动方向键遥控：

```bash
ros2 run ros2_demo_mapping teleop_arrow --ros-args \
  --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
```

开去自动路线没覆盖的灰色区域：

- 主通道两侧、两台中部设备岛之间；
- 办公桌椅后面和北墙附近；
- 南侧设备背面。

RViz 里的红色 LaserScan 点是雷达实时看到的障碍物（20 m 量程），按它避障；地图每 5 秒才更新一次，车停稳后等 5–10 秒再判断补没补上。走完按空格停车，再 `Ctrl-C` 退出遥控。

两步都走完、车停稳并等 5–10 秒后，在 T2 存图。

步骤 6（T2）：

```bash
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_DIR=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps
STAGE=$MAP_DIR/candidates/$STAMP
mkdir -p "$STAGE"

ros2 run nav2_map_server map_saver_cli -f "$STAGE/factory_60x30"
ls -lh "$STAGE"
cat "$STAGE/factory_60x30.yaml"; echo

python3 tools/map_check.py "$STAGE/factory_60x30.yaml"
echo $?
```

期望：候选目录下成对出现 `factory_60x30.pgm` 和 `factory_60x30.yaml`；YAML 里 `image: factory_60x30.pgm`、`resolution: 0.050`；`echo $?` 输出 0。本包没有配套的巡检航点文件，命令不传 `--waypoints`。

> **候选地图必须用最终文件名 `factory_60x30` 保存，不能存成别的名字再改名。** `map_saver_cli` 会把保存时的文件名写进 YAML 的 `image:` 字段；先存成别的名字再 `mv` 改名，YAML 仍指向旧文件名，`map_server` 会加载失败。`map_check.py` 是按 YAML 文件名去找 `.pgm` 的，这种错误它查不出来。

步骤 7（T2）：先按 runbook 做人工验收，再执行 `docs/mapping_60x30_runbook.md` 步骤 6 的转正片段。该片段已经把文件名写成 `factory_60x30`、`MAP_DIR` 指向本包的 `maps/`，直接照抄即可。

步骤 8（T2）：在 T3 按 `Ctrl-C` 停录，并在同一个终端用 `ros2 bag info "$BAG"` 确认 `/map`、`/cmd_vel`、`/tf` 的 `Count` 都大于 0；在 T1 按 `Ctrl-C` 停 Gazebo、SLAM 和 RViz。然后在 T2 检查残留进程：

```bash
ps aux | grep -E 'gz sim|slam_toolbox|rviz2|parameter_bridge|robot_state_publisher|ros2 launch|ros2 bag|teleop_arrow|drive_factory_loop|tf2_echo|ros2 topic' | grep -v grep
```

没有输出才算收尾完成。仍有本次启动的进程时，先 `kill -INT <PID>`，不退再 `kill -TERM <PID>`，用 `ps -p <PID>` 确认。

### Q9.4 15×10 厂房里放了什么，杂物怎么加

**一句话答案**：内部范围 x ∈ [-2, 13]（15 m）、y ∈ [-2, 8]（10 m），共 30 个模型；主通道 y ∈ [-1, 1] 上有 3 件杂物。整个厂房是开放式大厅，没有内隔墙和封闭房间，所有自由区域从出生点都能到达。要加杂物，在 `worlds/factory_clutter.xacro` 里加一行，再跑一遍 `pytest`。

**详解**

1. **约定和通道**

| 项 | 值 |
|---|---|
| 内部净范围 | x ∈ [-2, 13]（15 m），y ∈ [-2, 8]（10 m） |
| 外墙 | 厚 0.2 m，高 3.0 m |
| 主通道 | y ∈ [-1, 1]，宽 2 m，沿 x 贯穿整个厂房 |
| 自动路线 | 主线 y=0、东线 x=11.5、北线 y=5、西线 x=0；绕外圈一圈 |
| 出生点 | `(0, 0, 0)`，朝 +x |

雷达装在约 0.16 m 高，比它矮的东西在地图上不存在；所以厂房里所有障碍物高度都不低于 0.3 m。

2. **布局**

这是开放式大厅，没有内隔墙，也没有需要开门的房间：

| 区域 | 范围 | 内容 |
|---|---|---|
| 主通道 | y ∈ [-1, 1] | 贯穿东西，自动路线的南段走这里 |
| 北侧办公区 | 沿北墙，x 3.5–12.5，y 5.6–7.0 | 3 张办公桌、3 把椅子、2 个垃圾桶 |
| 南侧生产区 | 沿南墙，y -1.8 – -1.0 | 3 台生产设备、1 个垃圾桶 |
| 中部设备岛 | x 3.25–4.75 和 7.25–8.75，y 2.5–3.5 | 2 台生产设备，作为两个独立障碍岛 |
| 东侧 | x 12.2–12.8，y 2.7–3.3 | 1 个垃圾桶 |

所有障碍物之间、障碍物与墙之间都留出至少 0.6 m 的通行缝；最窄的是办公桌与办公桌之间（约 1.1 m）和中部设备岛两侧（约 1.5 m）。**没有围起来的自由区域，也没有机器人进不去的灰色死角和窄缝**——这一点由 `test/test_world.py` 的 `test_free_space_is_connected` 用 0.1 m 网格做连通性检查：从出生点做洪水填充，所有可通行格子必须连成一片。

3. **模型数量**（30 个模型）

| 类别 | 数量 |
|---|---|
| 外墙段 | 7 |
| 带门板的外门 | 3 |
| 办公桌 / 椅子 | 3 / 3 |
| 垃圾桶 | 4 |
| 生产设备 | 5 |
| 主通道杂物 | 3 |
| 地面标线 / 地面 | 1 / 1 |

4. **主通道杂物**

| 名称 | 中心 (x, y) | 朝向 | 尺寸 |
|---|---|---|---|
| `clutter_carton_1` | (2.0, 0.8) | 0.3 rad | 0.6 × 0.4 × 0.5 |
| `clutter_cone_1` | (5.0, -0.75) | — | 半径 0.14，高 0.5 |
| `clutter_drum_1` | (8.5, 0.85) | — | 半径 0.25，高 0.8 |

三条约束：

- 每件杂物都在主通道 y ∈ [-1, 1] 范围内。
- 离自动路线的中心线 y = 0 至少 0.6 m；现在最近的是 0.6 m。
- 不压到任何固定物体。

这三条由 `test/test_world.py` 检查。加一件杂物的方法：

```bash
# 1. 在 worlds/factory_clutter.xacro 里加一行，名字以 clutter_ 开头，例如：
#    <xacro:box_model name="clutter_carton_2" x="3.5" y="0.8" sx="0.6" sy="0.4" sz="0.5" yaw="0.4" color="${C_CARTON}"/>
# 2. 重新跑自测（会同时检查路线走廊和自由空间连通性）
python3 -m pytest src/ros2_demo_mapping/test/test_world.py -q
# 3. 重新构建，让新世界进入 install/
colcon build --symlink-install --packages-select ros2_demo_mapping
```

自测不通过时会报出是哪件杂物、离哪条路线多近，或者哪些自由格从出生点不可达。

> **文件名说明**：世界、路线和地图文件名都沿用 `factory_60x30`，是历史名称；实际尺寸是 15 m × 10 m。改尺寸时不要按文件名理解。

### Q9.5 遥控：`teleop_arrow`（方向键）

**一句话答案**：`teleop_twist_keyboard` 换不了方向键；用建图包里的 `teleop_arrow`。一行命令启动，↑↓ 前后、←→ 原地转向，按住才走，松开后约 0.6 s 停车。

**详解**

1. **原工具为什么不行**。`teleop_twist_keyboard` 的源码用 `sys.stdin.read(1)` 一次读一个字节，键位表写死在脚本里，没有配置项。方向键在终端里是三个字节的序列（`ESC [ A` 或 `ESC O A`），三个字节都被当成“其它键”，而它对“其它键”的处理就是停车。

2. **启动命令**（在真的终端窗口里，不要放进 launch 或管道）：

```bash
ros2 run ros2_demo_mapping teleop_arrow --ros-args \
  --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
```

3. **按键**

| 按键 | 动作 |
|---|---|
| ↑ | 前进 |
| ↓ | 后退 |
| ← | 原地左转 |
| → | 原地右转 |
| 空格，或其它任何键 | 立即停 |
| Ctrl-C | 先发零速度、恢复终端，再退出 |

4. **按住才走是怎么做到的**。按住一个键时，终端在首次重复延迟之后会连续送来重复的方向键。节点每收到一次就把计时重新开始；超过 `key_timeout`（默认 0.6 s）没有新按键就发零速度。0.6 s 大于 macOS 默认的首次重复延迟（约 0.4 s），所以按住时不会中途停顿。

5. **参数**（`config/teleop.yaml`，节点里声明的默认值相同）

| 参数 | 默认 | 含义 |
|---|---|---|
| `linear_speed` | 0.25 | 前进、后退速度 m/s |
| `angular_speed` | 0.8 | 原地转向角速度 rad/s |
| `key_timeout` | 0.6 | 松键后多久停车，秒 |
| `publish_rate` | 10.0 | `cmd_vel` 发布频率 Hz |

6. **实测结果**（2026-12-10，旧参数 0.15 m/s、0.5 rad/s 下测得；改成 0.25/0.8 后未重新实测）

| 场景 | 结果 |
|---|---|
| 单元测试 | 29 个用例通过 |
| 伪终端里注入按键 | 按住 ↑ 发 0.15 m/s，按住 → 发 -0.5 rad/s，按住 ↓ 发 -0.15 m/s；松开后 0.6 s 内归零；Ctrl-C 后退出码 0，最后一条是零速度 |
| 放进仿真 | 按住 ↑ 约 1.7 s，车走 0.345 m（按速度和时间推算应为 0.34 m）；按住 ← 约 1.4 s，车转 0.95–1.0 rad；松键后车停住 |
| 标准输入不是终端 | 拒绝启动，退出码 2，并提示原因 |

7. **没有验证的部分**。按键注入是用伪终端做的，真终端里的手感（窗口焦点、系统按键重复设置）需要你自己试。如果在真终端里按住方向键车走走停停，多半是系统的“重复前延迟”调得比 0.6 s 长：把 `key_timeout` 调大，或在系统设置里缩短延迟。

> 本机另有一个现成的 `key_teleop` 也能用方向键。它默认话题是 `key_vel`、默认发 `TwistStamped`，和 TB3 桥接对不上，命令必须写全：
> `ros2 run key_teleop key_teleop --ros-args -p twist_stamped_enabled:=false -p forward_rate:=0.25 -p backward_rate:=0.25 -p rotation_rate:=0.8 -r key_vel:=/cmd_vel`

### Q9.6 本机技术栈，以及公司 Humble 环境带来的差异

**一句话答案**：本机是 ROS 2 Jazzy（Homebrew 预编译包）+ Gazebo Harmonic + Nav2 1.3.14 + slam_toolbox 2.8.5。公司要求 Humble 的影响分三层：学习基本不受影响；`nav2_params.yaml`、行为树和 Nav2 的 C++ 插件不能跨版本照搬；最终联调必须在 Humble 上重跑。现在可以继续用 Jazzy，进入自建机器人和 C++ 插件阶段之前把 Humble 环境准备好。

**详解**

1. **本机技术栈**（2026-12-10 实测）

| 层 | 版本 |
|---|---|
| 系统 | macOS 26.5.2，Apple M1 Pro，Python 3.11.9 |
| ROS 2 | Jazzy，Homebrew tap `idesign0/ros2`，`ros2-jazzy 26.11.23.13` |
| 中间件 | `rmw_cyclonedds_cpp 2.2.4` |
| 仿真 | Gazebo Harmonic，ros_gz 1.0.25，`nav2_minimal_tb3_sim 1.0.3` |
| 建图 | slam_toolbox 2.8.5 |
| 导航 | Nav2 1.3.14，BehaviorTree.CPP 4.11.1 |
| 工具 | rviz2 14.1.24，rosbag2 0.26.11，xacro 2.1.1，cmake 4.5.1 |

2. **两个版本的基本差别**（REP 2000）

| | Humble | Jazzy |
|---|---|---|
| 支持期 | 2022-05 至 2027-05 | 2024-05 至 2029-05 |
| 对应 Ubuntu | 22.04 | 24.04 |
| 配套 Gazebo | Fortress（或 Gazebo Classic 11） | Harmonic |
| Nav2 | 1.1.x，BehaviorTree.CPP 3.8 | 1.3.x，BehaviorTree.CPP 4.5 以上 |

3. **对你的三层影响**

| 层面 | 影响 |
|---|---|
| 学习（关卡 01–11） | 基本没有。节点、话题、launch、TF、slam_toolbox、地图格式两边一样 |
| 把成果搬到 Humble | 直接能搬：rclpy 节点、launch、地图文件。要在 Humble 上重新生成：`nav2_params.yaml`、行为树 XML。要按 Humble 重写：Nav2 的 C++ 插件（关卡 12） |
| 联调 | 最后必须在 Humble 上把整个流程重跑一遍 |

4. **Nav2 具体的不兼容点**（来自官方迁移指南）

- BehaviorTree.CPP 从 3.8 升到 4.5，行为树 XML 要改。
- `progress_checker_plugin` 改名为 `progress_checker_plugins`。
- Collision Monitor 的 `max_points` 改名为 `min_points`，多边形参数 `points` 改成字符串。
- 新增参数 `enable_stamped_cmd_vel`。
- 插件名统一成 `::` 写法。
- 规划器的 `createPlan` 多了一个参数，控制器新增了优雅取消接口。

本机 `turtlebot3_teleop` 的源码就是按 `ROS_DISTRO == 'humble'` 分支发 `Twist`，否则发 `TwistStamped`。所以本机（Jazzy）用它遥控 TB3 会车不动；Humble 上不会有这个问题。

5. **建议**

- 现在继续用 Jazzy，新写的代码按 Humble 也支持的写法写：只用两个版本都有的 rclpy、launch 接口；命令行用 `-r` 做话题重映射，不用 Jazzy 才有的 `--remap`。`ros2_demo_mapping` 就是按这个要求写的。
- 进入阶段 4（自建机器人、关卡 12 的 C++ 插件）或接实机之前，准备好 Humble 环境。三个选项：公司的 Ubuntu 机器；同一个 Homebrew tap 的 `ros2-humble`（2026-12-10 确认存在，版本 26.11.28.3，本机未安装）；Docker 镜像 `osrf/ros:humble`（本机 Docker 已装）。
- 安装 Humble 或改 `~/.zshrc` 之前先想清楚：`~/.zshrc` 现在无条件 source Jazzy，两版并存要先改成按需 source，Humble 用单独的工作空间构建目录。

6. **还需要向公司确认的**

- 机器人和驱动支持哪些 ROS 2 版本。
- 仿真用 Gazebo Classic 还是新的 Gazebo。
- 开发机是不是 Ubuntu 22.04。

> 本机没有 Humble，上面关于 Humble 的内容来自 REP 2000 和 Nav2 官方迁移指南，没有在本机实测。`ros2_demo_mapping` 在 Humble 上还要重新确认三件事：`nav2_minimal_tb3_sim` 的桥接配置是否相同；`slam_toolbox` 的参数键名是否有差异；Gazebo 版本不同时世界里的系统插件名是否一致。

---

## Q10 本地仿真巡检（关卡 11）具体方案

**一句话答案**：加载地图，起 Nav2/AMCL，正常巡检与失败注入分别开事件监听、分别运行客户端、分别录包和验收；每个客户端看到完成日志后都要在 T3 按 `Ctrl-C` 退出。正常巡检要求 7 个航点到达并产生 7 条 `photo:<name>`；失败注入要求坏点重试一次后跳过、其余 7 个有效点继续完成且没有 `photo:unreachable`。实机对接时重建地图、重标航点，并接入相机/云台、后台和定位。

> 标注约定：以本地仿真为主；关键步骤后的 **【实机对接点】** 说明实机要改什么。

### Q10.1 目标、产物、前置条件

| 项 | 内容 |
|---|---|
| 目标 | 正常巡检 7 个航点全部到达并产生 7 条事件；失败注入按预期重试/跳过，后续有效点继续；两个场景不混合计数 |
| 产物 | 正常、失败两个场景的巡检输出和事件输出（终端里显示，不自动存文件，留档方法见 Q9.1）；可选的带时间戳 `bags/11_factory_patrol_success_*`、`bags/11_factory_patrol_failure_*`；`pytest 15 passed` |
| 前置 | Q9 建图专用包的 15×10 正式地图 `factory_60x30` 已通过自动检查和人工质量验收；关卡 10 的单点导航已经跑通（见 `docs/level10_plan.md`；本文不重复验证，Q10.5 只做启动健康检查）；建图用的 Gazebo/SLAM/RViz/遥控进程已退出；`ROS_DOMAIN_ID` 统一 |
| 就绪判据 | Q10.5 的节点/action/地图/定位检查通过；客户端自己最多等待 action server 30 秒，固定等待 10 秒不是就绪保证 |

> **地图来源**：Q10 现在用 Q9 建图专用包的 15×10 地图 `src/ros2_demo_mapping/maps/factory_60x30.yaml`，世界用 `src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro`。旧的 `factory_12x10` 地图/世界保留在仓库里，但不再是 Q10 的主流程；启动时不要再让它默认加载 12×10。

### Q10.2 终端布局

| 终端 | 作用 | 必须 |
|---|---|---|
| T1 | 一键启动 Gazebo + Nav2 | 是 |
| T2 | 当前场景的 `/patrol/event` 监听；正常与失败场景之间重启 | 是 |
| T3 | 运行 `patrol_client` / `patrol_through_poses`；每轮完成后退出 | 是 |
| T4 | 当前场景的 bag 录制；正常与失败场景使用不同输出目录 | 建议 |

> **每个终端先执行（T1–T4 相同）**
>
> ```bash
> export ROS_DOMAIN_ID=73
> cd ~/Desktop/ros2-demo
> source /opt/homebrew/opt/ros2-jazzy/setup.zsh
> source install/setup.zsh
> ```
>
> 下面各步骤默认这个终端已经执行过这一段；新开终端要重新执行。
>
> `GZ_PARTITION=ros2demo_factory_patrol` 只对 T1（启动 Gazebo）必须设置；T2–T4 只要 `ROS_DOMAIN_ID`、source 和 `cd` 一致。
>
> 特别是 T3 运行 `ros2 run ros2_demo_patrol ...` 时，不 source `install/setup.zsh` 会报 package 找不到。
>
> 两个客户端完成后都保持在 `rclpy.spin()`，**看到“完成”不等于进程已经退出**。每一轮都必须在 T3 按 `Ctrl-C`，确认 shell 提示符恢复后再运行下一条命令。

### Q10.3 步骤 0 · 前置检查

在任意一个终端里执行（比如还没开始监听的 T2）：

```bash
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh

ls -l src/ros2_demo_mapping/maps/factory_60x30.*
ps aux | grep -E 'gz sim|slam_toolbox|rviz2|nav2_|amcl|ros_gz|robot_state_publisher|ros2 launch|ros2 bag|patrol_client|patrol_through_poses|tf2_echo|ros2 topic|teleop_twist_keyboard|drive_factory_loop' | grep -v grep
```

如果 `factory_60x30.*` 还在 `candidates/<时间戳>/`，可以先直接用候选路径跑 Q10（`map:=.../candidates/<时间戳>/factory_60x30.yaml`）；验收通过后再按 Q9 转正到 `maps/` 顶层。连候选都没有，就先回到 Q9，按“自动一圈 + 手动补全”两步建图。正式地图成对存在后，确认 `factory_60x30` 已完成正式文件复核，没有 Gazebo/SLAM/Nav2（AMCL）和旧巡检客户端残留。`src/ros2_demo_mapping/maps/` 下的 `candidates/`、`backup/` 是建图留下的候选和备份，导航只使用顶层那对 `factory_60x30.*`。进程检查有输出时，对列出的 PID 先执行 `kill -INT <PID>`，仍不退出再用 `kill -TERM <PID>`，然后用 `ps -p <PID>` 确认。Nav2 的 action 在启动后再检查（见 Q10.5）。

> **【实机对接点】** 实机地图必须是实机重建并通过验收的版本；还要确认初始位姿来源（固定充电桩或重定位），并先通过 Q8 的安全门槛。

### Q10.4 步骤 1 · 一键启动 Gazebo + Nav2

```bash
export ROS_DOMAIN_ID=73
export GZ_PARTITION=ros2demo_factory_patrol
cd ~/Desktop/ros2-demo
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
  headless:=true use_rviz:=false \
  world:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro \
  map:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps/factory_60x30.yaml
```

如果地图还没转正，把 `map:=` 换成候选 YAML 的绝对路径，例如 `.../maps/candidates/20261210_203344/factory_60x30.yaml`。

`Managed nodes are active` 会出现两次（localization 和 navigation 各一次），不要只看到第一次就开跑。以 Q10.5 的 12 个节点、两个 action、地图和初始定位检查为准。

`patrol_client` 和 `patrol_through_poses` 都会调用 `wait_for_server()`，默认最多等待 30 秒；因此“启动后固定等 10 秒”不是 action 就绪保证，也不是必须依赖的同步手段。如果希望多给 AMCL 一点稳定时间，可以在健康检查通过后额外等待，但最终仍以实际状态为准。

想在仿真里把两层分开排查时：一个终端跑 `tb3_gazebo.launch.py headless:=true use_rviz:=false world:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/worlds/factory_60x30.sdf.xacro`，另一个跑 `tb3_navigation.launch.py map:=$HOME/Desktop/ros2-demo/src/ros2_demo_mapping/maps/factory_60x30.yaml`，后面的步骤不变。本文的主流程和实测都走一键入口，这条分支没有逐步验证。

> **【实机对接点】** 把 `tb3_nav2.launch.py` 拆成“实机 bringup + `tb3_navigation.launch.py`”；`use_sim_time=false`；实机先给初始位姿（固定起点或 RViz 2D Pose Estimate），等生命周期、action 和定位都就绪再发巡检。

### Q10.5 步骤 2 · 健康检查

在尚未被监听器或客户端占用的终端执行（比如 T2）：

```bash
ros2 action list -t | grep navigate
for n in /map_server /amcl \
         /controller_server /smoother_server /planner_server /route_server \
         /behavior_server /bt_navigator /waypoint_follower \
         /velocity_smoother /collision_monitor /docking_server; do
  printf '%-24s ' "$n"; ros2 lifecycle get "$n"
done

ros2 param get /map_server yaml_filename
ros2 topic echo /map --once --field info \
  --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /amcl_pose --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 topic info /cmd_vel -v
ros2 run tf2_ros tf2_echo map odom
```

期望：

- `/navigate_to_pose` 和 `/navigate_through_poses` 都存在；
- 12 个节点全部 `active [3]`；
- `yaml_filename` 指向 `src/ros2_demo_mapping/maps/factory_60x30.yaml`；
- `/map` 元数据的 `resolution: 0.05`，宽高和 origin 与你的正式地图一致（15×10 图约 300×200 格，origin 以本次建图为准）；
- `/amcl_pose` 有初始输出，位置约为出生点 `(0, 0)`、朝向四元数 `(0, 0, 0, 1)`；
- `/cmd_vel` 的类型是 `geometry_msgs/msg/Twist`；
- 最后一条 `tf2_echo` 持续输出 `map→odom`。机器人静止时它的数值应基本不变，没有持续漂移或跳变；确认后按 `Ctrl-C` 结束。

> 12 个 = localization 的 `map_server`、`amcl` + navigation 的 10 个（`controller_server`、`smoother_server`、`planner_server`、`route_server`、`behavior_server`、`bt_navigator`、`waypoint_follower`、`velocity_smoother`、`collision_monitor`、`docking_server`）。这是当前完整启动栈的健康检查；其中 route/docking 虽不被本巡检直接使用，少了任何一个仍说明本次完整启动没有达到预期。

> 如果 `ros2 lifecycle get` 报 `Node not found`，先 `ros2 daemon stop`（本机 daemon 会继承首个 shell 的 RMW/domain，可能看不到新 domain 的节点）；这通常不是节点没起来，以 launch 日志和 `ros2 node list` 为准。

> **【实机对接点】** 实机还要确认 footprint、最大速度、雷达参数与实机一致；`/amcl_pose` 的朝向是否稳定；`/cmd_vel` 类型是否符合驱动要求。

### Q10.6 步骤 3 · 正常巡检：先开监听和独立 bag

在 **T2** 开正常场景的事件监听：

```bash
ros2 topic echo /patrol/event std_msgs/msg/String
```

**必须先开**：`/patrol/event` 是 VOLATILE，开晚了会漏掉前面的事件。消息类型 `std_msgs/msg/String` 要显式写出来——不带类型时，如果话题此刻还不存在，`ros2 topic echo` 会直接报错退出。此监听只用于正常巡检；正常场景验收后先停止，失败注入再重新打开，避免两轮事件混在一起。

**T4 · 开始正常场景录 bag（可选，必须在巡检前）**

```bash
mkdir -p bags
BAG=bags/11_factory_patrol_success_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event
```

保留 T4 的 `$BAG`，Q10.8 停录后在同一终端检查。若选择不录 bag，T2 的事件监听仍是必须项。

> **【实机对接点】** 实机事件通常还要进后台/消息总线；确认网络和上报链路正常，再开始巡检。实机 bag 去掉 `/clock`；按这个清单录的 bag，`/tf` 里含 AMCL 发布的 `map→odom`，不能直接回放给新启动的定位节点（原因和做法见 Q8.9）。

### Q10.7 步骤 4 · 运行正常巡检并退出客户端

在 **T3**：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/factory_points.yaml
```

期望日志：

```text
已加载 7 个航点: entrance, west_aisle, north_aisle, east_aisle,
                 central_cross, loading_dock, home
前往航点 entrance (2.50, 0.50, yaw=0.00)
剩余 1.2 m
到达航点 entrance，拍照
...
巡检完成：所有航点已处理
```

本机实测一轮约 2 分钟。T2 应收到 7 条：

```text
photo:entrance
photo:west_aisle
photo:north_aisle
photo:east_aisle
photo:central_cross
photo:loading_dock
photo:home
```

看到 `巡检完成：所有航点已处理` 后，**在 T3 按 `Ctrl-C`**，确认出现 `用户中断，停止巡检` 且 shell 提示符恢复。这个 Ctrl-C 是退出已经完成任务的客户端，不是取消仍在导航的目标。按完若节点还在（`ros2 node list` 仍能看到 `patrol_client`），用 Q10.14 里的 `pkill` 兜底。

> **【实机对接点】** 实机的“拍照”要接真相机/云台/补光；`_announce_arrival()` 里把模拟事件扩展为触发拍照、停留、检测、上报。相机安装偏置的换算见 Q6.0 第 (7) 条，点位与视野的关系见 Q7.3。

### Q10.8 步骤 5 · 验收正常场景并停止本场景记录

- 确认 T2 的事件条数 = 7，名字和顺序与 YAML 一致；
- 确认 T3 日志有 7 次“到达航点 …，拍照”，客户端已经退出；
- 在 **T2** 按 `Ctrl-C` 结束正常场景监听；
- 如果录了 bag，在 **T4** 按 `Ctrl-C` 停录，然后在同一个 T4 执行：

  ```bash
  ros2 bag info "$BAG"
  ```

  确认输出中 `Topic: /patrol/event` 一行的 `Count` 为 **7**。`ros2 bag info` 只给出每个话题的消息条数，不给事件内容和先后顺序：条数以它为准，名字和顺序以 T2 的监听输出为准，两处都要核对。若不是 7 条，先查监听/录制是否晚开、是否有旧客户端残留，不要直接进入失败注入。

> **【实机对接点】** 不只看“到没到”，还要看照片质量、识别结果、告警是否上传；失败点要有可追溯记录。实机回放安全注意事项见 Q8.9。

### Q10.9 步骤 6 · 失败注入：独立监听、独立 bag、独立验收

在任意空闲终端（比如 Q10.7 之后客户端已经退出的 T3）复制一份航点：

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_fail.yaml
```

用任意编辑器打开 `/tmp/factory_fail.yaml`（例如 `nano /tmp/factory_fail.yaml`），在 `north_aisle` 那一段后面插入下面 4 行（缩进与其它航点一致，都在 `waypoints:` 下）：

```yaml
  - name: unreachable
    x: 100.0
    y: 100.0
    yaw: 0.0
```

在 **T2** 重新开失败场景监听：

```bash
ros2 topic echo /patrol/event std_msgs/msg/String
```

如果录 bag，在 **T4** 使用新的输出目录：

```bash
BAG=bags/11_factory_patrol_failure_$(date +%Y%m%d_%H%M%S)
ros2 bag record -o "$BAG" \
  /clock /scan /odom /tf /tf_static /map /amcl_pose /cmd_vel /patrol/event
```

确认 T3 已从上轮退出后，在 **T3** 运行：

```bash
ros2 run ros2_demo_patrol patrol_client --ros-args \
  -p waypoints_file:=/tmp/factory_fail.yaml
```

期望：

```text
前往航点 unreachable (100.00, 100.00, yaw=0.00)
导航失败（status=6）
航点 unreachable 第 1 次重试
前往航点 unreachable (100.00, 100.00, yaw=0.00)
导航失败（status=6）
跳过航点 unreachable: 导航失败（status=6）
前往航点 east_aisle ...
```

后面的有效点继续走，最后 `巡检完成：所有航点已处理`。随后按顺序收尾：

1. 在 **T3** 按 `Ctrl-C`，确认失败场景客户端退出；
2. 在 **T2** 按 `Ctrl-C`，确认本轮只有 7 条有效点事件，顺序为原 YAML 的 7 个正常点，**没有 `photo:unreachable`**；
3. 如果录了 bag，在 **T4** 按 `Ctrl-C`，用 `ros2 bag info "$BAG"` 确认本轮 `/patrol/event` 的 `Count` 也是 **7**（事件名字和顺序看 T2 监听）。

正常 bag 和失败 bag 各自 7 条是有意的；如果把两轮录进同一个 bag，累计就会是 14 条，不能再用单场景 7 条的判据验收。

> **【实机对接点】** 实机失败原因更多：通道被堵、定位丢失、低电、网络断。重试/跳过策略要按业务定：关键点失败是否告警、是否返航、是否人工接管。

### Q10.10 步骤 7 · NavigateThroughPoses 挑战

**先换航点顺序，否则这个挑战不会真的走。** Nav2 的 ThroughPoses 只拿整条路径的**终点**（最后一个航点的位置和朝向）做到达判断。`factory_points.yaml` 的最后一个航点是 `home (0, 0)`，而上一轮失败注入结束时机器人正好停在 `home`：这时直接发 ThroughPoses，目标一被接受就返回成功，一个点都不走（本机实测：日志只有一行“还剩 7 个航点”，下一行就是完成）。换个出发状态也不可靠：车头朝向和终点不一致时（例如刚出生、朝 +x），本机实测在原地反复报 `Failed to make progress`，3 分钟内没有结束；从 `loading_dock` 出发的一次实测则是直接开到 `home` 后卡在恢复循环里。这两种情况各只测了一次，但都不会逐点走完。

所以先复制一份航点，把 `home` 挪到最前面，让终点变成 `loading_dock`：

```bash
cp src/ros2_demo_patrol/config/factory_points.yaml /tmp/factory_through.yaml
nano /tmp/factory_through.yaml
```

在编辑器里把 `home` 那 4 行（`- name: home` 到 `yaw: 3.14`）整段剪到 `- name: entrance` 之前，保存退出，然后核对顺序：

```bash
grep -n 'name:' /tmp/factory_through.yaml
```

期望依次是 `home, entrance, west_aisle, north_aisle, east_aisle, central_cross, loading_dock`。

确认 T3 已空闲后运行：

```bash
ros2 run ros2_demo_patrol patrol_through_poses --ros-args \
  -p waypoints_file:=/tmp/factory_through.yaml
```

期望（本机实测）：

```text
已加载 7 个航点，一次性发给 Nav2: home, entrance, west_aisle, north_aisle, east_aisle, central_cross, loading_dock
目标已接受
还剩 6 个航点
还剩 5 个航点
...
还剩 1 个航点
NavigateThroughPoses 完成（status=4）
```

本机在旧 12×10 图上实测两次（121 s 和 120 s）；15×10 新图尚未实测，用时以实际为准：

- 全程约 2 分钟，机器人沿路线依次经过各个航点，最后精确停在终点 `loading_dock`；
- 第一条反馈就是“还剩 6 个航点”：机器人出发时已经在第一个点 `home` 上，它立刻被算作通过。之后每通过一个点减 1，两次都依次出现 6,5,4,3,2,1；通过最后一个点时直接打印完成，**不会出现“还剩 0 个航点”**；
- **中间航点只是途经点**：Nav2 认为机器人“路过”了就划掉它，不会精确停靠。对其中一次运行采样 `/odom`：机器人离 `entrance` 还有 0.70 m 就掉头去下一点，离 `east_aisle` 0.58 m 就转向；只有终点是精确到达的。这也是巡检必须用逐点的 `patrol_client`、而不能用 ThroughPoses 的原因；
- 中途 Nav2 日志可能出现几次 `Failed to make progress` 和恢复动作（其中一次出现了 3 次），只要最终出现 `status=4` 就算完成。

看到完成日志后，在 **T3** 按 `Ctrl-C` 退出客户端（它和 `patrol_client` 一样不会自己退出）。本挑战不录 bag，不影响前两个场景已经完成的计数。

和 `patrol_client` 的区别：**在当前 demo 实现里**，ThroughPoses 一次性把整串航点交给 Nav2，客户端没有逐点到点回调来插入“拍照”等业务逻辑，所以巡检主角仍然是 `patrol_client`。这不代表 ThroughPoses 在技术上永远不能接业务，后续也可以基于反馈或 Nav2 行为树扩展。

> **【实机对接点】** 当前实现若只需要“走一圈”，可以用 ThroughPoses；若需要逐点拍照/检测/上报，直接使用逐点客户端，或先明确设计并实现 ThroughPoses 的业务扩展，不能默认它已经具备这些能力。实机同样可能遇到：机器人已经停在终点位姿上时，ThroughPoses 会立刻成功而不经过中间点。

### Q10.11 步骤 8 · 单元测试

确认 T3 的客户端已退出后执行：

```bash
cd ~/Desktop/ros2-demo/src/ros2_demo_patrol
python3 -m pytest -q -p no:cacheprovider
```

期望：`15 passed`。

> **【实机对接点】** 单元测试只覆盖纯逻辑（航点解析、yaw 转换、重试状态机），不覆盖实机驱动和定位；实机要另做集成测试。

### Q10.12 步骤 9 · 收尾

- 确认 T3 的正常巡检、失败注入和 ThroughPoses 客户端都已分别退出；T2/T4 的正常与失败场景记录也已分别停止；
- 在 **T1** 按 `Ctrl-C` 停 Gazebo + Nav2；
- 在任意空闲终端检查残留进程：

  ```bash
  ps aux | grep -E 'gz sim|slam_toolbox|rviz2|nav2_|amcl|ros_gz|robot_state_publisher|ros2 launch|ros2 bag|patrol_client|patrol_through_poses|tf2_echo|ros2 topic|teleop_twist_keyboard|drive_factory_loop' | grep -v grep
  ```

  有输出时先 `kill -INT <PID>`，仍不退出再用 `kill -TERM <PID>`，然后用 `ps -p <PID>` 确认；

- 两个场景若录了 bag，应已在 Q10.8、Q10.9 分别通过 `ros2 bag info "$BAG"` 验收，`/patrol/event` 的 `Count` 各为 7；不要到最后把两个 bag 合并计数。

> **【实机对接点】** 实机收尾要先停车，再回充、上传事件、检查急停和电量；长期运行要有监控和告警。

### Q10.13 验收清单

- [ ] `/navigate_to_pose` 和 `/navigate_through_poses` action 存在
- [ ] 12 个 Nav2 生命周期节点全部 `active [3]`
- [ ] `yaml_filename` 指向正式厂房图，`/map` 元数据正确
- [ ] `/amcl_pose` 有初始输出，静止时 `map→odom` 基本不变
- [ ] 正常巡检 7 个航点全部到达，日志 7 次“到达航点 …，拍照”
- [ ] 正常场景监听输出为 7 条 `photo:<name>` 且顺序正确；bag（若录制）中 `/patrol/event` 的 `Count` 为 7
- [ ] 正常巡检客户端已在 T3 退出，随后才启动失败注入
- [ ] 失败注入：`status=6` → 重试 1 次 → 跳过 → 继续后续有效点
- [ ] 失败场景监听输出为 7 条有效点事件且无 `photo:unreachable`；bag（若录制）中 `/patrol/event` 的 `Count` 为 7
- [ ] 失败场景客户端已退出，随后才启动 ThroughPoses
- [ ] `patrol_through_poses` 用 `home` 在前的航点顺序跑完：机器人沿路线依次路过各航点并停在 `loading_dock`，反馈从“还剩 6 个航点”递减到“还剩 1 个航点”后出现 `status=4`，随后客户端已退出
- [ ] `pytest` 15 passed
- [ ] Gazebo/Nav2 和所有客户端均已退出，无本次流程残留进程

### Q10.14 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 客户端一直等 action server | Nav2 未完整启动或 action 名称/namespace 不一致 | 看客户端 30 秒等待结果，复查 Q10.5 的 action 和生命周期，不靠盲目增加固定等待时间 |
| 目标被 Nav2 拒绝 | 服务器虽可发现，但目标/定位/导航状态异常 | 保存拒绝日志，查初始位姿、goal frame 和 Nav2 日志；不要简单归因于“没等够 10 秒” |
| 看到“巡检完成”但终端不返回 | 客户端完成后仍在 `rclpy.spin()` | 这是当前实现的退出方式；在 T3 按 `Ctrl-C`，确认提示符恢复再进行下一轮 |
| 按了 `Ctrl-C` 节点还在（`ros2 node list` 仍能看到客户端） | 本机 `ros2 run` 外壳有时不把信号转给节点 | `pkill -f ros2_demo_patrol.patrol_client`；ThroughPoses 用 `pkill -f ros2_demo_patrol.patrol_through_poses`；再用 `ros2 node list` 确认 |
| 监听窗口累计出现 14 条事件 | 正常场景验收后没有重启 T2 的监听 | 每个场景先停上一轮监听，再重新执行 `ros2 topic echo`；本场景按最后一轮的 7 条核对，或重跑该场景 |
| `ros2 bag info` 里 `/patrol/event` 的 `Count` 是 14 | 两轮录进了同一个 bag：T4 在两轮之间没有停录 | 这份 bag 不能用 7 条判据验收；停掉录制，按 Q10.6–Q10.9 分场景重新录 |
| `ros2 bag info "$BAG"` 报路径为空或还是上一轮的目录 | 换了终端，或忘了给 `$BAG` 重新赋值 | 在原来的 T4 检查；每轮录包前都按 Q10.6、Q10.9 重新执行 `BAG=...` |
| `patrol_through_poses` 目标刚接受就“完成”，机器人没动 | 用了原始航点文件，而机器人已经停在最后一个航点 `home` 上（位置和朝向都满足终点判定） | 这是本挑战的陷阱，不是成功；按 Q10.10 改用 `home` 在前的 `/tmp/factory_through.yaml` |
| `patrol_through_poses` 原地不动，Nav2 日志反复 `Failed to make progress` | 用了原始航点文件，而机器人停在终点 `home` 上、车头朝向又和终点不一致（如刚出生） | `Ctrl-C` 结束客户端；按 Q10.10 改用 `home` 在前的航点文件。途中偶尔出现一两次后能继续走，属正常 |
| 没看到“还剩 7”或“还剩 0 个航点” | 出发时已在第一个点上，第一条反馈就是 6；通过最后一个点时直接完成 | 正常；判据是完成日志 `status=4` |
| 机器人没有精确停在中间某个航点 | ThroughPoses 的中间航点只是途经点，路过即算通过（实测最近 0.6–0.7 m 就转向） | 正常；需要逐点停靠、拍照就用 `patrol_client` |
| 位置乱跳 | SLAM 和 AMCL 同时发 `map→odom` | 停掉 SLAM，并确认同一变换只有一个权威发布者 |
| `/map` 收不到 | QoS 不对 | 加 `transient_local` + `reliable` |
| `/map` 输出特别长 | 没加 `--field info` | 元数据检查使用 Q10.5 的命令 |
| `/amcl_pose` 完全没有初始输出 | AMCL 未 active、初始位姿/QoS/输入数据异常 | 先查生命周期、初始位姿、QoS、`/scan` 和 TF，不要直接发导航目标 |
| `/amcl_pose` 有初始值但静止时不更新 | 可能被 `update_min_d/a` 门控 | 定位正常且环境安全时，低速遥控小幅移动验证 |
| 到点失败 | 朝向差太大、窄处转不过 | 看 goal checker、局部代价地图 |
| 漏事件 | 监听开晚了，或上一场景旧监听/客户端未清理 | 每个场景先开监听，再运行唯一一个客户端 |
| `/cmd_vel` 类型不对 | 用了 `TwistStamped` | 统一成驱动要求的类型，或显式转换 |

> **【实机对接点】** 实机还会遇到定位跳变、相机遮挡、网络断连、电量不足等问题，见 Q8 故障对照表。

### Q10.15 仿真 → 实机对接点汇总

| 环节 | 仿真 | 实机 | 要检查 |
|---|---|---|---|
| 地图 | `factory_60x30.*`（15×10） | 实机重建 | 质量、版本、验收 |
| 定位 | AMCL + `(0,0,0)` | AMCL/NDT/反光板等 | 初始位姿、重定位 |
| 航点 | YAML | 重新示教 | 可达、朝向、视野 |
| 拍照 | `/patrol/event` 模拟事件 | 相机/云台/补光 | 触发、照片质量、上传 |
| 任务 | `patrol_client` | 调度系统 + 业务适配 | 重试/跳过/回充/告警 |
| 安全 | 有限速和软件 Collision Monitor，但无真实硬件安全能力 | 独立急停/防撞/安全传感器/限速 | 自主运行前逐项验证 |
| 记录 | 正常/失败场景分 bag | 同样分场景，并接后台追溯 | 事件、日志、版本对应 |

---

## 追加约定

新增问题从 **Q11** 开始，按下面的骨架追加，并同步更新顶部“编号索引”表：

```markdown
## Q11 问题标题

**一句话答案**：

**详解**

1. ……

**涉及文件 / 命令**

- `path/to/file`
- `command`
```
