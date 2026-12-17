"""把巡检配置里的核心参数打印成一段文字（自测脚本用）。

只读配置文件，不连接 ROS 网络；唯一的 ROS 依赖是用 rclpy 的 remove_ros_args 去掉 launch 追加的参数。

用法：
  ros2 run ros2_demo_go2_patrol go2_patrol_config_summary              # 用安装好的默认配置
  ros2 run ros2_demo_go2_patrol go2_patrol_config_summary <配置文件>
"""
import argparse
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy.utilities

from ros2_demo_go2_patrol.patrol_config import (
    PatrolConfig,
    Waypoint,
    WaypointConfigError,
    load_patrol_config,
)


def format_waypoint(waypoint: Waypoint) -> str:
    return (f'  {waypoint.name:<20s} {(waypoint.device or "-"):<12s} '
            f'x={waypoint.x:6.2f}  y={waypoint.y:5.2f}  '
            f'朝向 {math.degrees(waypoint.yaw):6.1f}°  {waypoint.simulated_light_lux:g} lux')


def format_summary(config: PatrolConfig) -> str:
    robot, retry, capture, charging = config.robot, config.retry, config.capture, config.charging
    devices = {waypoint.device for waypoint in config.waypoints}
    lines = [
        f'巡检配置：{config.frame_id} 坐标系；{len(config.waypoints)} 个巡检点，覆盖 {len(devices)} 台设备',
        f'机器人配置：{config.robot_profile or "未指定"}；base_frame={robot.base_frame}；'
        f'相机坐标系 {robot.camera_frame}',
        f'话题：相机 {robot.camera_topic}；里程计 {robot.odom_topic}',
        '巡检点（名称  设备  坐标  朝向  模拟光照）：',
        *(format_waypoint(waypoint) for waypoint in config.waypoints),
    ]
    charger = config.charging_point
    if charger is None:
        lines.append('充电点：没有配置（巡检结束后不返航充电）')
    else:
        lines.append(f'充电点：{charger.name}  x={charger.x:.2f}  y={charger.y:.2f}  '
                     f'朝向 {math.degrees(charger.yaw):.1f}°')
    lines += [
        f'重试：每个阶段最多 {retry.max_retries} 次；等 Nav2 最多 {retry.server_wait_timeout_s:g} s；'
        f'单次导航超时 {retry.navigation_timeout_s:g} s',
        f'拍照：停稳判定 {capture.stable_linear_speed_mps:g} m/s、'
        f'{capture.stable_angular_speed_rps:g} rad/s（最多等 {capture.settle_timeout_s:g} s）；'
        f'等相机图像最多 {capture.image_timeout_s:g} s',
        f'      模拟光照 {capture.illumination_min_lux:g}–{capture.illumination_max_lux:g} lux；'
        f'曝光增益 {capture.exposure_gain_min:g}–{capture.exposure_gain_max:g}'
        f'（步长 {capture.exposure_gain_step:g}）',
        (f'充电：模拟 {charging.duration_s:g} s，电量 {charging.initial_percent:g}% → 100%'
         if charging.mode == 'simulated'
         else '充电：已回到充电点后需人工换电/充电（不自动充满）'),
    ]
    low_battery = config.low_battery
    if low_battery is None:
        lines.append('中途电量不足：未配置')
    else:
        lines.append(
            f'中途电量不足：{low_battery.after_waypoint} 之后，模拟电量 '
            f'{low_battery.battery_percent:g}% < {low_battery.threshold_percent:g}% 时'
            f'记录进度、返回充电点充满，再从下一个点继续巡检')
    lines.append(
        f'结果目录：{config.output_dir}（相对路径按仓库根目录；脚本可用 --output-dir=DIR 改）')
    return '\n'.join(lines)


def parse_args(argv=None):
    """解析命令行参数。launch 启动节点时会在末尾追加 `--ros-args ...`，先把它摘掉。"""
    default = os.path.join(get_package_share_directory('ros2_demo_go2_patrol'),
                           'config', 'go2_factory_20x15.yaml')
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('config', nargs='?', default=default,
                        help='巡检配置 YAML（默认：本包的 go2_factory_20x15.yaml）')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        config = load_patrol_config(args.config)
    except (OSError, WaypointConfigError) as exc:
        print(f'读取巡检配置失败：{exc}', file=sys.stderr)
        return 1
    print(format_summary(config))
    return 0


if __name__ == '__main__':
    sys.exit(main())
