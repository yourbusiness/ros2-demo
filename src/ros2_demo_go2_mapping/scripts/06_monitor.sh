#!/usr/bin/env bash
# T4：监控。一次快照、列节点 / 话题 / 服务、或实时看机器人位姿和速度。详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh             一次性快照：节点、生命周期、关键话题、频率、位姿
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh snapshot    同上
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh services    列出节点、话题（带类型）、服务（带类型）
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh live        实时面板：每 2 秒刷新位姿和速度（Ctrl-C 退出）
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh live --interval=1   改成每 1 秒刷新
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh pose        只打印一次位姿和速度
  bash src/ros2_demo_go2_mapping/scripts/06_monitor.sh --help

说明：
  - 全部只读，不发任何控制指令。
  - 要先启动 T1（01_start_sim.sh）。仿真没在跑时这些命令会一直等，按 Ctrl-C 退出。
  - 列表是空的、或者报 Node not found：多半是 ros2 命令行工具的后台进程（daemon）和当前终端
    的 domain / RMW 不一致。先执行 ros2 daemon stop，再重跑。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

MODE=snapshot
INTERVAL=2
for arg in "$@"; do
  case "$arg" in
    snapshot|services|live|pose) MODE="$arg" ;;
    --interval=*) INTERVAL="${arg#--interval=}" ;;
    *) go2_reject_argument "$arg" ;;
  esac
done
case "$INTERVAL" in ''|*[!0-9]*) go2_reject_argument "--interval=${INTERVAL}（要填整数秒）" ;; esac
[ "$INTERVAL" -ge 1 ] || go2_reject_argument "--interval=${INTERVAL}（至少 1 秒）"

go2_load_env

TOPIC_SCAN="$(go2_profile_value topics.scan)"; TOPIC_SCAN="${TOPIC_SCAN:-/scan}"
TOPIC_ODOM="$(go2_profile_value topics.odom)"; TOPIC_ODOM="${TOPIC_ODOM:-/odom}"
TOPIC_JOINTS="$(go2_profile_value topics.joints)"; TOPIC_JOINTS="${TOPIC_JOINTS:-/joint_states}"
TOPIC_CLOCK="$(go2_profile_value topics.clock)"; TOPIC_CLOCK="${TOPIC_CLOCK:-/clock}"

# 打印一行：位姿（x, y, 朝向角）和速度。里程计的位姿就是机器人在厂房里的坐标。
# 直接用 rclpy 订阅一帧，不走 `ros2 topic echo`：后者要经过 ros2 命令行的后台进程（daemon），
# 那个进程的 domain / RMW 和当前终端对不上时会直接拿不到数据。
go2_print_pose() {
  python3 - "${GO2_POSE_TIMEOUT:-10}" "$TOPIC_ODOM" <<'PY'
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry

topic = sys.argv[2]
rclpy.init()
node = rclpy.create_node('go2_monitor_pose')
try:
    got = []
    node.create_subscription(Odometry, topic, got.append, 10)
    deadline = time.monotonic() + float(sys.argv[1])
    while not got and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    node.destroy_node()
    rclpy.try_shutdown()

if not got:
    print(f'  [WARN] 没收到 {topic}：仿真/机器人没起来，或这个终端的 domain / RMW 和 T1 不一致')
    sys.exit(0)

pose, twist = got[0].pose.pose, got[0].twist.twist
q = pose.orientation
yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z) * 180.0 / math.pi
print(f'位姿  x={pose.position.x:.2f} m  y={pose.position.y:.2f} m  朝向 {yaw:.0f}°'
      f'     速度  前进 {twist.linear.x:.2f} m/s  转向 {twist.angular.z:.2f} rad/s')
PY
}

case "$MODE" in
  snapshot)
    printf 'Go2 建图 · 健康快照（只读）\n'
    bash "$GO2_TOOLS_DIR/health_snapshot.sh" "$TOPIC_SCAN" "$TOPIC_ODOM" /tf "$TOPIC_CLOCK" /map /cmd_vel "$TOPIC_JOINTS"
    printf '\n=== 机器人 ===\n'
    go2_print_pose
    printf '  频率参考：/scan 约 10 Hz，/odom 和 /joint_states 约 30 Hz，/map 约 0.2 Hz（5 秒一帧，偶尔显示 no data 正常）\n'
    ;;
  services)
    printf '=== 节点 ===\n'
    ros2 node list
    printf '\n=== 话题（带类型）===\n'
    ros2 topic list -t
    printf '\n=== 服务（带类型）===\n'
    ros2 service list -t
    printf '\n=== SLAM 状态 ===\n'
    ros2 lifecycle get /slam_toolbox
    ;;
  pose)
    go2_print_pose
    ;;
  live)
    trap 'printf "\n监控已退出\n"; exit 0' INT TERM
    printf '实时监控：每 %s 秒刷新一次，Ctrl-C 退出。\n\n' "$INTERVAL"
    while true; do
      printf '[%s]  ' "$(date +%H:%M:%S)"
      go2_print_pose
      sleep "$INTERVAL"
    done
    ;;
esac
