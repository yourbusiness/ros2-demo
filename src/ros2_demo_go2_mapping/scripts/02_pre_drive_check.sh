#!/usr/bin/env bash
# 动车前体检：一项一项检查建图要用的数据源，打印是否通过。详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/02_pre_drive_check.sh                 最多等 90 秒
  bash src/ros2_demo_go2_mapping/scripts/02_pre_drive_check.sh --timeout 30    最多等 30 秒
  bash src/ros2_demo_go2_mapping/scripts/02_pre_drive_check.sh --verbose       体检前先打一张节点 / 话题 / 频率快照
  bash src/ros2_demo_go2_mapping/scripts/02_pre_drive_check.sh --help

检查 7 项：仿真时钟、激光雷达、里程计、关节状态、TF（map → base_scan）、地图、SLAM 状态。
全部通过立刻退出（退出码 0）；超时还有项没过，退出码 1，并在 [FAIL] 行里写原因。

01_start_sim.sh 启动时已经自动跑过一遍；中途想再查一次（比如重开了 RViz、仿真卡过一下）用它。
在任何一个已经 source 过 runtime.env 的终端里执行都行。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

TIMEOUT=90
VERBOSE=0
for arg in "$@"; do
  case "$arg" in
    --verbose) VERBOSE=1 ;;
    --timeout=*) TIMEOUT="${arg#--timeout=}" ;;
    *) go2_reject_argument "$arg" ;;
  esac
done
case "$TIMEOUT" in ''|*[!0-9.]*) go2_reject_argument "--timeout=${TIMEOUT}（要填秒数）" ;; esac

go2_load_env
if [ "$VERBOSE" -eq 1 ]; then
  go2_step '健康快照（只读）'
  topic_scan="$(go2_profile_value topics.scan)"; topic_scan="${topic_scan:-/scan}"
  topic_odom="$(go2_profile_value topics.odom)"; topic_odom="${topic_odom:-/odom}"
  topic_joints="$(go2_profile_value topics.joints)"; topic_joints="${topic_joints:-/joint_states}"
  topic_clock="$(go2_profile_value topics.clock)"; topic_clock="${topic_clock:-/clock}"
  bash "$GO2_TOOLS_DIR/health_snapshot.sh" \
    "$topic_scan" "$topic_odom" /tf "$topic_clock" /map "$topic_joints"
fi

exec ros2 run ros2_demo_go2_mapping pre_drive_check --timeout "$TIMEOUT"
