#!/usr/bin/env bash
# T3：巡检监控（只读）。打印每一条巡检事件，并定时打印机器人在地图里的位姿。详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh            一直打印到按 Ctrl-C
  bash src/ros2_demo_go2_patrol/scripts/03_monitor.sh --help

看什么：
  - 巡检事件：到哪个点了、第几次尝试、条件不满足的原因、调了多少曝光、照片存在哪、哪些点跳过了、充电进度。
  - 机器人位姿：map 坐标系里的 x、y 和朝向，每 2 秒一次；后面跟着进度（第几个点、成功几个、跳过几个）。

说明：
  - 全部只读，不发任何指令。巡检没在跑时只有位姿在刷新。
  - 要先启动 T1（01_start_sim.sh）。仿真没在跑时位姿那一行会一直显示“等待定位”，按 Ctrl-C 退出。
  - 机器人节点名、话题列表是空的，或者报 Node not found：多半是 ros2 命令行工具的后台进程（daemon）和当前终端
    的 domain / RMW 不一致。先执行 ros2 daemon stop，再重跑。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

go2_load_env

printf 'Go2 厂房巡检 · T3 监控（只读）。Ctrl-C 退出。\n\n'
exec ros2 run ros2_demo_go2_patrol go2_patrol_monitor
