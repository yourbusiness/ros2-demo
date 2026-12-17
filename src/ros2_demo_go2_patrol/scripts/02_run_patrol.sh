#!/usr/bin/env bash
# T2：先做一次巡检前体检，通过后启动巡检客户端（逐点巡检、拍照存档、返航充电）。详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh                     体检通过后开始巡检，结果写到配置里的 output_dir
  bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh --output-dir=DIR    结果写到 DIR（相对路径按仓库根目录）
  bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh --skip-precheck    跳过体检直接开始（只在排障时用）
  bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh --help

说明：
  - 要先在 T1 运行 01_start_sim.sh，并看到“巡检体检通过”。
  - 巡检自己会跑完全程：逐个巡检点（到点检查条件、拍照、记录）→ 返回充电点 → 模拟充电，
    结束时打印一张结果表，然后自己退出。中途出问题的点位会先重试一次，还不行就记录下来跳过。
  - 中途按 Ctrl-C：取消当前导航目标，保存已有的照片和记录后退出。
  - 结束后按 T2 打印的“结果目录”去看：照片在 images/，逐条事件在 records.jsonl，总结在 summary.json。
  - 巡检客户端同一时间只能跑一个。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

PRECHECK=1
OUTPUT_DIR=''
for arg in "$@"; do
  case "$arg" in
    --skip-precheck) PRECHECK=0 ;;
    --output-dir=*) OUTPUT_DIR="${arg#--output-dir=}" ;;
    *) go2_reject_argument "$arg" ;;
  esac
done
case "$OUTPUT_DIR" in
  '') ;;
  /*) ;;
  *) OUTPUT_DIR="$GO2_WS_ROOT/$OUTPUT_DIR" ;;
esac

go2_load_env
go2_require_sim
go2_matching_processes 'go2_patrol_client'
if [ -n "$GO2_PROCESS_LINES" ]; then
  go2_fail '已经有一个巡检客户端在运行（PID 命令行）：'
  go2_print_processes | sed 's/^/         /'
  go2_fail '等它结束，或者在那个终端按 Ctrl-C 停掉，再重新运行'
  exit 1
fi

OUTPUT_TEXT='配置里的 output_dir（相对路径按仓库根目录）'
if [ -n "$OUTPUT_DIR" ]; then OUTPUT_TEXT="$OUTPUT_DIR"; fi
printf 'Go2 厂房巡检 · T2\n'
printf '  巡检配置    %s\n' "$GO2_PATROL_CONFIG"
printf '  结果目录    %s\n' "$OUTPUT_TEXT"
printf '  巡检自己会跑完全程；中途按 Ctrl-C 会取消当前导航并保存已有记录。\n\n'

if [ "$PRECHECK" -eq 1 ]; then
  go2_step '巡检前体检'
  ros2 run ros2_demo_go2_patrol go2_patrol_preflight --timeout 30
else
  printf '  [WARN] 按 --skip-precheck 跳过了巡检前体检：数据源或 Nav2 没就绪时，巡检会把点位逐个跳过\n'
fi

if [ -n "$OUTPUT_DIR" ]; then
  exec ros2 run ros2_demo_go2_patrol go2_patrol_client --ros-args \
    -p "waypoints_file:=$GO2_PATROL_CONFIG" -p "output_dir:=$OUTPUT_DIR"
fi
exec ros2 run ros2_demo_go2_patrol go2_patrol_client --ros-args \
  -p "waypoints_file:=$GO2_PATROL_CONFIG"
