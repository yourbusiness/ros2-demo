#!/usr/bin/env bash
# 收尾：检查有没有上一轮留下的 Gazebo / Nav2 / 巡检进程；加 --kill 把它们停掉。详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh                    只检查，不停任何东西
  bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill             停掉残留进程：先发 SIGINT（等同 Ctrl-C），
                                                                           8 秒没退完再发 SIGTERM
  bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --kill --force    以上之后还活着的，用 SIGKILL 强杀
  bash src/ros2_demo_go2_patrol/scripts/05_cleanup.sh --help

什么时候用：
  - 巡检结束、T1 / T3 / T4 都按过 Ctrl-C 之后，跑一次确认没有残留（打印“没有残留进程”才算收尾完成）。
  - 开工前 00_selftest.sh / 01_start_sim.sh 发现残留进程时，用 --kill 清掉再重跑。
  - 有残留进程时退出码是 1；干净时是 0。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

KILL=0
FORCE=0
for arg in "$@"; do
  case "$arg" in
    --kill) KILL=1 ;;
    --force) FORCE=1 ;;
    *) go2_reject_argument "$arg" ;;
  esac
done
if [ "$FORCE" -eq 1 ] && [ "$KILL" -eq 0 ]; then
  go2_reject_argument '--force（它要和 --kill 一起用）'
fi

go2_list_leftovers
if [ -z "$GO2_PROCESS_LINES" ]; then
  go2_ok '没有残留进程'
  exit 0
fi

printf '发现残留进程（PID 命令行）：\n'
go2_print_processes
if [ "$KILL" -eq 0 ]; then
  printf '\n'
  go2_fail '要停掉它们：'
  go2_fail "  bash $GO2_PATROL_PKG_DIR/scripts/05_cleanup.sh --kill"
  exit 1
fi

printf '\n'
go2_step '发送 SIGINT（等同在终端里按 Ctrl-C）'
go2_stop_processes "$FORCE"
if [ -z "$GO2_PROCESS_LINES" ]; then
  printf '\n'
  go2_ok '残留进程已全部退出'
  exit 0
fi
printf '\n'
go2_fail '还有进程没停掉（PID 命令行）：'
go2_print_processes
if [ "$FORCE" -eq 0 ]; then
  go2_fail "用 SIGKILL 强杀：  bash $GO2_PATROL_PKG_DIR/scripts/05_cleanup.sh --kill --force"
else
  go2_fail 'SIGKILL 之后还在：可能是系统里别的程序恰好匹配了进程名，手动确认后再处理'
fi
exit 1
