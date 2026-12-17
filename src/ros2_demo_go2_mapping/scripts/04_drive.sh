#!/usr/bin/env bash
# T2：走图。自动路线①（外圈）→ 路线②（内侧补盲）→ 方向键手动补全，也可以只跑其中一种。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh            出菜单，选一种走图方式
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh auto       自动路线①：外圈主回环，约 105 m、7.5 分钟
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh inner      自动路线②：内侧补盲，约 43 m、3.5 分钟
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh all        推荐：路线① + 路线② + 手动遥控补全
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh manual     只用方向键遥控：↑ 前进 ↓ 后退 ← 左转 → 右转 空格停
  bash src/ros2_demo_go2_mapping/scripts/04_drive.sh --help

说明：
  - 先在 T1 看到“体检通过”再走图。
  - 两条自动路线都从充电点（出生点）出发并回到充电点，车头仍朝充电桩。跑完一条不要停 T1 和录包终端，直接接着走。
  - 自动路线和手动遥控不能同时开：它们都往 /cmd_vel 发指令。本脚本会检查，发现另一个在跑就拒绝启动。
  - 自动路线打印“建图路线完成，已停车”表示成功；打印“第 N/M 段超时”表示在那一段被卡住了。
  - 遥控要在真的终端窗口里跑（要从键盘读按键），并且窗口要有焦点。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

CHOICE="${1:-}"
if [ "$#" -gt 1 ]; then
  go2_reject_argument "$2"
fi
case "$CHOICE" in
  ''|auto|inner|all|manual) ;;
  -*) go2_reject_argument "$CHOICE" ;;
  *) go2_reject_argument "$CHOICE" ;;
esac

go2_load_env
go2_require_sim

ROUTE_OUTER="${GO2_ROUTE_AUTO:-}"
ROUTE_INNER="${GO2_ROUTE_INNER:-}"

drive_route() {
  local title="$1" route="$2"
  if [ -z "$route" ] || [ ! -f "$route" ]; then
    go2_fail "当前场地没有配置自动路线（实机首轮请用 manual 遥控建图）：${title}"
    exit 1
  fi
  go2_require_no_driver '等它结束，或先在那个终端按 Ctrl-C / 空格停车，再重跑 04_drive.sh'
  go2_step "$title"
  python3 "$GO2_TOOLS_DIR/drive_factory_loop.py" --route "$route" || {
    go2_fail '自动路线没有跑完（见上面的日志）。车已经停车；确认通道里没有新障碍物后可以重跑'
    exit 1
  }
}

drive_manual() {
  go2_require_no_driver '先在那个终端按空格停车并 Ctrl-C 退出，再重跑 04_drive.sh'
  go2_step '方向键遥控补全（按住才走，松开约 0.6 秒停车；空格立即停；Ctrl-C 退出）'
  printf '  还没扫到的地方在 RViz 里是灰色（灰色 = 未知）。开过去让它们变白：\n'
  printf '    设备背面和办公椅之间、办公桌后面、货架和外墙之间、各处小物品旁边\n'
  printf '  地图每 5 秒才更新一次：停稳后等 5–10 秒再看。走完按空格、再 Ctrl-C。\n\n'
  # exec：让遥控节点直接接管这个终端，Ctrl-C 和键盘的行为和手动 ros2 run 完全一样
  exec ros2 run ros2_demo_mapping teleop_arrow --ros-args \
    --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"
}

if [ -z "$CHOICE" ]; then
  if [ ! -t 0 ]; then
    go2_fail '没有给参数，而且标准输入不是终端。请带上 auto / inner / all / manual 之一'
    exit 2
  fi
  printf '请选择走图方式：\n'
  printf '  1) 自动路线①：外圈主回环（约 7.5 分钟）\n'
  printf '  2) 自动路线②：内侧补盲（约 3.5 分钟）\n'
  printf '  3) 自动① + ② + 手动遥控补全（推荐，一条命令走完）\n'
  printf '  4) 只手动遥控（方向键）\n'
  printf '  0) 退出\n'
  IFS= read -r -p '输入序号 [3]: ' CHOICE < /dev/tty || CHOICE=3
  case "$CHOICE" in
    '') CHOICE=3 ;;
    1) CHOICE=auto ;;
    2) CHOICE=inner ;;
    3) CHOICE=all ;;
    4) CHOICE=manual ;;
    0) exit 0 ;;
    *) go2_fail "不认识的序号：$CHOICE"; exit 2 ;;
  esac
fi

printf 'Go2 厂房建图 · T2 走图（%s）\n' "$CHOICE"
printf '  T1 的仿真、SLAM、RViz 和录包终端保持不动。这里结束或按 Ctrl-C 只会影响走图。\n\n'
case "$CHOICE" in
  auto) drive_route '自动路线①：外圈主回环' "$ROUTE_OUTER" ;;
  inner) drive_route '自动路线②：内侧补盲' "$ROUTE_INNER" ;;
  all)
    drive_route '自动路线①：外圈主回环' "$ROUTE_OUTER"
    drive_route '自动路线②：内侧补盲' "$ROUTE_INNER"
    drive_manual
    ;;
  manual) drive_manual ;;
esac
