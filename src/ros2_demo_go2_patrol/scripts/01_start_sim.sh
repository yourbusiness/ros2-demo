#!/usr/bin/env bash
# T1：一键启动 Gazebo + Go2（含相机）+ 地图 + AMCL + Nav2 + RViz，并在启动后自动做巡检前体检。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh                 默认：Gazebo 界面 + RViz + 自动体检
  bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh --headless      不打开 Gazebo 界面，只开 RViz
  bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh --no-rviz       不打开 RViz
  bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh -- check_timeout:=120.0  “--”后面是 launch 参数
  bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh --help

说明：
  - Go2 出生在充电点（东门北侧墙边，车头朝充电桩），和建图时的起点一样；放车位置和 AMCL 初始位姿都从
    建图包的 config/dock.yaml 读，坐标见启动后打印的那一行。不要改出生点。
  - 用的地图是建图后转正的 factory_20x15（docs/mapping/mapping.md）。
  - 启动后终端里会自动做一次巡检前体检，看到“巡检体检通过”才能去 T2 开始巡检。
  - 首次启动 Gazebo 要加载世界，create 会打印几行 Requesting list of world names，属于正常现象。
  - 在这个终端按 Ctrl-C 停掉全部（Gazebo、Nav2、RViz）。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

HEADLESS=false
USE_RVIZ=true
LAUNCH_ARGS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS=true; shift ;;
    --no-rviz) USE_RVIZ=false; shift ;;
    --) shift; LAUNCH_ARGS=("$@"); break ;;
    *) go2_reject_argument "$1" ;;
  esac
done

go2_load_env
go2_patrol_require_no_leftovers
if [ ! -f "$GO2_PATROL_MAP" ] || [ ! -f "${GO2_PATROL_MAP%.yaml}.pgm" ]; then
  go2_fail "找不到正式地图或它的 pgm：$GO2_PATROL_MAP"
  go2_fail '先按 docs/mapping/mapping.md 建图并转正'
  exit 1
fi

GZ_GUI_TEXT=关
RVIZ_TEXT=关
if [ "$HEADLESS" = false ]; then GZ_GUI_TEXT=开; fi
if [ "$USE_RVIZ" = true ]; then RVIZ_TEXT=开; fi

printf 'Go2 厂房巡检 · T1\n'
printf '  世界        20 m × 15 m 对称厂房（factory_20x15），Go2 出生在东门北侧墙边的充电点 (%s, %s)\n' \
  "$(go2_dock_value x)" "$(go2_dock_value y)"
printf '  地图        %s\n' "$GO2_PATROL_MAP"
printf '  启动内容    Gazebo + Go2（含前置相机）+ 地图 + AMCL + Nav2 + RViz + 自动体检\n'
printf '  Gazebo 界面 %s     RViz %s\n' "$GZ_GUI_TEXT" "$RVIZ_TEXT"
printf '  ROS_DOMAIN_ID=%s   GZ_PARTITION=%s   RMW=%s\n' \
  "$ROS_DOMAIN_ID" "$GZ_PARTITION" "$RMW_IMPLEMENTATION"
printf '\n'
printf '  看到“巡检体检通过”再去 T2 开始巡检。其它终端先执行：\n'
printf '    source src/ros2_demo_go2_mapping/config/runtime.env\n'
printf '  在这个终端按 Ctrl-C 停止全部。\n\n'

exec ros2 launch ros2_demo_go2_patrol patrol.launch.py "map:=$GO2_PATROL_MAP" \
  "headless:=$HEADLESS" "use_rviz:=$USE_RVIZ" ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
