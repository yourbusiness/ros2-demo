#!/usr/bin/env bash
# T1：一键启动 Gazebo（20×15 对称厂房）+ Go2 + slam_toolbox + RViz，并在启动后自动体检。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh                 默认：Gazebo 界面 + RViz + SLAM + 自动体检
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh --headless      不打开 Gazebo 界面，只开 RViz
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh --no-rviz       不打开 RViz
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh --sim-only      只起仿真，不含 SLAM / RViz（排障用）
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh -- check_timeout:=120.0
                                                                        “--”后面是 launch 参数
  bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh --help

说明：
  - Go2 出生在充电点（东门北侧墙边，车头朝充电桩），坐标见 config/dock.yaml。它同时是巡检的出发点，
    两条自动路线也从这里出发、回到这里，所以不要改出生点。odom 和 map 坐标系的原点仍是厂房中心。
  - 启动后终端里会自动做一次体检，看到“体检通过”才能动车。
  - 首次启动 Gazebo 要加载世界，create 会打印几行 Requesting list of world names，属于正常现象。
  - 在这个终端按 Ctrl-C 停掉全部（Gazebo、SLAM、RViz）。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

HEADLESS=false
USE_RVIZ=true
SIM_ONLY=false
LAUNCH_ARGS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS=true; shift ;;
    --no-rviz) USE_RVIZ=false; shift ;;
    --sim-only) SIM_ONLY=true; shift ;;
    --) shift; LAUNCH_ARGS=("$@"); break ;;
    *) go2_reject_argument "$1" ;;
  esac
done

go2_load_env
go2_require_no_leftovers

LAUNCH=mapping.launch.py
CONTENT='Gazebo + Go2 + slam_toolbox + RViz + 自动体检'
if [ "$SIM_ONLY" = true ]; then
  LAUNCH=sim.launch.py
  CONTENT='Gazebo + Go2（不含 SLAM / RViz）'
  USE_RVIZ=false
fi
GZ_GUI_TEXT=开
RVIZ_TEXT=关
if [ "$HEADLESS" = true ]; then GZ_GUI_TEXT=关; fi
if [ "$USE_RVIZ" = true ]; then RVIZ_TEXT=开; fi

printf 'Go2 厂房建图 · T1\n'
printf '  世界        20 m × 15 m 对称厂房（factory_20x15），Go2 出生在东门北侧墙边的充电点 (%s, %s)\n' \
  "$(go2_dock_value x)" "$(go2_dock_value y)"
printf '  启动内容    %s\n' "$CONTENT"
printf '  Gazebo 界面 %s     RViz %s\n' "$GZ_GUI_TEXT" "$RVIZ_TEXT"
printf '  ROS_DOMAIN_ID=%s   GZ_PARTITION=%s   RMW=%s\n' \
  "$ROS_DOMAIN_ID" "$GZ_PARTITION" "$RMW_IMPLEMENTATION"
printf '\n'
printf '  看到“体检通过”再动车。其它终端先执行：\n'
printf '    source src/ros2_demo_go2_mapping/config/runtime.env\n'
printf '  在这个终端按 Ctrl-C 停止全部。\n\n'

if [ "$SIM_ONLY" = true ]; then
  exec ros2 launch ros2_demo_go2_mapping "$LAUNCH" "headless:=$HEADLESS" \
    ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
fi
exec ros2 launch ros2_demo_go2_mapping "$LAUNCH" "headless:=$HEADLESS" "use_rviz:=$USE_RVIZ" \
  ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
