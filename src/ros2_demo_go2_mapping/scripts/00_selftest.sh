#!/usr/bin/env bash
# 开工前自测：一条命令做完“残留进程检查 → 构建 → 本包测试 → 旧包回归 → launch 参数检查”。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh                  全套
  bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh --no-build       跳过构建，只跑测试
  bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh --skip-existing  不跑旧包的回归测试
  bash src/ros2_demo_go2_mapping/scripts/00_selftest.sh --help

做什么（在哪执行都行）：
  1/5 检查有没有上一轮留下的 Gazebo / ROS 进程；Gazebo 运行时不能构建
  2/5 构建 ros2_demo_go2_mapping 和它依赖的 ros2_demo_description、ros2_demo_mapping
  3/5 跑本包的全部测试：厂房布局、Go2 模型、体检节点、地图转正、脚本
  4/5 跑旧包的测试，确认没有被这次改动带坏
  5/5 检查三个 launch 的参数和安装产物

改过本包里任何文件之后都要重跑一遍。全部通过，最后会打印“自测通过”。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

DO_BUILD=1
DO_EXISTING=1
for arg in "$@"; do
  case "$arg" in
    --no-build) DO_BUILD=0 ;;
    --skip-existing) DO_EXISTING=0 ;;
    *) go2_reject_argument "$arg" ;;
  esac
done

go2_step '1/5 残留进程检查'
go2_load_env
go2_require_no_leftovers
go2_ok '没有上一轮留下的进程'

if [ "$DO_BUILD" -eq 1 ]; then
  go2_step '2/5 构建'
  (cd "$GO2_WS_ROOT" && colcon build --symlink-install --packages-up-to ros2_demo_go2_mapping) \
    || { go2_fail '构建失败：先看上面的报错，不要在构建失败的状态下继续'; exit 1; }
  go2_load_env
else
  go2_step '2/5 构建（已跳过）'
  go2_ok '按 --no-build 跳过'
fi

go2_step '3/5 本包测试'
(cd "$GO2_WS_ROOT" && python3 -m pytest "$GO2_PKG_DIR/test" -q -p no:cacheprovider) \
  || { go2_fail '本包测试没过：修到全部通过再继续；单项可以用 pytest <文件> -q 单独跑'; exit 1; }

if [ "$DO_EXISTING" -eq 1 ]; then
  go2_step '4/5 旧包回归测试'
  (cd "$GO2_WS_ROOT" && python3 -m pytest \
      "$GO2_WS_ROOT/src/ros2_demo_description/test" \
      "$GO2_WS_ROOT/src/ros2_demo_mapping/test" -q -p no:cacheprovider) \
    || { go2_fail '旧包测试没过：这次改动可能带坏了 ros2_demo_description 或 ros2_demo_mapping'; exit 1; }
else
  go2_step '4/5 旧包回归测试（已跳过）'
  go2_ok '按 --skip-existing 跳过'
fi

go2_step '5/5 launch 参数与安装产物'
for launch in sim slam mapping; do
  ros2 launch ros2_demo_go2_mapping "$launch.launch.py" --show-args >/dev/null \
    || { go2_fail "ros2 launch ros2_demo_go2_mapping $launch.launch.py --show-args 没通过"; exit 1; }
  go2_ok "launch/$launch.launch.py 参数可读"
done
SHARE="$GO2_WS_ROOT/install/ros2_demo_go2_mapping/share/ros2_demo_go2_mapping"
for rel in worlds/factory_20x15.sdf.xacro worlds/factory_20x15_dock.xacro urdf/go2_mapping.urdf.xacro \
           config/go2_bridge.yaml config/slam_params.yaml config/runtime.env config/dock.yaml \
           config/route_factory_20x15.yaml config/route_factory_20x15_inner.yaml rviz/mapping.rviz; do
  if [ ! -f "$SHARE/$rel" ]; then
    go2_fail "安装产物缺少 ${rel}：重新执行 00_selftest.sh（不要带 --no-build）"
    exit 1
  fi
done
go2_ok '安装产物齐全'
for tool in tools/drive_factory_loop.py tools/map_check.py tools/health_snapshot.sh; do
  if [ ! -f "$GO2_WS_ROOT/$tool" ]; then
    go2_fail "仓库里找不到复用的工具 $tool"
    exit 1
  fi
done
ros2 pkg prefix ros2_demo_description >/dev/null 2>&1 \
  || { go2_fail '找不到 ros2_demo_description：Go2 模型在它里面，必须先构建'; exit 1; }
ros2 pkg prefix ros2_demo_mapping >/dev/null 2>&1 \
  || { go2_fail '找不到 ros2_demo_mapping：方向键遥控 teleop_arrow 在它里面，必须先构建'; exit 1; }
go2_ok '依赖的包和工具都在'

printf '\n'
go2_ok '自测通过。下一步：开 T1 终端运行 bash src/ros2_demo_go2_mapping/scripts/01_start_sim.sh'
