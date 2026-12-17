#!/usr/bin/env bash
# 开工前自测：一条命令做完“残留进程检查 → 构建 → 本包测试 → 旧包回归 → 地图与巡检点检查、核心参数 → launch 与安装产物”。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh                  全套
  bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh --no-build       跳过构建，只跑检查
  bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh --skip-existing  不跑旧包的回归测试
  bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh --help

做什么（在哪执行都行）：
  1/6 检查有没有上一轮留下的 Gazebo / ROS 进程；Gazebo 运行时不能构建
  2/6 构建 ros2_demo_go2_patrol 和它依赖的包
  3/6 跑本包的全部测试：配置与巡检点、条件判定、图像保存、记录、巡检客户端（对着假的 Nav2）、
      体检、监控、launch 与脚本
  4/6 跑旧包的测试，确认没有被这次改动带坏
  5/6 用正式地图检查每个巡检点和充电点，并把地图、机器人、点位和核心参数打印出来
  6/6 检查两个 launch 的参数和安装产物

改过本包里任何文件之后都要重跑一遍。全部通过，最后会打印“自测通过”。
自测不启动 Gazebo，也不需要先开仿真。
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

go2_step '1/6 残留进程检查'
go2_load_env
go2_patrol_require_no_leftovers
go2_ok '没有上一轮留下的进程'

if [ "$DO_BUILD" -eq 1 ]; then
  go2_step '2/6 构建'
  (cd "$GO2_WS_ROOT" && colcon build --symlink-install --packages-up-to ros2_demo_go2_patrol) \
    || { go2_fail '构建失败：先看上面的报错，不要在构建失败的状态下继续'; exit 1; }
  go2_load_env
else
  go2_step '2/6 构建（已跳过）'
  go2_ok '按 --no-build 跳过'
fi

go2_step '3/6 本包测试'
(cd "$GO2_WS_ROOT" && python3 -m pytest "$GO2_PATROL_PKG_DIR/test" -q -p no:cacheprovider) \
  || { go2_fail '本包测试没过：修到全部通过再继续；单项可以用 pytest <文件> -q 单独跑'; exit 1; }

if [ "$DO_EXISTING" -eq 1 ]; then
  go2_step '4/6 旧包回归测试'
  (cd "$GO2_WS_ROOT" && python3 -m pytest \
      "$GO2_WS_ROOT/src/ros2_demo_patrol/test" \
      "$GO2_WS_ROOT/src/ros2_demo_go2_mapping/test" \
      "$GO2_WS_ROOT/src/ros2_demo_description/test" \
      "$GO2_WS_ROOT/src/ros2_demo_mapping/test" -q -p no:cacheprovider) \
    || { go2_fail '旧包测试没过：这次改动可能带坏了 ros2_demo_patrol、ros2_demo_go2_mapping、ros2_demo_description 或 ros2_demo_mapping'; exit 1; }
else
  go2_step '4/6 旧包回归测试（已跳过）'
  go2_ok '按 --skip-existing 跳过'
fi

go2_step '5/6 地图、巡检点与核心参数'
if [ ! -f "$GO2_TOOLS_DIR/map_check.py" ]; then
  go2_fail '仓库里找不到复用的工具 tools/map_check.py'
  exit 1
fi
if [ ! -f "$GO2_PATROL_MAP" ] || [ ! -f "${GO2_PATROL_MAP%.yaml}.pgm" ]; then
  go2_fail "找不到正式地图或它的 pgm：$GO2_PATROL_MAP"
  go2_fail '先按 docs/mapping/mapping.md 建图并转正，再回来跑自测'
  exit 1
fi
python3 "$GO2_TOOLS_DIR/map_check.py" "$GO2_PATROL_MAP" --waypoints "$GO2_PATROL_CONFIG" \
  || { go2_fail '巡检点检查没过：看上面标成 NOT_FREE / OUT_OF_MAP / WARN 的点位，回到配置里挪点'; exit 1; }
printf '\n'
python3 -m ros2_demo_go2_patrol.config_summary "$GO2_PATROL_CONFIG" \
  || { go2_fail '读取巡检配置失败：看上面的原因'; exit 1; }

go2_step '6/6 launch 参数与安装产物'
for launch in navigation patrol; do
  ros2 launch ros2_demo_go2_patrol "$launch.launch.py" --show-args >/dev/null \
    || { go2_fail "ros2 launch ros2_demo_go2_patrol $launch.launch.py --show-args 没通过"; exit 1; }
  go2_ok "launch/$launch.launch.py 参数可读"
done
SHARE="$GO2_WS_ROOT/install/ros2_demo_go2_patrol/share/ros2_demo_go2_patrol"
for rel in launch/navigation.launch.py launch/patrol.launch.py config/go2_factory_20x15.yaml rviz/patrol.rviz; do
  if [ ! -f "$SHARE/$rel" ]; then
    go2_fail "安装产物缺少 ${rel}：重新执行 00_selftest.sh（不要带 --no-build）"
    exit 1
  fi
done
go2_ok '安装产物齐全'
for exe in go2_patrol_client go2_patrol_preflight go2_patrol_monitor go2_patrol_config_summary; do
  if [ ! -f "$GO2_WS_ROOT/install/ros2_demo_go2_patrol/lib/ros2_demo_go2_patrol/$exe" ]; then
    go2_fail "找不到可执行程序 $exe：重新执行 00_selftest.sh（不要带 --no-build）"
    exit 1
  fi
done
go2_ok '四个可执行程序都已安装'
for pkg in ros2_demo_go2_mapping ros2_demo_patrol ros2_demo_navigation; do
  ros2 pkg prefix "$pkg" >/dev/null 2>&1 \
    || { go2_fail "找不到 $pkg：巡检依赖它（Go2 仿真、配置解析、Nav2 参数），必须先构建"; exit 1; }
done
if [ ! -f "$GO2_PATROL_MAP" ] || [ ! -f "${GO2_PATROL_MAP%.yaml}.pgm" ]; then
  go2_fail "找不到正式地图或它的 pgm：$GO2_PATROL_MAP"
  go2_fail '先按 docs/mapping/mapping.md 建图并转正，再回来跑自测'
  exit 1
fi
go2_ok '依赖的包、工具和正式地图都在'

printf '\n'
go2_ok "自测通过。下一步：开 T1 终端运行 bash src/ros2_demo_go2_patrol/scripts/01_start_sim.sh"
