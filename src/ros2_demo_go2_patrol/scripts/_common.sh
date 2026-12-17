# 被 scripts/ 下的 bash 脚本 source 的公共部分。不要直接运行，也不要给它加执行权限。
#
# 环境、输出、进程管理的函数都在建图包的 scripts/_common.sh 里；这里先 source 它，再补巡检自己的东西。
# 调用方约定和建图包一样：先 `set -euo pipefail`，再 source 本文件，定义 GO2_USAGE，调用 go2_handle_help "$@"，
# 解析完参数后调用 go2_load_env。只兼容 macOS 自带的 bash 3.2，不要用关联数组、mapfile、${var,,}。
# bash 3.2 在 UTF-8 区域下会把紧跟变量名的中文字符算进变量名：变量后面挨着中文时必须写 ${var}。

GO2_PATROL_PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source "$GO2_PATROL_PKG_DIR/../ros2_demo_go2_mapping/scripts/_common.sh"

# 巡检客户端用这个变量解析配置里相对路径的 output_dir（结果默认写在仓库根目录的 patrol_results/）
GO2_PATROL_WS_ROOT="$GO2_WS_ROOT"
export GO2_PATROL_WS_ROOT

# 算作“残留进程”的命令行：在建图的基础上，加上 Nav2 各节点和巡检自己的节点。
# Nav2 写的是可执行文件在安装目录里的路径，避免误伤命令行里恰好带有这些词的别的程序。
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|go2_patrol_(client|preflight|monitor|config_summary)"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_map_server/map_server|nav2_amcl/amcl"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_controller/controller_server|nav2_smoother/smoother_server"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_planner/planner_server|nav2_route/route_server"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_behaviors/behavior_server|nav2_velocity_smoother/velocity_smoother"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_collision_monitor/collision_monitor|nav2_bt_navigator/bt_navigator"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_waypoint_follower/waypoint_follower|opennav_docking/opennav_docking"
GO2_LEFTOVER_PATTERN="${GO2_LEFTOVER_PATTERN}|nav2_lifecycle_manager/lifecycle_manager"

# 巡检配置/地图默认来自 site（ROS2_DEMO_SITE，默认 go2_factory_20x15_sim）；仍可用同名环境变量覆盖
GO2_PATROL_CONFIG="${GO2_PATROL_CONFIG:-$(go2_site_path "$(go2_site_value patrol_config)")}"
GO2_PATROL_CONFIG="${GO2_PATROL_CONFIG:-$GO2_PATROL_PKG_DIR/config/go2_factory_20x15.yaml}"
# 正式地图：建图包 maps/ 下已经转正的那一张（建图流程见 docs/mapping/mapping.md）
GO2_PATROL_MAP="${GO2_PATROL_MAP:-$(go2_site_path "$(go2_site_value map_yaml)")}"
GO2_PATROL_MAP="${GO2_PATROL_MAP:-$GO2_WS_ROOT/src/ros2_demo_go2_mapping/maps/factory_20x15.yaml}"
GO2_PATROL_BAGS_DIR="${GO2_PATROL_BAGS_DIR:-$GO2_WS_ROOT/bags}"

# 上一轮的进程还在就报错退出，并提示用本包的收尾脚本清理
go2_patrol_require_no_leftovers() {
  go2_list_leftovers
  if [ -n "$GO2_PROCESS_LINES" ]; then
    go2_fail "上一轮的进程还在（PID 命令行）："
    go2_print_processes | sed 's/^/         /'
    go2_fail "先停掉再继续："
    go2_fail "  bash $GO2_PATROL_PKG_DIR/scripts/05_cleanup.sh --kill"
    return 1
  fi
  return 0
}
