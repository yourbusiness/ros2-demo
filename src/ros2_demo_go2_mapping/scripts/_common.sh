# 被 scripts/ 下的 bash 脚本 source 的公共函数。不要直接运行，也不要给它加执行权限。
# （zsh 终端只需要 source config/runtime.env，用不到这个文件。）
#
# 调用方约定：先 `set -euo pipefail`，再 source 本文件，定义 GO2_USAGE，调用 go2_handle_help "$@"，
# 解析完参数后调用 go2_load_env。只兼容 macOS 自带的 bash 3.2，不要用关联数组、mapfile、${var,,}。
# bash 3.2 在 UTF-8 区域下会把紧跟变量名的中文字符算进变量名：变量后面挨着中文时必须写 ${var}。

GO2_PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GO2_WS_ROOT="$(cd "$GO2_PKG_DIR/../.." && pwd)"   # src/<包> 的上两级就是仓库根目录
GO2_SCRIPTS_DIR="$GO2_PKG_DIR/scripts"
GO2_TOOLS_DIR="$GO2_WS_ROOT/tools"
GO2_BAGS_DIR="${GO2_MAPPING_BAGS_DIR:-$GO2_WS_ROOT/bags}"

# ---------- 场地配置（site） ----------
# 扁平 YAML，直接用 awk 读，--help 和没有 ROS 的环境也能用。默认 Go2 仿真场地。
GO2_SITE="${ROS2_DEMO_SITE:-}"
GO2_SITE_ERROR=''
if [ -n "$GO2_SITE" ]; then
  case "$GO2_SITE" in
    /*) ;;
    *) if [ -f "$GO2_SITE" ]; then
         GO2_SITE="$(cd "$(dirname "$GO2_SITE")" && pwd)/$(basename "$GO2_SITE")"
       elif [ -f "$GO2_WS_ROOT/$GO2_SITE" ]; then
         GO2_SITE="$GO2_WS_ROOT/$GO2_SITE"
       elif [ -f "$GO2_WS_ROOT/src/ros2_demo_robot_profile/config/sites/$GO2_SITE.yaml" ]; then
         GO2_SITE="$GO2_WS_ROOT/src/ros2_demo_robot_profile/config/sites/$GO2_SITE.yaml"
       fi ;;
  esac
  if [ ! -f "$GO2_SITE" ]; then
    GO2_SITE_ERROR="找不到场地配置：${ROS2_DEMO_SITE}（路径或配置名都试过了）"
    GO2_SITE=''
  fi
else
  if [ -f "$GO2_WS_ROOT/src/ros2_demo_robot_profile/config/sites/go2_factory_20x15_sim.yaml" ]; then
    GO2_SITE="$GO2_WS_ROOT/src/ros2_demo_robot_profile/config/sites/go2_factory_20x15_sim.yaml"
  fi
fi
if [ -n "$GO2_SITE" ] && [ ! -f "$GO2_SITE" ]; then
  GO2_SITE=''
fi

# 读场地配置的一个顶层键：去掉首尾引号，没有就输出空串
go2_site_value() {
  [ -n "${GO2_SITE:-}" ] && [ -f "$GO2_SITE" ] || return 0
  awk -F': ' -v key="$1" '$1 == key {sub(/^[^:]*: /, ""); print; exit}' "$GO2_SITE" \
    | sed "s/^['\"]//; s/['\"]$//"
}

# 场地配置里的相对路径按仓库根目录解析成绝对路径
go2_site_path() {
  local value="$1"
  [ -n "$value" ] || return 0
  case "$value" in
    /*) printf '%s' "$value" ;;
    *) printf '%s/%s' "$GO2_WS_ROOT" "$value" ;;
  esac
}

# 从机器人配置读一个字段（如 topics.scan、sensors.require_clock）；没设 ROS2_DEMO_PROFILE 时输出空。
# 只在 go2_load_env 之后调用。
go2_profile_value() {
  local key="$1"
  [ -n "${ROS2_DEMO_PROFILE:-}" ] || return 0
  python3 - "$ROS2_DEMO_PROFILE" "$key" <<'PY'
import sys
from ros2_demo_robot_profile.robot_profile import resolve_robot_profile

profile = resolve_robot_profile(sys.argv[1])
value = profile
for part in sys.argv[2].split('.'):
    value = getattr(value, part)
if isinstance(value, bool):
    print('true' if value else 'false')
elif isinstance(value, (tuple, list)):
    print(' '.join(str(item) for item in value))
elif value is not None:
    print(value)
PY
}

# 默认 Go2 仿真路径：没有 site（或 site 字段为空）时退回老路径
GO2_SITE_MODE="${GO2_SITE_MODE:-$(go2_site_value mode)}"
GO2_RUNTIME_PATTERN="${GO2_RUNTIME_PATTERN:-$(go2_site_value runtime_pattern)}"

_SITE_MAP="$(go2_site_path "$(go2_site_value map_yaml)")"
_SITE_DOCK="$(go2_site_path "$(go2_site_value dock_yaml)")"
_SITE_RUNTIME_ENV="$(go2_site_path "$(go2_site_value runtime_env)")"

GO2_MAP_NAME="${GO2_MAPPING_MAP_NAME:-}"
if [ -z "$GO2_MAP_NAME" ]; then
  if [ -n "$_SITE_MAP" ]; then
    GO2_MAP_NAME="$(basename "$_SITE_MAP" .yaml)"
  else
    GO2_MAP_NAME='factory_20x15'
  fi
fi
GO2_MAPS_DIR="${GO2_MAPPING_MAPS_DIR:-}"
if [ -z "$GO2_MAPS_DIR" ]; then
  if [ -n "$_SITE_MAP" ]; then
    GO2_MAPS_DIR="$(dirname "$_SITE_MAP")"
  else
    GO2_MAPS_DIR="$GO2_PKG_DIR/maps"
  fi
fi
GO2_BAGS_DIR="${GO2_MAPPING_BAGS_DIR:-$GO2_WS_ROOT/bags}"
GO2_DOCK_YAML="${GO2_DOCK_YAML:-$_SITE_DOCK}"
if [ -z "$GO2_DOCK_YAML" ]; then
  GO2_DOCK_YAML="$GO2_PKG_DIR/config/dock.yaml"
fi
if [ -n "$GO2_SITE" ]; then
  GO2_ROUTE_AUTO="${GO2_ROUTE_AUTO:-$(go2_site_path "$(go2_site_value auto_route)")}"
  GO2_ROUTE_INNER="${GO2_ROUTE_INNER:-$(go2_site_path "$(go2_site_value inner_route)")}"
else
  GO2_ROUTE_AUTO="${GO2_ROUTE_AUTO:-$GO2_PKG_DIR/config/route_factory_20x15.yaml}"
  GO2_ROUTE_INNER="${GO2_ROUTE_INNER:-$GO2_PKG_DIR/config/route_factory_20x15_inner.yaml}"
fi

# 算作“残留进程”的命令行：建图用到的 Gazebo、桥接、SLAM、RViz、launch 外壳、录包、遥控
GO2_LEFTOVER_PATTERN='gz sim|slam_toolbox|rviz2|parameter_bridge|ros_gz|robot_state_publisher|ros2 launch|ros2 bag|teleop_arrow|drive_factory_loop|pre_drive_check|tf2_echo|ros2 topic'
GO2_DRIVER_PATTERN='drive_factory_loop|teleop_arrow'

# ---------- 输出 ----------
go2_ok()   { printf '  [OK]   %s\n' "$*"; }
go2_warn() { printf '  [WARN] %s\n' "$*"; }
go2_fail() { printf '  [FAIL] %s\n' "$*" >&2; }
go2_step() { printf '\n==> %s\n' "$*"; }

# ---------- 参数 ----------
# 各脚本把用法写进 GO2_USAGE 后调用它：参数里有 -h / --help 就打印用法并正常退出，不碰 ROS
go2_handle_help() {
  local arg
  for arg in "$@"; do
    case "$arg" in
      -h|--help) printf '%s\n' "$GO2_USAGE"; exit 0 ;;
    esac
  done
  return 0
}

go2_reject_argument() {
  go2_fail "不认识的参数：$1"
  printf '%s\n' "$GO2_USAGE" >&2
  exit 2
}

# 出生点（充电点）的 x / y / yaw，给脚本的提示文字用。launch 的默认值由 dock_pose.py 从同一个文件读。
# 这里只用 awk 取三个平铺的键：--help 要在没有 ROS、PATH 里没有 PyYAML 的环境下也能跑。
go2_dock_value() { awk -F': ' -v key="$1" '$1 == key {print $2; exit}' "$GO2_DOCK_YAML"; }

# ---------- 环境 ----------
# 加载 runtime.env（场地可指定自己的，如实机 Humble 模板）：ROS 2 + 工作空间 + 本项目私有 domain
go2_load_env() {
  local nounset=0 status=0 runtime_env="${_SITE_RUNTIME_ENV:-$GO2_PKG_DIR/config/runtime.env}"
  if [ -n "${GO2_SITE_ERROR:-}" ]; then
    go2_fail "$GO2_SITE_ERROR"
    return 1
  fi
  case "$-" in *u*) nounset=1 ;; esac
  set +u
  GO2_MAPPING_WS_ROOT="$GO2_WS_ROOT"
  export GO2_MAPPING_WS_ROOT
  export ROS2_DEMO_WS_ROOT="$GO2_WS_ROOT"
  if [ -n "$GO2_SITE" ]; then
    export ROS2_DEMO_SITE="$GO2_SITE"
  fi
  local site_profile
  site_profile="$(go2_site_value robot_profile)"
  if [ -n "$site_profile" ]; then
    case "$site_profile" in
      /*) ;;
      *) if [ -f "$GO2_WS_ROOT/$site_profile" ]; then
           site_profile="$GO2_WS_ROOT/$site_profile"
         fi ;;
    esac
    if [ -z "${ROS2_DEMO_PROFILE:-}" ]; then
      export ROS2_DEMO_PROFILE="$site_profile"
    fi
  fi
  # shellcheck disable=SC1090
  source "$runtime_env" || status=$?
  if [ "$nounset" -eq 1 ]; then set -u; fi
  if [ "$status" -ne 0 ]; then
    go2_fail "加载运行环境失败（exit=${status}）。看上面 runtime.env 打印的原因"
    return 1
  fi
  if ! command -v ros2 >/dev/null 2>&1; then
    go2_fail "找不到 ros2 命令：检查 runtime.env 顶部的 ROS_SETUP_BASH"
    return 1
  fi
  return 0
}

# ---------- 进程 ----------
# 把命令行匹配 PATTERN 的进程写进全局变量 GO2_PROCESS_LINES（一行一个，“PID 命令行”），不打印。
# 排除脚本自己和它的祖先进程：启动脚本的那个外壳的命令行里可能带着同样的关键词。
go2_matching_processes() {
  local pattern="$1" line pid ppid ancestors=' '
  pid=$$
  while [ "$pid" -gt 1 ]; do
    ppid="$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d '[:space:]')"
    case "$ancestors" in *" $ppid "*) break ;; esac
    [ -n "$ppid" ] || break
    ancestors="$ancestors$ppid "
    pid="$ppid"
  done
  GO2_PROCESS_LINES=''
  while IFS= read -r line; do
    [ -n "$line" ] || continue
    pid="${line%%[[:space:]]*}"
    case "$ancestors" in *" $pid ") continue ;; esac
    GO2_PROCESS_LINES="${GO2_PROCESS_LINES}${line}"$'\n'
  done < <(pgrep -fl "$pattern" 2>/dev/null || true)
  return 0
}

go2_list_leftovers() {
  go2_matching_processes "$GO2_LEFTOVER_PATTERN"
}

go2_print_processes() {
  if [ -n "$GO2_PROCESS_LINES" ]; then
    printf '%s\n' "$GO2_PROCESS_LINES"
  fi
  return 0
}

# 上一轮的进程还在就报错退出（Gazebo 运行时不能构建，也不能同时起两个）
go2_require_no_leftovers() {
  go2_list_leftovers
  if [ -n "$GO2_PROCESS_LINES" ]; then
    go2_fail "上一轮的进程还在（PID 命令行）："
    go2_print_processes | sed 's/^/         /'
    go2_fail "先停掉再继续："
    go2_fail "  bash $GO2_SCRIPTS_DIR/07_cleanup.sh --kill"
    return 1
  fi
  return 0
}

# 检查机器人/仿真是否在跑：仿真看 site 的 runtime_pattern（默认 gz sim）；
# 实机 site 没配 runtime_pattern 时跳过，由后续体检确认话题/TF。
go2_require_sim() {
  local pattern="${GO2_RUNTIME_PATTERN:-}"
  if [ -z "$pattern" ]; then
    if [ "${GO2_SITE_MODE:-}" = real ]; then
      return 0
    fi
    pattern='gz sim'
  fi
  if ! pgrep -f "$pattern" >/dev/null 2>&1; then
    go2_fail "仿真没在跑。先开 T1 终端运行："
    go2_fail "  bash $GO2_SCRIPTS_DIR/01_start_sim.sh"
    return 1
  fi
  return 0
}

# 遥控或自动路线还在发 /cmd_vel 时不允许做的事（存图、再开一个遥控）用它把关
go2_require_no_driver() {
  go2_matching_processes "$GO2_DRIVER_PATTERN"
  if [ -n "$GO2_PROCESS_LINES" ]; then
    go2_fail "遥控或自动路线还在运行（PID 命令行）："
    go2_print_processes | sed 's/^/         /'
    go2_fail "  $*"
    return 1
  fi
  return 0
}

go2_pids() {
  printf '%s' "$GO2_PROCESS_LINES" | awk 'NF {print $1}'
}

# 停掉 GO2_PROCESS_LINES 里的进程：先发 SIGINT（等同终端里的 Ctrl-C），
# 8 秒没退完再发 SIGTERM；$1 为 1 时最后对还活着的发 SIGKILL。结果写回 GO2_PROCESS_LINES。
go2_stop_processes() {
  local force="$1" pid waited
  [ -n "$GO2_PROCESS_LINES" ] || return 0
  for pid in $(go2_pids); do
    kill -INT "$pid" 2>/dev/null || true
  done
  waited=0
  while [ "$waited" -lt 8 ]; do
    sleep 1
    waited=$((waited + 1))
    go2_list_leftovers
    [ -n "$GO2_PROCESS_LINES" ] || return 0
  done
  go2_warn "发 SIGINT 后 8 秒还有进程没退，改发 SIGTERM："
  go2_print_processes | sed 's/^/         /'
  for pid in $(go2_pids); do
    kill -TERM "$pid" 2>/dev/null || true
  done
  waited=0
  while [ "$waited" -lt 5 ]; do
    sleep 1
    waited=$((waited + 1))
    go2_list_leftovers
    [ -n "$GO2_PROCESS_LINES" ] || return 0
  done
  if [ "$force" = 1 ]; then
    go2_warn "还有进程没退，发 SIGKILL："
    go2_print_processes | sed 's/^/         /'
    for pid in $(go2_pids); do
      kill -KILL "$pid" 2>/dev/null || true
    done
    sleep 1
    go2_list_leftovers
  fi
  return 0
}
