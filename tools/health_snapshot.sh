#!/usr/bin/env bash
# 一次性的 ROS 2 / Nav2 健康快照。
#
# 用法（先 source ROS 和工作空间）：
#   bash tools/health_snapshot.sh
#   bash tools/health_snapshot.sh /scan /odom /cmd_vel
#
# 说明：
#   - 只读，不发任何控制指令。
#   - 生命周期节点不存在时会打印 (not running)，这是正常的分阶段状态。
#   - 频率采样默认 3 秒；/map 单独采 6 秒，因为 SLAM 的 map_update_interval=5s。

set -u

if ! command -v ros2 >/dev/null 2>&1; then
  echo "找不到 ros2：请先 source ROS 2 和工作空间的 install/setup.zsh" >&2
  exit 1
fi

TOPICS=("$@")
if [ "${#TOPICS[@]}" -eq 0 ]; then
  TOPICS=(/scan /odom /tf /clock /cmd_vel)
fi

echo '=== nodes ==='
ros2 node list 2>/dev/null | sort || true

echo
echo '=== lifecycle ==='
for node in \
  /slam_toolbox \
  /map_server \
  /amcl \
  /controller_server \
  /smoother_server \
  /planner_server \
  /route_server \
  /behavior_server \
  /bt_navigator \
  /waypoint_follower \
  /velocity_smoother \
  /collision_monitor \
  /docking_server
do
  printf '  %-24s ' "$node"
  ros2 lifecycle get "$node" 2>/dev/null || echo '(not running)'
done

echo
echo '=== key topics ==='
ros2 topic list -t 2>/dev/null \
  | grep -E '^/(clock|scan|odom|tf|map|amcl_pose|particlecloud|plan|cmd_vel|patrol)' \
  || true

echo
echo '=== use_sim_time ==='
for node in /slam_toolbox /map_server /amcl /controller_server; do
  printf '  %-24s ' "$node"
  ros2 param get "$node" use_sim_time 2>/dev/null || echo '(not running)'
done

rate_of() {
  local topic="$1"
  local seconds="$2"
  local log
  log="$(mktemp "${TMPDIR:-/tmp}/health_hz.XXXXXX")"
  ros2 topic hz "$topic" >"$log" 2>&1 &
  local pid=$!
  sleep "$seconds"
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  local line
  line="$(grep -E 'average rate' "$log" | tail -n 1)"
  if [ -n "$line" ]; then
    printf '  %-24s %s\n' "$topic" "$line"
  else
    printf '  %-24s (no data in %ss)\n' "$topic" "$seconds"
  fi
  rm -f "$log"
}

echo
echo '=== rates ==='
for topic in "${TOPICS[@]}"; do
  if [ "$topic" = '/map' ]; then
    rate_of "$topic" 6
  else
    rate_of "$topic" 3
  fi
done
