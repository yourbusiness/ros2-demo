#!/usr/bin/env bash
# T3：录 bag。必须在动车之前启动；Ctrl-C 停录后自动检查 bag 里各个话题的消息数。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh              录到 bags/go2_factory20x15_mapping_<时间戳>/
  bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh --name=试跑   录到 bags/go2_factory20x15_mapping_试跑_<时间戳>/
  bash src/ros2_demo_go2_mapping/scripts/03_record_bag.sh --help

做什么：
  录 /clock /scan /odom /tf /tf_static /map /cmd_vel /joint_states，时间戳避免覆盖旧 bag。
  按 Ctrl-C 停录后会自动执行 ros2 bag info，逐个话题检查消息数并给出结论。

这个终端在录包期间被占用；想同时看监控，另开一个终端跑 06_monitor.sh。
录进来的 /tf 含 SLAM 发的 map→odom：回放给新的 SLAM 之前要先停掉 SLAM。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

LABEL=''
for arg in "$@"; do
  case "$arg" in
    --name=*) LABEL="${arg#--name=}" ;;
    *) go2_reject_argument "$arg" ;;
  esac
done

go2_load_env
go2_require_sim

TOPIC_SCAN="$(go2_profile_value topics.scan)"; TOPIC_SCAN="${TOPIC_SCAN:-/scan}"
TOPIC_ODOM="$(go2_profile_value topics.odom)"; TOPIC_ODOM="${TOPIC_ODOM:-/odom}"
TOPIC_JOINTS="$(go2_profile_value topics.joints)"; TOPIC_JOINTS="${TOPIC_JOINTS:-/joint_states}"
TOPIC_CLOCK="$(go2_profile_value topics.clock)"; TOPIC_CLOCK="${TOPIC_CLOCK:-/clock}"
REQUIRE_CLOCK="$(go2_profile_value sensors.require_clock)"

mkdir -p "$GO2_BAGS_DIR"
BAG="$GO2_BAGS_DIR/go2_factory20x15_mapping${LABEL:+_$LABEL}_$(date +%Y%m%d_%H%M%S)"
REQUIRED_TOPICS="$TOPIC_SCAN $TOPIC_ODOM /tf"
OPTIONAL_TOPICS="/tf_static /map /cmd_vel $TOPIC_JOINTS"
if [ "$REQUIRE_CLOCK" != "false" ]; then
  OPTIONAL_TOPICS="$TOPIC_CLOCK $OPTIONAL_TOPICS"
fi

printf 'T3 录包：%s\n' "$BAG"
printf '  录 %s %s\n' "$REQUIRED_TOPICS" "$OPTIONAL_TOPICS"
printf '  这个终端保持不动；走图结束后在这里按 Ctrl-C 停录，会自动检查 bag。\n\n'

# 停录后的检查放在 EXIT trap 里：不管 ros2 bag 是正常退出还是被打断，都会执行到
on_exit() {
  local topic count failed=0
  printf '\n==> 检查 bag\n'
  if ! ros2 bag info "$BAG" >"$INFO_FILE" 2>&1; then
    cat "$INFO_FILE"
    go2_fail 'ros2 bag info 读不出这个 bag：录制可能没有正常结束'
    rm -f "$INFO_FILE"
    exit 1
  fi
  cat "$INFO_FILE"
  printf '\n'
  for topic in $REQUIRED_TOPICS; do
    count="$(bag_count "$topic")"
    if [ "$count" -gt 0 ] 2>/dev/null; then
      go2_ok "$topic 录到 $count 条"
    else
      go2_fail "$topic 一条都没录到：仿真或桥接当时没在跑？"
      failed=1
    fi
  done
  for topic in $OPTIONAL_TOPICS; do
    count="$(bag_count "$topic")"
    if [ "$count" -gt 0 ] 2>/dev/null; then
      printf '  [信息] %s 录到 %s 条\n' "$topic" "$count"
    else
      go2_warn "$topic 一条都没录到"
    fi
  done
  rm -f "$INFO_FILE"
  if [ "$failed" -eq 0 ]; then
    printf '\n'
    go2_ok "bag 可用：$BAG"
  else
    printf '\n'
    go2_fail 'bag 不完整，不能用来复盘'
    exit 1
  fi
}

# ros2 bag info 输出里一行是：Topic: /scan | Type: ... | Count: 1234 | Serialization Format: cdr
bag_count() {
  awk -F'Count: ' -v topic="Topic: $1 |" 'index($0, topic) && NF > 1 { gsub(/[^0-9]/, "", $2); print $2 }' "$INFO_FILE"
}

INFO_FILE="$(mktemp "${TMPDIR:-/tmp}/go2_bag_info.XXXXXX")"
trap on_exit EXIT

ros2 bag record -o "$BAG" $REQUIRED_TOPICS $OPTIONAL_TOPICS
