#!/usr/bin/env bash
# T4：录 bag（可选）。Ctrl-C 停录后自动检查 bag 里各个话题的消息数。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh                 录到 bags/go2_factory20x15_patrol_<时间戳>/
  bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh --with-camera   把相机图像也录进去
  bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh --name=试跑     录到 bags/go2_factory20x15_patrol_试跑_<时间戳>/
  bash src/ros2_demo_go2_patrol/scripts/04_record_bag.sh --help

录什么：
  一定录：/scan /odom /tf /amcl_pose /patrol/event
  有就录：/clock /tf_static /map /cmd_vel /joint_states /plan
  加 --with-camera 再录 /front_camera/image_raw。相机图像是 640×480、10 Hz，约 9 MB/s，
  一轮巡检下来有好几个 GB；每个巡检点拍下的照片已经单独存成 PNG（在结果目录的 images/ 里），所以默认不录。

什么时候开：在 T2 开始巡检之前开，这个终端在录包期间被占住。按 Ctrl-C 停录后会自动检查 bag。
录进来的 /tf 含 AMCL 发的 map→odom；回放给 SLAM 之前要先停掉 SLAM。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

WITH_CAMERA=0
LABEL=''
for arg in "$@"; do
  case "$arg" in
    --with-camera) WITH_CAMERA=1 ;;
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
TOPIC_CAMERA="$(go2_profile_value topics.camera)"; TOPIC_CAMERA="${TOPIC_CAMERA:-/front_camera/image_raw}"
REQUIRE_CLOCK="$(go2_profile_value sensors.require_clock)"

mkdir -p "$GO2_PATROL_BAGS_DIR"
BAG="$GO2_PATROL_BAGS_DIR/go2_factory20x15_patrol${LABEL:+_$LABEL}_$(date +%Y%m%d_%H%M%S)"
REQUIRED_TOPICS="$TOPIC_SCAN $TOPIC_ODOM /tf /amcl_pose /patrol/event"
OPTIONAL_TOPICS="/tf_static /map /cmd_vel $TOPIC_JOINTS /plan"
if [ "$REQUIRE_CLOCK" != "false" ]; then
  OPTIONAL_TOPICS="$TOPIC_CLOCK $OPTIONAL_TOPICS"
fi
if [ "$WITH_CAMERA" -eq 1 ]; then
  REQUIRED_TOPICS="$REQUIRED_TOPICS $TOPIC_CAMERA"
fi

printf 'T4 录包：%s\n' "$BAG"
printf '  一定录 %s\n' "$REQUIRED_TOPICS"
printf '  有就录 %s\n' "$OPTIONAL_TOPICS"
printf '  这个终端保持不动；巡检结束后在这里按 Ctrl-C 停录，会自动检查 bag。\n\n'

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
      go2_fail "$topic 一条都没录到：仿真、Nav2 或巡检当时没在跑？"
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

INFO_FILE="$(mktemp "${TMPDIR:-/tmp}/go2_patrol_bag_info.XXXXXX")"
trap on_exit EXIT

# shellcheck disable=SC2086
ros2 bag record -o "$BAG" --topics $REQUIRED_TOPICS $OPTIONAL_TOPICS
