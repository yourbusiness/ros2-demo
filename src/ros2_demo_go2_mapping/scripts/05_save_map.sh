#!/usr/bin/env bash
# 存候选地图并自动检查；人工验收通过后转正（替换正式地图，旧图自动备份）；也能回退、列出。
# 详细用法见 --help。
set -euo pipefail

GO2_USAGE=$(cat <<'EOF'
用法：
  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh                      存候选地图并自动检查
  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --list               列出正式地图状态、候选、备份
  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --promote [时间戳]    转正：默认取最新的一份候选
  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --rollback <时间戳>   回退到某一份备份
  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --help

顺序：
  1. 走图结束后先不带参数跑一次：先体检，再存到 candidates/<时间戳>/，并用 tools/map_check.py 检查文件。
  2. 打开 candidates/<时间戳>/factory_20x15.pgm 人工验收（白 = 空闲，黑 = 障碍，灰 = 未知）。
  3. 验收没问题再 --promote 转正；有问题回到走图那一步重走，再存一份新的候选。

存图前会先做一遍体检（和 02_pre_drive_check.sh 相同的 7 项）。SLAM 还没出图就去存，map_saver 会直接崩溃，
所以体检不通过时脚本会带着原因退出，不会去存。

产物（都在本包的 maps/ 下）：
  候选  candidates/<时间戳>/factory_20x15.pgm + .yaml
  正式  factory_20x15.pgm + .yaml
  备份  backup/<时间戳>/factory_20x15.pgm + .yaml     转正时被替换下来的旧图

候选地图是直接用最终文件名保存的，不要改它的文件名：YAML 里记着 pgm 的名字，改名后 map_server 加载失败。
--list / --promote / --rollback 只做文件操作，仿真停了也能用。
EOF
)

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
go2_handle_help "$@"

MODE=save
STAMP=''
while [ "$#" -gt 0 ]; do
  case "$1" in
    --list) MODE=list; shift ;;
    --promote) MODE=promote; shift ;;
    --rollback) MODE=rollback; shift ;;
    -*) go2_reject_argument "$1" ;;
    *) STAMP="$1"; shift ;;
  esac
done

case "$MODE" in
  list) if [ -n "$STAMP" ]; then go2_reject_argument "${STAMP}（--list 不带时间戳）"; fi ;;
  save) if [ -n "$STAMP" ]; then go2_reject_argument "${STAMP}（要转正请写 --promote ${STAMP}）"; fi ;;
  rollback) if [ -z "$STAMP" ]; then go2_reject_argument '--rollback 后面要跟备份的时间戳（先用 --list 查看）'; fi ;;
esac

go2_load_env

# ---------- 只做文件操作的三种模式 ----------
if [ "$MODE" != save ]; then
  ARGS=("$MODE" --maps-dir "$GO2_MAPS_DIR" --name "$GO2_MAP_NAME")
  case "$MODE" in
    promote) if [ -n "$STAMP" ]; then ARGS+=(--candidate "$STAMP"); fi ;;
    rollback) ARGS+=(--to "$STAMP") ;;
  esac
  python3 -m ros2_demo_go2_mapping.map_promote "${ARGS[@]}"
  exit $?
fi

# ---------- 存候选地图 ----------
go2_require_sim
go2_require_no_driver '等它结束（或在那个终端按空格停车、Ctrl-C 退出）再来存图'

go2_step '存图前体检'
# SLAM 还没出图就去存，map_saver_cli 会段错误；先确认 7 项都正常
ros2 run ros2_demo_go2_mapping pre_drive_check --timeout "${GO2_SAVE_CHECK_TIMEOUT:-30}" || {
  go2_fail '体检没过，没有存图。按上面 [FAIL] 行里的提示排查后再重跑'
  exit 1
}

STAMP="$(date +%Y%m%d_%H%M%S)"
CANDIDATE_DIR="$GO2_MAPS_DIR/candidates/$STAMP"
CANDIDATE="$CANDIDATE_DIR/$GO2_MAP_NAME"

printf '存候选地图\n'
printf '  机器人已停稳。/map 每 5 秒才更新一次，先等 8 秒让最后一帧扫描进入地图…\n'
sleep 8

mkdir -p "$CANDIDATE_DIR"
# 必须直接用最终文件名保存：map_saver_cli 会把保存时的文件名写进 YAML 的 image:
ros2 run nav2_map_server map_saver_cli -f "$CANDIDATE" || {
  rmdir "$CANDIDATE_DIR" 2>/dev/null || true
  go2_fail '保存失败：确认 T1 还在运行，并且体检里的“地图”一项是通过的'
  exit 1
}
printf '\n'
ls -lh "$CANDIDATE_DIR"
printf '\n'
cat "$CANDIDATE.yaml"
printf '\n\n'

if python3 "$GO2_TOOLS_DIR/map_check.py" "$CANDIDATE.yaml"; then
  printf '\n'
  go2_ok "候选地图已保存并通过文件检查：$CANDIDATE_DIR"
else
  printf '\n'
  go2_fail 'map_check 没通过：这张图不能用，回到走图那一步重来'
  exit 1
fi

printf '\n'
printf '接下来人工验收（用图片查看器打开 %s.pgm）：\n' "$GO2_MAP_NAME"
printf '  [ ] 外墙封闭成一圈；东、西两面正中各有一段凹进去的大门，两侧各一个小凸起（导轨）\n'
printf '  [ ] 主干道从西门贯通到东门，没有被断开；四周外圈通道连通\n'
printf '  [ ] 6 台设备、4 排货架、6 排办公桌椅的位置左右、上下对称；小物品贴在墙边或设备旁\n'
printf '  [ ] 走过的地方墙线没有明显重影；没有大片本该能到、却还是灰色的区域\n'
printf '\n'
printf '都符合就转正：\n'
printf '  bash src/ros2_demo_go2_mapping/scripts/05_save_map.sh --promote %s\n' "$STAMP"
printf '\n'
