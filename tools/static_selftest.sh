#!/usr/bin/env bash
# 不启动 Gazebo 的静态自测：
#   1. colcon build
#   2. xacro 展开厂房世界 + gz sdf -k
#   3. Python 语法检查 + map_check 单元测试
#   4. 三个 launch 的 --show-args
#
# 用法：
#   bash tools/static_selftest.sh
#
# 运行前请先停掉 Gazebo / Nav2；colcon build 会替换 install/。

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

# 必须用 bash 的 setup.bash 设置 PYTHONPATH。
# 如果只 source 了 setup.zsh（例如在 zsh 里跑过），PYTHONPATH 可能为空，
# colcon 会报 ModuleNotFoundError: No module named 'ament_package'。
if [ -f /opt/homebrew/opt/ros2-jazzy/setup.bash ]; then
  # setup.bash 里有未定义变量，set -u 会让它直接退出。
  set +u
  # shellcheck disable=SC1091
  source /opt/homebrew/opt/ros2-jazzy/setup.bash
  set -u
elif ! command -v ros2 >/dev/null 2>&1; then
  echo "找不到 ros2：请先 source /opt/homebrew/opt/ros2-jazzy/setup.bash" >&2
  exit 1
fi

if pgrep -f 'gz sim' >/dev/null 2>&1; then
  echo "检测到 Gazebo 正在运行：请先停掉再构建，否则 install/ 会被替换。" >&2
  exit 1
fi

echo '=== 1/4 colcon build ==='
colcon build --symlink-install

set +u
# shellcheck disable=SC1091
source install/setup.bash
set -u

echo
echo '=== 2/4 xacro + gz sdf -k ==='
WORLD="$ROOT/src/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro"
TMP_SDF="$(mktemp "${TMPDIR:-/tmp}/factory_12x10.XXXXXX")"
xacro "$WORLD" headless:=true > "$TMP_SDF"
gz sdf -k "$TMP_SDF"
echo "world ok: $WORLD"
rm -f "$TMP_SDF"

echo
echo '=== 3/4 Python 语法 + map_check 单元测试 ==='
python3 -m py_compile \
  tools/map_check.py \
  tools/scan_health.py \
  tools/drive_factory_loop.py \
  tools/test_map_check.py \
  src/ros2_demo_bringup/launch/tb3_gazebo.launch.py \
  src/ros2_demo_bringup/launch/tb3_navigation.launch.py \
  src/ros2_demo_bringup/launch/tb3_nav2.launch.py
python3 -m pytest -q -p no:cacheprovider tools/test_map_check.py

echo
echo '=== 4/4 launch --show-args ==='
ros2 launch ros2_demo_bringup tb3_gazebo.launch.py --show-args >/dev/null
ros2 launch ros2_demo_bringup tb3_navigation.launch.py --show-args >/dev/null
ros2 launch ros2_demo_bringup tb3_nav2.launch.py --show-args >/dev/null
echo 'launch args ok'

echo
echo '=== install 产物 ==='
test -f install/ros2_demo_bringup/share/ros2_demo_bringup/worlds/factory_12x10.sdf.xacro
test -f install/ros2_demo_patrol/share/ros2_demo_patrol/config/factory_points.yaml
echo 'install ok'

echo
echo '静态自测通过。'
