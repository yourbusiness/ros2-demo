"""脚本的静态检查：语法、--help、参数校验，以及脚本之间约定好的东西。

不启动任何 ROS 节点，也不需要先开仿真。
"""
import os
from pathlib import Path
import re
import subprocess

PKG = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = PKG / 'scripts'
ENTRY_SCRIPTS = sorted(path for path in SCRIPTS_DIR.glob('*.sh') if path.name[:1].isdigit())
COMMON = SCRIPTS_DIR / '_common.sh'

# 没加载 ROS 时的环境：--help 必须在这样的环境里也能用
BARE_ENV = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'), 'HOME': str(Path.home()),
            'LANG': 'en_US.UTF-8'}


def run(script: Path, *args: str, env=None):
    return subprocess.run(['bash', str(script), *args], capture_output=True, text=True,
                          env=BARE_ENV if env is None else env, timeout=60)


def leftover_pattern() -> str:
    """取出 _common.sh 拼好的残留进程规则。"""
    result = subprocess.run(
        ['bash', '-c', 'GO2_USAGE=x; source "$1"; printf "%s" "$GO2_LEFTOVER_PATTERN"', 'bash', str(COMMON)],
        capture_output=True, text=True, env=BARE_ENV, timeout=60)
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_all_entry_scripts_are_present():
    assert [path.name for path in ENTRY_SCRIPTS] == [
        '00_selftest.sh', '01_start_sim.sh', '02_run_patrol.sh',
        '03_monitor.sh', '04_record_bag.sh', '05_cleanup.sh']


def test_every_script_passes_the_bash_syntax_check():
    for script in sorted(SCRIPTS_DIR.glob('*.sh')):
        result = subprocess.run(['bash', '-n', str(script)], capture_output=True, text=True, timeout=60)
        assert result.returncode == 0, f'{script.name}: {result.stderr}'


def test_help_works_without_ros_and_exits_cleanly():
    for script in ENTRY_SCRIPTS:
        result = run(script, '--help')
        assert result.returncode == 0, (script.name, result.stderr)
        assert result.stdout.startswith('用法：'), script.name
        assert result.stderr == '', (script.name, result.stderr)


def test_unknown_argument_is_rejected_before_touching_ros():
    result = run(SCRIPTS_DIR / '05_cleanup.sh', '--bogus')
    assert result.returncode == 2
    assert '不认识的参数' in result.stderr and '用法：' in result.stderr


def test_cleanup_force_requires_kill():
    result = run(SCRIPTS_DIR / '05_cleanup.sh', '--force')
    assert result.returncode == 2
    assert '--force' in result.stderr and '--kill' in result.stderr


def test_leftover_pattern_matches_nav2_and_patrol_processes():
    pattern = leftover_pattern()
    executables = (
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_map_server/map_server --ros-args -p yaml_filename:=/x.yaml',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_amcl/amcl --ros-args',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_controller/controller_server --ros-args',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_behaviors/behavior_server --ros-args',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_bt_navigator/bt_navigator --ros-args',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_velocity_smoother/velocity_smoother --ros-args',
        '/opt/homebrew/opt/ros2-jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args',
        'python3 /ws/install/ros2_demo_go2_patrol/lib/ros2_demo_go2_patrol/go2_patrol_client',
        'python3 /ws/install/ros2_demo_go2_patrol/lib/ros2_demo_go2_patrol/go2_patrol_monitor',
        '/opt/homebrew/bin/gz sim -r -s -v 3 /tmp/world.sdf',
        'python3 /opt/homebrew/bin/ros2 launch ros2_demo_go2_patrol patrol.launch.py',
    )
    for command in executables:
        assert re.search(pattern, command), f'规则没有匹配到应该算作残留的进程：{command}'


def test_leftover_pattern_does_not_match_this_package_or_unrelated_tools():
    """规则不能宽到把巡检脚本自己、跑测试的命令、或翻代码的工具都当成残留进程。"""
    pattern = leftover_pattern()
    unrelated = (
        'bash src/ros2_demo_go2_patrol/scripts/00_selftest.sh',
        'bash src/ros2_demo_go2_patrol/scripts/02_run_patrol.sh',
        'python3 -m pytest src/ros2_demo_go2_patrol/test -q',
        'rg -n amcl src/ros2_demo_go2_patrol',
        'git diff -- src/ros2_demo_go2_patrol/ros2_demo_go2_patrol/patrol_client.py',
        'python3 -m ros2_demo_go2_patrol.config_summary /x.yaml',
    )
    for command in unrelated:
        assert not re.search(pattern, command), f'规则误伤了不该算残留的进程：{command}'


def test_long_running_scripts_exec_their_command_so_ctrl_c_reaches_it():
    for name, command in (('01_start_sim.sh', 'exec ros2 launch ros2_demo_go2_patrol patrol.launch.py'),
                          ('02_run_patrol.sh', 'exec ros2 run ros2_demo_go2_patrol go2_patrol_client'),
                          ('03_monitor.sh', 'exec ros2 run ros2_demo_go2_patrol go2_patrol_monitor')):
        assert command in (SCRIPTS_DIR / name).read_text(encoding='utf-8'), name


def test_monitor_script_is_read_only_and_can_wait_for_sim_to_start():
    source = (SCRIPTS_DIR / '03_monitor.sh').read_text(encoding='utf-8')
    assert 'go2_require_sim' not in source
    assert 'exec ros2 run ros2_demo_go2_patrol go2_patrol_monitor' in source


def test_run_patrol_checks_health_first_and_refuses_a_second_client():
    source = (SCRIPTS_DIR / '02_run_patrol.sh').read_text(encoding='utf-8')
    assert 'ros2 run ros2_demo_go2_patrol go2_patrol_preflight --timeout 30' in source
    assert "go2_matching_processes 'go2_patrol_client'" in source
    assert '--skip-precheck' in source and '排障' in source      # 跳过体检只能明着跳
    assert 'exec ros2 run ros2_demo_go2_patrol go2_patrol_client' in source


def test_start_script_passes_the_promoted_map_and_checks_for_leftovers():
    source = (SCRIPTS_DIR / '01_start_sim.sh').read_text(encoding='utf-8')
    assert 'go2_patrol_require_no_leftovers' in source
    assert '"map:=$GO2_PATROL_MAP"' in source
    assert 'go2_site_value map_yaml' in COMMON.read_text(encoding='utf-8')


def test_bag_script_records_patrol_data_and_makes_the_camera_opt_in():
    source = (SCRIPTS_DIR / '04_record_bag.sh').read_text(encoding='utf-8')
    for needle in ('go2_profile_value topics.scan', 'go2_profile_value topics.odom',
                   'go2_profile_value topics.camera', 'go2_profile_value topics.joints',
                   'go2_profile_value topics.clock', '/tf /amcl_pose /patrol/event',
                   '--with-camera', '/front_camera/image_raw'):
        assert needle in source, needle
    record_line = next(line for line in source.splitlines() if line.startswith('ros2 bag record'))
    assert '--topics' in record_line, record_line
    assert 'ros2 bag info' in source and 'trap on_exit EXIT' in source


def test_selftest_builds_tests_checks_points_and_launches():
    source = (SCRIPTS_DIR / '00_selftest.sh').read_text(encoding='utf-8')
    for needle in ('go2_patrol_require_no_leftovers',
                   'colcon build --symlink-install --packages-up-to ros2_demo_go2_patrol',
                   'python3 -m pytest "$GO2_PATROL_PKG_DIR/test"',
                   'map_check.py" "$GO2_PATROL_MAP" --waypoints "$GO2_PATROL_CONFIG"',
                   'python3 -m ros2_demo_go2_patrol.config_summary "$GO2_PATROL_CONFIG"',
                   'ros2 launch ros2_demo_go2_patrol "$launch.launch.py" --show-args',
                   'rviz/patrol.rviz', '自测通过'):
        assert needle in source, needle
    assert 'gz sim' not in source and 'ros2 launch ros2_demo_go2_patrol patrol.launch.py"' not in source


def test_site_switching_selects_mode_map_route_and_skips_sim_check_for_real():
    probe = (f'source "{COMMON}"; '
             'printf "%s|%s|%s|%s" "$GO2_SITE_MODE" "$GO2_MAP_NAME" "$GO2_ROUTE_AUTO" "$GO2_DOCK_YAML"')
    sim = subprocess.run(['bash', '-c', probe], capture_output=True, text=True,
                         env=BARE_ENV, timeout=60)
    assert sim.returncode == 0, sim.stderr
    mode, map_name, route, dock = sim.stdout.split('|')
    assert mode == 'sim' and map_name == 'factory_20x15'
    assert route.endswith('/src/ros2_demo_go2_mapping/config/route_factory_20x15.yaml')
    assert dock.endswith('/src/ros2_demo_go2_mapping/config/dock.yaml')

    real_env = dict(BARE_ENV, ROS2_DEMO_SITE='src/ros2_demo_rosdog_bringup/config/site.yaml')
    real = subprocess.run(
        ['bash', '-c', probe + '; go2_require_sim'], capture_output=True, text=True,
        env=real_env, timeout=60)
    assert real.returncode == 0, real.stderr
    mode, map_name, route, dock = real.stdout.split('|')
    assert mode == 'real' and map_name == 'factory'
    assert route == ''
    assert dock.endswith('/src/ros2_demo_rosdog_bringup/config/dock.yaml')


def test_site_robot_profile_and_runtime_env_are_exported_by_load_env():
    source = (PKG.parent / 'ros2_demo_go2_mapping' / 'scripts' / '_common.sh').read_text(
        encoding='utf-8')
    assert 'ROS2_DEMO_PROFILE' in source
    assert 'ROS2_DEMO_SITE' in source
    assert 'go2_site_value runtime_env' in source


def test_unknown_site_is_rejected_before_loading_ros_env():
    env = dict(BARE_ENV, ROS2_DEMO_SITE='no_such_site')
    proc = subprocess.run(
        ['bash', '-c', f'source "{COMMON}"; go2_load_env'],
        capture_output=True, text=True, env=env, timeout=60)
    assert proc.returncode != 0
    assert '找不到场地配置' in proc.stdout + proc.stderr
