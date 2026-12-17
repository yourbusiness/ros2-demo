"""包级契约：脚本可用、运行环境文件能加载、launch 参数齐全、RViz 视图正确、文档登记了每个入口。

其中 launch 和入口点相关的用例要求本包已经构建（00_selftest.sh 会先构建再跑测试）。
"""
import os
import re
import subprocess
from pathlib import Path

import pytest
import yaml

import ros2_demo_go2_mapping.map_promote as map_promote
import ros2_demo_go2_mapping.pre_drive_check as pre_drive_check
from ros2_demo_go2_mapping.dock_pose import load_dock_pose

PKG_DIR = Path(__file__).resolve().parents[1]
SCRIPTS = PKG_DIR / 'scripts'
COMMON = SCRIPTS / '_common.sh'
DOC = PKG_DIR.parent.parent / 'docs' / 'mapping' / 'mapping.md'
MAP_NAME = 'factory_20x15'

# 一键流程的入口，按使用顺序
USER_SCRIPTS = [
    '00_selftest.sh', '01_start_sim.sh', '02_pre_drive_check.sh', '03_record_bag.sh',
    '04_drive.sh', '05_save_map.sh', '06_monitor.sh', '07_cleanup.sh',
]
LAUNCH_ARGUMENTS = {
    'sim.launch.py': {'world', 'headless', 'use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw'},
    'slam.launch.py': {'use_sim_time', 'slam_params_file'},
    'mapping.launch.py': {'world', 'headless', 'use_rviz', 'use_sim_time', 'slam_params_file',
                          'check_timeout', 'x_pose', 'y_pose', 'z_pose', 'yaw',
                          'vendor_launch', 'urdf_file'},
}


def run(command, **kwargs):
    # errors='replace'：shell 报错时偶尔会输出被截断的多字节字符，不让解码错误盖住真正的报错
    return subprocess.run(command, capture_output=True, text=True, errors='replace', **kwargs)


def write_pair(directory, tag):
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f'{MAP_NAME}.pgm').write_text(f'PGM-{tag}\n')
    (directory / f'{MAP_NAME}.yaml').write_text(f'image: {MAP_NAME}.pgm\n# tag={tag}\n')


def tag_of(path):
    return path.read_text().splitlines()[-1].replace('PGM-', '')


# --------------------------------------------------------------------------
# 脚本
# --------------------------------------------------------------------------
def test_scripts_are_the_documented_eight():
    found = sorted(p.name for p in SCRIPTS.glob('*.sh') if not p.name.startswith('_'))
    assert found == USER_SCRIPTS


@pytest.mark.parametrize('name', USER_SCRIPTS)
def test_script_passes_syntax_check_and_is_executable(name):
    path = SCRIPTS / name
    assert run(['bash', '-n', str(path)]).returncode == 0
    assert os.access(path, os.X_OK), f'{name} 缺少可执行权限：chmod +x {path}'


@pytest.mark.parametrize('name', USER_SCRIPTS)
def test_script_answers_help_without_touching_ros(name):
    # 故意把 ROS 相关环境变量清掉：--help 不能依赖 source
    env = {k: v for k, v in os.environ.items()
           if not k.startswith(('AMENT_', 'COLCON_', 'CMAKE_', 'PYTHON', 'ROS_'))}
    env['PATH'] = '/usr/bin:/bin'
    proc = run(['bash', str(SCRIPTS / name), '--help'], env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert '用法' in proc.stdout


def test_common_script_only_defines_functions():
    proc = run(['bash', str(COMMON)])
    assert proc.returncode == 0
    assert proc.stdout == ''


def test_scripts_brace_variables_that_touch_non_ascii_text():
    """macOS 自带的 bash 3.2 在 UTF-8 区域下，会把紧跟在变量名后面的多字节字符的首字节算进变量名：
    "$var）" 会去找一个不存在的变量并报 unbound variable。变量后面紧跟中文或全角标点时必须写 ${var}。"""
    offenders = []
    unbraced = re.compile(r'\$[A-Za-z_][A-Za-z0-9_]*(?=[^\x00-\x7F])')
    for path in sorted(SCRIPTS.glob('*.sh')):
        for number, line in enumerate(path.read_text(encoding='utf-8').split('\n'), start=1):
            if line.lstrip().startswith('#'):
                continue
            if unbraced.search(line):
                offenders.append(f'{path.name}:{number}: {line.strip()}')
    assert not offenders, '这些变量后面紧跟中文，要改成 ${var}：\n' + '\n'.join(offenders)


def test_common_script_rejects_unknown_arguments():
    proc = run(['bash', str(SCRIPTS / '04_drive.sh'), 'sideways'])
    assert proc.returncode == 2
    assert '不认识' in proc.stdout + proc.stderr


WS_ROOT = PKG_DIR.parent.parent
RUNTIME_ENV = PKG_DIR / 'config' / 'runtime.env'
ENV_PROBE = ('echo "domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION '
             'partition=$GZ_PARTITION ws=$GO2_MAPPING_WS_ROOT"')


def test_runtime_env_loads_in_an_interactive_zsh():
    # 用户的手动终端是 zsh：只 source runtime.env，不开 -u / -e
    env = dict(os.environ, ROS_DOMAIN_ID_OVERRIDE='91', GZ_PARTITION_OVERRIDE='zz_test_partition')
    proc = run(['zsh', '-c',
                f'GO2_MAPPING_WS_ROOT="{WS_ROOT}"; source "{RUNTIME_ENV}"; {ENV_PROBE}'], env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert 'domain=91 ' in proc.stdout
    assert 'partition=zz_test_partition ' in proc.stdout
    assert re.search(r'rmw=\S+ ', proc.stdout)
    assert proc.stdout.rstrip().endswith(f'ws={WS_ROOT}')


def test_common_helpers_load_the_env_under_strict_bash():
    command = f'set -euo pipefail; source "{COMMON}"; go2_load_env; {ENV_PROBE}'
    env = dict(os.environ, ROS_DOMAIN_ID_OVERRIDE='92', GZ_PARTITION_OVERRIDE='zz_test_partition')
    proc = run(['bash', '-c', command], env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert 'domain=92 ' in proc.stdout
    assert 'partition=zz_test_partition ' in proc.stdout
    assert proc.stdout.rstrip().endswith(f'ws={WS_ROOT}')


def test_load_env_reports_a_workspace_that_was_never_built(tmp_path):
    # 把 _common.sh / runtime.env 拷到一个没有 install/ 的假仓库里，模拟“工作空间还没构建过”
    fake_scripts = tmp_path / 'src' / 'ros2_demo_go2_mapping' / 'scripts'
    fake_scripts.mkdir(parents=True)
    (fake_scripts / '_common.sh').write_text(COMMON.read_text(encoding='utf-8'))
    (fake_scripts.parent / 'config').mkdir()
    (fake_scripts.parent / 'config' / 'runtime.env').write_text(RUNTIME_ENV.read_text(encoding='utf-8'))
    command = (f'set -euo pipefail; source "{fake_scripts}/_common.sh"; '
               'go2_load_env; echo "should not get here"')
    proc = run(['bash', '-c', command], env=dict(os.environ, PATH='/usr/bin:/bin'))
    assert proc.returncode != 0
    assert '没有 install/' in proc.stdout + proc.stderr
    assert 'should not get here' not in proc.stdout


def test_cleanup_script_without_kill_only_reports_and_never_stops_anything():
    """退出码约定：没有残留进程是 0，有残留进程是 1（只报告，不停任何东西）。"""
    proc = run(['bash', str(SCRIPTS / '07_cleanup.sh')])
    output = proc.stdout + proc.stderr
    if '没有残留进程' in proc.stdout:
        assert proc.returncode == 0, output
    else:
        assert '发现残留进程' in proc.stdout, output
        assert proc.returncode == 1, output


def test_save_map_script_promotes_and_rolls_back_without_a_running_sim(tmp_path):
    maps_dir = tmp_path / 'maps'
    write_pair(maps_dir, 'old')
    write_pair(maps_dir / 'candidates' / '20261213_100000', 'new')
    env = dict(os.environ, GO2_MAPPING_MAPS_DIR=str(maps_dir))

    listing = run(['bash', str(SCRIPTS / '05_save_map.sh'), '--list'], env=env)
    assert listing.returncode == 0, listing.stdout + listing.stderr
    assert '20261213_100000' in listing.stdout

    promoted = run(['bash', str(SCRIPTS / '05_save_map.sh'), '--promote'], env=env)
    assert promoted.returncode == 0, promoted.stdout + promoted.stderr
    assert tag_of(maps_dir / f'{MAP_NAME}.pgm') == 'new'

    rolled_back = run(['bash', str(SCRIPTS / '05_save_map.sh'),
                       '--rollback', '20261213_100000'], env=env)
    assert rolled_back.returncode == 0, rolled_back.stdout + rolled_back.stderr
    assert tag_of(maps_dir / f'{MAP_NAME}.pgm') == 'old'


def test_save_map_script_refuses_to_promote_when_there_is_no_candidate(tmp_path):
    env = dict(os.environ, GO2_MAPPING_MAPS_DIR=str(tmp_path / 'maps'))
    proc = run(['bash', str(SCRIPTS / '05_save_map.sh'), '--promote'], env=env)
    assert proc.returncode == 1
    assert not (tmp_path / 'maps' / f'{MAP_NAME}.pgm').exists()


# --------------------------------------------------------------------------
# launch、入口点、RViz
# --------------------------------------------------------------------------
@pytest.mark.parametrize('launch_file', sorted(LAUNCH_ARGUMENTS))
def test_launch_file_lists_its_arguments(launch_file):
    proc = run(['ros2', 'launch', 'ros2_demo_go2_mapping', launch_file, '--show-args'])
    assert proc.returncode == 0, proc.stdout + proc.stderr
    listed = set(re.findall(r"^\s*'([\w_]+)':", proc.stdout, flags=re.MULTILINE))
    # slam.launch.py 把上游 online_async_launch.py 也 include 进来，它的两个参数会一并列出
    expected = set(LAUNCH_ARGUMENTS[launch_file])
    if launch_file != 'sim.launch.py':
        expected |= {'autostart', 'use_lifecycle_manager'}
    assert listed == expected, proc.stdout


@pytest.mark.parametrize('launch_file', ['sim.launch.py', 'mapping.launch.py'])
def test_launch_files_spawn_the_robot_at_the_dock(launch_file):
    """放车位置的默认值必须来自 config/dock.yaml：出生点同时是充电点、两条建图路线和巡检的出发点。"""
    dock = load_dock_pose()
    proc = run(['ros2', 'launch', 'ros2_demo_go2_mapping', launch_file, '--show-args'])
    assert proc.returncode == 0, proc.stdout + proc.stderr
    for argument, key in (('x_pose', 'x'), ('y_pose', 'y'), ('yaw', 'yaw')):
        default = re.search(rf"'{argument}':\n(?:[^\n]*\n){{0,3}}?\s*\(default: '([^']*)'\)", proc.stdout)
        assert default is not None, f'{launch_file} 没有列出 {argument} 的默认值：{proc.stdout}'
        assert float(default.group(1)) == pytest.approx(dock[key]), f'{launch_file} 的 {argument} 不是充电点的 {key}'


def test_scripts_read_the_same_dock_pose_as_the_launch_files():
    """脚本提示文字里的出生点坐标是用 awk 从 site 的 dock.yaml 取的，必须和 Python 读出来的一致。"""
    proc = run(['bash', '-c', f'source "{COMMON}"; go2_dock_value x; go2_dock_value y; go2_dock_value yaw'])
    assert proc.returncode == 0, proc.stdout + proc.stderr
    dock = load_dock_pose()
    assert [float(value) for value in proc.stdout.split()] == pytest.approx(
        [dock['x'], dock['y'], dock['yaw']])


def test_console_entry_points_are_importable():
    assert callable(pre_drive_check.main)
    assert callable(pre_drive_check.run_check)
    assert callable(map_promote.main)
    assert map_promote.DEFAULT_MAP_NAME == MAP_NAME


def test_rviz_view_is_a_mapping_view_centred_on_the_origin():
    view = yaml.safe_load((PKG_DIR / 'rviz' / 'mapping.rviz').read_text(encoding='utf-8'))
    manager = view['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    current = manager['Views']['Current']
    assert current['Class'] == 'rviz_default_plugins/TopDownOrtho'
    assert current['X'] == 0 and current['Y'] == 0
    displays = {display['Class']: display for display in manager['Displays']}
    assert displays['rviz_default_plugins/Map']['Topic']['Value'] == '/map'
    assert displays['rviz_default_plugins/LaserScan']['Topic']['Value'] == '/scan'
    assert 'rviz_default_plugins/Map' in displays and 'rviz_default_plugins/TF' in displays


# --------------------------------------------------------------------------
# 文档
# --------------------------------------------------------------------------
def test_document_registers_every_script_and_launch():
    text = DOC.read_text(encoding='utf-8')
    missing = [name for name in USER_SCRIPTS if name not in text]
    assert not missing, f'mapping.md 没有提到这些脚本: {missing}'
    missing_launch = [name for name in LAUNCH_ARGUMENTS if name not in text]
    assert not missing_launch, f'mapping.md 没有提到这些 launch: {missing_launch}'
    # 文档里按“脚本名 空格 参数”写的命令，脚本必须真的存在，避免文档指向已经删掉的入口
    mentioned = set(re.findall(r'\b(\d\d_[a-z_]+\.sh)\b', text))
    assert mentioned == set(USER_SCRIPTS)
