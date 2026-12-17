"""巡检客户端入口的测试：在子进程里跑真正的入口，假 Nav2 / 假传感器留在 pytest 进程里。

子进程继承 pytest 进程 source 过的 ROS 环境（RMW、domain），所以和假机器人在同一张图里。
需要先 source install/setup.bash，并且本包已经构建过（入口脚本和 ament 索引来自 install/）。
"""
from pathlib import Path
import signal
import subprocess
import sys

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.signals import SignalHandlerOptions

from fake_robot import FakeWorld, event_names, read_events, read_summary, wait_for, write_config

PACKAGE = 'ros2_demo_go2_patrol'
START_TIMEOUT_S = 60.0
EXIT_TIMEOUT_S = 30.0


@pytest.fixture(scope='module')
def world():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    fake_world = FakeWorld()
    fake_world.start()
    yield fake_world
    fake_world.close()
    rclpy.try_shutdown()


def client_command(yaml_path, output_dir) -> list:
    """和 `ros2 run ros2_demo_go2_patrol go2_patrol_client --ros-args -p ...` 等价的调用。"""
    return [sys.executable, '-m', f'{PACKAGE}.patrol_client', '--ros-args',
            '-p', f'waypoints_file:={yaml_path}', '-p', f'output_dir:={output_dir}']


def run_client(yaml_path, output_dir):
    return subprocess.run(client_command(yaml_path, output_dir), capture_output=True, text=True,
                          encoding='utf-8', errors='replace', timeout=START_TIMEOUT_S)


def only_run_dir(output_dir) -> Path:
    runs = [path for path in Path(output_dir).iterdir() if path.is_dir()]
    assert len(runs) == 1, f'结果目录下应该只有一个运行目录：{[path.name for path in runs]}'
    return runs[0]


def test_console_script_is_installed():
    prefix = Path(get_package_share_directory(PACKAGE)).parent.parent
    script = prefix / 'lib' / PACKAGE / 'go2_patrol_client'

    assert script.is_file(), f'没有装入口脚本 {script}：改了 setup.py 之后要重新 colcon build'


# 12. 正常跑完
def test_entry_point_runs_a_full_mission_and_exits_zero(world, tmp_path):
    world.reset()
    world.sensors.pose = (1.25, -0.5, 1.5707963)
    yaml_path = write_config(tmp_path, [('pt_01', 1.0, 200.0), ('pt_02', 2.0, 200.0)])
    output_dir = tmp_path / 'results'

    proc = run_client(yaml_path, output_dir)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert '巡检结果' in proc.stdout, proc.stdout
    assert '巡检结束：succeeded' in proc.stdout, proc.stdout
    summary = read_summary(only_run_dir(output_dir) / 'summary.json')
    assert summary['status'] == 'succeeded'
    assert summary['counts'] == {'total': 2, 'succeeded': 2, 'skipped': 0}
    assert summary['charging']['status'] == 'charged'


# 13. 途中 Ctrl-C
def test_ctrl_c_interrupts_the_mission_and_exits_130(world, tmp_path):
    world.reset()
    world.nav2.delay_s = 60.0
    yaml_path = write_config(tmp_path, [('pt_01', 1.0, 200.0)])
    output_dir = tmp_path / 'results'

    proc = subprocess.Popen(client_command(yaml_path, output_dir), stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True, encoding='utf-8', errors='replace')
    try:
        wait_for(lambda: 'navigation_started' in event_names(
            read_events(next(output_dir.glob('*/records.jsonl'), None))),
            '子进程开始导航', START_TIMEOUT_S)
        proc.send_signal(signal.SIGINT)
        try:
            stdout, stderr = proc.communicate(timeout=EXIT_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            pytest.fail('收到 SIGINT 后 30 秒内子进程还没有退出（应该在取消导航、落盘后以 130 退出）')
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.communicate(timeout=10.0)

    assert proc.returncode == 130, stdout + stderr
    wait_for(lambda: world.nav2.cancelled >= 1, '子进程取消正在执行的导航目标', 5.0)
    summary = read_summary(only_run_dir(output_dir) / 'summary.json')
    assert summary['status'] == 'interrupted'
    assert summary['charging']['status'] == 'not_started'
    assert [e['status'] for e in read_events(only_run_dir(output_dir) / 'records.jsonl')
            if e['event'] == 'run_finished'] == ['interrupted']


def test_missing_config_exits_one_with_a_message(tmp_path):
    proc = run_client(tmp_path / 'missing.yaml', tmp_path / 'results')

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert '巡检没有启动' in proc.stderr, proc.stdout + proc.stderr
    assert not (tmp_path / 'results').exists()
