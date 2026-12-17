"""脚本的集成测试：不启动 Gazebo，用假数据源把 02 / 03 / 05 / 06 四个脚本的真实流程跑一遍。

做法：
  - 假仿真 FakeSim（和 test_pre_drive_check_node.py 里同一个）按真实频率发布 /clock /scan /odom
    /joint_states /map /tf 和 SLAM 生命周期服务；
  - 脚本用 pgrep 找 'gz sim' 判断仿真是否在跑，这里起一个命令行长得一样的 sleep 冒充；
  - 录包目录、地图目录通过环境变量指到临时目录，不写进仓库。
需要先 source ROS 并构建本包（00_selftest.sh 会做）。
"""
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor

from test_pre_drive_check_node import FakeSim, LIFECYCLE_ACTIVE

PKG_DIR = Path(__file__).resolve().parents[1]
SCRIPTS = PKG_DIR / 'scripts'
MAP_NAME = 'factory_20x15'
WAIT_S = 60.0


class MapPublisher(FakeSim):
    """假仿真 + 一张 data 和尺寸一致的 400×300 地图。

    map_saver_cli 存图时会按 宽×高 逐格读 data，不做长度检查：收到 data 为空的占位地图会直接段错误。
    所以这里覆盖父类的 _publish_map，两个定时器不会各发各的。
    """

    def __init__(self):
        super().__init__(LIFECYCLE_ACTIVE)

    def _publish_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.width = 400
        msg.info.height = 300
        msg.info.resolution = 0.05
        msg.info.origin.position.x = -10.0
        msg.info.origin.position.y = -7.5
        msg.info.origin.orientation.w = 1.0
        # 0 = 空闲，100 = 障碍；四周留一圈墙
        inside = [100] + [0] * 398 + [100]
        msg.data = [100] * 400 + inside * 298 + [100] * 400
        self.map_pub.publish(msg)


@pytest.fixture
def fake_sim():
    """后台假仿真 + 冒充 gz server 的进程；用例结束后都停掉。"""
    rclpy.init()
    node = MapPublisher()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    guard = subprocess.Popen(
        ['bash', '-c', 'exec -a "gz sim -r -s -v 3 /tmp/not_a_real_world.sdf" sleep 300'])
    time.sleep(0.2)
    yield node
    executor.shutdown(timeout_sec=5.0)
    thread.join(timeout=5.0)
    node.destroy_node()
    rclpy.try_shutdown()
    guard.terminate()
    guard.wait(timeout=5.0)


def script_env(**extra):
    """脚本经 runtime.env 默认进入本项目的私有 domain；这里让它和测试进程在同一个 domain。"""
    env = dict(os.environ, ROS_DOMAIN_ID_OVERRIDE=os.environ.get('ROS_DOMAIN_ID', '75'))
    env.update(extra)
    return env


def run_script(name, *args, **kwargs):
    kwargs.setdefault('env', script_env())
    return subprocess.run(
        ['bash', str(SCRIPTS / name), *args], capture_output=True, text=True,
        errors='replace', **kwargs)


def wait_until(condition, what):
    deadline = time.monotonic() + WAIT_S
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.2)
    pytest.fail(f'{WAIT_S:.0f} 秒内没有等到：{what}')


def test_pre_drive_check_script_passes_against_a_healthy_sim(fake_sim):
    proc = run_script('02_pre_drive_check.sh', '--timeout=40', timeout=WAIT_S * 2)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert proc.stdout.count('[PASS]') == 7
    assert '体检通过' in proc.stdout


def test_monitor_pose_prints_position_and_speed(fake_sim):
    proc = run_script('06_monitor.sh', 'pose', timeout=WAIT_S)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert '位姿  x=0.00 m  y=0.00 m  朝向 0°' in proc.stdout
    assert '速度  前进 0.00 m/s  转向 0.00 rad/s' in proc.stdout


def test_record_bag_script_stops_on_ctrl_c_and_validates_the_bag(fake_sim, tmp_path):
    env = script_env(GO2_MAPPING_BAGS_DIR=str(tmp_path))
    # start_new_session：脚本和它的子进程在独立进程组里，对进程组发 SIGINT 等同于终端里的 Ctrl-C
    proc = subprocess.Popen(
        ['bash', str(SCRIPTS / '03_record_bag.sh')], stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, errors='replace', start_new_session=True, env=env)
    # 录制过程的日志走 stderr（不缓冲），边读边收；stdout 是管道时会被缓冲，不能用来判断进度
    lines = []
    reader = threading.Thread(
        target=lambda: lines.extend(iter(proc.stdout.readline, '')), daemon=True)
    reader.start()
    try:
        wait_until(lambda: any("Recording..." in line for line in lines)
                   and all(any(f"Subscribed to topic '{topic}'" in line for line in lines)
                           for topic in ('/scan', '/odom', '/tf')),
                   '录包程序开始录制并订阅上必需的话题')
        time.sleep(3.0)   # 让每个话题都录进足够的消息
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=WAIT_S)
        reader.join(timeout=WAIT_S)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=WAIT_S)
        reader.join(timeout=WAIT_S)
        proc.stdout.close()
    output = ''.join(lines)

    assert proc.returncode == 0, output
    assert 'bag 可用' in output, output
    for topic in ('/scan', '/odom', '/tf'):
        assert f'{topic} 录到 ' in output, output
    bags = list(tmp_path.glob('go2_factory20x15_mapping_*'))
    assert len(bags) == 1
    assert (bags[0] / 'metadata.yaml').is_file()


def test_save_map_script_saves_a_candidate_and_it_can_be_promoted(fake_sim, tmp_path):
    maps_dir = tmp_path / 'maps'
    env = script_env(GO2_MAPPING_MAPS_DIR=str(maps_dir))

    saved = run_script('05_save_map.sh', env=env, timeout=WAIT_S * 2)

    assert saved.returncode == 0, saved.stdout + saved.stderr
    assert '候选地图已保存并通过文件检查' in saved.stdout
    # 存图前先体检：SLAM 没出图就存会直接崩，所以这里要能看到体检通过
    assert saved.stdout.count('[PASS]') == 7 and '体检通过' in saved.stdout
    candidates = sorted((maps_dir / 'candidates').iterdir())
    assert len(candidates) == 1
    stamp = candidates[0].name
    assert (candidates[0] / f'{MAP_NAME}.pgm').is_file()
    assert f'image: {MAP_NAME}.pgm' in (candidates[0] / f'{MAP_NAME}.yaml').read_text()
    assert f'--promote {stamp}' in saved.stdout
    # 候选只是存下来，正式地图这时候还不存在
    assert not (maps_dir / f'{MAP_NAME}.pgm').exists()

    promoted = run_script('05_save_map.sh', '--promote', env=env, timeout=WAIT_S)

    assert promoted.returncode == 0, promoted.stdout + promoted.stderr
    assert '已转正' in promoted.stdout
    assert (maps_dir / f'{MAP_NAME}.pgm').read_bytes()[:2] == b'P5'
