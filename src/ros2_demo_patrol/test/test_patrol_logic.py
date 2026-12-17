"""巡检纯逻辑的单元测试（不需要 ROS / Nav2 / Gazebo）。"""

import math

import pytest

from ros2_demo_patrol.patrol_logic import (
    PatrolStateMachine,
    Waypoint,
    WaypointConfigError,
    load_patrol_config,
    yaw_to_quaternion,
)


VALID_YAML = """\
frame_id: map
waypoints:
  - name: a
    x: 1.0
    y: 2.0
    yaw: 0.5
  - name: b
    x: 3.0
    y: 4.0
"""


def write_yaml(tmp_path, text):
    path = tmp_path / 'points.yaml'
    path.write_text(text, encoding='utf-8')
    return path


def two_waypoints():
    return [Waypoint('a', 0.0, 0.0), Waypoint('b', 1.0, 0.0)]


# ---------------------------------------------------------------------------
# 航点加载
# ---------------------------------------------------------------------------

def test_load_config_reads_waypoints(tmp_path):
    config = load_patrol_config(write_yaml(tmp_path, VALID_YAML))

    assert config.frame_id == 'map'
    assert isinstance(config.waypoints, tuple)
    assert [w.name for w in config.waypoints] == ['a', 'b']
    assert config.waypoints[0].x == 1.0
    assert config.waypoints[0].yaw == 0.5


def test_load_config_defaults_frame_and_yaw(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: only
    x: 0.0
    y: 0.0
""")
    config = load_patrol_config(path)

    assert config.frame_id == 'map'
    assert config.waypoints[0].yaw == 0.0


def test_load_config_rejects_missing_file(tmp_path):
    with pytest.raises(WaypointConfigError, match='不存在'):
        load_patrol_config(tmp_path / 'missing.yaml')


def test_load_config_rejects_empty_waypoints(tmp_path):
    path = write_yaml(tmp_path, 'waypoints: []\n')
    with pytest.raises(WaypointConfigError, match='非空列表'):
        load_patrol_config(path)


def test_load_config_rejects_duplicate_names(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: same
    x: 0.0
    y: 0.0
  - name: same
    x: 1.0
    y: 1.0
""")
    with pytest.raises(WaypointConfigError, match='重复'):
        load_patrol_config(path)


def test_load_config_rejects_missing_coordinate(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: bad
    x: 1.0
""")
    with pytest.raises(WaypointConfigError, match='y 必须是数字'):
        load_patrol_config(path)


def test_load_config_rejects_boolean_coordinate(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: bad
    x: true
    y: 0.0
""")
    with pytest.raises(WaypointConfigError, match='x 必须是数字'):
        load_patrol_config(path)


# ---------------------------------------------------------------------------
# yaw → 四元数
# ---------------------------------------------------------------------------

def test_yaw_to_quaternion_identity():
    qx, qy, qz, qw = yaw_to_quaternion(0.0)

    assert (qx, qy, qz) == (0.0, 0.0, 0.0)
    assert qw == pytest.approx(1.0)


def test_yaw_to_quaternion_quarter_turn():
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)

    assert qx == pytest.approx(0.0)
    assert qy == pytest.approx(0.0)
    assert qz == pytest.approx(math.sqrt(2.0) / 2.0)
    assert qw == pytest.approx(math.sqrt(2.0) / 2.0)


# ---------------------------------------------------------------------------
# 状态机
# ---------------------------------------------------------------------------

def test_state_machine_success_advances():
    machine = PatrolStateMachine(two_waypoints())

    assert machine.current.name == 'a'
    assert machine.on_result(True) == PatrolStateMachine.NEXT
    assert machine.current.name == 'b'
    assert machine.on_result(True) == PatrolStateMachine.DONE
    assert machine.current is None


def test_state_machine_failure_retries_once():
    machine = PatrolStateMachine(two_waypoints(), max_retries=1)

    assert machine.on_result(False) == PatrolStateMachine.RETRY
    assert machine.current.name == 'a'
    assert machine.attempts == 1

    assert machine.on_result(False) == PatrolStateMachine.SKIP
    assert machine.current.name == 'b'
    assert machine.attempts == 0


def test_state_machine_skips_after_retries_exhausted():
    machine = PatrolStateMachine(
        [Waypoint('only', 0.0, 0.0)], max_retries=1)

    assert machine.on_result(False) == PatrolStateMachine.RETRY
    assert machine.on_result(False) == PatrolStateMachine.DONE
    assert machine.current is None


def test_state_machine_done_on_last_point():
    machine = PatrolStateMachine([Waypoint('only', 0.0, 0.0)])

    assert machine.on_result(True) == PatrolStateMachine.DONE
    assert machine.current is None


def test_state_machine_rejects_negative_retries():
    with pytest.raises(ValueError, match='不能是负数'):
        PatrolStateMachine(two_waypoints(), max_retries=-1)


def test_state_machine_rejects_result_after_done():
    machine = PatrolStateMachine([Waypoint('only', 0.0, 0.0)])
    machine.on_result(True)

    with pytest.raises(RuntimeError, match='已结束'):
        machine.on_result(True)
