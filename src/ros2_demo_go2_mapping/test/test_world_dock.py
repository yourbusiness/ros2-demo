"""充电桩和出生点：Go2 出生在充电桩正前方，出生后能原地转向离开。

出生位姿的唯一出处是 config/dock.yaml，充电桩模型在 worlds/factory_20x15_layout.xacro，这里检查两者对得上。
需要先 source ROS（要用 xacro 展开世界）。
"""
import math

import pytest

from test_world_20x15 import (  # noqa: F401 - collisions、world 是 fixture，pytest 按名字在本文件里收集
    CHARGER_MODEL,
    ROUTE_CLEARANCE,
    ROBOT_TURN_RADIUS,
    SPAWN_POSE,
    SPAWN_TO_CHARGER_M,
    _rotate,
    collisions,
    point_clearance,
    world,
)

TURN_MARGIN_M = 0.05     # 转向半径之外再留的余量


def charger_body(collisions):
    bodies = [part for part in collisions if part.model == CHARGER_MODEL and part.name == 'body']
    assert len(bodies) == 1, '世界里应该有且只有一个充电桩桩体'
    return bodies[0]


def test_spawn_is_parked_in_front_of_the_charger(collisions):
    """车头正对充电桩的正面，离它 0.48 m，而且左右居中。"""
    x, y, yaw = SPAWN_POSE
    body = charger_body(collisions)
    _, cx, cy, hx, _hy, dock_yaw = body.shape
    gap = point_clearance(body.shape, x, y)
    assert gap == pytest.approx(SPAWN_TO_CHARGER_M, abs=1e-3), f'充电桩正面离出生点 {gap:.3f} m'

    # 从出生点沿车头方向走 gap，应该正好落在充电桩的正面中点上
    u, v = _rotate(x + gap * math.cos(yaw) - cx, y + gap * math.sin(yaw) - cy, -dock_yaw)
    assert u == pytest.approx(-hx, abs=1e-3), '充电桩的正面没有朝向出生点'
    assert abs(v) <= 0.02, f'充电桩相对出生点左右偏了 {v:.3f} m'


def test_spawn_has_room_to_turn_in_place(collisions):
    """出生后第一步是原地转向：扫过的圆里不能有障碍；除了充电桩，别的障碍还要留出路线净距。"""
    x, y, _yaw = SPAWN_POSE
    for part in collisions:
        gap = point_clearance(part.shape, x, y)
        assert gap >= ROBOT_TURN_RADIUS + TURN_MARGIN_M, (
            f'出生点离 {part.model} 只有 {gap:.2f} m，原地转向（半径 {ROBOT_TURN_RADIUS} m）会撞到它')
        if part.model != CHARGER_MODEL:
            assert gap >= ROUTE_CLEARANCE, (
                f'出生点离 {part.model} 只有 {gap:.2f} m，要求 ≥ {ROUTE_CLEARANCE} m')
