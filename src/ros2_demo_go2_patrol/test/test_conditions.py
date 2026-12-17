"""巡检条件判定的单元测试（不需要 ROS）。"""

import pytest

from ros2_demo_go2_patrol.conditions import (
    ConditionSample,
    evaluate_conditions,
    next_exposure_gain,
)
from ros2_demo_go2_patrol.patrol_config import CaptureConfig


def sample(**changes):
    values = dict(
        linear_speed=0.0,
        angular_speed=0.0,
        image_ready=True,
        illumination_lux=200.0,
        exposure_gain=1.0,
    )
    values.update(changes)
    return ConditionSample(**values)


def test_healthy_conditions_pass():
    result = evaluate_conditions(sample(), CaptureConfig())
    assert result.ok and result.next_gain is None
    assert result.effective_lux == pytest.approx(200.0)


def test_moving_robot_does_not_pass():
    result = evaluate_conditions(sample(linear_speed=0.2), CaptureConfig())
    assert not result.ok and '停稳' in result.reason and result.next_gain is None
    result = evaluate_conditions(sample(angular_speed=-0.3), CaptureConfig())
    assert not result.ok and '停稳' in result.reason and result.next_gain is None


def test_missing_odometry_does_not_pass():
    result = evaluate_conditions(sample(linear_speed=None), CaptureConfig())
    assert not result.ok and '里程计' in result.reason and result.next_gain is None
    result = evaluate_conditions(sample(angular_speed=None), CaptureConfig())
    assert not result.ok and '里程计' in result.reason and result.next_gain is None


def test_missing_camera_does_not_pass():
    result = evaluate_conditions(sample(image_ready=False), CaptureConfig())
    assert not result.ok and '相机' in result.reason and result.next_gain is None


def test_low_light_requests_enough_gain_for_one_retry():
    result = evaluate_conditions(sample(illumination_lux=80.0), CaptureConfig())
    assert not result.ok and '不足' in result.reason
    assert result.next_gain == pytest.approx(1.5)
    adjusted = evaluate_conditions(
        sample(illumination_lux=80.0, exposure_gain=result.next_gain),
        CaptureConfig(),
    )
    assert adjusted.ok and adjusted.effective_lux == pytest.approx(120.0)


def test_low_light_jumps_straight_to_the_needed_gain():
    # 60 lux 需要增益 1.667，按 0.5 的步长向上取到 2.0，而不是一次只加一步
    result = evaluate_conditions(sample(illumination_lux=60.0), CaptureConfig())
    assert result.next_gain == pytest.approx(2.0)


def test_unrecoverable_low_light_stops_suggesting_gain():
    first = evaluate_conditions(sample(illumination_lux=20.0), CaptureConfig())
    assert first.next_gain == pytest.approx(4.0)  # 开到极限试一次
    second = evaluate_conditions(
        sample(illumination_lux=20.0, exposure_gain=4.0), CaptureConfig()
    )
    assert not second.ok and second.next_gain is None  # 极限也不够，不再建议


def test_too_bright_lowers_gain_down_to_the_minimum():
    result = evaluate_conditions(sample(illumination_lux=3000.0), CaptureConfig())
    assert not result.ok and '过强' in result.reason
    assert result.next_gain == pytest.approx(0.25)


def test_unrecoverable_too_bright_stops_suggesting_gain():
    first = evaluate_conditions(sample(illumination_lux=6000.0), CaptureConfig())
    assert not first.ok and first.next_gain == pytest.approx(0.25)
    second = evaluate_conditions(
        sample(illumination_lux=6000.0, exposure_gain=0.25), CaptureConfig()
    )
    assert not second.ok and second.next_gain is None


def test_next_exposure_gain_rounds_to_avoid_float_noise():
    assert next_exposure_gain(60.0, 1.3, CaptureConfig()) == pytest.approx(1.8)
    assert next_exposure_gain(200.0, 1.0, CaptureConfig()) is None


def test_boundary_values_pass():
    cfg = CaptureConfig()
    at_min = evaluate_conditions(
        sample(
            linear_speed=-cfg.stable_linear_speed_mps,
            angular_speed=cfg.stable_angular_speed_rps,
            illumination_lux=cfg.illumination_min_lux,
        ),
        cfg,
    )
    at_max = evaluate_conditions(
        sample(illumination_lux=cfg.illumination_max_lux), cfg
    )
    assert at_min.ok and at_min.next_gain is None
    assert at_max.ok and at_max.next_gain is None


def test_zero_illumination_never_divides_by_zero():
    assert next_exposure_gain(0.0, 1.0, CaptureConfig()) is None
    result = evaluate_conditions(sample(illumination_lux=0.0), CaptureConfig())
    assert not result.ok and result.next_gain is None
