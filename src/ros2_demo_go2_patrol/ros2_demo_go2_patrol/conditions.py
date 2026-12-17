"""巡检条件判定：机器人是否停稳、相机是否出图、模拟光照是否合适，以及曝光该怎么调。纯函数，不依赖 ROS。"""
from dataclasses import dataclass
import math

from ros2_demo_go2_patrol.patrol_config import CaptureConfig


@dataclass(frozen=True)
class ConditionSample:
    linear_speed: float | None      # 里程计线速度 m/s；None 表示还没收到里程计
    angular_speed: float | None     # 里程计角速度 rad/s
    image_ready: bool               # 在超时窗口内收到过相机图像
    illumination_lux: float         # 这个点位配置的模拟光照
    exposure_gain: float = 1.0      # 当前曝光增益


@dataclass(frozen=True)
class ConditionResult:
    ok: bool
    reason: str
    effective_lux: float
    next_gain: float | None = None  # 不通过且还能调整时给出建议的曝光增益；None 表示不用调或调不了


def next_exposure_gain(lux: float, gain: float, config: CaptureConfig) -> float | None:
    """把曝光增益按步长调到刚好满足光照范围。

    调不到就给出能到的极限值；已经在极限上、再调也没用时返回 None。
    """
    effective = lux * gain
    if effective < config.illumination_min_lux:
        target, bound, sign = config.illumination_min_lux, config.exposure_gain_max, 1.0
    elif effective > config.illumination_max_lux:
        target, bound, sign = config.illumination_max_lux, config.exposure_gain_min, -1.0
    else:
        return None
    if lux <= 0:
        return None    # 没有光照时调曝光也没用，而且不能拿它当除数
    required = target / lux
    steps = max(1, math.ceil(abs(required - gain) / config.exposure_gain_step - 1e-9))
    candidate = round(gain + sign * steps * config.exposure_gain_step, 6)
    candidate = min(bound, candidate) if sign > 0 else max(bound, candidate)
    return None if abs(candidate - gain) < 1e-9 else candidate


def evaluate_conditions(sample: ConditionSample, config: CaptureConfig) -> ConditionResult:
    effective = sample.illumination_lux * sample.exposure_gain
    if sample.linear_speed is None or sample.angular_speed is None:
        return ConditionResult(False, '没有里程计，无法确认机器人已停稳', effective)
    if (abs(sample.linear_speed) > config.stable_linear_speed_mps
            or abs(sample.angular_speed) > config.stable_angular_speed_rps):
        return ConditionResult(False, '机器人尚未停稳', effective)
    if not sample.image_ready:
        return ConditionResult(False, '没有可用的相机图像', effective)
    if effective < config.illumination_min_lux:
        return ConditionResult(
            False,
            f'模拟光照不足：{effective:.1f} lux',
            effective,
            next_exposure_gain(sample.illumination_lux, sample.exposure_gain, config),
        )
    if effective > config.illumination_max_lux:
        return ConditionResult(
            False,
            f'模拟光照过强：{effective:.1f} lux',
            effective,
            next_exposure_gain(sample.illumination_lux, sample.exposure_gain, config),
        )
    return ConditionResult(True, '巡检条件满足', effective)
