"""gait 的行为清单：对角小跑（trot）步态动画的几何和时序。

这是“步态动画”，不是靠腿受力行走：机身由隐藏轮子驱动，四只脚始终不碰地。
所以这里最要紧的两条是：脚任何时候都不低于安全高度；关节目标任何时候都在限位以内。
"""
import math

import pytest

from ros2_demo_go2_mapping import gait

BASE_HEIGHT = 0.320            # base 离地高度（= base_footprint 到 base 的距离）
THIGH_FROM_BASE = 0.0         # 大腿关节和 base 原点一样高
LEGS = ('FL', 'FR', 'RL', 'RR')


def foot_bottom(q_thigh, q_calf):
    """给定关节目标，算 FL 脚底离地多少米。"""
    tilt = gait.STAND_THIGH + q_thigh
    x = -gait.LINK * math.sin(tilt)
    z = BASE_HEIGHT + THIGH_FROM_BASE - gait.LINK * math.cos(tilt)
    tilt += gait.STAND_CALF + q_calf
    x += -gait.LINK * math.sin(tilt)
    z -= gait.LINK * math.cos(tilt)
    return x, z - gait.FOOT_RADIUS


def test_inverse_kinematics_of_the_standing_position_is_zero():
    x, z = gait.inverse_kinematics(0.0, gait.STAND_FOOT_Z)

    assert x == pytest.approx(0.0, abs=1e-9)
    assert z == pytest.approx(0.0, abs=1e-9)


def test_inverse_kinematics_puts_the_foot_where_asked():
    for x, z in ((0.04, gait.STAND_FOOT_Z), (-0.04, gait.STAND_FOOT_Z + 0.03),
                 (0.0, gait.STAND_FOOT_Z + 0.05), (0.02, gait.STAND_FOOT_Z + 0.02)):
        q_thigh, q_calf = gait.inverse_kinematics(x, z)
        foot_x, _ = foot_bottom(q_thigh, q_calf)
        assert foot_x == pytest.approx(x, abs=1e-6)
        assert foot_bottom(q_thigh, q_calf)[1] - BASE_HEIGHT + gait.FOOT_RADIUS == pytest.approx(z, abs=1e-6)


def test_unreachable_targets_are_clamped_not_rejected():
    q_thigh, q_calf = gait.inverse_kinematics(0.0, gait.STAND_FOOT_Z - 1.0)    # 要求脚伸到 1 米以下
    _, bottom = foot_bottom(q_thigh, q_calf)
    assert bottom == pytest.approx(BASE_HEIGHT - 2 * gait.LINK - gait.FOOT_RADIUS, abs=1e-6)
    assert all(math.isfinite(value) for value in (q_thigh, q_calf))


@pytest.mark.parametrize('phase', [k / 200 for k in range(200)])
def test_feet_never_go_below_the_safe_clearance_and_stay_inside_joint_limits(phase):
    x, z = gait.foot_target(phase)
    q_thigh, q_calf = gait.inverse_kinematics(x, z)

    _, bottom = foot_bottom(q_thigh, q_calf)
    # 机身靠安全轮接住时最多倾斜 atan(0.003 / 0.22)；脚到机身前后沿约 0.28 m，倾斜后会再低这么多
    max_sag = 0.28 * math.sin(math.atan2(0.003, 0.22))
    assert bottom - max_sag >= 0.008, f'phase={phase:.3f} 脚底离地只有 {bottom:.3f} m'
    assert gait.THIGH_LIMITS[0] < q_thigh < gait.THIGH_LIMITS[1], phase
    assert gait.CALF_LIMITS[0] < q_calf < gait.CALF_LIMITS[1], phase


def test_swing_lifts_the_foot_and_stance_keeps_it_level():
    stance = [gait.foot_target(k / 100)[1] for k in range(50)]
    swing = [gait.foot_target(0.5 + k / 100)[1] for k in range(50)]
    assert max(stance) - min(stance) < 1e-12
    assert max(swing) - stance[0] == pytest.approx(gait.SWING_HEIGHT)
    # 摆动相两头都回到最低高度，和支撑相接得上
    assert swing[0] == pytest.approx(stance[0])
    assert gait.foot_target(1.0 - 1e-9)[1] == pytest.approx(stance[0])
    assert gait.foot_target(1.0 - 1e-9)[0] == pytest.approx(gait.foot_target(0.0)[0])


def test_diagonal_legs_move_together_and_opposite_pairs_are_half_a_cycle_apart():
    trot = gait.Trot()
    trot.step(0.02, 0.25, 0.0)
    targets = trot.targets()
    assert sorted(targets) == sorted(f'{leg}_{part}_joint' for leg in LEGS for part in ('hip', 'thigh', 'calf'))
    for part in ('thigh', 'calf'):
        assert targets[f'FL_{part}_joint'] == pytest.approx(targets[f'RR_{part}_joint'])
        assert targets[f'FR_{part}_joint'] == pytest.approx(targets[f'RL_{part}_joint'])
        assert targets[f'FR_{part}_joint'] == pytest.approx(-targets[f'FL_{part}_joint'] + 0.0, abs=1e-2)
    assert all(targets[f'{leg}_hip_joint'] == 0.0 for leg in LEGS)


def test_stride_matches_speed_so_the_stance_foot_stays_still_on_the_ground():
    """支撑相里脚相对机身向后移动的速度要等于机身前进速度，看上去脚才是在地上不动、机身往前走。"""
    speed = 0.25
    trot = gait.Trot()
    for _ in range(100):                  # 先走到完整步幅（起步时步幅是从 0 变大的）
        trot.step(0.02, speed, 0.0)
    assert trot.blend == 1.0

    samples = []                          # 固定走 600 步，记下每一步的相位和脚的前后位置
    for _ in range(600):
        trot.step(0.005, speed, 0.0)
        samples.append((trot.phase, trot.foot_target_for_leg(trot.phase, 'FL')[0]))

    def longest_stance_run(samples):
        """相位绕回（变小）就重新开始算，取最长的一段支撑相。"""
        best, current, previous_phase = [], [], None
        for phase, x in samples:
            in_stance = phase < 0.5 and previous_phase is not None and phase > previous_phase
            if in_stance:
                current.append((phase, x))
                best = max(best, current, key=len)
            else:
                current = []
            previous_phase = phase
        return best

    stance = longest_stance_run(samples)
    # 支撑相占半个周期：步幅 0.12 m、速度 0.25 m/s 时一个周期 0.48 s，支撑相约 48 步
    assert len(stance) > 40, '600 步里应该有一段完整的支撑相'
    # 每个周期脚相对机身挪动的距离 × 每秒多少个周期 = 脚相对机身的速度
    rate = (stance[-1][1] - stance[0][1]) / (stance[-1][0] - stance[0][0]) * trot.frequency
    assert rate == pytest.approx(-speed, rel=0.01)
    # 一个周期里机身前进的距离 = 步幅
    assert speed / trot.frequency == pytest.approx(gait.STRIDE, rel=1e-6)


def test_standing_still_returns_the_legs_to_the_stand_pose_without_jumping():
    trot = gait.Trot()
    for _ in range(100):
        trot.step(0.02, 0.25, 0.0)
    biggest = 0.0
    previous = trot.targets()
    for _ in range(200):
        trot.step(0.02, 0.0, 0.0)
        current = trot.targets()
        biggest = max(biggest, max(abs(current[k] - previous[k]) for k in current))
        previous = current
    assert biggest < 0.08, f'停车时关节目标一步跳了 {biggest:.3f} rad'
    assert all(value == pytest.approx(0.0, abs=1e-9) for value in trot.targets().values())
    assert trot.frequency == 0.0


def biggest_step(trot, seconds, linear, angular):
    biggest, previous = 0.0, trot.targets()
    for _ in range(round(seconds / 0.02)):
        trot.step(0.02, linear, angular)
        current = trot.targets()
        biggest = max(biggest, max(abs(current[k] - previous[k]) for k in current))
        previous = current
    return biggest


def test_starting_to_walk_ramps_up_instead_of_jumping():
    """步态本身在 50 Hz 下每一步就会变零点几弧度；要防的是起步瞬间的突变，所以拿“稳态最大步长”当基准。"""
    steady = gait.Trot()
    steady_step = biggest_step(steady, 1.0, 0.25, 0.0)

    starting = gait.Trot()
    first = biggest_step(starting, 0.02, 0.25, 0.0)
    ramp = biggest_step(starting, gait.BLEND_TIME, 0.25, 0.0)

    assert first < 0.02, f'起步第一步就变了 {first:.3f} rad'
    assert ramp <= steady_step + 1e-9, f'起步过渡期出现 {ramp:.3f} rad 的突变，稳态最大才 {steady_step:.3f} rad'
    assert max(abs(value) for value in starting.targets().values()) > 0.05, '走起来之后腿应该真的在动'


def test_turning_in_place_steps_too():
    trot = gait.Trot()
    for _ in range(100):
        trot.step(0.02, 0.0, 0.8)
    assert trot.frequency > 0.0
    assert max(abs(value) for value in trot.targets().values()) > 0.02


def test_phase_wraps_around_instead_of_growing_forever():
    trot = gait.Trot()
    for _ in range(5000):
        trot.step(0.02, 0.25, 0.0)
    assert 0.0 <= trot.phase < 1.0
