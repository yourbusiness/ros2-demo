"""stand_pose 的行为清单：把 Go2 的站姿变成关节的零位。

为什么需要它：Gazebo 的 JointPositionController 里写的 initial_position 只是控制目标，不会把关节真的摆过去。
如果零位还是“腿伸直”，机器人一出生脚就插进地面 13 cm，然后整机被架在腿上。
"""
import io
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from ros2_demo_go2_mapping import stand_pose


PKG_DIR = Path(__file__).resolve().parents[1]
MODEL = PKG_DIR / 'urdf' / 'go2_mapping.urdf.xacro'
LEGS = ('FL', 'FR', 'RL', 'RR')


@pytest.fixture(scope='module')
def original():
    """只经过 xacro 展开的原始模型（站姿还是 0.9 / -1.8）。"""
    proc = subprocess.run(['xacro', str(MODEL)], capture_output=True, text=True)
    assert proc.returncode == 0, f'xacro 展开失败:\n{proc.stderr}'
    return proc.stdout


def origin(joint):
    element = joint.find('origin')
    xyz = [float(v) for v in (element.get('xyz') if element is not None else '0 0 0').split()]
    rpy = [float(v) for v in (element.get('rpy') if element is not None else '0 0 0').split()]
    return dict(zip('xyz', xyz)), dict(zip(('roll', 'pitch', 'yaw'), rpy))


def limits(joint):
    limit = joint.find('limit')
    return float(limit.get('lower')), float(limit.get('upper'))


def foot_height(urdf_text, angles):
    """FL 这条腿的脚底相对 base_footprint 的高度。只处理绕 y 轴的转动（髋关节的外展角按 0 算）。"""
    root = ET.fromstring(urdf_text)
    height, tilt = 0.0, 0.0
    for name in ('base_footprint_joint', 'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint', 'FL_foot_joint'):
        joint = root.find(f"joint[@name='{name}']")
        xyz, rpy = origin(joint)
        x, z, pitch = xyz['x'], xyz['z'], rpy['pitch']
        height += -x * math.sin(tilt) + z * math.cos(tilt)      # R_y(tilt) 作用在 (x, 0, z) 上的 z 分量
        tilt += pitch + angles.get(name, 0.0)
    radius = float(root.find("link[@name='FL_foot']/collision/geometry/sphere").get('radius'))
    return height - radius


def test_exactly_the_eight_leg_joints_are_moved_to_the_stand_pose(original):
    before = {j.get('name'): j for j in ET.fromstring(original).findall('joint')}
    after = {j.get('name'): j for j in ET.fromstring(stand_pose.to_stand_zero_urdf(original)).findall('joint')}
    assert set(before) == set(after)

    changed = sorted(name for name in before if ET.tostring(before[name]) != ET.tostring(after[name]))
    assert changed == sorted(f'{leg}_{part}_joint' for leg in LEGS for part in ('thigh', 'calf'))

    for leg in LEGS:
        for part, angle in stand_pose.STAND_POSE.items():
            name = f'{leg}_{part}_joint'
            before_pitch, after_pitch = origin(before[name])[1]['pitch'], origin(after[name])[1]['pitch']
            assert before_pitch == 0.0
            assert after_pitch == pytest.approx(angle, abs=1e-6)
            # 关节限位同步平移同一个角度：能到达的姿态范围和原来完全一样
            (low, high), (new_low, new_high) = limits(before[name]), limits(after[name])
            assert new_low == pytest.approx(low - angle, abs=1e-5)
            assert new_high == pytest.approx(high - angle, abs=1e-5)
        # 髋关节没动
        assert ET.tostring(before[f'{leg}_hip_joint']) == ET.tostring(after[f'{leg}_hip_joint'])


def test_zero_joint_angles_now_mean_the_standing_pose(original):
    stand = {f'{leg}_{part}_joint': angle for leg in LEGS for part, angle in stand_pose.STAND_POSE.items()}
    moved = stand_pose.to_stand_zero_urdf(original)

    assert foot_height(moved, {}) == pytest.approx(foot_height(original, stand), abs=1e-4)
    # 改了零位之后，关节角全为 0 时脚离地 2–5 cm：一出生就悬空，不会插进地面
    assert 0.02 < foot_height(moved, {}) < 0.05


def test_meshes_and_the_rest_of_the_model_are_untouched(original):
    before, after = ET.fromstring(original), ET.fromstring(stand_pose.to_stand_zero_urdf(original))
    assert [m.get('filename') for m in before.iter('mesh')] == [m.get('filename') for m in after.iter('mesh')]
    assert [l.get('name') for l in before.findall('link')] == [l.get('name') for l in after.findall('link')]
    assert [p.findtext('name') for p in before.iter('plugin')] == [p.findtext('name') for p in after.iter('plugin')]


def test_a_model_without_the_four_legs_is_rejected():
    with pytest.raises(ValueError, match='期望改 8 个关节'):
        stand_pose.to_stand_zero_urdf('<robot name="x"><link name="a"/><link name="b"/>'
                                      '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
                                      '</joint></robot>')


def test_command_line_reads_a_urdf_from_standard_input(original, monkeypatch):
    monkeypatch.setattr('sys.stdin', io.StringIO(original))
    output = io.StringIO()
    monkeypatch.setattr('sys.stdout', output)

    stand_pose.main([])

    assert output.getvalue() == stand_pose.to_stand_zero_urdf(original)


def test_command_line_expands_the_xacro_itself(original, capsys):
    assert stand_pose.main(['--xacro', str(MODEL)]) is None

    assert capsys.readouterr().out == stand_pose.to_stand_zero_urdf(original)


def test_broken_xacro_is_reported_not_swallowed(tmp_path):
    broken = tmp_path / 'broken.xacro'
    broken.write_text('<robot name="x"><link name="a"></robot>')

    with pytest.raises(RuntimeError, match='xacro 展开失败'):
        stand_pose.expand_xacro(broken)
