"""出生点（充电点）位姿的读取：config/dock.yaml 是唯一出处。需要先构建本包（读的是安装后的 share 目录）。"""
import pytest

from ros2_demo_go2_mapping.dock_pose import DockPoseError, launch_value, load_dock_pose


def test_installed_dock_file_gives_the_pose_next_to_the_east_gate():
    pose = load_dock_pose()
    assert set(pose) == {'x', 'y', 'yaw'}
    assert all(isinstance(value, float) for value in pose.values())
    # 东墙 x = 10.0、大门门轨外沿 y = 1.64、北侧货架端头 y = 2.65：出生点在这段墙边里，车头朝墙
    assert 9.0 < pose['x'] < 10.0
    assert 1.7 < pose['y'] < 2.6
    assert pose['yaw'] == 0.0


@pytest.mark.parametrize(('text', 'reason'), [
    ('x: 1\n', r"缺少键 \['y', 'yaw'\]"),     # 缺键：一次把缺的都列出来
    ('x: a\ny: 0\nyaw: 0\n', '有限数字'),         # 不是数字
    ('x: .inf\ny: 0\nyaw: 0\n', '有限数字'),      # 不是有限数
    ('x: 1\ny: 0\nyaw: 0\nz: 0\n', '不认识的键'),  # 多余的键
    ('- 1\n', '键: 值'),                          # 不是映射
])
def test_bad_dock_file_is_rejected_with_a_reason(tmp_path, text, reason):
    path = tmp_path / 'dock.yaml'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(DockPoseError, match=reason):
        load_dock_pose(path)


def test_missing_dock_file_is_rejected(tmp_path):
    with pytest.raises(DockPoseError, match='读取出生点配置失败'):
        load_dock_pose(tmp_path / 'nope.yaml')


def test_launch_value_is_a_plain_decimal_string():
    assert launch_value(9.4) == '9.40'
    assert launch_value(0) == '0.00'
    assert launch_value(-1.5707963) == '-1.57'
