"""Go2 建图模型的自检：能展开、URDF 合法，Gazebo 转换后的插件 / 传感器 / 话题和桥接、SLAM 配置对得上。

模型是“站姿的 Go2 + 两个隐藏的驱动轮 + 两个抬高的随动轮”，行走用 DiffDrive，里程计用机身的真实位姿。
这里把 2026-12-13～15 实跑踩出来的几条结论固定下来，每一条都有对应的实测（详见 docs/superpowers/specs 里的设计文档）：

  - 不能用 VelocityControl：会让物理发散；
  - 站姿必须是关节的零位：否则一出生脚插进地面；
  - 关节控制器增益只能是 200 / 0.5：100 / 10 数值不稳定会把整机推得漂移，30 / 0.3 太软腿跟不上步态；
  - 驱动轮接地、随动轮抬高 3 mm：支撑件贴地或换成球都会让驱动轮打滑；
  - 里程计必须来自 OdometryPublisher（机身真实位姿），不能用 DiffDrive 按轮子推算的那份：
    轮子从静止开始转向会打滑，按轮子算会多报约 10°，之后整车斜着开、撞墙卡死；
  - SLAM 的匹配核宽 0.02、角度搜索 0.5° 一档：上游默认值下位姿一圈漂 2.4° 且不被修正，地图重影。

需要先 source ROS（要用到 xacro、check_urdf、gz 三个命令）。
"""
import importlib.util
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from ros2_demo_go2_mapping import gait_anim, stand_pose

PKG_DIR = Path(__file__).resolve().parents[1]
MODEL = PKG_DIR / 'urdf' / 'go2_mapping.urdf.xacro'
BRIDGE = PKG_DIR / 'config' / 'go2_bridge.yaml'
SLAM = PKG_DIR / 'config' / 'slam_params.yaml'
DESCRIPTION = PKG_DIR.parent / 'ros2_demo_description'
SIM_LAUNCH = PKG_DIR / 'launch' / 'sim.launch.py'

LEGS = ('FL', 'FR', 'RL', 'RR')
JOINTS = [f'{leg}_{joint}_joint' for leg in LEGS for joint in ('hip', 'thigh', 'calf')]
DRIVE_WHEELS = ('left_wheel', 'right_wheel')
TRAILER_WHEELS = ('front_wheel', 'back_wheel')   # 随动轮：不驱动，比驱动轮高 3 mm
WHEEL_RADIUS = 0.03
WHEEL_SEPARATION = 0.30
TRAILER_CLEARANCE = 0.003    # 随动轮比驱动轮多离地 3 mm
P_GAIN, D_GAIN = 200.0, 0.5   # 实测稳定且能跟上步态目标的控制器增益
LIDAR_HEIGHT = 0.44          # 雷达离地高度；test_world_20x15.py 用同一个值判断障碍物可见性
LIDAR_RANGE = 25.0           # 20×15 厂房对角线 25 m
LIDAR_SAMPLES = 360


def load_launch_module():
    spec = importlib.util.spec_from_file_location(
        'go2_sim_launch', SIM_LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def urdf_text():
    """和 sim.launch.py 用的完全一样：xacro 展开，再把站姿设成关节的零位。"""
    return stand_pose.to_stand_zero_urdf(stand_pose.expand_xacro(MODEL))


@pytest.fixture(scope='module')
def urdf(urdf_text):
    return ET.fromstring(urdf_text)


@pytest.fixture(scope='module')
def sdf(urdf_text, tmp_path_factory):
    """URDF 转成 SDF 的结果：ros_gz_sim create 放车时 Gazebo 做的就是这一步。"""
    urdf_file = tmp_path_factory.mktemp('go2_model') / 'go2_mapping.urdf'
    urdf_file.write_text(urdf_text)
    proc = subprocess.run(['gz', 'sdf', '-p', str(urdf_file)],
                          capture_output=True, text=True)
    assert proc.returncode == 0, f'gz sdf -p 失败:\n{proc.stdout}{proc.stderr}'
    return ET.fromstring(proc.stdout)


def joint_origin(root, name):
    joint = root.find(f"joint[@name='{name}']")
    assert joint is not None, f'缺少关节 {name}'
    element = joint.find('origin')
    xyz = [float(v) for v in (element.get('xyz') if element is not None else '0 0 0').split()]
    return dict(zip('xyz', xyz))


def link_radius(root, link):
    return float(root.find(f"link[@name='{link}']/collision/geometry/cylinder").get('radius'))


def foot_bottom_height(root):
    """站姿（关节角全为 0）下 FL 脚底离地多少米。只处理绕 y 轴的转动。"""
    height, tilt = 0.0, 0.0
    for name in ('base_footprint_joint', 'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint', 'FL_foot_joint'):
        joint = root.find(f"joint[@name='{name}']")
        x, _, z = (float(v) for v in joint.find('origin').get('xyz').split())
        _, pitch, _ = (float(v) for v in joint.find('origin').get('rpy', '0 0 0').split())
        height += -x * math.sin(tilt) + z * math.cos(tilt)
        tilt += pitch
    return height - float(root.find("link[@name='FL_foot']/collision/geometry/sphere").get('radius'))


def plugins(root, name):
    return [plugin for plugin in root.iter('plugin') if plugin.get('name') == name]


# --------------------------------------------------------------------------
# URDF
# --------------------------------------------------------------------------
def test_model_is_a_valid_urdf_rooted_at_base_footprint(urdf_text, tmp_path):
    urdf_file = tmp_path / 'go2_mapping.urdf'
    urdf_file.write_text(urdf_text)
    proc = subprocess.run(['check_urdf', str(urdf_file)], capture_output=True, text=True)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert 'root Link: base_footprint' in proc.stdout


def test_model_reuses_the_go2_description_instead_of_copying_it(urdf):
    # 12 个腿关节都来自 ros2_demo_description 的 model.urdf，这里只加了四个行走用的轮子，不改原模型
    actuated = [j.get('name') for j in urdf.findall('joint')
                if j.get('type') in ('revolute', 'continuous')]
    assert sorted(actuated) == sorted(JOINTS + [f'{wheel}_joint' for wheel in DRIVE_WHEELS + TRAILER_WHEELS])
    for mesh in urdf.iter('mesh'):
        prefix = 'package://ros2_demo_description/'
        assert mesh.get('filename').startswith(prefix)
        assert (DESCRIPTION / mesh.get('filename')[len(prefix):]).is_file()


def test_only_the_two_drive_wheels_touch_the_ground(urdf):
    """驱动轮的最低点正好在地面；随动轮比驱动轮高 3 mm，平时不接地。"""
    assert link_radius(urdf, 'left_wheel_link') == WHEEL_RADIUS
    for wheel in DRIVE_WHEELS:
        lowest = joint_origin(urdf, f'{wheel}_joint')['z'] - link_radius(urdf, f'{wheel}_link')
        assert abs(lowest) < 1e-9, f'{wheel} 的最低点离地 {lowest * 1000:.1f} mm，应该在 0'
    drive_center = joint_origin(urdf, 'left_wheel_joint')['z']
    for wheel in TRAILER_WHEELS:
        clearance = joint_origin(urdf, f'{wheel}_joint')['z'] - link_radius(urdf, f'{wheel}_link') - drive_center + WHEEL_RADIUS
        assert clearance == pytest.approx(TRAILER_CLEARANCE, abs=1e-9), \
            f'{wheel} 应该比驱动轮高 {TRAILER_CLEARANCE * 1000:.0f} mm，实际 {clearance * 1000:.1f} mm'
    left = joint_origin(urdf, 'left_wheel_joint')['y']
    right = joint_origin(urdf, 'right_wheel_joint')['y']
    assert abs(left - right - WHEEL_SEPARATION) < 1e-9
    front, back = (joint_origin(urdf, f'{wheel}_joint')['x'] for wheel in TRAILER_WHEELS)
    assert front > 0.15 and back < -0.15 and abs(front + back) < 1e-9, '随动轮要一前一后，才接得住前后两个方向'


def test_feet_clear_the_ground_in_the_standing_pose(urdf):
    """腿只负责保持站姿和外观：四只脚离地 2–5 cm，悬空、不参与受力。"""
    clearance = foot_bottom_height(urdf)
    assert 0.02 < clearance < 0.05, f'足底离地 {clearance * 1000:.0f} mm'
    # 机身靠一个随动轮接住时最多倾斜这么多，脚仍然不着地
    max_tilt = math.atan2(TRAILER_CLEARANCE, joint_origin(urdf, 'front_wheel_joint')['x'])
    lowest_foot = clearance - 0.25 * math.sin(max_tilt)
    assert lowest_foot > 0.02


def test_wheels_have_no_visual(urdf):
    for wheel in DRIVE_WHEELS + TRAILER_WHEELS:
        link = urdf.find(f"link[@name='{wheel}_link']")
        assert link.find('visual') is None, f'{wheel}_link 应该是看不见的'
        assert link.find('collision') is not None, wheel


def test_lidar_is_mounted_at_the_expected_height_above_the_body(urdf):
    base_height = joint_origin(urdf, 'base_footprint_joint')['z']
    scan_height = joint_origin(urdf, 'base_scan_joint')['z']
    assert abs(base_height + scan_height - LIDAR_HEIGHT) < 1e-9
    # 机身的最高点（碰撞盒顶面）要低于雷达，否则雷达会被自己挡住
    body = urdf.find("link[@name='base']/collision/geometry/box").get('size').split()
    head_top = (joint_origin(urdf, 'Head_upper_joint')['z']
                + float(urdf.find("link[@name='Head_upper']/collision/geometry/cylinder")
                        .get('length')) / 2.0)
    assert max(float(body[2]) / 2.0, head_top) < scan_height


def test_twelve_joint_controllers_hold_the_standing_pose_with_stable_gains(urdf):
    controllers = plugins(urdf, 'gz::sim::systems::JointPositionController')
    assert [c.findtext('joint_name') for c in controllers] == JOINTS
    for controller in controllers:
        joint = controller.findtext('joint_name')
        # 站姿就是零位，所以目标全是 0；机器人一出生就在站姿，不需要任何过渡
        assert float(controller.findtext('initial_position')) == 0.0
        assert float(controller.findtext('p_gain')) == P_GAIN
        assert float(controller.findtext('d_gain')) == D_GAIN
        assert controller.findtext('topic') == f'/go2/joints/{joint}/cmd_pos'


def test_launch_builds_the_robot_description_through_stand_pose():
    """接线检查：launch 必须自己完成“xacro 展开 + 站姿设为零位”这一步，robot_state_publisher 和放车用的是同一份结果。"""
    source = SIM_LAUNCH.read_text(encoding='utf-8')
    assert 'ros2_demo_go2_mapping.stand_pose --xacro ' in source
    # 本机的 launch 执行 Command 时不经过 shell，也不在列表元素之间补空格：不能写管道
    robot_description_block = source[source.index('robot_description = Command('):]
    robot_description_block = robot_description_block[:robot_description_block.index(')\n') + 1]
    assert '|' not in robot_description_block
    assert "' -m ros2_demo_go2_mapping.stand_pose --xacro '" in robot_description_block
    assert "go2_mapping.urdf.xacro'" in robot_description_block


# --------------------------------------------------------------------------
# 转换成 SDF 之后（Gazebo 实际加载的东西）
# --------------------------------------------------------------------------
def test_sdf_keeps_base_footprint_as_the_lumped_root_link(sdf):
    names = [link.get('name') for link in sdf.iter('link')]
    assert 'base_footprint' in names
    # 固定关节连接的 base、base_scan 被合并进 base_footprint，不再单独存在
    assert 'base' not in names and 'base_scan' not in names
    # 四个轮子各有自己的转动关节，是独立的连杆
    for wheel in DRIVE_WHEELS + TRAILER_WHEELS:
        assert f'{wheel}_link' in names
        (joint,) = [j for j in sdf.iter('joint') if j.get('name') == f'{wheel}_joint']
        assert joint.get('type') == 'revolute', f'{wheel}_joint 必须能转'


def test_sdf_drives_with_diff_drive_on_the_hidden_wheels(sdf):
    (plugin,) = plugins(sdf, 'gz::sim::systems::DiffDrive')
    model_name = load_launch_module().MODEL_NAME
    assert plugin.findtext('left_joint') == 'left_wheel_joint'
    assert plugin.findtext('right_joint') == 'right_wheel_joint'
    assert float(plugin.findtext('wheel_separation')) == WHEEL_SEPARATION
    assert float(plugin.findtext('wheel_radius')) == WHEEL_RADIUS
    assert plugin.findtext('topic') == f'/model/{model_name}/cmd_vel'
    # slam_toolbox 和 robot_state_publisher 用的三个 frame 名
    assert plugin.findtext('frame_id') == 'odom'
    assert plugin.findtext('child_frame_id') == 'base_footprint'
    # DiffDrive 按轮子推算的里程计和 TF 轮子一打滑就不准，必须放到没人用的话题上
    assert plugin.findtext('odom_topic') == f'/model/{model_name}/wheel_odom'
    assert plugin.findtext('tf_topic') == f'/model/{model_name}/wheel_tf'


def test_odometry_comes_from_the_true_body_pose(sdf):
    """/odom 和 odom → base_footprint 的 TF 必须由 OdometryPublisher（机身真实位姿）给出。
    用轮子推算的那份时，从静止转向会多报约 10°，之后整车斜着开、撞墙卡死（2026-12-14 实测）。"""
    (plugin,) = plugins(sdf, 'gz::sim::systems::OdometryPublisher')
    model_name = load_launch_module().MODEL_NAME
    assert plugin.findtext('odom_frame') == 'odom'
    assert plugin.findtext('robot_base_frame') == 'base_footprint'
    assert plugin.findtext('odom_topic') == '/odom'
    assert plugin.findtext('dimensions') == '2'
    # TF 话题名是这个插件固定生成的，桥接里写的必须一致
    assert plugin.find('tf_topic') is None, '本机的 OdometryPublisher 不认 tf_topic，TF 话题固定是 /model/<模型名>/pose'
    by_ros = {entry['ros_topic_name']: entry for entry in yaml.safe_load(BRIDGE.read_text(encoding='utf-8'))}
    assert by_ros['/tf']['gz_topic_name'] == f'/model/{model_name}/pose'
    assert by_ros['/odom']['gz_topic_name'] == '/odom'


def test_sdf_does_not_use_velocity_control(sdf):
    """VelocityControl 驱动带关节的 Go2 会让物理发散；模型里不能再出现它。"""
    assert plugins(sdf, 'gz::sim::systems::VelocityControl') == []


def test_sdf_publishes_all_twelve_joint_states(sdf):
    (plugin,) = plugins(sdf, 'gz::sim::systems::JointStatePublisher')
    assert plugin.findtext('topic') == '/joint_states'
    assert [item.text for item in plugin.findall('joint_name')] == JOINTS


def test_sdf_lidar_is_a_full_scan_whose_range_covers_the_factory(sdf):
    (sensor,) = [s for s in sdf.iter('sensor') if s.get('type') == 'gpu_lidar']
    assert sensor.findtext('topic') == '/scan'
    assert sensor.findtext('gz_frame_id') == 'base_scan'
    horizontal = sensor.find('ray/scan/horizontal')
    assert int(horizontal.findtext('samples')) == LIDAR_SAMPLES
    assert float(horizontal.findtext('max_angle')) - float(horizontal.findtext('min_angle')) > 6.28
    assert float(sensor.findtext('ray/range/max')) == LIDAR_RANGE
    # 雷达装在 base_footprint 正上方：扫描中心就是机器人的平面中心
    pose = [float(v) for v in sensor.findtext('pose', default='0 0 0 0 0 0').split()]
    assert abs(pose[0]) < 1e-9 and abs(pose[1]) < 1e-9
    assert abs(pose[2] - LIDAR_HEIGHT) < 1e-6


def test_sdf_front_camera_publishes_rgb_images(sdf):
    (sensor,) = [s for s in sdf.iter('sensor') if s.get('name') == 'go2_front_camera']
    assert sensor.get('type') == 'camera'
    assert sensor.findtext('topic') == '/front_camera/image_raw'
    assert sensor.findtext('gz_frame_id') == 'front_camera'
    assert float(sensor.findtext('update_rate')) == 10.0
    # gz sdf -p 按 17 位有效数字输出浮点数（1.7453292520000001），所以要转成数值再比
    assert float(sensor.findtext('camera/horizontal_fov')) == 1.745329252
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('camera/image/height') == '480'
    assert sensor.findtext('camera/image/format') == 'R8G8B8'
    assert float(sensor.findtext('camera/clip/near')) == 0.05
    # 远裁剪面要盖过整座厂房的对角线（约 25 m）
    assert float(sensor.findtext('camera/clip/far')) == 30.0


# --------------------------------------------------------------------------
# 步态动画的接线
# --------------------------------------------------------------------------
def test_gait_animation_commands_every_leg_joint_the_controllers_listen_on(urdf, sdf):
    """步态节点发的 12 路目标，必须正好是模型里 12 个关节控制器订阅的话题，并且每一路都在桥接里写全了。"""
    from ros2_demo_go2_mapping import gait

    controllers = {c.findtext('joint_name'): c.findtext('topic') for c in plugins(urdf, 'gz::sim::systems::JointPositionController')}
    assert sorted(controllers) == sorted(JOINTS) == sorted(gait_anim.JOINTS)
    bridges = {entry['ros_topic_name']: entry for entry in yaml.safe_load(BRIDGE.read_text(encoding='utf-8'))}
    for joint, topic in controllers.items():
        entry = bridges[topic]
        assert entry['gz_topic_name'] == topic, joint
        assert entry['ros_type_name'] == 'std_msgs/msg/Float64', joint
        assert entry['gz_type_name'] == 'gz.msgs.Double', joint
        assert entry['direction'] == 'ROS_TO_GZ', joint


def test_launch_starts_the_gait_animation():
    """接线检查：sim.launch.py 必须自己启动步态动画节点（声明了节点但没人启动，腿就不会迈）。"""
    source = SIM_LAUNCH.read_text(encoding='utf-8')
    assert "'-m', 'ros2_demo_go2_mapping.gait_anim'" in source
    block = source[source.index('gait_anim = ExecuteProcess('):]
    block = block[:block.index(')\n') + 1]
    assert '|' not in block, '本机 launch 的 Command 不经过 shell，不能写管道'


def test_gait_targets_keep_the_feet_above_the_ground_and_inside_joint_limits(urdf):
    """步态算出来的目标，经正运动学生效后脚底仍离地 ≥ 10 mm，且在限位以内。"""
    from ros2_demo_go2_mapping import gait

    assert gait.BASE_HEIGHT == pytest.approx(joint_origin(urdf, 'base_footprint_joint')['z'])
    assert gait.STANCE_CLEARANCE - gait.STAND_CLEARANCE == pytest.approx(-0.015, abs=1e-3)
    assert gait.LINK == pytest.approx(-joint_origin(urdf, 'FL_calf_joint')['z'])
    assert gait.FOOT_RADIUS == pytest.approx(
        float(urdf.find("link[@name='FL_foot']/collision/geometry/sphere").get('radius')))
    assert gait.THIGH_LIMITS == pytest.approx(
        (float(urdf.find("joint[@name='FL_thigh_joint']/limit").get('lower')),
         float(urdf.find("joint[@name='FL_thigh_joint']/limit").get('upper'))))


# --------------------------------------------------------------------------
# 模型、桥接、SLAM、launch 之间的一致性
# --------------------------------------------------------------------------
def test_slam_params_match_the_model():
    params = yaml.safe_load(SLAM.read_text(encoding='utf-8'))['slam_toolbox']['ros__parameters']
    assert params['odom_frame'] == 'odom'
    assert params['map_frame'] == 'map'
    assert params['base_frame'] == 'base_footprint'
    assert params['scan_topic'] == '/scan'
    assert params['mode'] == 'mapping'
    assert params['max_laser_range'] == LIDAR_RANGE


def test_slam_params_keep_the_settings_that_avoid_ghosting():
    """2026-12-15：上游默认值下外圈走完朝向会漂 2.4°，回到起点时没有被修正，地图出现重影。

    这两项是把那次建图的 bag 离线回放、每次只改一项验证出来的：smear 0.02 时一圈只漂 0.4°，
    角度 0.5° 一档时回到起点的修正能触发。不要顺手改回上游默认值。
    回放验证过无效、保持默认的几项见 docs/superpowers/specs/2026-12-15-go2-dock-spawn-and-loop-patrol-design.md。
    """
    params = yaml.safe_load(SLAM.read_text(encoding='utf-8'))['slam_toolbox']['ros__parameters']
    assert params['correlation_search_space_smear_deviation'] == 0.02, (
        '匹配核太宽（上游默认 0.1）会让位姿一圈漂 2°')
    assert params['coarse_angle_resolution'] == 0.0087, (
        '角度搜索 2° 一档太粗，回到起点时的修正不触发')


def test_bridge_wires_every_model_topic_both_ways():
    bridges = yaml.safe_load(BRIDGE.read_text(encoding='utf-8'))
    by_ros = {entry['ros_topic_name']: entry for entry in bridges}
    model_name = load_launch_module().MODEL_NAME

    expected = {
        '/clock': ('/clock', 'GZ_TO_ROS'),
        '/scan': ('/scan', 'GZ_TO_ROS'),
        '/front_camera/image_raw': ('/front_camera/image_raw', 'GZ_TO_ROS'),
        '/odom': ('/odom', 'GZ_TO_ROS'),
        '/tf': (f'/model/{model_name}/pose', 'GZ_TO_ROS'),
        '/joint_states': ('/joint_states', 'GZ_TO_ROS'),
        '/cmd_vel': (f'/model/{model_name}/cmd_vel', 'ROS_TO_GZ'),
    }
    for joint in JOINTS:
        expected[f'/go2/joints/{joint}/cmd_pos'] = (f'/go2/joints/{joint}/cmd_pos', 'ROS_TO_GZ')
    assert set(by_ros) == set(expected), f'桥接里多了或少了话题: {sorted(by_ros)}'
    for ros_topic, (gz_topic, direction) in expected.items():
        entry = by_ros[ros_topic]
        assert entry['gz_topic_name'] == gz_topic, ros_topic
        assert entry['direction'] == direction, ros_topic
        assert entry['ros_type_name'] and entry['gz_type_name'], ros_topic


def test_bridge_topic_types_are_the_ones_gazebo_plugins_speak():
    by_ros = {entry['ros_topic_name']: entry
              for entry in yaml.safe_load(BRIDGE.read_text(encoding='utf-8'))}
    assert by_ros['/tf']['gz_type_name'] == 'gz.msgs.Pose_V'        # OdometryPublisher 的 TF 话题
    assert by_ros['/odom']['gz_type_name'] == 'gz.msgs.Odometry'
    assert by_ros['/scan']['gz_type_name'] == 'gz.msgs.LaserScan'
    assert by_ros['/joint_states']['gz_type_name'] == 'gz.msgs.Model'
    assert by_ros['/cmd_vel']['gz_type_name'] == 'gz.msgs.Twist'
    assert by_ros['/cmd_vel']['ros_type_name'] == 'geometry_msgs/msg/Twist'
    assert by_ros['/front_camera/image_raw']['gz_type_name'] == 'gz.msgs.Image'     # 前置巡检相机
    assert by_ros['/front_camera/image_raw']['ros_type_name'] == 'sensor_msgs/msg/Image'
