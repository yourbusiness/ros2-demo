"""包契约：launch、setup.py、package.xml、RViz 配置之间要对得上。

接线检查（声明-执行完整性）：launch 里声明要改写的键必须真的在共享参数文件里，
setup.py 里声明的入口必须对应一个真的定义了 main() 的模块，RViz 配置必须能被解析并显示巡检要看的话题。
大部分是静态检查，不连 ROS；只有加载 launch 模块的那一条需要 source 过 ROS（00_selftest.sh 会做）。
"""
import ast
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
import pytest

from ros2_demo_go2_mapping.dock_pose import load_dock_pose
from ros2_demo_robot_profile.robot_profile import resolve_robot_profile

PKG = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG.parents[1]
NAV_LAUNCH = PKG / 'launch' / 'navigation.launch.py'
PATROL_LAUNCH = PKG / 'launch' / 'patrol.launch.py'
SETUP = PKG / 'setup.py'
PACKAGE_XML = PKG / 'package.xml'
RVIZ = PKG / 'rviz' / 'patrol.rviz'
SHARED_NAV2_PARAMS = REPO_ROOT / 'src' / 'ros2_demo_navigation' / 'config' / 'nav2_params.yaml'
ENTRY_POINTS = {
    'go2_patrol_client': 'patrol_client',
    'go2_patrol_preflight': 'patrol_preflight',
    'go2_patrol_monitor': 'patrol_monitor',
    'go2_patrol_config_summary': 'config_summary',
}


def leaf_paths(node, prefix=()):
    """把嵌套的字典展平成 ((键路径), 值)。"""
    if isinstance(node, dict):
        for key, value in node.items():
            yield from leaf_paths(value, prefix + (key,))
    else:
        yield prefix, node


def load_launch_module(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_module_context():
    """求 launch 参数默认值用的空上下文。"""
    from launch import LaunchContext

    return LaunchContext()


# ---------------------------------------------------------------------------
# navigation.launch.py：只改写和机器人有关的值，而且这些键必须真的存在
# ---------------------------------------------------------------------------

def rewritten_values():
    """调用 navigation.launch.py 的 param_rewrites：键的顺序，以及不是初始位姿的那些静态值。"""
    module = load_launch_module(NAV_LAUNCH)
    profile = resolve_robot_profile('go2_sim')
    rewrites = module.param_rewrites(profile, 'IPX', 'IPY', 'IPYAW')
    initial_keys = {'initial_pose.x', 'initial_pose.y', 'initial_pose.yaw'}
    resolved = {key: value for key, value in rewrites.items() if key not in initial_keys}
    return list(rewrites), resolved


def test_navigation_launch_rewrites_the_robot_specific_values_from_profile():
    keys, resolved = rewritten_values()
    assert keys == [
        'robot_base_frame', 'base_frame_id', 'robot_radius',
        'scan_topic', 'odom_topic', 'laser_max_range', 'laser_min_range',
        'vx_max', 'wz_max',
        'initial_pose.x', 'initial_pose.y', 'initial_pose.yaw',
    ]
    # 改写的值都是字符串：RewrittenYaml 只接受字符串或 launch 表达式，写数字会让 launch 文件加载失败
    assert resolved == {
        'robot_base_frame': 'base_footprint',
        'base_frame_id': 'base_footprint',
        'robot_radius': '0.35',
        'scan_topic': '/scan',
        'odom_topic': '/odom',
        'laser_max_range': '25.0',
        'laser_min_range': '0.15',
        'vx_max': '0.5',
        'wz_max': '1.9',
    }


def test_rewritten_values_keep_the_parameter_types_of_the_shared_file():
    """用真正的 RewrittenYaml 改写一遍共享参数文件，改写后的每个值必须和原参数同类型。

    RewrittenYaml(convert_types=True) 按“有没有小数点”把字符串转成 float 或 int：profile 里的
    25.0 如果写成 "25"，就会变成整数覆盖原来的 double，AMCL 声明 laser_max_range 时抛
    InvalidParameterTypeException，进程直接 SIGABRT，RViz 里地图和代价地图都收不到。
    """
    from nav2_common.launch import RewrittenYaml

    module = load_launch_module(NAV_LAUNCH)
    profile = resolve_robot_profile('go2_sim')
    rewrites = module.param_rewrites(profile, '9.40', '2.15', '0.00')
    rewritten_path = RewrittenYaml(
        source_file=str(SHARED_NAV2_PARAMS),
        param_rewrites=rewrites,
        convert_types=True,
    ).perform(launch_module_context())
    try:
        rewritten = yaml.safe_load(Path(rewritten_path).read_text(encoding='utf-8'))
    finally:
        Path(rewritten_path).unlink(missing_ok=True)
    original = dict(leaf_paths(yaml.safe_load(SHARED_NAV2_PARAMS.read_text(encoding='utf-8'))))

    mismatches = []
    for path, value in leaf_paths(rewritten):
        if path and path[-1] in rewrites:
            old = original[path]
            if type(value) is not type(old):
                mismatches.append((path, rewrites[path[-1]], type(value).__name__, type(old).__name__))
    assert not mismatches, f'改写后参数类型变了（路径, 改写值, 改写后类型, 原类型）：{mismatches}'


def test_both_launch_files_build_their_launch_description():
    """真的调用 generate_launch_description()。

    只解析源码的测试抓不到“值的类型不对”这类错误：那种错误要到构造动作（比如 RewrittenYaml）时才出现，
    `ros2 launch --show-args` 就是在这一步失败的。这里不执行任何动作，所以不会启动仿真。
    """
    for launch, expected in (
        (NAV_LAUNCH, {'map', 'params_file', 'use_sim_time', 'autostart', 'use_composition',
                      'initial_pose_x', 'initial_pose_y', 'initial_pose_yaw'}),
        (PATROL_LAUNCH, {'world', 'headless', 'use_rviz', 'use_sim_time', 'map', 'params_file',
                         'autostart', 'use_composition', 'check_timeout', 'x_pose', 'y_pose',
                         'z_pose', 'yaw', 'initial_pose_x', 'initial_pose_y', 'initial_pose_yaw',
                         'vendor_launch', 'urdf_file'}),
    ):
        description = load_launch_module(launch).generate_launch_description()
        arguments = {action.name: action for action in description.entities
                     if isinstance(action, DeclareLaunchArgument)}
        assert expected <= set(arguments), (launch.name, expected - set(arguments))
        context = launch_module_context()
        defaults = {name: perform_substitutions(context, argument.default_value)
                    for name, argument in arguments.items()}
        assert defaults['map'].endswith('factory_20x15.yaml'), defaults['map']
        assert defaults['params_file'].endswith('nav2_params.yaml'), defaults['params_file']

    # 放车位置和 AMCL 初始位姿的默认值都来自建图包的 config/dock.yaml（出生点 = 充电点）。
    # 两处不一致时，机器人一出生在地图里的位置就是错的，巡检第一个目标就会导航失败。
    dock = load_dock_pose()
    spawn_arguments = {'x_pose': 'x', 'y_pose': 'y', 'yaw': 'yaw',
                       'initial_pose_x': 'x', 'initial_pose_y': 'y', 'initial_pose_yaw': 'yaw'}
    for launch in (NAV_LAUNCH, PATROL_LAUNCH):
        description = load_launch_module(launch).generate_launch_description()
        context = launch_module_context()
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument) and action.name in spawn_arguments:
                default = float(perform_substitutions(context, action.default_value))
                assert default == pytest.approx(dock[spawn_arguments[action.name]]), (
                    f'{launch.name} 的 {action.name} 不是 config/dock.yaml 里的出生点')


def test_every_rewritten_key_exists_where_the_go2_model_needs_it():
    """launch 按键名改写，所以这些键必须真的出现在共享参数文件里，而且是 TB3 的值。"""
    params = yaml.safe_load(SHARED_NAV2_PARAMS.read_text(encoding='utf-8'))
    leaves = dict(leaf_paths(params))

    def owners(key):
        return sorted(path[:-1] for path in leaves if path[-1] == key)

    assert owners('robot_base_frame') == [
        ('behavior_server', 'ros__parameters'),
        ('bt_navigator', 'ros__parameters'),
        ('global_costmap', 'global_costmap', 'ros__parameters'),
        ('local_costmap', 'local_costmap', 'ros__parameters')]
    assert {leaves[path + ('robot_base_frame',)] for path in owners('robot_base_frame')} == {'base_link'}
    assert owners('base_frame_id') == [
        ('amcl', 'ros__parameters'),
        ('collision_monitor', 'ros__parameters'),
        ('loopback_simulator', 'ros__parameters')]
    assert owners('robot_radius') == [
        ('global_costmap', 'global_costmap', 'ros__parameters'),
        ('local_costmap', 'local_costmap', 'ros__parameters')]
    assert owners('scan_topic') == [('amcl', 'ros__parameters')]
    assert owners('odom_topic') == [
        ('bt_navigator', 'ros__parameters'),
        ('velocity_smoother', 'ros__parameters')]
    assert owners('laser_max_range') == [('amcl', 'ros__parameters')]
    assert owners('laser_min_range') == [('amcl', 'ros__parameters')]
    assert owners('vx_max') == [('controller_server', 'ros__parameters', 'FollowPath')]
    assert owners('wz_max') == [('controller_server', 'ros__parameters', 'FollowPath')]
    for key in ('initial_pose.x', 'initial_pose.y', 'initial_pose.yaw'):
        assert owners(key) == [('amcl', 'ros__parameters')], key


def test_frames_the_launch_does_not_rewrite_already_match_the_go2_model():
    """Go2 模型没有 base_link。launch 只改写 robot_base_frame；名字相近、不会被改写的 base_frame_id
    必须在共享文件里本来就是 base_footprint，否则 AMCL、速度平滑器等还会去找不存在的坐标系。"""
    params = yaml.safe_load(SHARED_NAV2_PARAMS.read_text(encoding='utf-8'))
    leaves = dict(leaf_paths(params))
    base_frame_ids = {path: value for path, value in leaves.items() if path[-1] == 'base_frame_id'}
    assert base_frame_ids, '共享参数文件里没有 base_frame_id'
    assert set(base_frame_ids.values()) == {'base_footprint'}, base_frame_ids


def test_navigation_launch_uses_nav2_bringup_with_localization_only():
    source = NAV_LAUNCH.read_text(encoding='utf-8')
    assert "'bringup_launch.py'" in source and "get_package_share_directory('nav2_bringup')" in source
    assert "'slam': 'False'" in source
    assert "'use_localization': 'True'" in source


# ---------------------------------------------------------------------------
# patrol.launch.py：复用建图包的仿真，接上自己的导航层、RViz 和体检
# ---------------------------------------------------------------------------

def test_patrol_launch_reuses_the_mapping_sim_and_wires_every_layer():
    source = PATROL_LAUNCH.read_text(encoding='utf-8')
    for needle in ("get_package_share_directory('ros2_demo_go2_mapping')", "'sim.launch.py'",
                   "'navigation.launch.py'", "executable='go2_patrol_preflight'",
                   "package='rviz2'", "'patrol.rviz'"):
        assert needle in source, needle
    # 四层都要真正加进 LaunchDescription（声明了却没启动，等于没有）
    for name in ('bringup', 'navigation', 'rviz', 'preflight'):
        assert f'\n        {name},\n' in source, f'{name} 没有加进 LaunchDescription'


def test_patrol_launch_forwards_the_map_to_the_navigation_layer():
    source = PATROL_LAUNCH.read_text(encoding='utf-8')
    block = source[source.index("'navigation.launch.py'"):]
    block = block[:block.index(')\n')]
    for argument in ("'map': map_yaml", "'params_file': params_file", "'use_sim_time': use_sim_time",
                     "'autostart': autostart", "'use_composition': use_composition"):
        assert argument in block, argument


def test_default_map_is_the_promoted_mapping_result():
    for launch in (NAV_LAUNCH, PATROL_LAUNCH):
        path = Path(load_launch_module(launch).default_map_yaml())
        assert path.parts[-4:] == ('src', 'ros2_demo_go2_mapping', 'maps', 'factory_20x15.yaml'), path
        if not (path.is_file() and path.with_suffix('.pgm').is_file()):
            pytest.skip(f'还没有正式地图（{path}）：先按 docs/mapping/mapping.md 建图并转正')


# ---------------------------------------------------------------------------
# setup.py / package.xml：入口和依赖
# ---------------------------------------------------------------------------

def test_setup_installs_runtime_resources_and_every_entry_point_has_a_main():
    source = SETUP.read_text(encoding='utf-8')
    for resource in ('launch/*.py', 'config/*.yaml', 'rviz/*.rviz', 'scripts/*.sh'):
        assert resource in source, resource
    for executable, module_name in ENTRY_POINTS.items():
        assert f'{executable} = ros2_demo_go2_patrol.{module_name}:main' in source, executable
        module = PKG / 'ros2_demo_go2_patrol' / f'{module_name}.py'
        assert module.is_file(), module
        tree = ast.parse(module.read_text(encoding='utf-8'))
        assert any(isinstance(node, ast.FunctionDef) and node.name == 'main'
                   for node in tree.body), f'{module} 里没有 main()'


def test_package_xml_declares_what_is_reused_and_no_image_libraries():
    root = ET.parse(PACKAGE_XML).getroot()
    names = {child.text.strip() for child in root
             if child.tag in ('depend', 'exec_depend', 'build_depend', 'test_depend')
             and child.text and child.text.strip()}
    for dependency in ('ros2_demo_patrol', 'ros2_demo_go2_mapping', 'ros2_demo_navigation',
                       'nav2_bringup', 'nav2_common', 'nav2_rviz_plugins', 'rviz2',
                       'sensor_msgs', 'tf2_ros', 'nav2_msgs'):
        assert dependency in names, dependency
    forbidden = {'cv_bridge', 'python3-opencv', 'python3-pil', 'pillow', 'opencv'}
    assert not names & forbidden, names & forbidden


# ---------------------------------------------------------------------------
# RViz 配置
# ---------------------------------------------------------------------------

def _display(display):
    return display.get('Name'), display.get('Class', ''), display


def test_rviz_config_parses_and_shows_what_patrol_needs():
    config = yaml.safe_load(RVIZ.read_text(encoding='utf-8'))
    displays = config['Visualization Manager']['Displays']
    by_name = {display['Name']: display for display in displays}
    assert config['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'
    expected_topics = {
        'Map': '/map', 'Global Costmap': '/global_costmap/costmap',
        'Local Costmap': '/local_costmap/costmap', 'Global Plan': '/plan',
        'Local Plan': '/local_plan', 'Amcl Particles': '/particle_cloud',
        'LaserScan': '/scan', 'Front Camera': '/front_camera/image_raw',
    }
    for name, topic in expected_topics.items():
        assert by_name[name]['Topic']['Value'] == topic, name
        assert by_name[name]['Enabled'] is True, name
    assert by_name['RobotModel']['Enabled'] is True
    assert by_name['RobotModel']['Description Topic']['Value'] == '/robot_description'
    # Jazzy 的 AMCL 发 nav2_msgs/ParticleCloud，rviz_default_plugins 的 PoseArray 订阅类型对不上，
    # 会在 /particle_cloud 上多出一个 geometry_msgs/PoseArray 类型，rosbag2 录包时报
    # “has more than one type associated”。
    assert by_name['Amcl Particles']['Class'] == 'nav2_rviz_plugins/ParticleCloud'


def test_rviz_config_only_uses_available_display_types():
    config = yaml.safe_load(RVIZ.read_text(encoding='utf-8'))
    classes = [display['Class'] for display in config['Visualization Manager']['Displays']]
    allowed = ('rviz_default_plugins/', 'nav2_rviz_plugins/ParticleCloud')
    assert classes and all(name.startswith(allowed) for name in classes), classes
