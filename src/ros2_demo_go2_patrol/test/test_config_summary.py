"""config_summary 的测试：核心参数都要出现在打印出来的文字里，配置有问题时要报错。"""
from pathlib import Path

from ros2_demo_go2_patrol import config_summary
from ros2_demo_go2_patrol.patrol_config import load_patrol_config

PKG = Path(__file__).resolve().parents[1]
GO2_CONFIG = PKG / 'config' / 'go2_factory_20x15.yaml'


def test_summary_lists_every_point_the_frames_and_the_core_parameters():
    config = load_patrol_config(GO2_CONFIG)
    text = config_summary.format_summary(config)

    assert '12 个巡检点' in text and '6 台设备' in text
    for waypoint in config.waypoints:
        assert waypoint.name in text, waypoint.name
        assert waypoint.device in text, waypoint.device
    assert 'base_frame=base_footprint' in text
    assert 'front_camera' in text and '/front_camera/image_raw' in text
    assert '充电点：charger' in text
    for fragment in ('最多 1 次', '30 s', '120 s', '0.03 m/s', '0.05 rad/s',
                     '100–1200 lux', '0.25–4', '0.5', '35% → 100%', 'patrol_results'):
        assert fragment in text, fragment


def test_summary_shows_the_simulated_light_of_the_intentionally_dark_point():
    text = config_summary.format_summary(load_patrol_config(GO2_CONFIG))

    dark = next(line for line in text.splitlines() if 'machine_nc_left' in line)
    assert '80 lux' in dark, dark


def test_summary_says_when_there_is_no_charging_point(tmp_path):
    path = tmp_path / 'minimal.yaml'
    path.write_text('waypoints:\n  - {name: only, x: 0.0, y: 0.0}\n', encoding='utf-8')

    text = config_summary.format_summary(load_patrol_config(path))

    assert '1 个巡检点' in text and '充电点：没有配置' in text
    assert '中途电量不足：未配置' in text


def test_summary_shows_the_midrun_low_battery_trigger():
    text = config_summary.format_summary(load_patrol_config(GO2_CONFIG))

    assert '中途电量不足：machine_nc_left 之后' in text
    assert '15% < 20%' in text


def test_main_prints_the_summary_and_returns_zero(capsys):
    assert config_summary.main([str(GO2_CONFIG)]) == 0

    assert '巡检配置：map 坐标系' in capsys.readouterr().out


def test_main_reports_a_broken_config_and_returns_one(tmp_path, capsys):
    assert config_summary.main([str(tmp_path / 'missing.yaml')]) == 1

    assert '读取巡检配置失败' in capsys.readouterr().err


def test_command_line_arguments_ignore_the_ros_args_added_by_launch():
    """launch 启动节点时会在命令行末尾追加 `--ros-args ...`；参数解析必须跳过它，否则退出码是 2。"""
    args = config_summary.parse_args(['/tmp/x.yaml', '--ros-args', '-r', '__node:=summary'])

    assert args.config == '/tmp/x.yaml'
    assert config_summary.parse_args([]).config.endswith('go2_factory_20x15.yaml')
