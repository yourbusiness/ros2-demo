"""tools/map_check.py 的单元测试（不需要 ROS / Gazebo）。

运行：
  cd ~/Desktop/ros2-demo
  python3 -m pytest -q tools/test_map_check.py
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import map_check  # noqa: E402


def write_pgm(path: Path, width: int, height: int, pixels: bytes) -> None:
    path.write_bytes(b'P5\n%d %d\n255\n' % (width, height) + pixels)


def write_map(tmp_path: Path, width=10, height=10, pixels=None):
    if pixels is None:
        pixels = bytes([254]) * (width * height)
    yaml_path = tmp_path / 'map.yaml'
    yaml_path.write_text(
        'image: map.pgm\n'
        'mode: trinary\n'
        'resolution: 1.0\n'
        'origin: [0.0, 0.0, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8',
    )
    write_pgm(tmp_path / 'map.pgm', width, height, pixels)
    return yaml_path


def write_waypoints(tmp_path: Path, points):
    lines = ['frame_id: map', 'waypoints:']
    for name, x, y in points:
        lines += [f'  - name: {name}', f'    x: {x}', f'    y: {y}']
    path = tmp_path / 'points.yaml'
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return path


def test_read_pgm_parses_header_and_pixels(tmp_path):
    path = tmp_path / 'tiny.pgm'
    pixels = bytes([254, 0, 205, 254, 254, 0])
    write_pgm(path, 3, 2, pixels)

    width, height, maxval, parsed = map_check.read_pgm(path)

    assert (width, height, maxval) == (3, 2, 255)
    assert parsed == pixels


def test_main_all_waypoints_free(tmp_path, capsys):
    map_yaml = write_map(tmp_path)
    points = write_waypoints(
        tmp_path, [('a', 1.5, 1.5), ('b', 5.5, 5.5)])

    code = map_check.main([str(map_yaml), '--waypoints', str(points)])
    output = capsys.readouterr().out

    assert code == 0
    assert 'a' in output and 'OK' in output
    assert 'b' in output and 'OK' in output
    assert '所有航点在空闲格' in output


def test_main_detects_occupied_and_out_of_map(tmp_path, capsys):
    width = height = 10
    pixels = bytearray([254]) * (width * height)
    # 航点 (5.5, 5.5) -> mx=5, my=10-1-5=4 -> index 45
    pixels[4 * width + 5] = 0
    map_yaml = write_map(tmp_path, width, height, bytes(pixels))
    points = write_waypoints(
        tmp_path, [('blocked', 5.5, 5.5), ('outside', 20.0, 20.0)])

    code = map_check.main([str(map_yaml), '--waypoints', str(points)])
    output = capsys.readouterr().out

    assert code == 1
    assert 'blocked' in output and 'NOT_FREE' in output
    assert 'outside' in output and 'OUT_OF_MAP' in output


def test_load_waypoints_rejects_bool_coordinate(tmp_path):
    path = tmp_path / 'bad.yaml'
    path.write_text(
        'waypoints:\n  - name: bad\n    x: true\n    y: 0.0\n',
        encoding='utf-8',
    )

    with pytest.raises(ValueError, match='x 必须是数字'):
        map_check.load_waypoints(path)


def test_main_checks_charging_point_too(tmp_path, capsys):
    width = height = 10
    pixels = bytearray([254]) * (width * height)
    pixels[4 * width + 5] = 0          # (5.5, 5.5) 是障碍格
    map_yaml = write_map(tmp_path, width, height, bytes(pixels))
    path = tmp_path / 'points.yaml'
    path.write_text(
        'waypoints:\n  - name: ok\n    x: 1.5\n    y: 1.5\n'
        'charging_point:\n  name: charger\n  x: 5.5\n  y: 5.5\n',
        encoding='utf-8',
    )

    code = map_check.main([str(map_yaml), '--waypoints', str(path)])
    output = capsys.readouterr().out

    assert code == 1
    assert 'ok' in output and 'OK' in output
    assert 'charger' in output and 'NOT_FREE' in output
