#!/usr/bin/env python3
"""检查 PGM/YAML 地图，并确认巡检航点是否落在空闲格。

用法：
  python3 tools/map_check.py src/ros2_demo_navigation/maps/factory_12x10.yaml
  python3 tools/map_check.py src/ros2_demo_navigation/maps/factory_12x10.yaml \
      --waypoints src/ros2_demo_patrol/config/factory_points.yaml

退出码：
  0 = 地图可读；若给了 --waypoints，则所有航点都是空闲格
  1 = 有航点不在地图内或不是空闲格
  2 = 文件 / 格式错误
"""

import argparse
import math
import sys
from pathlib import Path

import yaml

FREE_MIN = 250          # map_saver_cli: 空闲 254, 未知 205, 障碍 0
OCCUPIED_MAX = 50
LOCAL_FREE_RADIUS_M = 0.3
LOCAL_FREE_RATIO_MIN = 0.5


def read_pgm(path: Path):
    """读取二进制 PGM (P5)，返回 (width, height, maxval, pixels)。

    不依赖 Pillow / OpenCV；只解析 PGM 头部和原始像素。
    """
    data = path.read_bytes()
    if not data.startswith(b'P5'):
        raise ValueError(f'{path} 不是二进制 PGM (P5)')

    pos = 2
    tokens = []
    while len(tokens) < 3:
        while pos < len(data) and data[pos:pos + 1] in b' \t\r\n':
            pos += 1
        if pos >= len(data):
            raise ValueError(f'{path} 头部被截断')
        if data[pos:pos + 1] == b'#':
            while pos < len(data) and data[pos:pos + 1] != b'\n':
                pos += 1
            continue
        start = pos
        while pos < len(data) and data[pos:pos + 1] not in b' \t\r\n':
            pos += 1
        tokens.append(int(data[start:pos]))

    width, height, maxval = tokens
    # maxval 之后只允许一个空白字符；兼容 CRLF。
    if data[pos:pos + 2] == b'\r\n':
        pos += 2
    elif data[pos:pos + 1] in b' \t\r\n':
        pos += 1
    else:
        raise ValueError(f'{path} 在 maxval 后缺少空白字符')

    expected = width * height
    pixels = data[pos:pos + expected]
    if len(pixels) != expected:
        raise ValueError(
            f'{path} 像素数据不足：期望 {expected} 字节，实际 {len(pixels)}')
    return width, height, maxval, pixels


def _parse_point(item, path: Path, label: str):
    name = item.get('name')
    x = item.get('x')
    y = item.get('y')
    if not isinstance(name, str) or not name:
        raise ValueError(f'{path} {label}缺少 name')
    for key, value in (('x', x), ('y', y)):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(
                f'{path} {label}的 {key} 必须是数字')
    return (name, float(x), float(y))


def load_waypoints(path: Path):
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'{path} 顶层必须是映射')
    waypoints = data.get('waypoints')
    if not isinstance(waypoints, list) or not waypoints:
        raise ValueError(f'{path} 的 waypoints 必须是非空列表')

    result = []
    for index, item in enumerate(waypoints):
        if not isinstance(item, dict):
            raise ValueError(f'{path} 第 {index + 1} 个航点不是映射')
        result.append(_parse_point(item, path, f'第 {index + 1} 个航点'))
    if 'charging_point' in data:
        charging_point = data['charging_point']
        if not isinstance(charging_point, dict):
            raise ValueError(f'{path} 的 charging_point 不是映射')
        result.append(_parse_point(charging_point, path, 'charging_point'))
    return data.get('frame_id', 'map'), result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', type=Path, help='地图 YAML 文件')
    parser.add_argument(
        '--waypoints', type=Path, default=None,
        help='可选：巡检航点 YAML；给了就逐个检查是否在空闲格（有 charging_point 时也一起检查）')
    args = parser.parse_args(argv)

    try:
        meta = yaml.safe_load(args.map_yaml.read_text(encoding='utf-8'))
        if not isinstance(meta, dict):
            raise ValueError(f'{args.map_yaml} 顶层必须是映射')
        resolution = float(meta['resolution'])
        origin = meta['origin']
        if len(origin) < 2:
            raise ValueError(f'{args.map_yaml} 的 origin 至少要有 2 个值')
        origin_x, origin_y = float(origin[0]), float(origin[1])
    except (OSError, KeyError, TypeError, ValueError) as exc:
        print(f'读取地图 YAML 失败: {exc}', file=sys.stderr)
        return 2

    pgm_path = args.map_yaml.with_suffix('.pgm')
    try:
        width, height, maxval, pixels = read_pgm(pgm_path)
    except (OSError, ValueError) as exc:
        print(f'读取 PGM 失败: {exc}', file=sys.stderr)
        return 2

    total = width * height
    occupied = sum(1 for p in pixels if p < OCCUPIED_MAX)
    free = sum(1 for p in pixels if p >= FREE_MIN)
    unknown = total - occupied - free

    print(f'map_yaml   = {args.map_yaml}')
    print(f'pgm        = {pgm_path}')
    print(f'size       = {width} x {height}  (maxval={maxval})')
    print(f'resolution = {resolution} m/格')
    print(f'origin     = [{origin_x}, {origin_y}, ...]')
    print(f'free={free} occupied={occupied} unknown={unknown} total={total}')
    if total:
        print(f'free_ratio = {free / total:.1%}')

    if args.waypoints is None:
        return 0

    try:
        frame_id, waypoints = load_waypoints(args.waypoints)
    except (OSError, ValueError) as exc:
        print(f'读取航点失败: {exc}', file=sys.stderr)
        return 2

    print(f'frame_id   = {frame_id}')
    print()
    print(f'{"name":14s} {"pixel":>14s} {"value":>6s} '
          f'{"free_0.3m":>11s} {"status":>8s}')

    radius = max(1, int(LOCAL_FREE_RADIUS_M / resolution))
    failures = 0
    for name, x, y in waypoints:
        mx = math.floor((x - origin_x) / resolution)
        my = height - 1 - math.floor((y - origin_y) / resolution)

        pixel = f'({mx},{my})'
        if not (0 <= mx < width and 0 <= my < height):
            print(f'{name:14s} {pixel:>14s} {"-":>6s} '
                  f'{"-":>11s} {"OUT_OF_MAP":>8s}')
            failures += 1
            continue

        value = pixels[my * width + mx]
        free_n = 0
        total_n = 0
        for yy in range(max(0, my - radius), min(height, my + radius + 1)):
            row = yy * width
            for xx in range(max(0, mx - radius), min(width, mx + radius + 1)):
                total_n += 1
                if pixels[row + xx] >= FREE_MIN:
                    free_n += 1
        ratio = free_n / total_n if total_n else 0.0

        if value < FREE_MIN:
            status = 'NOT_FREE'
            failures += 1
        elif ratio < LOCAL_FREE_RATIO_MIN:
            status = 'WARN'
        else:
            status = 'OK'

        ratio_text = f'{ratio:.0%}'
        print(f'{name:14s} {pixel:>14s} {value:>6d} '
              f'{ratio_text:>11s} {status:>8s}')

    print()
    if failures:
        print(f'结果：{failures} 个航点不可用，先不要进入导航阶段。')
        return 1
    print('结果：所有航点在空闲格。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
