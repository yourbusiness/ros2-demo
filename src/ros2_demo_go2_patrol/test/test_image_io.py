"""相机图像转 RGB PNG 的单元测试（不需要 ROS）。"""

import binascii
from pathlib import Path
import struct
import zlib

import pytest

from ros2_demo_go2_patrol import image_io
from ros2_demo_go2_patrol.image_io import (
    ImageDataError,
    encode_png,
    image_to_rgb,
    save_image_png,
)

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


class FakeImage:
    """模拟 sensor_msgs/Image 的最小鸭子类型。"""

    def __init__(self, width, height, encoding, data, step=None):
        self.width = width
        self.height = height
        self.encoding = encoding
        self.data = data
        if step is None:
            channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
            self.step = width * channels.get(encoding, 3)
        else:
            self.step = step


def parse_png(raw: bytes) -> dict[bytes, bytes]:
    """校验 PNG 签名与每个 chunk 的 CRC32，返回 {chunk_type: payload}。"""
    assert raw[:8] == PNG_SIGNATURE
    chunks = {}
    offset = 8
    while offset < len(raw):
        (length,) = struct.unpack('>I', raw[offset:offset + 4])
        kind = raw[offset + 4:offset + 8]
        payload = raw[offset + 8:offset + 8 + length]
        (crc,) = struct.unpack('>I', raw[offset + 8 + length:offset + 12 + length])
        expected_crc = binascii.crc32(kind + payload) & 0xffffffff
        assert crc == expected_crc
        chunks[kind] = chunks.get(kind, b'') + payload
        offset += 12 + length
    assert offset == len(raw)
    return chunks


def test_rgb8_save_round_trip_and_ihdr(tmp_path):
    img = FakeImage(2, 1, 'rgb8', bytes([255, 0, 0, 0, 255, 0]))
    out = save_image_png(img, tmp_path / 'nested' / 'frame.png')

    assert out == tmp_path / 'nested' / 'frame.png'
    assert out.is_file()
    chunks = parse_png(out.read_bytes())
    assert set(chunks) == {b'IHDR', b'IDAT', b'IEND'}

    width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
        '>IIBBBBB', chunks[b'IHDR']
    )
    assert (width, height) == (2, 1)
    assert (bit_depth, color_type, comp, filt, interlace) == (8, 2, 0, 0, 0)
    assert zlib.decompress(chunks[b'IDAT']) == bytes([0, 255, 0, 0, 0, 255, 0])
    assert chunks[b'IEND'] == b''


def test_bgr8_swaps_red_and_blue():
    img = FakeImage(2, 1, 'bgr8', bytes([10, 20, 30, 40, 50, 60]))
    width, height, rgb = image_to_rgb(img)
    assert (width, height) == (2, 1)
    assert rgb == bytes([30, 20, 10, 60, 50, 40])


def test_rgba8_and_bgra8_drop_alpha():
    rgba = FakeImage(1, 1, 'rgba8', bytes([10, 20, 30, 128]))
    assert image_to_rgb(rgba) == (1, 1, bytes([10, 20, 30]))

    bgra = FakeImage(1, 1, 'bgra8', bytes([10, 20, 30, 255]))
    assert image_to_rgb(bgra) == (1, 1, bytes([30, 20, 10]))


def test_mono8_expands_to_grey_rgb():
    img = FakeImage(2, 1, 'mono8', bytes([0, 127]))
    assert image_to_rgb(img) == (2, 1, bytes([0, 0, 0, 127, 127, 127]))


def test_row_padding_is_honoured():
    # 每行 1 个 RGB 像素 + 1 字节 padding，共 2 行
    data = bytes([10, 20, 30, 99, 40, 50, 60, 88])
    img = FakeImage(width=1, height=2, encoding='rgb8', data=data, step=4)
    assert image_to_rgb(img) == (1, 2, bytes([10, 20, 30, 40, 50, 60]))


def test_exposure_gain_scales_and_clips_at_255():
    img = FakeImage(2, 1, 'rgb8', bytes([100, 150, 200, 50, 128, 255]))
    _, _, rgb = image_to_rgb(img, exposure_gain=2.0)
    assert rgb == bytes([200, 255, 255, 100, 255, 255])


def test_rejects_short_data():
    img = FakeImage(2, 2, 'rgb8', bytes([0] * 11), step=6)
    with pytest.raises(ImageDataError, match='数据长度'):
        image_to_rgb(img)


def test_rejects_unknown_encoding():
    img = FakeImage(1, 1, 'yuv422', bytes([0, 0]))
    with pytest.raises(ImageDataError, match='不支持'):
        image_to_rgb(img)


@pytest.mark.parametrize('gain', [0, -1.0, False, True, float('nan'), float('inf')])
def test_rejects_invalid_exposure_gain(gain):
    img = FakeImage(1, 1, 'rgb8', bytes([10, 20, 30]))
    with pytest.raises(ImageDataError, match='曝光增益'):
        image_to_rgb(img, exposure_gain=gain)


def test_rejects_step_smaller_than_row_bytes():
    img = FakeImage(2, 1, 'rgb8', bytes([0] * 6), step=5)
    with pytest.raises(ImageDataError, match='step'):
        image_to_rgb(img)


@pytest.mark.parametrize('width,height', [(0, 2), (2, 0), (-1, 2)])
def test_rejects_non_positive_dimensions(width, height):
    img = FakeImage(width, height, 'rgb8', b'', step=max(0, width * 3))
    with pytest.raises(ImageDataError):
        image_to_rgb(img)


def test_encode_png_rejects_mismatched_rgb_length():
    with pytest.raises(ImageDataError):
        encode_png(2, 1, bytes([1, 2, 3]))
    with pytest.raises(ImageDataError):
        encode_png(0, 1, b'')


def test_atomic_save_leaves_no_file_or_tmp_when_encode_fails(tmp_path, monkeypatch):
    def boom(*_args, **_kwargs):
        raise RuntimeError('encode failed')

    monkeypatch.setattr(image_io, 'encode_png', boom)
    img = FakeImage(1, 1, 'rgb8', bytes([1, 2, 3]))
    dest = tmp_path / 'out.png'

    with pytest.raises(RuntimeError, match='encode failed'):
        save_image_png(img, dest)

    assert not dest.exists()
    assert list(tmp_path.iterdir()) == []


def test_atomic_save_cleans_up_tmp_when_replace_fails(tmp_path, monkeypatch):
    def fail_replace(self, target):
        raise OSError('replace failed')

    monkeypatch.setattr(Path, 'replace', fail_replace)
    img = FakeImage(1, 1, 'rgb8', bytes([1, 2, 3]))
    dest = tmp_path / 'out.png'

    with pytest.raises(OSError, match='replace failed'):
        save_image_png(img, dest)

    assert not dest.exists()
    assert list(tmp_path.iterdir()) == []


def test_larger_gradient_image_round_trip(tmp_path):
    width, height = 64, 48
    pixels = bytearray()
    for y in range(height):
        for x in range(width):
            pixels.extend((x * 4 % 256, y * 5 % 256, (x + y) % 256))

    img = FakeImage(width, height, 'rgb8', bytes(pixels))
    out = save_image_png(img, tmp_path / 'gradient.png')

    chunks = parse_png(out.read_bytes())
    w, h = struct.unpack('>II', chunks[b'IHDR'][:8])
    assert (w, h) == (width, height)

    scanlines = zlib.decompress(chunks[b'IDAT'])
    row_len = 1 + width * 3
    assert len(scanlines) == height * row_len
    # 第一行第一像素（跳过过滤字节）
    assert scanlines[0] == 0
    assert scanlines[1:4] == bytes([0, 0, 0])
    # 最后一行最后像素
    last_row = (height - 1) * row_len
    assert scanlines[last_row] == 0
    last_pixel = scanlines[last_row + 1 + (width - 1) * 3:last_row + row_len]
    assert last_pixel == bytes([(63 * 4) % 256, (47 * 5) % 256, (63 + 47) % 256])
