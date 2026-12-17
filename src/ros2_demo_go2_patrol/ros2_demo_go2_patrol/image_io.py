"""把 sensor_msgs/Image 兼容对象保存成 RGB PNG，只用标准库。消息用鸭子类型，不依赖 ROS。"""
import binascii
import math
from pathlib import Path
import struct
import zlib


class ImageDataError(ValueError):
    """图像内容不合法或保存失败。"""


def _chunk(kind: bytes, payload: bytes) -> bytes:
    return (struct.pack('>I', len(payload)) + kind + payload +
            struct.pack('>I', binascii.crc32(kind + payload) & 0xffffffff))


def encode_png(width: int, height: int, rgb: bytes) -> bytes:
    """把 8 位 RGB 像素编成 PNG（真彩、不隔行）。"""
    if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
        raise ImageDataError('RGB 数据长度与图像尺寸不一致')
    stride = width * 3
    scanlines = b''.join(b'\x00' + rgb[y * stride:(y + 1) * stride]
                         for y in range(height))
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + _chunk(b'IHDR', header) +
            _chunk(b'IDAT', zlib.compress(scanlines)) + _chunk(b'IEND', b''))


def image_to_rgb(message, exposure_gain: float = 1.0) -> tuple[int, int, bytes]:
    """转成 RGB 字节串，按曝光增益缩放亮度并裁剪到 0–255。返回 (宽, 高, RGB)。"""
    formats = {'rgb8': (3, (0, 1, 2)), 'bgr8': (3, (2, 1, 0)),
               'rgba8': (4, (0, 1, 2)), 'bgra8': (4, (2, 1, 0)),
               'mono8': (1, (0, 0, 0))}
    encoding = getattr(message, 'encoding', None)
    if encoding not in formats:
        raise ImageDataError(f'不支持的图像编码: {encoding}')
    if (isinstance(exposure_gain, bool)
            or not isinstance(exposure_gain, (int, float))
            or not math.isfinite(exposure_gain)
            or exposure_gain <= 0):
        raise ImageDataError('曝光增益必须是大于 0 的数字')
    width, height, step = int(message.width), int(message.height), int(message.step)
    channels, order = formats[encoding]
    if width <= 0 or height <= 0 or step < width * channels:
        raise ImageDataError(f'图像尺寸或 step 不合法: {width}x{height}, step={step}')
    source = bytes(message.data)
    if len(source) < height * step:
        raise ImageDataError(f'图像数据长度不足: {len(source)} < {height * step}')
    rgb = bytearray(width * height * 3)
    for y in range(height):
        row = y * step
        for x in range(width):
            src = row + x * channels
            dst = (y * width + x) * 3
            for channel in range(3):
                value = int(round(source[src + order[channel]] * exposure_gain))
                rgb[dst + channel] = min(255, value)
    return width, height, bytes(rgb)


def save_image_png(message, path, exposure_gain: float = 1.0) -> Path:
    """先写临时文件再改名，失败时不会留下半张图。"""
    width, height, rgb = image_to_rgb(message, exposure_gain)
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_name(destination.name + '.tmp')
    try:
        temporary.write_bytes(encode_png(width, height, rgb))
        temporary.replace(destination)
    finally:
        if temporary.exists():
            temporary.unlink()
    return destination
