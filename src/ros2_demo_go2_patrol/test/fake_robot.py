"""巡检客户端测试用的假机器人：假 Nav2（NavigateToPose 动作服务器）和假传感器（里程计、相机、TF）。

不启动 Gazebo，全部跑在 pytest 进程里。文件名不以 test_ 开头，pytest 不会把它当测试收集。
需要先 source install/setup.bash。
"""
import binascii
import json
import struct
import threading
import time
from pathlib import Path
import zlib

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import pytest
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster
import yaml

from ros2_demo_patrol.patrol_logic import yaw_to_quaternion

ACTION_NAME = '/navigate_to_pose'
CAMERA_TOPIC = '/front_camera/image_raw'
IMAGE_WIDTH, IMAGE_HEIGHT = 4, 3
IMAGE_PIXELS = bytes((index * 5) % 256 for index in range(IMAGE_WIDTH * IMAGE_HEIGHT * 3))
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


class FakeNav2(Node):
    """假 Nav2：只提供 /navigate_to_pose，别的什么都不做。

    一个目标的处理方式：
      - 执行期间每 20 ms 看一次有没有取消请求，有就 cancelled 加一并以 CANCELED 结束；
      - 走完 delay_s 之后，目标 x 落在 fail_x 里（误差 0.05 内）就 ABORTED，否则 SUCCEEDED。
    用例在两次运行之间可以改这几个属性：fail_x、delay_s、accept_delay_s（收到目标后隔多久才应答）。
    动作服务器放在可重入回调组里，由多线程执行器转，所以执行卡着的时候取消请求照样能处理。
    """

    def __init__(self) -> None:
        super().__init__('fake_nav2')
        self.fail_x: set = set()
        self.delay_s = 0.0
        self.accept_delay_s = 0.0
        self._lock = threading.Lock()
        self._cancelled = 0
        self._active = 0
        self._generation = 0      # reset() 时加一：还在执行的旧目标据此作废
        self._stopping = False
        self._server = self._create_server()

    @property
    def cancelled(self) -> int:
        with self._lock:
            return self._cancelled

    @property
    def active_goals(self) -> int:
        with self._lock:
            return self._active

    def _create_server(self) -> ActionServer:
        with self._lock:
            self._stopping = False
        return ActionServer(
            self, NavigateToPose, ACTION_NAME, self._execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=self._on_goal,
            cancel_callback=lambda _request: CancelResponse.ACCEPT)

    def _on_goal(self, _goal_request) -> GoalResponse:
        if self.accept_delay_s > 0.0:
            time.sleep(self.accept_delay_s)   # 模拟 Nav2 很晚才应答
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        deadline = time.monotonic() + self.delay_s
        with self._lock:
            generation = self._generation
            self._active += 1
        try:
            while True:
                with self._lock:
                    stale = generation != self._generation or self._stopping
                if stale:
                    # 上一个用例留下的目标（取消没送到）或者世界正在关闭：直接作废，不计入取消数
                    goal_handle.abort()
                    return NavigateToPose.Result()
                if goal_handle.is_cancel_requested:
                    with self._lock:
                        self._cancelled += 1
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                if time.monotonic() >= deadline:
                    break
                time.sleep(0.02)
            target_x = goal_handle.request.pose.pose.position.x
            if any(abs(target_x - x) < 0.05 for x in self.fail_x):
                goal_handle.abort()
            else:
                goal_handle.succeed()
            return NavigateToPose.Result()
        finally:
            with self._lock:
                self._active -= 1

    def reset(self) -> None:
        """恢复默认行为，并把还在执行的旧目标全部作废。"""
        self.fail_x = set()
        self.delay_s = 0.0
        self.accept_delay_s = 0.0
        with self._lock:
            self._generation += 1
            self._cancelled = 0

    def abort_everything(self) -> None:
        """让还在执行的目标立刻作废（关闭世界前调用）。"""
        with self._lock:
            self._stopping = True

    def shutdown(self) -> None:
        """先显式销毁动作服务器，再让调用方销毁节点。

        实测（Jazzy + CycloneDDS）：只调用 destroy_node() 时动作服务器的实体不会释放，节点在 ROS 图里还在。
        """
        self.abort_everything()
        if self._server is not None:
            self._server.destroy()
            self._server = None


class FakeSensors(Node):
    """假传感器：/odom 20 Hz、相机 5 Hz、TF map → base_footprint 20 Hz。

    speed 是里程计速度（线速度 m/s，角速度 rad/s），pose 是 map 下的位姿 (x, y, yaw)，
    publish_camera 关掉后不再发图像。
    """

    def __init__(self) -> None:
        super().__init__('fake_sensors')
        self.speed = (0.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)
        self.publish_camera = True
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._image_pub = self.create_publisher(Image, CAMERA_TOPIC, qos_profile_sensor_data)
        self._tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(1.0 / 20.0, self._publish_odom)
        self.create_timer(1.0 / 20.0, self._publish_tf)
        self.create_timer(1.0 / 5.0, self._publish_image)

    def _publish_odom(self) -> None:
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.child_frame_id = 'base_footprint'
        msg.twist.twist.linear.x = self.speed[0]
        msg.twist.twist.angular.z = self.speed[1]
        self._odom_pub.publish(msg)

    def _publish_image(self) -> None:
        if not self.publish_camera:
            return
        msg = Image()
        msg.header.frame_id = 'front_camera'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = IMAGE_HEIGHT
        msg.width = IMAGE_WIDTH
        msg.encoding = 'rgb8'
        msg.step = IMAGE_WIDTH * 3
        msg.data = IMAGE_PIXELS
        self._image_pub.publish(msg)

    def _publish_tf(self) -> None:
        x, y, yaw = self.pose
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)

    def reset(self) -> None:
        self.speed = (0.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)
        self.publish_camera = True


class FakeWorld:
    """把 FakeNav2 和 FakeSensors 连同各自的执行器线程起停。"""

    def __init__(self) -> None:
        self.nav2 = FakeNav2()
        self.sensors = FakeSensors()
        self._spinners = []       # (node, executor, thread)

    def start(self) -> None:
        self._spin(self.nav2, MultiThreadedExecutor())
        self._spin(self.sensors, SingleThreadedExecutor())

    def _spin(self, node: Node, executor) -> None:
        executor.add_node(node)
        thread = threading.Thread(
            target=executor.spin, daemon=True, name=f'spin_{node.get_name()}')
        thread.start()
        self._spinners.append((node, executor, thread))

    def reset(self) -> None:
        """恢复两个假节点的默认行为，作废还在执行的旧目标。"""
        self.nav2.reset()
        self.sensors.reset()

    def close(self) -> None:
        self.nav2.shutdown()
        for _node, executor, thread in self._spinners:
            executor.shutdown(timeout_sec=5.0)
            thread.join(timeout=5.0)
        self._spinners = []
        self.nav2.destroy_node()
        self.sensors.destroy_node()


def wait_for(condition, description: str, timeout_s: float = 10.0) -> None:
    """轮询到 condition 为真；超时就算用例失败，并说明在等什么。"""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.02)
    pytest.fail(f'{timeout_s:g} 秒内没有等到：{description}')


def write_config(directory, points, **overrides) -> Path:
    """写一份小的巡检配置并返回路径。

    points 是 (name, x, lux) 三元组，y 固定 0.4、yaw 固定 1.5707963、设备固定 device_a；
    overrides 按节覆盖，例如 retry={'navigation_timeout_s': 1.0}。充电点固定在 (0, 0, 0)。
    """
    document = {
        'frame_id': 'map',
        'output_dir': 'patrol_results',
        'robot': {'base_frame': 'base_footprint', 'camera_frame': 'front_camera',
                  'camera_topic': CAMERA_TOPIC},
        'retry': {'max_retries': 1, 'server_wait_timeout_s': 10.0, 'navigation_timeout_s': 3.0},
        'capture': {'settle_timeout_s': 2.0, 'image_timeout_s': 2.0,
                    'stable_linear_speed_mps': 0.03, 'stable_angular_speed_rps': 0.05,
                    'illumination_min_lux': 100.0, 'illumination_max_lux': 1200.0,
                    'exposure_gain_min': 0.25, 'exposure_gain_max': 4.0,
                    'exposure_gain_step': 0.5},
        'charging': {'duration_s': 0.25, 'initial_percent': 35.0},
        'charging_point': {'name': 'charger', 'x': 0.0, 'y': 0.0, 'yaw': 0.0,
                           'simulated_light_lux': 300.0},
        'waypoints': [{'name': name, 'x': x, 'y': 0.4, 'yaw': 1.5707963,
                       'device': 'device_a', 'simulated_light_lux': lux}
                      for name, x, lux in points],
    }
    for section, values in overrides.items():
        if isinstance(values, dict) and isinstance(document.get(section), dict):
            document[section].update(values)
        else:
            document[section] = values
    path = Path(directory) / 'waypoints.yaml'
    path.write_text(yaml.safe_dump(document, allow_unicode=True, sort_keys=False),
                    encoding='utf-8')
    return path


def read_events(records_path) -> list:
    """把 records.jsonl 读成事件列表。路径为空或文件还不存在（巡检没开始）时返回空列表。"""
    if records_path is None:
        return []
    path = Path(records_path)
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]


def read_summary(summary_path) -> dict:
    return json.loads(Path(summary_path).read_text(encoding='utf-8'))


def event_names(events: list) -> list:
    return [event['event'] for event in events]


def decode_png(path) -> tuple:
    """把 PNG 解回 (宽, 高, RGB 字节串)：校验签名和每个块的 CRC32，IDAT 解压后每行开头是过滤字节 0。"""
    raw = Path(path).read_bytes()
    if raw[:8] != PNG_SIGNATURE:
        raise ValueError('不是 PNG 文件：签名不对')
    header, compressed, offset = None, b'', 8
    while offset < len(raw):
        (length,) = struct.unpack('>I', raw[offset:offset + 4])
        kind = raw[offset + 4:offset + 8]
        payload = raw[offset + 8:offset + 8 + length]
        (crc,) = struct.unpack('>I', raw[offset + 8 + length:offset + 12 + length])
        if crc != binascii.crc32(kind + payload) & 0xffffffff:
            raise ValueError(f'{kind!r} 块的 CRC 不对：文件损坏')
        if kind == b'IHDR':
            header = payload
        elif kind == b'IDAT':
            compressed += payload
        offset += 12 + length
    if offset != len(raw) or header is None:
        raise ValueError('PNG 块结构不完整')
    width, height, _depth, color_type, _comp, _filt, _interlace = struct.unpack(
        '>IIBBBBB', header)
    if color_type != 2:
        raise ValueError(f'不是真彩 PNG：color_type={color_type}')
    scanlines = zlib.decompress(compressed)
    row_length = 1 + width * 3
    if len(scanlines) != height * row_length:
        raise ValueError(f'像素数据长度不对：{len(scanlines)} != {height * row_length}')
    rgb = b''
    for row_index in range(height):
        row = scanlines[row_index * row_length:(row_index + 1) * row_length]
        if row[0] != 0:
            raise ValueError(f'第 {row_index} 行的过滤字节不是 0')
        rgb += row[1:]
    return width, height, rgb


def expected_pixels(gain: float) -> bytes:
    """IMAGE_PIXELS 按曝光增益缩放并在 255 截断，取整方式和 image_io.image_to_rgb 一样。"""
    return bytes(min(255, int(round(value * gain))) for value in IMAGE_PIXELS)
