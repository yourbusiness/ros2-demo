"""方向键遥控的纯逻辑：不碰终端、不依赖 ROS 运行时，方便单元测试。"""

UP = 'up'
DOWN = 'down'
LEFT = 'left'
RIGHT = 'right'
STOP = 'stop'
QUIT = 'quit'

_ESC = 0x1b
_CTRL_C = 0x03
# 方向键序列的最后一个字节：ESC [ A 或 ESC O A
_FINAL_BYTE_TO_ACTION = {ord('A'): UP, ord('B'): DOWN,
                         ord('C'): RIGHT, ord('D'): LEFT}


_IDLE, _AFTER_ESC, _IN_CSI, _AFTER_SS3 = 0, 1, 2, 3


class ArrowKeyDecoder:
    """把终端送来的字节流解码成按键动作。

    方向键在终端里是多字节序列，有两种编码：ESC [ A（普通模式）和
    ESC O A（应用模式）。序列可能被拆在几次读取里，所以用一个小状态机记住
    读到了哪一步。空格和其它任何键都算“停”，按错键的结果是安全的。
    """

    def __init__(self):
        self._state = _IDLE

    def feed(self, data: bytes) -> list:
        """送入一批字节，返回其中包含的动作（可能为空）。"""
        actions = []
        for byte in data:
            action = self._step(byte)
            if action is not None:
                actions.append(action)
        return actions

    def _step(self, byte: int):
        if self._state == _AFTER_SS3:
            self._state = _IDLE
            return _FINAL_BYTE_TO_ACTION.get(byte, STOP)
        if self._state == _IN_CSI:
            if 0x20 <= byte <= 0x3F:
                # 参数字节和中间字节，例如 ESC [ 1 ; 5 A 里的 "1;5"
                return None
            self._state = _IDLE
            if 0x40 <= byte <= 0x7E:
                return _FINAL_BYTE_TO_ACTION.get(byte, STOP)
            return STOP
        if self._state == _AFTER_ESC:
            self._state = _IDLE
            if byte == ord('['):
                self._state = _IN_CSI
                return None
            if byte == ord('O'):
                self._state = _AFTER_SS3
                return None
            return STOP
        if byte == _ESC:
            self._state = _AFTER_ESC
            return None
        if byte == _CTRL_C:
            return QUIT
        return STOP


class TeleopState:
    """按键动作 → 当前速度指令。

    “按住才走”：每次收到方向键都重新计时，超过 key_timeout 秒没有新按键就归零。
    """

    _DIRECTIONS = {
        UP: (1.0, 0.0),
        DOWN: (-1.0, 0.0),
        LEFT: (0.0, 1.0),
        RIGHT: (0.0, -1.0),
    }
    _STOPPED = (0.0, 0.0)

    def __init__(self, linear_speed: float, angular_speed: float,
                 key_timeout: float):
        if linear_speed <= 0:
            raise ValueError(f'linear_speed 必须大于 0，当前 {linear_speed}')
        if angular_speed <= 0:
            raise ValueError(f'angular_speed 必须大于 0，当前 {angular_speed}')
        if key_timeout <= 0:
            raise ValueError(f'key_timeout 必须大于 0，当前 {key_timeout}')
        self.linear_speed = float(linear_speed)
        self.angular_speed = float(angular_speed)
        self.key_timeout = float(key_timeout)
        self.quit_requested = False
        self._direction = self._STOPPED
        self._last_key_time = None

    def on_action(self, action: str, now: float) -> None:
        """处理一个按键动作；now 是单调时钟的秒数。"""
        if action == QUIT:
            self.quit_requested = True
            self._direction = self._STOPPED
            return
        self._direction = self._DIRECTIONS.get(action, self._STOPPED)
        if self._direction is not self._STOPPED:
            self._last_key_time = now

    def command(self, now: float) -> tuple:
        """返回现在应该发布的 (linear.x, angular.z)。"""
        if self._direction is self._STOPPED:
            return 0.0, 0.0
        if now - self._last_key_time > self.key_timeout:
            self._direction = self._STOPPED
            return 0.0, 0.0
        linear, angular = self._direction
        return linear * self.linear_speed, angular * self.angular_speed
