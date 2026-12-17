"""arrow_keys.py 的单元测试：不碰终端，不依赖 ROS 运行时。"""
import pytest

from ros2_demo_mapping.arrow_keys import (
    DOWN,
    LEFT,
    RIGHT,
    STOP,
    UP,
    QUIT,
    ArrowKeyDecoder,
    TeleopState,
)


class TestArrowKeyDecoder:
    """终端里的方向键有两种编码，都要认出来。"""

    @pytest.mark.parametrize('bytes_, expected', [
        (b'\x1b[A', UP),
        (b'\x1b[B', DOWN),
        (b'\x1b[C', RIGHT),
        (b'\x1b[D', LEFT),
        (b'\x1bOA', UP),
        (b'\x1bOB', DOWN),
        (b'\x1bOC', RIGHT),
        (b'\x1bOD', LEFT),
    ])
    def test_arrow_key_is_decoded(self, bytes_, expected):
        assert ArrowKeyDecoder().feed(bytes_) == [expected]

    def test_sequence_split_across_two_reads(self):
        decoder = ArrowKeyDecoder()
        assert decoder.feed(b'\x1b') == []
        assert decoder.feed(b'[B') == [DOWN]

    def test_many_keys_in_one_read(self):
        data = b'\x1b[A\x1b[D\x1b[C\x1b[B'
        assert ArrowKeyDecoder().feed(data) == [UP, LEFT, RIGHT, DOWN]

    def test_space_stops(self):
        assert ArrowKeyDecoder().feed(b' ') == [STOP]

    def test_any_other_key_stops(self):
        assert ArrowKeyDecoder().feed(b'x') == [STOP]

    def test_ctrl_c_quits(self):
        assert ArrowKeyDecoder().feed(b'\x03') == [QUIT]

    def test_unknown_escape_sequence_stops_exactly_once(self):
        # PageUp 之类的键也是 ESC 开头的多字节序列，只能算一次“停”
        assert ArrowKeyDecoder().feed(b'\x1b[5~') == [STOP]

    def test_lone_escape_does_not_emit_anything(self):
        assert ArrowKeyDecoder().feed(b'\x1b') == []


class TestTeleopState:
    def make(self, linear=0.15, angular=0.5, timeout=0.6):
        return TeleopState(linear, angular, timeout)

    def test_idle_state_commands_zero(self):
        assert self.make().command(now=0.0) == (0.0, 0.0)

    @pytest.mark.parametrize('action, expected', [
        (UP, (0.15, 0.0)),
        (DOWN, (-0.15, 0.0)),
        (LEFT, (0.0, 0.5)),
        (RIGHT, (0.0, -0.5)),
    ])
    def test_arrow_key_commands_motion(self, action, expected):
        state = self.make()
        state.on_action(action, now=10.0)
        assert state.command(now=10.2) == expected

    def test_motion_ends_after_key_timeout(self):
        state = self.make()
        state.on_action(UP, now=10.0)
        assert state.command(now=10.5) == (0.15, 0.0)
        assert state.command(now=10.7) == (0.0, 0.0)

    def test_repeated_key_keeps_moving(self):
        # 按住时终端会连续送来重复按键，每次都把计时重新开始
        state = self.make()
        state.on_action(UP, now=10.0)
        state.on_action(UP, now=10.5)
        assert state.command(now=11.0) == (0.15, 0.0)

    def test_stop_key_zeroes_immediately(self):
        state = self.make()
        state.on_action(UP, now=10.0)
        state.on_action(STOP, now=10.1)
        assert state.command(now=10.11) == (0.0, 0.0)

    def test_new_direction_replaces_old_one(self):
        state = self.make()
        state.on_action(UP, now=10.0)
        state.on_action(LEFT, now=10.1)
        assert state.command(now=10.2) == (0.0, 0.5)

    def test_speed_parameters_are_applied(self):
        state = self.make(linear=0.3, angular=1.0)
        state.on_action(UP, now=0.0)
        assert state.command(now=0.0) == (0.3, 0.0)
        state.on_action(RIGHT, now=0.0)
        assert state.command(now=0.0) == (0.0, -1.0)

    @pytest.mark.parametrize('kwargs', [
        {'linear': 0.0}, {'angular': -1.0}, {'timeout': 0.0},
    ])
    def test_non_positive_parameters_are_rejected(self, kwargs):
        with pytest.raises(ValueError):
            TeleopState(kwargs.get('linear', 0.15), kwargs.get('angular', 0.5),
                        kwargs.get('timeout', 0.6))

    def test_quit_stops_and_requests_exit(self):
        state = self.make()
        state.on_action(UP, now=10.0)
        state.on_action(QUIT, now=10.1)
        assert state.quit_requested is True
        assert state.command(now=10.11) == (0.0, 0.0)
