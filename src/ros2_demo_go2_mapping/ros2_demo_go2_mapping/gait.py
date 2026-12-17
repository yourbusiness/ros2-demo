"""Go2 的对角小跑（trot）步态动画：把“机身当前的速度”变成 12 个关节的角度目标。

这是步态动画，不是靠腿受力行走：机身由隐藏轮子驱动，四只脚始终不碰地。
做这件事的目的只是让 Go2 看起来在走，而不是站着滑行；所以有两条硬约束：

  - 脚任何时候都不低于安全高度（支撑相脚底离地 14 mm，摆动相抬到 64 mm）；
  - 关节目标任何时候都在限位以内。

坐标和角度都相对于“站姿 = 关节零位”（见 stand_pose.py）：
  - x 向前为正，z 向下为负，原点在大腿关节；
  - 大腿角、小腿角是原模型里的绝对 / 相对角度，站姿是 0.9 / -1.8。

对角小跑：FL 和 RR 同相位，FR 和 RL 同相位，两组相差半个周期。
每个周期里机身前进一个步幅；支撑相里脚相对机身向后移动的速度等于机身前进速度，
所以在地面上看，支撑脚是不动的、机身往前走。
"""
import math

LINK = 0.213                  # 大腿、小腿一样长
STAND_THIGH = 0.9             # 站姿：大腿的绝对角度（膝盖朝后）
STAND_CALF = -1.8             # 站姿：小腿相对大腿的转角
FOOT_RADIUS = 0.022
BASE_HEIGHT = 0.320           # base 离地高度
# 站姿时脚心相对大腿关节的位置：正上方是髋，正下方 2 × LINK × cos(0.9)
STAND_FOOT_Z = -2.0 * LINK * math.cos(STAND_THIGH)
STAND_CLEARANCE = BASE_HEIGHT + STAND_FOOT_Z - FOOT_RADIUS     # 站姿时脚底离地，约 0.033 m

STRIDE = 0.12                 # 一个步态周期机身前进的距离；0.25 m/s 时步频约 2.1 Hz，弱增益的控制器跟得上
                              # （支撑相占半个周期，所以每只脚相对机身前后各挪 STRIDE / 4）
STANCE_CLEARANCE = 0.018      # 支撑相脚底离地：比站姿低，但给机身倾斜和控制器超调留了余量
SWING_HEIGHT = 0.05           # 摆动相脚再抬高多少
STANCE_FOOT_Z = -(BASE_HEIGHT - STANCE_CLEARANCE - FOOT_RADIUS)

# 关节限位（站姿为零位之后的值），和 test_go2_model.py 里核对过的一致
THIGH_LIMITS = (-1.5708 - STAND_THIGH, 3.4907 - STAND_THIGH)
CALF_LIMITS = (-2.7227 - STAND_CALF, -0.83776 - STAND_CALF)

MIN_LINEAR = 0.02             # 线速度低于它算“没在走”（m/s）
MIN_ANGULAR = 0.10            # 角速度高于它算“在原地转”（rad/s）
TURN_FREQUENCY = 1.5          # 原地转时的步频（Hz）
BLEND_TIME = 0.3              # 起步 / 停车时步幅从 0 变到最大（或反过来）用多少秒

DIAGONAL = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}


def inverse_kinematics(x, z):
    """让脚心落在大腿关节坐标系里的 (x, z)，返回（大腿关节目标，小腿关节目标）。

    够不着的位置按最远能伸到的地方算，不会报错。
    """
    down = max(1e-6, -z)
    reach = min(math.hypot(x, down), 2.0 * LINK - 1e-6)
    half = math.acos(min(1.0, reach / (2.0 * LINK)))      # 站姿时正好是 0.9
    direction = math.atan2(x, down)                        # 脚在髋的前方时为正
    thigh = half - direction
    calf = -2.0 * half
    return thigh - STAND_THIGH, calf - STAND_CALF


def foot_target(phase):
    """一个周期里脚心相对大腿关节的位置。phase ∈ [0, 1)：前一半支撑，后一半摆动。"""
    # 支撑相占半个周期：机身在这段时间里前进半个步幅，所以脚相对机身也只挪半个步幅
    amplitude = STRIDE / 4.0
    phase %= 1.0
    if phase < 0.5:                                       # 支撑相：贴着最低高度从前挪到后
        return amplitude - 2.0 * amplitude * (phase / 0.5), STANCE_FOOT_Z
    progress = (phase - 0.5) / 0.5                        # 摆动相：抬起来从后挪回前，两头都接得上支撑相
    return (-amplitude + 2.0 * amplitude * progress,
            STANCE_FOOT_Z + SWING_HEIGHT * math.sin(math.pi * progress))


class Trot:
    """记住步态相位和步幅，按机身速度往前推。纯逻辑，不碰 ROS。"""

    def __init__(self):
        self.phase = 0.0
        self.frequency = 0.0
        self.blend = 0.0          # 0 = 站姿，1 = 完整步幅

    def step(self, dt, linear, angular):
        """机身前进 linear m/s、转向 angular rad/s，过了 dt 秒。"""
        moving = abs(linear) > MIN_LINEAR or abs(angular) > MIN_ANGULAR
        self.blend = min(1.0, max(0.0, self.blend + (dt if moving else -dt) / BLEND_TIME))
        if abs(linear) > MIN_LINEAR:
            self.frequency = abs(linear) / STRIDE
            direction = 1.0 if linear > 0 else -1.0
        elif abs(angular) > MIN_ANGULAR:
            self.frequency = TURN_FREQUENCY
            direction = 1.0 if angular > 0 else -1.0
        else:
            self.frequency = 0.0
            direction = 1.0
        self.phase = (self.phase + direction * self.frequency * dt) % 1.0

    def foot_target_for_leg(self, phase, leg):
        return foot_target(phase + DIAGONAL[leg])

    def targets(self):
        """12 个关节的角度目标：{关节名: 弧度}。步幅按 blend 从站姿平滑过渡到完整步态。"""
        result = {}
        for leg, offset in DIAGONAL.items():
            x, z = self.foot_target_for_leg(self.phase, leg)
            x *= self.blend
            z = STAND_FOOT_Z + (z - STAND_FOOT_Z) * self.blend
            thigh, calf = inverse_kinematics(x, z)
            result[f'{leg}_hip_joint'] = 0.0
            result[f'{leg}_thigh_joint'] = thigh
            result[f'{leg}_calf_joint'] = calf
        return result
