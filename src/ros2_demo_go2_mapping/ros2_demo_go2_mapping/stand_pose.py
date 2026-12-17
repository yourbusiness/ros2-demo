#!/usr/bin/env python3
"""把 Go2 的站姿变成关节的零位：读入 URDF 文本，输出改好的 URDF 文本（从标准输入读、往标准输出写）。

为什么要这样做：Gazebo 的 JointPositionController 里写的“初始角度”只是控制目标，不会把关节真的摆过去。
机器人一出生所有关节都在 0°，四条腿伸直，脚会插进地面 13 cm，然后控制器再把腿收向站姿——整机被架在腿上，
轮子不着地，里程计和实际走的对不上（2026-12-13 第一次跑自动路线就是这样撞的）。

做法：把每条腿“大腿关节、小腿关节”的零位转到一个角度，让关节角全为 0 时正好是站姿
（大腿 0.9 rad、小腿 -1.8 rad）。连杆的网格跟着连杆坐标系一起转，所以外形不变；关节限位同步平移。
控制器的目标于是全是 0，一出生就在站姿，没有任何过渡。

用法（sim.launch.py 会自动调用）：
  python3 -m ros2_demo_go2_mapping.stand_pose --xacro go2_mapping.urdf.xacro > go2_mapping.urdf
  xacro go2_mapping.urdf.xacro | python3 -m ros2_demo_go2_mapping.stand_pose > go2_mapping.urdf
"""
import argparse
import subprocess
import sys
import xml.etree.ElementTree as ET

# 站姿：关节在原模型里的角度（rad），和 ros2_demo_description 里 legged 机器人的 stand_positions 一致
STAND_POSE = {'thigh': 0.9, 'calf': -1.8}


def _format(value):
    return f'{value:.5f}'


def to_stand_zero_urdf(urdf_text):
    """返回把站姿设为零位之后的 URDF 文本。"""
    root = ET.fromstring(urdf_text)
    changed = 0
    for joint in root.findall('joint'):
        name = joint.get('name') or ''
        kinds = [kind for kind in STAND_POSE if name.endswith(f'_{kind}_joint')]
        if not kinds or joint.get('type') != 'revolute':
            continue
        angle = STAND_POSE[kinds[0]]
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')
        origin.set('rpy', f'0 {_format(angle)} 0')

        limit = joint.find('limit')
        if limit is not None:
            limit.set('lower', _format(float(limit.get('lower')) - angle))
            limit.set('upper', _format(float(limit.get('upper')) - angle))
        changed += 1

    if changed != len(STAND_POSE) * 4:      # 四条腿，每条腿两个关节（大腿、小腿）
        raise ValueError(
            f'期望改 8 个关节（四条腿的大腿、小腿），实际改了 {changed} 个：模型和预期的不一样')
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def expand_xacro(path):
    """用 xacro 把文件展开成 URDF；失败时带着 xacro 的报错退出。"""
    proc = subprocess.run(['xacro', path], capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f'xacro 展开失败：{proc.stderr.strip()}')
    return proc.stdout


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--xacro', help='先用 xacro 展开这个文件；不填则从标准输入读 URDF')
    args = parser.parse_args(argv)
    urdf_text = expand_xacro(args.xacro) if args.xacro else sys.stdin.read()
    sys.stdout.write(to_stand_zero_urdf(urdf_text))


if __name__ == '__main__':
    main()
