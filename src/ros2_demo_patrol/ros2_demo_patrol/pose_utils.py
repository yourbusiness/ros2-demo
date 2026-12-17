"""航点 → ROS 消息的转换。"""

from geometry_msgs.msg import PoseStamped

from ros2_demo_patrol.patrol_logic import Waypoint, yaw_to_quaternion


def waypoint_to_pose_stamped(
        waypoint: Waypoint, frame_id: str) -> PoseStamped:
    """把航点转成 Nav2 目标需要的 PoseStamped。"""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = waypoint.x
    pose.pose.position.y = waypoint.y
    pose.pose.position.z = 0.0

    qx, qy, qz, qw = yaw_to_quaternion(waypoint.yaw)
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose
