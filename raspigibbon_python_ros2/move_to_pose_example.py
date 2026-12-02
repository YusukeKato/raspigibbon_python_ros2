"""Move the grasp centre to a pose specified in this script."""

from math import cos, sin

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Quaternion

from raspigibbon_python_ros2.pose_goal import Planner


def main():
    with rclpy.init():
        node = Planner(node_name='raspigibbon_move_to_pose_example')
        try:
            goal = PoseStamped()
            goal.header.frame_id = 'base_link'
            goal.pose.position = Point(x=0.0, y=-0.09, z=0.22)  # metres

            # At this point on the negative Y axis, the arm tilts about base_link's X axis.
            tilt = 0.60  # radians from vertical
            goal.pose.orientation = Quaternion(x=sin(tilt / 2), w=cos(tilt / 2))

            node.plan_pose(goal, execute=True)
        except (ValueError, RuntimeError) as exc:
            node.get_logger().error(str(exc))
            return 1
        finally:
            node.destroy_node()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
