#!/usr/bin/env python3
import rospy
from tracked_obstacle_msgs.msg import TrackedCircleArray
from costmap_converter.msg import ObstacleArrayMsg, ObstacleMsg
from geometry_msgs.msg import Point32


class TrackedToTebObstacles:
    def __init__(self):
        self.pub = rospy.Publisher(
            "/move_base/TebLocalPlannerROS/obstacles",
            ObstacleArrayMsg,
            queue_size=1,
        )
        rospy.Subscriber(
            "/obstacles_tracked",
            TrackedCircleArray,
            self.cb,
            queue_size=1,
        )

    def cb(self, msg):
        out = ObstacleArrayMsg()
        out.header = msg.header

        for c in msg.circles:
            if getattr(c, "is_unstable", False):
                continue

            obst = ObstacleMsg()
            obst.header = msg.header

            p = Point32()
            p.x = c.center.x
            p.y = c.center.y
            p.z = c.center.z
            obst.polygon.points.append(p)

            obst.radius = c.radius
            obst.id = c.id if c.id != 0 else c.memory_id
            obst.orientation.w = 1.0

            obst.velocities.twist.linear.x = c.velocity.x
            obst.velocities.twist.linear.y = c.velocity.y
            obst.velocities.twist.linear.z = 0.0

            out.obstacles.append(obst)

        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("tracked_to_teb_obstacles")
    TrackedToTebObstacles()
    rospy.spin()