#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist

class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')
        self.path_sub = self.create_subscription(Path, '/a_star_path', self.path_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom/filtered', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_tracked', 10)

        self.lookahead_distance = 0.5  # meters
        self.target_speed = 0.3        # m/s
        self.path = None

    def path_callback(self, msg):
        self.path = msg

    def odom_callback(self, msg):
        if self.path is None or not self.path.poses:
            return

        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y

        # Quaternion to Yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        target_pt = self.get_target_point(px, py)
        if target_pt is None:
            cmd = Twist()
            self.cmd_pub.publish(cmd)
            return

        # Transform target to vehicle body frame
        dx = target_pt[0] - px
        dy = target_pt[1] - py
        local_x = dx * math.cos(-yaw) - dy * math.sin(-yaw)
        local_y = dx * math.sin(-yaw) + dy * math.cos(-yaw)

        if local_x <= 0:
            curvature = 0.0
        else:
            curvature = (2.0 * local_y) / (self.lookahead_distance ** 2)

        cmd = Twist()
        cmd.linear.x = self.target_speed
        cmd.angular.z = curvature * self.target_speed
        self.cmd_pub.publish(cmd)

    def get_target_point(self, px, py):
        for pose in self.path.poses:
            wx = pose.pose.position.x
            wy = pose.pose.position.y
            dist = math.hypot(wx - px, wy - py)
            if dist >= self.lookahead_distance:
                return (wx, wy)
        last_pose = self.path.poses[-1].pose.position
        return (last_pose.x, last_pose.y)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()