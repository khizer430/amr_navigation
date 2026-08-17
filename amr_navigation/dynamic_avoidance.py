#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class DynamicAvoidance(Node):
    def __init__(self):
        super().__init__('dynamic_avoidance')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel_tracked', self.cmd_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.min_obstacle_distance = 0.4  # Meters threshold for safety stop
        self.is_path_blocked = False

    def scan_callback(self, msg):
        # Inspect front arc scan sector (-30 deg to +30 deg)
        num_readings = len(msg.ranges)
        mid_idx = num_readings // 2
        span = int(num_readings * (30.0 / 360.0))

        front_sector = msg.ranges[max(0, mid_idx - span) : min(num_readings, mid_idx + span)]
        valid_ranges = [r for r in front_sector if msg.range_min < r < msg.range_max]

        if valid_ranges and min(valid_ranges) < self.min_obstacle_distance:
            if not self.is_path_blocked:
                self.get_logger().warn('Obstacle detected in safety bubble! Intercepting commands.')
            self.is_path_blocked = True
        else:
            self.is_path_blocked = False

    def cmd_callback(self, msg):
        out_cmd = Twist()
        if self.is_path_blocked:
            out_cmd.linear.x = 0.0
            out_cmd.angular.z = 0.5  # Safe in-place rotation away from obstruction
        else:
            out_cmd = msg

        self.cmd_pub.publish(out_cmd)

def main(args=None):
    rclpy.init(args=args)
    node = DynamicAvoidance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()