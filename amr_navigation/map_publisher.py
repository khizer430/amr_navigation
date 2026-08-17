#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class MapPublisherNode(Node):
    def __init__(self):
        super().__init__('map_publisher')

        # Static TF Broadcaster to link map -> odom
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_tf()

        # OccupancyGrid Publisher
        self.publisher_ = self.create_publisher(OccupancyGrid, '/map', 10)
        self.timer = self.create_timer(1.0, self.publish_map)
        self.get_logger().info("Map Publisher with Static TF initialized.")

    def publish_static_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def publish_map(self):
        grid = OccupancyGrid()
        grid.header = Header()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'

        # Map metadata: 100x100 grid at 0.1m resolution (-5m to +5m)
        grid.info.resolution = 0.1
        grid.info.width = 100
        grid.info.height = 100
        grid.info.origin.position.x = -5.0
        grid.info.origin.position.y = -5.0
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0

        # Initialize all cells as free (0)
        data = [0] * (grid.info.width * grid.info.height)

        # Draw outer walls
        for x in range(grid.info.width):
            data[x] = 100                                                    # Bottom wall
            data[(grid.info.height - 1) * grid.info.width + x] = 100         # Top wall
        for y in range(grid.info.height):
            data[y * grid.info.width] = 100                                 # Left wall
            data[y * grid.info.width + (grid.info.width - 1)] = 100         # Right wall

        grid.data = data
        self.publisher_.publish(grid)


def main(args=None):
    rclpy.init(args=args)
    node = MapPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()