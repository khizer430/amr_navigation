#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import heapq
import math
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped

class AStarPlanner(Node):
    def __init__(self):
        super().__init__('a_star_planner')
        self.grid_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.odom_sub = self.create_subscription(PoseStamped, '/odom/filtered_pose', self.pose_callback, 10)
        self.path_pub = self.create_publisher(Path, '/a_star_path', 10)

        self.map_data = None
        self.current_pose = None

    def map_callback(self, msg):
        self.map_data = msg

    def pose_callback(self, msg):
        self.current_pose = msg

    def goal_callback(self, goal_msg):
        if self.map_data is None or self.current_pose is None:
            self.get_logger().warn('Map or robot pose not available yet.')
            return

        start_x, start_y = self.world_to_map(self.current_pose.pose.position.x, self.current_pose.pose.position.y)
        goal_x, goal_y = self.world_to_map(goal_msg.pose.position.x, goal_msg.pose.position.y)

        path_cells = self.a_star((start_x, start_y), (goal_x, goal_y))
        if path_cells:
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            path_msg.header.stamp = self.get_clock().now().to_msg()
            for cx, cy in path_cells:
                wx, wy = self.map_to_world(cx, cy)
                p = PoseStamped()
                p.header = path_msg.header
                p.pose.position.x = wx
                p.pose.position.y = wy
                path_msg.poses.append(p)
            self.path_pub.publish(path_msg)
            self.get_logger().info(f'Published path with {len(path_msg.poses)} waypoints.')

    def octile_heuristic(self, a, b):
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return 1.0 * (dx + dy) + (1.41421356 - 2.0) * min(dx, dy)

    def a_star(self, start, goal):
        width = self.map_data.info.width
        height = self.map_data.info.height
        data = self.map_data.data

        def is_free(x, y):
            if 0 <= x < width and 0 <= y < height:
                val = data[y * width + x]
                return val >= 0 and val < 50
            return False

        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0.0}

        moves = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)
        ]

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]

            for dx, dy, cost in moves:
                neighbor = (current[0] + dx, current[1] + dy)
                if not is_free(neighbor[0], neighbor[1]):
                    continue
                tentative_g = g_score[current] + cost
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.octile_heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score, neighbor))

        self.get_logger().error('A* search failed to find a path.')
        return None

    def world_to_map(self, wx, wy):
        res = self.map_data.info.resolution
        ox = self.map_data.info.origin.position.x
        oy = self.map_data.info.origin.position.y
        return int((wx - ox) / res), int((wy - oy) / res)

    def map_to_world(self, mx, my):
        res = self.map_data.info.resolution
        ox = self.map_data.info.origin.position.x
        oy = self.map_data.info.origin.position.y
        return (mx + 0.5) * res + ox, (my + 0.5) * res + oy

def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()