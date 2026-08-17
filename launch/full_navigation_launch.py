import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('amr_navigation')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')

    return LaunchDescription([
        # Robot Localization EKF Node
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                ('/odometry/filtered', '/odom/filtered')
            ]
        ),
        # Global A* Path Planner
        Node(
            package='amr_navigation',
            executable='a_star_planner',
            name='a_star_planner',
            output='screen'
        ),
        # Pure Pursuit Path Follower
        Node(
            package='amr_navigation',
            executable='pure_pursuit',
            name='pure_pursuit',
            output='screen'
        ),
        # Dynamic Collision Avoidance Interceptor
        Node(
            package='amr_navigation',
            executable='dynamic_avoidance',
            name='dynamic_avoidance',
            output='screen'
        )
    ])