from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aruco_docking_pkg',
            executable='aruco_docking_node',
            name='aruco_docking_node',
            output='screen',
            parameters=[{
                'marker_id': 0,
                'kp': 0.002,
                'perimeter_min': 380.0,
                'perimeter_max': 420.0,
                'approach_speed': 0.1,
                'reverse_speed': 0.05,
                'search_speed': 0.15,
                'publish_rate': 10.0,
            }]
        )
    ])
