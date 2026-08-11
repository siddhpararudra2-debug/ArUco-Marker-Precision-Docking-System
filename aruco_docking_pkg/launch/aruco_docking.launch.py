from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aruco_docking_pkg',
            executable='aruco_docking_node',
            name='aruco_docking_node',
            output='screen'
        )
    ])
