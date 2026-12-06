import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    board_config = os.path.join(
        get_package_share_directory('charuco_pose'), 'config', 'board.yaml')

    return LaunchDescription([
        Node(
            package='charuco_pose',
            executable='charuco_pose_node',
            name='charuco_pose',
            output='screen',
            parameters=[{
                'board_config': board_config,
            }],
        ),
    ])