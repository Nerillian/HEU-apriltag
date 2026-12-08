"""识别节点启动文件：video 模式回放视频，live 模式直接订阅车端相机话题。

两种模式共用同一份识别代码，只有图像来源不同。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    source = LaunchConfiguration('source').perform(context)
    video_path = LaunchConfiguration('video_path').perform(context)
    camera_info_url = LaunchConfiguration('camera_info_url').perform(context)
    loop = LaunchConfiguration('loop').perform(context)
    input_timeout = float(LaunchConfiguration('input_timeout').perform(context))
    board_config_arg = LaunchConfiguration('board_config').perform(context)

    # 默认用安装到 share/ 里的那份板子参数，避免依赖启动时的当前目录
    board_config = board_config_arg or os.path.join(
        get_package_share_directory('charuco_pose'), 'config', 'board.yaml')

    actions = [
        Node(
            package='charuco_pose',
            executable='charuco_pose_node',
            name='charuco_pose',
            output='screen',
            parameters=[{
                'board_config': board_config,
                'input_timeout': input_timeout,
            }],
        ),
    ]

    if source == 'video':
        if not video_path:
            raise RuntimeError(
                'source:=video 需要同时指定 video_path:=<视频文件路径>')
        camera_frame_launch = os.path.join(
            get_package_share_directory('camera_frame'), 'launch', 'source.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(camera_frame_launch),
                launch_arguments={
                    'source': 'video',
                    'video_path': video_path,
                    'camera_info_url': camera_info_url,
                    'loop': loop,
                }.items(),
            )
        )
    # source == 'live' 时不启动回放，直接订阅车端相机发布的同名话题

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='video: 回放视频; live: 订阅车端相机话题'),
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='source:=video 时的视频文件路径'),
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='与视频匹配的标定文件 URL'),
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='视频是否循环回放'),
        DeclareLaunchArgument(
            'input_timeout', default_value='1.0',
            description='超过该秒数没有图像则判定输入超时'),
        DeclareLaunchArgument(
            'board_config', default_value='',
            description='板子参数路径; 留空使用包内的 config/board.yaml'),
        OpaqueFunction(function=launch_setup),
    ])
