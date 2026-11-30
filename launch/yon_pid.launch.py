import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('vrx_odev'),
        'config',
        'pid.yaml',
    )
    return LaunchDescription([
        Node(
            package='vrx_odev',
            executable='yon_pid',
            name='yon_pid',
            output='screen',
            parameters=[config, {'run_name': 'demo'}],
        )
    ])
