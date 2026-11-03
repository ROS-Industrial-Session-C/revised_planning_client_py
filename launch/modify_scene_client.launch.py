import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('revised_planning_client_py'),
        'config',
        'modify_scene_client.yaml',
    )
    return LaunchDescription(
        [
            Node(
                package='revised_planning_client_py',
                executable='modify_scene_client',
                name='modify_scene_client',
                output='screen',
                parameters=[config],
            )
        ]
    )
