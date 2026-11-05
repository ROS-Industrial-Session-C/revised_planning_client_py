import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('revised_planning_client_py'),
        'examples',
        'config',
        'pick_and_place.yaml',
    )
    return LaunchDescription(
        [
            Node(
                package='revised_planning_client_py',
                executable='pick_and_place.py',
                name='pick_and_place',
                output='screen',
                parameters=[config],
            )
        ]
    )
