import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    client_config = os.path.join(
        get_package_share_directory('revised_planning_client_py'),
        'config',
        'revised_planning_client.yaml',
    )
    return LaunchDescription(
        [
            Node(
                package='revised_planning_client_py',
                executable='revised_planning_client',
                name='revised_planning_client',
                output='screen',
                parameters=[client_config],
            )
        ]
    )
