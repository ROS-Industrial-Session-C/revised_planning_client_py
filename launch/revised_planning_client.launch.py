import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('revised_planning_client_py')
    client_config = os.path.join(
        package_share, 'config', 'revised_planning_client.yaml'
    )
    profiles_file = os.path.join(
        package_share, 'config', 'planner_profiles.yaml'
    )

    return LaunchDescription(
        [
            Node(
                package='revised_planning_client_py',
                executable='revised_planning_client',
                name='revised_planning_client',
                output='screen',
                parameters=[client_config, {'profiles_file': profiles_file}],
            ),
        ]
    )
