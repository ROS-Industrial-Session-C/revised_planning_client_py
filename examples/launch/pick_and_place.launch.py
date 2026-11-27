import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from revised_planning_client_py.robots import DEFAULT_ROBOT
from revised_planning_client_py.robots import robot_file


def _launch_setup(context):
    # The robot file first, then the example's own config, which may override it.
    config = os.path.join(
        get_package_share_directory('revised_planning_client_py'),
        'examples',
        'config',
        'pick_and_place.yaml',
    )
    return [
        Node(
            package='revised_planning_client_py',
            executable='pick_and_place.py',
            name='pick_and_place',
            output='screen',
            parameters=[robot_file(LaunchConfiguration('robot').perform(context)), config],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('robot', default_value=DEFAULT_ROBOT),
            OpaqueFunction(function=_launch_setup),
        ]
    )
