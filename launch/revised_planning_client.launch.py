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
    # The robot file (robots/<robot>.yaml) first, then the task config, which may override it.
    robot = robot_file(LaunchConfiguration('robot').perform(context))
    # A file name in the package's config/ directory, or an absolute path.
    config = LaunchConfiguration('config').perform(context)
    if not os.path.isabs(config):
        config = os.path.join(
            get_package_share_directory('revised_planning_client_py'),
            'config',
            config,
        )
    return [
        Node(
            package='revised_planning_client_py',
            executable='revised_planning_client',
            name='revised_planning_client',
            output='screen',
            parameters=[robot, config],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot',
                default_value=DEFAULT_ROBOT,
                description='robots/<robot>.yaml: ur5e, dual_fr3_left, dual_fr3_right, dual_fr3_both',
            ),
            DeclareLaunchArgument(
                'config', default_value='revised_planning_client.yaml'
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
