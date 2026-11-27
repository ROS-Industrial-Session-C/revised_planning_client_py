from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from revised_planning_client_py.robots import DEFAULT_ROBOT
from revised_planning_client_py.robots import robot_file


def _launch_setup(context):
    # The joints and the controller action come from robots/<robot>.yaml. The node name sets the
    # service names (/<name>/execute, /<name>/cancel): give each arm its own executor.
    return [
        Node(
            package='revised_planning_client_py',
            executable='trajectory_executor',
            name=LaunchConfiguration('name').perform(context),
            output='screen',
            parameters=[robot_file(LaunchConfiguration('robot').perform(context))],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot',
                default_value=DEFAULT_ROBOT,
                description='robots/<robot>.yaml: ur5e, dual_fr3_left, dual_fr3_right',
            ),
            DeclareLaunchArgument(
                'name',
                default_value='trajectory_executor',
                description='node name, so the services are /<name>/execute and /<name>/cancel',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
