from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Needs the planning server, the trajectory conversion service and the kinematics service
    # (tesseract_planning_kinematics) of the revised_planning_server compose file.
    return LaunchDescription([
        DeclareLaunchArgument('program', default_value='', description='program to load at start'),
        DeclareLaunchArgument('monitor_namespace', default_value='revised_planning_server'),
        Node(
            package='revised_planning_client_py',
            executable='planning_ui',
            name='planning_ui',
            output='screen',
            parameters=[{
                'program': LaunchConfiguration('program'),
                'monitor_namespace': LaunchConfiguration('monitor_namespace'),
            }],
        ),
    ])
