import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    package_share = get_package_share_directory('revised_planning_client_py')
    # scene:=<name> uses scenes/<name>.yaml; empty uses config/modify_scene_client.yaml.
    scene = LaunchConfiguration('scene').perform(context)
    if scene:
        config = os.path.join(package_share, 'scenes', f'{scene}.yaml')
        if not os.path.exists(config):
            raise RuntimeError(f'no scene {config}')
    else:
        config = os.path.join(
            package_share, 'config', 'modify_scene_client.yaml'
        )
    parameters = [config]
    # modify_scene:=add|remove overrides the action in the file.
    action = LaunchConfiguration('modify_scene').perform(context)
    if action:
        parameters.append({'modify_scene': action})
    return [
        Node(
            package='revised_planning_client_py',
            executable='modify_scene_client',
            name='modify_scene_client',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'scene',
                default_value='',
                description='name of a file in scenes/ (empty: '
                'config/modify_scene_client.yaml)',
            ),
            DeclareLaunchArgument(
                'modify_scene',
                default_value='',
                description='add or remove; empty keeps the value in the file',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
