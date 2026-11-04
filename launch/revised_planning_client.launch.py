import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    package_share = get_package_share_directory('revised_planning_client_py')
    client_config = os.path.join(
        package_share, 'config', 'revised_planning_client.yaml'
    )
    profiles_file = os.path.join(
        package_share, 'config', 'planner_profiles.yaml'
    )
    parameters = [client_config]

    # program:=<name> plans programs/<name>.py with the profiles in
    # profiles/<name>_profile.yaml or profiles/<name>.yaml (planner_profiles.yaml
    # if the example has neither). Pipeline comes from revised_planning_client.yaml.
    program = LaunchConfiguration('program').perform(context)
    program_file = ''
    if program:
        program_file = os.path.join(package_share, 'programs', f'{program}.py')
        if not os.path.exists(program_file):
            raise RuntimeError(f'no program {program_file}')
        for name in (f'{program}_profile', program):
            example_profiles = os.path.join(
                package_share, 'profiles', f'{name}.yaml'
            )
            if os.path.exists(example_profiles):
                profiles_file = example_profiles
                break

    parameters.append(
        {'profiles_file': profiles_file, 'program_file': program_file}
    )
    # trajectory_name:=<name> labels the trajectory in the rviz list; it
    # defaults to the program name.
    trajectory_name = (
        LaunchConfiguration('trajectory_name').perform(context) or program
    )
    if trajectory_name:
        parameters.append({'trajectory_name': trajectory_name})
    return [
        Node(
            package='revised_planning_client_py',
            executable='revised_planning_client',
            name='revised_planning_client',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'program',
                default_value='',
                description='name of a program in programs/ (empty: plan '
                'to target_position)',
            ),
            DeclareLaunchArgument(
                'trajectory_name',
                default_value='',
                description='label shown before the pipeline name in the '
                'rviz trajectory list (default: the program name)',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
