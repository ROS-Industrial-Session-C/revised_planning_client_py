"""Plan round the box of scenes/collision_scene.yaml, with a chosen collision config.

    ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene
    ros2 launch revised_planning_client_py revised_planning_client.launch.py program:=collision

task_name: FreespacePipeline for the first three profiles, TrajOptPipeline for the last three.
OMPL is random: run an OMPL profile a few times before comparing.
"""

import os

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint


# From profiles/collision_profile.yaml:
#   SMALL_MARGIN         1 cm from the box (checked with 0)
#   SAFE_MARGIN          5 cm from the box
#   CONTINUOUS           as SAFE_MARGIN, checked along the motion
#   COST                 TrajOpt: collision is a penalty (5 cm)
#   CONSTRAINT           TrajOpt: collision is a hard constraint (3 cm)
#   COST_AND_CONSTRAINT  TrajOpt: both
# Set PLAN_PROFILE in the environment to pick another one without editing this file.
PROFILE = os.environ.get('PLAN_PROFILE', 'SMALL_MARGIN')


def build_program(joint_names, start_positions, manipulator_info):
    program = CompositeInstruction()
    program.profile = PROFILE
    program.manipulator_info = manipulator_info

    # --- Start: the arm's current joints, read from /joint_states ---
    start_waypoint = StateWaypoint()
    start_waypoint.joint_names = joint_names
    start_waypoint.position = start_positions

    start_move = MoveInstruction()
    start_move.move_type = MoveInstruction.FREESPACE
    start_move.manipulator_info = manipulator_info
    start_move.profile = PROFILE
    start_move.waypoint.state.append(start_waypoint)
    program.instructions.append(start_move)

    # --- Move 1: turn the tool down, in place (position = start pose from tf2_echo) ---
    waypoint_1 = CartesianWaypoint()
    waypoint_1.transform.position.x = 0.393
    waypoint_1.transform.position.y = 0.233
    waypoint_1.transform.position.z = 0.4
    waypoint_1.transform.orientation.x = 0.0
    waypoint_1.transform.orientation.y = 1.0
    waypoint_1.transform.orientation.z = 0.0
    waypoint_1.transform.orientation.w = 0.0

    move_1 = MoveInstruction()
    move_1.move_type = MoveInstruction.FREESPACE
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.cartesian.append(waypoint_1)
    program.instructions.append(move_1)

    # --- Move 2: translate to the target (+y side of base_link), through the box ---
    waypoint_2 = CartesianWaypoint()
    waypoint_2.transform.position.x = -0.2
    waypoint_2.transform.position.y = 0.55
    waypoint_2.transform.position.z = 0.4
    waypoint_2.transform.orientation.x = 0.0
    waypoint_2.transform.orientation.y = 1.0
    waypoint_2.transform.orientation.z = 0.0
    waypoint_2.transform.orientation.w = 0.0

    move_2 = MoveInstruction()
    move_2.move_type = MoveInstruction.FREESPACE
    move_2.manipulator_info = manipulator_info
    move_2.profile = PROFILE
    move_2.waypoint.cartesian.append(waypoint_2)
    program.instructions.append(move_2)
    return program
