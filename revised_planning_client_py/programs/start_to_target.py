"""Default program: from the current joints to one target pose.

Run by the client when its `program` parameter is empty. The target comes from
`target_position`, `target_orientation` and `linear` in the client's yaml.
"""

import math
import os

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint


# Profile name of the program and its moves. Set PLAN_PROFILE in the environment to pick another one
# without editing this file.
PROFILE = os.environ.get('PLAN_PROFILE', 'DEFAULT')


def build_program(
    joint_names,
    start_positions,
    manipulator_info,
    target_position,
    target_orientation,
    linear,
):
    norm = math.sqrt(sum(value * value for value in target_orientation))
    if norm < 1e-9:
        raise ValueError('target_orientation is a zero-length quaternion')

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

    # --- Move 1: the target pose ---
    waypoint_1 = CartesianWaypoint()
    waypoint_1.transform.position.x = target_position[0]
    waypoint_1.transform.position.y = target_position[1]
    waypoint_1.transform.position.z = target_position[2]
    waypoint_1.transform.orientation.x = target_orientation[0] / norm
    waypoint_1.transform.orientation.y = target_orientation[1] / norm
    waypoint_1.transform.orientation.z = target_orientation[2] / norm
    waypoint_1.transform.orientation.w = target_orientation[3] / norm

    move_1 = MoveInstruction()
    move_1.move_type = (
        MoveInstruction.LINEAR if linear else MoveInstruction.FREESPACE
    )
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.cartesian.append(waypoint_1)
    program.instructions.append(move_1)
    return program
