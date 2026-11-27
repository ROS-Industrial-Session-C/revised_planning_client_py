"""Approach a target from the side, then retreat upwards.

From the current joints:
  1. free motion to the target shifted SIDE_OFFSET outwards along the working frame's y axis
     (+y for a left arm, -y for a right arm, from the manipulator name),
  2. straight line to the target,
  3. straight line LIFT up along the working frame's z axis.
Only the target POSITION is used: all three waypoints have the fixed ORIENTATION below, the tool
level and pointing forward, whatever the target orientation. The target comes from target_position,
or from a geometry_msgs/PoseStamped on target_topic (see the client's yaml).
Plan it with a pipeline that handles straight lines, e.g. TrajOptPipeline.
"""

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

SIDE_OFFSET = 0.05  # m, outwards along the working frame's y axis
LIFT = 0.05  # m, up along the working frame's z axis
PROFILE = 'DEFAULT'
# Tool orientation (x, y, z, w) in the working frame, for all waypoints. Identity: the tool frame's
# axes are the working frame's. For the G1 (left/right_hand_point_contact in base_link): the hand's
# x axis (wrist to fingers) points forward along base_link x and its z axis up, so the hand is level
# and points forward, not down.
ORIENTATION = (0.0, 0.0, 0.0, 1.0)


def outward_sign(manipulator):
    """+1 (towards +y) for a left arm, -1 for a right arm."""
    if manipulator.startswith('right'):
        return -1.0
    return 1.0


def _cartesian_move(position, orientation, move_type, manipulator_info):
    waypoint = CartesianWaypoint()
    waypoint.transform.position.x = position[0]
    waypoint.transform.position.y = position[1]
    waypoint.transform.position.z = position[2]
    waypoint.transform.orientation.x = orientation[0]
    waypoint.transform.orientation.y = orientation[1]
    waypoint.transform.orientation.z = orientation[2]
    waypoint.transform.orientation.w = orientation[3]

    move = MoveInstruction()
    move.move_type = move_type
    move.manipulator_info = manipulator_info
    move.profile = PROFILE
    move.waypoint.cartesian.append(waypoint)
    return move


def build_program(
    joint_names, start_positions, manipulator_info, target_position, target_orientation
):
    """Return the program to plan. target_orientation is ignored: see ORIENTATION."""
    orientation = ORIENTATION
    x, y, z = target_position
    side_y = y + outward_sign(manipulator_info.manipulator) * SIDE_OFFSET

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

    # --- 1. Free motion to the side of the target ---
    program.instructions.append(
        _cartesian_move([x, side_y, z], orientation, MoveInstruction.FREESPACE, manipulator_info)
    )
    # --- 2. Straight line to the target ---
    program.instructions.append(
        _cartesian_move([x, y, z], orientation, MoveInstruction.LINEAR, manipulator_info)
    )
    # --- 3. Straight line up ---
    program.instructions.append(
        _cartesian_move([x, y, z + LIFT], orientation, MoveInstruction.LINEAR, manipulator_info)
    )
    return program
