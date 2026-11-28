from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint


# Profile from config/planner_profiles.yaml.
PROFILE = 'FREESPACE_TABLE'
# Start from the ready pose (run the go_ready program first).
# The waypoints are at z = 0.35 m: with the tool down the EGU 50 jaws reach about 0.277 m below
# tool0, so their tips are about 7 cm above the table top (z = 0 in base_link).


def build_program(joint_names, start_positions, manipulator_info):
    """Return the program to plan."""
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

    # --- Move 1 ---
    # Tool pose in manipulator_info.working_frame, in metres.
    waypoint_1 = CartesianWaypoint()
    waypoint_1.transform.position.x = -0.2
    waypoint_1.transform.position.y = 0.7
    waypoint_1.transform.position.z = 0.35
    # Quaternion (x, y, z, w): tool z axis straight down.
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

    # --- Move 2 ---
    waypoint_2 = CartesianWaypoint()
    waypoint_2.transform.position.x = -0.2
    waypoint_2.transform.position.y = 0.4
    waypoint_2.transform.position.z = 0.35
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

    # --- Move 3 ---
    waypoint_3 = CartesianWaypoint()
    waypoint_3.transform.position.x = 0.0
    waypoint_3.transform.position.y = 0.4
    waypoint_3.transform.position.z = 0.35
    waypoint_3.transform.orientation.x = 0.0
    waypoint_3.transform.orientation.y = 1.0
    waypoint_3.transform.orientation.z = 0.0
    waypoint_3.transform.orientation.w = 0.0

    move_3 = MoveInstruction()
    move_3.move_type = MoveInstruction.FREESPACE
    move_3.manipulator_info = manipulator_info
    move_3.profile = PROFILE
    move_3.waypoint.cartesian.append(waypoint_3)
    program.instructions.append(move_3)
    return program
