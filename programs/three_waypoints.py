from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction


# Profile the program and its moves name (see config/planner_profiles.yaml).
PROFILE = 'FREESPACE_TABLE'


def build_program(joint_names, start_positions, manipulator_info):
    """Called by the client; returns the program to plan. The client puts the arm's current
    joints in front of the moves."""
    program = CompositeInstruction()
    program.profile = PROFILE
    program.manipulator_info = manipulator_info

    # --- Move 1: freespace to waypoint 1 ----------------------------------------------
    # A pose for the tool, in manipulator_info.working_frame (base_link), in metres.
    waypoint_1 = CartesianWaypoint()
    waypoint_1.transform.position.x = -0.2
    waypoint_1.transform.position.y = 0.7
    waypoint_1.transform.position.z = 0.25
    # A unit quaternion (x, y, z, w). This one points the tool z axis straight down.
    waypoint_1.transform.orientation.x = 0.0
    waypoint_1.transform.orientation.y = 1.0
    waypoint_1.transform.orientation.z = 0.0
    waypoint_1.transform.orientation.w = 0.0

    move_1 = MoveInstruction()
    # FREESPACE: the planner may move the tool any way it likes to get there.
    # LINEAR:    the tool moves in a straight line from the previous waypoint.
    move_1.move_type = MoveInstruction.FREESPACE
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.cartesian.append(waypoint_1)
    program.instructions.append(move_1)

    # --- Move 2: freespace to waypoint 2 ----------------------------------------------
    waypoint_2 = CartesianWaypoint()
    waypoint_2.transform.position.x = -0.2
    waypoint_2.transform.position.y = 0.4
    waypoint_2.transform.position.z = 0.25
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

    # --- Move 3: freespace to waypoint 3 ----------------------------------------------
    waypoint_3 = CartesianWaypoint()
    waypoint_3.transform.position.x = 0.0
    waypoint_3.transform.position.y = 0.4
    waypoint_3.transform.position.z = 0.25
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
