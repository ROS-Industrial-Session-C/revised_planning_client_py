"""Move the tool along a line while it points straight down.

    ros2 launch revised_planning_client_py revised_planning_client.launch.py \\
        program:=constraint_ee_down

Six waypoints along y at x = 0.35, z = 0.40, all with the tool z axis down. Each carries
tolerances: none in position and tilt (roll, pitch), +-2.4 rad in yaw (rotation about the tool
z axis, which does not change where the tool points). A narrower yaw band made TrajOpt fail
with OPT_PENALTY_ITERATION_LIMIT. DescartesFPipeline ignores the tolerances and tries yaw
angles instead (profiles/constraint_ee_down_profile.yaml).
"""

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction


# Profile the program and its moves name, defined in profiles/constraint_ee_down_profile.yaml.
PROFILE = 'EE_DOWN'


def build_program(joint_names, start_positions, manipulator_info):
    program = CompositeInstruction()
    program.profile = PROFILE
    program.manipulator_info = manipulator_info

    # --- Move 1: freespace to the first point of the line -----------------------------
    # A pose for the tool, in manipulator_info.working_frame (base_link), in metres.
    waypoint_1 = CartesianWaypoint()
    waypoint_1.transform.position.x = 0.35
    waypoint_1.transform.position.y = -0.2
    waypoint_1.transform.position.z = 0.4
    # A unit quaternion (x, y, z, w). This one points the tool z axis straight down.
    waypoint_1.transform.orientation.x = 0.0
    waypoint_1.transform.orientation.y = 1.0
    waypoint_1.transform.orientation.z = 0.0
    waypoint_1.transform.orientation.w = 0.0
    # Allowed error below and above the pose: dx, dy, dz, then the rotation error about
    # the waypoint's x, y and z axes, in radians. Only the rotation about z may vary.
    waypoint_1.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_1.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_1 = MoveInstruction()
    # FREESPACE: the planner may move the tool any way it likes to get there.
    # LINEAR:    the tool moves in a straight line from the previous waypoint.
    move_1.move_type = MoveInstruction.FREESPACE
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.cartesian.append(waypoint_1)
    program.instructions.append(move_1)

    # --- Move 2: straight line to point 2 of 6 ----------------------------------------
    waypoint_2 = CartesianWaypoint()
    waypoint_2.transform.position.x = 0.35
    waypoint_2.transform.position.y = -0.12
    waypoint_2.transform.position.z = 0.4
    waypoint_2.transform.orientation.x = 0.0
    waypoint_2.transform.orientation.y = 1.0
    waypoint_2.transform.orientation.z = 0.0
    waypoint_2.transform.orientation.w = 0.0
    waypoint_2.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_2.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_2 = MoveInstruction()
    move_2.move_type = MoveInstruction.LINEAR
    move_2.manipulator_info = manipulator_info
    move_2.profile = PROFILE
    move_2.waypoint.cartesian.append(waypoint_2)
    program.instructions.append(move_2)

    # --- Move 3: straight line to point 3 of 6 ----------------------------------------
    waypoint_3 = CartesianWaypoint()
    waypoint_3.transform.position.x = 0.35
    waypoint_3.transform.position.y = -0.04
    waypoint_3.transform.position.z = 0.4
    waypoint_3.transform.orientation.x = 0.0
    waypoint_3.transform.orientation.y = 1.0
    waypoint_3.transform.orientation.z = 0.0
    waypoint_3.transform.orientation.w = 0.0
    waypoint_3.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_3.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_3 = MoveInstruction()
    move_3.move_type = MoveInstruction.LINEAR
    move_3.manipulator_info = manipulator_info
    move_3.profile = PROFILE
    move_3.waypoint.cartesian.append(waypoint_3)
    program.instructions.append(move_3)

    # --- Move 4: straight line to point 4 of 6 ----------------------------------------
    waypoint_4 = CartesianWaypoint()
    waypoint_4.transform.position.x = 0.35
    waypoint_4.transform.position.y = 0.04
    waypoint_4.transform.position.z = 0.4
    waypoint_4.transform.orientation.x = 0.0
    waypoint_4.transform.orientation.y = 1.0
    waypoint_4.transform.orientation.z = 0.0
    waypoint_4.transform.orientation.w = 0.0
    waypoint_4.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_4.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_4 = MoveInstruction()
    move_4.move_type = MoveInstruction.LINEAR
    move_4.manipulator_info = manipulator_info
    move_4.profile = PROFILE
    move_4.waypoint.cartesian.append(waypoint_4)
    program.instructions.append(move_4)

    # --- Move 5: straight line to point 5 of 6 ----------------------------------------
    waypoint_5 = CartesianWaypoint()
    waypoint_5.transform.position.x = 0.35
    waypoint_5.transform.position.y = 0.12
    waypoint_5.transform.position.z = 0.4
    waypoint_5.transform.orientation.x = 0.0
    waypoint_5.transform.orientation.y = 1.0
    waypoint_5.transform.orientation.z = 0.0
    waypoint_5.transform.orientation.w = 0.0
    waypoint_5.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_5.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_5 = MoveInstruction()
    move_5.move_type = MoveInstruction.LINEAR
    move_5.manipulator_info = manipulator_info
    move_5.profile = PROFILE
    move_5.waypoint.cartesian.append(waypoint_5)
    program.instructions.append(move_5)

    # --- Move 6: straight line to point 6 of 6 ----------------------------------------
    waypoint_6 = CartesianWaypoint()
    waypoint_6.transform.position.x = 0.35
    waypoint_6.transform.position.y = 0.2
    waypoint_6.transform.position.z = 0.4
    waypoint_6.transform.orientation.x = 0.0
    waypoint_6.transform.orientation.y = 1.0
    waypoint_6.transform.orientation.z = 0.0
    waypoint_6.transform.orientation.w = 0.0
    waypoint_6.lower_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    waypoint_6.upper_tolerances = [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]

    move_6 = MoveInstruction()
    move_6.move_type = MoveInstruction.LINEAR
    move_6.manipulator_info = manipulator_info
    move_6.profile = PROFILE
    move_6.waypoint.cartesian.append(waypoint_6)
    program.instructions.append(move_6)
    return program
