"""Write text on a flat whiteboard.

    ros2 launch revised_planning_client_py revised_planning_client.launch.py \\
        program:=whiteboard_write

Per stroke: FREESPACE to above its start, LINEAR down, LINEAR along the points,
FREESPACE back up. Set BOARD_ORIGIN and BOARD_Z to the real board position.
"""

import math
from rclpy.logging import get_logger

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

log = get_logger('whiteboard_write')

PROFILE = 'DEFAULT'
TEXT = 'IPA'

# Metres in base_link. Board axes: u = +x, v = +y; a letter spans v = 0 to -2.
BOARD_ORIGIN = (-0.2, 0.60)  # top-left corner of the first letter
BOARD_Z = 0.24
PEN_CLEARANCE = 0.0
HOVER_HEIGHT = 0.08

LETTER_WIDTH = 0.05    # metres per unit of u
LETTER_HEIGHT = 0.08   # metres per unit of v
LETTER_SPACING = 0.03  # gap between letters, along +x

TOOL_DOWN = (0.0, 1.0, 0.0, 0.0)  # (x, y, z, w): tool z axis straight down
ARC_STEPS = 8                     # segments per half circle


def _arc(centre_u, centre_v, radius_u, radius_v, start_deg, end_deg):
    """Points on an ellipse, angles counter-clockwise from +u (start > end runs clockwise)."""
    steps = max(1, round(abs(end_deg - start_deg) / 180 * ARC_STEPS))
    points = []
    for i in range(steps + 1):
        angle = math.radians(start_deg + (end_deg - start_deg) * i / steps)
        points.append((centre_u + radius_u * math.cos(angle),
                       centre_v + radius_v * math.sin(angle)))
    return points


# Stem up, then the bowl clockwise back to the stem.
_P = [(0.0, -2.0), (0.0, 0.0)] + _arc(0.0, -0.5, 1.0, 0.5, 90, -90)[1:]

# Letter -> strokes, each a list of (u, v) points.
LETTERS = {
    'I': [[(0.0, 0.0), (0.0, -2.0)]],
    'L': [[(0.0, 0.0), (0.0, -2.0), (2.0, -2.0)]],
    'T': [[(0.0, 0.0), (0.0, -2.0)], [(0.5, 0.0), (0.5, -1.0)]],
    'P': [_P],
    'R': [_P + [(1.0, -2.0)]],
    'A': [[(0.0, -2.0), (0.5, 0.0), (1.0, -2.0)], [(0.2, -1.2), (0.8, -1.2)]],
    'O': [_arc(0.5, -1.0, 0.5, 1.0, 90, -270)],
    # Upper curl counter-clockwise, then lower curl clockwise.
    'S': [_arc(0.5, -0.5, 0.5, 0.5, 30, 270) + _arc(0.5, -1.5, 0.5, 0.5, 90, -150)[1:]],
    '-': [[(0.0, -1.0), (1.0, -1.0)]],
}


def _move(move_type, x, y, z, manipulator_info):
    waypoint = CartesianWaypoint()
    waypoint.transform.position.x = x
    waypoint.transform.position.y = y
    waypoint.transform.position.z = z
    (waypoint.transform.orientation.x,
     waypoint.transform.orientation.y,
     waypoint.transform.orientation.z,
     waypoint.transform.orientation.w) = TOOL_DOWN

    move = MoveInstruction()
    move.move_type = move_type
    move.manipulator_info = manipulator_info
    move.profile = PROFILE
    move.waypoint.cartesian.append(waypoint)
    return move


def _strokes(text):
    """Strokes of the text as lists of (x, y) points in metres."""
    strokes = []
    for index, character in enumerate(text):
        if character not in LETTERS:
            raise ValueError(f"No shape for '{character}'; add it to LETTERS")
        x_offset = BOARD_ORIGIN[0] + index * (LETTER_WIDTH + LETTER_SPACING)
        for stroke in LETTERS[character]:
            strokes.append([
                (x_offset + u * LETTER_WIDTH, BOARD_ORIGIN[1] + v * LETTER_HEIGHT)
                for u, v in stroke
            ])
    return strokes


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

    write_z = BOARD_Z + PEN_CLEARANCE
    hover_z = BOARD_Z + HOVER_HEIGHT
    free, line = MoveInstruction.FREESPACE, MoveInstruction.LINEAR

    for stroke in _strokes(TEXT):
        (first_x, first_y), (last_x, last_y) = stroke[0], stroke[-1]
        moves = [(free, first_x, first_y, hover_z), (line, first_x, first_y, write_z)]
        moves += [(line, x, y, write_z) for x, y in stroke[1:]]
        moves.append((free, last_x, last_y, hover_z))
        for move_type, x, y, z in moves:
            program.instructions.append(_move(move_type, x, y, z, manipulator_info))

    log.info(f"'{TEXT}': {len(program.instructions)} moves, write_z={write_z}, hover_z={hover_z}")
    return program
