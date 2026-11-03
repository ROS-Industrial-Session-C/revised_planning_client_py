"""Builders for the EnvironmentCommands that add or remove a scene object."""

from typing import List
import uuid

from tesseract_msgs.msg import CollisionGeometry
from tesseract_msgs.msg import EnvironmentCommand
from tesseract_msgs.msg import Geometry
from tesseract_msgs.msg import Joint
from tesseract_msgs.msg import VisualGeometry

# Shape name -> (Geometry.type, number of values in the size list).
SHAPES = {
    'sphere': (Geometry.SPHERE, 1),  # [radius]
    'cylinder': (Geometry.CYLINDER, 2),  # [radius, length]
    'box': (Geometry.BOX, 3),  # [x, y, z]
}


def check_add_arguments(name, shape, size, position, parent) -> None:
    if not name:
        raise ValueError('collision_object_name must not be empty')
    if shape not in SHAPES:
        raise ValueError(
            "collision_object_shape must be 'sphere', 'cylinder' or 'box'"
        )
    dimension_count = SHAPES[shape][1]
    if len(size) != dimension_count:
        raise ValueError(
            f'collision_object_size needs {dimension_count} values '
            f'for collision_object_shape {shape}'
        )
    if len(position) != 3:
        raise ValueError('collision_object_position must contain x, y, and z')
    if not parent:
        raise ValueError('collision_object_parent must not be empty')


def _make_geometry(shape, size) -> Geometry:
    geometry = Geometry()
    geometry.type = SHAPES[shape][0]
    # The server parses this as a UUID; an empty string aborts it with
    # boost::bad_lexical_cast.
    geometry.uuid = str(uuid.uuid4())
    size = [float(value) for value in size]
    if shape == 'sphere':
        geometry.sphere_radius = size[0]
    elif shape == 'cylinder':
        geometry.cylinder_dimensions = size
    else:
        geometry.box_dimensions = size
    return geometry


def remove_object_commands(name: str) -> List[EnvironmentCommand]:
    command = EnvironmentCommand()
    command.command = EnvironmentCommand.REMOVE_LINK
    command.remove_link = name
    return [command]


def add_object_commands(
    name: str, shape, size, position, parent: str, replace: bool
) -> List[EnvironmentCommand]:
    geometry = _make_geometry(shape, size)

    visual = VisualGeometry()
    visual.name = f'{name}_visual'
    visual.origin.orientation.w = 1.0
    visual.geometry = geometry
    visual.material.name = f'{name}_material'
    visual.material.color.r = 1.0
    visual.material.color.a = 1.0

    collision = CollisionGeometry()
    collision.name = f'{name}_collision'
    collision.origin.orientation.w = 1.0
    collision.geometry = geometry

    command = EnvironmentCommand()
    command.command = EnvironmentCommand.ADD_LINK
    command.add_link.name = name
    command.add_link.inertial.origin.orientation.w = 1.0
    command.add_link.inertial.empty = True
    command.add_link.visual.append(visual)
    command.add_link.collision.append(collision)
    command.add_joint.name = f'joint_{name}'
    command.add_joint.type = Joint.FIXED
    command.add_joint.axis = [0.0, 0.0, 1.0]
    command.add_joint.parent_link_name = parent
    command.add_joint.child_link_name = name
    command.add_joint.limits.empty = True
    transform = command.add_joint.parent_to_joint_origin_transform
    (
        transform.position.x,
        transform.position.y,
        transform.position.z,
    ) = (float(value) for value in position)
    transform.orientation.w = 1.0
    command.add_replace_allowed = replace
    return [command]
