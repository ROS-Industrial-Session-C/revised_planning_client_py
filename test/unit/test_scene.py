import pytest
from tesseract_msgs.msg import EnvironmentCommand, Geometry

from revised_planning_client_py import scene


def test_add_box_command():
    (command,) = scene.add_object_commands(
        'obj', 'box', [0.1, 0.2, 0.3], [1.0, 2.0, 3.0], 'world', True
    )
    assert command.command == EnvironmentCommand.ADD_LINK
    assert command.add_link.name == 'obj'
    assert command.add_link.collision[0].geometry.type == Geometry.BOX
    assert list(command.add_link.collision[0].geometry.box_dimensions) == [
        0.1,
        0.2,
        0.3,
    ]
    assert command.add_joint.parent_link_name == 'world'
    assert command.add_joint.parent_to_joint_origin_transform.position.z == 3.0
    assert command.add_replace_allowed is True
    # The server parses the geometry uuid; it must never be empty.
    assert command.add_link.collision[0].geometry.uuid


def test_remove_command():
    (command,) = scene.remove_object_commands('obj')
    assert command.command == EnvironmentCommand.REMOVE_LINK
    assert command.remove_link == 'obj'


@pytest.mark.parametrize(
    'name, shape, size, position, parent',
    [
        ('', 'box', [1, 1, 1], [0, 0, 0], 'world'),
        ('o', 'cone', [1], [0, 0, 0], 'world'),
        ('o', 'box', [1], [0, 0, 0], 'world'),
        ('o', 'sphere', [1], [0, 0], 'world'),
        ('o', 'sphere', [1], [0, 0, 0], ''),
    ],
)
def test_check_add_arguments_rejects(name, shape, size, position, parent):
    with pytest.raises(ValueError):
        scene.check_add_arguments(name, shape, size, position, parent)
