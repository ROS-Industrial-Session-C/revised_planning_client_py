"""Adds, removes, attaches or detaches one scene object in the server's live environment.

The change stays in the live environment for every later planning request until it is
undone. Modes (parameter modify_scene):

  add     new link collision_object_name (sphere, cylinder or box) under collision_object_parent
  remove  remove the link collision_object_name
  attach  move the existing link under attach_parent_link, offset attach_position, and allow
          its collisions with attach_allowed_links
  detach  move the link back under attach_parent_link and drop those allowed collisions
"""

import uuid

import rclpy
from tesseract_msgs.msg import AllowedCollisionEntry
from tesseract_msgs.msg import CollisionGeometry
from tesseract_msgs.msg import EnvironmentCommand
from tesseract_msgs.msg import Geometry
from tesseract_msgs.msg import Joint
from tesseract_msgs.msg import VisualGeometry
from tesseract_msgs.srv import GetEnvironmentInformation
from tesseract_msgs.srv import ModifyEnvironment

# Mirrors tesseract::environment::ModifyAllowedCollisionsType (the .msg has no constant).
ACM_ADD = 0
ACM_REMOVE = 1


def main(args=None) -> int:
    rclpy.init(args=args)
    node = rclpy.create_node('modify_scene_client')
    logger = node.get_logger()

    try:
        # Parameters
        monitor_namespace = node.declare_parameter(
            'monitor_namespace', 'revised_planning_server').value
        request_timeout = node.declare_parameter('request_timeout', 10.0).value
        modify_scene = node.declare_parameter('modify_scene', 'add').value
        name = node.declare_parameter('collision_object_name', 'obj_1').value
        shape = node.declare_parameter('collision_object_shape', 'box').value
        size = node.declare_parameter('collision_object_size', [0.2, 0.2, 0.2]).value
        position = node.declare_parameter(
            'collision_object_position', [-0.40, 0.0, 1.10]).value
        parent = node.declare_parameter('collision_object_parent', 'world').value
        # true: adding a name that is already in the scene replaces that object
        # instead of failing, so a script can be run again without a remove.
        replace = node.declare_parameter('collision_object_replace', False).value
        # attach/detach: the link goes under attach_parent_link at offset attach_position
        attach_parent = node.declare_parameter('attach_parent_link', '').value
        attach_position = node.declare_parameter('attach_position', [0.0, 0.0, 0.0]).value
        allowed_links = [
            link for link in node.declare_parameter('attach_allowed_links', ['']).value
            if link]

        # Check the parameters
        if modify_scene not in ('add', 'remove', 'attach', 'detach'):
            logger.error("modify_scene must be 'add', 'remove', 'attach' or 'detach'")
            return 1
        if not name:
            logger.error('collision_object_name must not be empty')
            return 1
        if modify_scene == 'add':
            if shape not in ('sphere', 'cylinder', 'box'):
                logger.error("collision_object_shape must be 'sphere', 'cylinder' or 'box'")
                return 1
            if len(size) != {'sphere': 1, 'cylinder': 2, 'box': 3}[shape]:
                logger.error(
                    'collision_object_size needs 1 value for a sphere [radius], 2 for a '
                    'cylinder [radius, length], 3 for a box [x, y, z]')
                return 1
            if len(position) != 3:
                logger.error('collision_object_position must contain x, y, and z')
                return 1
            if not parent:
                logger.error('collision_object_parent must not be empty')
                return 1
        if modify_scene in ('attach', 'detach'):
            if not attach_parent:
                logger.error('attach_parent_link must not be empty')
                return 1
            if len(attach_position) != 3:
                logger.error('attach_position must contain x, y, and z')
                return 1

        # Create the service clients
        prefix = f'/{monitor_namespace}'
        information_client = node.create_client(
            GetEnvironmentInformation, f'{prefix}/get_tesseract_information')
        modify_client = node.create_client(ModifyEnvironment, f'{prefix}/modify_tesseract')

        # Read the environment id
        if not information_client.wait_for_service(timeout_sec=request_timeout):
            logger.error(f"Service '{information_client.srv_name}' is not available")
            return 1
        future = information_client.call_async(
            GetEnvironmentInformation.Request(
                flags=GetEnvironmentInformation.Request.LINK_NAMES))
        rclpy.spin_until_future_complete(node, future, timeout_sec=request_timeout)
        if not future.done():
            logger.error(f"Service '{information_client.srv_name}' timed out")
            return 1
        information = future.result()
        if not information.success:
            logger.error('Could not read the environment information')
            return 1

        # Build the commands
        commands = []

        if modify_scene == 'remove':
            command = EnvironmentCommand()
            command.command = EnvironmentCommand.REMOVE_LINK
            command.remove_link = name
            commands.append(command)

        if modify_scene == 'add':
            # Geometry; the server parses the uuid, an empty one aborts it with
            # boost::bad_lexical_cast
            geometry = Geometry()
            geometry.uuid = str(uuid.uuid4())
            if shape == 'sphere':
                geometry.type = Geometry.SPHERE
                geometry.sphere_radius = float(size[0])
            elif shape == 'cylinder':
                geometry.type = Geometry.CYLINDER
                geometry.cylinder_dimensions = [float(value) for value in size]
            else:
                geometry.type = Geometry.BOX
                geometry.box_dimensions = [float(value) for value in size]

            # Visual
            visual = VisualGeometry()
            visual.name = f'{name}_visual'
            visual.origin.orientation.w = 1.0
            visual.geometry = geometry
            visual.material.name = f'{name}_material'
            visual.material.color.r = 1.0
            visual.material.color.a = 1.0

            # Collision
            collision = CollisionGeometry()
            collision.name = f'{name}_collision'
            collision.origin.orientation.w = 1.0
            collision.geometry = geometry

            # Link and fixed joint under the parent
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
            command.add_joint.dynamics.empty = True
            command.add_joint.safety.empty = True
            command.add_joint.calibration.empty = True
            command.add_joint.mimic.empty = True
            command.add_joint.parent_to_joint_origin_transform.position.x = float(position[0])
            command.add_joint.parent_to_joint_origin_transform.position.y = float(position[1])
            command.add_joint.parent_to_joint_origin_transform.position.z = float(position[2])
            command.add_joint.parent_to_joint_origin_transform.orientation.w = 1.0
            command.add_replace_allowed = replace
            commands.append(command)

        if modify_scene == 'attach':
            # Move the link under the parent; the new joint needs a fresh name, the old
            # one (joint_<name>) is replaced
            command = EnvironmentCommand()
            command.command = EnvironmentCommand.MOVE_LINK
            command.move_link_joint.name = f'joint_{name}_attached'
            command.move_link_joint.type = Joint.FIXED
            command.move_link_joint.axis = [0.0, 0.0, 1.0]
            command.move_link_joint.parent_link_name = attach_parent
            command.move_link_joint.child_link_name = name
            command.move_link_joint.limits.empty = True
            command.move_link_joint.dynamics.empty = True
            command.move_link_joint.safety.empty = True
            command.move_link_joint.calibration.empty = True
            command.move_link_joint.mimic.empty = True
            command.move_link_joint.parent_to_joint_origin_transform.position.x = float(attach_position[0])
            command.move_link_joint.parent_to_joint_origin_transform.position.y = float(attach_position[1])
            command.move_link_joint.parent_to_joint_origin_transform.position.z = float(attach_position[2])
            command.move_link_joint.parent_to_joint_origin_transform.orientation.w = 1.0
            commands.append(command)

            # Allow the collisions between the link and the allowed links
            if allowed_links:
                command = EnvironmentCommand()
                command.command = EnvironmentCommand.MODIFY_ALLOWED_COLLISIONS
                command.modify_allowed_collisions_type = ACM_ADD
                for other in allowed_links:
                    entry = AllowedCollisionEntry()
                    entry.link_1 = name
                    entry.link_2 = other
                    entry.reason = 'attached'
                    command.modify_allowed_collisions.append(entry)
                commands.append(command)

        if modify_scene == 'detach':
            # Move the link back under the parent with its original joint name
            command = EnvironmentCommand()
            command.command = EnvironmentCommand.MOVE_LINK
            command.move_link_joint.name = f'joint_{name}'
            command.move_link_joint.type = Joint.FIXED
            command.move_link_joint.axis = [0.0, 0.0, 1.0]
            command.move_link_joint.parent_link_name = attach_parent
            command.move_link_joint.child_link_name = name
            command.move_link_joint.limits.empty = True
            command.move_link_joint.dynamics.empty = True
            command.move_link_joint.safety.empty = True
            command.move_link_joint.calibration.empty = True
            command.move_link_joint.mimic.empty = True
            command.move_link_joint.parent_to_joint_origin_transform.position.x = float(attach_position[0])
            command.move_link_joint.parent_to_joint_origin_transform.position.y = float(attach_position[1])
            command.move_link_joint.parent_to_joint_origin_transform.position.z = float(attach_position[2])
            command.move_link_joint.parent_to_joint_origin_transform.orientation.w = 1.0
            commands.append(command)

            # Drop the allowed collisions
            if allowed_links:
                command = EnvironmentCommand()
                command.command = EnvironmentCommand.MODIFY_ALLOWED_COLLISIONS
                command.modify_allowed_collisions_type = ACM_REMOVE
                for other in allowed_links:
                    entry = AllowedCollisionEntry()
                    entry.link_1 = name
                    entry.link_2 = other
                    entry.reason = 'attached'
                    command.modify_allowed_collisions.append(entry)
                commands.append(command)

        # Send the commands
        request = ModifyEnvironment.Request()
        request.id = information.id
        # append: apply on the current revision, no revision bookkeeping.
        request.append = True
        request.commands = commands
        if not modify_client.wait_for_service(timeout_sec=request_timeout):
            logger.error(f"Service '{modify_client.srv_name}' is not available")
            return 1
        future = modify_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=request_timeout)
        if not future.done():
            logger.error(f"Service '{modify_client.srv_name}' timed out")
            return 1
        response = future.result()
        if not response.success:
            logger.error(
                f"Scene command '{modify_scene}' for '{name}' was rejected by the environment")
            return 1

        logger.info(
            f"Scene command '{modify_scene}' for '{name}' applied; "
            f'environment revision {response.revision}')
        return 0
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        logger.error(str(error))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
