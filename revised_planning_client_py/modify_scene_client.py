import rclpy
from rclpy.node import Node
from tesseract_msgs.srv import GetEnvironmentInformation
from tesseract_msgs.srv import ModifyEnvironment

from revised_planning_client_py import scene


class ModifySceneClient(Node):
    """Adds or removes one scene object in the server's live environment.

    The change stays in the live environment for every later planning request
    until it is removed.
    """

    def __init__(self) -> None:
        super().__init__('modify_scene_client')

        self._monitor_namespace = self.declare_parameter(
            'monitor_namespace', 'revised_planning_server'
        ).value
        self._request_timeout = self.declare_parameter(
            'request_timeout', 10.0
        ).value
        self._modify_scene = self.declare_parameter(
            'modify_scene', 'add'
        ).value
        self._name = self.declare_parameter(
            'collision_object_name', 'obj_1'
        ).value
        self._shape = self.declare_parameter(
            'collision_object_shape', 'box'
        ).value
        self._size = self.declare_parameter(
            'collision_object_size', [0.2, 0.2, 0.2]
        ).value
        self._position = self.declare_parameter(
            'collision_object_position', [-0.40, 0.0, 1.10]
        ).value
        self._parent = self.declare_parameter(
            'collision_object_parent', 'world'
        ).value
        # true: adding a name that is already in the scene replaces that object
        # instead of failing, so a script can be run again without a remove.
        self._replace = self.declare_parameter(
            'collision_object_replace', False
        ).value

        if self._modify_scene not in ('add', 'remove'):
            raise ValueError("modify_scene must be 'add' or 'remove'")
        if self._modify_scene == 'add':
            scene.check_add_arguments(
                self._name,
                self._shape,
                self._size,
                self._position,
                self._parent,
            )
        elif not self._name:
            raise ValueError('collision_object_name must not be empty')

        prefix = f'/{self._monitor_namespace}'
        self._information_client = self.create_client(
            GetEnvironmentInformation, f'{prefix}/get_tesseract_information'
        )
        self._modify_client = self.create_client(
            ModifyEnvironment, f'{prefix}/modify_tesseract'
        )

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=self._request_timeout):
            raise RuntimeError(f"Service '{client.srv_name}' is not available")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self._request_timeout
        )
        if not future.done():
            raise RuntimeError(f"Service '{client.srv_name}' timed out")
        return future.result()

    def run(self) -> bool:
        information = self._call(
            self._information_client,
            GetEnvironmentInformation.Request(
                flags=GetEnvironmentInformation.Request.LINK_NAMES
            ),
        )
        if not information.success:
            raise RuntimeError('Could not read the environment information')

        if self._modify_scene == 'remove':
            commands = scene.remove_object_commands(self._name)
        else:
            commands = scene.add_object_commands(
                self._name,
                self._shape,
                self._size,
                self._position,
                self._parent,
                self._replace,
            )

        request = ModifyEnvironment.Request()
        request.id = information.id
        # append: apply on the current revision, no revision bookkeeping.
        request.append = True
        request.commands = commands
        response = self._call(self._modify_client, request)
        if not response.success:
            self.get_logger().error(
                f"Scene command '{self._modify_scene}' for "
                f"'{self._name}' was rejected by the environment"
            )
            return False

        self.get_logger().info(
            f"Scene command '{self._modify_scene}' for '{self._name}' "
            f'applied; environment revision {response.revision}'
        )
        return True


def main(args=None) -> int:
    rclpy.init(args=args)
    client = None
    try:
        client = ModifySceneClient()
        return 0 if client.run() else 1
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('modify_scene_client').error(str(error))
        return 1
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
