"""Planning client whose target is a TF frame, e.g. a frame moved with an interactive marker.

    ros2 run revised_planning_client_py tf_target_client <target_frame> --ros-args --params-file <yaml>

Same node and parameters as revised_planning_client (same yaml section), but the target is not
target_position / target_orientation: once the planning server and a complete /joint_states are
there, the client looks up working_frame -> <target_frame> in TF and plans to that pose (position
and orientation) with the configured program. The tool frame (tcp_frame) is sent to the pose of
<target_frame>, so the frame's orientation is the tool's target orientation.
"""

import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
import tf2_ros

from revised_planning_client_py.revised_planning_client import RevisedPlanningClient


class TfTargetClient(RevisedPlanningClient):

    def __init__(self, target_frame: str) -> None:
        super().__init__()
        self._target_frame = target_frame.lstrip('/')
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._target_received = False  # the base class waits for it before sending the goal
        self._tf_waiting_logged = False
        self.get_logger().info(
            f"Target: TF frame '{self._target_frame}' in '{self._working_frame}'"
        )

    def _lookup_target(self) -> bool:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._working_frame, self._target_frame, Time(), Duration(seconds=0.0)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            if not self._tf_waiting_logged:
                self.get_logger().info(
                    f"Waiting for TF '{self._working_frame}' -> '{self._target_frame}': {error}"
                )
                self._tf_waiting_logged = True
            return False
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        self._target_position = [translation.x, translation.y, translation.z]
        self._target_orientation = [rotation.x, rotation.y, rotation.z, rotation.w]
        self.get_logger().info(
            f"Target from TF '{self._target_frame}': position "
            f'{[round(v, 4) for v in self._target_position]}, orientation '
            f'{[round(v, 4) for v in self._target_orientation]} in '
            f"'{self._working_frame}'"
        )
        return True

    def _try_send_goal(self) -> None:
        # Read the target only once everything else is ready, so it is the latest marker pose
        if (not self._target_received and not self._goal_sent and not self._finished
                and self._get_start_positions() is not None
                and self._action_client.server_is_ready()):
            self._target_received = self._lookup_target()
        super()._try_send_goal()


def main(args=None) -> int:
    arguments = remove_ros_args(sys.argv if args is None else args)[1:]
    if len(arguments) != 1:
        print('usage: tf_target_client <target_frame> [--ros-args ...]', file=sys.stderr)
        return 2
    rclpy.init(args=args)
    client = None
    try:
        client = TfTargetClient(arguments[0])
        rclpy.spin(client)
        return 0 if client.successful else 1
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('tf_target_client').error(str(error))
        return 1
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
