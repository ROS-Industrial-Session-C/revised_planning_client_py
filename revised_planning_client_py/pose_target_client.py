"""Planning client that keeps listening: every geometry_msgs/PoseStamped on a topic is planned.

    ros2 run revised_planning_client_py pose_target_client <topic> --ros-args --params-file <yaml>

Same node and parameters as revised_planning_client (same yaml section: program, pipeline,
profiles, manipulator, tcp_frame, ...), but it does not stop after one plan. Each pose that arrives
while no request is running becomes the target (position and orientation of tcp_frame) of one
plan request; poses arriving during a request are ignored. A pose in another frame than
working_frame is transformed with TF. The planned trajectory is published as usual (Workbench,
trajectory_executor); the client never moves the robot.

Offset (parameters of this client only): target_offset [x, y, z] in m (default [0, 0, 0]) is
added to the received position along the axes of target_offset_frame (default: the pose's own
frame), e.g. -p target_offset:=[-0.053,0.067,0.0] -p target_offset_frame:=torso_link. The
orientation stays the received one.

Example, one plan per pose:
    ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \\
      "{header: {frame_id: base_link}, pose: {position: {x: 0.35, y: 0.16, z: 0.13}, orientation: {w: 1.0}}}"
"""

import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for tf2 transforms)
import tf2_ros

from revised_planning_client_py.revised_planning_client import RevisedPlanningClient


class PoseTargetClient(RevisedPlanningClient):

    def __init__(self, topic: str) -> None:
        super().__init__()
        # Idle until the first pose: the base class starts its send timer right away
        self._send_timer.cancel()
        self._target_received = False
        self._busy = False
        self._topic = topic
        self._target_offset = [
            float(v) for v in self.declare_parameter('target_offset', [0.0, 0.0, 0.0]).value
        ]
        if len(self._target_offset) != 3:
            raise ValueError('target_offset must contain x, y and z')
        self._target_offset_frame = (
            self.declare_parameter('target_offset_frame', '').value.lstrip('/')
        )
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._pose_subscription = self.create_subscription(
            PoseStamped, topic, self._pose_callback, 10
        )
        self.get_logger().info(
            f"Listening for PoseStamped on '{topic}': each pose is one plan request "
            f"(target of '{self._tcp_frame}' in '{self._working_frame}')"
        )
        if any(self._target_offset):
            self.get_logger().info(
                f'Offset {self._target_offset} m added to every pose, along the axes of '
                f"'{self._target_offset_frame or 'the pose frame'}'"
            )

    def _to_frame(self, pose: PoseStamped, target_frame: str):
        """The pose in target_frame (TF), or None after logging why not."""
        source = pose.header.frame_id.lstrip('/')
        if source == target_frame:
            return pose
        try:
            transform = self._tf_buffer.lookup_transform(
                target_frame, source, Time(), Duration(seconds=1.0)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            self.get_logger().error(
                f"Ignoring the pose: no TF '{target_frame}' -> '{source}': {error}"
            )
            return None
        return tf2_geometry_msgs.do_transform_pose_stamped(pose, transform)

    # ------------------------------------------------------------------
    # Incoming poses
    # ------------------------------------------------------------------

    def _pose_callback(self, message: PoseStamped) -> None:
        if self._busy:
            self.get_logger().warning('A plan request is running: ignoring this pose')
            return
        frame = message.header.frame_id.lstrip('/')
        if not frame:
            self.get_logger().error('Ignoring a pose without header.frame_id')
            return
        message.header.frame_id = frame
        received = message.pose.position
        received_position = [round(v, 4) for v in (received.x, received.y, received.z)]

        if any(self._target_offset):
            # Shift along the axes of the offset frame (the pose's own frame by default)
            message = self._to_frame(message, self._target_offset_frame or frame)
            if message is None:
                return
            message.pose.position.x += self._target_offset[0]
            message.pose.position.y += self._target_offset[1]
            message.pose.position.z += self._target_offset[2]

        message = self._to_frame(message, self._working_frame)
        if message is None:
            return

        position = message.pose.position
        orientation = message.pose.orientation
        self._target_position = [position.x, position.y, position.z]
        self._target_orientation = [orientation.x, orientation.y, orientation.z, orientation.w]
        self.get_logger().info(
            f'New target: position {[round(v, 4) for v in self._target_position]}, '
            f'orientation {[round(v, 4) for v in self._target_orientation]} in '
            f"'{self._working_frame}' (received {received_position} in frame '{frame}'"
            + (f", offset {self._target_offset} along '{self._target_offset_frame or frame}')"
               if any(self._target_offset) else ')')
        )
        self._start_request()

    def _start_request(self) -> None:
        """Reset the per-request state of the base class and send one goal."""
        self._busy = True
        self._target_received = True
        self._goal_sent = False
        self._finished = False
        self._successful = False
        self._result_timer = None
        self._trajectory_conversion_timer = None
        self._trajectory_conversion_future = None
        self._deadline = self.get_clock().now() + Duration(seconds=self._request_timeout)
        self.destroy_timer(self._send_timer)
        self._send_timer = self.create_timer(0.2, self._try_send_goal)

    # ------------------------------------------------------------------
    # End of one request: log, then wait for the next pose (no shutdown)
    # ------------------------------------------------------------------

    def _finish(self, successful: bool, message: str) -> None:
        if self._finished:
            return
        self._finished = True
        self._successful = successful
        for timer in (self._send_timer, self._result_timer, self._trajectory_conversion_timer):
            if timer is not None:
                timer.cancel()
        if successful:
            self.get_logger().info(message)
        else:
            self.get_logger().error(message)
        self._busy = False
        self.get_logger().info(f"Waiting for the next pose on '{self._topic}'")


def main(args=None) -> int:
    arguments = remove_ros_args(sys.argv if args is None else args)[1:]
    if len(arguments) != 1:
        print('usage: pose_target_client <topic> [--ros-args ...]', file=sys.stderr)
        return 2
    rclpy.init(args=args)
    client = None
    try:
        client = PoseTargetClient(arguments[0])
        rclpy.spin(client)
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('pose_target_client').error(str(error))
        return 1
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
