"""Publishes the pose of a TF frame ONCE as geometry_msgs/PoseStamped, then exits, e.g. for the
target_topic of revised_planning_client (a frame moved with the interactive marker of the rqt frame
editor).

    ros2 run revised_planning_client_py tf_pose_publisher --ros-args \\
      -p target_frame:=my_frame -p reference_frame:=base_link -p topic:=/target_pose

It waits for the TF and for a subscriber on the topic (e.g. the planning client waiting for its
target), so the single message is not lost, publishes, and exits (code 0; 1 after timeout).

Parameters:
  target_frame     TF frame to publish (default my_frame)
  reference_frame  frame of the published pose, the planning client's working_frame (base_link)
  topic            output topic (default /target_pose)
  timeout          seconds to wait for the TF and a subscriber (default 30)
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros


class TfPosePublisher(Node):

    def __init__(self) -> None:
        super().__init__('tf_pose_publisher')
        self._target_frame = self.declare_parameter('target_frame', 'my_frame').value.lstrip('/')
        self._reference_frame = self.declare_parameter('reference_frame', 'base_link').value.lstrip('/')
        self._topic = self.declare_parameter('topic', '/target_pose').value
        self._timeout = float(self.declare_parameter('timeout', 30.0).value)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._publisher = self.create_publisher(PoseStamped, self._topic, 10)

    def _spin_until(self, condition, deadline) -> bool:
        while rclpy.ok() and time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return condition()

    def _lookup(self):
        try:
            return self._tf_buffer.lookup_transform(
                self._reference_frame, self._target_frame, Time(), Duration(seconds=0.0)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None

    def run(self) -> bool:
        deadline = time.monotonic() + self._timeout
        log = self.get_logger()
        log.info(f"Waiting for TF '{self._reference_frame}' -> '{self._target_frame}' "
                 f"and a subscriber on '{self._topic}' (timeout {self._timeout:.0f} s)")
        if not self._spin_until(lambda: self._lookup() is not None, deadline):
            log.error(f"No TF '{self._reference_frame}' -> '{self._target_frame}'")
            return False
        if not self._spin_until(lambda: self._publisher.get_subscription_count() > 0, deadline):
            log.error(f"Nobody subscribes to '{self._topic}' (start the planning client first)")
            return False

        transform = self._lookup()  # latest pose, read just before publishing
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self._reference_frame
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        self._publisher.publish(pose)
        position = [round(v, 4) for v in (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)]
        log.info(f"Published '{self._target_frame}' once on '{self._topic}': position {position} "
                 f"in '{self._reference_frame}'")
        # Give the middleware a moment to deliver the single message before exiting
        self._spin_until(lambda: False, time.monotonic() + 0.5)
        return True


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = TfPosePublisher()
        return 0 if node.run() else 1
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('tf_pose_publisher').error(str(error))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
