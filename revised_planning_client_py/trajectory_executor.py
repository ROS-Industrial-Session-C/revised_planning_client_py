from typing import Dict, Optional

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tesseract_msgs.msg import Trajectory
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from revised_planning_client_py import trajectory_checks
from revised_planning_client_py.robots import declare_required


class TrajectoryExecutor(Node):
    """Holds the latest planned trajectory and runs it on request.

    Nothing moves until ~/execute is called, so the plan can be inspected in
    RViz first.
    """

    def __init__(self) -> None:
        super().__init__('trajectory_executor')

        trajectory_topic = self.declare_parameter(
            'trajectory_topic', '/tesseract_joint_trajectory_workbench'
        ).value
        # The robot: no defaults, they come from robots/<robot>.yaml (launch argument robot:=).
        controller_action = declare_required(
            self, 'controller_action', Parameter.Type.STRING, allow_empty=True
        )
        if not controller_action:
            raise ValueError(
                'this robot file has no controller_action: its trajectories cannot be run by '
                'one controller (plan-only, e.g. dual_fr3_both). Use one arm, e.g. dual_fr3_left.'
            )
        self._controller_joints = list(
            declare_required(self, 'joint_names', Parameter.Type.STRING_ARRAY)
        )
        self._start_tolerance = float(
            self.declare_parameter('start_tolerance', 0.05).value
        )
        self._goal_time_tolerance = float(
            self.declare_parameter('goal_time_tolerance', 1.0).value
        )
        self._clear_after_success = bool(
            self.declare_parameter('clear_after_success', True).value
        )

        trajectory_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._stored: Optional[Trajectory] = None
        self._latest_joint_state: Optional[JointState] = None
        self._goal_handle = None

        self.create_subscription(
            Trajectory,
            trajectory_topic,
            self._trajectory_callback,
            trajectory_qos,
        )
        self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos_profile_sensor_data,
        )
        self._action_client = ActionClient(
            self, FollowJointTrajectory, controller_action
        )
        self.create_service(Trigger, '~/execute', self._execute_callback)
        self.create_service(Trigger, '~/cancel', self._cancel_callback)
        self.get_logger().info(
            f"Waiting for a trajectory on '{trajectory_topic}'; "
            f"controller action '{controller_action}'"
        )

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _joint_state_callback(self, message: JointState) -> None:
        self._latest_joint_state = message

    def _trajectory_callback(self, message: Trajectory) -> None:
        self._stored = message
        error = self._validate(message)
        if error:
            self.get_logger().warn(
                f'Stored trajectory is not executable: {error}'
            )
            return
        states = message.joint_trajectories[0].states
        duration = _seconds(states[-1].time_from_start)
        self.get_logger().info(
            f'Stored trajectory ({len(states)} waypoints, {duration:.2f} s). '
            'Call ~/execute to run it.'
        )

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------

    def _execute_callback(self, request, response):
        if self._goal_handle is not None:
            return _fail(response, 'a trajectory is already executing')
        if self._stored is None:
            return _fail(response, 'no trajectory has been received')
        error = self._validate(self._stored)
        if error:
            return _fail(response, error)
        if not self._action_client.server_is_ready():
            return _fail(response, 'controller action server is not available')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self._to_joint_trajectory(self._stored)
        goal.goal_time_tolerance = _duration_msg(self._goal_time_tolerance)

        # A goal is claimed immediately so a second call is refused while the
        # acceptance is still in flight.
        self._goal_handle = False
        send_future = self._action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        send_future.add_done_callback(self._goal_response_callback)
        return _ok(response, 'trajectory sent to the controller')

    def _cancel_callback(self, request, response):
        if not self._goal_handle:
            return _fail(response, 'no trajectory is executing')
        self._goal_handle.cancel_goal_async()
        return _ok(response, 'cancel requested')

    # ------------------------------------------------------------------
    # Action client callbacks
    # ------------------------------------------------------------------

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._goal_handle = None
            self.get_logger().error('Controller rejected the trajectory')
            return
        self._goal_handle = goal_handle
        self.get_logger().info('Controller accepted the trajectory')
        goal_handle.get_result_async().add_done_callback(
            self._result_callback
        )

    def _feedback_callback(self, feedback_message) -> None:
        error = feedback_message.feedback.error.positions
        if error:
            self.get_logger().info(
                f'Max joint error {max(abs(e) for e in error):.4f} rad',
                throttle_duration_sec=1.0,
            )

    def _result_callback(self, future) -> None:
        result = future.result()
        self._goal_handle = None
        # A cancelled goal still carries error_code 0 (SUCCESSFUL), so the goal status
        # decides first.
        if result.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(
                'Execution cancelled before the end of the trajectory'
            )
            return
        code = result.result.error_code
        if (
            result.status == GoalStatus.STATUS_SUCCEEDED
            and code == FollowJointTrajectory.Result.SUCCESSFUL
        ):
            self.get_logger().info('Trajectory executed')
            if self._clear_after_success:
                self._stored = None
        else:
            self.get_logger().error(
                f'Execution ended with goal status {result.status}, error_code {code}: '
                f'{result.result.error_string or "no message"}'
            )

    # ------------------------------------------------------------------
    # Validation and conversion
    # ------------------------------------------------------------------

    def _current_positions(self) -> Dict[str, float]:
        state = self._latest_joint_state
        if state is None:
            return {}
        return dict(zip(state.name, state.position))

    def _validate(self, trajectory: Trajectory) -> Optional[str]:
        if len(trajectory.joint_trajectories) != 1:
            return (
                'expected exactly one joint trajectory, got '
                f'{len(trajectory.joint_trajectories)}'
            )
        states = trajectory.joint_trajectories[0].states
        if not states:
            return 'trajectory has no waypoints'
        error = trajectory_checks.check_joint_names(
            states[0].joint_names, self._controller_joints
        )
        if error:
            return error
        error = trajectory_checks.check_times(
            [_seconds(state.time_from_start) for state in states]
        )
        if error:
            return error
        if not self._current_positions():
            return 'no /joint_states received yet'
        return trajectory_checks.check_start(
            states[0].position,
            states[0].joint_names,
            self._current_positions(),
            self._start_tolerance,
        )

    def _to_joint_trajectory(self, trajectory: Trajectory) -> JointTrajectory:
        states = trajectory.joint_trajectories[0].states
        positions = trajectory_checks.reorder(
            states[0].joint_names,
            [state.position for state in states],
            self._controller_joints,
        )
        velocities = None
        if all(
            len(state.velocity) == len(state.joint_names) for state in states
        ):
            velocities = trajectory_checks.reorder(
                states[0].joint_names,
                [state.velocity for state in states],
                self._controller_joints,
            )

        message = JointTrajectory()
        message.joint_names = list(self._controller_joints)
        for index, state in enumerate(states):
            point = JointTrajectoryPoint()
            point.positions = positions[index]
            if velocities is not None:
                point.velocities = velocities[index]
            point.time_from_start = state.time_from_start
            message.points.append(point)
        return message


def _seconds(duration: DurationMsg) -> float:
    return duration.sec + duration.nanosec * 1e-9


def _duration_msg(seconds: float) -> DurationMsg:
    whole = int(seconds)
    return DurationMsg(sec=whole, nanosec=int((seconds - whole) * 1e9))


def _ok(response, message: str):
    response.success = True
    response.message = message
    return response


def _fail(response, message: str):
    response.success = False
    response.message = message
    return response


def main(args=None) -> int:
    rclpy.init(args=args)
    executor = None
    try:
        executor = TrajectoryExecutor()
        rclpy.spin(executor)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if executor is not None:
            executor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
