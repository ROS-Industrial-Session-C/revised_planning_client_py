from datetime import datetime
import importlib
import os
from typing import List, Optional
from zoneinfo import ZoneInfo

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState
from tesseract_msgs.msg import Trajectory
from tesseract_msgs.srv import GetEnvironmentInformation
from tesseract_planning_instruction_msgs.action import GetMotionPlan
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import ManipulatorInfo
from tesseract_planning_instruction_msgs.srv import (
    TrajectoryConversionRosToTesseract,
)
from trajectory_msgs.msg import JointTrajectory

from revised_planning_client_py import task_report
from revised_planning_client_py.robots import declare_required
from revised_planning_client_py.programs import start_to_target
from revised_planning_client_py.profiles import check_profile_names
from revised_planning_client_py.profiles import load_profiles
from revised_planning_client_py.profiles import profile_names_used


class RevisedPlanningClient(Node):

    # ==================================================================
    # Parameters, publishers and clients
    # ==================================================================

    def __init__(self) -> None:
        super().__init__('revised_planning_client')

        self._action_name = self.declare_parameter(
            'action_name', 'tesseract_get_structured_motion_plan'
        ).value
        self._trajectory_output = self.declare_parameter(
            'trajectory_output', 'tesseract'
        ).value
        self._legacy_trajectory_topic = self.declare_parameter(
            'legacy_trajectory_topic', '/legacy_joint_trajectory_workbench'
        ).value
        self._tesseract_trajectory_topic = self.declare_parameter(
            'tesseract_trajectory_topic',
            '/tesseract_joint_trajectory_workbench',
        ).value
        self._trajectory_conversion_service = self.declare_parameter(
            'trajectory_conversion_service',
            '/trajectory_conversion/ros_to_tesseract',
        ).value
        self._trajectory_conversion_timeout = self.declare_parameter(
            'trajectory_conversion_timeout', 5.0
        ).value
        self._monitor_namespace = self.declare_parameter(
            'monitor_namespace', 'revised_planning_server'
        ).value
        self._explain = self.declare_parameter('explain', True).value
        self._task_name = self.declare_parameter(
            'task_name', 'TrajOptPipeline'
        ).value
        self._trajectory_name = self.declare_parameter(
            'trajectory_name', ''
        ).value
        self._executor_name = self.declare_parameter(
            'executor_name', 'TaskflowExecutor'
        ).value
        # The robot: no defaults, they come from robots/<robot>.yaml (launch argument robot:=).
        self._manipulator = declare_required(
            self, 'manipulator', Parameter.Type.STRING
        )
        self._working_frame = declare_required(
            self, 'working_frame', Parameter.Type.STRING
        )
        self._tcp_frame = declare_required(
            self, 'tcp_frame', Parameter.Type.STRING
        )
        # The environment id the planning server must report; empty skips the check.
        self._environment_name = self.declare_parameter(
            'environment_name', ''
        ).value
        self._manipulator_ik_solver = self.declare_parameter(
            'manipulator_ik_solver', ''
        ).value
        self._profiles_file = self.declare_parameter(
            'profiles_file', ''
        ).value
        # Name of a module in revised_planning_client_py/programs/ with
        # build_program(); empty plans start_to_target with the target below.
        self._program = self.declare_parameter('program', '').value
        self._trajectory_name = self._trajectory_name or self._program
        self._linear = self.declare_parameter('linear', False).value
        self._request_timeout = self.declare_parameter(
            'request_timeout', 90.0
        ).value
        self._joint_names = declare_required(
            self, 'joint_names', Parameter.Type.STRING_ARRAY
        )
        self._target_position = self.declare_parameter(
            'target_position', [0.40, -0.20, 0.45]
        ).value
        self._target_orientation = self.declare_parameter(
            'target_orientation', [0.0, 1.0, 0.0, 0.0]
        ).value

        self._validate_parameters()
        # Empty profiles_file sends no profiles: the server uses its defaults.
        if self._profiles_file and not os.path.isabs(self._profiles_file):
            self._profiles_file = os.path.join(
                get_package_share_directory('revised_planning_client_py'),
                self._profiles_file,
            )
        self._profiles = (
            load_profiles(self._profiles_file)
            if self._profiles_file
            else None
        )

        trajectory_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._legacy_trajectory_publisher = None
        self._tesseract_trajectory_publisher = None
        self._trajectory_conversion_client = None
        if self._trajectory_output == 'legacy':
            self._legacy_trajectory_publisher = self.create_publisher(
                JointTrajectory,
                self._legacy_trajectory_topic,
                trajectory_qos,
            )
        else:
            self._tesseract_trajectory_publisher = self.create_publisher(
                Trajectory,
                self._tesseract_trajectory_topic,
                trajectory_qos,
            )
            self._trajectory_conversion_client = self.create_client(
                TrajectoryConversionRosToTesseract,
                self._trajectory_conversion_service,
            )
        self._action_client = ActionClient(
            self, GetMotionPlan, self._action_name
        )
        self._joint_state_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos_profile_sensor_data,
        )

        self._environment_client = None
        self._environment_future = None
        self._environment_verified = not self._environment_name
        if self._environment_name:
            self._environment_client = self.create_client(
                GetEnvironmentInformation,
                f'/{self._monitor_namespace}/get_tesseract_information',
            )
        self._latest_joint_state: Optional[JointState] = None
        self._goal_sent = False
        self._finished = False
        self._successful = False
        self._result_timer = None
        self._trajectory_conversion_timer = None
        self._trajectory_conversion_future = None
        self._deadline = self.get_clock().now() + Duration(
            seconds=self._request_timeout
        )
        self._send_timer = self.create_timer(0.2, self._try_send_goal)

        self.get_logger().info(
            f"Waiting for '{self._action_name}', "
            + (
                f"'{self._trajectory_conversion_service}' and "
                if self._trajectory_conversion_client is not None else ''
            )
            + 'a complete /joint_states message'
        )

    # ==================================================================
    # Validation
    # ==================================================================

    @property
    def successful(self) -> bool:
        return self._successful

    def _validate_parameters(self) -> None:
        if not self._joint_names:
            raise ValueError('joint_names must not be empty')
        if self._trajectory_output not in ('legacy', 'tesseract'):
            raise ValueError(
                "trajectory_output must be either 'legacy' or 'tesseract'"
            )
        if not self._legacy_trajectory_topic:
            raise ValueError('legacy_trajectory_topic must not be empty')
        if not self._tesseract_trajectory_topic:
            raise ValueError('tesseract_trajectory_topic must not be empty')
        if self._trajectory_output == 'tesseract':
            if not self._trajectory_conversion_service:
                raise ValueError(
                    'trajectory_conversion_service must not be empty'
                )
            if self._trajectory_conversion_timeout <= 0.0:
                raise ValueError(
                    'trajectory_conversion_timeout must be greater than zero'
                )
        if not self._monitor_namespace:
            raise ValueError('monitor_namespace must not be empty')
        if self._request_timeout <= 0.0:
            raise ValueError('request_timeout must be greater than zero')
        if len(self._target_position) != 3:
            raise ValueError('target_position must contain x, y, and z')
        if len(self._target_orientation) != 4:
            raise ValueError(
                'target_orientation must contain x, y, z, and w'
            )

    # ==================================================================
    # Start state (/joint_states)
    # ==================================================================

    def _joint_state_callback(self, message: JointState) -> None:
        self._latest_joint_state = message

    def _get_start_positions(self) -> Optional[List[float]]:
        joint_state = self._latest_joint_state
        if joint_state is None or len(joint_state.name) != len(
            joint_state.position
        ):
            return None

        current_positions = dict(zip(joint_state.name, joint_state.position))
        if any(name not in current_positions for name in self._joint_names):
            return None

        return [current_positions[name] for name in self._joint_names]

    # ==================================================================
    # Build the program and send the planning goal
    # ==================================================================

    def _build_program(
        self, start_positions: List[float]
    ) -> CompositeInstruction:
        """Run build_program() of the program module (default: start_to_target)."""
        manipulator_info = ManipulatorInfo()
        manipulator_info.manipulator = self._manipulator
        manipulator_info.working_frame = self._working_frame
        manipulator_info.tcp_frame = self._tcp_frame
        manipulator_info.manipulator_ik_solver = self._manipulator_ik_solver

        if not self._program:
            return start_to_target.build_program(
                self._joint_names,
                start_positions,
                manipulator_info,
                self._target_position,
                self._target_orientation,
                self._linear,
            )

        module = importlib.import_module(
            f'revised_planning_client_py.programs.{self._program}'
        )
        program = module.build_program(
            self._joint_names, start_positions, manipulator_info
        )
        if not isinstance(program, CompositeInstruction):
            raise ValueError(
                'build_program() must return a CompositeInstruction'
            )
        if self._profiles is not None:
            # A profile name nobody defines would silently plan with defaults.
            check_profile_names(program, self._profiles)
        return program

    def _environment_is_expected(self) -> bool:
        """True once the server reports the environment of the robot file.

        Stops the run when it is another one (e.g. the server loaded the dual FR3 cell but the
        client was started with robot:=ur5e). Asks again on the next tick while unanswered.
        """
        if self._environment_verified:
            return True
        if self._environment_future is None:
            if self._environment_client.service_is_ready():
                self._environment_future = self._environment_client.call_async(
                    GetEnvironmentInformation.Request(flags=0)
                )
            return False
        if not self._environment_future.done():
            return False
        result = self._environment_future.result()
        self._environment_future = None
        if result is None or not result.success:
            return False
        if result.id != self._environment_name:
            self._finish(
                False,
                f"The planning server runs the environment '{result.id}' but the robot file "
                f"expects '{self._environment_name}'. Start the client with the matching "
                'robot:= argument, or set environment_name to an empty string to skip this check.',
            )
            return False
        self._environment_verified = True
        return True

    def _try_send_goal(self) -> None:
        if self._goal_sent or self._finished:
            return

        if self.get_clock().now() > self._deadline:
            self._finish(
                False, 'Timed out waiting for the planning server or joint state'
            )
            return

        # First, so a wrong robot is reported at once, not as a joint state timeout.
        if not self._environment_is_expected():
            return

        start_positions = self._get_start_positions()
        if start_positions is None or not self._action_client.server_is_ready():
            return
        # Planning can finish before a fresh process has discovered this service.
        if (
            self._trajectory_conversion_client is not None
            and not self._trajectory_conversion_client.service_is_ready()
        ):
            return

        try:
            self._goal_sent = True
            self._send_timer.cancel()

            program = self._build_program(start_positions)

            goal = GetMotionPlan.Goal()
            goal.request.task_name = self._task_name
            goal.request.executor_name = self._executor_name
            goal.request.program = program
            if self._profiles is not None:
                goal.request.profiles = self._profiles
            goal.request.dotgraph = self._explain
            goal.request.debug = False
            goal.request.save_io = False

            self._result_deadline = self.get_clock().now() + Duration(
                seconds=self._request_timeout
            )
            self._result_timer = self.create_timer(
                0.5, self._check_result_timeout
            )

            profile_names = ', '.join(sorted(profile_names_used(program)))
            self.get_logger().info(
                f"Sending structured request for program "
                f"'{self._program or 'start_to_target'}' on "
                f"'{self._manipulator}' to task '{self._task_name}' with "
                f"profile '{profile_names or 'DEFAULT'}' from "
                f"'{os.path.basename(self._profiles_file) or 'server defaults'}'"
            )
            send_future = self._action_client.send_goal_async(
                goal, feedback_callback=self._feedback_callback
            )
            send_future.add_done_callback(self._goal_response_callback)
        except Exception as error:  # noqa: BLE001
            self._finish(False, str(error))

    # ==================================================================
    # Planning result
    # ==================================================================

    def _goal_response_callback(self, future) -> None:
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self._finish(False, 'The planning server rejected the goal')
                return

            self.get_logger().info('Planning goal accepted')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self._result_callback)
        except Exception as error:  # noqa: BLE001
            self._finish(False, f'Failed to send planning goal: {error}')

    def _feedback_callback(self, feedback_message) -> None:
        self.get_logger().info(
            f'Planning stage: {feedback_message.feedback.current_stage}'
        )

    def _check_result_timeout(self) -> None:
        if not self._finished and self.get_clock().now() > self._result_deadline:
            self._finish(False, 'Timed out waiting for the planning result')

    def _result_callback(self, future) -> None:
        try:
            wrapped_result = future.result()
            if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
                self._finish(
                    False,
                    'The structured GetMotionPlan action did not finish with '
                    'SUCCEEDED',
                )
                return

            response = wrapped_result.result.response
            tasks = (
                task_report.parse_task_graph(response.dotgraph)
                if self._explain else []
            )
            times = task_report.format_times(tasks)
            if times:
                self.get_logger().info(f'Task times: {times}')
            if not response.successful:
                reason = task_report.failure_reason(tasks)
                self._finish(
                    False,
                    f'Planning failed: '
                    + (f'{reason}; server status: ' if reason else '')
                    + f'{response.status_string}',
                )
                return

            self._process_response(response)
        except Exception as error:  # noqa: BLE001
            self._finish(
                False, f'Failed to process planning result: {error}'
            )

    # ==================================================================
    # Publishing the trajectory (Workbench / legacy)
    # ==================================================================

    def _process_response(self, response) -> None:
        trajectory = response.trajectory
        if not trajectory.joint_names or not trajectory.points:
            raise RuntimeError('planning result contains an empty trajectory')

        final_state = trajectory.points[-1]
        if len(final_state.positions) != len(trajectory.joint_names):
            raise RuntimeError(
                'final trajectory point does not match joint_names'
            )

        duration = (
            Duration.from_msg(final_state.time_from_start).nanoseconds / 1e9
        )
        logger = self.get_logger()
        if logger.is_enabled_for(LoggingSeverity.INFO):
            final_positions = ', '.join(
                f'{name}={position:.6f}'
                for name, position in zip(
                    trajectory.joint_names, final_state.positions
                )
            )
            logger.info(
                f'Planning succeeded: {len(trajectory.points)} '
                f'trajectory states, duration {duration:.3f} seconds; '
                f'final positions: {final_positions}'
            )

        if self._result_timer is not None:
            self._result_timer.cancel()

        if self._trajectory_output == 'legacy':
            self._publish_legacy_trajectory(response)
        else:
            self._publish_tesseract_trajectory(response)

    def _publish_legacy_trajectory(self, response) -> None:
        trajectory = response.trajectory
        if self._legacy_trajectory_publisher.get_subscription_count() == 0:
            raise RuntimeError(
                f'No trajectory_msgs/JointTrajectory subscriber on '
                f'{self._legacy_trajectory_topic}'
            )

        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.header.frame_id = self._working_frame
        self._legacy_trajectory_publisher.publish(trajectory)
        if not self._legacy_trajectory_publisher.wait_for_all_acked(
            Duration(seconds=0.5)
        ):
            raise RuntimeError('Timed out publishing the planned trajectory')

        self._finish(True, 'Published the planned JointTrajectory')

    def _publish_tesseract_trajectory(self, response) -> None:
        if not self._trajectory_conversion_client.service_is_ready():
            raise RuntimeError(
                f'Trajectory conversion service '
                f"'{self._trajectory_conversion_service}' is not available"
            )

        trajectory = response.trajectory
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.header.frame_id = self._working_frame

        request = TrajectoryConversionRosToTesseract.Request()
        request.trajectory = trajectory
        request.initial_state = list(response.initial_state)
        request.monitor_namespace = self._monitor_namespace
        timestamp = datetime.fromtimestamp(
            trajectory.header.stamp.sec, tz=ZoneInfo('Europe/Berlin')
        )
        label = (
            f'{self._trajectory_name} - {self._task_name}'
            if self._trajectory_name else self._task_name
        )
        request.description = (
            f'{label} ({timestamp:%Y-%m-%d %H:%M:%S} {timestamp:%Z})'
        )

        self._trajectory_conversion_deadline = (
            self.get_clock().now()
            + Duration(seconds=self._trajectory_conversion_timeout)
        )
        self._trajectory_conversion_timer = self.create_timer(
            0.1, self._check_trajectory_conversion_timeout
        )
        self._trajectory_conversion_future = (
            self._trajectory_conversion_client.call_async(request)
        )
        self._trajectory_conversion_future.add_done_callback(
            self._trajectory_conversion_response_callback
        )
        self.get_logger().info(
            f"Converting trajectory with "
            f"'{self._trajectory_conversion_service}'"
        )

    def _check_trajectory_conversion_timeout(self) -> None:
        if (
            not self._finished
            and self.get_clock().now()
            > self._trajectory_conversion_deadline
        ):
            if self._trajectory_conversion_future is not None:
                self._trajectory_conversion_future.cancel()
            self._finish(False, 'Timed out converting the trajectory')

    def _trajectory_conversion_response_callback(self, future) -> None:
        if self._finished:
            return

        try:
            if self._trajectory_conversion_timer is not None:
                self._trajectory_conversion_timer.cancel()
            response = future.result()
            if not response.successful:
                self._finish(
                    False,
                    f'Trajectory conversion failed: '
                    f'{response.status_message}',
                )
                return

            for joint_trajectory in response.trajectory.joint_trajectories:
                joint_trajectory.description = self._task_name

            publisher = self._tesseract_trajectory_publisher
            if publisher.get_subscription_count() == 0:
                raise RuntimeError(
                    f'No tesseract_msgs/Trajectory subscriber on '
                    f'{self._tesseract_trajectory_topic}'
                )

            publisher.publish(response.trajectory)
            if not publisher.wait_for_all_acked(
                Duration(seconds=0.5)
            ):
                raise RuntimeError(
                    'Timed out publishing the converted trajectory'
                )
            self._finish(
                True, 'Published the native Tesseract Workbench trajectory'
            )
        except Exception as error:  # noqa: BLE001
            self._finish(
                False, f'Failed to publish converted trajectory: {error}'
            )

    # ==================================================================
    # Finish
    # ==================================================================

    def _finish(self, successful: bool, message: str) -> None:
        if self._finished:
            return

        self._finished = True
        self._successful = successful
        self._send_timer.cancel()
        if self._result_timer is not None:
            self._result_timer.cancel()
        if self._trajectory_conversion_timer is not None:
            self._trajectory_conversion_timer.cancel()

        if successful:
            self.get_logger().info(message)
        else:
            self.get_logger().error(message)
        rclpy.shutdown()


# ======================================================================
# Entry point
# ======================================================================


def main(args=None) -> int:
    rclpy.init(args=args)
    client = None
    try:
        client = RevisedPlanningClient()
        rclpy.spin(client)
        return 0 if client.successful else 1
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('revised_planning_client').error(str(error))
        return 1
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
