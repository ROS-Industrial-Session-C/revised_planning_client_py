#!/usr/bin/env python3
"""Pick and place with the revised planning server.

Same sequence as tesseract_planning/examples/src/pick_and_place_example.cpp:

  1. add the box to the environment and allow the gripper to touch it
  2. plan the pick
  3. attach the box to the tool (MOVE_LINK) and allow its collisions with the gripper
  4. plan the place, starting from the pick's final state
  5. detach the box back under its original parent, at the place position

Each plan is one GetMotionPlan goal; the scene changes go through the
monitor's ModifyEnvironment service and stay in the live environment.
"""

from datetime import datetime
import os
from typing import List, Optional
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tesseract_msgs.msg import AllowedCollisionEntry
from tesseract_msgs.msg import CollisionGeometry
from tesseract_msgs.msg import EnvironmentCommand
from tesseract_msgs.msg import Geometry
from tesseract_msgs.msg import Joint
from tesseract_msgs.msg import Trajectory
from tesseract_msgs.msg import VisualGeometry
from tesseract_msgs.srv import GetEnvironmentInformation
from tesseract_msgs.srv import ModifyEnvironment
from tesseract_planning_instruction_msgs.action import GetMotionPlan
from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import ManipulatorInfo
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint
from tesseract_planning_instruction_msgs.srv import (
    TrajectoryConversionRosToTesseract,
)

from revised_planning_client_py import task_report
from revised_planning_client_py.profiles import check_profile_names
from revised_planning_client_py.profiles import load_profiles


# Mirrors tesseract::environment::ModifyAllowedCollisionsType (the .msg has no constant).
ACM_ADD = 0
ACM_REMOVE = 1


class PickAndPlace(Node):

    def __init__(self) -> None:
        super().__init__('pick_and_place')

        # Server and planning
        self._monitor_namespace = self._param(
            'monitor_namespace', 'revised_planning_server')
        action_name = self._param(
            'action_name', 'tesseract_get_structured_motion_plan')
        self._task_name = self._param('task_name', 'TrajOptPipeline')
        self._executor_name = self._param('executor_name', 'TaskflowExecutor')
        self._profile = self._param('profile', 'DEFAULT')
        self._explain_with_dotgraph = self._param('explain_with_dotgraph', True)
        self._request_timeout = self._param('request_timeout', 90.0)
        self._service_timeout = self._param('service_timeout', 10.0)

        # Robot
        self._manipulator = self._param('manipulator', 'ur_arm')
        self._base_link_frame = self._param('base_link_frame', 'base_link')
        self._tcp_frame = self._param('tcp_frame', 'egp64_tcp')
        self._ik_solver = self._param('manipulator_ik_solver', 'URInvKin')
        self._joint_names = list(self._param('joint_names', [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
        ]))

        # Task
        self._box_name = self._param('box_name', 'box')
        self._box_size = float(self._param('box_size', 0.08))
        self._box_position = list(
            self._param('box_position', [-0.2, 0.7, 0.04]))
        self._place_position = list(
            self._param('place_position', [-0.2, 0.55, 0.045]))
        self._grasp_clearance = float(self._param('grasp_clearance', 0.12))
        self._approach_height = float(self._param('approach_height', 0.15))
        self._allowed_links = [
            link for link in self._param('allowed_links', ['']) if link]
        self._remove_box_on_exit = self._param('remove_box_on_exit', False)

        # Trajectory output
        self._publish_trajectories = self._param('publish_trajectories', True)
        conversion_service = self._param(
            'trajectory_conversion_service',
            '/trajectory_conversion/ros_to_tesseract')
        trajectory_topic = self._param(
            'tesseract_trajectory_topic',
            '/tesseract_joint_trajectory_workbench')

        # Execution on the mock controller, through the trajectory_executor node
        self._execute_trajectories = self._param('execute_trajectories', False)
        executor_service = self._param(
            'trajectory_executor_service', '/trajectory_executor/execute')
        self._execution_timeout = self._param('execution_timeout', 60.0)
        self._execution_tolerance = self._param('execution_tolerance', 0.01)
        if self._execute_trajectories and not self._publish_trajectories:
            raise RuntimeError(
                'execute_trajectories needs publish_trajectories: the executor '
                'runs the trajectory published for the Workbench')

        profiles_file = self._param('profiles_file', '')
        if profiles_file and not os.path.isabs(profiles_file):
            profiles_file = os.path.join(
                get_package_share_directory('revised_planning_client_py'),
                profiles_file)
        self._profiles = load_profiles(profiles_file) if profiles_file else None

        self._joint_state: Optional[JointState] = None
        self.create_subscription(
            JointState, 'joint_states', self._on_joint_state, 10)

        prefix = f'/{self._monitor_namespace}'
        self._plan_client = ActionClient(self, GetMotionPlan, action_name)
        self._information_client = self.create_client(
            GetEnvironmentInformation, f'{prefix}/get_tesseract_information')
        self._modify_client = self.create_client(
            ModifyEnvironment, f'{prefix}/modify_tesseract')
        self._conversion_client = self.create_client(
            TrajectoryConversionRosToTesseract, conversion_service)
        self._executor_client = self.create_client(Trigger, executor_service)
        self._trajectory_publisher = self.create_publisher(
            Trajectory, trajectory_topic,
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Tool point above the box top (pick) / above where the box rests (place).
        lift = self._box_size / 2.0 + self._grasp_clearance
        self._grasp_position = self._box_position[:2] + [
            self._box_position[2] + lift]
        self._place_tool_position = self._place_position[:2] + [
            self._place_position[2] + lift]

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _on_joint_state(self, message: JointState) -> None:
        self._joint_state = message

    def _wait_for(self, future, timeout: float, what: str):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise RuntimeError(f'Timed out waiting for {what}')
        return future.result()

    def _call_service(self, client, request):
        if not client.wait_for_service(timeout_sec=self._service_timeout):
            raise RuntimeError(f"Service '{client.srv_name}' is not available")
        return self._wait_for(
            client.call_async(request), self._service_timeout,
            f"service '{client.srv_name}'")

    def _current_joints(self) -> List[float]:
        deadline = self.get_clock().now() + Duration(
            seconds=self._service_timeout)
        while self.get_clock().now() < deadline:
            state = self._joint_state
            if state is not None:
                positions = dict(zip(state.name, state.position))
                if all(name in positions for name in self._joint_names):
                    return [positions[name] for name in self._joint_names]
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError('No joint state for the arm joints')

    def _manipulator_info(self) -> ManipulatorInfo:
        info = ManipulatorInfo()
        info.manipulator = self._manipulator
        info.working_frame = self._base_link_frame
        info.tcp_frame = self._tcp_frame
        info.manipulator_ik_solver = self._ik_solver
        return info

    # ------------------------------------------------------------------
    # Server interaction
    # ------------------------------------------------------------------

    def _get_env_info(self):
        information = self._call_service(
            self._information_client,
            GetEnvironmentInformation.Request(
                flags=GetEnvironmentInformation.Request.LINK_NAMES))
        if not information.success:
            raise RuntimeError('Could not read the environment information')
        return information

    def _apply_env_commands(self, commands, description: str) -> None:
        information = self._get_env_info()
        request = ModifyEnvironment.Request()
        request.id = information.id
        request.append = True
        request.commands = commands
        if not self._call_service(self._modify_client, request).success:
            raise RuntimeError(f'Environment rejected: {description}')
        self.get_logger().info(f'Environment: {description}')

    def _request_plan(self, program: CompositeInstruction, label: str):
        if self._profiles is not None:
            check_profile_names(program, self._profiles)
        if not self._plan_client.wait_for_server(
                timeout_sec=self._service_timeout):
            raise RuntimeError('Planning action server is not available')

        goal = GetMotionPlan.Goal()
        goal.request.task_name = self._task_name
        goal.request.executor_name = self._executor_name
        goal.request.program = program
        if self._profiles is not None:
            goal.request.profiles = self._profiles
        goal.request.dotgraph = self._explain_with_dotgraph

        self.get_logger().info(f'Planning {label}')
        handle = self._wait_for(
            self._plan_client.send_goal_async(goal),
            self._service_timeout, 'goal acceptance')
        if not handle.accepted:
            raise RuntimeError(f'{label}: goal rejected')
        result = self._wait_for(
            handle.get_result_async(), self._request_timeout,
            f'{label} result')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{label}: action did not succeed')

        response = result.result.response
        tasks = (task_report.parse_task_graph(response.dotgraph)
                 if self._explain_with_dotgraph else [])
        times = task_report.format_times(tasks)
        if times:
            self.get_logger().info(f'{label}: task times: {times}')
        if not response.successful:
            reason = task_report.failure_reason(tasks)
            raise RuntimeError(
                f'{label} failed: {reason + "; " if reason else ""}'
                f'{response.status_string}')
        if not response.trajectory.points:
            raise RuntimeError(f'{label}: empty trajectory')
        self.get_logger().info(
            f'{label}: {len(response.trajectory.points)} points')
        return response

    def _publish_trajectory(self, response, label: str) -> None:
        if not self._publish_trajectories:
            return
        trajectory = response.trajectory
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.header.frame_id = self._base_link_frame

        request = TrajectoryConversionRosToTesseract.Request()
        request.trajectory = trajectory
        request.initial_state = list(response.initial_state)
        request.monitor_namespace = self._monitor_namespace
        # Workbench list entry: name, pipeline, date and time
        request.description = (
            f'pick-and-place {label} - {self._task_name} '
            f'({datetime.now():%Y-%m-%d %H:%M:%S})')
        converted = self._call_service(self._conversion_client, request)
        if not converted.successful:
            raise RuntimeError(
                f'{label}: trajectory conversion failed: '
                f'{converted.status_message}')
        for joint_trajectory in converted.trajectory.joint_trajectories:
            joint_trajectory.description = label
        if self._trajectory_publisher.get_subscription_count() == 0:
            self.get_logger().warn(
                f'{label}: no subscriber on the Workbench trajectory topic')
        self._trajectory_publisher.publish(converted.trajectory)
        if not self._trajectory_publisher.wait_for_all_acked(
                Duration(seconds=2.0)):
            self.get_logger().warn(f'{label}: trajectory publish not acknowledged')

    def _execute_trajectory(self, response, label: str) -> None:
        # The executor runs the trajectory last published for the Workbench. Its service
        # answers as soon as the goal is sent, so wait here until the arm reaches the end.
        reply = self._call_service(self._executor_client, Trigger.Request())
        if not reply.success:
            raise RuntimeError(f'{label}: execution refused: {reply.message}')
        self.get_logger().info(f'{label}: executing on the controller')

        target = self._final_state(response)
        deadline = self.get_clock().now() + Duration(seconds=self._execution_timeout)
        while self.get_clock().now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            positions = dict(zip(self._joint_state.name, self._joint_state.position))
            error = max(abs(positions[name] - goal)
                        for name, goal in zip(self._joint_names, target))
            if error < self._execution_tolerance:
                self.get_logger().info(f'{label}: executed')
                return
        raise RuntimeError(f'{label}: arm did not reach the end of the trajectory')

    def _next_stage(self, description: str) -> None:
        # Temporary: stop before each stage; Enter continues, c cancels.
        answer = input(f'\n[next] {description} - Enter to continue, c to cancel: ')
        if answer.strip().lower() == 'c':
            self.get_logger().warn('Cancelled')
            raise KeyboardInterrupt

    def _final_state(self, response) -> List[float]:
        trajectory = response.trajectory
        positions = dict(zip(trajectory.joint_names,
                             trajectory.points[-1].positions))
        return [positions[name] for name in self._joint_names]

    # ------------------------------------------------------------------
    # The task
    # ------------------------------------------------------------------

    def run(self) -> None:
        info = self._manipulator_info()
        start = self._current_joints()

        self._next_stage('remove the box if it exists')
        # Remove a box left over from an earlier run (possibly attached)
        if self._box_name in self._get_env_info().link_names:
            remove = EnvironmentCommand()
            remove.command = EnvironmentCommand.REMOVE_LINK
            remove.remove_link = self._box_name
            self._apply_env_commands([remove], f"removed leftover '{self._box_name}'")

        self._next_stage('add the box')
        # Add the box
        geometry = Geometry()
        geometry.type = Geometry.BOX
        geometry.uuid = str(uuid.uuid4())  # the server parses it, empty aborts it
        geometry.box_dimensions = [self._box_size] * 3

        visual = VisualGeometry()
        visual.name = f'{self._box_name}_visual'
        visual.origin.orientation.w = 1.0
        visual.geometry = geometry
        visual.material.name = f'{self._box_name}_material'
        visual.material.color.r = 1.0
        visual.material.color.a = 1.0

        collision = CollisionGeometry()
        collision.name = f'{self._box_name}_collision'
        collision.origin.orientation.w = 1.0
        collision.geometry = geometry

        add = EnvironmentCommand()
        add.command = EnvironmentCommand.ADD_LINK
        add.add_link.name = self._box_name
        add.add_link.inertial.origin.orientation.w = 1.0
        add.add_link.inertial.empty = True
        add.add_link.visual.append(visual)
        add.add_link.collision.append(collision)
        add.add_joint.name = f'joint_{self._box_name}'
        add.add_joint.type = Joint.FIXED
        add.add_joint.axis = [0.0, 0.0, 1.0]
        add.add_joint.parent_link_name = self._base_link_frame
        add.add_joint.child_link_name = self._box_name
        add.add_joint.limits.empty = True
        add.add_joint.dynamics.empty = True
        add.add_joint.safety.empty = True
        add.add_joint.calibration.empty = True
        add.add_joint.mimic.empty = True
        add.add_joint.parent_to_joint_origin_transform.position.x = float(self._box_position[0])
        add.add_joint.parent_to_joint_origin_transform.position.y = float(self._box_position[1])
        add.add_joint.parent_to_joint_origin_transform.position.z = float(self._box_position[2])
        add.add_joint.parent_to_joint_origin_transform.orientation.w = 1.0
        add.add_replace_allowed = False
        self._apply_env_commands([add], f"added '{self._box_name}'")

        self._next_stage('allow the gripper-box collisions')
        # Allow the gripper to touch the box: the fingers close around it, so the pick
        # pose and the carried box both touch it
        if self._allowed_links:
            allow = EnvironmentCommand()
            allow.command = EnvironmentCommand.MODIFY_ALLOWED_COLLISIONS
            allow.modify_allowed_collisions_type = ACM_ADD
            for other in self._allowed_links:
                entry = AllowedCollisionEntry()
                entry.link_1 = self._box_name
                entry.link_2 = other
                entry.reason = 'gripper'
                allow.modify_allowed_collisions.append(entry)
            self._apply_env_commands([allow], 'allowed gripper-box collisions')

        # Pick program: start at the current joints
        pick_program = CompositeInstruction()
        pick_program.profile = self._profile
        pick_program.manipulator_info = info

        pick_start = StateWaypoint()
        pick_start.joint_names = list(self._joint_names)
        pick_start.position = [float(value) for value in start]
        pick_start_move = MoveInstruction()
        pick_start_move.move_type = MoveInstruction.FREESPACE
        pick_start_move.manipulator_info = info
        pick_start_move.profile = self._profile
        pick_start_move.waypoint.state.append(pick_start)

        # Pick program: freespace to the approach pose above the grasp, tool z pointing down
        pick_approach = CartesianWaypoint()
        pick_approach.transform.position.x = float(self._grasp_position[0])
        pick_approach.transform.position.y = float(self._grasp_position[1])
        pick_approach.transform.position.z = float(self._grasp_position[2] + self._approach_height)
        pick_approach.transform.orientation.y = 1.0
        pick_approach.transform.orientation.w = 0.0
        pick_approach_move = MoveInstruction()
        pick_approach_move.move_type = MoveInstruction.FREESPACE
        pick_approach_move.manipulator_info = info
        pick_approach_move.profile = self._profile
        pick_approach_move.waypoint.cartesian.append(pick_approach)

        # Pick program: linear down to the grasp pose
        pick_grasp = CartesianWaypoint()
        pick_grasp.transform.position.x = float(self._grasp_position[0])
        pick_grasp.transform.position.y = float(self._grasp_position[1])
        pick_grasp.transform.position.z = float(self._grasp_position[2])
        pick_grasp.transform.orientation.y = 1.0
        pick_grasp.transform.orientation.w = 0.0
        pick_grasp_move = MoveInstruction()
        pick_grasp_move.move_type = MoveInstruction.LINEAR
        pick_grasp_move.manipulator_info = info
        pick_grasp_move.profile = self._profile
        pick_grasp_move.waypoint.cartesian.append(pick_grasp)

        pick_program.instructions = [pick_start_move, pick_approach_move, pick_grasp_move]

        self._next_stage('plan and publish the pick')
        # Plan the pick
        pick = self._request_plan(pick_program, 'pick')
        self._publish_trajectory(pick, 'pick')

        if self._execute_trajectories:
            self._next_stage('execute the pick on the executor\'s controller')
            self._execute_trajectory(pick, 'pick')

        self._next_stage('attach the box to the tool')
        # Attach the box to the tool: it hangs below the tool point, along the tool z axis
        attach = EnvironmentCommand()
        attach.command = EnvironmentCommand.MOVE_LINK
        attach.move_link_joint.name = f'joint_{self._box_name}_attached'
        attach.move_link_joint.type = Joint.FIXED
        attach.move_link_joint.axis = [0.0, 0.0, 1.0]
        attach.move_link_joint.parent_link_name = self._tcp_frame
        attach.move_link_joint.child_link_name = self._box_name
        attach.move_link_joint.limits.empty = True
        attach.move_link_joint.dynamics.empty = True
        attach.move_link_joint.safety.empty = True
        attach.move_link_joint.calibration.empty = True
        attach.move_link_joint.mimic.empty = True
        attach.move_link_joint.parent_to_joint_origin_transform.position.z = (
            self._box_size / 2.0 + self._grasp_clearance)
        attach.move_link_joint.parent_to_joint_origin_transform.orientation.w = 1.0
        self._apply_env_commands([attach], f"attached '{self._box_name}' to '{self._tcp_frame}'")

        # Place program: start at the pick's final state
        place_program = CompositeInstruction()
        place_program.profile = self._profile
        place_program.manipulator_info = info

        place_start = StateWaypoint()
        place_start.joint_names = list(self._joint_names)
        place_start.position = [float(value) for value in self._final_state(pick)]
        place_start_move = MoveInstruction()
        place_start_move.move_type = MoveInstruction.FREESPACE
        place_start_move.manipulator_info = info
        place_start_move.profile = self._profile
        place_start_move.waypoint.state.append(place_start)

        # Place program: linear retreat up to the approach pose above the grasp
        place_retreat = CartesianWaypoint()
        place_retreat.transform.position.x = float(self._grasp_position[0])
        place_retreat.transform.position.y = float(self._grasp_position[1])
        place_retreat.transform.position.z = float(self._grasp_position[2] + self._approach_height)
        place_retreat.transform.orientation.y = 1.0
        place_retreat.transform.orientation.w = 0.0
        place_retreat_move = MoveInstruction()
        place_retreat_move.move_type = MoveInstruction.LINEAR
        place_retreat_move.manipulator_info = info
        place_retreat_move.profile = self._profile
        place_retreat_move.waypoint.cartesian.append(place_retreat)

        # Place program: freespace to the approach pose above the place pose
        place_approach = CartesianWaypoint()
        place_approach.transform.position.x = float(self._place_tool_position[0])
        place_approach.transform.position.y = float(self._place_tool_position[1])
        place_approach.transform.position.z = float(
            self._place_tool_position[2] + self._approach_height)
        place_approach.transform.orientation.y = 1.0
        place_approach.transform.orientation.w = 0.0
        place_approach_move = MoveInstruction()
        place_approach_move.move_type = MoveInstruction.FREESPACE
        place_approach_move.manipulator_info = info
        place_approach_move.profile = self._profile
        place_approach_move.waypoint.cartesian.append(place_approach)

        # Place program: linear down to the place pose
        place_target = CartesianWaypoint()
        place_target.transform.position.x = float(self._place_tool_position[0])
        place_target.transform.position.y = float(self._place_tool_position[1])
        place_target.transform.position.z = float(self._place_tool_position[2])
        place_target.transform.orientation.y = 1.0
        place_target.transform.orientation.w = 0.0
        place_target_move = MoveInstruction()
        place_target_move.move_type = MoveInstruction.LINEAR
        place_target_move.manipulator_info = info
        place_target_move.profile = self._profile
        place_target_move.waypoint.cartesian.append(place_target)

        place_program.instructions = [
            place_start_move, place_retreat_move, place_approach_move, place_target_move]

        self._next_stage('plan and publish the place')
        # Plan the place
        place = self._request_plan(place_program, 'place')
        self._publish_trajectory(place, 'place')

        if self._execute_trajectories:
            self._next_stage('execute the place on the executor\'s controller')
            self._execute_trajectory(place, 'place')

        self._next_stage('detach the box and drop the gripper-box collisions')
        # Detach the box: back under the original parent, where the place left it
        detach = EnvironmentCommand()
        detach.command = EnvironmentCommand.MOVE_LINK
        detach.move_link_joint.name = f'joint_{self._box_name}'
        detach.move_link_joint.type = Joint.FIXED
        detach.move_link_joint.axis = [0.0, 0.0, 1.0]
        detach.move_link_joint.parent_link_name = self._base_link_frame
        detach.move_link_joint.child_link_name = self._box_name
        detach.move_link_joint.limits.empty = True
        detach.move_link_joint.dynamics.empty = True
        detach.move_link_joint.safety.empty = True
        detach.move_link_joint.calibration.empty = True
        detach.move_link_joint.mimic.empty = True
        detach.move_link_joint.parent_to_joint_origin_transform.position.x = float(self._place_position[0])
        detach.move_link_joint.parent_to_joint_origin_transform.position.y = float(self._place_position[1])
        detach.move_link_joint.parent_to_joint_origin_transform.position.z = float(self._place_position[2])
        detach.move_link_joint.parent_to_joint_origin_transform.orientation.w = 1.0
        commands = [detach]

        # Drop the allowed gripper-box collisions
        if self._allowed_links:
            disallow = EnvironmentCommand()
            disallow.command = EnvironmentCommand.MODIFY_ALLOWED_COLLISIONS
            disallow.modify_allowed_collisions_type = ACM_REMOVE
            for other in self._allowed_links:
                entry = AllowedCollisionEntry()
                entry.link_1 = self._box_name
                entry.link_2 = other
                entry.reason = 'gripper'
                disallow.modify_allowed_collisions.append(entry)
            commands.append(disallow)
        self._apply_env_commands(
            commands, f"detached '{self._box_name}' from '{self._tcp_frame}' "
            f"to '{self._base_link_frame}'")

    def clean_up(self) -> None:
        if not self._remove_box_on_exit:
            return
        # Remove the box
        remove = EnvironmentCommand()
        remove.command = EnvironmentCommand.REMOVE_LINK
        remove.remove_link = self._box_name
        try:
            self._apply_env_commands([remove], f"removed '{self._box_name}'")
        except RuntimeError as error:
            self.get_logger().warn(str(error))


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = PickAndPlace()
        node.run()
        node.get_logger().info('Pick and place planned')
        return 0
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('pick_and_place').error(str(error))
        return 1
    finally:
        if node is not None:
            node.clean_up()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
