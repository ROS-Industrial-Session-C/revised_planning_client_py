"""Planning client whose target is a joint position (JointWaypoint), not a pose.

    ros2 run revised_planning_client_py joint_target_client --ros-args --params-file <yaml> \\
      -p "target_joints:=[-2.0394, -0.9468, 2.0772, 0.3254, 0.7927, 0.3182, 0.0227]"

Same node and parameters as revised_planning_client (same yaml section: manipulator, joint_names,
profiles, ...); program, target_position and target_orientation are not used. target_joints has
one value per joint_names entry, in that order. The program: from the current joints
(StateWaypoint) one FREESPACE move to the JointWaypoint (profile DEFAULT, no IK). Plans once, then
exits; the trajectory is published as usual (Workbench, trajectory_executor).
"""

from typing import List

import rclpy
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import JointWaypoint
from tesseract_planning_instruction_msgs.msg import ManipulatorInfo
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

from revised_planning_client_py.profiles import check_profile_names
from revised_planning_client_py.revised_planning_client import RevisedPlanningClient


class JointTargetClient(RevisedPlanningClient):

    def __init__(self) -> None:
        super().__init__()
        self._target_joints = [
            float(v) for v in self.declare_parameter('target_joints', [0.0]).value
        ]
        if len(self._target_joints) != len(self._joint_names):
            raise ValueError(
                f'target_joints has {len(self._target_joints)} values, joint_names has '
                f'{len(self._joint_names)}: {self._joint_names}'
            )
        self.get_logger().info(
            'Target joints: ' + ', '.join(
                f'{name}={value:.4f}'
                for name, value in zip(self._joint_names, self._target_joints)
            )
        )

    def _build_program(self, start_positions: List[float]) -> CompositeInstruction:
        manipulator_info = ManipulatorInfo()
        manipulator_info.manipulator = self._manipulator
        manipulator_info.working_frame = self._working_frame
        manipulator_info.tcp_frame = self._tcp_frame
        manipulator_info.manipulator_ik_solver = self._manipulator_ik_solver

        program = CompositeInstruction()
        program.profile = 'DEFAULT'
        program.manipulator_info = manipulator_info

        # --- Start: the arm's current joints, read from /joint_states ---
        start_waypoint = StateWaypoint()
        start_waypoint.joint_names = list(self._joint_names)
        start_waypoint.position = list(start_positions)
        start_move = MoveInstruction()
        start_move.move_type = MoveInstruction.FREESPACE
        start_move.manipulator_info = manipulator_info
        start_move.profile = 'DEFAULT'
        start_move.waypoint.state.append(start_waypoint)
        program.instructions.append(start_move)

        # --- Move 1: the target joints ---
        target_waypoint = JointWaypoint()
        target_waypoint.joint_names = list(self._joint_names)
        target_waypoint.position = self._target_joints
        target_move = MoveInstruction()
        target_move.move_type = MoveInstruction.FREESPACE
        target_move.manipulator_info = manipulator_info
        target_move.profile = 'DEFAULT'
        target_move.waypoint.joint.append(target_waypoint)
        program.instructions.append(target_move)

        if self._profiles is not None:
            check_profile_names(program, self._profiles)
        return program


def main(args=None) -> int:
    rclpy.init(args=args)
    client = None
    try:
        client = JointTargetClient()
        rclpy.spin(client)
        return 0 if client.successful else 1
    except KeyboardInterrupt:
        return 1
    except Exception as error:  # noqa: BLE001
        rclpy.logging.get_logger('joint_target_client').error(str(error))
        return 1
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
