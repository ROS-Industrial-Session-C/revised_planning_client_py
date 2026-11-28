"""Entry point ``planning_ui``: ROS in a background thread, the Qt window in the main thread."""

import signal
import sys
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def main(args=None) -> int:
    rclpy.init(args=args)
    from python_qt_binding.QtWidgets import QApplication

    from revised_planning_client_py.planning_ui.qt.main_window import Bridge, MainWindow
    from revised_planning_client_py.planning_ui.session import Session

    app = QApplication(sys.argv[:1])
    node = Node('planning_ui')
    parameters = {
        'kinematics_namespace': node.declare_parameter('kinematics_namespace', '/planning_kinematics').value,
        'action_name': node.declare_parameter('action_name', 'tesseract_get_structured_motion_plan').value,
        'conversion_service': node.declare_parameter(
            'conversion_service', '/trajectory_conversion/ros_to_tesseract').value,
        'workbench_topic': node.declare_parameter(
            'workbench_topic', '/tesseract_joint_trajectory_workbench').value,
        'monitor_namespace': node.declare_parameter('monitor_namespace', 'revised_planning_server').value,
    }
    program = node.declare_parameter('program', '').value

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    bridge = Bridge()
    window = MainWindow(bridge)
    session = Session(node, bridge.post, window.refresh, executor.create_task, **parameters)
    window.attach(session)
    if program:
        def load_when_ready():
            if session.group is not None and session.current_positions() is not None:
                session.load(program)
            else:
                bridge_timer.start()
        from python_qt_binding.QtCore import QTimer
        bridge_timer = QTimer()
        bridge_timer.setSingleShot(True)
        bridge_timer.setInterval(500)
        bridge_timer.timeout.connect(load_when_ready)
        bridge_timer.start()

    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    signal.signal(signal.SIGINT, lambda *_: app.quit())
    window.show()
    code = app.exec_()
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
