"""The STOP window (the user's choice, software/ros/plan.md step 4.5: the stops while ROS drives the real arm): an
always-on-top window with one big STOP button - Esc and Space press it while the window is in front, as on the
dashboard. STOP switches the arm's ros2_control hardware off (the controller manager's set_hardware_component_state,
to inactive): the real arm's plugin then sends F7 to every board. The window then says whether the boards stopped;
starting ROS again drives on. Closing it ends the launch (moveit.launch.py hardware:=real): ROS never drives the arm
without it.

Qt through ROS's python_qt_binding, as rqt's tools are; `Stopper` is the ROS half, testable without a window.
"""

from __future__ import annotations

import signal
import sys
from collections.abc import Callable

import rclpy
from controller_manager_msgs.srv import SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.node import Node

SERVICE = "/controller_manager/set_hardware_component_state"
HARDWARE = "arm"   # the description's ros2_control block (arm.ros2_control.xacro)


class Stopper:
    """Asks the controller manager to switch the arm's hardware off; `on_answer(stopped, text)` hears how it went."""

    def __init__(self, node: Node, on_answer: Callable[[bool, str], None]):
        self.node = node
        self.on_answer = on_answer
        self.client = node.create_client(SetHardwareComponentState, SERVICE)

    def stop(self) -> None:
        if not self.client.service_is_ready():
            self.on_answer(False, "No controller manager answers: is ROS running? Unplug the arm's power to stop it.")
            return
        request = SetHardwareComponentState.Request()
        request.name = HARDWARE
        request.target_state = State(id=State.PRIMARY_STATE_INACTIVE, label="inactive")
        self.client.call_async(request).add_done_callback(self._answered)

    def _answered(self, future) -> None:
        reply = future.result()
        if reply is not None and reply.ok:
            self.on_answer(True, "Stopped: every board got F7. Start ROS again to drive on.")
        else:
            self.on_answer(False, "The controller manager did not switch the arm off: unplug the arm's power.")


def window(stopper_for: Callable[[Callable[[bool, str], None]], Stopper], spin: Callable[[], None]):
    """The window: its STOP button and keys calling the stopper, `spin` run every 20 ms. Returns (app, widget)."""
    from python_qt_binding.QtCore import Qt, QTimer
    from python_qt_binding.QtWidgets import (
        QApplication,
        QLabel,
        QPushButton,
        QVBoxLayout,
        QWidget,
    )

    app = QApplication.instance() or QApplication(sys.argv[:1])

    class StopWindow(QWidget):
        def __init__(self) -> None:
            super().__init__()
            self.setWindowTitle("Arm STOP")
            self.setWindowFlags(self.windowFlags() | Qt.WindowType.WindowStaysOnTopHint)
            self.button = QPushButton("STOP")
            self.button.setMinimumSize(260, 140)
            self.button.setStyleSheet("QPushButton{background:#c4161c;color:white;font:bold 44px;border-radius:14px}"
                                      "QPushButton:pressed{background:#8e0f14}")
            self.status = QLabel("Driving. STOP, Esc or Space: every board gets F7.")
            self.status.setWordWrap(True)
            layout = QVBoxLayout(self)
            layout.addWidget(self.button)
            layout.addWidget(self.status)
            self.stopper = stopper_for(self.answer)
            self.button.clicked.connect(self.stopper.stop)
            self.timer = QTimer(self)
            self.timer.timeout.connect(spin)
            self.timer.start(20)

        def keyPressEvent(self, event) -> None:
            if event.key() in (Qt.Key.Key_Escape, Qt.Key.Key_Space):
                self.stopper.stop()
            else:
                super().keyPressEvent(event)

        def answer(self, stopped: bool, text: str) -> None:
            self.status.setText(text)
            self.button.setEnabled(not stopped)

    return app, StopWindow()


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("stop_window")
    app, widget = window(lambda answer: Stopper(node, answer), lambda: rclpy.spin_once(node, timeout_sec=0))
    # Ctrl+C (the launch ending) closes the window quietly: Python runs this between the timer's spins
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    widget.show()
    widget.raise_()
    try:
        app.exec()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
