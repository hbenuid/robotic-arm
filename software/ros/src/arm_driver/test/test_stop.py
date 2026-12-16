"""The STOP window: its ROS half against a stand-in controller manager in this process (on a domain of the test's
own), and the window itself drawn off screen - STOP, Esc and Space each ask for the stop, and an answer that the arm
stopped greys the button out."""

from __future__ import annotations

import random
import time

import pytest
import rclpy
from controller_manager_msgs.srv import SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.executors import SingleThreadedExecutor

from arm_driver import stop


@pytest.fixture
def ros():
    rclpy.init(domain_id=random.randint(60, 99))   # not 0, at most 101 (software/ros/AGENTS.md)
    yield
    rclpy.shutdown()


def spin_until(executor, done, timeout: float = 5.0) -> None:
    deadline = time.monotonic() + timeout
    while not done() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)


def test_stop_switches_the_arms_hardware_off(ros):
    asked: list[SetHardwareComponentState.Request] = []

    def serve(request, response):
        asked.append(request)
        response.ok = True
        return response

    manager = rclpy.create_node("controller_manager")
    manager.create_service(SetHardwareComponentState, stop.SERVICE, serve)
    node = rclpy.create_node("stop_window")
    answers: list[tuple[bool, str]] = []
    stopper = stop.Stopper(node, lambda stopped, text: answers.append((stopped, text)))
    executor = SingleThreadedExecutor()
    executor.add_node(manager)
    executor.add_node(node)
    spin_until(executor, stopper.client.service_is_ready)
    stopper.stop()
    spin_until(executor, lambda: bool(answers))
    assert len(asked) == 1
    assert asked[0].name == "arm"
    assert asked[0].target_state.id == State.PRIMARY_STATE_INACTIVE
    assert answers[0][0] is True and "F7" in answers[0][1]


def test_with_no_controller_manager_it_says_so(ros):
    node = rclpy.create_node("stop_window")
    answers: list[tuple[bool, str]] = []
    stop.Stopper(node, lambda stopped, text: answers.append((stopped, text))).stop()
    assert answers and answers[0][0] is False
    assert "power" in answers[0][1]


class StandIn:
    def __init__(self) -> None:
        self.stops = 0

    def stop(self) -> None:
        self.stops += 1


def test_the_button_and_esc_and_space_stop_it(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from python_qt_binding.QtCore import Qt
    from python_qt_binding.QtTest import QTest

    stand_in = StandIn()
    answer: list = []

    def stopper_for(on_answer):
        answer.append(on_answer)
        return stand_in

    _app, widget = stop.window(stopper_for, lambda: None)
    assert widget.windowFlags() & Qt.WindowType.WindowStaysOnTopHint
    QTest.mouseClick(widget.button, Qt.MouseButton.LeftButton)
    QTest.keyClick(widget, Qt.Key.Key_Escape)
    QTest.keyClick(widget, Qt.Key.Key_Space)
    assert stand_in.stops == 3
    answer[0](True, "Stopped: every board got F7.")
    assert not widget.button.isEnabled()
    assert widget.status.text().startswith("Stopped")
    widget.close()
