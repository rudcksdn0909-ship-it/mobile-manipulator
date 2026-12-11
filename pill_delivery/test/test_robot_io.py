"""robot_io가 그리퍼 값을 gripper.invert에 따라 뒤집어 주고받는지 (ROS 통신 없이, 메서드만 직접 부른다).

ROS 메시지 패키지가 없는 환경에서는 건너뛴다.
"""
import os
import sys
import threading
import time
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

pytest.importorskip('rclpy')
robot_io = pytest.importorskip('pill_delivery.robot_io')


class _Future:
    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class _GripClient:
    def __init__(self):
        self.goals = []

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        self.goals.append(goal)
        return _Future(types.SimpleNamespace(accepted=True, get_result_async=lambda: _Future(None)))


def _fake_robot(invert, joint_value=None):
    return types.SimpleNamespace(
        grip_invert=invert, grip_client=_GripClient(),
        _wait=lambda future, timeout: 'ok', _check_abort=lambda: None,
        lock=threading.Lock(), _joints_time=time.monotonic(),
        _joints={} if joint_value is None else {robot_io.GRIPPER_JOINT: joint_value},
        get_logger=lambda: types.SimpleNamespace(error=lambda *a, **k: None))


@pytest.mark.parametrize('invert, sent_open, sent_close', [(False, 0.019, -0.010), (True, -0.010, 0.019)])
def test_gripper_command_is_inverted(invert, sent_open, sent_close):
    fake = _fake_robot(invert)
    assert robot_io.Robot.gripper(fake, 0.019)
    assert robot_io.Robot.gripper(fake, -0.010)
    assert abs(fake.grip_client.goals[0].command.position - sent_open) < 1e-9
    assert abs(fake.grip_client.goals[1].command.position - sent_close) < 1e-9


def test_gripper_pos_is_inverted():
    # 실측: 반대로 달린 그리퍼가 빈손으로 끝까지 닫혔을 때 /joint_states 값 0.0155
    assert abs(robot_io.Robot.gripper_pos(_fake_robot(True, 0.0155)) - (-0.0065)) < 1e-9
    assert abs(robot_io.Robot.gripper_pos(_fake_robot(False, 0.0155)) - 0.0155) < 1e-9
    assert robot_io.Robot.gripper_pos(_fake_robot(True, None)) is None
