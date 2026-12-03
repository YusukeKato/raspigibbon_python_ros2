from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as Follow
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint

from raspigibbon_python_driver import GibbonConfig
from raspigibbon_python_ros2 import controller
from raspigibbon_python_ros2.controller import Failure, validate
from raspigibbon_python_ros2.model import ARM


def goal():
    request = Follow.Goal()
    request.trajectory.joint_names = list(reversed(ARM))
    request.trajectory.points = [
        JointTrajectoryPoint(positions=[0.]*4),
        JointTrajectoryPoint(positions=[0.1]*4, time_from_start=Duration(sec=1))]
    return request


def test_reordered_joints_and_per_joint_tolerance():
    request = goal()
    request.goal_tolerance = [JointTolerance(name='joint1', position=0.01)]
    _, limits = validate(request, GibbonConfig())
    assert limits == [0.025, 0.025, 0.025, 0.01]


def test_invalid_late_point_is_rejected_before_moving():
    request = goal()
    request.trajectory.points[-1].positions[0] = 3.
    with pytest.raises(ValueError, match='joint4'):
        validate(request, GibbonConfig())
    request = goal()
    request.trajectory.points[-1].time_from_start.sec = 0
    with pytest.raises(ValueError, match='times'):
        validate(request, GibbonConfig())


def test_repeated_joint_name_is_rejected():
    request = goal()
    request.trajectory.joint_names[0] = 'joint3'
    with pytest.raises(Failure) as exc:
        validate(request, GibbonConfig())
    assert exc.value.code == Follow.Result.INVALID_JOINTS


def test_slow_serial_read_does_not_delay_short_final_command(monkeypatch):
    clock = Mock()
    now = 0.0

    def advance(duration):
        nonlocal now
        now += duration

    clock.monotonic.side_effect = lambda: now
    clock.sleep.side_effect = advance
    monkeypatch.setattr(controller, 'time', clock)

    request = goal()
    names = request.trajectory.joint_names
    request.trajectory.points = [
        JointTrajectoryPoint(positions=[0.1*t/1000]*4,
                             time_from_start=Duration(nanosec=t*1_000_000))
        for t in (0, 100, 200, 210)]
    positions = dict.fromkeys(names, 0.)
    commands = []

    def read():
        advance(0.08)
        return positions.copy()

    def send(target, duration):
        commands.append((now, duration))
        positions.update(target)

    node = Mock(torqued=set(names))
    node.sample.side_effect = read
    node.feedback.side_effect = lambda *args: list(read().values())
    node.arm.move_joints.side_effect = send
    controller.ArmController.run_trajectory(
        node, Mock(request=request), names, *validate(request, GibbonConfig()))

    assert [t - commands[0][0] for t, _ in commands] == pytest.approx([0., .1, .2])
    assert [dt for _, dt in commands] == pytest.approx([.1, .1, .01])
    assert list(positions.values()) == pytest.approx([.021]*4)
