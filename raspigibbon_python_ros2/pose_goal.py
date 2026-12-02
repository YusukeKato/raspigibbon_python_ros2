"""Plan a grasp-centre goal with four-axis IK and optionally execute the checked plan."""

import argparse
from itertools import product
from math import dist, isfinite
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .model import (ARM, Model, angles_from_quaternion, normalized,
                    orientation_error, quaternion, wrap)


POSITION_TOLERANCE = 0.002  # metres
ORIENTATION_TOLERANCE = 0.02  # radians


def parse(args):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('xyz', type=float, nargs='*', metavar='METRES')
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--tilt', type=float, help='signed in-plane angle from vertical, radians')
    group.add_argument('--quaternion', type=float, nargs=4, metavar=('X', 'Y', 'Z', 'W'))
    group.add_argument('--pose-topic', help='read one PoseStamped in base_link from this topic')
    parser.add_argument('--position-tolerance', type=float, default=POSITION_TOLERANCE, metavar='M')
    parser.add_argument('--orientation-tolerance', type=float, default=ORIENTATION_TOLERANCE, metavar='RAD')
    parser.add_argument('--execute', action='store_true', help='execute the validated plan')
    opts = parser.parse_args(args)
    if len(opts.xyz) != (0 if opts.pose_topic else 3):
        parser.error('supply X Y Z for --tilt or --quaternion, or only --pose-topic')
    values = opts.xyz + [opts.position_tolerance, opts.orientation_tolerance]
    if opts.tilt is not None:
        values.append(opts.tilt)
    if not all(map(isfinite, values)) or min(opts.position_tolerance, opts.orientation_tolerance) <= 0:
        parser.error('coordinates must be finite and tolerances positive')
    return opts


class Target:
    def __init__(self, xyz, tilt, rotation, pos_tol, angle_tol):
        if not all(isfinite(t) and t > 0 for t in (pos_tol, angle_tol)):
            raise ValueError('Position and orientation tolerances must be finite and positive')
        self.xyz = tuple(xyz)
        self.pos_tol, self.angle_tol = pos_tol, angle_tol
        self.rotation = normalized(rotation) if rotation is not None else None
        self.axis_yaw, self.tilt = (angles_from_quaternion(self.rotation)
                                    if self.rotation else (None, tilt))
        if not all(map(isfinite, self.xyz)):
            raise ValueError('Position must be finite')

    def matches(self, model, joints):
        xyz, tilt = model.forward(joints)
        angle_error = (orientation_error(quaternion(joints[0], tilt), self.rotation)
                       if self.rotation else abs(wrap(tilt-self.tilt)))
        return dist(xyz, self.xyz) <= self.pos_tol and angle_error <= self.angle_tol

    def candidates(self, model, current):
        yaw = current[0] if self.axis_yaw is None else self.axis_yaw
        # Prefer the exact goal. Near a workspace boundary also try points inside its tolerances.
        def solve(points, angles):
            result = []
            for xyz, tilt in product(points, angles):
                for q in model.inverse(xyz, tilt, yaw):
                    if self.matches(model, q) and q not in result:
                        result.append(q)
            return sorted(result, key=lambda q: dist(q, current))

        exact = solve([self.xyz], [self.tilt])
        if exact:
            return exact
        points = [self.xyz]
        for axis, sign in product(range(3), (-1, 1)):
            xyz = list(self.xyz)
            xyz[axis] += sign * 0.9 * self.pos_tol
            points.append(xyz)
        return solve(points, [self.tilt, self.tilt + 0.9*self.angle_tol,
                              self.tilt - 0.9*self.angle_tol])


class Planner(Node):
    def __init__(self, pose_topic=None, *, node_name='raspigibbon_pose_goal'):
        super().__init__(node_name)
        self.xml = None
        self.current = None
        self.pose = None
        self.samples = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.description, latched)
        self.create_subscription(JointState, 'joint_states', self.state, qos_profile_sensor_data)
        if pose_topic:
            self.create_subscription(PoseStamped, pose_topic, self.pose_input, 1)
        self.planner = ActionClient(self, MoveGroup, 'move_action')
        self.executor_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')

    def description(self, msg):
        self.xml = msg.data

    def state(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(n in q and isfinite(q[n]) for n in ARM):
            self.current = [q[n] for n in ARM]
            self.samples += 1

    def pose_input(self, msg):
        self.pose = msg

    def action(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=5.):
            raise RuntimeError(f'Action unavailable: {type(goal).__qualname__}')
        pending = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, pending, timeout_sec=5.)
        if not pending.done() or not pending.result().accepted:
            raise RuntimeError(f'Goal not accepted: {type(goal).__qualname__}')
        handle = pending.result()
        done = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, done, timeout_sec=timeout)
            if not done.done():
                raise RuntimeError(f'Action timed out: {type(goal).__qualname__}')
        finally:
            if not done.done() and rclpy.ok():
                rclpy.spin_until_future_complete(self, handle.cancel_goal_async(), timeout_sec=2.)
        result = done.result().result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{type(goal).__qualname__} failed (MoveIt {result.error_code.val})')
        return result

    def _wait_for_inputs(self, *, require_pose=False):
        deadline = time.monotonic() + 10.
        while not (self.xml and self.current and (not require_pose or self.pose)):
            if time.monotonic() > deadline or not rclpy.ok():
                raise RuntimeError('Timed out waiting for robot_description, joint_states or target')
            rclpy.spin_once(self, timeout_sec=0.1)

    def plan_pose(self, pose: PoseStamped, *, execute=False,
                  position_tolerance=POSITION_TOLERANCE, orientation_tolerance=ORIENTATION_TOLERANCE):
        """Plan to a tool0 pose in base_link and optionally execute it, waiting for completion."""
        if pose.header.frame_id != 'base_link':
            raise ValueError('PoseStamped frame_id must be base_link')
        p, o = pose.pose.position, pose.pose.orientation
        target = Target((p.x, p.y, p.z), None, (o.x, o.y, o.z, o.w),
                        position_tolerance, orientation_tolerance)
        self._plan_target(target, execute=execute)

    def run(self, opts):
        if opts.pose_topic:
            self._wait_for_inputs(require_pose=True)
            return self.plan_pose(self.pose, execute=opts.execute,
                                  position_tolerance=opts.position_tolerance,
                                  orientation_tolerance=opts.orientation_tolerance)
        target = Target(opts.xyz, opts.tilt, opts.quaternion, opts.position_tolerance,
                        opts.orientation_tolerance)
        self._plan_target(target, execute=opts.execute)

    def _plan_target(self, target, *, execute):
        self._wait_for_inputs()
        model = Model.from_urdf(self.xml)
        solutions = target.candidates(model, self.current)
        if not solutions:
            raise ValueError('No four-axis IK solution within the requested tolerances')

        goal = MoveGroup.Goal()
        goal.planning_options.plan_only = True
        req = goal.request
        req.group_name = 'arm'
        req.pipeline_id = 'ompl'
        req.allowed_planning_time = 5.
        req.num_planning_attempts = 4
        req.max_velocity_scaling_factor = 0.35
        req.max_acceleration_scaling_factor = 0.35
        req.start_state.is_diff = True
        for solution in solutions:
            constraints = Constraints()
            constraints.joint_constraints = [
                JointConstraint(joint_name=name, position=value, tolerance_above=0.0001,
                                tolerance_below=0.0001, weight=1.)
                for name, value in zip(ARM, solution)]
            req.goal_constraints.append(constraints)
        plan = self.action(self.planner, goal, 20.).planned_trajectory
        trajectory = plan.joint_trajectory
        if not trajectory.points:
            if target.matches(model, self.current):
                self.get_logger().info('Already at goal')
                return
            raise RuntimeError('MoveIt returned an empty trajectory')
        last = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        if not target.matches(model, [last[n] for n in ARM]):
            raise RuntimeError('Planned endpoint exceeds Cartesian tolerances')
        duration = trajectory.points[-1].time_from_start
        seconds = duration.sec + duration.nanosec*1e-9
        self.get_logger().info(f'Plan verified: {len(trajectory.points)} points, {seconds:.2f} s')
        if execute:
            self.action(self.executor_client, ExecuteTrajectory.Goal(trajectory=plan),
                        2*seconds + 10.)
            last_sample = self.samples
            deadline = time.monotonic() + 1.5
            while self.samples == last_sample or not target.matches(model, self.current):
                if time.monotonic() >= deadline:
                    raise RuntimeError('Measured endpoint did not reach the requested tolerances')
                rclpy.spin_once(self, timeout_sec=0.05)
            self.get_logger().info('Execution completed; measured endpoint verified')


def main():
    opts = parse(remove_ros_args(sys.argv)[1:])
    with rclpy.init():
        node = Planner(opts.pose_topic)
        try:
            node.run(opts)
        except (RuntimeError, ValueError) as exc:
            node.get_logger().error(str(exc))
            return 1
        finally:
            node.destroy_node()
    return 0
