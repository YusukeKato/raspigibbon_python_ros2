"""Execute position trajectories on the Gibbon serial bus."""

import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectoryPoint

from raspigibbon_python_driver import GibbonConfig, RaspiGibbon, RaspiGibbonError
from raspigibbon_python_driver.hal.mock import MockBackend
from .model import ARM, servo_limits


class Failure(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def tolerances(entries, names, default):
    values = dict.fromkeys(names, default)
    seen = set()
    for entry in entries:
        if entry.name not in values or entry.name in seen:
            raise Failure(Follow.Result.INVALID_JOINTS, 'Invalid tolerance joint name')
        seen.add(entry.name)
        if entry.velocity not in (0, -1) or entry.acceleration not in (0, -1):
            raise ValueError('Only position feedback is available')
        if entry.position == -1:
            values[entry.name] = math.inf
        elif entry.position > 0 and math.isfinite(entry.position):
            values[entry.name] = entry.position
        elif entry.position != 0:
            raise ValueError('Invalid position tolerance')
    return [values[name] for name in names]


def validate(goal, config):
    names = goal.trajectory.joint_names
    if len(names) != len(ARM) or set(names) != set(ARM):
        raise Failure(Follow.Result.INVALID_JOINTS, 'Expected joint1 through joint4')
    if (not goal.trajectory.points or goal.multi_dof_trajectory.points
            or goal.multi_dof_trajectory.joint_names or goal.component_path_tolerance
            or goal.component_goal_tolerance or seconds(goal.goal_time_tolerance) < 0):
        raise ValueError('Expected a nonempty arm trajectory with joint position tolerances')
    previous = -1.
    for point in goal.trajectory.points:
        t = seconds(point.time_from_start)
        if t < 0 or t <= previous:
            raise ValueError('Trajectory times must be nonnegative and strictly increasing')
        if len(point.positions) != len(names) or not all(map(math.isfinite, point.positions)):
            raise ValueError('Expected one finite position per joint')
        for field in (point.velocities, point.accelerations):
            if len(field) and (len(field) != len(names) or not all(map(math.isfinite, field))):
                raise ValueError('Invalid trajectory derivative array')
        if len(point.effort):
            raise ValueError('Effort commands are unsupported')
        for name, position in zip(names, point.positions):
            low, high = servo_limits(config.joints[name])
            if not low <= position <= high:
                raise ValueError(f'{name} outside calibrated limits')
        previous = t
    return (tolerances(goal.path_tolerance, names, 0.15),
            tolerances(goal.goal_tolerance, names, 0.025))


def interpolate(start, end, fraction):
    return [a + (b-a)*fraction for a, b in zip(start, end)]


def within(desired, actual, limits):
    return all(abs(d-a) <= limit for d, a, limit in zip(desired, actual, limits))


class ArmController(Node):
    def __init__(self):
        super().__init__('arm_controller')
        filename = self.declare_parameter('config_file', '').value
        config = GibbonConfig.from_toml(filename) if filename else GibbonConfig()
        mock = self.declare_parameter('mock', False).value
        self.arm = RaspiGibbon(config, backend=MockBackend() if mock else None)
        self.busy = threading.Lock()
        self.stopping = threading.Event()
        self.torqued = set()
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)
        self.arm.open()
        self.create_timer(0.05, self.idle_sample)
        self.server = ActionServer(
            self, Follow, 'arm_controller/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.admit,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info('Using mock servos' if mock else f'Opened {config.port}')

    def admit(self, _goal):
        if self.stopping.is_set() or not self.busy.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def sample(self):
        positions = self.arm.read_joint_states()
        # A shutdown signal may arrive while the serial read is blocking.
        if not self.context.ok():
            return positions
        stamp = self.get_clock().now().to_msg()
        self.publisher.publish(JointState(header=Header(stamp=stamp),
                                          name=list(positions), position=list(positions.values())))
        return positions

    def idle_sample(self):
        if not self.busy.locked():
            try:
                self.sample()
            except (RaspiGibbonError, OSError) as exc:
                self.get_logger().error(str(exc), throttle_duration_sec=2.)

    def hold(self):
        positions = self.arm.read_joint_states()
        self.arm.move_joints({n: positions[n] for n in ARM}, 0.10)

    def check_running(self, handle):
        if handle.is_cancel_requested or self.stopping.is_set() or not rclpy.ok():
            raise InterruptedError('Execution interrupted')

    def feedback(self, handle, names, desired, index):
        self.check_running(handle)
        state = self.sample()
        self.check_running(handle)
        measured = [state[name] for name in names]
        msg = Follow.Feedback()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = names
        msg.index = index
        msg.actual = JointTrajectoryPoint(positions=measured)
        msg.desired = JointTrajectoryPoint(positions=desired)
        msg.error = JointTrajectoryPoint(positions=[d-a for d, a in zip(desired, measured)])
        handle.publish_feedback(msg)
        return measured

    def run_trajectory(self, handle, names, path_tol, goal_tol):
        goal = handle.request
        points = goal.trajectory.points
        stamp = Time.from_msg(goal.trajectory.header.stamp)
        if stamp.nanoseconds:
            delay = (stamp - self.get_clock().now()).nanoseconds * 1e-9
            if delay < 0:
                raise Failure(Follow.Result.OLD_HEADER_TIMESTAMP, 'Start time is in the past')
            deadline = time.monotonic() + delay
            while time.monotonic() < deadline:
                self.check_running(handle)
                self.sample()
                time.sleep(min(0.05, max(0., deadline - time.monotonic())))

        read_start = time.monotonic()
        measured = self.sample()
        read_time = time.monotonic() - read_start
        start = [measured[n] for n in names]
        start_tol = [min(0.04, limit) for limit in path_tol]
        if seconds(points[0].time_from_start) == 0 and not within(points[0].positions, start, start_tol):
            raise Failure(Follow.Result.PATH_TOLERANCE_VIOLATED, 'Start differs from measured pose')
        self.check_running(handle)
        if len(self.torqued) != len(ARM):
            self.arm.move_joints(dict(zip(names, start)), 0.10)
            for name in names:
                if name not in self.torqued:
                    self.arm.set_torque(name, True)
                    self.torqued.add(name)

        origin = time.monotonic()
        t0 = 0.
        for index, point in enumerate(points):
            t1 = seconds(point.time_from_start)
            end = list(point.positions)
            if t1 == 0.:
                start = end
                if len(points) == 1:
                    self.arm.move_joints(dict(zip(names, end)), 0.10)
                continue
            while True:
                self.check_running(handle)
                now = time.monotonic() - origin
                if now - t1 > 0.05:
                    raise Failure(Follow.Result.PATH_TOLERANCE_VIOLATED, 'Missed segment deadline')
                # A five-servo FTDI read can take 80 ms. Send the timed command
                # first and read while the servos move, even on a short final segment.
                period = 0.10 if read_time > 0.04 else 0.05
                horizon = min(t1, now + period)
                target = interpolate(start, end, (horizon-t0)/(t1-t0))
                self.arm.move_joints(dict(zip(names, target)), max(0.01, horizon-now))
                time.sleep(max(0., origin + horizon - read_time - time.monotonic()))
                read_start = time.monotonic()
                # Joint angles are sampled sequentially. Compare to the estimated
                # midpoint of the read, bounded by the commanded interval.
                sample_time = min(horizon, read_start - origin + read_time / 2)
                desired = interpolate(start, end, (sample_time-t0)/(t1-t0))
                actual = self.feedback(handle, names, desired, index)
                read_time = time.monotonic() - read_start
                if not within(desired, actual, path_tol):
                    raise Failure(Follow.Result.PATH_TOLERANCE_VIOLATED, 'Path tolerance exceeded')
                time.sleep(max(0., origin + horizon - time.monotonic()))
                if horizon == t1:
                    break
            start, t0 = end, t1

        deadline = origin + t0 + (seconds(goal.goal_time_tolerance) or 1.0)
        while True:
            measured = self.feedback(handle, names, start, len(points)-1)
            if within(start, measured, goal_tol):
                return
            if time.monotonic() >= deadline:
                raise Failure(Follow.Result.GOAL_TOLERANCE_VIOLATED, 'Goal tolerance exceeded')
            time.sleep(0.025)

    def execute(self, handle):
        result = Follow.Result()
        started = False
        try:
            path_tol, goal_tol = validate(handle.request, self.arm.config)
            started = True
            self.run_trajectory(handle, handle.request.trajectory.joint_names, path_tol, goal_tol)
            handle.succeed()
            return result
        except (Failure, ValueError, RaspiGibbonError, OSError, InterruptedError) as exc:
            result.error_code = exc.code if isinstance(exc, Failure) else Follow.Result.INVALID_GOAL
            result.error_string = str(exc)
            if started and self.torqued:
                try:
                    self.hold()
                except (RaspiGibbonError, ValueError, OSError) as hold_error:
                    result.error_string += f'; hold failed: {hold_error}'
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            self.get_logger().warning(result.error_string)
            return result
        finally:
            self.busy.release()


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stopping.set()
        executor.shutdown()
        try:
            if node.torqued:
                node.hold()
        except (RaspiGibbonError, ValueError, OSError) as exc:
            node.get_logger().error(f'Unable to hold the arm on shutdown: {exc}')
        finally:
            node.arm.close()
        node.destroy_node()
        rclpy.try_shutdown()
