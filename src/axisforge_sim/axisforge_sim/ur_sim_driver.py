"""Simulated UR trajectory controller for running AxisForge against Isaac Sim.

Serves FollowJointTrajectory on the UR driver's scaled_joint_trajectory_controller
action and interpolates each goal with the same cubic Hermite curve AxisForge plans and
checks (print_control.motion_planner.cubic_joint_state). The setpoint is streamed to
/joint_command; Isaac Sim (sim/isaac/print_cell.py) applies it kinematically and
publishes /joint_states. With --mock this node publishes /joint_states itself, which
runs AxisForge end to end without a simulator.

Usage:
    ros2 run axisforge_sim ur_sim_driver [--mock] [--config ur_master_sim.yaml]
"""

import argparse
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float32MultiArray
import yaml

from extrusion_control.extrusion_calibration import STEPS_PER_MM
from print_control.motion_planner import JOINT_NAMES, cubic_joint_state

ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
# Mock start pose when no --config is given: AxisForge's dry_run_seed_deg.
DEFAULT_SEED_DEG = (-3.73, -90.0, -120.0, -60.0, 90.0, 0.0)


class Trajectory:
    """Joint samples of one goal; evaluate() follows the controller's cubic segments."""

    def __init__(self, msg, start):
        """Parse into JOINT_NAMES order, or raise ValueError where the UR JTC would reject.

        A first point after t=0 is reached from start, as in the UR JTC.
        """
        names = list(msg.joint_names)
        points = msg.points
        if sorted(names) != sorted(JOINT_NAMES) or not points:
            raise ValueError('wrong joints or no points')
        order = [names.index(name) for name in JOINT_NAMES]
        count = len(points)
        times = np.fromiter((p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                             for p in points), dtype=float, count=count)
        try:
            positions = np.array([p.positions for p in points], dtype=float)
            velocities = np.array([p.velocities for p in points], dtype=float)
        except ValueError:  # ragged arrays
            raise ValueError('every point needs 6 positions and 0 or 6 velocities') from None
        if velocities.size == 0:
            velocities = np.zeros((count, len(names)))
        if positions.shape != (count, len(names)) or velocities.shape != positions.shape:
            raise ValueError('every point needs 6 positions and 0 or 6 velocities')
        if times[0] < 0 or np.any(np.diff(times) <= 0):
            raise ValueError('times must start at >= 0 and increase')
        positions, velocities = positions[:, order], velocities[:, order]
        if times[0] > 0:
            times = np.r_[0.0, times]
            positions = np.vstack([start, positions])
            velocities = np.vstack([np.zeros(len(JOINT_NAMES)), velocities])
        self.times, self.positions, self.velocities = times, positions, velocities
        self.duration = float(times[-1])

    def evaluate(self, elapsed):
        """Return (position, velocity) at elapsed seconds; hold the last point after."""
        if elapsed >= self.duration:
            return self.positions[-1].copy(), np.zeros(len(JOINT_NAMES))
        if elapsed <= 0:
            return self.positions[0].copy(), self.velocities[0].copy()
        index = int(np.searchsorted(self.times, elapsed, side='right')) - 1
        dt = self.times[index + 1] - self.times[index]
        q, velocity, _ = cubic_joint_state(
            self.positions[index], self.positions[index + 1],
            self.velocities[index], self.velocities[index + 1],
            dt, (elapsed - self.times[index]) / dt,
        )
        return q, velocity


class URSimDriver(Node):
    """Accept one trajectory at a time; stream its setpoint from a fixed-rate thread.

    rclpy's Python executor costs about a millisecond per wake-up, so a 500 Hz timer plus
    the simulator's /joint_states saturated a core: the setpoint rate dropped below 100 Hz
    and large goals were answered late. The setpoint stream therefore runs in its own
    thread, and goals are parsed before acceptance (AxisForge expects the first feedback
    within feedback_timeout_s of acceptance).
    """

    def __init__(self, mock, initial):
        super().__init__('ur_sim_driver')
        self.rate_hz = self.declare_parameter('rate_hz', 500.0).value
        self.feedback_hz = self.declare_parameter('feedback_hz', 50.0).value
        self.settle_tolerance = self.declare_parameter('settle_tolerance_rad', 0.0005).value
        self.settle_timeout = self.declare_parameter('settle_timeout_s', 2.0).value
        self.mock = mock
        self.lock = threading.Lock()
        self.command = None if initial is None else np.asarray(initial, dtype=float)
        self.velocity = np.zeros(len(JOINT_NAMES))
        self.measured = None
        self.active = None  # (Trajectory, monotonic start)
        self.parsed = {}  # id(goal request) -> (request, Trajectory), filled before acceptance
        group = ReentrantCallbackGroup()

        self.command_pub = self.create_publisher(JointState, '/joint_command', 10)
        if mock:
            self.state_pub = self.create_publisher(JointState, '/joint_states', 10)
        else:
            self.create_subscription(JointState, '/joint_states', self.on_joint_states,
                                     qos_profile_sensor_data, callback_group=group)
        # Virtual extruder: AxisForge waits for these subscribers before depositing.
        # Integrating the streamed feed reports the filament the firmware would push.
        self.extruder_speed = 0.0
        self.extruder_stamp = None
        self.filament_steps = 0.0
        self.create_subscription(Float32, '/stepper/speed', self.on_stepper_speed, 10,
                                 callback_group=group)
        self.create_subscription(Float32MultiArray, '/stepper/move', self.on_stepper_move, 10,
                                 callback_group=group)
        self.server = ActionServer(
            self, FollowJointTrajectory, ACTION, self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.stopping = threading.Event()
        self.streamer = threading.Thread(target=self.stream, daemon=True)
        self.streamer.start()
        source = 'mock /joint_states' if mock else 'first /joint_states from the simulator'
        self.get_logger().info(f'Serving {ACTION}; start pose from {source}')

    def stream(self):
        """Publish /joint_command at rate_hz (and mock /joint_states at 100 Hz)."""
        period = 1.0 / self.rate_hz
        next_command = next_state = time.monotonic()
        try:
            while not self.stopping.is_set():
                self.publish_command()
                if self.mock and time.monotonic() >= next_state:
                    self.publish_mock_state()
                    next_state += 0.01
                next_command += period
                delay = next_command - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_command = time.monotonic()  # fell behind: no catch-up burst
        except Exception:
            if rclpy.ok() and not self.stopping.is_set():
                raise  # not a shutdown race

    def stop(self):
        self.stopping.set()
        self.streamer.join(timeout=1.0)

    def on_joint_states(self, msg):
        """Track the simulator; adopt its pose as the setpoint until a command exists."""
        mapping = dict(zip(msg.name, msg.position))
        if not all(name in mapping for name in JOINT_NAMES):
            return
        measured = np.array([mapping[name] for name in JOINT_NAMES])
        with self.lock:
            self.measured = measured
            if self.command is None:
                self.command = measured.copy()
                self.get_logger().info(
                    'Holding simulator pose [deg]: '
                    f'{np.round(np.rad2deg(measured), 2).tolist()}')

    def on_stepper_speed(self, msg):
        """Integrate the held feed (steps/s) up to this update, then hold the new one."""
        now = time.monotonic()
        with self.lock:
            if self.extruder_stamp is not None:
                self.filament_steps += self.extruder_speed * (now - self.extruder_stamp)
            self.extruder_speed, self.extruder_stamp = float(msg.data), now

    def on_stepper_move(self, msg):
        """Firmware-counted E-only move: [signed steps, steps/s]."""
        if len(msg.data) >= 1:
            with self.lock:
                self.filament_steps += float(msg.data[0])

    def filament_mm(self):
        with self.lock:
            steps = self.filament_steps
            if self.extruder_stamp is not None:
                steps += self.extruder_speed * (time.monotonic() - self.extruder_stamp)
        return steps / STEPS_PER_MM

    def stamped(self, positions, velocities):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = positions.tolist()
        msg.velocity = velocities.tolist()
        return msg

    def publish_command(self):
        """Advance the active trajectory and publish the setpoint (held when idle)."""
        with self.lock:
            if self.active is not None:
                trajectory, start = self.active
                self.command, self.velocity = trajectory.evaluate(time.monotonic() - start)
            if self.command is None:
                return
            msg = self.stamped(self.command, self.velocity)
        self.command_pub.publish(msg)

    def publish_mock_state(self):
        with self.lock:
            if self.command is None:
                return
            self.measured = self.command.copy()
            msg = self.stamped(self.command, self.velocity)
        self.state_pub.publish(msg)

    def on_goal(self, goal):
        """Reject what the real controller would reject, and overlapping goals.

        The goal is parsed here, before acceptance, so execute() can start at once.
        """
        with self.lock:
            busy = self.active is not None or self.command is None
            start = None if self.command is None else self.command.copy()
        if busy:
            self.get_logger().error('Rejected goal: busy or no joint state yet')
            return GoalResponse.REJECT
        try:
            trajectory = Trajectory(goal.trajectory, start)
        except ValueError as error:
            self.get_logger().error(f'Rejected goal: {error}')
            return GoalResponse.REJECT
        with self.lock:
            self.parsed[id(goal)] = (goal, trajectory)
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        """Run until the end time, then wait for the simulator to report the goal."""
        result = FollowJointTrajectory.Result()
        request = goal_handle.request
        with self.lock:
            request_parsed, trajectory = self.parsed.pop(id(request), (None, None))
            if request_parsed is not request:  # not parsed in on_goal (not expected)
                trajectory = Trajectory(request.trajectory, self.command)
            self.active = (trajectory, time.monotonic())
        self.get_logger().info(
            f'Executing {len(trajectory.times)} points, {trajectory.duration:.3f} s')
        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = list(JOINT_NAMES)
        period = 1.0 / self.feedback_hz
        try:
            while True:
                with self.lock:
                    start = self.active[1]
                    desired = self.command.copy()
                    actual = desired if self.measured is None else self.measured.copy()
                elapsed = time.monotonic() - start
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = 'Canceled; holding the current setpoint'
                    self.get_logger().warn(result.error_string)
                    return result
                feedback.header.stamp = self.get_clock().now().to_msg()
                feedback.desired.positions = desired.tolist()
                feedback.actual.positions = actual.tolist()
                feedback.error.positions = (desired - actual).tolist()
                goal_handle.publish_feedback(feedback)
                if elapsed >= trajectory.duration:
                    break
                time.sleep(min(period, max(0.0, trajectory.duration - elapsed)))
        finally:
            with self.lock:
                # Freeze at the evaluated setpoint (the goal end, or where a cancel stopped).
                if self.active is not None:
                    self.command, self.velocity = trajectory.evaluate(
                        time.monotonic() - self.active[1]
                        if goal_handle.is_cancel_requested else trajectory.duration)
                    self.velocity = np.zeros(len(JOINT_NAMES))
                self.active = None
        if not self.mock and not self.wait_settled(trajectory.positions[-1], goal_handle,
                                                   feedback):
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = 'Simulator did not reach the final point'
            self.get_logger().error(result.error_string)
            return result
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info(f'Done; filament delivered so far {self.filament_mm():.3f} mm')
        return result

    def wait_settled(self, final, goal_handle, feedback):
        """Succeed only once /joint_states shows the end point (AxisForge checks it next)."""
        deadline = time.monotonic() + self.settle_timeout
        while time.monotonic() < deadline:
            with self.lock:
                measured = self.measured
            if measured is not None and np.max(np.abs(measured - final)) <= self.settle_tolerance:
                return True
            goal_handle.publish_feedback(feedback)
            time.sleep(0.005)
        return False


def load_seed(path):
    """Read dry_run_seed_deg from an AxisForge parameter YAML."""
    with open(path) as source:
        params = yaml.safe_load(source)['gcode_interpreter']['ros__parameters']
    return np.deg2rad(params['dry_run_seed_deg'])


def main(args=None):
    parser = argparse.ArgumentParser(description='Simulated UR trajectory controller')
    parser.add_argument('--mock', action='store_true',
                        help='Publish /joint_states from the setpoint (no simulator)')
    parser.add_argument('--config', help='AxisForge YAML whose dry_run_seed_deg starts --mock')
    cli = parser.parse_args(remove_ros_args(args if args is not None else None)[1:])
    rclpy.init(args=args)
    initial = None
    if cli.mock:
        initial = load_seed(cli.config) if cli.config else np.deg2rad(DEFAULT_SEED_DEG)
    node = URSimDriver(cli.mock, initial)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl+C shuts the context down first; the executor's next wait then fails.
        if rclpy.ok():
            raise
    finally:
        node.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
