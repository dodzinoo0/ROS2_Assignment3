"""Autonomous repeating Action Client for /pick_and_place.

Continuously sends PickAndPlace goals in a loop until stopped (Ctrl+C).
Logs live phase status and distance feedback for each cycle.
"""

import time

import rclpy
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from arm_interfaces.action import PickAndPlace

STATUS_LABELS = {
    0: 'Moving to pick_pose',
    1: 'Gripping object',
    2: 'Moving to drop_pose',
    3: 'Dropping object',
}


def make_pose(x: float, y: float, z: float) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation.x = 0.0
    pose.orientation.y = 0.0
    pose.orientation.z = 0.0
    pose.orientation.w = 1.0
    return pose


class PickAndPlaceAutoClient(Node):
    """Repeats pick-and-place cycles via /pick_and_place until interrupted."""

    def __init__(self) -> None:
        super().__init__('pick_and_place_client')

        self.declare_parameter('pick_x', 0.1)
        self.declare_parameter('pick_y', 0.0)
        self.declare_parameter('pick_z', 0.2)
        self.declare_parameter('drop_x', 0.2)
        self.declare_parameter('drop_y', 0.1)
        self.declare_parameter('drop_z', 0.05)
        self.declare_parameter('startup_delay_sec', 3.0)
        self.declare_parameter('cycle_delay_sec', 1.5)

        self.pick_xyz = (
            float(self.get_parameter('pick_x').value),
            float(self.get_parameter('pick_y').value),
            float(self.get_parameter('pick_z').value),
        )
        self.drop_xyz = (
            float(self.get_parameter('drop_x').value),
            float(self.get_parameter('drop_y').value),
            float(self.get_parameter('drop_z').value),
        )
        self.startup_delay_sec = float(self.get_parameter('startup_delay_sec').value)
        self.cycle_delay_sec = float(self.get_parameter('cycle_delay_sec').value)

        self._client = ActionClient(self, PickAndPlace, '/pick_and_place')
        self._cycle_count = 0
        self._last_feedback_status = None
        self._last_feedback_log_time = 0.0
        self._active_goal_handle = None

    def _on_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        now = time.monotonic()
        # Log on every phase change or every 0.5s so logs stay readable
        if fb.status != self._last_feedback_status or (now - self._last_feedback_log_time) >= 0.5:
            label = STATUS_LABELS.get(fb.status, f'Unknown({fb.status})')
            self.get_logger().info(
                f'[Cycle {self._cycle_count}] status={fb.status} ({label}), '
                f'distance={fb.distance} mm'
            )
            self._last_feedback_status = fb.status
            self._last_feedback_log_time = now

    def run_loop(self) -> None:
        if self.startup_delay_sec > 0.0:
            self.get_logger().info(
                f'Waiting {self.startup_delay_sec:.1f}s for simulation and controllers to settle...'
            )
            end_t = time.monotonic() + self.startup_delay_sec
            while rclpy.ok() and time.monotonic() < end_t:
                rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('Waiting for /pick_and_place action server...')
        while rclpy.ok() and not self._client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('Still waiting for /pick_and_place action server...')

        if not rclpy.ok():
            return

        self.get_logger().info(
            f'Starting continuous pick-and-place loop (Ctrl+C to stop): '
            f'pick={self.pick_xyz} -> drop={self.drop_xyz}'
        )

        while rclpy.ok():
            self._cycle_count += 1
            self._last_feedback_status = None
            self._last_feedback_log_time = 0.0

            goal = PickAndPlace.Goal()
            goal.pick_pose = make_pose(*self.pick_xyz)
            goal.drop_pose = make_pose(*self.drop_xyz)

            self.get_logger().info(f'=== Starting Cycle {self._cycle_count} ===')
            send_future = self._client.send_goal_async(
                goal, feedback_callback=self._on_feedback
            )
            while rclpy.ok() and not send_future.done():
                rclpy.spin_once(self, timeout_sec=0.1)

            if not rclpy.ok():
                break

            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(
                    f'[Cycle {self._cycle_count}] Goal rejected by server; retrying after delay.'
                )
                self._active_goal_handle = None
            else:
                self._active_goal_handle = goal_handle
                result_future = goal_handle.get_result_async()
                while rclpy.ok() and not result_future.done():
                    rclpy.spin_once(self, timeout_sec=0.1)

                if not rclpy.ok():
                    break

                wrapped = result_future.result()
                self._active_goal_handle = None
                if wrapped is not None and wrapped.result.success:
                    self.get_logger().info(
                        f'=== Cycle {self._cycle_count} SUCCEEDED ==='
                    )
                else:
                    self.get_logger().warning(
                        f'=== Cycle {self._cycle_count} FAILED / ABORTED ==='
                    )

            # Pause between cycles
            end_wait = time.monotonic() + self.cycle_delay_sec
            while rclpy.ok() and time.monotonic() < end_wait:
                rclpy.spin_once(self, timeout_sec=0.1)

    def cancel_active_goal(self) -> None:
        if self._active_goal_handle is not None:
            try:
                self.get_logger().info('Canceling active pick-and-place goal...')
                cancel_future = self._active_goal_handle.cancel_goal_async()
                end_t = time.monotonic() + 1.0
                while not cancel_future.done() and time.monotonic() < end_t:
                    rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickAndPlaceAutoClient()
    try:
        node.run_loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().info('Stop requested. Shutting down autonomous loop.')
        node.cancel_active_goal()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
