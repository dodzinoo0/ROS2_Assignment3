"""ROS 2 Action Server for Autonomous Pick-and-Place using FK & Analytical IK.

Action interface : /pick_and_place (arm_interfaces/action/PickAndPlace)
Subscribes       : /joint_states (sensor_msgs/msg/JointState)
Publishes        : /arm_controller/joint_trajectory (trajectory_msgs/msg/JointTrajectory)
                   /gripper_controller/command (std_msgs/msg/Float64)
"""

import threading
import time
from typing import Dict, List, Sequence

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_interfaces.action import PickAndPlace
from arm_controller.kinematics import (
    JOINT_NAMES,
    euclidean_distance_mm,
    forward_kinematics,
    inverse_kinematics,
)

STATUS_MOVING_TO_OBJECT = 0
STATUS_GRIPPING_OBJECT = 1
STATUS_MOVING_OBJECT = 2
STATUS_DROPPING_OBJECT = 3


class PickAndPlaceServer(Node):
    """Autonomous pick-and-place ROS 2 Action Server."""

    def __init__(self) -> None:
        super().__init__('pick_and_place_server')

        self.declare_parameter('arrival_tolerance_mm', 15)
        self.declare_parameter('move_duration_sec', 3.0)
        self.declare_parameter('move_timeout_sec', 15.0)
        self.declare_parameter('gripper_wait_sec', 1.5)
        self.declare_parameter('feedback_rate_hz', 10.0)

        self.arrival_tolerance_mm = int(self.get_parameter('arrival_tolerance_mm').value)
        self.move_duration_sec = float(self.get_parameter('move_duration_sec').value)
        self.move_timeout_sec = float(self.get_parameter('move_timeout_sec').value)
        self.gripper_wait_sec = float(self.get_parameter('gripper_wait_sec').value)
        self.feedback_rate_hz = float(self.get_parameter('feedback_rate_hz').value)

        self._cb_group = ReentrantCallbackGroup()
        self._js_lock = threading.Lock()
        self._current_joints: Dict[str, float] = {name: 0.0 for name in JOINT_NAMES}
        self._joint_states_received = False

        self._traj_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
        )
        self._gripper_pub = self.create_publisher(
            Float64,
            '/gripper_controller/command',
            10,
        )
        self._js_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            10,
            callback_group=self._cb_group,
        )

        self._action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            'pick_and_place_server ready on /pick_and_place '
            f'(tolerance={self.arrival_tolerance_mm} mm, move_duration={self.move_duration_sec} s)'
        )

    def _on_joint_state(self, msg: JointState) -> None:
        with self._js_lock:
            for name, pos in zip(msg.name, msg.position):
                if name in self._current_joints:
                    self._current_joints[name] = float(pos)
            self._joint_states_received = True

    def _get_current_joint_list(self) -> List[float]:
        with self._js_lock:
            return [self._current_joints[name] for name in JOINT_NAMES]

    def _get_current_ee_position(self) -> tuple:
        return forward_kinematics(self._get_current_joint_list())

    def _goal_callback(self, goal_request: PickAndPlace.Goal) -> GoalResponse:
        p = goal_request.pick_pose.position
        d = goal_request.drop_pose.position
        self.get_logger().info(
            f'Received PickAndPlace goal: '
            f'pick=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}), '
            f'drop=({d.x:.3f}, {d.y:.3f}, {d.z:.3f})'
        )
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Cancel request received for /pick_and_place.')
        return CancelResponse.ACCEPT

    def _publish_trajectory(self, target_joints: Sequence[float], duration_sec: float) -> None:
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = list(JOINT_NAMES)

        pt = JointTrajectoryPoint()
        pt.positions = [float(q) for q in target_joints]
        sec = int(duration_sec)
        nanosec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nanosec)

        traj.points = [pt]
        self._traj_pub.publish(traj)

    def _publish_gripper(self, closed: bool) -> None:
        msg = Float64()
        msg.data = 1.0 if closed else 0.0
        self._gripper_pub.publish(msg)

    def _publish_feedback(self, goal_handle, status: int, distance_mm: int) -> None:
        fb = PickAndPlace.Feedback()
        fb.status = int(status)
        fb.distance = int(distance_mm)
        goal_handle.publish_feedback(fb)

    def _move_to_target(
        self,
        goal_handle,
        target_xyz: Sequence[float],
        target_joints: Sequence[float],
        status_code: int,
        phase_label: str,
    ) -> str:
        """Command arm to target_joints and stream FK distance feedback until arrival.
        Returns 'arrived', 'canceled', or 'timeout'."""
        self.get_logger().info(
            f'[Status {status_code}] {phase_label}: '
            f'target=({target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f}), '
            f'joints={[round(q, 3) for q in target_joints]}'
        )
        self._publish_trajectory(target_joints, self.move_duration_sec)

        period = 1.0 / max(1.0, self.feedback_rate_hz)
        start_t = time.monotonic()
        settled_ticks = 0

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return 'canceled'

            ee_pos = self._get_current_ee_position()
            dist_mm = euclidean_distance_mm(ee_pos, target_xyz)
            self._publish_feedback(goal_handle, status_code, dist_mm)

            if dist_mm <= self.arrival_tolerance_mm:
                settled_ticks += 1
                if settled_ticks >= 3:
                    self.get_logger().info(
                        f'[Status {status_code}] Reached {phase_label} '
                        f'(distance={dist_mm} mm <= {self.arrival_tolerance_mm} mm).'
                    )
                    return 'arrived'
            else:
                settled_ticks = 0

            if (time.monotonic() - start_t) > self.move_timeout_sec:
                self.get_logger().error(
                    f'[Status {status_code}] Timeout waiting to reach {phase_label} '
                    f'(remaining distance={dist_mm} mm).'
                )
                return 'timeout'

            time.sleep(period)

        return 'canceled'

    def _actuate_gripper(
        self,
        goal_handle,
        closed: bool,
        status_code: int,
        phase_label: str,
    ) -> bool:
        """Open or close gripper, publish feedback (distance=0), and wait."""
        self.get_logger().info(f'[Status {status_code}] {phase_label}...')
        self._publish_gripper(closed=closed)

        period = 1.0 / max(1.0, self.feedback_rate_hz)
        start_t = time.monotonic()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            self._publish_feedback(goal_handle, status_code, 0)
            if (time.monotonic() - start_t) >= self.gripper_wait_sec:
                return True
            time.sleep(period)
        return False

    def _execute_callback(self, goal_handle) -> PickAndPlace.Result:
        result = PickAndPlace.Result()
        result.success = False

        pick_p = goal_handle.request.pick_pose.position
        drop_p = goal_handle.request.drop_pose.position
        pick_xyz = (float(pick_p.x), float(pick_p.y), float(pick_p.z))
        drop_xyz = (float(drop_p.x), float(drop_p.y), float(drop_p.z))

        # Solve IK for both pick and drop poses upfront so unreachable goals abort cleanly
        current_q = self._get_current_joint_list()
        pick_joints = inverse_kinematics(pick_xyz, current_joints=current_q)
        if pick_joints is None:
            self.get_logger().error(
                f'Pick pose {pick_xyz} is UNREACHABLE (outside workspace or joint limits). '
                'Aborting goal with success=False.'
            )
            goal_handle.abort()
            return result

        drop_joints = inverse_kinematics(drop_xyz, current_joints=pick_joints)
        if drop_joints is None:
            self.get_logger().error(
                f'Drop pose {drop_xyz} is UNREACHABLE (outside workspace or joint limits). '
                'Aborting goal with success=False.'
            )
            goal_handle.abort()
            return result

        # Ensure gripper starts open before approaching pick pose
        self._publish_gripper(closed=False)

        # --- Status 0: Moving to object (pick_pose) ---
        outcome = self._move_to_target(
            goal_handle,
            pick_xyz,
            pick_joints,
            STATUS_MOVING_TO_OBJECT,
            'Moving to pick_pose',
        )
        if outcome == 'canceled':
            goal_handle.canceled()
            return result
        if outcome != 'arrived':
            goal_handle.abort()
            return result

        # --- Status 1: Gripping the object ---
        if not self._actuate_gripper(
            goal_handle,
            closed=True,
            status_code=STATUS_GRIPPING_OBJECT,
            phase_label='Closing gripper to grip object',
        ):
            goal_handle.canceled()
            return result

        # --- Status 2: Moving the object (drop_pose) ---
        outcome = self._move_to_target(
            goal_handle,
            drop_xyz,
            drop_joints,
            STATUS_MOVING_OBJECT,
            'Moving to drop_pose',
        )
        if outcome == 'canceled':
            goal_handle.canceled()
            return result
        if outcome != 'arrived':
            goal_handle.abort()
            return result

        # --- Status 3: Dropping the object ---
        if not self._actuate_gripper(
            goal_handle,
            closed=False,
            status_code=STATUS_DROPPING_OBJECT,
            phase_label='Opening gripper to release object',
        ):
            goal_handle.canceled()
            return result

        # --- Done ---
        result.success = True
        goal_handle.succeed()
        self.get_logger().info('Pick-and-place sequence completed successfully (success=True).')
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
