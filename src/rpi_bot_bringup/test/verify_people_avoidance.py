#!/usr/bin/env python3
"""Automated verification of dynamic walking-person avoidance with MPPI, /camera/cloud, and CollisionMonitor."""

import math
import sys
import time

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import tf2_ros


TARGET_X = 1.8
TARGET_Y = 1.2
TARGET_YAW = 0.0
ROBOT_RADIUS_M = 0.31
PEDESTRIAN_RADIUS_M = 0.22
MIN_SEPARATION_M = ROBOT_RADIUS_M + PEDESTRIAN_RADIUS_M
MIN_PED_PATH_LENGTH_M = 0.50
MAX_GOAL_ERROR_M = 0.40


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PeopleAvoidanceVerifier(Node):
    """Verifies 3D depth cloud perception, zero-collision pedestrian avoidance, and NavigateToPose success."""

    def __init__(self) -> None:
        super().__init__(
            'verify_people_avoidance',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.clock_times = []
        self.latest_odom = None
        self.latest_map = None
        self.latest_gt_pose = None
        self.latest_ped_pose = None
        self.cloud_msg_count = 0
        self.latest_cloud_points = 0

        self.nav_active = False
        self.min_separation_m = float('inf')
        self.ped_nav_path_length_m = 0.0
        self._prev_ped_xy = None
        self.slowdown_events = 0
        self.stop_events = 0
        self.cmd_vel_count = 0
        self.latest_cmd_vel = (0.0, 0.0)
        self.latest_cm_state = 'NONE'

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.list_controllers_client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )
        self.lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in ('controller_server', 'planner_server', 'bt_navigator', 'collision_monitor')
        }
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(TFMessage, '/ground_truth/tf', self._on_ground_truth, 20)
        self.create_subscription(TFMessage, '/ground_truth/pedestrian_tf', self._on_ped_gt, 20)
        self.create_subscription(
            CollisionMonitorState, '/collision_monitor_state', self._on_cm_state, 20
        )
        self.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd_vel, 20)

        # BEST_EFFORT accepts both RELIABLE and BEST_EFFORT PointCloud2 publishers.
        cloud_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, '/camera/cloud', self._on_cloud, cloud_qos)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)

    def _on_clock(self, msg: Clock) -> None:
        self.clock_times.append(msg.clock.sec + msg.clock.nanosec * 1e-9)

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

    def _on_cloud(self, msg: PointCloud2) -> None:
        n_pts = int(msg.width) * int(msg.height)
        if n_pts > 0 and len(msg.data) > 0:
            self.cloud_msg_count += 1
            self.latest_cloud_points = n_pts

    def _on_cm_state(self, msg: CollisionMonitorState) -> None:
        if not self.nav_active:
            return
        if msg.action_type == CollisionMonitorState.SLOWDOWN:
            self.slowdown_events += 1
            self.latest_cm_state = f'SLOW({msg.polygon_name})'
        elif msg.action_type == CollisionMonitorState.STOP:
            self.stop_events += 1
            self.latest_cm_state = f'STOP({msg.polygon_name})'
        else:
            self.latest_cm_state = 'NONE'

    def _on_cmd_vel(self, msg: TwistStamped) -> None:
        if self.nav_active:
            self.cmd_vel_count += 1
            self.latest_cmd_vel = (msg.twist.linear.x, msg.twist.angular.z)

    def _update_separation(self) -> None:
        if self.nav_active and self.latest_gt_pose is not None and self.latest_ped_pose is not None:
            dist = math.hypot(
                self.latest_gt_pose[0] - self.latest_ped_pose[0],
                self.latest_gt_pose[1] - self.latest_ped_pose[1],
            )
            if dist < self.min_separation_m:
                self.min_separation_m = dist

    def _on_ground_truth(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == 'rpi_bot' or tf.child_frame_id.endswith('/rpi_bot'):
                self.latest_gt_pose = (
                    tf.transform.translation.x,
                    tf.transform.translation.y,
                    yaw_from_quaternion(tf.transform.rotation),
                )
                self._update_separation()

    def _on_ped_gt(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == 'pedestrian_1' or tf.child_frame_id.endswith('/pedestrian_1'):
                px = tf.transform.translation.x
                py = tf.transform.translation.y
                self.latest_ped_pose = (px, py, yaw_from_quaternion(tf.transform.rotation))
                if self.nav_active:
                    if self._prev_ped_xy is not None:
                        self.ped_nav_path_length_m += math.hypot(
                            px - self._prev_ped_xy[0], py - self._prev_ped_xy[1]
                        )
                    self._prev_ped_xy = (px, py)
                self._update_separation()

    def sim_time_sec(self) -> float:
        return self.clock_times[-1] if self.clock_times else 0.0

    def wait_until(self, predicate, timeout_wall_s: float, description: str) -> None:
        deadline = time.monotonic() + timeout_wall_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f'Timed out after {timeout_wall_s:.1f}s waiting for: {description}')

    def sleep_sim(self, duration_sim_s: float, timeout_wall_s: float = 30.0) -> None:
        start_sim = self.sim_time_sec()
        deadline = time.monotonic() + timeout_wall_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.sim_time_sec() - start_sim) >= duration_sim_s:
                return
        raise RuntimeError(
            f'Timed out waiting {duration_sim_s:.1f}s of sim time (wall timeout {timeout_wall_s:.1f}s)'
        )

    def check_clock(self) -> None:
        self.wait_until(
            lambda: len(self.clock_times) >= 2 and self.clock_times[-1] > self.clock_times[0],
            timeout_wall_s=25.0,
            description='advancing /clock messages',
        )
        self.get_logger().info(f'[PASS] /clock advancing (t={self.sim_time_sec():.2f}s)')

    def check_controllers(self) -> None:
        self.wait_until(
            lambda: self.list_controllers_client.service_is_ready(),
            timeout_wall_s=30.0,
            description='/controller_manager/list_controllers service',
        )
        deadline = time.monotonic() + 30.0
        required = {'joint_state_broadcaster', 'diff_drive_controller'}
        while time.monotonic() < deadline:
            future = self.list_controllers_client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                states = {c.name: c.state for c in future.result().controller}
                if all(states.get(name) == 'active' for name in required):
                    self.get_logger().info(f'[PASS] Active controllers: {states}')
                    return
            rclpy.spin_once(self, timeout_sec=0.2)
        raise RuntimeError(f'Controllers not active within timeout: required {sorted(required)}')

    def check_tf_and_sensors(self) -> None:
        def tf_ready() -> bool:
            try:
                self.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
                return True
            except tf2_ros.TransformException:
                return False

        self.wait_until(tf_ready, timeout_wall_s=30.0, description='map->odom and odom->base_footprint TF')
        self.wait_until(lambda: self.latest_odom is not None, timeout_wall_s=15.0, description='/odometry/filtered')
        self.wait_until(lambda: self.latest_map is not None, timeout_wall_s=25.0, description='/map')
        self.wait_until(
            lambda: self.latest_gt_pose is not None,
            timeout_wall_s=15.0,
            description='/ground_truth/tf (rpi_bot)',
        )
        self.wait_until(
            lambda: self.latest_ped_pose is not None,
            timeout_wall_s=15.0,
            description='/ground_truth/pedestrian_tf (pedestrian_1)',
        )
        self.wait_until(
            lambda: self.cloud_msg_count >= 2,
            timeout_wall_s=20.0,
            description='non-empty /camera/cloud PointCloud2 messages',
        )
        self.get_logger().info(
            f'[PASS] TF, ground truth, and /camera/cloud active (points={self.latest_cloud_points})'
        )

    def check_nav2_active(self) -> None:
        deadline = time.monotonic() + 45.0
        while time.monotonic() < deadline:
            all_active = True
            for client in self.lifecycle_clients.values():
                if not client.service_is_ready():
                    all_active = False
                    break
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
                if not (future.done() and future.result() is not None
                        and future.result().current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE):
                    all_active = False
                    break
            if all_active:
                self.get_logger().info('[PASS] Nav2 lifecycle nodes active')
                return
            rclpy.spin_once(self, timeout_sec=0.2)
        raise RuntimeError('Nav2 lifecycle nodes did not become active within timeout')

    def check_people_avoidance_navigation(self) -> None:
        self.check_nav2_active()
        self.wait_until(
            lambda: self.nav_client.wait_for_server(timeout_sec=0.1),
            timeout_wall_s=20.0,
            description='navigate_to_pose action server',
        )

        self.min_separation_m = float('inf')
        self.ped_nav_path_length_m = 0.0
        self._prev_ped_xy = self.latest_ped_pose[:2]
        self.slowdown_events = 0
        self.stop_events = 0
        self.cmd_vel_count = 0
        self.nav_active = True

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = TARGET_X
        goal.pose.pose.position.y = TARGET_Y
        goal.pose.pose.orientation.z = math.sin(TARGET_YAW / 2.0)
        goal.pose.pose.orientation.w = math.cos(TARGET_YAW / 2.0)

        self.get_logger().info(
            f'Sending NavigateToPose goal ({TARGET_X:.2f}, {TARGET_Y:.2f}, {TARGET_YAW:.2f}) '
            f'with pedestrian_1 at ({self.latest_ped_pose[0]:.2f}, {self.latest_ped_pose[1]:.2f})...'
        )
        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=15.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.nav_active = False
            raise RuntimeError('NavigateToPose goal was rejected by bt_navigator')

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + 120.0
        last_log = time.monotonic()
        while time.monotonic() < deadline and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if (now - last_log) >= 2.0 and self.latest_gt_pose and self.latest_ped_pose:
                rx, ry, ryaw = self.latest_gt_pose
                px, py, _ = self.latest_ped_pose
                dist = math.hypot(rx - px, ry - py)
                vx, wz = self.latest_cmd_vel
                self.get_logger().info(
                    f'[PROGRESS] robot=({rx:.2f},{ry:.2f},{ryaw:.2f}) '
                    f'ped=({px:.2f},{py:.2f}) dist={dist:.2f}m '
                    f'cmd=({vx:.2f},{wz:.2f}) cm={self.latest_cm_state}'
                )
                last_log = now

        self.nav_active = False

        if not result_future.done():
            raise RuntimeError('NavigateToPose goal timed out after 120s')

        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'NavigateToPose failed with action status={result.status}')

        self.sleep_sim(0.3, timeout_wall_s=10.0)
        gt_x, gt_y, gt_yaw = self.latest_gt_pose
        err = math.hypot(gt_x - TARGET_X, gt_y - TARGET_Y)

        if self.ped_nav_path_length_m <= MIN_PED_PATH_LENGTH_M:
            raise RuntimeError(
                f'pedestrian_1 moved only {self.ped_nav_path_length_m:.3f}m during navigation '
                f'(required > {MIN_PED_PATH_LENGTH_M:.2f}m)'
            )

        if self.min_separation_m <= MIN_SEPARATION_M:
            raise RuntimeError(
                f'Collision with pedestrian_1 detected! min center-to-center distance={self.min_separation_m:.3f}m '
                f'<= {MIN_SEPARATION_M:.2f}m (robot_radius={ROBOT_RADIUS_M} + ped_radius={PEDESTRIAN_RADIUS_M})'
            )

        if err > MAX_GOAL_ERROR_M:
            raise RuntimeError(
                f'Ground-truth pose ({gt_x:.3f}, {gt_y:.3f}, {gt_yaw:.3f}) is {err:.3f}m from target '
                f'({TARGET_X:.2f}, {TARGET_Y:.2f}) > {MAX_GOAL_ERROR_M:.2f}m'
            )

        self.get_logger().info(
            f'[PASS] Dynamic avoidance SUCCEEDED; goal=({gt_x:.3f}, {gt_y:.3f}, {gt_yaw:.3f}), '
            f'goal_err={err:.3f}m, min_separation={self.min_separation_m:.3f}m (> {MIN_SEPARATION_M:.2f}m), '
            f'ped_path={self.ped_nav_path_length_m:.2f}m, cm_slow={self.slowdown_events}, '
            f'cm_stop={self.stop_events}, cmd_vel_msgs={self.cmd_vel_count}'
        )

    def run_all(self) -> int:
        try:
            self.check_clock()
            self.check_controllers()
            self.check_tf_and_sensors()
            self.check_people_avoidance_navigation()
            self.get_logger().info('[ALL PEOPLE AVOIDANCE CHECKS PASSED]')
            return 0
        except Exception as exc:
            self.get_logger().error(f'[FAIL] {exc}')
            return 1


def main() -> int:
    rclpy.init()
    node = PeopleAvoidanceVerifier()
    try:
        return node.run_all()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
