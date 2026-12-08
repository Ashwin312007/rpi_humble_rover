#!/usr/bin/env python3
"""Automated end-to-end verification of rpi_bot Gazebo simulation, TF tree, EKF, and Nav2."""

import math
import sys
import time

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
import tf2_ros


TARGET_X = 1.8
TARGET_Y = 1.2
TARGET_YAW = 0.0
MAX_POSITION_DRIFT_M = 0.02
MAX_YAW_DRIFT_RAD = 0.02
MAX_GOAL_ERROR_M = 0.40


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class Nav2SimVerifier(Node):
    """Runs sequential health, TF, drift, actuation, and NavigateToPose checks."""

    def __init__(self) -> None:
        super().__init__(
            'verify_nav2_sim',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.clock_times = []
        self.latest_odom = None
        self.latest_map = None
        self.latest_gt_pose = None
        self.tf_history = {}

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.list_controllers_client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(TFMessage, '/ground_truth/tf', self._on_ground_truth, 10)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 50)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)

    def _on_clock(self, msg: Clock) -> None:
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_times.append(t)

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

    def _on_ground_truth(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == 'rpi_bot' or tf.child_frame_id.endswith('/rpi_bot'):
                self.latest_gt_pose = (
                    tf.transform.translation.x,
                    tf.transform.translation.y,
                    yaw_from_quaternion(tf.transform.rotation),
                )

    def _on_tf(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            self.tf_history.setdefault(key, []).append(stamp)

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

    def check_tf_and_uniqueness(self) -> None:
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
            description='/ground_truth/tf',
        )

        # Ensure expected TF broadcasters are present and ros_gz_bridge is not polluting /tf.
        # Note: diff_drive_controller, icp_odometry, and rgbd_odometry instantiate a
        # TransformBroadcaster handle even when enable_odom_tf/publish_tf is false.
        tf_pubs = self.get_publishers_info_by_topic('/tf')
        pub_names = sorted({info.node_name for info in tf_pubs})
        expected = {'ekf_filter_node', 'rtabmap'}
        missing = sorted(expected.difference(pub_names))
        if missing:
            raise RuntimeError(f'Missing expected /tf broadcasters: {missing} (all={pub_names})')
        if 'ros_gz_bridge' in pub_names:
            raise RuntimeError(f'Unexpected ros_gz_bridge publisher on /tf (all={pub_names})')

        # Collect 1s of sim TF stamps and verify monotonic timestamps for both dynamic edges.
        self.tf_history.clear()
        self.sleep_sim(1.0, timeout_wall_s=15.0)
        for edge in (('odom', 'base_footprint'), ('map', 'odom')):
            stamps = self.tf_history.get(edge, [])
            if not stamps:
                raise RuntimeError(f'No TF messages observed for {edge[0]} -> {edge[1]} during uniqueness window')
            for prev_t, cur_t in zip(stamps, stamps[1:]):
                if cur_t < prev_t:
                    raise RuntimeError(
                        f'Non-monotonic TF timestamps for {edge[0]} -> {edge[1]} ({prev_t:.3f} -> {cur_t:.3f}); '
                        'possible duplicate broadcaster'
                    )
        self.get_logger().info(f'[PASS] Unique TF broadcasters confirmed (/tf publishers={pub_names})')

    def check_stationary_drift(self) -> None:
        self.wait_until(lambda: self.latest_odom is not None, timeout_wall_s=10.0, description='/odometry/filtered')
        p0 = self.latest_odom.pose.pose
        x0, y0, yaw0 = p0.position.x, p0.position.y, yaw_from_quaternion(p0.orientation)

        self.sleep_sim(3.0, timeout_wall_s=30.0)

        p1 = self.latest_odom.pose.pose
        x1, y1, yaw1 = p1.position.x, p1.position.y, yaw_from_quaternion(p1.orientation)
        pos_drift = math.hypot(x1 - x0, y1 - y0)
        yaw_drift = abs(normalize_angle(yaw1 - yaw0))

        if pos_drift >= MAX_POSITION_DRIFT_M or yaw_drift >= MAX_YAW_DRIFT_RAD:
            raise RuntimeError(
                f'Stationary drift exceeded limit: pos={pos_drift:.4f}m (limit {MAX_POSITION_DRIFT_M}), '
                f'yaw={yaw_drift:.4f}rad (limit {MAX_YAW_DRIFT_RAD})'
            )
        self.get_logger().info(
            f'[PASS] 3s stationary drift: pos={pos_drift:.4f}m, yaw={yaw_drift:.4f}rad'
        )

    def check_in_place_rotation(self) -> None:
        p0 = self.latest_odom.pose.pose
        yaw0 = yaw_from_quaternion(p0.orientation)

        cmd = TwistStamped()
        cmd.header.frame_id = 'base_footprint'
        cmd.twist.angular.z = 0.6

        start_sim = self.sim_time_sec()
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and (self.sim_time_sec() - start_sim) < 1.5:
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.cmd_vel_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)

        stop_cmd = TwistStamped()
        stop_cmd.header.frame_id = 'base_footprint'
        for _ in range(10):
            stop_cmd.header.stamp = self.get_clock().now().to_msg()
            self.cmd_vel_pub.publish(stop_cmd)
            rclpy.spin_once(self, timeout_sec=0.05)

        self.sleep_sim(0.5, timeout_wall_s=10.0)
        yaw1 = yaw_from_quaternion(self.latest_odom.pose.pose.orientation)
        delta_yaw = abs(normalize_angle(yaw1 - yaw0))
        if delta_yaw < 0.25:
            raise RuntimeError(f'In-place rotation did not turn enough: delta_yaw={delta_yaw:.3f}rad')
        self.get_logger().info(f'[PASS] Brief in-place rotation observed: delta_yaw={delta_yaw:.3f}rad')

    def check_navigate_to_pose(self) -> None:
        self.wait_until(
            lambda: self.nav_client.wait_for_server(timeout_sec=0.1),
            timeout_wall_s=45.0,
            description='navigate_to_pose action server',
        )

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = TARGET_X
        goal.pose.pose.position.y = TARGET_Y
        goal.pose.pose.orientation.z = math.sin(TARGET_YAW / 2.0)
        goal.pose.pose.orientation.w = math.cos(TARGET_YAW / 2.0)

        self.get_logger().info(f'Sending NavigateToPose goal ({TARGET_X:.2f}, {TARGET_Y:.2f}, {TARGET_YAW:.2f})...')
        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=15.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('NavigateToPose goal was rejected by bt_navigator')

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

        if not result_future.done():
            raise RuntimeError('NavigateToPose goal timed out after 90s')

        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'NavigateToPose failed with action status={result.status}')

        self.sleep_sim(0.3, timeout_wall_s=10.0)
        if self.latest_gt_pose is None:
            raise RuntimeError('No /ground_truth/tf pose received after goal completion')

        gt_x, gt_y, gt_yaw = self.latest_gt_pose
        err = math.hypot(gt_x - TARGET_X, gt_y - TARGET_Y)
        if err > MAX_GOAL_ERROR_M:
            raise RuntimeError(
                f'Ground-truth pose ({gt_x:.3f}, {gt_y:.3f}, {gt_yaw:.3f}) is {err:.3f}m from target '
                f'({TARGET_X:.2f}, {TARGET_Y:.2f}) > {MAX_GOAL_ERROR_M:.2f}m'
            )
        self.get_logger().info(
            f'[PASS] NavigateToPose SUCCEEDED; ground truth=({gt_x:.3f}, {gt_y:.3f}, {gt_yaw:.3f}), '
            f'error={err:.3f}m'
        )

    def run_all(self) -> int:
        try:
            self.check_clock()
            self.check_controllers()
            self.check_tf_and_uniqueness()
            self.check_stationary_drift()
            self.check_in_place_rotation()
            self.check_navigate_to_pose()
            self.get_logger().info('[ALL CHECKS PASSED]')
            return 0
        except Exception as exc:
            self.get_logger().error(f'[FAIL] {exc}')
            return 1


def main() -> int:
    rclpy.init()
    node = Nav2SimVerifier()
    try:
        return node.run_all()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
