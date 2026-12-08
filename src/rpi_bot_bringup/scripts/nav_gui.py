#!/usr/bin/env python3
"""Interactive PyQt5 GUI for Rpi_bot: load/save maps, view robot & scan, and click-to-navigate."""

import math
import os
import signal
import sys
import threading
import time
from typing import List, Optional, Tuple

import numpy as np
import yaml

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QPolygonF,
)
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QRadioButton,
    QSlider,
    QSplitter,
    QStatusBar,
    QVBoxLayout,
    QWidget,
)

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rtabmap_msgs.srv import LoadDatabase, PublishMap
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
import tf2_ros


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Compute yaw (rad) from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Convert yaw (rad) to (x, y, z, w) quaternion."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def load_yaml_pgm_map(yaml_path: str) -> OccupancyGrid:
    """Load a standard ROS nav2_map_server YAML + PGM/PNG image into an OccupancyGrid."""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)

    image_rel = meta['image']
    image_path = (
        image_rel
        if os.path.isabs(image_rel)
        else os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_rel)
    )
    resolution = float(meta['resolution'])
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    negate = int(meta.get('negate', 0))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))

    qimg = QImage(image_path)
    if qimg.isNull():
        raise RuntimeError(f'Failed to load map image: {image_path}')
    qimg = qimg.convertToFormat(QImage.Format_Grayscale8)

    width = qimg.width()
    height = qimg.height()
    ptr = qimg.bits()
    ptr.setsize(qimg.byteCount())
    arr = np.frombuffer(ptr, dtype=np.uint8).reshape((height, qimg.bytesPerLine()))[:, :width]

    # ROS OccupancyGrid row 0 is bottom of image, so flip vertically.
    arr_flipped = np.flipud(arr).astype(np.float32) / 255.0
    occ_prob = arr_flipped if negate else (1.0 - arr_flipped)

    grid_data = np.full((height, width), -1, dtype=np.int8)
    grid_data[occ_prob > occupied_thresh] = 100
    grid_data[occ_prob < free_thresh] = 0

    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = resolution
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = float(origin[0])
    msg.info.origin.position.y = float(origin[1])
    msg.info.origin.position.z = 0.0
    qx, qy, qz, qw = quaternion_from_yaw(float(origin[2]) if len(origin) > 2 else 0.0)
    msg.info.origin.orientation.x = qx
    msg.info.origin.orientation.y = qy
    msg.info.origin.orientation.z = qz
    msg.info.origin.orientation.w = qw
    msg.data = grid_data.flatten().tolist()
    return msg


def save_occupancy_grid_to_yaml_pgm(grid: OccupancyGrid, yaml_path: str) -> str:
    """Save an OccupancyGrid to a standard ROS YAML + PGM pair."""
    base, _ = os.path.splitext(yaml_path)
    yaml_out = base + '.yaml'
    pgm_out = base + '.pgm'

    w = grid.info.width
    h = grid.info.height
    data = np.array(grid.data, dtype=np.int16).reshape((h, w))

    img = np.full((h, w), 205, dtype=np.uint8)
    img[data == 0] = 254
    img[data >= 50] = 0
    # Flip vertically because PGM top row corresponds to max Y.
    img = np.flipud(img)

    with open(pgm_out, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
        f.write(img.tobytes())

    yaw = yaw_from_quaternion(
        grid.info.origin.orientation.x,
        grid.info.origin.orientation.y,
        grid.info.origin.orientation.z,
        grid.info.origin.orientation.w,
    )
    meta = {
        'image': os.path.basename(pgm_out),
        'mode': 'trinary',
        'resolution': float(grid.info.resolution),
        'origin': [
            float(grid.info.origin.position.x),
            float(grid.info.origin.position.y),
            float(yaw),
        ],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    with open(yaml_out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    return yaml_out


class RosBridgeNode(Node):
    """ROS 2 node bridging map, TF/odom, scan, path, Nav2 actions, and RTAB-Map services."""

    def __init__(self) -> None:
        super().__init__('rpi_bot_nav_gui')

        self._lock = threading.Lock()
        self.latest_map: Optional[OccupancyGrid] = None
        self.map_seq: int = 0
        self.latest_path: List[Tuple[float, float]] = []
        self.latest_scan_points: List[Tuple[float, float]] = []
        self.latest_odom_pose: Optional[Tuple[float, float, float]] = None
        self.nav_status: str = 'IDLE'
        self.nav_distance_remaining: Optional[float] = None
        self._goal_handle = None

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.path_sub = self.create_subscription(Path, '/plan', self._on_path, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._on_odom, 10
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self._on_scan, sensor_qos)

        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.load_db_client = self.create_client(LoadDatabase, '/rtabmap/load_database')
        self.publish_map_client = self.create_client(PublishMap, '/rtabmap/publish_map')
        self.set_loc_client = self.create_client(Empty, '/rtabmap/set_mode_localization')
        self.set_map_client = self.create_client(Empty, '/rtabmap/set_mode_mapping')
        self.map_server_load_client = self.create_client(LoadMap, '/map_server/load_map')
        self.clear_local_costmap = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )
        self.clear_global_costmap = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        with self._lock:
            self.latest_map = msg
            self.map_seq += 1

    def _on_path(self, msg: Path) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with self._lock:
            self.latest_path = pts

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self.latest_odom_pose = (p.x, p.y, yaw)

    def _on_scan(self, msg: LaserScan) -> None:
        scan_pose = None
        if msg.header.frame_id:
            try:
                tf = self.tf_buffer.lookup_transform(
                    'map', msg.header.frame_id, rclpy.time.Time()
                )
                t = tf.transform.translation
                q = tf.transform.rotation
                scan_pose = (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            except Exception:
                scan_pose = None
        if scan_pose is None:
            scan_pose = self.get_robot_pose()
        if scan_pose is None:
            return
        rx, ry, ryaw = scan_pose
        pts: List[Tuple[float, float]] = []
        step = max(1, len(msg.ranges) // 360)
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            ang = msg.angle_min + i * msg.angle_increment
            if msg.range_min < r < msg.range_max and math.isfinite(r):
                wx = rx + r * math.cos(ryaw + ang)
                wy = ry + r * math.sin(ryaw + ang)
                pts.append((wx, wy))
        with self._lock:
            self.latest_scan_points = pts

    def get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            return (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        except Exception:
            with self._lock:
                return self.latest_odom_pose

    def get_snapshot(self):
        pose = self.get_robot_pose()
        with self._lock:
            return (
                self.latest_map,
                self.map_seq,
                pose,
                list(self.latest_path),
                list(self.latest_scan_points),
                self.nav_status,
                self.nav_distance_remaining,
                self.nav_client.server_is_ready(),
            )

    def publish_loaded_map(self, grid: OccupancyGrid) -> None:
        grid.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            self.latest_map = grid
            self.map_seq += 1
        self.map_pub.publish(grid)

    def send_goal(self, x: float, y: float, yaw: float) -> Tuple[bool, str]:
        if not self.nav_client.server_is_ready():
            return (False, 'Nav2 /navigate_to_pose action server is not ready.')

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = RosTime(sec=0, nanosec=0)
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        with self._lock:
            self.nav_status = 'SENDING...'
            self.nav_distance_remaining = None

        future = self.nav_client.send_goal_async(goal, feedback_callback=self._on_nav_feedback)
        future.add_done_callback(self._on_goal_response)
        return (True, f'Goal sent: ({x:.2f}, {y:.2f}), yaw={math.degrees(yaw):.1f}°')

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            with self._lock:
                self.nav_status = 'REJECTED'
            return
        with self._lock:
            self._goal_handle = goal_handle
            self.nav_status = 'NAVIGATING'
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._on_nav_result)

    def _on_nav_feedback(self, feedback_msg) -> None:
        dist = feedback_msg.feedback.distance_remaining
        with self._lock:
            self.nav_distance_remaining = float(dist)

    def _on_nav_result(self, future) -> None:
        result = future.result()
        status_code = result.status if result else -1
        # action_msgs/GoalStatus: 4=SUCCEEDED, 5=CANCELED, 6=ABORTED
        label = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(status_code, f'DONE({status_code})')
        with self._lock:
            self.nav_status = label
            self._goal_handle = None
            if status_code == 4:
                self.nav_distance_remaining = 0.0

    def cancel_goal(self) -> str:
        with self._lock:
            gh = self._goal_handle
        if gh is None:
            return 'No active goal to cancel.'
        gh.cancel_goal_async()
        with self._lock:
            self.nav_status = 'CANCELING...'
        return 'Cancel requested.'

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = RosTime(sec=0, nanosec=0)
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.initialpose_pub.publish(msg)

    def publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(msg)

    def load_rtabmap_database(self, db_path: str) -> Tuple[bool, str]:
        if not self.load_db_client.service_is_ready():
            return (False, '/rtabmap/load_database service is not available (is RTAB-Map running?).')
        req = LoadDatabase.Request()
        req.database_path = db_path
        req.clear = False
        future = self.load_db_client.call_async(req)

        def _after_load(_):
            if self.publish_map_client.service_is_ready():
                pub_req = PublishMap.Request()
                pub_req.global_map = True
                pub_req.optimized = True
                pub_req.graph_only = False
                self.publish_map_client.call_async(pub_req)

        future.add_done_callback(_after_load)
        return (True, f'Requested RTAB-Map to load database: {db_path}')

    def set_rtabmap_mode(self, localization: bool) -> Tuple[bool, str]:
        client = self.set_loc_client if localization else self.set_map_client
        name = 'localization' if localization else 'mapping'
        if not client.service_is_ready():
            return (False, f'/rtabmap/set_mode_{name} service is not ready.')
        client.call_async(Empty.Request())
        return (True, f'Switched RTAB-Map to {name} mode.')

    def clear_costmaps(self) -> str:
        called = []
        for name, client in [('local', self.clear_local_costmap), ('global', self.clear_global_costmap)]:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
                called.append(name)
        return f'Cleared costmaps: {", ".join(called)}' if called else 'Costmap clear services not ready.'


class MapCanvas(QWidget):
    """Interactive 2D OccupancyGrid canvas with pan/zoom and click-and-drag pose selection."""

    pose_selected = pyqtSignal(float, float, float)  # x, y, yaw
    cursor_moved = pyqtSignal(float, float)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setMinimumSize(520, 480)

        self._grid: Optional[OccupancyGrid] = None
        self._map_seq: int = -1
        self._pixmap: Optional[QPixmap] = None
        self._resolution: float = 0.05
        self._origin_x: float = 0.0
        self._origin_y: float = 0.0
        self._map_w: int = 0
        self._map_h: int = 0

        self._scale: float = 2.0  # pixels per grid cell
        self._offset: QPointF = QPointF(0.0, 0.0)
        self._initialized_view: bool = False

        self._robot_pose: Optional[Tuple[float, float, float]] = None
        self._path_pts: List[Tuple[float, float]] = []
        self._scan_pts: List[Tuple[float, float]] = []
        self._goal_pose: Optional[Tuple[float, float, float]] = None
        self._show_scan: bool = True
        self._show_path: bool = True

        self._drag_mode: Optional[str] = None  # 'pose' or 'pan'
        self._pan_last: QPointF = QPointF()
        self._pose_start_world: Optional[Tuple[float, float]] = None
        self._pose_curr_world: Optional[Tuple[float, float]] = None

    def set_overlays(self, show_scan: bool, show_path: bool) -> None:
        self._show_scan = show_scan
        self._show_path = show_path
        self.update()

    def update_state(
        self,
        grid: Optional[OccupancyGrid],
        map_seq: int,
        robot_pose: Optional[Tuple[float, float, float]],
        path_pts: List[Tuple[float, float]],
        scan_pts: List[Tuple[float, float]],
    ) -> None:
        self._robot_pose = robot_pose
        self._path_pts = path_pts
        self._scan_pts = scan_pts
        if grid is not None and map_seq != self._map_seq:
            self._map_seq = map_seq
            self._set_map(grid)
        self.update()

    def set_goal_marker(self, pose: Optional[Tuple[float, float, float]]) -> None:
        self._goal_pose = pose
        self.update()

    def reset_view(self) -> None:
        if self._map_w == 0 or self._map_h == 0:
            return
        sx = self.width() / max(1, self._map_w)
        sy = self.height() / max(1, self._map_h)
        self._scale = max(0.5, min(sx, sy) * 0.9)
        self._offset = QPointF(
            (self.width() - self._map_w * self._scale) * 0.5,
            (self.height() - self._map_h * self._scale) * 0.5,
        )
        self._initialized_view = True
        self.update()

    def _set_map(self, grid: OccupancyGrid) -> None:
        self._grid = grid
        w = grid.info.width
        h = grid.info.height
        if w == 0 or h == 0:
            return
        self._map_w = w
        self._map_h = h
        self._resolution = grid.info.resolution
        self._origin_x = grid.info.origin.position.x
        self._origin_y = grid.info.origin.position.y

        data = np.array(grid.data, dtype=np.int16).reshape((h, w))
        rgb = np.full((h, w, 3), 120, dtype=np.uint8)  # unknown: slate gray
        rgb[data == 0] = [238, 241, 245]  # free: off-white
        rgb[data >= 50] = [30, 35, 42]  # occupied: dark charcoal
        # Flip vertically so +Y points up on screen
        rgb = np.ascontiguousarray(np.flipud(rgb))

        qimg = QImage(rgb.data, w, h, w * 3, QImage.Format_RGB888)
        self._pixmap = QPixmap.fromImage(qimg.copy())

        if not self._initialized_view:
            self.reset_view()

    def world_to_screen(self, wx: float, wy: float) -> QPointF:
        if self._map_w == 0 or self._map_h == 0:
            return QPointF(self.width() * 0.5 + wx * 40.0, self.height() * 0.5 - wy * 40.0)
        gx = (wx - self._origin_x) / self._resolution
        gy = (wy - self._origin_y) / self._resolution
        sx = self._offset.x() + gx * self._scale
        sy = self._offset.y() + (self._map_h - gy) * self._scale
        return QPointF(sx, sy)

    def screen_to_world(self, sx: float, sy: float) -> Tuple[float, float]:
        if self._map_w == 0 or self._map_h == 0:
            return ((sx - self.width() * 0.5) / 40.0, (self.height() * 0.5 - sy) / 40.0)
        gx = (sx - self._offset.x()) / self._scale
        gy = self._map_h - (sy - self._offset.y()) / self._scale
        wx = self._origin_x + gx * self._resolution
        wy = self._origin_y + gy * self._resolution
        return (wx, wy)

    def wheelEvent(self, event) -> None:
        factor = 1.15 if event.angleDelta().y() > 0 else (1.0 / 1.15)
        pos = event.pos()
        old_scale = self._scale
        self._scale = max(0.25, min(30.0, self._scale * factor))
        ratio = self._scale / old_scale
        self._offset = QPointF(
            pos.x() - (pos.x() - self._offset.x()) * ratio,
            pos.y() - (pos.y() - self._offset.y()) * ratio,
        )
        self.update()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag_mode = 'pose'
            self._pose_start_world = self.screen_to_world(event.x(), event.y())
            self._pose_curr_world = self._pose_start_world
            self.update()
        elif event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._drag_mode = 'pan'
            self._pan_last = event.pos()

    def mouseMoveEvent(self, event) -> None:
        wx, wy = self.screen_to_world(event.x(), event.y())
        self.cursor_moved.emit(wx, wy)

        if self._drag_mode == 'pose':
            self._pose_curr_world = (wx, wy)
            self.update()
        elif self._drag_mode == 'pan':
            delta = event.pos() - self._pan_last
            self._offset += delta
            self._pan_last = event.pos()
            self.update()

    def mouseReleaseEvent(self, event) -> None:
        if self._drag_mode == 'pose' and event.button() == Qt.LeftButton:
            if self._pose_start_world is not None:
                sx, sy = self._pose_start_world
                ex, ey = self._pose_curr_world or (sx, sy)
                dist = math.hypot(ex - sx, ey - sy)
                if dist > 0.08:
                    yaw = math.atan2(ey - sy, ex - sx)
                elif self._robot_pose is not None:
                    yaw = math.atan2(sy - self._robot_pose[1], sx - self._robot_pose[0])
                else:
                    yaw = 0.0
                self.pose_selected.emit(sx, sy, yaw)
            self._pose_start_world = None
            self._pose_curr_world = None
            self._drag_mode = None
            self.update()
        elif self._drag_mode == 'pan':
            self._drag_mode = None

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor('#181c22'))

        if self._pixmap is not None:
            target = QRectF(
                self._offset.x(),
                self._offset.y(),
                self._map_w * self._scale,
                self._map_h * self._scale,
            )
            painter.drawPixmap(target, self._pixmap, QRectF(self._pixmap.rect()))
        else:
            painter.setPen(QColor('#9aa4b2'))
            painter.setFont(QFont('Sans', 11))
            painter.drawText(
                self.rect(),
                Qt.AlignCenter,
                'Waiting for /map ...\nLoad a saved .yaml map or .db, or start robot/sim launch.',
            )

        # Origin axes
        origin = self.world_to_screen(0.0, 0.0)
        x_ax = self.world_to_screen(0.4, 0.0)
        y_ax = self.world_to_screen(0.0, 0.4)
        painter.setPen(QPen(QColor('#e05252'), 2))
        painter.drawLine(origin, x_ax)
        painter.setPen(QPen(QColor('#52c46b'), 2))
        painter.drawLine(origin, y_ax)

        # Global path
        if self._show_path and len(self._path_pts) >= 2:
            path = QPainterPath()
            p0 = self.world_to_screen(*self._path_pts[0])
            path.moveTo(p0)
            for pt in self._path_pts[1:]:
                path.lineTo(self.world_to_screen(*pt))
            painter.setPen(QPen(QColor('#00d4aa'), 2.5))
            painter.drawPath(path)

        # Live LaserScan points
        if self._show_scan and self._scan_pts:
            painter.setPen(QPen(QColor('#ff5c5c'), 3))
            for wx, wy in self._scan_pts:
                painter.drawPoint(self.world_to_screen(wx, wy))

        # Active goal arrow
        if self._goal_pose is not None:
            self._draw_arrow_pose(painter, *self._goal_pose, QColor('#ffb020'), radius=11.0)

        # Drag preview arrow
        if self._drag_mode == 'pose' and self._pose_start_world is not None:
            sx, sy = self._pose_start_world
            ex, ey = self._pose_curr_world or (sx, sy)
            yaw = math.atan2(ey - sy, ex - sx) if math.hypot(ex - sx, ey - sy) > 0.08 else 0.0
            self._draw_arrow_pose(painter, sx, sy, yaw, QColor('#4da6ff'), radius=12.0)

        # Robot footprint + heading
        if self._robot_pose is not None:
            self._draw_robot(painter, *self._robot_pose)

    def _draw_robot(self, painter: QPainter, rx: float, ry: float, ryaw: float) -> None:
        center = self.world_to_screen(rx, ry)
        px_radius = max(8.0, (0.22 / self._resolution) * self._scale)
        painter.setPen(QPen(QColor('#ffffff'), 2))
        painter.setBrush(QBrush(QColor(46, 134, 222, 200)))
        painter.drawEllipse(center, px_radius, px_radius)

        tip = QPointF(
            center.x() + px_radius * 1.4 * math.cos(ryaw),
            center.y() - px_radius * 1.4 * math.sin(ryaw),
        )
        painter.setPen(QPen(QColor('#ffe066'), 3))
        painter.drawLine(center, tip)

    def _draw_arrow_pose(
        self, painter: QPainter, x: float, y: float, yaw: float, color: QColor, radius: float
    ) -> None:
        c = self.world_to_screen(x, y)
        tip = QPointF(c.x() + radius * 2.2 * math.cos(yaw), c.y() - radius * 2.2 * math.sin(yaw))
        painter.setPen(QPen(color, 3))
        painter.setBrush(QBrush(color))
        painter.drawEllipse(c, 5, 5)
        painter.drawLine(c, tip)

        head_len = 8.0
        left = QPointF(
            tip.x() - head_len * math.cos(yaw - 0.5),
            tip.y() + head_len * math.sin(yaw - 0.5),
        )
        right = QPointF(
            tip.x() - head_len * math.cos(yaw + 0.5),
            tip.y() + head_len * math.sin(yaw + 0.5),
        )
        painter.drawPolygon(QPolygonF([tip, left, right]))


class NavGuiWindow(QMainWindow):
    """Main window for Rpi_bot map management, navigation, and teleop."""

    def __init__(self, ros_node: RosBridgeNode) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.setWindowTitle('Rpi_bot Navigation & Map Control')
        self.resize(1120, 720)

        self._teleop_timer = QTimer(self)
        self._teleop_timer.setInterval(100)
        self._teleop_timer.timeout.connect(self._send_teleop_tick)
        self._active_cmd: Tuple[float, float] = (0.0, 0.0)

        self._build_ui()

        self._refresh_timer = QTimer(self)
        self._refresh_timer.setInterval(100)
        self._refresh_timer.timeout.connect(self._refresh_from_ros)
        self._refresh_timer.start()

    def _build_ui(self) -> None:
        splitter = QSplitter(Qt.Horizontal)
        self.setCentralWidget(splitter)

        # Left: Map Canvas
        self.canvas = MapCanvas()
        self.canvas.pose_selected.connect(self._on_canvas_pose)
        self.canvas.cursor_moved.connect(self._on_cursor_moved)
        splitter.addWidget(self.canvas)

        # Right: Control Panel
        panel = QWidget()
        panel.setMinimumWidth(330)
        panel.setMaximumWidth(400)
        vbox = QVBoxLayout(panel)
        splitter.addWidget(panel)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)

        # 1. Map Management
        map_box = QGroupBox('Map Management')
        map_layout = QGridLayout(map_box)
        btn_load_yaml = QPushButton('Load 2D Map (.yaml)')
        btn_load_yaml.clicked.connect(self._on_load_yaml)
        btn_load_db = QPushButton('Load RTAB-Map (.db)')
        btn_load_db.clicked.connect(self._on_load_db)
        btn_save_map = QPushButton('Save Current Map')
        btn_save_map.clicked.connect(self._on_save_map)
        btn_reset_view = QPushButton('Fit View')
        btn_reset_view.clicked.connect(self.canvas.reset_view)
        btn_loc_mode = QPushButton('Localization Mode')
        btn_loc_mode.clicked.connect(lambda: self._set_rtabmap_mode(True))
        btn_map_mode = QPushButton('Mapping Mode')
        btn_map_mode.clicked.connect(lambda: self._set_rtabmap_mode(False))

        map_layout.addWidget(btn_load_yaml, 0, 0)
        map_layout.addWidget(btn_load_db, 0, 1)
        map_layout.addWidget(btn_save_map, 1, 0)
        map_layout.addWidget(btn_reset_view, 1, 1)
        map_layout.addWidget(btn_loc_mode, 2, 0)
        map_layout.addWidget(btn_map_mode, 2, 1)
        vbox.addWidget(map_box)

        # 2. Click Mode & Navigation
        nav_box = QGroupBox('Navigation (Click & Drag on Map)')
        nav_layout = QVBoxLayout(nav_box)

        mode_row = QHBoxLayout()
        self.radio_goal = QRadioButton('Send Nav2 Goal')
        self.radio_goal.setChecked(True)
        self.radio_init_pose = QRadioButton('Set Initial Pose')
        mode_row.addWidget(self.radio_goal)
        mode_row.addWidget(self.radio_init_pose)
        nav_layout.addLayout(mode_row)

        manual_row = QHBoxLayout()
        self.spin_x = QDoubleSpinBox()
        self.spin_x.setRange(-100.0, 100.0)
        self.spin_x.setSingleStep(0.1)
        self.spin_x.setPrefix('X: ')
        self.spin_y = QDoubleSpinBox()
        self.spin_y.setRange(-100.0, 100.0)
        self.spin_y.setSingleStep(0.1)
        self.spin_y.setPrefix('Y: ')
        self.spin_yaw = QDoubleSpinBox()
        self.spin_yaw.setRange(-180.0, 180.0)
        self.spin_yaw.setSingleStep(15.0)
        self.spin_yaw.setSuffix('°')
        manual_row.addWidget(self.spin_x)
        manual_row.addWidget(self.spin_y)
        manual_row.addWidget(self.spin_yaw)
        nav_layout.addLayout(manual_row)

        btn_row = QHBoxLayout()
        btn_send = QPushButton('Go to X, Y')
        btn_send.clicked.connect(self._on_send_manual_goal)
        btn_cancel = QPushButton('Cancel Goal')
        btn_cancel.setStyleSheet('background-color: #9e3535; color: white;')
        btn_cancel.clicked.connect(self._on_cancel_goal)
        btn_clear = QPushButton('Clear Costmaps')
        btn_clear.clicked.connect(self._on_clear_costmaps)
        btn_row.addWidget(btn_send)
        btn_row.addWidget(btn_cancel)
        btn_row.addWidget(btn_clear)
        nav_layout.addLayout(btn_row)

        overlay_row = QHBoxLayout()
        self.chk_scan = QCheckBox('Show Scan')
        self.chk_scan.setChecked(True)
        self.chk_scan.toggled.connect(self._on_overlay_toggle)
        self.chk_path = QCheckBox('Show Path')
        self.chk_path.setChecked(True)
        self.chk_path.toggled.connect(self._on_overlay_toggle)
        overlay_row.addWidget(self.chk_scan)
        overlay_row.addWidget(self.chk_path)
        nav_layout.addLayout(overlay_row)
        vbox.addWidget(nav_box)

        # 3. Teleop Pad
        teleop_box = QGroupBox('Manual Teleop (/cmd_vel TwistStamped)')
        teleop_layout = QVBoxLayout(teleop_box)

        speed_row = QHBoxLayout()
        self.lbl_speed = QLabel('Lin: 0.25 m/s | Ang: 0.80 rad/s')
        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setRange(10, 45)
        self.slider_speed.setValue(25)
        self.slider_speed.valueChanged.connect(self._update_speed_label)
        speed_row.addWidget(self.lbl_speed)
        teleop_layout.addLayout(speed_row)
        teleop_layout.addWidget(self.slider_speed)

        pad = QGridLayout()
        btn_fwd = self._make_teleop_btn('▲ Forward', 1.0, 0.0)
        btn_back = self._make_teleop_btn('▼ Backward', -1.0, 0.0)
        btn_left = self._make_teleop_btn('◀ Left', 0.0, 1.0)
        btn_right = self._make_teleop_btn('▶ Right', 0.0, -1.0)
        btn_stop = QPushButton('■ STOP')
        btn_stop.setStyleSheet('background-color: #b71c1c; color: white; font-weight: bold;')
        btn_stop.clicked.connect(self._emergency_stop)

        pad.addWidget(btn_fwd, 0, 1)
        pad.addWidget(btn_left, 1, 0)
        pad.addWidget(btn_stop, 1, 1)
        pad.addWidget(btn_right, 1, 2)
        pad.addWidget(btn_back, 2, 1)
        teleop_layout.addLayout(pad)
        vbox.addWidget(teleop_box)

        # 4. Telemetry
        status_box = QGroupBox('Robot Telemetry')
        form = QFormLayout(status_box)
        self.lbl_nav_state = QLabel('IDLE')
        self.lbl_nav2_ready = QLabel('Checking...')
        self.lbl_pose = QLabel('Unknown')
        self.lbl_dist = QLabel('-')
        self.lbl_cursor = QLabel('0.00, 0.00')
        form.addRow('Nav2 Server:', self.lbl_nav2_ready)
        form.addRow('Nav Status:', self.lbl_nav_state)
        form.addRow('Dist Left:', self.lbl_dist)
        form.addRow('Robot Pose:', self.lbl_pose)
        form.addRow('Cursor (m):', self.lbl_cursor)
        vbox.addWidget(status_box)
        vbox.addStretch(1)

        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage('Ready. Left-drag on map to set goal + heading; right-drag to pan; wheel to zoom.')

    def _make_teleop_btn(self, label: str, lin_scale: float, ang_scale: float) -> QPushButton:
        btn = QPushButton(label)
        btn.pressed.connect(lambda: self._start_teleop(lin_scale, ang_scale))
        btn.released.connect(self._stop_teleop)
        return btn

    def _update_speed_label(self) -> None:
        lin = self.slider_speed.value() / 100.0
        ang = min(1.5, lin * 3.2)
        self.lbl_speed.setText(f'Lin: {lin:.2f} m/s | Ang: {ang:.2f} rad/s')

    def _start_teleop(self, lin_scale: float, ang_scale: float) -> None:
        lin = (self.slider_speed.value() / 100.0) * lin_scale
        ang = min(1.5, (self.slider_speed.value() / 100.0) * 3.2) * ang_scale
        self._active_cmd = (lin, ang)
        self.ros_node.publish_cmd_vel(lin, ang)
        self._teleop_timer.start()

    def _send_teleop_tick(self) -> None:
        self.ros_node.publish_cmd_vel(*self._active_cmd)

    def _stop_teleop(self) -> None:
        self._teleop_timer.stop()
        self._active_cmd = (0.0, 0.0)
        self.ros_node.publish_cmd_vel(0.0, 0.0)

    def _emergency_stop(self) -> None:
        self._stop_teleop()
        msg = self.ros_node.cancel_goal()
        self.statusBar().showMessage(f'STOP published. {msg}')

    def _on_overlay_toggle(self) -> None:
        self.canvas.set_overlays(self.chk_scan.isChecked(), self.chk_path.isChecked())

    def _on_cursor_moved(self, wx: float, wy: float) -> None:
        self.lbl_cursor.setText(f'{wx:.2f}, {wy:.2f}')

    def _on_canvas_pose(self, x: float, y: float, yaw: float) -> None:
        self.spin_x.setValue(x)
        self.spin_y.setValue(y)
        self.spin_yaw.setValue(math.degrees(yaw))

        if self.radio_init_pose.isChecked():
            self.ros_node.publish_initial_pose(x, y, yaw)
            self.statusBar().showMessage(
                f'Published /initialpose: ({x:.2f}, {y:.2f}), yaw={math.degrees(yaw):.1f}°'
            )
            return

        self.canvas.set_goal_marker((x, y, yaw))
        ok, msg = self.ros_node.send_goal(x, y, yaw)
        self.statusBar().showMessage(msg)
        if not ok:
            QMessageBox.warning(self, 'Nav2 Not Ready', msg)

    def _on_send_manual_goal(self) -> None:
        x = self.spin_x.value()
        y = self.spin_y.value()
        yaw = math.radians(self.spin_yaw.value())
        self.canvas.set_goal_marker((x, y, yaw))
        ok, msg = self.ros_node.send_goal(x, y, yaw)
        self.statusBar().showMessage(msg)
        if not ok:
            QMessageBox.warning(self, 'Nav2 Not Ready', msg)

    def _on_cancel_goal(self) -> None:
        self.statusBar().showMessage(self.ros_node.cancel_goal())

    def _on_clear_costmaps(self) -> None:
        self.statusBar().showMessage(self.ros_node.clear_costmaps())

    def _on_load_yaml(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, 'Load 2D Map YAML', os.path.expanduser('~'), 'Map YAML (*.yaml *.yml)'
        )
        if not path:
            return
        try:
            grid = load_yaml_pgm_map(path)
            self.ros_node.publish_loaded_map(grid)
            self.canvas.reset_view()
            self.statusBar().showMessage(f'Loaded and published /map from {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Map Load Error', str(exc))

    def _on_load_db(self) -> None:
        default_dir = os.path.expanduser('~/.ros')
        path, _ = QFileDialog.getOpenFileName(
            self, 'Load RTAB-Map Database', default_dir, 'RTAB-Map DB (*.db)'
        )
        if not path:
            return
        ok, msg = self.ros_node.load_rtabmap_database(path)
        self.statusBar().showMessage(msg)
        if not ok:
            QMessageBox.warning(self, 'RTAB-Map Not Ready', msg)

    def _on_save_map(self) -> None:
        grid, *_ = self.ros_node.get_snapshot()
        if grid is None:
            QMessageBox.warning(self, 'No Map', 'No /map data received yet to save.')
            return
        path, _ = QFileDialog.getSaveFileName(
            self, 'Save 2D Map', os.path.expanduser('~/rpi_bot_map.yaml'), 'Map YAML (*.yaml)'
        )
        if not path:
            return
        try:
            saved = save_occupancy_grid_to_yaml_pgm(grid, path)
            self.statusBar().showMessage(f'Saved map to {saved}')
        except Exception as exc:
            QMessageBox.critical(self, 'Map Save Error', str(exc))

    def _set_rtabmap_mode(self, localization: bool) -> None:
        ok, msg = self.ros_node.set_rtabmap_mode(localization)
        self.statusBar().showMessage(msg)
        if not ok:
            QMessageBox.warning(self, 'RTAB-Map Not Ready', msg)

    def _refresh_from_ros(self) -> None:
        grid, map_seq, pose, path_pts, scan_pts, nav_status, dist_rem, nav_ready = (
            self.ros_node.get_snapshot()
        )
        self.canvas.update_state(grid, map_seq, pose, path_pts, scan_pts)

        self.lbl_nav2_ready.setText('Connected' if nav_ready else 'Waiting...')
        self.lbl_nav2_ready.setStyleSheet(
            'color: #52c46b; font-weight: bold;' if nav_ready else 'color: #ffb020;'
        )
        self.lbl_nav_state.setText(nav_status)
        self.lbl_dist.setText(f'{dist_rem:.2f} m' if dist_rem is not None else '-')
        if pose is not None:
            self.lbl_pose.setText(f'({pose[0]:.2f}, {pose[1]:.2f}), {math.degrees(pose[2]):.1f}°')
        else:
            self.lbl_pose.setText('Unknown')


def main(args=None) -> None:
    rclpy.init(args=args)
    ros_node = RosBridgeNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(ros_node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    window = NavGuiWindow(ros_node)
    window.show()

    exit_code = app.exec_()
    executor.shutdown()
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
