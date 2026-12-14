"""Autonomous red-ball search, detection, TF2 localization, and Nav2 navigation."""

from collections import deque
from enum import Enum
import math
from typing import Deque, List, Optional, Tuple

from action_msgs.msg import GoalStatus
import cv2
from cv_bridge import CvBridge
from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, LaserScan
import tf2_geometry_msgs  # noqa: F401  # Registers PointStamped transform type
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from color_object_search.ball_spawner import (
    build_ball_spawn_request,
    pick_random_ball_xy,
)
from color_object_search.map_utils import OccupancyMap


class SearchState(Enum):
    """Finite state machine states for camera-based ball search and navigation."""

    WAIT_READY = 0
    SPAWN_BALL = 1
    SEARCHING = 2
    PATROLLING = 3
    CENTERING = 4
    ESTIMATING = 5
    NAVIGATING = 6
    REACHED = 7


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert planar yaw angle (radians) to a geometry_msgs Quaternion."""
    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


def quaternion_to_yaw(q: Quaternion) -> float:
    """Extract planar yaw angle (radians) from a geometry_msgs Quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class ColorSearchNode(Node):
    """Integrates spawning, HSV vision, camera+TF2 estimation, and Nav2."""

    def __init__(self):
        super().__init__('color_search_node')

        # Configurable parameters
        self.declare_parameter('auto_spawn_ball', False)
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('ball_radius', 0.10)
        self.declare_parameter('standoff_distance', 0.38)
        self.declare_parameter('search_angular_speed', 0.35)
        self.declare_parameter('min_contour_area', 6.0)
        self.declare_parameter('center_tolerance_px', 14.0)
        self.declare_parameter('wideangle_hfov', 3.183)
        self.declare_parameter('wideangle_c2', 4.0)
        self.declare_parameter('spawn_seed', -1)

        self.auto_spawn = bool(self.get_parameter('auto_spawn_ball').value)
        map_yaml = str(self.get_parameter('map_yaml').value)
        self.occ_map = OccupancyMap(map_yaml if map_yaml else None)

        self.ball_radius = float(self.get_parameter('ball_radius').value)
        self.standoff_distance = float(self.get_parameter('standoff_distance').value)
        self.search_speed = float(self.get_parameter('search_angular_speed').value)
        self.min_area = float(self.get_parameter('min_contour_area').value)
        self.center_tol_px = float(self.get_parameter('center_tolerance_px').value)
        self.wide_hfov = float(self.get_parameter('wideangle_hfov').value)
        self.wide_c2 = float(self.get_parameter('wideangle_c2').value)
        seed_val = int(self.get_parameter('spawn_seed').value)
        self.spawn_seed = None if seed_val < 0 else seed_val

        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscriptions
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.cam_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.camera_info_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_img_pub = self.create_publisher(
            Image, '/ball_detection/debug_image', 10
        )
        self.ball_pose_pub = self.create_publisher(
            PointStamped, '/detected_ball_pose', 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, '/detected_ball_marker', 10
        )

        # Nav2 action client & Gazebo spawn clients (used only when auto_spawn_ball=True)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.get_models_cli = self.create_client(GetModelList, '/get_model_list')
        self.delete_cli = self.create_client(DeleteEntity, '/delete_entity')
        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.spawn_in_flight = False
        self.pending_spawn_xy: Optional[Tuple[float, float]] = None
        self.reached_lost_since: Optional[rclpy.time.Time] = None

        # Sensor state
        self.camera_info: Optional[CameraInfo] = None
        self.latest_scan: Optional[LaserScan] = None
        self.latest_detection: Optional[dict] = None
        self.detection_history: Deque[dict] = deque(maxlen=5)
        self.consecutive_hits = 0
        self.last_detection_time = None

        # Mission state
        self.state = SearchState.WAIT_READY
        self.state_entered_time = self.get_clock().now()
        self.last_yaw: Optional[float] = None
        self.accumulated_yaw = 0.0
        self.patrol_points = self._build_patrol_points()
        self.patrol_index = 0
        self.nav_goal_handle = None
        self.nav_in_flight = False
        self.is_patrol_nav = False
        self.estimated_ball_xy: Optional[Tuple[float, float]] = None
        self.spawned_ball_xy: Optional[Tuple[float, float]] = None
        self.refine_count = 0

        # Control loop at 10 Hz
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            'ColorSearchNode initialized; waiting for TF (AMCL), camera, and Nav2...'
        )

    def _build_patrol_points(self) -> List[Tuple[float, float]]:
        """Generate fallback clear viewpoints in case a pillar occludes the ball."""
        candidates = [
            (-0.55, -0.55),
            (-0.55, 0.55),
            (0.55, 0.55),
            (0.55, -0.55),
            (1.65, 0.0),
            (-1.65, 0.0),
        ]
        return [pt for pt in candidates if self.occ_map.is_free(pt[0], pt[1], 0.25)]

    def _set_state(self, new_state: SearchState) -> None:
        """Transition state machine and reset per-state timers."""
        if self.state != new_state:
            self.get_logger().info(f'State: {self.state.name} -> {new_state.name}')
        self.state = new_state
        self.state_entered_time = self.get_clock().now()

    def _elapsed_in_state(self) -> float:
        """Seconds elapsed since entering current state (using node clock)."""
        return (self.get_clock().now() - self.state_entered_time).nanoseconds * 1e-9

    def _stop_robot(self) -> None:
        """Publish a zero Twist command."""
        self.cmd_pub.publish(Twist())

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        """Look up robot (x, y, yaw) in map frame via TF2."""
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
            t = tf_msg.transform.translation
            yaw = quaternion_to_yaw(tf_msg.transform.rotation)
            return t.x, t.y, yaw
        except Exception:
            return None

    def camera_info_callback(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def image_callback(self, msg: Image) -> None:
        """Detect red ball via HSV thresholding and publish annotated debug image."""
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Red wraps around hue 0/180 in OpenCV HSV space.
        mask1 = cv2.inRange(hsv, np.array([0, 80, 25]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([165, 80, 25]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        best = None
        best_area = 0.0
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            aspect = max(w, h) / max(min(w, h), 1)
            if aspect > 2.2:
                continue
            if area > best_area:
                best_area = area
                best = (cnt, x, y, w, h)

        debug = frame.copy()
        if best is not None:
            cnt, bx, by, bw, bh = best
            moments = cv2.moments(cnt)
            if moments['m00'] > 0:
                cx = float(moments['m10'] / moments['m00'])
                cy = float(moments['m01'] / moments['m00'])
            else:
                cx = bx + bw * 0.5
                cy = by + bh * 0.5

            (_, _), enc_r = cv2.minEnclosingCircle(cnt)
            self.consecutive_hits += 1
            self.last_detection_time = self.get_clock().now()
            det = {
                'cx': cx,
                'cy': cy,
                'w': float(bw),
                'h': float(bh),
                'area': best_area,
                'radius_px': float(enc_r),
                'width': frame.shape[1],
                'height': frame.shape[0],
                'frame_id': msg.header.frame_id or 'camera_link',
                'stamp': msg.header.stamp,
            }
            self.latest_detection = det
            if self.state == SearchState.ESTIMATING:
                self.detection_history.append(det)

            cv2.rectangle(debug, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
            cv2.circle(debug, (int(round(cx)), int(round(cy))), 4, (255, 255, 0), -1)
            cv2.putText(
                debug,
                f'RED BALL area={int(best_area)}',
                (bx, max(15, by - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1,
            )
        else:
            self.consecutive_hits = 0
            self.latest_detection = None

        cv2.putText(
            debug,
            f'STATE: {self.state.name}',
            (8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )
        debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        debug_msg.header = msg.header
        self.debug_img_pub.publish(debug_msg)

    def _pixel_to_camera_ray(
        self, u: float, v: float, width: int, height: int
    ) -> np.ndarray:
        """Project pixel (u, v) to a unit 3D ray in camera_link (+X fwd, +Y left, +Z up)."""
        if self.camera_info is not None and self.camera_info.k[0] > 10.0:
            # Standard pinhole CameraInfo model (optical frame -> camera_link)
            fx = self.camera_info.k[0]
            cx = self.camera_info.k[2]
            fy = self.camera_info.k[4]
            cy = self.camera_info.k[5]
            x_opt = (u - cx) / fx
            y_opt = (v - cy) / fy
            z_opt = 1.0
            ray = np.array([z_opt, -x_opt, -y_opt], dtype=float)
            return ray / np.linalg.norm(ray)

        # Gazebo WideAngleCamera custom tan lens (turtlebot3_burger_cam):
        # r = c1*f*tan(theta/c2) scaled so r=1 at theta=hfov/2.
        half_w = width * 0.5
        u_norm = (u - half_w) / half_w
        v_norm = (v - height * 0.5) / half_w
        r = math.hypot(u_norm, v_norm)
        if r < 1e-6:
            return np.array([1.0, 0.0, 0.0], dtype=float)

        scale_inv = math.tan((self.wide_hfov * 0.5) / self.wide_c2)
        theta = self.wide_c2 * math.atan(r * scale_inv)
        sin_t = math.sin(theta)
        return np.array(
            [
                math.cos(theta),
                -sin_t * (u_norm / r),
                -sin_t * (v_norm / r),
            ],
            dtype=float,
        )

    def _estimate_ball_distance_from_camera(self, det: dict) -> float:
        """Estimate distance (m) to sphere center from apparent angular diameter."""
        cx = det['cx']
        cy = det['cy']
        w_img = det['width']
        h_img = det['height']
        # Use horizontal span blended with area-equivalent circle to reduce integer px quantization
        eq_diam = 2.0 * math.sqrt(det['area'] / math.pi)
        half_span = 0.25 * (det['w'] + eq_diam)

        ray_left = self._pixel_to_camera_ray(cx - half_span, cy, w_img, h_img)
        ray_right = self._pixel_to_camera_ray(cx + half_span, cy, w_img, h_img)
        dot_lr = float(np.clip(np.dot(ray_left, ray_right), -1.0, 1.0))
        angular_radius = 0.5 * math.acos(dot_lr)
        if angular_radius < 1e-3:
            return 3.0
        dist = self.ball_radius / math.sin(angular_radius)
        return float(np.clip(dist, 0.20, 6.0))

    def _refine_distance_with_lidar(
        self, ray_cam: np.ndarray, camera_frame: str, d_cam: float
    ) -> Optional[float]:
        """Cross-check camera bearing against /scan for a non-static-map object hit."""
        if self.latest_scan is None:
            return None

        scan = self.latest_scan
        try:
            tf_cam_to_scan = self.tf_buffer.lookup_transform(
                scan.header.frame_id,
                camera_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
            tf_scan_to_map = self.tf_buffer.lookup_transform(
                'map',
                scan.header.frame_id,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except Exception:
            return None

        p_cam = PointStamped()
        p_cam.header.frame_id = camera_frame
        p_cam.point.x = float(ray_cam[0])
        p_cam.point.y = float(ray_cam[1])
        p_cam.point.z = float(ray_cam[2])

        p_origin = PointStamped()
        p_origin.header.frame_id = camera_frame

        tip_scan = tf2_geometry_msgs.do_transform_point(p_cam, tf_cam_to_scan)
        org_scan = tf2_geometry_msgs.do_transform_point(p_origin, tf_cam_to_scan)
        bearing = math.atan2(
            tip_scan.point.y - org_scan.point.y,
            tip_scan.point.x - org_scan.point.x,
        )

        # Search LiDAR beams within +/- 7 degrees of camera ray bearing.
        window = math.radians(7.0)
        candidates: List[float] = []
        for idx, rng in enumerate(scan.ranges):
            if not math.isfinite(rng):
                continue
            if rng < scan.range_min or rng >= scan.range_max - 0.05:
                continue
            angle = scan.angle_min + idx * scan.angle_increment
            if abs(normalize_angle(angle - bearing)) > window:
                continue

            # Check if this scan return belongs to a known static wall/pillar.
            hit_scan = PointStamped()
            hit_scan.header.frame_id = scan.header.frame_id
            hit_scan.point.x = rng * math.cos(angle)
            hit_scan.point.y = rng * math.sin(angle)
            hit_map = tf2_geometry_msgs.do_transform_point(hit_scan, tf_scan_to_map)
            if (
                self.occ_map.distance_to_static_obstacle(
                    hit_map.point.x, hit_map.point.y
                )
                < 0.22
            ):
                continue

            candidates.append(rng)

        if not candidates:
            return None

        # LiDAR hits the front surface of the sphere; offset toward center.
        # Use min-cluster median so background returns don't pull distance back.
        closest = min(candidates)
        cluster = [c for c in candidates if c <= closest + 0.25]
        return float(np.median(cluster)) + 0.5 * self.ball_radius

    def _estimate_ball_map_position(self) -> Optional[Tuple[float, float, float]]:
        """Combine camera geometry, optional LiDAR fusion, and TF2 to localize ball."""
        if not self.detection_history:
            return None

        dets = list(self.detection_history)
        med_det = {
            'cx': float(np.median([d['cx'] for d in dets])),
            'cy': float(np.median([d['cy'] for d in dets])),
            'w': float(np.median([d['w'] for d in dets])),
            'h': float(np.median([d['h'] for d in dets])),
            'area': float(np.median([d['area'] for d in dets])),
            'width': dets[-1]['width'],
            'height': dets[-1]['height'],
            'frame_id': dets[-1]['frame_id'],
        }

        ray_cam = self._pixel_to_camera_ray(
            med_det['cx'], med_det['cy'], med_det['width'], med_det['height']
        )
        d_cam = self._estimate_ball_distance_from_camera(med_det)
        d_lidar = self._refine_distance_with_lidar(
            ray_cam, med_det['frame_id'], d_cam
        )
        distance = d_lidar if d_lidar is not None else d_cam

        cam_point = PointStamped()
        cam_point.header.stamp = self.get_clock().now().to_msg()
        cam_point.header.frame_id = med_det['frame_id']
        cam_point.point.x = float(distance * ray_cam[0])
        cam_point.point.y = float(distance * ray_cam[1])
        cam_point.point.z = float(distance * ray_cam[2])

        try:
            tf_cam_to_map = self.tf_buffer.lookup_transform(
                'map',
                med_det['frame_id'],
                rclpy.time.Time(),
                timeout=Duration(seconds=0.3),
            )
            map_point = tf2_geometry_msgs.do_transform_point(
                cam_point, tf_cam_to_map
            )
        except Exception as exc:
            self.get_logger().warn(f'TF camera->map failed: {exc}')
            return None

        self.get_logger().info(
            f'Ball distance: camera={d_cam:.2f} m, '
            f'lidar={f"{d_lidar:.2f} m" if d_lidar else "n/a"} -> '
            f'used={distance:.2f} m | '
            f'map=({map_point.point.x:.3f}, {map_point.point.y:.3f})'
        )
        return map_point.point.x, map_point.point.y, distance

    def _compute_standoff_goal(
        self, ball_xy: Tuple[float, float], robot_xy: Tuple[float, float]
    ) -> Tuple[float, float, float]:
        """Compute an obstacle-free Nav2 goal pose just in front of the ball."""
        bx, by = ball_xy
        rx, ry = robot_xy
        base_angle = math.atan2(ry - by, rx - bx)

        best_goal = None
        for r in (self.standoff_distance, self.standoff_distance + 0.15, 0.28):
            for offset_deg in range(0, 185, 15):
                for sign in (1.0, -1.0) if offset_deg > 0 else (1.0,):
                    ang = base_angle + sign * math.radians(offset_deg)
                    gx = bx + r * math.cos(ang)
                    gy = by + r * math.sin(ang)
                    if self.occ_map.is_free(gx, gy, min_clearance=0.20):
                        yaw = math.atan2(by - gy, bx - gx)
                        best_goal = (gx, gy, yaw)
                        break
                if best_goal is not None:
                    break
            if best_goal is not None:
                break

        if best_goal is None:
            gx = bx + self.standoff_distance * math.cos(base_angle)
            gy = by + self.standoff_distance * math.sin(base_angle)
            yaw = math.atan2(by - gy, bx - gx)
            best_goal = (gx, gy, yaw)

        return best_goal

    def _publish_markers(
        self,
        ball_xy: Tuple[float, float],
        goal_xy_yaw: Optional[Tuple[float, float, float]] = None,
    ) -> None:
        """Publish detected ball and navigation goal markers for RViz2."""
        stamp = self.get_clock().now().to_msg()

        ball_msg = PointStamped()
        ball_msg.header.stamp = stamp
        ball_msg.header.frame_id = 'map'
        ball_msg.point.x = ball_xy[0]
        ball_msg.point.y = ball_xy[1]
        ball_msg.point.z = self.ball_radius
        self.ball_pose_pub.publish(ball_msg)

        arr = MarkerArray()
        sphere = Marker()
        sphere.header.frame_id = 'map'
        sphere.header.stamp = stamp
        sphere.ns = 'detected_ball'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = ball_xy[0]
        sphere.pose.position.y = ball_xy[1]
        sphere.pose.position.z = self.ball_radius
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 2.0 * self.ball_radius
        sphere.scale.y = 2.0 * self.ball_radius
        sphere.scale.z = 2.0 * self.ball_radius
        sphere.color.r = 1.0
        sphere.color.a = 0.9
        arr.markers.append(sphere)

        if goal_xy_yaw is not None:
            gx, gy, gyaw = goal_xy_yaw
            arrow = Marker()
            arrow.header.frame_id = 'map'
            arrow.header.stamp = stamp
            arrow.ns = 'nav_goal'
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = gx
            arrow.pose.position.y = gy
            arrow.pose.position.z = 0.05
            arrow.pose.orientation = yaw_to_quaternion(gyaw)
            arrow.scale.x = 0.25
            arrow.scale.y = 0.06
            arrow.scale.z = 0.06
            arrow.color.g = 1.0
            arrow.color.a = 0.9
            arr.markers.append(arrow)

        self.marker_pub.publish(arr)

    def _send_nav_goal(
        self, gx: float, gy: float, gyaw: float, is_patrol: bool
    ) -> None:
        """Send an asynchronous NavigateToPose goal to Nav2."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation = yaw_to_quaternion(gyaw)

        self.nav_in_flight = True
        self.is_patrol_nav = is_patrol
        self.get_logger().info(
            f'Sending Nav2 goal ({ "patrol" if is_patrol else "ball" }): '
            f'x={gx:.3f}, y={gy:.3f}, yaw={math.degrees(gyaw):.1f} deg'
        )
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn('Nav2 rejected goal')
            self.nav_in_flight = False
            self.nav_goal_handle = None
            if self.state == SearchState.PATROLLING:
                self._set_state(SearchState.SEARCHING)
            elif self.state == SearchState.NAVIGATING:
                self._set_state(SearchState.SEARCHING)
            return

        self.nav_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future) -> None:
        result = future.result()
        status = result.status if result else GoalStatus.STATUS_UNKNOWN
        self.nav_in_flight = False
        self.nav_goal_handle = None

        if self.state == SearchState.PATROLLING:
            if status != GoalStatus.STATUS_CANCELED:
                self.get_logger().info('Patrol waypoint reached; resuming rotation search')
                self.accumulated_yaw = 0.0
                self.last_yaw = None
                self._set_state(SearchState.SEARCHING)
            return

        if self.state != SearchState.NAVIGATING:
            return

        robot_pose = self._get_robot_pose()
        if (
            status == GoalStatus.STATUS_SUCCEEDED
            and robot_pose is not None
            and self.estimated_ball_xy is not None
        ):
            # Confirm ball is actually visible in front of the robot upon arrival.
            if self.latest_detection is None:
                self.get_logger().warn(
                    'Nav goal reached, but ball is not in view; re-searching from here...'
                )
                self.accumulated_yaw = 0.0
                self.last_yaw = None
                self.refine_count = 0
                self._set_state(SearchState.SEARCHING)
                return

            ray_cam = self._pixel_to_camera_ray(
                self.latest_detection['cx'],
                self.latest_detection['cy'],
                self.latest_detection['width'],
                self.latest_detection['height'],
            )
            d_cam = self._estimate_ball_distance_from_camera(self.latest_detection)
            d_lidar = self._refine_distance_with_lidar(
                ray_cam, self.latest_detection['frame_id'], d_cam
            )
            d_vis = d_lidar if d_lidar is not None else d_cam

            if d_vis > 0.65 and self.refine_count < 2:
                self.refine_count += 1
                self.get_logger().info(
                    f'At intermediate goal (visual dist={d_vis:.2f} m); refining target...'
                )
                self._set_state(SearchState.CENTERING)
                return

            dist_to_ball = math.hypot(
                self.estimated_ball_xy[0] - robot_pose[0],
                self.estimated_ball_xy[1] - robot_pose[1],
            )
            self.get_logger().info(
                f'Reached ball location! Final robot pose=({robot_pose[0]:.3f}, '
                f'{robot_pose[1]:.3f}), estimated ball=({self.estimated_ball_xy[0]:.3f}, '
                f'{self.estimated_ball_xy[1]:.3f}), visual_dist={d_vis:.2f} m, '
                f'est_dist={dist_to_ball:.2f} m'
            )
            if self.spawned_ball_xy is not None:
                err = math.hypot(
                    self.estimated_ball_xy[0] - self.spawned_ball_xy[0],
                    self.estimated_ball_xy[1] - self.spawned_ball_xy[1],
                )
                true_robot_dist = math.hypot(
                    self.spawned_ball_xy[0] - robot_pose[0],
                    self.spawned_ball_xy[1] - robot_pose[1],
                )
                self.get_logger().info(
                    f'Localization accuracy vs spawned ball: est_error={err:.3f} m, '
                    f'robot_to_true_ball={true_robot_dist:.3f} m'
                )
            self._stop_robot()
            self._set_state(SearchState.REACHED)
        else:
            self.get_logger().warn(
                f'Navigation ended with status={status}; re-searching for ball'
            )
            self.accumulated_yaw = 0.0
            self.last_yaw = None
            self._set_state(SearchState.SEARCHING)

    def _cancel_nav(self) -> None:
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None
        self.nav_in_flight = False

    def _start_async_ball_spawn(self, robot_xy: Tuple[float, float]) -> None:
        """Asynchronously check/delete any old ball and spawn a new random red ball."""
        self.spawn_in_flight = True
        coords = pick_random_ball_xy(
            occ_map=self.occ_map,
            robot_xy=robot_xy,
            min_obstacle_clearance=0.40,
            min_robot_distance=0.90,
            seed=self.spawn_seed,
        )
        if coords is None:
            self.get_logger().error('No valid free-space position found for ball')
            self.spawn_in_flight = False
            return
        self.pending_spawn_xy = coords

        if self.get_models_cli.service_is_ready():
            fut = self.get_models_cli.call_async(GetModelList.Request())
            fut.add_done_callback(self._on_model_list)
        else:
            self._send_spawn_request()

    def _on_model_list(self, future) -> None:
        try:
            res = future.result()
        except Exception:
            res = None

        if (
            res is not None
            and 'red_ball' in res.model_names
            and self.delete_cli.service_is_ready()
        ):
            req = DeleteEntity.Request()
            req.name = 'red_ball'
            del_fut = self.delete_cli.call_async(req)
            del_fut.add_done_callback(lambda _: self._send_spawn_request())
        else:
            self._send_spawn_request()

    def _send_spawn_request(self) -> None:
        if self.pending_spawn_xy is None:
            self.spawn_in_flight = False
            return
        bx, by = self.pending_spawn_xy
        req = build_ball_spawn_request(
            bx, by, entity_name='red_ball', ball_radius=self.ball_radius
        )
        fut = self.spawn_cli.call_async(req)
        fut.add_done_callback(self._on_spawn_done)

    def _on_spawn_done(self, future) -> None:
        self.spawn_in_flight = False
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().error(f'Ball spawn failed: {exc}')
            return

        if res is None or not res.success:
            msg = res.status_message if res else 'null response'
            self.get_logger().error(f'Ball spawn rejected: {msg}')
            return

        self.spawned_ball_xy = self.pending_spawn_xy
        bx, by = self.spawned_ball_xy
        self.get_logger().info(
            f'Spawned "red_ball" at map coordinates ({bx:.3f}, {by:.3f}, '
            f'{self.ball_radius:.2f}) [clearance={self.occ_map.clearance_at(bx, by):.2f} m]'
        )
        self.accumulated_yaw = 0.0
        self.last_yaw = None
        self._set_state(SearchState.SEARCHING)

    def _reset_search_cycle(self) -> None:
        """Reset search state and start rotating to find the ball with the camera."""
        self._cancel_nav()
        self._stop_robot()
        self.accumulated_yaw = 0.0
        self.last_yaw = None
        self.consecutive_hits = 0
        self.latest_detection = None
        self.detection_history.clear()
        self.estimated_ball_xy = None
        self.refine_count = 0
        self.patrol_index = 0
        self.reached_lost_since = None
        self._set_state(SearchState.SEARCHING)

    def control_loop(self) -> None:
        """Run main state-machine loop at 10 Hz."""
        if self.state == SearchState.WAIT_READY:
            robot_pose = self._get_robot_pose()
            spawn_ok = (not self.auto_spawn) or self.spawn_cli.service_is_ready()
            if (
                robot_pose is not None
                and self.camera_info is not None
                and self.nav_client.server_is_ready()
                and spawn_ok
            ):
                self.get_logger().info(
                    f'System ready! Robot localized at '
                    f'({robot_pose[0]:.2f}, {robot_pose[1]:.2f})'
                )
                self._set_state(
                    SearchState.SPAWN_BALL if self.auto_spawn else SearchState.SEARCHING
                )
            return

        if self.state == SearchState.SPAWN_BALL:
            if not self.spawn_in_flight:
                robot_pose = self._get_robot_pose()
                rxy = (robot_pose[0], robot_pose[1]) if robot_pose else (-2.0, -0.5)
                self._start_async_ball_spawn(rxy)
            return

        if self.state == SearchState.SEARCHING:
            if self.consecutive_hits >= 3 and self.latest_detection is not None:
                self._stop_robot()
                self.get_logger().info('Red ball spotted! Centering camera on ball...')
                self._set_state(SearchState.CENTERING)
                return

            # Track yaw rotated so we can relocate if a pillar blocks view.
            robot_pose = self._get_robot_pose()
            if robot_pose is not None:
                if self.last_yaw is not None:
                    self.accumulated_yaw += abs(
                        normalize_angle(robot_pose[2] - self.last_yaw)
                    )
                self.last_yaw = robot_pose[2]

            if self.accumulated_yaw > 2.15 * math.pi and self.patrol_points:
                self._stop_robot()
                pt = self.patrol_points[self.patrol_index % len(self.patrol_points)]
                self.patrol_index += 1
                self.get_logger().info(
                    f'Full 360 scan found no ball (likely occluded); patrolling to {pt}'
                )
                self._set_state(SearchState.PATROLLING)
                self._send_nav_goal(pt[0], pt[1], 0.0, is_patrol=True)
                return

            cmd = Twist()
            cmd.angular.z = self.search_speed
            self.cmd_pub.publish(cmd)
            return

        if self.state == SearchState.PATROLLING:
            if self.consecutive_hits >= 3 and self.latest_detection is not None:
                self.get_logger().info('Red ball spotted during patrol! Canceling patrol...')
                self._cancel_nav()
                self._stop_robot()
                self._set_state(SearchState.CENTERING)
            return

        if self.state == SearchState.CENTERING:
            det = self.latest_detection
            if det is None:
                if self._elapsed_in_state() > 1.2:
                    self.get_logger().warn('Lost ball while centering; resuming search')
                    self.accumulated_yaw = 0.0
                    self.last_yaw = None
                    self._set_state(SearchState.SEARCHING)
                return

            err_px = det['cx'] - (det['width'] * 0.5)
            if abs(err_px) <= self.center_tol_px:
                self._stop_robot()
                self.detection_history.clear()
                self._set_state(SearchState.ESTIMATING)
                return

            norm_err = err_px / (det['width'] * 0.5)
            ang_z = float(np.clip(-1.1 * norm_err, -0.35, 0.35))
            if abs(ang_z) < 0.10:
                ang_z = math.copysign(0.10, ang_z)
            cmd = Twist()
            cmd.angular.z = ang_z
            self.cmd_pub.publish(cmd)
            return

        if self.state == SearchState.ESTIMATING:
            # Wait briefly for robot to settle and accumulate median frames.
            if self._elapsed_in_state() < 0.25 or len(self.detection_history) < 3:
                if self._elapsed_in_state() > 2.0 and not self.detection_history:
                    self._set_state(SearchState.SEARCHING)
                return

            est = self._estimate_ball_map_position()
            robot_pose = self._get_robot_pose()
            if est is None or robot_pose is None:
                self._set_state(SearchState.SEARCHING)
                return

            bx, by, _ = est
            self.estimated_ball_xy = (bx, by)
            gx, gy, gyaw = self._compute_standoff_goal(
                (bx, by), (robot_pose[0], robot_pose[1])
            )
            self._publish_markers((bx, by), (gx, gy, gyaw))
            self._set_state(SearchState.NAVIGATING)
            self._send_nav_goal(gx, gy, gyaw, is_patrol=False)
            return

        if self.state == SearchState.REACHED:
            det = self.latest_detection
            if det is None:
                now = self.get_clock().now()
                if self.reached_lost_since is None:
                    self.reached_lost_since = now
                elif (now - self.reached_lost_since).nanoseconds * 1e-9 > 1.0:
                    self.get_logger().info(
                        'Ball left camera view; rotating to search...'
                    )
                    self._reset_search_cycle()
                return

            self.reached_lost_since = None
            d_cam = self._estimate_ball_distance_from_camera(det)
            if d_cam > 0.75 and self.consecutive_hits >= 3:
                self.get_logger().info(
                    f'Ball moved farther away (cam_dist={d_cam:.2f} m); re-centering...'
                )
                self.refine_count = 0
                self._set_state(SearchState.CENTERING)
            return

        # NAVIGATING: Nav2 owns /cmd_vel.


def main(args=None):
    rclpy.init(args=args)
    node = ColorSearchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
