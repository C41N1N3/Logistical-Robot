"""OpenCV + PID Line Follower & Intersection/Column Detector Node."""

import math
from typing import Optional

from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from logistic_control.vision_pid import (
    analyze_frame,
    PerceptionConfig,
    PerceptionResult,
    PIDController,
)
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion to planar yaw angle in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class LineFollowerNode(Node):
    """Follow floor guide lines via OpenCV + PID and publish /cmd_vel_nav."""

    def __init__(self) -> None:
        super().__init__('line_follower')

        # 1. Declare runtime parameters
        self.declare_parameter('camera_topic', '/downward_camera/image_raw')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('turn_cmd_topic', '/nav/turn_command')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_nav')
        self.declare_parameter('event_topic', '/line_follower/event')
        self.declare_parameter('state_topic', '/line_follower/state')
        self.declare_parameter('debug_image_topic', '/line_follower/debug_image')

        # PID & velocity parameters
        self.declare_parameter('kp', 1.4)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.25)
        self.declare_parameter('max_integral', 1.0)
        self.declare_parameter('base_linear_speed', 0.30)
        self.declare_parameter('min_linear_speed', 0.10)
        self.declare_parameter('max_angular_speed', 1.50)
        self.declare_parameter('turn_angular_speed', 0.65)
        self.declare_parameter('turn_pre_forward_dist', 0.27)
        self.declare_parameter('turn_pre_forward_speed', 0.22)
        self.declare_parameter('uturn_pre_reverse_dist', 0.0)
        self.declare_parameter('uturn_pre_reverse_speed', 0.25)
        self.declare_parameter('turn_90_duration_sec', 2.4)
        self.declare_parameter('turn_180_duration_sec', 4.8)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('camera_timeout_sec', 1.0)
        self.declare_parameter('line_lost_timeout_sec', 0.6)
        self.declare_parameter('event_cooldown_sec', 1.5)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('initial_mode', 'FOLLOW')

        # OpenCV perception parameters
        self.declare_parameter('line_mode', 'dark')
        self.declare_parameter('dark_threshold', 80)
        self.declare_parameter('line_hsv_lower', [0, 0, 0])
        self.declare_parameter('line_hsv_upper', [180, 255, 80])
        self.declare_parameter('marker_hsv_lower', [100, 120, 70])
        self.declare_parameter('marker_hsv_upper', [130, 255, 255])
        self.declare_parameter('roi_top_ratio', 0.55)
        self.declare_parameter('roi_bottom_ratio', 1.0)
        self.declare_parameter('min_line_area', 300.0)
        self.declare_parameter('intersection_width_ratio', 0.55)
        self.declare_parameter('intersection_fill_ratio', 0.15)
        self.declare_parameter('marker_min_area', 400.0)

        self._pid = PIDController()
        self._perception_cfg = PerceptionConfig()
        self._load_params()
        self.add_on_set_parameters_callback(self._on_param_update)

        # 2. Internal state
        self._bridge = CvBridge()
        init_mode = str(self.get_parameter('initial_mode').value).strip().upper()
        self._mode = init_mode if init_mode in ('FOLLOW', 'STOP') else 'FOLLOW'
        self._last_perception = PerceptionResult()
        self._last_image_time: Optional[float] = None
        self._last_line_seen_time: Optional[float] = None
        self._last_control_time: Optional[float] = None
        self._last_intersection_event_time: float = -1e9
        self._last_marker_event_time: float = -1e9
        self._line_lost_reported: bool = False
        self._last_published_state: str = ''

        # Odom & turn state
        self._current_yaw: Optional[float] = None
        self._current_x: Optional[float] = None
        self._current_y: Optional[float] = None
        self._turn_phase: str = 'ROTATE'  # PRE_FORWARD -> ROTATE
        self._turn_start_x: Optional[float] = None
        self._turn_start_y: Optional[float] = None
        self._turn_phase_start_time: Optional[float] = None
        self._turn_prev_yaw: Optional[float] = None
        self._turn_accum_yaw: float = 0.0
        self._turn_target_rad: float = 0.0
        self._turn_duration_sec: float = 0.0

        # 3. Subscribers
        camera_topic = str(self.get_parameter('camera_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        turn_cmd_topic = str(self.get_parameter('turn_cmd_topic').value)

        self.create_subscription(
            Image, camera_topic, self._image_cb, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.create_subscription(String, turn_cmd_topic, self._turn_cmd_cb, 10)

        # 4. Publishers
        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        event_topic = str(self.get_parameter('event_topic').value)
        state_topic = str(self.get_parameter('state_topic').value)
        debug_image_topic = str(self.get_parameter('debug_image_topic').value)

        self._cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self._event_pub = self.create_publisher(String, event_topic, 10)
        self._state_pub = self.create_publisher(String, state_topic, 10)
        self._debug_pub = self.create_publisher(Image, debug_image_topic, 5)

        # 5. Control loop timer
        period = 1.0 / max(self._control_rate_hz, 1.0)
        self.create_timer(period, self._control_loop)

        self.get_logger().info(
            f'LineFollowerNode active | cam={camera_topic} -> cmd={cmd_vel_topic} | '
            f'PID=({self._pid.kp:.2f}, {self._pid.ki:.2f}, {self._pid.kd:.2f})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _load_params(self) -> None:
        self._pid.kp = float(self.get_parameter('kp').value)
        self._pid.ki = float(self.get_parameter('ki').value)
        self._pid.kd = float(self.get_parameter('kd').value)
        self._pid.max_integral = abs(float(self.get_parameter('max_integral').value))
        self._pid.max_output = abs(float(self.get_parameter('max_angular_speed').value))

        self._base_linear_speed = float(self.get_parameter('base_linear_speed').value)
        self._min_linear_speed = float(self.get_parameter('min_linear_speed').value)
        self._max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self._turn_angular_speed = float(self.get_parameter('turn_angular_speed').value)
        self._turn_pre_forward_dist = max(
            0.0, float(self.get_parameter('turn_pre_forward_dist').value)
        )
        self._turn_pre_forward_speed = max(
            0.05, float(self.get_parameter('turn_pre_forward_speed').value)
        )
        self._uturn_pre_reverse_dist = max(
            0.0, float(self.get_parameter('uturn_pre_reverse_dist').value)
        )
        self._uturn_pre_reverse_speed = max(
            0.05, float(self.get_parameter('uturn_pre_reverse_speed').value)
        )
        self._turn_90_duration_sec = float(self.get_parameter('turn_90_duration_sec').value)
        self._turn_180_duration_sec = float(self.get_parameter('turn_180_duration_sec').value)
        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._camera_timeout_sec = float(self.get_parameter('camera_timeout_sec').value)
        self._line_lost_timeout_sec = float(self.get_parameter('line_lost_timeout_sec').value)
        self._event_cooldown_sec = float(self.get_parameter('event_cooldown_sec').value)
        self._publish_debug_image = bool(self.get_parameter('publish_debug_image').value)

        self._perception_cfg = PerceptionConfig(
            line_mode=str(self.get_parameter('line_mode').value),
            dark_threshold=int(self.get_parameter('dark_threshold').value),
            line_hsv_lower=list(self.get_parameter('line_hsv_lower').value),
            line_hsv_upper=list(self.get_parameter('line_hsv_upper').value),
            marker_hsv_lower=list(self.get_parameter('marker_hsv_lower').value),
            marker_hsv_upper=list(self.get_parameter('marker_hsv_upper').value),
            roi_top_ratio=float(self.get_parameter('roi_top_ratio').value),
            roi_bottom_ratio=float(self.get_parameter('roi_bottom_ratio').value),
            min_line_area=float(self.get_parameter('min_line_area').value),
            intersection_width_ratio=float(
                self.get_parameter('intersection_width_ratio').value
            ),
            intersection_fill_ratio=float(
                self.get_parameter('intersection_fill_ratio').value
            ),
            marker_min_area=float(self.get_parameter('marker_min_area').value),
        )

    def _on_param_update(self, params) -> SetParametersResult:
        for param in params:
            if param.name == 'kp':
                self._pid.kp = float(param.value)
            elif param.name == 'ki':
                self._pid.ki = float(param.value)
            elif param.name == 'kd':
                self._pid.kd = float(param.value)
            elif param.name == 'max_integral':
                self._pid.max_integral = abs(float(param.value))
            elif param.name == 'max_angular_speed':
                self._max_angular_speed = abs(float(param.value))
                self._pid.max_output = self._max_angular_speed
            elif param.name == 'base_linear_speed':
                self._base_linear_speed = float(param.value)
            elif param.name == 'min_linear_speed':
                self._min_linear_speed = float(param.value)
            elif param.name == 'turn_angular_speed':
                self._turn_angular_speed = abs(float(param.value))
            elif param.name == 'dark_threshold':
                self._perception_cfg.dark_threshold = int(param.value)
            elif param.name == 'line_mode':
                self._perception_cfg.line_mode = str(param.value)
            elif param.name == 'intersection_width_ratio':
                self._perception_cfg.intersection_width_ratio = float(param.value)
            elif param.name == 'publish_debug_image':
                self._publish_debug_image = bool(param.value)

        return SetParametersResult(successful=True)

    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        self._current_x = float(pos.x)
        self._current_y = float(pos.y)
        q = msg.pose.pose.orientation
        self._current_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)

    def _turn_cmd_cb(self, msg: String) -> None:
        cmd = msg.data.strip().upper()
        if cmd in ('FOLLOW', 'GO', 'STRAIGHT'):
            self._mode = 'FOLLOW'
            self._pid.reset()
            self.get_logger().info(f'Navigation command received: {cmd} -> FOLLOWING')
        elif cmd == 'STOP':
            self._mode = 'STOP'
            self._pid.reset()
            self.get_logger().info('Navigation command received: STOP')
        elif cmd in ('LEFT', 'RIGHT', 'UTURN'):
            self._start_turn(cmd)
        else:
            self.get_logger().warn(f'Unknown turn command ignored: "{msg.data}"')

    def _start_turn(self, direction: str) -> None:
        self._mode = direction
        self._pid.reset()
        now = self._now_sec()
        self._turn_phase_start_time = now
        self._turn_start_x = self._current_x
        self._turn_start_y = self._current_y
        self._turn_prev_yaw = self._current_yaw
        self._turn_accum_yaw = 0.0

        if direction == 'LEFT':
            self._turn_target_rad = math.pi / 2.0
            self._turn_duration_sec = self._turn_90_duration_sec
            self._turn_phase = (
                'PRE_FORWARD' if self._turn_pre_forward_dist > 1e-3 else 'ROTATE'
            )
        elif direction == 'RIGHT':
            self._turn_target_rad = -math.pi / 2.0
            self._turn_duration_sec = self._turn_90_duration_sec
            self._turn_phase = (
                'PRE_FORWARD' if self._turn_pre_forward_dist > 1e-3 else 'ROTATE'
            )
        else:
            # Back out clear of narrow rack rails before 180-deg pivot when configured
            self._turn_target_rad = math.pi
            self._turn_duration_sec = self._turn_180_duration_sec
            self._turn_phase = (
                'PRE_REVERSE' if self._uturn_pre_reverse_dist > 1e-3 else 'ROTATE'
            )

        self.get_logger().info(
            f'Starting turn maneuver: {direction} (phase={self._turn_phase})'
        )

    def _image_cb(self, msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'cv_bridge conversion failed: {exc}')
            return

        now = self._now_sec()
        self._last_image_time = now

        result, debug_img = analyze_frame(
            frame, self._perception_cfg, draw_debug=self._publish_debug_image
        )
        self._last_perception = result

        if result.line_found:
            self._last_line_seen_time = now
            self._line_lost_reported = False

        # Suppress intersection/marker events while actively executing a turn
        if self._mode not in ('LEFT', 'RIGHT', 'UTURN'):
            if result.intersection_detected and (
                now - self._last_intersection_event_time >= self._event_cooldown_sec
            ):
                self._last_intersection_event_time = now
                self._publish_event('INTERSECTION')

            if result.column_marker_detected and (
                now - self._last_marker_event_time >= self._event_cooldown_sec
            ):
                self._last_marker_event_time = now
                self._publish_event('COLUMN_MARKER')

        if debug_img is not None:
            debug_msg = self._bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            debug_msg.header = msg.header
            self._debug_pub.publish(debug_msg)

    def _publish_event(self, event_name: str) -> None:
        msg = String()
        msg.data = event_name
        self._event_pub.publish(msg)
        self.get_logger().info(f'LineFollower event: {event_name}')

    def _publish_state(self, state_name: str) -> None:
        msg = String()
        msg.data = state_name
        self._state_pub.publish(msg)
        if state_name != self._last_published_state:
            self._last_published_state = state_name

    def _control_loop(self) -> None:
        now = self._now_sec()
        dt = 1.0 / max(self._control_rate_hz, 1.0)
        if self._last_control_time is not None:
            dt = max(1e-3, now - self._last_control_time)
        self._last_control_time = now

        cmd = Twist()

        # 1. Explicit STOP mode
        if self._mode == 'STOP':
            self._cmd_pub.publish(cmd)
            self._publish_state('STOPPED')
            return

        # 2. Active turn maneuver (LEFT / RIGHT / UTURN)
        if self._mode in ('LEFT', 'RIGHT', 'UTURN'):
            if self._turn_phase == 'PRE_FORWARD':
                if self._is_pre_move_complete(
                    now, self._turn_pre_forward_dist, self._turn_pre_forward_speed
                ):
                    self._turn_phase = 'ROTATE'
                    self._turn_phase_start_time = now
                    self._turn_prev_yaw = self._current_yaw
                    self._turn_accum_yaw = 0.0
                else:
                    cmd.linear.x = float(self._turn_pre_forward_speed)
                    cmd.angular.z = 0.0
                    self._cmd_pub.publish(cmd)
                    self._publish_state(f'TURNING_{self._mode}')
                    return
            elif self._turn_phase == 'PRE_REVERSE':
                if self._is_pre_move_complete(
                    now, self._uturn_pre_reverse_dist, self._uturn_pre_reverse_speed
                ):
                    self._turn_phase = 'ROTATE'
                    self._turn_phase_start_time = now
                    self._turn_prev_yaw = self._current_yaw
                    self._turn_accum_yaw = 0.0
                else:
                    cmd.linear.x = -float(self._uturn_pre_reverse_speed)
                    cmd.angular.z = 0.0
                    self._cmd_pub.publish(cmd)
                    self._publish_state(f'TURNING_{self._mode}')
                    return

            if self._is_turn_complete(now):
                finished_mode = self._mode
                self._mode = 'FOLLOW'
                self._pid.reset()
                # Suppress immediate re-trigger on the junction we just turned on
                # (for UTURN outside a junction, keep INTERSECTION ready right away)
                if finished_mode in ('LEFT', 'RIGHT'):
                    self._last_intersection_event_time = now
                self._last_marker_event_time = now
                self._last_line_seen_time = now
                self._line_lost_reported = False
                self._publish_event('TURN_DONE')
                self._cmd_pub.publish(cmd)
                self._publish_state('FOLLOWING')
                return

            turn_sign = 1.0 if self._turn_target_rad >= 0.0 else -1.0
            cmd.linear.x = 0.0
            cmd.angular.z = turn_sign * abs(self._turn_angular_speed)
            self._cmd_pub.publish(cmd)
            self._publish_state(f'TURNING_{self._mode}')
            return

        # 3. Normal FOLLOW mode — check camera freshness
        if (
            self._last_image_time is None
            or (now - self._last_image_time) > self._camera_timeout_sec
        ):
            self._cmd_pub.publish(cmd)
            self._publish_state('WAITING_CAMERA')
            return

        # Check line visibility
        if not self._last_perception.line_found:
            if (
                self._last_line_seen_time is None
                or (now - self._last_line_seen_time) > self._line_lost_timeout_sec
            ):
                if not self._line_lost_reported:
                    self._line_lost_reported = True
                    self._publish_event('LINE_LOST')
                self._pid.reset()
                self._cmd_pub.publish(cmd)
                self._publish_state('LINE_LOST')
                return

        # 4. Compute PID angular velocity & error-scaled linear velocity
        error = self._last_perception.normalized_error
        # Positive error (line to the right of center) -> turn right (negative angular.z)
        angular_z = -self._pid.compute(error, dt)
        speed_factor = max(0.0, 1.0 - 0.7 * abs(error))
        linear_x = self._min_linear_speed + (
            (self._base_linear_speed - self._min_linear_speed) * speed_factor
        )

        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self._cmd_pub.publish(cmd)
        self._publish_state('FOLLOWING')

    def _is_pre_move_complete(
        self, now: float, target_dist: float, move_speed: float
    ) -> bool:
        """Check linear pre-turn travel (forward onto junction or reverse out of bay)."""
        if (
            self._turn_start_x is not None
            and self._turn_start_y is not None
            and self._current_x is not None
            and self._current_y is not None
        ):
            dist = math.hypot(
                self._current_x - self._turn_start_x,
                self._current_y - self._turn_start_y,
            )
            return dist >= target_dist

        # Open-loop timed fallback ONLY when /odom is unavailable
        if self._turn_phase_start_time is not None:
            fallback_sec = target_dist / max(move_speed, 0.05)
            return (now - self._turn_phase_start_time) >= fallback_sec

        return False

    def _is_turn_complete(self, now: float) -> bool:
        """Check turn completion via accumulated odom yaw, or timer ONLY if no odom."""
        if self._current_yaw is not None:
            if self._turn_prev_yaw is not None:
                step = _normalize_angle(self._current_yaw - self._turn_prev_yaw)
                self._turn_accum_yaw += abs(step)
            self._turn_prev_yaw = self._current_yaw

            target = abs(self._turn_target_rad)
            # Snap early onto the new line once within 18 deg of target angle
            if (
                self._turn_accum_yaw >= (target - 0.32)
                and self._last_perception.line_found
                and abs(self._last_perception.normalized_error) < 0.25
            ):
                return True
            return self._turn_accum_yaw >= (target - 0.05)

        # Open-loop timed fallback ONLY when /odom is unavailable
        if self._turn_phase_start_time is not None:
            return (now - self._turn_phase_start_time) >= self._turn_duration_sec

        return False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
