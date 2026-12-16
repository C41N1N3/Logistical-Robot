import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class SafetyMonitorNode(Node):
    """Filter /cmd_vel_nav -> /cmd_vel dengan zona safety dinamis & visualisasi RViz2."""

    def __init__(self):
        super().__init__('safety_monitor')

        # 1. Parameter runtime
        self.declare_parameter('d_stop_min', 0.40)
        self.declare_parameter('k_stop', 0.80)
        self.declare_parameter('d_slow_min', 1.00)
        self.declare_parameter('k_slow', 1.50)
        self.declare_parameter('slow_scale', 0.35)
        self.declare_parameter('resume_duration_sec', 2.0)
        self.declare_parameter('fov_deg', 60.0)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('scan_timeout_sec', 1.0)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('control_rate_hz', 20.0)

        self._load_params()
        self.add_on_set_parameters_callback(self._on_param_update)

        # 2. State internal
        self.min_front_dist = float('inf')
        self.current_speed = 0.0
        self.has_odom = False
        self.last_nav_cmd = Twist()
        self.last_nav_time = None
        self.last_scan_time = None
        self.last_stop_time = None
        self.last_state = ''

        # 3. Subscribers (LiDAR wajib qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._nav_cmd_cb, 10)

        # 4. Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/safety/state', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/safety/zones', 10)

        # 5. Control loop timer
        period = 1.0 / max(self.control_rate_hz, 1.0)
        self.create_timer(period, self._control_loop)

        self.get_logger().info(
            f'SafetyMonitorNode aktif | FOV={self.fov_deg} deg | '
            f'Stop={self.d_stop_min}+{self.k_stop}*v | Slow={self.d_slow_min}+{self.k_slow}*v'
        )

    def _load_params(self):
        self.d_stop_min = float(self.get_parameter('d_stop_min').value)
        self.k_stop = float(self.get_parameter('k_stop').value)
        self.d_slow_min = float(self.get_parameter('d_slow_min').value)
        self.k_slow = float(self.get_parameter('k_slow').value)
        self.slow_scale = float(self.get_parameter('slow_scale').value)
        self.resume_duration_sec = float(self.get_parameter('resume_duration_sec').value)
        self.fov_deg = float(self.get_parameter('fov_deg').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.scan_timeout_sec = float(self.get_parameter('scan_timeout_sec').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)

    def _on_param_update(self, params):
        for p in params:
            if p.name in ('d_stop_min', 'k_stop', 'd_slow_min', 'k_slow',
                          'resume_duration_sec', 'cmd_timeout_sec', 'scan_timeout_sec'):
                if float(p.value) < 0.0:
                    return SetParametersResult(successful=False, reason=f'{p.name} tidak boleh negatif')
            elif p.name == 'slow_scale':
                if not (0.0 < float(p.value) <= 1.0):
                    return SetParametersResult(successful=False, reason='slow_scale harus di antara 0 dan 1')
            elif p.name == 'fov_deg':
                if not (5.0 <= float(p.value) <= 180.0):
                    return SetParametersResult(successful=False, reason='fov_deg harus 5..180')

        for p in params:
            setattr(self, p.name, p.value)
        self.get_logger().info('Parameter safety diperbarui saat runtime.')
        return SetParametersResult(successful=True)

    def _scan_cb(self, msg: LaserScan):
        half_fov_rad = math.radians(self.fov_deg / 2.0)
        min_dist = float('inf')

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max or r <= 0.0:
                continue
            raw_angle = msg.angle_min + i * msg.angle_increment
            norm_angle = math.atan2(math.sin(raw_angle), math.cos(raw_angle))
            if abs(norm_angle) <= half_fov_rad and r < min_dist:
                min_dist = r

        self.min_front_dist = min_dist
        self.last_scan_time = self.get_clock().now()

    def _odom_cb(self, msg: Odometry):
        self.current_speed = abs(msg.twist.twist.linear.x)
        self.has_odom = True

    def _nav_cmd_cb(self, msg: Twist):
        self.last_nav_cmd = msg
        self.last_nav_time = self.get_clock().now()

    def compute_dynamic_zones(self, speed_mps: float):
        v = max(0.0, speed_mps)
        d_stop = self.d_stop_min + self.k_stop * v
        d_slow = max(d_stop + 0.15, self.d_slow_min + self.k_slow * v)
        return d_stop, d_slow

    def _make_sector_marker(self, marker_id: int, ns: str, r_inner: float, r_outer: float,
                            rgba: tuple, stamp, steps: int = 24) -> Marker:
        """Bangun poligon kipas (TRIANGLE_LIST) dari r_inner ke r_outer tanpa tumpang tindih."""
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = Marker.TRIANGLE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 1.0
        m.scale.y = 1.0
        m.scale.z = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = rgba

        half_fov = math.radians(self.fov_deg / 2.0)
        z = 0.02
        for i in range(steps):
            a1 = -half_fov + (2.0 * half_fov) * (i / steps)
            a2 = -half_fov + (2.0 * half_fov) * ((i + 1) / steps)

            p_out1 = Point(x=r_outer * math.cos(a1), y=r_outer * math.sin(a1), z=z)
            p_out2 = Point(x=r_outer * math.cos(a2), y=r_outer * math.sin(a2), z=z)

            if r_inner <= 1e-4:
                p_center = Point(x=0.0, y=0.0, z=z)
                m.points.extend([p_center, p_out1, p_out2])
            else:
                p_in1 = Point(x=r_inner * math.cos(a1), y=r_inner * math.sin(a1), z=z)
                p_in2 = Point(x=r_inner * math.cos(a2), y=r_inner * math.sin(a2), z=z)
                m.points.extend([p_in1, p_out1, p_out2, p_in1, p_out2, p_in2])

        return m

    def _publish_zone_markers(self, d_stop: float, d_slow: float, state: str, v_eff: float):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # 1. Protection Field (Merah — berhenti total)
        red_alpha = 0.65 if state == 'STOP' else 0.25
        arr.markers.append(
            self._make_sector_marker(0, 'protection_zone', 0.0, d_stop, (0.95, 0.15, 0.15, red_alpha), stamp)
        )

        # 2. Warning Field (Kuning — melambat)
        yellow_alpha = 0.55 if state == 'WARNING' else 0.20
        arr.markers.append(
            self._make_sector_marker(1, 'warning_zone', d_stop, d_slow, (0.98, 0.78, 0.10, yellow_alpha), stamp)
        )

        # 3. Teks status mengambang di atas robot
        txt = Marker()
        txt.header.frame_id = self.base_frame
        txt.header.stamp = stamp
        txt.ns = 'safety_status'
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.z = 0.65
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.14
        dist_str = f'{self.min_front_dist:.2f}m' if math.isfinite(self.min_front_dist) else 'inf'
        txt.text = f'{state} | v={v_eff:.2f} m/s | d={dist_str}'

        if state == 'STOP':
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 0.2, 0.2, 1.0)
        elif state == 'WARNING':
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 0.85, 0.1, 1.0)
        else:
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = (0.2, 0.9, 0.35, 1.0)

        arr.markers.append(txt)
        self.marker_pub.publish(arr)

    def _control_loop(self):
        now = self.get_clock().now()

        if self.last_nav_time is None or (now - self.last_nav_time).nanoseconds * 1e-9 > self.cmd_timeout_sec:
            nav_cmd = Twist()
        else:
            nav_cmd = self.last_nav_cmd

        v_eff = self.current_speed if self.has_odom else abs(nav_cmd.linear.x)
        d_stop, d_slow = self.compute_dynamic_zones(v_eff)

        scan_stale = (
            self.last_scan_time is None
            or (now - self.last_scan_time).nanoseconds * 1e-9 > self.scan_timeout_sec
        )

        out_cmd = Twist()
        state = 'CLEAR'

        if scan_stale:
            state = 'STOP'
            self.get_logger().warn('Data /scan tidak tersedia — fail-safe STOP aktif.', throttle_duration_sec=2.0)
        elif nav_cmd.linear.x < 0.0:
            state = 'CLEAR'
            out_cmd.linear.x = nav_cmd.linear.x * self.slow_scale
            out_cmd.angular.z = nav_cmd.angular.z * self.slow_scale
        elif self.min_front_dist <= d_stop:
            state = 'STOP'
            self.last_stop_time = now
        elif self.min_front_dist <= d_slow:
            state = 'WARNING'
            ratio = (self.min_front_dist - d_stop) / max(d_slow - d_stop, 1e-3)
            scale = self.slow_scale + (1.0 - self.slow_scale) * max(0.0, min(1.0, ratio))
            out_cmd.linear.x = nav_cmd.linear.x * scale
            out_cmd.angular.z = nav_cmd.angular.z * scale
        else:
            in_soft_resume = (
                self.last_stop_time is not None
                and (now - self.last_stop_time).nanoseconds * 1e-9 < self.resume_duration_sec
            )
            scale = self.slow_scale if in_soft_resume else 1.0
            state = 'CLEAR'
            out_cmd.linear.x = nav_cmd.linear.x * scale
            out_cmd.angular.z = nav_cmd.angular.z * scale

        self.cmd_pub.publish(out_cmd)

        state_msg = String()
        state_msg.data = state
        self.state_pub.publish(state_msg)

        # Publish visualisasi zona dinamis ke RViz2
        self._publish_zone_markers(d_stop, d_slow, state, v_eff)

        if state != self.last_state:
            self.get_logger().info(
                f'Safety state: {state} | min_dist={self.min_front_dist:.2f}m | '
                f'v={v_eff:.2f}m/s | stop<={d_stop:.2f}m, slow<={d_slow:.2f}m'
            )
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
