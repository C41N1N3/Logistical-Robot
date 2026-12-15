import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class MockSensorNode(Node):
    """Simulator /scan, /odom, dan /cmd_vel_nav untuk menguji safety_monitor tanpa Gazebo."""

    def __init__(self):
        super().__init__('mock_sensor')
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)

        self.t = 0.0
        self.dt = 0.05  # 20 Hz
        self.create_timer(self.dt, self._tick)
        self.get_logger().info('MockSensorNode aktif: menyimulasikan rintangan & variasi kecepatan.')

    def _tick(self):
        self.t += self.dt
        stamp = self.get_clock().now().to_msg()

        # Simulasi kecepatan robot naik-turun (0.20 .. 0.80 m/s) agar zona dinamis terlihat berubah
        sim_speed = 0.50 + 0.30 * math.sin(self.t * 0.4)

        # Simulasi jarak orang di depan bolak-balik (0.25 m .. 2.80 m)
        obj_dist = 1.525 + 1.275 * math.cos(self.t * 0.6)

        # 1. Publish /cmd_vel_nav
        nav = Twist()
        nav.linear.x = sim_speed
        self.nav_pub.publish(nav)

        # 2. Publish /odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = sim_speed
        self.odom_pub.publish(odom)

        # 3. Publish /scan (360 titik, -pi .. pi, objek selebar ~12 derajat di depan)
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        num_beams = 360
        scan.angle_increment = (2.0 * math.pi) / num_beams
        scan.range_min = 0.12
        scan.range_max = 4.0

        ranges = [float('inf')] * num_beams
        for i in range(num_beams):
            ang = scan.angle_min + i * scan.angle_increment
            if abs(ang) <= math.radians(6.0):
                ranges[i] = obj_dist
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = MockSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
