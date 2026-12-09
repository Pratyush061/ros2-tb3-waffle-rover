import math
import socket
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState, Range
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class WifiBridge(Node):
    def __init__(self):
        super().__init__('tb3_waffle_wifi_bridge')
        self.declare_parameter('esp32_ip', '192.168.4.1')
        self.declare_parameter('esp32_port', 8888)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_separation', 0.224)

        self.esp32_addr = (
            self.get_parameter('esp32_ip').value,
            int(self.get_parameter('esp32_port').value),
        )
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.get_logger().info(f'Wi-Fi UDP Bridge targeting ESP32 at {self.esp32_addr[0]}:{self.esp32_addr[1]}')

        self.x = self.y = self.yaw = 0.0
        self.wheel_l_pos = self.wheel_r_pos = 0.0
        self.v = self.w = 0.0
        now = self.get_clock().now()
        self.last_cmd_time = now
        self.last_tick_time = now
        self.stopped = True

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.range_pub = self.create_publisher(Range, '/ultrasonic', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.send_vel(0.0, 0.0)  # Register laptop IP with ESP32 immediately
        self.timer = self.create_timer(0.05, self.loop_tick)

    def send_vel(self, linear_x: float, angular_z: float):
        self.v = linear_x
        self.w = angular_z
        self.sock.sendto(f'{linear_x:.3f} {angular_z:.3f}\n'.encode('ascii'), self.esp32_addr)

    def cmd_callback(self, msg: Twist):
        self.send_vel(msg.linear.x, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()
        self.stopped = (msg.linear.x == 0.0 and msg.angular.z == 0.0)

    def loop_tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick_time).nanoseconds * 1e-9
        self.last_tick_time = now
        stamp = now.to_msg()

        elapsed = (now - self.last_cmd_time).nanoseconds * 1e-9
        if not self.stopped and elapsed > self.cmd_timeout:
            self.send_vel(0.0, 0.0)
            self.stopped = True

        # Read UDP replies from ESP32 (ESP32_OK or DIST,<cm>)
        while True:
            try:
                data, _ = self.sock.recvfrom(256)
                msg = data.decode('ascii', errors='ignore').strip()
                if msg.startswith('DIST,'):
                    dist_m = float(msg.split(',')[1]) / 100.0
                    rng = Range()
                    rng.header.stamp = stamp
                    rng.header.frame_id = 'base_link'
                    rng.radiation_type = Range.ULTRASOUND
                    rng.field_of_view = 0.26  # ~15 deg HC-SR04 cone
                    rng.min_range = 0.02
                    rng.max_range = 3.40
                    rng.range = dist_m
                    self.range_pub.publish(rng)
                elif msg:
                    self.get_logger().info(msg)
            except BlockingIOError:
                break

        w_l = (self.v - self.w * (self.wheel_sep / 2.0)) / self.wheel_radius
        w_r = (self.v + self.w * (self.wheel_sep / 2.0)) / self.wheel_radius
        self.wheel_l_pos += w_l * dt
        self.wheel_r_pos += w_r * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.w * dt

        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['wheel_left_joint', 'wheel_right_joint', 'side_brush_left_joint',
                   'side_brush_right_joint', 'lidar_rplidar_a1m8_rotor_joint']
        js.position = [self.wheel_l_pos, self.wheel_r_pos, 0.0, 0.0, 0.0]
        js.velocity = [w_l, w_r, 0.0, 0.0, 0.0]
        self.joint_pub.publish(js)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = WifiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()