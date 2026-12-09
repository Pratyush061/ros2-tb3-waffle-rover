import math
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState, Range
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class SerialBridge(Node):
    def __init__(self):
        super().__init__('tb3_waffle_serial_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('wheel_radius', 0.036)
        self.declare_parameter('wheel_separation', 0.284)
        self.declare_parameter('ultrasonic_frame_id', 'base_link')

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.ultrasonic_frame_id = str(self.get_parameter('ultrasonic_frame_id').value)

        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.get_logger().info(f'Connected to ESP32 on {port} @ {baud}')

        # Robot kinematic state (REP-105 odom frame)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.wheel_l_pos = 0.0
        self.wheel_r_pos = 0.0
        self.v = 0.0
        self.w = 0.0

        now = self.get_clock().now()
        self.last_cmd_time = now
        self.last_tick_time = now
        self.stopped = True

        # Official ROS 2 interfaces
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.ultrasonic_pub = self.create_publisher(Range, '/ultrasonic', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # 20 Hz state, odom & TF update loop
        self.timer = self.create_timer(0.05, self.loop_tick)

    def send_vel(self, linear_x: float, angular_z: float):
        self.v = linear_x
        self.w = angular_z
        self.ser.write(f'{linear_x:.3f} {angular_z:.3f}\n'.encode('ascii'))

    def cmd_callback(self, msg: Twist):
        self.send_vel(msg.linear.x, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()
        self.stopped = (msg.linear.x == 0.0 and msg.angular.z == 0.0)

    def publish_ultrasonic(self, dist_cm: float, stamp):
        msg = Range()
        msg.header.stamp = stamp
        msg.header.frame_id = self.ultrasonic_frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(15.0)  # HC-SR04 15-degree cone
        msg.min_range = 0.02                    # 2 cm
        msg.max_range = 4.0                     # 400 cm

        dist_m = dist_cm / 100.0
        if dist_m <= 0.0 or dist_m > msg.max_range:
            msg.range = float('inf')            # REP-117: no echo / out of range
        else:
            msg.range = dist_m

        self.ultrasonic_pub.publish(msg)

    def loop_tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick_time).nanoseconds * 1e-9
        self.last_tick_time = now
        stamp = now.to_msg()

        # Watchdog: auto-stop if no /cmd_vel arrives within timeout
        elapsed = (now - self.last_cmd_time).nanoseconds * 1e-9
        if not self.stopped and elapsed > self.cmd_timeout:
            self.send_vel(0.0, 0.0)
            self.stopped = True

        # Read any ESP32 serial telemetry
        while self.ser.in_waiting:
            reply = self.ser.readline().decode('ascii', errors='ignore').strip()
            if not reply:
                continue
            if reply.startswith('DIST,'):
                try:
                    dist_cm = float(reply.split(',', 1)[1])
                    self.publish_ultrasonic(dist_cm, stamp)
                except ValueError:
                    self.get_logger().warn(f'Malformed DIST line: {reply}')
            else:
                self.get_logger().info(reply)

        # Integrate differential-drive kinematics
        w_l = (self.v - self.w * (self.wheel_sep / 2.0)) / self.wheel_radius
        w_r = (self.v + self.w * (self.wheel_sep / 2.0)) / self.wheel_radius
        self.wheel_l_pos += w_l * dt
        self.wheel_r_pos += w_r * dt

        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.w * dt

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # 1. Publish /joint_states (animates wheels in RViz2)
        js = JointState()
        js.header.stamp = stamp
        js.name = [
            'wheel_left_joint',
            'wheel_right_joint',
            'side_brush_left_joint',
            'side_brush_right_joint',
            'lidar_rplidar_a1m8_rotor_joint',
        ]
        js.position = [self.wheel_l_pos, self.wheel_r_pos, 0.0, 0.0, 0.0]
        js.velocity = [w_l, w_r, 0.0, 0.0, 0.0]
        self.joint_pub.publish(js)

        # 2. Publish /odom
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

        # 3. Broadcast odom -> base_footprint TF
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
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()