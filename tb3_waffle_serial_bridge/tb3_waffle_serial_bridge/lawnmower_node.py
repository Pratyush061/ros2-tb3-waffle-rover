import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry, Path


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class LawnmowerNode(Node):
    def __init__(self):
        super().__init__('tb3_waffle_lawnmower')

        # ---- TUNE YOUR AREA & SPEED HERE (or via --ros-args -p) ----
        self.declare_parameter('area_length', 1.2)      # Forward strip length (m)
        self.declare_parameter('area_width', 1.0)       # Total width to cover (m)
        self.declare_parameter('strip_width', 0.25)     # Parallel lane spacing (m)
        self.declare_parameter('linear_speed', 0.22)    # Gentle forward speed (m/s)
        self.declare_parameter('angular_speed', 0.85)   # Gentle turn speed (rad/s)
        self.declare_parameter('obstacle_dist_m', 0.22) # HC-SR04 trigger distance (m)

        self.area_length = float(self.get_parameter('area_length').value)
        self.area_width = float(self.get_parameter('area_width').value)
        self.strip_width = float(self.get_parameter('strip_width').value)
        self.v_fwd = float(self.get_parameter('linear_speed').value)
        self.w_turn = float(self.get_parameter('angular_speed').value)
        self.obs_dist = float(self.get_parameter('obstacle_dist_m').value)

        self.total_strips = max(1, int(round(self.area_width / self.strip_width)))
        self.t_90_fallback = (math.pi / 2.0) / self.w_turn  # Exact 1.85s at 0.85 rad/s

        self.bypass_dist = 0.30        # Forward distance driven to get around an obstacle (m)
        self.turn_tol = 0.04           # Heading tolerance for turns (rad)
        self.min_turn_speed = 0.25     # Minimum turn speed so the robot always finishes (rad/s)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/lawnmower_path', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.range_sub = self.create_subscription(Range, '/ultrasonic', self.range_cb, 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'
        self.last_path_xy = None

        self.x = self.y = self.yaw = 0.0
        self.have_odom = False
        self.dist_m = 2.0

        self.strip_idx = 0
        self.turn_dir = 1.0        # Alternates each strip so every U-turn shifts the same lateral way
        self.start_x = self.start_y = self.start_yaw = 0.0
        self.target_yaw = 0.0
        self.phase_yaw = 0.0       # Heading of the current straight lane segment
        self.goal_dist = 0.0       # Distance to cover in the current straight segment
        self.resume_state = None   # Straight state to return to after an obstacle
        self.remaining = 0.0       # Distance left in that state when the obstacle was hit
        self.bypass_side = 1.0
        self.peek_left_dist = self.peek_right_dist = 0.0

        self.state = 'WAIT_ODOM'
        self.state_start = time.monotonic()

        self.get_logger().info(
            f'Lawnmower ready: {self.area_length:.1f}m x {self.area_width:.1f}m '
            f'({self.total_strips} parallel S-strips). Press Ctrl+C to STOP.'
        )
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz for crisp 90-deg stops

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.have_odom = True

        # Append to clean /lawnmower_path trail every 2 cm
        if self.last_path_xy is None or math.hypot(self.x - self.last_path_xy[0], self.y - self.last_path_xy[1]) > 0.02:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose = msg.pose.pose
            self.path_msg.header.stamp = msg.header.stamp
            self.path_msg.poses.append(ps)
            self.path_pub.publish(self.path_msg)
            self.last_path_xy = (self.x, self.y)

    def range_cb(self, msg: Range):
        if msg.min_range <= msg.range <= msg.max_range:
            self.dist_m = msg.range

    def send_cmd(self, v: float, w: float):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)

    def set_state(self, new_state: str, yaw_delta: float = 0.0, abs_yaw: float = None):
        self.state = new_state
        self.state_start = time.monotonic()
        self.start_x, self.start_y, self.start_yaw = self.x, self.y, self.yaw
        if abs_yaw is not None:
            self.target_yaw = normalize_angle(abs_yaw)
        else:
            self.target_yaw = normalize_angle(self.yaw + yaw_delta)
        self.goal_dist = {
            'STRIP_FORWARD': self.area_length,
            'UTURN_SHIFT': self.strip_width,
            'BYPASS_FWD': self.bypass_dist,
        }.get(new_state, 0.0)
        self.get_logger().info(f'State -> {new_state} (strip {self.strip_idx + 1}/{self.total_strips})')

    def dist_traveled(self) -> float:
        return math.hypot(self.x - self.start_x, self.y - self.start_y)

    def turn_to_target(self) -> bool:
        """Proportional turn toward self.target_yaw. Returns True when aligned."""
        err = normalize_angle(self.target_yaw - self.yaw)
        if abs(err) < self.turn_tol:
            self.send_cmd(0.0, 0.0)
            return True
        w = min(self.w_turn, max(self.min_turn_speed, 2.0 * abs(err)))
        self.send_cmd(0.0, math.copysign(w, err))
        return False

    def tick(self):
        if self.state == 'WAIT_ODOM':
            if self.have_odom:
                self.phase_yaw = self.yaw
                self.set_state('STRIP_FORWARD')
            return

        # Obstacle on a straight lane segment: remember what is left and go around it
        if self.state in ('STRIP_FORWARD', 'UTURN_SHIFT') and self.dist_m < self.obs_dist:
            self.send_cmd(0.0, 0.0)
            self.resume_state = self.state
            self.remaining = max(0.0, self.goal_dist - self.dist_traveled())
            self.set_state('AVOID_BACKUP')
            return

        elapsed = time.monotonic() - self.state_start

        # ---- Snake lawnmower pattern ----
        if self.state == 'STRIP_FORWARD':
            if self.dist_traveled() >= self.goal_dist:
                self.send_cmd(0.0, 0.0)
                self.strip_idx += 1
                if self.strip_idx >= self.total_strips:
                    self.set_state('DONE')
                else:
                    self.set_state('UTURN_TURN1',
                                   abs_yaw=self.phase_yaw + self.turn_dir * math.pi / 2.0)
                return
            self.send_cmd(self.v_fwd, 0.0)

        elif self.state == 'UTURN_TURN1':
            if self.turn_to_target():
                self.phase_yaw = self.target_yaw
                self.set_state('UTURN_SHIFT')

        elif self.state == 'UTURN_SHIFT':
            if self.dist_traveled() >= self.goal_dist:
                self.send_cmd(0.0, 0.0)
                self.set_state('UTURN_TURN2',
                               abs_yaw=self.phase_yaw + self.turn_dir * math.pi / 2.0)
            else:
                self.send_cmd(self.v_fwd, 0.0)

        elif self.state == 'UTURN_TURN2':
            if self.turn_to_target():
                self.turn_dir *= -1.0          # Alternate Left <-> Right for the S-shape
                self.phase_yaw = self.target_yaw
                self.set_state('STRIP_FORWARD')

        # ---- Obstacle avoidance: back off, peek, sidestep, return to lane ----
        elif self.state == 'AVOID_BACKUP':
            if elapsed >= 0.45:
                self.set_state('PEEK_LEFT', abs_yaw=self.phase_yaw + math.pi / 3.0)
            else:
                self.send_cmd(-0.18, 0.0)

        elif self.state == 'PEEK_LEFT':
            if self.turn_to_target():
                self.peek_left_dist = self.dist_m
                self.set_state('PEEK_RIGHT', abs_yaw=self.phase_yaw - math.pi / 3.0)

        elif self.state == 'PEEK_RIGHT':
            if self.turn_to_target():
                self.peek_right_dist = self.dist_m
                self.bypass_side = 1.0 if self.peek_left_dist >= self.peek_right_dist else -1.0
                self.set_state('BYPASS_TURN',
                               abs_yaw=self.phase_yaw + self.bypass_side * math.pi / 3.0)

        elif self.state == 'BYPASS_TURN':
            if self.turn_to_target():
                self.set_state('BYPASS_FWD')

        elif self.state == 'BYPASS_FWD':
            if self.dist_traveled() >= self.goal_dist:
                self.send_cmd(0.0, 0.0)
                self.set_state('BYPASS_BACK', abs_yaw=self.phase_yaw)
            else:
                self.send_cmd(self.v_fwd, 0.0)

        elif self.state == 'BYPASS_BACK':
            if self.turn_to_target():
                # Back on the lane heading: finish the interrupted segment
                self.set_state(self.resume_state)
                self.goal_dist = self.remaining

        elif self.state == 'DONE':
            self.send_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = LawnmowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.send_cmd(0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()