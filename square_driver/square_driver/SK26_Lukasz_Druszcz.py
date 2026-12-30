import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

class SquareDriverNode(Node):
    def __init__(self):
        super().__init__('square_driver_node')

        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.obstacle_pub = self.create_publisher(String, '/obstacle_detected', 10)
        self.scan_sub = self.create_subscription(LaserScan,'/scan',self.scan_callback,qos_profile_sensor_data)

        self.linear_speed = 0.2
        self.angular_speed = 0.4
        self.side_length = 1.0
        self.safety_distance = 0.20

        self.drive_duration = self.side_length / self.linear_speed
        self.turn_duration = (math.pi / 2.0) / self.angular_speed

        self.state = 'FORWARD'
        self.sides_completed = 0
        self.obstacle_detected = False
        self.state_start_time = None

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Węzeł SquareDriver uruchomiony.')

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.current_yaw = 0.0
        self.turn_start_yaw = None

        self.left_clearance = float('inf')
        self.right_clearance = float('inf')
        self.avoid_turn_dir = 1.0
        self.avoid_start_yaw = 0.0
        self.avoid_pass_duration = 1.5
        self.previous_state = 'FORWARD'

    def scan_callback(self, msg: LaserScan):
        front_ranges = list(msg.ranges[0:35]) + list(msg.ranges[-35:])
        left_ranges = list(msg.ranges[30:90])
        right_ranges = list(msg.ranges[-90:-30])

        valid_front = [r for r in front_ranges if msg.range_min < r < msg.range_max]
        valid_left = [r for r in left_ranges if msg.range_min < r < msg.range_max]
        valid_right = [r for r in right_ranges if msg.range_min < r < msg.range_max]

        self.left_clearance = (sum(valid_left) / len(valid_left) if valid_left else msg.range_max)
        self.right_clearance = (sum(valid_right) / len(valid_right) if valid_right else msg.range_max)

        min_dist = min(valid_front) if valid_front else float('inf')
        self.get_logger().info(f'Front min dist: {min_dist:.2f} m', throttle_duration_sec=1.0)
        
        if valid_front and min_dist < self.safety_distance:
            if not self.obstacle_detected:
                alert = String()
                alert.data = f'ALERT: Przeszkoda w odleglosci {min_dist:.2f} m!'
                self.obstacle_pub.publish(alert)
                self.get_logger().warn(alert.data)
            self.obstacle_detected = True
        else:
            self.obstacle_detected = False

    def control_loop(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return

        if self.state_start_time is None:
            self.state_start_time = now

        msg = TwistStamped()
        msg.header.stamp = now.to_msg()

        if self.obstacle_detected and self.state == 'FORWARD':
            self.previous_state = 'FORWARD'
            self.state = 'AVOID_TURN'
            self.avoid_start_yaw = self.current_yaw
            self.avoid_turn_dir = (
                1.0 if self.left_clearance >= self.right_clearance else -1.0
            )
            side_name = 'LEWO' if self.avoid_turn_dir > 0 else 'PRAWO'
            self.get_logger().info(f'Omijam przeszkodę w {side_name}.')

        elapsed = (now - self.state_start_time).nanoseconds / 1e9

        if self.state == 'FORWARD':
            if elapsed < self.drive_duration:
                msg.twist.linear.x = float(self.linear_speed)
            else:
                self.state = 'TURN'
                self.turn_start_yaw = self.current_yaw
                self.get_logger().info(f'Bok {self.sides_completed + 1}/4 ukończony — obrót 90°.')

        elif self.state == 'TURN':
            target = math.pi / 2.0
            turned = abs(self.normalize_angle(self.current_yaw - self.turn_start_yaw))
            remaining = target - turned
            if remaining > 0.02:
                msg.twist.angular.z = float(min(self.angular_speed, max(0.1, remaining * 1.5)))
            else:
                msg.twist.angular.z = 0.0
                self.sides_completed += 1
                if self.sides_completed >= 4:
                    self.state = 'DONE'
                    self.get_logger().info('Manewr kwadratu zakończony!')
                else:
                    self.state = 'FORWARD'
                    self.state_start_time = now

        elif self.state == 'AVOID_TURN':
            self.state_start_time += rclpy.duration.Duration(seconds=0.05)
            turned = abs(self.normalize_angle(self.current_yaw - self.avoid_start_yaw))
            if turned < (math.pi / 2.0):
                msg.twist.angular.z = float(self.avoid_turn_dir * self.angular_speed)
            else:
                self.state = 'AVOID_PASS'
                self.avoid_pass_start = now

        elif self.state == 'AVOID_PASS':
            self.state_start_time += rclpy.duration.Duration(seconds=0.05)
            pass_elapsed = (now - self.avoid_pass_start).nanoseconds / 1e9
            if self.obstacle_detected:
                msg.twist.linear.x = 0.0
            elif pass_elapsed < self.avoid_pass_duration:
                msg.twist.linear.x = float(self.linear_speed)
            else:
                self.state = 'AVOID_RETURN'
                self.avoid_start_yaw = self.current_yaw

        elif self.state == 'AVOID_RETURN':
            self.state_start_time += rclpy.duration.Duration(seconds=0.05)
            turned = abs(self.normalize_angle(self.current_yaw - self.avoid_start_yaw))
            if turned < (math.pi / 2.0):
                msg.twist.angular.z = float(-self.avoid_turn_dir * self.angular_speed)
            else:
                self.state = self.previous_state
                self.get_logger().info('Przeszkoda ominięta — wznawiam jazdę po kwadracie.')

        elif self.state == 'DONE':
            msg.twist.linear.x = 0.0
            msg.twist.angular.z = 0.0

        self.cmd_vel_pub.publish(msg)

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_angle(angle):
            return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = SquareDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_vel_pub.publish(TwistStamped())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
