import sys
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# normalizacja do [-pi, pi]
def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


# wyliczenie obrotu kąta z wektora kwaternionu
def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MoveSquare(Node):
    def __init__(self):
        super().__init__('move_square')

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.obstacle_pub = self.create_publisher(String, '/obstacle_detected', 10)
        
        # parametry manewrów
        self.max_v_lin = 0.22
        self.min_v_lin = 0.05
        self.max_v_ang = 0.7
        self.min_v_ang = 0.05

        self.r = 1.0                        # dł boku kwadratu
        self.angle = math.pi / 2.0          # kąt obrotu
        self.settle_dur = 0.2               # czas na stop między stanami jazdy/ obrotu
        self.obstacle_r = 0.5               # granica dla przeszkód
        self.fov = math.radians(60.0)

        self.obstacle_active = False
        self.closest_obstacle_dist: float | None = None
        self.closest_obstacle_ang: float | None = None
        self.obstacle_alert_period = 1.0
        self.last_obstacle_alert_time = None

        # wartości regulatorów proporcjonalnych
        self.kp_lin = 1.0
        self.kp_ang = 1.8
        self.kp_heading = 1.5                           # trzymanie kursu podczas jazdy prosto

        # aktualny stan z /odom
        self.has_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0

        self.state = 'FORWARD'
        self.next_state = 'TURN'
        self.settle_start = self.get_clock().now()
        self.sides_done = 0

        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info('Waiting for /odom...')

    # odczytanie z /odom
    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

        if not self.has_odom:
            self.start_x = self.x
            self.start_y = self.y
            self.start_yaw = self.yaw
            self.has_odom = True
            self.get_logger().info('Odom ready. Starting the square.')

    def scan_callback(self, msg: LaserScan):
        if not msg.ranges or msg.angle_increment == 0.0:
            self.obstacle_active = False
            self.closest_obstacle_dist = None
            self.closest_obstacle_ang = None
            return
    
        valid_ranges = []

        for i, dist in enumerate(msg.ranges):
            if math.isfinite(dist) and msg.range_min <= dist <= msg.range_max:
                angle = math.remainder(msg.angle_min + i * msg.angle_increment, math.tau)   # znormalizowany do [-pi, pi]
                if abs(angle) <= 0.5 * self.fov:
                    valid_ranges.append((angle, dist))

        if valid_ranges:
            closest = min(valid_ranges, key=lambda item: item[1])
            self.closest_obstacle_dist = float(closest[1])
            self.closest_obstacle_ang = float(closest[0])
            self.obstacle_active = (self.closest_obstacle_dist <= self.obstacle_r)
        else:
            self.obstacle_active = False
            self.closest_obstacle_dist = None
            self.closest_obstacle_ang = None

    # publish prędkości
    def publish_vel(self, linear_x: float = 0.0, angular_z: float = 0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.pub.publish(msg)

    # publish przeszkody
    def publish_obstacle(self, dist: float, angle_rad: float):
        angle_deg = math.degrees(angle_rad)
        msg = String()
        msg.data = f'Obstacle detected in {dist:.2f} meters at {angle_deg:.1f} deg'
        self.obstacle_pub.publish(msg)

    # wejście w stan pośredni
    def _enter_settle(self, next_state: str, now):
        self.stop_robot()
        self.state = 'SETTLE'
        self.next_state = next_state
        self.settle_start = now

    def control_loop(self):
        if not self.has_odom:
            return

        if self.sides_done >= 4:
            self.stop_robot()
            self.timer.cancel()
            self.get_logger().info('Square completed.')
            return

        if self.obstacle_active:
            self.stop_robot()

            if self.closest_obstacle_ang is not None and self.closest_obstacle_dist is not None:
                now = self.get_clock().now()
                should_alert = (
                    self.last_obstacle_alert_time is None
                    or (now - self.last_obstacle_alert_time).nanoseconds / 1e9 >= self.obstacle_alert_period
                )
                if should_alert:
                    self.publish_obstacle(self.closest_obstacle_dist, self.closest_obstacle_ang)
                    self.get_logger().warning(
                        f'Obstacle detected at {self.closest_obstacle_dist:.2f} m '
                        f'({math.degrees(self.closest_obstacle_ang):.1f} deg)'
                    )
                    self.last_obstacle_alert_time = now

            if self.state == 'SETTLE':
                self.settle_start = self.get_clock().now()

            return

        now = self.get_clock().now()

        if self.state == 'SETTLE':
            self.stop_robot()
            elapsed = (now - self.settle_start).nanoseconds / 1e9
            if elapsed >= self.settle_dur:
                self.start_x = self.x
                self.start_y = self.y
                self.start_yaw = self.yaw
                self.state = self.next_state
            return

        if self.state == 'FORWARD':
            traveled = math.hypot(self.x - self.start_x, self.y - self.start_y)
            dist_error = self.r - traveled

            if dist_error <= 0.0:
                self._enter_settle('TURN', now)
                return

            cmd_v = max(self.min_v_lin, min(self.max_v_lin, self.kp_lin * dist_error))          # target liniowej biorąc pod uwagę dystans do końca boku
            heading_err = normalize_angle(self.start_yaw - self.yaw)
            cmd_w = max(-self.max_v_ang, min(self.max_v_ang, self.kp_heading * heading_err))    # korekta kątowej biorąc pod uwagę odchylenie od kursu
            self.publish_vel(linear_x=cmd_v, angular_z=cmd_w)

        elif self.state == 'TURN':
            turned = abs(normalize_angle(self.yaw - self.start_yaw))
            ang_error = self.angle - turned

            if ang_error <= 0.0:
                self.sides_done += 1
                next_s = 'FORWARD' if self.sides_done < 4 else 'DONE'
                self._enter_settle(next_s, now)
                return

            cmd_w = max(self.min_v_ang, min(self.max_v_ang, self.kp_ang * ang_error))           # target kątowej biorąc pod uwagę pozostały kąt
            self.publish_vel(angular_z=cmd_w)

        elif self.state == 'DONE':
            self.stop_robot()
            self.timer.cancel()
            self.get_logger().info('Square completed.')

    def stop_robot(self):
        self.publish_vel(0.0, 0.0)


def main():
    rclpy.init(args=sys.argv)
    node = MoveSquare()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()