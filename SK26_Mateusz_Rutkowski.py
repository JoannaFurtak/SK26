import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


# normalizacja kąta do [-pi, pi]
def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class SquareDriver(Node):
    # stany maszyny stanów: jazda prosto, obrót, koniec
    FORWARD, TURN, DONE = 'FORWARD', 'TURN', 'DONE'

    def __init__(self):
        super().__init__('square_driver')

        self.declare_parameter('side_length', 1.0)       # dł boku kwadratu [m]
        self.declare_parameter('linear_speed', 0.15)     # prędkość liniowa [m/s]
        self.declare_parameter('angular_speed', 0.5)     # prędkość kątowa [rad/s]
        self.declare_parameter('safety_distance', 0.30)  # granica dla przeszkód [m]
        self.declare_parameter('sides', 4)               # liczba boków

        self.side = self.get_parameter('side_length').value
        self.v = self.get_parameter('linear_speed').value
        self.w = self.get_parameter('angular_speed').value
        self.safety = self.get_parameter('safety_distance').value
        self.total_sides = self.get_parameter('sides').value

        # publisher prędkości, publisher alertu o przeszkodzie i subskrypcje /odom oraz /scan
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.obs_pub = self.create_publisher(String, '/obstacle_detected', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.control_loop) 

        # aktualny stan z /odom
        self.x = self.y = self.yaw = 0.0
        self.have_odom = False
        self.obstacle = False

        self.state = self.FORWARD
        self.sides_done = 0
        self.start_x = self.start_y = 0.0
        self.target_yaw = 0.0
        self.new_leg = True     # czy zaczynamy nowy bok

    # odczytanie pozycji i obrotu z /odom
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        # wyliczenie kąta obrotu (yaw)
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.have_odom = True

    # odczytanie lidaru i wykrywanie przeszkód
    def scan_cb(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return
        cone = int(math.radians(30) / msg.angle_increment)
        front = list(msg.ranges[:cone]) + list(msg.ranges[-cone:])
        # odrzucenie nieskończonych i niepoprawnych pomiarów
        valid = [r for r in front
                 if math.isfinite(r) and msg.range_min < r < msg.range_max]
        closest = min(valid) if valid else float('inf')

        detected = closest < self.safety
        if detected and not self.obstacle:
            text = f'Obstacle detected at {closest:.2f} m'
            self.obs_pub.publish(String(data=text))
            self.get_logger().warn(text)
        elif not detected and self.obstacle:
            self.get_logger().info('Obstacle cleared')
        self.obstacle = detected

    # publish prędkości
    def send(self, twist):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist = twist
        self.cmd_pub.publish(msg)

    def stop(self):
        if rclpy.ok():
            self.send(Twist())

    def control_loop(self):
        # czekamy na pierwsze dane z /odom
        if not self.have_odom or self.state == self.DONE:
            return

        cmd = Twist()

        if self.state == self.FORWARD:
            # zapamiętanie punktu startu nowego boku
            if self.new_leg:
                self.start_x, self.start_y = self.x, self.y
                self.new_leg = False
            travelled = math.hypot(self.x - self.start_x, self.y - self.start_y)

            # przeszkoda: stop i czekanie aż droga będzie wolna
            if self.obstacle:
                self.stop()
                return
            # koniec boku: stop i przejście do obrotu o 90 stopni
            if travelled >= self.side:
                self.stop()
                self.target_yaw = normalize_angle(self.yaw + math.pi / 2)
                self.state = self.TURN
                return
            cmd.linear.x = max(0.03, min(self.v, 2.0 * (self.side - travelled)))

        elif self.state == self.TURN:
            # błąd kąta do docelowego kursu
            err = normalize_angle(self.target_yaw - self.yaw)
            if abs(err) < math.radians(1.0):
                self.stop()
                self.sides_done += 1
                self.get_logger().info(f'Side {self.sides_done}/{self.total_sides} done')
                if self.sides_done >= self.total_sides:
                    self.state = self.DONE
                    self.get_logger().info('Square finished')
                else:
                    self.state = self.FORWARD
                    self.new_leg = True
                return
            cmd.angular.z = max(0.05, min(self.w, 1.5 * abs(err))) * math.copysign(1.0, err)

        self.send(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SquareDriver()
    try:
        while rclpy.ok() and node.state != node.DONE:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()