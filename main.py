import sys
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MoveSquare(Node):
    def __init__(self):
        super().__init__('move_square')

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Parametry manewru
        self.max_v_lin = 0.22
        self.min_v_lin = 0.04
        self.max_v_ang = 0.5
        self.min_v_ang = 0.07

        self.r = 1.0
        self.angle = math.pi / 2.0
        self.settle_dur = 0.2

        # Nastawy regulatorów
        self.kp_lin = 1.0
        self.kp_ang = 1.8
        self.kp_heading = 1.5  # trzymanie kursu podczas jazdy prosto

        # Aktualny stan z /odom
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

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

        if not self.has_odom:
            self.start_x = self.x
            self.start_y = self.y
            self.start_yaw = self.yaw
            self.has_odom = True
            self.get_logger().info('Odom ready. Starting square.')

    def publish_vel(self, linear_x: float = 0.0, angular_z: float = 0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.pub.publish(msg)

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

            cmd_v = max(self.min_v_lin, min(self.max_v_lin, self.kp_lin * dist_error))
            heading_err = normalize_angle(self.start_yaw - self.yaw)
            cmd_w = max(-self.max_v_ang, min(self.max_v_ang, self.kp_heading * heading_err))
            self.publish_vel(linear_x=cmd_v, angular_z=cmd_w)

        elif self.state == 'TURN':
            turned = abs(normalize_angle(self.yaw - self.start_yaw))
            ang_error = self.angle - turned

            if ang_error <= 0.0:
                self.sides_done += 1
                next_s = 'FORWARD' if self.sides_done < 4 else 'DONE'
                self._enter_settle(next_s, now)
                return

            cmd_w = max(self.min_v_ang, min(self.max_v_ang, self.kp_ang * ang_error))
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