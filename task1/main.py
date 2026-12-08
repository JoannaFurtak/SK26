import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

class MoveSquare(Node):
    def __init__(self):
        super().__init__('move_square')

        # publishing topic
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # motion parameters 
        self.v_lin = 0.5
        self.v_ang = 1.0
        self.r = 1.0
        self.angle = math.pi / 2.0

        # duration of actions
        self.forward_dur = self.r / self.v_lin
        self.turn_dur = self.angle / self.v_ang

        # state of action
        self.state = 'FORWARD'
        self.sides_done = 0
        self.state_start_time = self.get_clock().now()

        # starting the motion
        self.timer = self.create_timer(0.1, self.move_in_square)
        self.get_logger().info('starting to move in a square...')
        
    def publish_vel(self, linear_x: float = 0.0, angular_z: float = 0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.pub.publish(msg)

    def move_in_square(self):
        now = self.get_clock().now()
        elapsed = (now - self.state_start_time).nanoseconds / 1e9

        if self.sides_done >= 4:
            self.stop_robot()
            self.timer.cancel()
            return

        if self.state == 'FORWARD':
            if elapsed < self.forward_dur:
                self.publish_vel(linear_x=self.v_lin)
            else:
                self.state = 'TURN'
                self.state_start_time = now

        elif self.state == 'TURN':
            if elapsed < self.turn_dur:
                self.publish_vel(angular_z=self.v_ang)
            else:
                self.sides_done += 1
                self.state = 'FORWARD'
                self.state_start_time = now

    def stop_robot(self):
        self.publish_vel(0.0, 0.0)

def main():
    rclpy.init()
    node = MoveSquare()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
