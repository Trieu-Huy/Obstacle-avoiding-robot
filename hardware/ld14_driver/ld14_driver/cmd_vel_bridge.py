#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial

class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.declare_parameter('port', '/dev/ttyAMA2')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('mode', 'key')

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baudrate').value
        self.mode = self.get_parameter('mode').value.lower()

        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        self.get_logger().info(f'\u0110\u00e3 m\u1edf {self.port} @ {self.baud}')

        if self.mode == 'lidar':
            self.ser.write(b"LIDAR\n")
        else:
            self.ser.write(b"KEY\n")

        self.v = 0.0
        self.w = 0.0

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.timer = self.create_timer(0.1, self.send_loop)  # g\u1eedi l\u1eb7p 10Hz

    def cmd_cb(self, msg):
        self.v = msg.linear.x
        self.w = msg.angular.z

    def send_loop(self):
        try:
            self.ser.write(f"V:{self.v:.2f},W:{self.w:.2f}\n".encode())
        except Exception as e:
            self.get_logger().error(f'UART write error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.ser.write(b"STOP\n")
            node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
