#!/usr/bin/env python3
import math
import struct
import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class LD14Node(Node):
    def __init__(self):
        super().__init__('ld14_node')

        # Parameters
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'laser')
        # 0, 90, 180, 270: xoay m\u1ea3ng d\u1eef li\u1ec7u LiDAR cho kh\u1edbp h\u01b0\u1edbng g\u1eafn th\u1ef1c t\u1ebf
        self.declare_parameter('yaw_offset_deg', 0)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.yaw_offset_deg = int(self.get_parameter('yaw_offset_deg').value) % 360

        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Opened {port} @ {baud} bps')
        except serial.SerialException as e:
            self.get_logger().error(f'Cannot open serial: {e}')
            raise

        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.buffer = bytearray()
        self.scan_data = [float('inf')] * 360
        self.prev_start_angle = 0.0

        self.timer = self.create_timer(0.02, self.read_and_process)
        self.get_logger().info('LD14 node started, waiting for data...')

    def read_and_process(self):
        if self.ser.in_waiting > 0:
            self.buffer.extend(self.ser.read(self.ser.in_waiting))

        while len(self.buffer) >= 47:
            idx = self.buffer.find(b'\x54\x2c')
            if idx == -1:
                self.buffer.clear()
                break
            if idx > 0:
                self.buffer = self.buffer[idx:]

            if len(self.buffer) < 47:
                break

            packet = bytes(self.buffer[:47])
            self.buffer = self.buffer[47:]

            self._process_packet(packet)

    def _process_packet(self, packet):
        start_angle = struct.unpack('<H', packet[4:6])[0] / 100.0
        end_angle = struct.unpack('<H', packet[42:44])[0] / 100.0

        if end_angle < start_angle:
            end_angle += 360.0

        # Ph\u00e1t hi\u1ec7n v\u00f2ng qu\u00e9t m\u1edbi
        if start_angle < self.prev_start_angle and self.prev_start_angle > 300:
            self._publish_scan()
            self.scan_data = [float('inf')] * 360

        self.prev_start_angle = start_angle

        for i in range(12):
            offset = 6 + i * 3
            dist_mm = struct.unpack('<H', packet[offset:offset+2])[0]
            angle = start_angle + (end_angle - start_angle) * (i / 11.0)

            if dist_mm > 0:
                bin_idx = int(angle) % 360
                dist_m = dist_mm / 1000.0
                if dist_m < self.scan_data[bin_idx]:
                    self.scan_data[bin_idx] = dist_m

    def _publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / 360.0
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / 6.0
        scan.range_min = 0.02
        scan.range_max = 12.0

        # Xoay m\u1ea3ng d\u1eef li\u1ec7u theo yaw_offset_deg
        shift = self.yaw_offset_deg % 360
        if shift == 0:
            ranges = list(self.scan_data)
        else:
            ranges = self.scan_data[shift:] + self.scan_data[:shift]

        scan.ranges = ranges
        self.pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LD14Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
