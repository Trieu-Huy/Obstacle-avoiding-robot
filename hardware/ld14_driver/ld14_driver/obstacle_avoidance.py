#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


ST_FORWARD = 0
ST_TURN = 1
ST_BACKUP = 2


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        # ================= PARAMETERS =================

        self.declare_parameter('safe_distance', 0.35)
        self.declare_parameter('clear_distance', 0.65)
        self.declare_parameter('side_clear_distance', 0.35)

        self.declare_parameter('forward_speed', 0.18)
        self.declare_parameter('turn_speed', 0.8)
        self.declare_parameter('backward_speed', 0.10)

        self.declare_parameter('min_turn_time', 0.6)
        self.declare_parameter('backup_time', 0.5)

        self.safe_dist = self.get_parameter(
            'safe_distance').value

        self.clear_dist = self.get_parameter(
            'clear_distance').value

        self.side_clear_dist = self.get_parameter(
            'side_clear_distance').value

        self.forward_spd = self.get_parameter(
            'forward_speed').value

        self.turn_spd = self.get_parameter(
            'turn_speed').value

        self.backward_spd = self.get_parameter(
            'backward_speed').value

        self.min_turn_t = self.get_parameter(
            'min_turn_time').value

        self.backup_t = self.get_parameter(
            'backup_time').value

        # ================= ROS =================

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_cb,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.latest_scan = None
        self.last_scan_t = self.get_clock().now()

        self.timer = self.create_timer(0.1, self.loop)

        # ================= STATE MACHINE =================

        self.state = ST_FORWARD
        self.state_start = self.get_clock().now()

        # +1: quay tr\u00e1i
        # -1: quay ph\u1ea3i
        self.turn_dir = 1.0

        self.clear_count = 0

        self.get_logger().info(
            'Obstacle Avoidance 7-Zone Started'
        )

    # ==================================================
    # NORMALIZE ANGLE
    # ==================================================

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    # ==================================================
    # LIDAR CALLBACK
    # ==================================================

    def scan_cb(self, msg):

        self.latest_scan = msg
        self.last_scan_t = self.get_clock().now()

    # ==================================================
    # MIN DISTANCE IN ANGULAR SECTOR
    # ==================================================

    def min_dist(self, scan, angle_min_deg, angle_max_deg):

        amin = math.radians(angle_min_deg)
        amax = math.radians(angle_max_deg)

        min_distance = float('inf')
        valid_count = 0

        for i, r in enumerate(scan.ranges):

            angle = (
                scan.angle_min +
                i * scan.angle_increment
            )

            angle = self.normalize_angle(angle)

            if amin <= angle <= amax:

                if (
                    math.isfinite(r)
                    and r >= max(0.03, scan.range_min)
                    and r <= scan.range_max
                ):

                    min_distance = min(min_distance, r)
                    valid_count += 1

        # Kh\u00f4ng c\u00f3 \u0111i\u1ec3m h\u1ee3p l\u1ec7:
        # Xem v\u00f9ng n\u00e0y l\u00e0 ch\u01b0a x\u00e1c \u0111\u1ecbnh, kh\u00f4ng coi l\u00e0 tr\u1ed1ng.
        if valid_count == 0:
            return 0.0

        return min_distance

    # ==================================================
    # GET ALL 7 ZONES
    # ==================================================

    def get_zones(self, scan):

        zones = {}

        zones['front'] = self.min_dist(
            scan, -25, 25
        )

        zones['front_left'] = self.min_dist(
            scan, -60, -25
        )

        zones['front_right'] = self.min_dist(
            scan, 25, 60
        )

        zones['left'] = self.min_dist(
            scan, -120, -60
        )

        zones['right'] = self.min_dist(
            scan, 60, 120
        )

        zones['rear_left'] = self.min_dist(
            scan, -180, -120
        )

        zones['rear_right'] = self.min_dist(
            scan, 120, 180
        )

        return zones

    # ==================================================
    # EVALUATE LEFT / RIGHT CLEARANCE
    # ==================================================

    def evaluate_direction(self, zones):

        # H\u00e0nh lang b\u00ean tr\u00e1i
        left_score = min(
            zones['front_left'],
            zones['left']
        )

        # H\u00e0nh lang b\u00ean ph\u1ea3i
        right_score = min(
            zones['front_right'],
            zones['right']
        )

        return left_score, right_score

    # ==================================================
    # SELECT TURN DIRECTION
    # ==================================================

    def choose_turn_direction(self, zones):

        left_score, right_score = self.evaluate_direction(
            zones
        )

        left_clear = (
            left_score >= self.side_clear_dist
        )

        right_clear = (
            right_score >= self.side_clear_dist
        )

        # C\u1ea3 hai b\u00ean \u0111\u1ec1u th\u00f4ng tho\u00e1ng:
        # Ch\u1ecdn b\u00ean c\u00f3 kho\u1ea3ng tr\u1ed1ng l\u1edbn h\u01a1n.
        if left_clear and right_clear:

            if left_score > right_score:
                self.turn_dir = 1.0

            elif right_score > left_score:
                self.turn_dir = -1.0

            # N\u1ebfu b\u1eb1ng nhau, gi\u1eef h\u01b0\u1edbng quay tr\u01b0\u1edbc \u0111\u00f3.

        # Ch\u1ec9 b\u00ean tr\u00e1i th\u00f4ng tho\u00e1ng
        elif left_clear:

            self.turn_dir = 1.0

        # Ch\u1ec9 b\u00ean ph\u1ea3i th\u00f4ng tho\u00e1ng
        elif right_clear:

            self.turn_dir = -1.0

        # C\u1ea3 hai \u0111\u1ec1u ch\u1eadt:
        # Ch\u1ecdn b\u00ean \u00edt ch\u1eadt h\u01a1n sau khi l\u00f9i.
        else:

            if left_score > right_score:
                self.turn_dir = 1.0

            elif right_score > left_score:
                self.turn_dir = -1.0

        return left_score, right_score

    # ==================================================
    # MAIN CONTROL LOOP
    # ==================================================

    def loop(self):

        cmd = Twist()

        # Ch\u01b0a c\u00f3 d\u1eef li\u1ec7u LiDAR
        if self.latest_scan is None:

            self.pub.publish(cmd)
            return

        now = self.get_clock().now()

        # Ki\u1ec3m tra d\u1eef li\u1ec7u LiDAR b\u1ecb m\u1ea5t
        elapsed_scan = (
            now - self.last_scan_t
        ).nanoseconds / 1e9

        if elapsed_scan > 1.0:

            self.clear_count = 0
            self.pub.publish(cmd)
            return

        # L\u1ea5y kho\u1ea3ng c\u00e1ch c\u00e1c v\u00f9ng
        zones = self.get_zones(self.latest_scan)

        front = zones['front']

        left_score, right_score = (
            self.evaluate_direction(zones)
        )

        state_elapsed = (
            now - self.state_start
        ).nanoseconds / 1e9

        # ================= LOG =================

        def fmt(x):

            return f'{x:.2f}' if math.isfinite(x) else 'inf'

        state_name = {
            ST_FORWARD: 'FORWARD',
            ST_TURN: 'TURN',
            ST_BACKUP: 'BACKUP'
        }

        self.get_logger().info(
            f"State={state_name[self.state]} | "
            f"F={fmt(front)} | "
            f"FL={fmt(zones['front_left'])} | "
            f"FR={fmt(zones['front_right'])} | "
            f"L={fmt(zones['left'])} | "
            f"R={fmt(zones['right'])} | "
            f"LS={fmt(left_score)} | "
            f"RS={fmt(right_score)}",
            throttle_duration_sec=0.3
        )

        # ==================================================
        # STATE 1: FORWARD
        # ==================================================

        if self.state == ST_FORWARD:

            if front < self.safe_dist:

                left_score, right_score = (
                    self.choose_turn_direction(zones)
                )

                self.clear_count = 0

                # Hai b\u00ean \u0111\u1ec1u qu\u00e1 ch\u1eadt -> l\u00f9i
                if (
                    left_score < self.side_clear_dist
                    and
                    right_score < self.side_clear_dist
                ):

                    self.state = ST_BACKUP

                    self.get_logger().warn(
                        'Both sides blocked -> BACKUP'
                    )

                else:

                    self.state = ST_TURN

                    direction = (
                        'LEFT' if self.turn_dir > 0
                        else 'RIGHT'
                    )

                    self.get_logger().info(
                        f'Turn {direction}'
                    )

                self.state_start = now

            else:

                cmd.linear.x = self.forward_spd
                cmd.angular.z = 0.0

        # ==================================================
        # STATE 2: BACKUP
        # ==================================================

        elif self.state == ST_BACKUP:

            if state_elapsed < self.backup_t:

                cmd.linear.x = -self.backward_spd
                cmd.angular.z = 0.0

            else:

                # \u0110\u00e1nh gi\u00e1 l\u1ea1i hai b\u00ean sau khi l\u00f9i
                left_score, right_score = (
                    self.choose_turn_direction(zones)
                )

                self.state = ST_TURN
                self.state_start = now
                self.clear_count = 0

                direction = (
                    'LEFT' if self.turn_dir > 0
                    else 'RIGHT'
                )

                self.get_logger().info(
                    f'Backup complete -> Turn {direction}'
                )

        # ==================================================
        # STATE 3: TURN
        # ==================================================

        elif self.state == ST_TURN:

            # Ph\u1ea3i quay \u0111\u1ee7 th\u1eddi gian t\u1ed1i thi\u1ec3u
            if state_elapsed < self.min_turn_t:

                cmd.linear.x = 0.0
                cmd.angular.z = (
                    self.turn_dir * self.turn_spd
                )

            else:

                # Ki\u1ec3m tra ph\u00eda tr\u01b0\u1edbc
                if front > self.clear_dist:

                    self.clear_count += 1

                else:

                    self.clear_count = 0

                # Ph\u00eda tr\u01b0\u1edbc tr\u1ed1ng 3 chu k\u1ef3 li\u00ean ti\u1ebfp
                if self.clear_count >= 3:

                    self.state = ST_FORWARD
                    self.state_start = now

                    self.clear_count = 0

                    cmd.linear.x = self.forward_spd
                    cmd.angular.z = 0.0

                    self.get_logger().info(
                        'Front clear -> FORWARD'
                    )

                else:

                    cmd.linear.x = 0.0
                    cmd.angular.z = (
                        self.turn_dir * self.turn_spd
                    )

        self.pub.publish(cmd)


# ======================================================
# MAIN
# ======================================================

def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.pub.publish(Twist())

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
