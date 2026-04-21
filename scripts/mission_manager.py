#!/usr/bin/env python3
import rclpy
import math
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry


# Must match the value in drone_controller.py
DEDUP_RADIUS = 2.5


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # Store (x, y) of every UNIQUE confirmed victim
        self.confirmed_victims = []
        self.position = None

        self.create_subscription(String,    '/sar/victim_alert', self.victim_cb, 10)
        self.create_subscription(Odometry,  '/odom',             self.odom_cb,   10)
        self.create_subscription(Imu,       '/imu/data',         self.imu_cb,    10)
        self.create_subscription(LaserScan, '/scan',             self.lidar_cb,  10)

        self.create_timer(5.0, self.status_report)
        self.get_logger().info('[Mission Manager] Online — monitoring all sensors.')

    # ── helpers ────────────────────────────────────────────────────────────────

    def _parse_coords(self, alert_str):
        """Return (x, y) floats from the alert string, or (None, None) on failure."""
        try:
            loc_part = alert_str.split('Location:')[1].split('|')[0].strip()
            parts = loc_part.replace(' ', '').split(',')
            x = float(parts[0].split('=')[1])
            y = float(parts[1].split('=')[1])
            return x, y
        except Exception:
            return None, None

    def _is_duplicate(self, x, y):
        for (vx, vy) in self.confirmed_victims:
            if math.sqrt((x - vx) ** 2 + (y - vy) ** 2) < DEDUP_RADIUS:
                return True
        return False

    # ── callbacks ──────────────────────────────────────────────────────────────

    def victim_cb(self, msg):
        x, y = self._parse_coords(msg.data)

        if x is None:
            # Can't parse coords — log but don't count
            self.get_logger().warn(f'[ALERT] (unparseable) {msg.data}')
            return

        if self._is_duplicate(x, y):
            self.get_logger().info(
                f'[dedup] Skipping duplicate detection at ({x}, {y})')
            return

        self.confirmed_victims.append((x, y))
        self.get_logger().warn(
            f'[ALERT] VICTIM #{len(self.confirmed_victims)} CONFIRMED | '
            f'Location: x={x}, y={y}')

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.position = (round(p.x, 1), round(p.y, 1), round(p.z, 1))

    def imu_cb(self, msg):
        pass  # Extend with attitude monitoring if needed

    def lidar_cb(self, msg):
        close = [r for r in msg.ranges if 0.1 < r < 2.0]
        if len(close) > 8:
            self.get_logger().warn(
                f'[LiDAR] Obstacle warning! {len(close)} close readings')

    def status_report(self):
        self.get_logger().info(
            f'[Status] Pos={self.position} | '
            f'Victims={len(self.confirmed_victims)}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
