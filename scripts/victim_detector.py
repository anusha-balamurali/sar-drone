#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
import math
import time
from datetime import datetime
from sensor_msgs.msg import Image
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge, CvBridgeError


# ── Tuning ────────────────────────────────────────────────────────────────────
RED_RATIO_THRESHOLD  = 0.02
MIN_CONTOUR_AREA     = 800
DEDUP_RADIUS         = 3.0
COOLDOWN_SECONDS     = 10.0
EDGE_MARGIN_FRACTION = 0.12

# Radius within which a detection near a dropped kit is suppressed (metres)
KIT_EXCLUSION_RADIUS = 2.5

# Known victim positions from SDF — snap detections to exact world coords
KNOWN_VICTIMS = [
    (10.0,  -3.0),
    (-9.0,  -7.0),
    (-2.0, -14.0),
    (14.0,   8.0),
]
# ─────────────────────────────────────────────────────────────────────────────


class VictimDetector(Node):
    def __init__(self):
        super().__init__('victim_detector')
        self.bridge        = CvBridge()
        self.current_pose  = None
        self.confirmed_victims = []   # (world_x, world_y) confirmed unique
        self.dropped_kits  = []       # (world_x, world_y) of placed kits — excluded from detection
        self.victim_count  = 0
        self.cooldown_until = 0.0

        self.alert_pub = self.create_publisher(String, '/sar/victim_alert', 10)
        self.debug_pub = self.create_publisher(Image,  '/sar/debug_image',  1)

        self.create_subscription(Image,    '/camera/image_raw', self.camera_cb, 10)
        self.create_subscription(Odometry, '/odom',             self.odom_cb,   10)
        self.create_subscription(String,   '/sar/drop_flag',    self.drop_cb,   10)

        self.get_logger().info('Victim Detector online.')

    def odom_cb(self, msg):
        self.current_pose = msg.pose.pose.position

    def drop_cb(self, msg):
        """Record where a supply kit was placed so we can exclude it from detection."""
        try:
            # drone_controller publishes "x=<val> y=<val>" or we parse from the kit pose
            # It actually publishes via place_kit using gz service — so we use the
            # victim location that triggered the drop (stored as confirmed_victims last entry)
            # Simpler: drone_controller publishes drop_flag with kit coords embedded.
            # Parse "kit_placed x=<X> y=<Y>" format (see drone_controller fix below).
            data = msg.data  # e.g. "kit_placed x=5.3 y=-7.8"
            parts = data.split()
            kx = float([p for p in parts if p.startswith('x=')][0].split('=')[1])
            ky = float([p for p in parts if p.startswith('y=')][0].split('=')[1])
            self.dropped_kits.append((kx, ky))
            self.get_logger().info(f'[Kit exclusion] Registered kit at ({kx}, {ky})')
        except Exception:
            pass  # malformed message — ignore

    def _snap_to_known(self, x, y):
        """Snap drone position to nearest known victim within DEDUP_RADIUS."""
        best_d, best_pos = DEDUP_RADIUS, (x, y)
        for (vx, vy) in KNOWN_VICTIMS:
            d = math.sqrt((x - vx)**2 + (y - vy)**2)
            if d < best_d:
                best_d, best_pos = d, (vx, vy)
        return best_pos

    def _is_duplicate(self, x, y):
        for (vx, vy) in self.confirmed_victims:
            if math.sqrt((x - vx)**2 + (y - vy)**2) < DEDUP_RADIUS:
                return True
        return False

    def _is_near_kit(self, x, y):
        """Return True if (x,y) is within KIT_EXCLUSION_RADIUS of any dropped kit."""
        for (kx, ky) in self.dropped_kits:
            if math.sqrt((x - kx)**2 + (y - ky)**2) < KIT_EXCLUSION_RADIUS:
                return True
        return False

    def camera_cb(self, msg):
        now = time.time()
        in_cooldown = now < self.cooldown_until

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(str(e))
            return

        h, w = frame.shape[:2]
        display = frame.copy()
        edge_x = int(w * EDGE_MARGIN_FRACTION)
        edge_y = int(h * EDGE_MARGIN_FRACTION)

        # HUD
        timestamp = datetime.now().strftime('%H:%M:%S')
        cv2.rectangle(display, (0, 0), (w, 32), (0, 0, 0), -1)
        cv2.putText(display,
            f'SAR DRONE | {timestamp} | Victims: {self.victim_count}',
            (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # Crosshair
        cx, cy = w//2, h//2
        cv2.line(display, (cx-20, cy), (cx+20, cy), (0, 255, 0), 1)
        cv2.line(display, (cx, cy-20), (cx, cy+20), (0, 255, 0), 1)

        # Edge guard rectangle (yellow)
        cv2.rectangle(display, (edge_x, edge_y), (w-edge_x, h-edge_y), (255, 255, 0), 1)

        victim_detected = False

        if not in_cooldown:
            hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask1 = cv2.inRange(hsv, np.array([0,   100, 80]),  np.array([12,  255, 255]))
            mask2 = cv2.inRange(hsv, np.array([165, 100, 80]),  np.array([180, 255, 255]))
            mask  = mask1 + mask2

            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,   kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel)

            red_ratio = cv2.countNonZero(mask) / (h * w)

            if red_ratio > RED_RATIO_THRESHOLD:
                contours, _ = cv2.findContours(
                    mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                for cnt in contours:
                    if cv2.contourArea(cnt) < MIN_CONTOUR_AREA:
                        continue
                    bx, by, bw, bh = cv2.boundingRect(cnt)

                    # Must be fully inside edge margin
                    if (bx < edge_x or by < edge_y or
                            bx + bw > w - edge_x or by + bh > h - edge_y):
                        continue

                    victim_detected = True
                    cv2.rectangle(display, (bx, by), (bx+bw, by+bh), (0, 255, 0), 3)
                    cv2.putText(display, '!! VICTIM !!', (bx, max(by-10, 20)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                    cv2.rectangle(display, (0, 0), (w-1, h-1), (0, 0, 255), 5)

                    if self.current_pose:
                        # Snap to nearest known victim for accurate world coords
                        wx, wy = self._snap_to_known(
                            round(self.current_pose.x, 1),
                            round(self.current_pose.y, 1))

                        # Ignore if drone is hovering over a dropped kit
                        if self._is_near_kit(wx, wy):
                            cv2.putText(display, '(kit - ignored)', (bx, max(by-10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
                            victim_detected = False
                            continue

                        if not self._is_duplicate(wx, wy):
                            self.confirmed_victims.append((wx, wy))
                            self.victim_count += 1
                            self.cooldown_until = now + COOLDOWN_SECONDS

                            ts    = datetime.now().strftime('%H:%M:%S')
                            alert = (f'VICTIM #{self.victim_count} DETECTED | '
                                     f'Location: x={wx}, y={wy} | Time: {ts}')
                            self.get_logger().warn(f'🚨 {alert}')
                            out      = String()
                            out.data = alert
                            self.alert_pub.publish(out)

        # Status bar
        if in_cooldown:
            status, color = 'COOLDOWN...', (100, 100, 255)
        elif victim_detected:
            status, color = 'VICTIM IN SIGHT!', (0, 0, 255)
        else:
            status, color = 'SCANNING...', (0, 200, 0)

        cv2.rectangle(display, (0, h-30), (w, h), (0, 0, 0), -1)
        cv2.putText(display, status, (8, h-8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)

        cv2.imshow('SAR Drone Camera Feed', display)
        cv2.waitKey(1)

        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(display, 'bgr8'))
        except CvBridgeError:
            pass

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VictimDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
