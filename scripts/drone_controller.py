#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import subprocess
import threading
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String


# ── Known victim world positions (from disaster_world.sdf) ───────────────────
KNOWN_VICTIMS = {
    'victim_1': (10.0,  -3.0),
    'victim_2': (-9.0,  -7.0),
    'victim_3': (-2.0, -14.0),
    'victim_4': (14.0,   8.0),
}

KIT_NAMES = ['supply_kit_1', 'supply_kit_2', 'supply_kit_3', 'supply_kit_4']

DEDUP_RADIUS   = 3.0
PATH_RECORD_HZ = 2.0   # record a point every 0.5 s
MAP_REFRESH_HZ = 2.0   # redraw the map every 0.5 s
# ─────────────────────────────────────────────────────────────────────────────


# ═══════════════════════════════════════════════════════════════════════════════
#  Live path map — pure matplotlib, runs on the main thread via ROS timers
# ═══════════════════════════════════════════════════════════════════════════════
class LiveMap:
    def __init__(self, waypoints, known_victims):
        self.waypoints     = waypoints
        self.known_victims = known_victims
        self.path_xs       = []
        self.path_ys       = []
        self.drone_x       = 0.0
        self.drone_y       = 0.0
        self.victim_marks  = []   # [(x,y)]
        self.kit_marks     = []   # [(x,y)]
        self.lock          = threading.Lock()
        self._running      = True

        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        self.fig.canvas.manager.set_window_title('SAR Drone — Live Path Map')
        self._build_static()
        self.fig.canvas.mpl_connect('close_event', lambda e: self._close())
        plt.tight_layout()
        plt.pause(0.01)

    def _build_static(self):
        ax = self.ax
        ax.set_facecolor('#1a1a2e')
        self.fig.patch.set_facecolor('#12121f')
        ax.set_xlim(-18, 20)
        ax.set_ylim(-18, 14)
        ax.set_aspect('equal')
        ax.set_xlabel('X (m)', color='#aaaacc', fontsize=10)
        ax.set_ylabel('Y (m)', color='#aaaacc', fontsize=10)
        ax.set_title('SAR Drone — Live Path Map', color='white', fontsize=13, pad=10)
        ax.tick_params(colors='#777799')
        for sp in ax.spines.values():
            sp.set_edgecolor('#333355')
        ax.grid(True, color='#222244', linewidth=0.5, linestyle='--')

        # Planned waypoint dashes
        if self.waypoints:
            wx = [w[0] for w in self.waypoints]
            wy = [w[1] for w in self.waypoints]
            ax.plot(wx, wy, color='#334466', linewidth=0.8, linestyle='--', zorder=1)

        # Known victim outlines
        

        # Home
        ax.plot(0, 0, 's', markersize=8, color='#44ff88', zorder=3)
        ax.text(0.5, 0.5, 'home', color='#44ff88', fontsize=7)

        # Dynamic artists
        self.line_path,   = ax.plot([], [], color='#5588ff', linewidth=1.5, zorder=4)
        self.dot_drone,   = ax.plot([], [], 'o', markersize=10, color='#ffaa00', zorder=6)
        self.scat_victims = ax.scatter([], [], s=130, marker='*',
                                       color='#ff2222', zorder=7)
        self.scat_kits    = ax.scatter([], [], s=110, marker='P',
                                       color='#22ff88', zorder=7)

        legend_handles = [
            Line2D([0],[0], color='#334466', linewidth=1, linestyle='--', label='planned grid'),
            Line2D([0],[0], color='#5588ff', linewidth=1.5, label='flown path'),
            Line2D([0],[0], marker='o', color='w', markerfacecolor='#ffaa00',
                   markersize=8, label='drone'),
            Line2D([0],[0], marker='*', color='w', markerfacecolor='#ff2222',
                   markersize=10, label='victim detected'),
            Line2D([0],[0], marker='P', color='w', markerfacecolor='#22ff88',
                   markersize=8, label='kit dropped'),
            Line2D([0],[0], marker='o', color='w', markerfacecolor='none',
                   markeredgecolor='#ff4444', markersize=10, label='victim (SDF)'),
        ]
        ax.legend(handles=legend_handles, loc='upper left',
                  fontsize=7, facecolor='#1a1a2e', edgecolor='#333355',
                  labelcolor='#aaaacc')

        self.stats_text = ax.text(
            0.99, 0.01, '', transform=ax.transAxes,
            color='#aaaacc', fontsize=8, va='bottom', ha='right',
            bbox=dict(boxstyle='round,pad=0.4', facecolor='#12121f',
                      edgecolor='#333355', alpha=0.85))

    # ── thread-safe setters ───────────────────────────────────────────────────
    def update_pose(self, x, y):
        with self.lock:
            self.drone_x, self.drone_y = x, y

    def append_path(self, x, y):
        with self.lock:
            self.path_xs.append(x)
            self.path_ys.append(y)

    def add_victim(self, x, y):
        with self.lock:
            self.victim_marks.append((x, y))

    def add_kit(self, x, y):
        with self.lock:
            self.kit_marks.append((x, y))

    # ── redraw ────────────────────────────────────────────────────────────────
    def redraw(self):
        if not self._running:
            return
        with self.lock:
            px = list(self.path_xs)
            py = list(self.path_ys)
            dx, dy = self.drone_x, self.drone_y
            vm = list(self.victim_marks)
            km = list(self.kit_marks)

        self.line_path.set_data(px, py)
        self.dot_drone.set_data([dx], [dy])
        if vm:
            self.scat_victims.set_offsets([[x, y] for x, y in vm])
        if km:
            self.scat_kits.set_offsets([[x, y] for x, y in km])

        self.stats_text.set_text(
            f'pos  x={dx:.1f}  y={dy:.1f}\n'
            f'path pts: {len(px)}   victims: {len(vm)}   kits: {len(km)}')
        try:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        except Exception:
            pass

    def _close(self):
        self._running = False

    def close(self):
        self._running = False
        try:
            plt.close(self.fig)
        except Exception:
            pass


# ═══════════════════════════════════════════════════════════════════════════════
#  Drone controller node
# ═══════════════════════════════════════════════════════════════════════════════
class DroneController(Node):
    def __init__(self):
        super().__init__('drone_controller')
        self.pose            = None
        self.confirmed_victims = []
        self.rescue_queue    = []
        self.victim_location = None
        self.rescue_phase    = 'none'

        self.waypoints = self.make_grid(-14, 15, -15, 10, 4.0, step=3.5)
        self.wp_idx    = 0

        self.cmd_pub  = self.create_publisher(Twist,  '/cmd_vel',        10)
        self.flag_pub = self.create_publisher(String, '/sar/drop_flag',  10)
        self.path_pub = self.create_publisher(Path,   '/sar/drone_path', 10)

        self.create_subscription(Odometry, '/odom',             self.odom_cb,  10)
        self.create_subscription(String,   '/sar/victim_alert', self.alert_cb, 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        self.live_map = LiveMap(self.waypoints, KNOWN_VICTIMS)

        self.create_timer(0.1,                   self.control_loop)
        self.create_timer(1.0 / PATH_RECORD_HZ,  self.record_path)
        self.create_timer(1.0 / MAP_REFRESH_HZ,  self.refresh_map)

        self.phase          = 'takeoff'
        self.takeoff_target = (0.0, 0.0, 4.0)
        self.get_logger().info(
            f'SAR Drone ready. {len(self.waypoints)} waypoints. Map window open.')

    # ── helpers ───────────────────────────────────────────────────────────────
    def make_grid(self, x0, x1, y0, y1, alt, step):
        wps, y, d = [], y0, 1
        while y <= y1:
            wps += [(x0, y, alt), (x1, y, alt)] if d == 1 \
                   else [(x1, y, alt), (x0, y, alt)]
            y += step
            d *= -1
        return wps

    def odom_cb(self, msg):
        self.pose = msg.pose.pose.position
        if self.live_map._running:
            self.live_map.update_pose(self.pose.x, self.pose.y)

    def _snap_to_known_victim(self, x, y):
        best_dist, best_pos = DEDUP_RADIUS, (x, y)
        for _, (vx, vy) in KNOWN_VICTIMS.items():
            d = math.sqrt((x - vx)**2 + (y - vy)**2)
            if d < best_dist:
                best_dist, best_pos = d, (vx, vy)
        return best_pos

    def _is_duplicate(self, x, y):
        for (vx, vy) in self.confirmed_victims:
            if math.sqrt((x - vx)**2 + (y - vy)**2) < DEDUP_RADIUS:
                return True
        return False

    # ── path recording ────────────────────────────────────────────────────────
    def record_path(self):
        if not self.pose:
            return
        now = self.get_clock().now().to_msg()
        ps  = PoseStamped()
        ps.header.frame_id    = 'odom'
        ps.header.stamp       = now
        ps.pose.position.x    = self.pose.x
        ps.pose.position.y    = self.pose.y
        ps.pose.position.z    = self.pose.z
        ps.pose.orientation.w = 1.0
        self.path_msg.poses.append(ps)
        self.path_msg.header.stamp = now
        self.path_pub.publish(self.path_msg)
        self.live_map.append_path(self.pose.x, self.pose.y)

    def refresh_map(self):
        try:
            self.live_map.redraw()
        except Exception:
            pass

    # ── alert ─────────────────────────────────────────────────────────────────
    def alert_cb(self, msg):
        try:
            loc_part = msg.data.split('Location:')[1].split('|')[0].strip()
            parts    = loc_part.replace(' ', '').split(',')
            vx = float(parts[0].split('=')[1])
            vy = float(parts[1].split('=')[1])
        except Exception:
            if self.pose:
                vx, vy = round(self.pose.x, 1), round(self.pose.y, 1)
            else:
                return

        vx, vy = self._snap_to_known_victim(vx, vy)
        if self._is_duplicate(vx, vy):
            self.get_logger().info(f'[dedup] Skipping ({vx}, {vy})')
            return

        self.confirmed_victims.append((vx, vy))
        num     = len(self.confirmed_victims)
        kit_idx = num - 1
        self.live_map.add_victim(vx, vy)
        self.print_rescue_report(num, vx, vy)
        self.get_logger().warn(f'Queuing drop for victim #{num} at ({vx}, {vy})')
        self.rescue_queue.append((vx, vy, kit_idx))

    # ── movement ──────────────────────────────────────────────────────────────
    def dist_to(self, t):
        if not self.pose:
            return 999.0
        return math.sqrt(
            (t[0]-self.pose.x)**2 + (t[1]-self.pose.y)**2 + (t[2]-self.pose.z)**2)

    def move_to(self, t, speed=0.8):
        if not self.pose:
            return
        twist = Twist()
        dx, dy, dz = t[0]-self.pose.x, t[1]-self.pose.y, t[2]-self.pose.z
        d = math.sqrt(dx*dx + dy*dy + dz*dz)
        if d > 0.05:
            twist.linear.x = speed * dx / d
            twist.linear.y = speed * dy / d
            twist.linear.z = speed * dz / d
        self.cmd_pub.publish(twist)

    def stop(self):
        self.cmd_pub.publish(Twist())

    # ── kit placement ─────────────────────────────────────────────────────────
    def place_kit(self, kit_idx, vx, vy):
        if kit_idx >= len(KIT_NAMES):
            self.get_logger().error('No more pre-placed kits!')
            return
        kit_name = KIT_NAMES[kit_idx]
        kx = round(vx + 0.8, 2)
        ky = round(vy + 0.8, 2)
        try:
            result = subprocess.run([
                'gz', 'service',
                '-s', '/world/disaster_world/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000',
                '--req',
                f'name: "{kit_name}" position {{ x: {kx} y: {ky} z: 0.2 }}'
            ], capture_output=True, text=True, timeout=6)

            if result.returncode == 0:
                self.get_logger().warn(
                    f'[kit] {kit_name} placed at ({kx},{ky}) beside victim at ({vx},{vy})')
                flag      = String()
                flag.data = f'kit_placed x={kx} y={ky}'
                self.flag_pub.publish(flag)
                self.live_map.add_kit(kx, ky)
            else:
                self.get_logger().error(f'set_pose stderr: {result.stderr}')
        except Exception as e:
            self.get_logger().error(f'set_pose exception: {e}')

    # ── reporting ─────────────────────────────────────────────────────────────
    def print_rescue_report(self, num, x, y):
        self.get_logger().warn('=' * 55)
        self.get_logger().warn(f'RESCUE REPORT — VICTIM #{num}')
        self.get_logger().warn(f'   Location   : x={x}, y={y}')
        self.get_logger().warn(f'   ETA        : Rescue team ~{num*3} min away')
        self.get_logger().warn(f'   Supply kit : Being deployed')
        self.get_logger().warn(f'   Status     : Alert transmitted to base')
        self.get_logger().warn('=' * 55)

    # ── main control loop ─────────────────────────────────────────────────────
    def control_loop(self):
        if self.phase == 'takeoff':
            self.move_to(self.takeoff_target, speed=1.0)
            if self.dist_to(self.takeoff_target) < 0.4:
                self.get_logger().info('Takeoff complete! Starting grid search...')
                self.phase = 'search'

        elif self.phase == 'search':
            if self.wp_idx >= len(self.waypoints):
                self.phase = 'land'
                self.get_logger().info('MISSION COMPLETE!')
                self.get_logger().info(f'Victims found: {len(self.confirmed_victims)}')
                return

            if self.rescue_phase == 'none' and self.rescue_queue:
                self.victim_location = self.rescue_queue.pop(0)
                vx, vy, _ = self.victim_location
                self.rescue_phase = 'approach'
                self.get_logger().warn(f'Flying to victim at ({vx}, {vy})...')

            if self.rescue_phase == 'approach' and self.victim_location:
                vx, vy, kit_idx = self.victim_location
                above = (vx, vy, 4.0)
                self.move_to(above, speed=1.2)
                if self.dist_to(above) < 0.6:
                    self.get_logger().warn('Above victim — descending...')
                    self.rescue_phase = 'descend'
                return

            elif self.rescue_phase == 'descend' and self.victim_location:
                vx, vy, kit_idx = self.victim_location
                low = (vx, vy, 1.5)
                self.move_to(low, speed=0.3)
                if self.dist_to(low) < 0.4:
                    self.place_kit(kit_idx, vx, vy)
                    self.get_logger().warn('Kit placed! Ascending...')
                    self.rescue_phase = 'ascend'
                return

            elif self.rescue_phase == 'ascend' and self.victim_location:
                vx, vy, kit_idx = self.victim_location
                up = (vx, vy, 4.0)
                self.move_to(up, speed=1.0)
                if self.dist_to(up) < 0.5:
                    self.get_logger().warn('Ascent complete! Resuming search...')
                    self.rescue_phase = 'none'
                    self.victim_location = None
                return

            target = self.waypoints[self.wp_idx]
            self.move_to(target, speed=0.8)
            if self.dist_to(target) < 1.0:
                self.get_logger().info(
                    f'Waypoint {self.wp_idx+1}/{len(self.waypoints)} reached')
                self.wp_idx += 1

        elif self.phase == 'land':
            self.move_to((0.0, 0.0, 0.2), speed=0.8)
            if self.dist_to((0.0, 0.0, 0.2)) < 0.4:
                self.get_logger().info('Landed. Mission complete.')
                self.phase = 'done'

        elif self.phase == 'done':
            self.stop()

    def destroy_node(self):
        self.live_map.close()
        super().destroy_node()


# ═══════════════════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = DroneController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
