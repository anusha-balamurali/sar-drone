#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class RescueDroneController(Node):
    def __init__(self):
        super().__init__('rescue_drone_controller')

        self.pose = None
        self.mission_queue = []   # list of (x, y) victim locations to visit
        self.current_target = None
        self.phase = 'idle'       # idle → takeoff → rescue → return → idle
        self.hover_ticks = 0
        self.rescue_count = 0

        self.base = (5.0, 0.0)    # rescue drone starts here (offset from SAR drone)

        self.cmd_pub = self.create_publisher(
            Twist, '/rescue_drone/cmd_vel', 10)

        self.create_subscription(
            String, '/sar/victim_alert', self.alert_cb, 10)
        self.create_subscription(
            Odometry, '/rescue_drone/odom', self.odom_cb, 10)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('🚑 Rescue Drone standing by at base...')

    def alert_cb(self, msg):
        # Parse x, y from alert string
        try:
            parts = msg.data.split('|')
            loc_part = parts[1].strip()  # 'Location: x=10.0, y=-3.0'
            coords = loc_part.replace('Location:', '').strip()
            x_str, y_str = coords.split(',')
            x = float(x_str.strip().replace('x=', ''))
            y = float(y_str.strip().replace('y=', ''))
            self.mission_queue.append((x, y))
            self.get_logger().warn(
                f'🚑 Rescue Drone received mission: go to x={x}, y={y}')
            if self.phase == 'idle':
                self.phase = 'takeoff'
        except Exception as e:
            self.get_logger().error(f'Failed to parse alert: {e}')

    def odom_cb(self, msg):
        self.pose = msg.pose.pose.position

    def dist_to(self, t):
        if not self.pose:
            return 999.0
        return math.sqrt(
            (t[0] - self.pose.x)**2 +
            (t[1] - self.pose.y)**2 +
            (t[2] - self.pose.z)**2
        )

    def move_to(self, t, speed=1.2):
        if not self.pose:
            return
        twist = Twist()
        dx = t[0] - self.pose.x
        dy = t[1] - self.pose.y
        dz = t[2] - self.pose.z
        d = math.sqrt(dx*dx + dy*dy + dz*dz)
        if d > 0.05:
            twist.linear.x = speed * dx / d
            twist.linear.y = speed * dy / d
            twist.linear.z = speed * dz / d
        self.cmd_pub.publish(twist)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.phase == 'idle':
            self.stop()
            if self.mission_queue:
                self.phase = 'takeoff'

        elif self.phase == 'takeoff':
            target = (self.base[0], self.base[1], 2.5)
            self.move_to(target, speed=1.5)
            if self.dist_to(target) < 0.5:
                self.get_logger().warn('🚑 Rescue Drone airborne! En route to victim...')
                self.current_target = self.mission_queue.pop(0)
                self.phase = 'flying_to_victim'

        elif self.phase == 'flying_to_victim':
            if not self.current_target:
                self.phase = 'idle'
                return
            target = (self.current_target[0], self.current_target[1], 2.5)
            self.move_to(target, speed=1.5)
            if self.dist_to(target) < 1.0:
                self.get_logger().warn(
                    f'🚑 Rescue Drone arrived at victim location '
                    f'x={self.current_target[0]}, y={self.current_target[1]}'
                )
                self.phase = 'descend'

        elif self.phase == 'descend':
            target = (self.current_target[0], self.current_target[1], 0.8)
            self.move_to(target, speed=0.5)
            if self.dist_to(target) < 0.4:
                self.get_logger().warn('📦 Supply kit deployed! Hovering over victim...')
                self.hover_ticks = 60  # 6 seconds
                self.phase = 'hover'

        elif self.phase == 'hover':
            self.stop()
            self.hover_ticks -= 1
            if self.hover_ticks == 40:
                self.get_logger().warn('🩺 Administering first aid supplies...')
            if self.hover_ticks == 20:
                self.get_logger().warn('📡 Transmitting victim vitals to rescue team...')
            if self.hover_ticks <= 0:
                self.rescue_count += 1
                self.get_logger().warn(
                    f'✅ Victim #{self.rescue_count} assisted! '
                    f'Rescue team en route. Returning to base...'
                )
                self.phase = 'return'

        elif self.phase == 'return':
            target = (self.base[0], self.base[1], 2.5)
            self.move_to(target, speed=1.5)
            if self.dist_to(target) < 0.8:
                self.get_logger().warn('🏠 Rescue Drone returned to base.')
                # If more missions queued, take off again
                if self.mission_queue:
                    self.get_logger().warn(
                        f'🚑 New mission queued! '
                        f'{len(self.mission_queue)} victim(s) remaining.'
                    )
                    self.current_target = self.mission_queue.pop(0)
                    self.phase = 'flying_to_victim'
                else:
                    self.phase = 'idle'
                    self.get_logger().info('🚑 Rescue Drone standing by...')


def main(args=None):
    rclpy.init(args=args)
    node = RescueDroneController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
