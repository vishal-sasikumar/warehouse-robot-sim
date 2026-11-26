#!/usr/bin/env python3
"""Drive the TurtleBot3 along a fixed route through the warehouse so Cartographer maps it."""
import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

WAYPOINTS = [
    (-1.5, 0.0),
    (-1.5, 4.3), (5.0, 4.3),
    (5.0, 2.2), (-1.5, 2.2),
    (-1.5, -2.2), (5.0, -2.2),
    (5.0, -4.3), (-4.0, -4.3),
    (-4.0, 4.3),
    (-1.5, 0.0), (4.8, 0.0),
    (0.0, 0.0),
]
MAX_V, MAX_W = 0.15, 0.4


class MapDrive(Node):
    def __init__(self):
        super().__init__('map_drive', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.pose = None
        self.front = float('inf')
        self.block_start = None
        self.i = int(sys.argv[1]) - 1 if len(sys.argv) > 1 else 0
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'Route with {len(WAYPOINTS)} waypoints. Ctrl+C to abort.')

    def update_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return False
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        return True

    def scan_cb(self, m):
        vals = []
        for k, r in enumerate(m.ranges):
            a = m.angle_min + k * m.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) < 0.35 and math.isfinite(r) and r > m.range_min:
                vals.append(r)
        self.front = min(vals) if vals else float('inf')

    def step(self):
        if not self.update_pose():
            self.get_logger().info('Waiting for map -> base_footprint TF...', throttle_duration_sec=3.0)
            return
        t = Twist()
        if self.i >= len(WAYPOINTS):
            self.pub.publish(t)
            self.get_logger().info('Route complete. Robot stopped.')
            raise SystemExit
        gx, gy = WAYPOINTS[self.i]
        x, y, yaw = self.pose
        d = math.hypot(gx - x, gy - y)
        if d < 0.12:
            self.get_logger().info(f'Reached waypoint {self.i + 1}/{len(WAYPOINTS)} ({gx}, {gy})')
            self.i += 1
            self.block_start = None
            self.pub.publish(t)
            return
        err = math.atan2(gy - y, gx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        t.angular.z = max(-MAX_W, min(MAX_W, 1.5 * err))
        if abs(err) < 0.3:
            t.linear.x = min(MAX_V, 0.5 * d)
            if self.front < 0.25:
                now = self.get_clock().now().nanoseconds * 1e-9
                if self.block_start is None:
                    self.block_start = now
                blocked = now - self.block_start
                if blocked < 2.0:
                    t.linear.x = 0.0
                elif blocked < 4.0:
                    t.linear.x = -0.08  # back away
                    t.angular.z = 0.0
                else:
                    self.get_logger().warn(f'Waypoint {self.i + 1} blocked, skipping it')
                    self.i += 1
                    self.block_start = None
                    t = Twist()
                self.get_logger().warn(f'Obstacle ahead (target waypoint {self.i + 1}), recovering',
                                       throttle_duration_sec=2.0)
        self.pub.publish(t)


def main():
    # keep ROS alive on Ctrl+C so the final stop command still gets sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MapDrive()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        try:
            for _ in range(5):
                node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
