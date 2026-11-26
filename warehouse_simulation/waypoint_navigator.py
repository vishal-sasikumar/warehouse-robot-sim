#!/usr/bin/env python3
"""Visit warehouse shelf locations in sequence with Nav2 (nav2_simple_commander)."""
import math
import time

import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# Map frame vs Gazebo world: the robot spawns at world (0, 0, 0), which is
# map (0.268, 0.687, yaw 0.012) in the saved SLAM map (measured with tf2_echo).
MAP_X0, MAP_Y0, MAP_YAW0 = 0.268, 0.687, 0.012

# Pick stops in WORLD coordinates (x, y, heading in degrees).
# Shelf units are centered at x = 0.3 and 3.3; aisles run along y = 2.2 (A) and y = -2.2 (C).
STOPS = [
    ("Shelf A1", 0.3, 2.2, 0.0),
    ("Shelf A2", 3.3, 2.2, 0.0),
    ("Shelf C2", 3.3, -2.2, 180.0),
    ("Shelf C1", 0.3, -2.2, 180.0),
    ("Home", 0.0, 0.0, 0.0),
]
DWELL_SEC = 2.0  # pause at each shelf ("picking")


def world_to_map_pose(nav, x, y, yaw_deg):
    c, s = math.cos(MAP_YAW0), math.sin(MAP_YAW0)
    mx = MAP_X0 + c * x - s * y
    my = MAP_Y0 + s * x + c * y
    yaw = math.radians(yaw_deg) + MAP_YAW0
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = mx, my
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    nav.waitUntilNav2Active()  # waits for AMCL + all Nav2 servers

    results = []
    t_start = time.time()
    for i, (name, x, y, yaw) in enumerate(STOPS, 1):
        nav.info(f'[{i}/{len(STOPS)}] Going to {name} (world {x:.1f}, {y:.1f})')
        t0 = time.time()
        nav.goToPose(world_to_map_pose(nav, x, y, yaw))
        k = 0
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb is not None and k % 5 == 0:
                nav.info(f'    {fb.distance_remaining:.2f} m remaining')
            k += 1
            time.sleep(1.0)
        res = nav.getResult()
        dt = time.time() - t0
        ok = res == TaskResult.SUCCEEDED
        results.append((name, ok, dt))
        nav.info(f'    {name}: {"REACHED" if ok else "FAILED (" + str(res) + ")"} in {dt:.0f} s')
        if ok and name != "Home":
            time.sleep(DWELL_SEC)

    nav.info('===== Mission summary =====')
    for name, ok, dt in results:
        nav.info(f'  {name:10s} {"OK  " if ok else "FAIL"} {dt:5.0f} s')
    nav.info(f'  {sum(ok for _, ok, _ in results)}/{len(results)} stops reached, '
             f'total {time.time() - t_start:.0f} s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
