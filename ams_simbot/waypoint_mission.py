#!/usr/bin/env python3
"""Autonomous navigation mission with built-in performance logging.

Sends a list of waypoints to Nav2 one by one and records, per leg:
success / duration (sim time) / path length / minimum LiDAR clearance.
Also logs the robot trajectory (map frame). Results go to ~/ams_results/.
"""
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

from ams_simbot.waypoint_picker import pick_waypoints


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='waypoint_mission')
    nav.declare_parameter('waypoints', [3.2, -3.8, 0.0, 0.0, 0.0, 0.0])
    nav.declare_parameter('loops', 1)
    nav.declare_parameter('leg_timeout_s', 180.0)
    nav.declare_parameter('localizer', 'amcl')          # 'amcl' (map_server+AMCL) | 'none' (live SLAM provides map->odom)
    nav.declare_parameter('waypoint_source', 'file')    # 'file' (waypoints param) | 'auto' (picked from /map)
    nav.declare_parameter('n_auto', 5)
    wp = list(nav.get_parameter('waypoints').value)
    loops = int(nav.get_parameter('loops').value)
    timeout = float(nav.get_parameter('leg_timeout_s').value)
    goals = [tuple(wp[i:i + 3]) for i in range(0, len(wp) - 2, 3)]

    state = {'path': 0.0, 'last': None, 'min_range': 9.9}
    traj = []
    tf_buf = Buffer()
    TransformListener(tf_buf, nav)

    def on_odom(m):
        p = m.pose.pose.position
        if state['last'] is not None:
            state['path'] += math.hypot(p.x - state['last'][0], p.y - state['last'][1])
        state['last'] = (p.x, p.y)

    def on_scan(m):
        v = [r for r in m.ranges if math.isfinite(r) and r > 0.12]
        if v:
            state['min_range'] = min(state['min_range'], min(v))

    def sim_t():
        return nav.get_clock().now().nanoseconds * 1e-9

    def log_pose():
        try:
            t = tf_buf.lookup_transform('map', 'base_link', Time())
            traj.append((round(sim_t(), 2), round(t.transform.translation.x, 3), round(t.transform.translation.y, 3)))
        except Exception:
            pass

    nav.create_subscription(Odometry, 'odom', on_odom, 10)
    nav.create_subscription(LaserScan, 'scan', on_scan, qos_profile_sensor_data)
    nav.create_timer(0.25, log_pose)

    localizer = nav.get_parameter('localizer').value
    if localizer == 'amcl':
        nav.setInitialPose(make_pose(nav, 0.0, 0.0, 0.0))
        nav.get_logger().info('Waiting for Nav2 + AMCL to become active ...')
        nav.waitUntilNav2Active()
    else:                                               # live SLAM: wait for action server + map->base_link TF
        nav.get_logger().info('Waiting for Nav2 action server and SLAM TF ...')
        nav.nav_to_pose_client.wait_for_server()
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.5)
            if tf_buf.can_transform('map', 'base_link', Time()):
                break

    if nav.get_parameter('waypoint_source').value == 'auto':
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        box = {}
        nav.create_subscription(OccupancyGrid, 'map', lambda m: box.__setitem__('m', m), qos)
        t_wait = time.monotonic()
        while 'm' not in box and time.monotonic() - t_wait < 60 and rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.5)
        try:
            t = tf_buf.lookup_transform('map', 'base_link', Time())
            start = (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            start = (0.0, 0.0)
        goals = []
        if 'm' in box:
            m = box['m']
            goals = pick_waypoints(m.data, m.info.width, m.info.height, m.info.resolution,
                                   m.info.origin.position.x, m.info.origin.position.y, start,
                                   n=int(nav.get_parameter('n_auto').value))
        nav.get_logger().info(f'AUTO waypoints from map: {goals}')
        if not goals:
            nav.get_logger().error('Could not pick waypoints from /map -> aborting')
            nav.destroy_node(); rclpy.try_shutdown(); return
    nav.get_logger().info(f'Nav2 active. Mission: {len(goals)} waypoints x {loops} loop(s)')

    rows, leg = [], 0
    try:
        for _ in range(loops):
            for (x, y, yaw) in goals:
                leg += 1
                path0, state['min_range'] = state['path'], 9.9
                t0, w0 = sim_t(), time.monotonic()
                nav.goToPose(make_pose(nav, x, y, yaw))
                while not nav.isTaskComplete():
                    fb = nav.getFeedback()
                    if fb and leg and int((sim_t() - t0)) % 10 == 0:
                        nav.get_logger().info(f'leg {leg}: {fb.distance_remaining:.2f} m to go',
                                              throttle_duration_sec=9.0)
                    if sim_t() - t0 > timeout:
                        nav.get_logger().warn(f'leg {leg} timed out -> cancel')
                        nav.cancelTask()
                        break
                res = nav.getResult()
                ok = res == TaskResult.SUCCEEDED
                row = dict(leg=leg, goal_x=x, goal_y=y, success=int(ok),
                           duration_sim_s=round(sim_t() - t0, 1),
                           wall_clock_s=round(time.monotonic() - w0, 1),
                           path_length_m=round(state['path'] - path0, 2),
                           min_clearance_m=round(state['min_range'], 2))
                rows.append(row)
                nav.get_logger().info(f'leg {leg} -> {"SUCCESS" if ok else "FAILED ("+str(res)+")"} {row}')
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        out = os.path.expanduser('~/ams_results')
        os.makedirs(out, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        if rows:
            with open(f'{out}/mission_{stamp}_summary.csv', 'w', newline='') as f:
                wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                wr.writeheader(), wr.writerows(rows)
            n_ok = sum(r['success'] for r in rows)
            nav.get_logger().info(
                f'=== MISSION DONE: {n_ok}/{len(rows)} legs OK | total time '
                f'{sum(r["duration_sim_s"] for r in rows):.0f}s | distance '
                f'{sum(r["path_length_m"] for r in rows):.1f} m ===')
        with open(f'{out}/mission_{stamp}_trajectory.csv', 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'x', 'y'])
            wr.writerows(traj)
        nav.get_logger().info(f'Results saved in {out}')
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
