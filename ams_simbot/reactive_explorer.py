#!/usr/bin/env python3
"""Autonomous exploration for the MAPPING phase.

Subscribes /scan, publishes /cmd_vel. Run together with slam_toolbox and the
robot maps the arena by itself (right-hand wall following + obstacle avoidance).
Includes a stuck detector (backs up and turns when no progress is made) and an
optional time limit after which the robot stops.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from ams_simbot.wall_follower import WallFollower


class ReactiveExplorer(Node):
    def __init__(self):
        super().__init__('reactive_explorer')
        self.declare_parameter('max_speed', 0.20)
        self.declare_parameter('wall_distance', 0.55)
        self.declare_parameter('duration_s', 0.0)   # 0 = run forever
        self.ctrl = WallFollower(v_max=self.get_parameter('max_speed').value,
                                 wall_dist=self.get_parameter('wall_distance').value)
        self.duration = self.get_parameter('duration_s').value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.t_start = None
        self.last_pos = None
        self.last_progress_t = None
        self.recover_until = 0.0
        self.path_len = 0.0
        self.done = False
        self.create_timer(10.0, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_pos is not None:
            self.path_len += math.hypot(p.x - self.last_pos[0], p.y - self.last_pos[1])
        self.last_pos = (p.x, p.y)

    def report(self):
        if self.t_start is not None and not self.done:
            self.get_logger().info(f'exploring: t={self.now()-self.t_start:.0f}s  distance={self.path_len:.1f} m')

    def on_scan(self, msg):
        t = self.now()
        if self.t_start is None:
            self.t_start = t
            self.last_progress_t = t
            self.progress_ref = self.last_pos
        if self.done:
            return
        if self.duration > 0 and t - self.t_start > self.duration:
            self.pub.publish(Twist())
            self.done = True
            self.get_logger().info(f'Exploration time limit reached ({self.duration:.0f}s). '
                                   f'Distance travelled: {self.path_len:.1f} m. Save the map now!')
            return

        cmd = Twist()
        # stuck detection: < 0.15 m movement in 12 s -> reverse + turn for 2.5 s
        if self.last_pos is not None and getattr(self, 'progress_ref', None) is not None:
            moved = math.hypot(self.last_pos[0] - self.progress_ref[0], self.last_pos[1] - self.progress_ref[1])
            if moved > 0.15:
                self.progress_ref, self.last_progress_t = self.last_pos, t
            elif t - self.last_progress_t > 12.0:
                self.recover_until = t + 2.5
                self.progress_ref, self.last_progress_t = self.last_pos, t
                self.get_logger().warn('stuck -> recovery manoeuvre')
        if t < self.recover_until:
            cmd.linear.x, cmd.angular.z = -0.1, 0.8
        else:
            cmd.linear.x, cmd.angular.z = self.ctrl.step(msg.ranges, msg.angle_min, msg.angle_increment, t, self.last_pos)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ReactiveExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
