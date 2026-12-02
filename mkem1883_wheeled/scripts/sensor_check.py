#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, LaserScan


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def min_range(scan):
    vals = [r for r in scan.ranges if scan.range_min <= r <= scan.range_max and math.isfinite(r)]
    return min(vals) if vals else float('inf')


class SensorCheck(Node):
    def __init__(self):
        super().__init__('sensor_check',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.heading = None
        self.sonar = {k: None for k in ('left', 'front', 'right')}
        self.odom = None
        self.truth = None
        self.create_subscription(Imu, '/imu', self.on_imu, 10)
        for k in self.sonar:
            self.create_subscription(LaserScan, f'/sonar/{k}', lambda m, k=k: self.on_sonar(k, m), 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Odometry, '/ground_truth/odom', lambda m: setattr(self, 'truth', m), 10)
        self.create_timer(1.0, self.report)

    def on_imu(self, msg):
        self.heading = math.degrees(yaw_from_quat(msg.orientation))

    def on_sonar(self, key, msg):
        self.sonar[key] = min_range(msg)

    def report(self):
        fmt = lambda v: '  --  ' if v is None else ('  inf ' if v == float('inf') else f'{v:6.2f}')
        h = '  --  ' if self.heading is None else f'{self.heading:7.1f}'
        o = '--' if self.odom is None else \
            f'({self.odom.pose.pose.position.x:.2f}, {self.odom.pose.pose.position.y:.2f})'
        t = '--' if self.truth is None else \
            f'({self.truth.pose.pose.position.x:.2f}, {self.truth.pose.pose.position.y:.2f})'
        self.get_logger().info(
            f'heading {h} deg | sonar L {fmt(self.sonar["left"])} F {fmt(self.sonar["front"])} '
            f'R {fmt(self.sonar["right"])} m | odom {o} | truth {t}')


def main():
    rclpy.init()
    node = SensorCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
