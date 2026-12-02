#!/usr/bin/env python3
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, LaserScan

from .behaviours import (
    AvoidObstacleBehaviour,
    ControllerConfig,
    MoveToHeadingBehaviour,
    SensorState,
    StopTimerBehaviour,
)
from .coordinators import COORDINATORS


def yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def min_valid_range(scan: LaserScan) -> float:
    vals = [
        r for r in scan.ranges
        if scan.range_min <= r <= scan.range_max and math.isfinite(r)
    ]
    return min(vals) if vals else float('inf')


class BehaviourControllerNode(Node):
    def __init__(self):
        super().__init__(
            'mkem_behaviour_controller',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )

        self.declare_parameter('mechanism', 'priority')
        self.declare_parameter('heading_a_deg', 180.0)   # Group 4: West
        self.declare_parameter('heading_b_deg', 90.0)    # Group 4: North
        self.declare_parameter('exit_on_complete', False)

        mechanism = self.get_parameter('mechanism').get_parameter_value().string_value
        if mechanism not in COORDINATORS:
            raise ValueError(
                f"Unknown mechanism '{mechanism}'. Choose from {sorted(COORDINATORS)}"
            )
        heading_a_deg = self.get_parameter('heading_a_deg').get_parameter_value().double_value
        heading_b_deg = self.get_parameter('heading_b_deg').get_parameter_value().double_value
        self.exit_on_complete = (
            self.get_parameter('exit_on_complete').get_parameter_value().bool_value
        )

        self.cfg = ControllerConfig(
            heading_a_rad=math.radians(heading_a_deg),
            heading_b_rad=math.radians(heading_b_deg),
        )

        self.b_stop = StopTimerBehaviour(self.cfg)
        self.b_head = MoveToHeadingBehaviour(self.cfg)
        self.b_avoid = AvoidObstacleBehaviour(self.cfg)

        self.coordinator = COORDINATORS[mechanism](self.cfg)

        self.yaw = None
        self.sonar = {'left': None, 'front': None, 'right': None}
        self.odom_v = 0.0
        self.odom_w = 0.0
        self.odom_received = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu', self._on_imu, 10)
        for k in ('left', 'front', 'right'):
            self.create_subscription(
                LaserScan, f'/sonar/{k}',
                lambda msg, key=k: self._on_sonar(key, msg), 10,
            )
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)

        self.last_phase = None
        self.done_flag = False

        self.create_timer(0.05, self._control_step)
        self.get_logger().info(
            f'Started controller mechanism={mechanism} '
            f'headingA={heading_a_deg:.1f}deg headingB={heading_b_deg:.1f}deg @ 20 Hz'
        )

    def _on_imu(self, msg: Imu) -> None:
        self.yaw = yaw_from_quat(msg.orientation)

    def _on_sonar(self, key: str, msg: LaserScan) -> None:
        self.sonar[key] = min_valid_range(msg)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_v = msg.twist.twist.linear.x
        self.odom_w = msg.twist.twist.angular.z
        self.odom_received = True

    def _sensors_ready(self) -> bool:
        return (
            self.yaw is not None
            and all(v is not None for v in self.sonar.values())
            and self.odom_received
        )

    def _publish_twist(self, v: float, omega: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(omega)
        self.cmd_pub.publish(msg)

    def _control_step(self) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if now_s <= 0.0 or not self._sensors_ready():
            self._publish_twist(0.0, 0.0)
            return

        state = SensorState(
            sim_time=now_s,
            yaw=self.yaw,
            sonar_left=self.sonar['left'],
            sonar_front=self.sonar['front'],
            sonar_right=self.sonar['right'],
            odom_v=self.odom_v,
            odom_w=self.odom_w,
        )

        self.b_stop.update_pre(state)
        if self.b_stop.phase != self.last_phase:
            self.get_logger().info(
                f'[t={now_s:.2f}s] Phase -> {self.b_stop.phase.value} '
                f'(yaw={math.degrees(state.yaw):.1f} deg)'
            )
            self.last_phase = self.b_stop.phase

        target_heading = self.b_stop.target_heading()
        driving = self.b_stop.is_driving_phase()

        out_stop = self.b_stop.evaluate(state)
        out_avoid = self.b_avoid.evaluate(state, driving=driving)
        out_head = self.b_head.evaluate(state, target_heading=target_heading, driving=driving)

        v_cmd, omega_cmd, _winner = self.coordinator.arbitrate(out_stop, out_avoid, out_head)
        self.b_stop.notify_command(state, v_cmd)
        self._publish_twist(v_cmd, omega_cmd)

        if self.b_stop.completed and not self.done_flag:
            self.done_flag = True
            self.get_logger().info(f'[t={now_s:.2f}s] Task sequence completed.')
            if self.exit_on_complete:
                raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = BehaviourControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        try:
            node._publish_twist(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
