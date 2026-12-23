#!/usr/bin/env python3
from enum import Enum
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rcl_interfaces.msg import SetParametersResult


class SafetyState(Enum):
    BOOT = 'BOOT'
    SELF_CHECK = 'SELF_CHECK'
    READY = 'READY'
    SAFE_TO_MOVE = 'SAFE_TO_MOVE'
    WARNING = 'WARNING'
    EMERGENCY = 'EMERGENCY'
    STOP = 'STOP'
    RECOVERY = 'RECOVERY'


class SafetyMonitorNode(Node):
    def __init__(self):
        super().__init__('safety_monitor_node')

        self.declare_parameter('t_delay', 0.15)
        self.declare_parameter('a_brake', 1.6)
        self.declare_parameter('safety_margin', 0.35)
        self.declare_parameter('warning_margin', 0.80)
        self.declare_parameter('max_speed', 0.8)
        self.declare_parameter('warning_speed', 0.3)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('front_half_angle_deg', 30.0)
        self.declare_parameter('control_rate_hz', 20.0)

        self.t_delay = float(self.get_parameter('t_delay').value)
        self.a_brake = float(self.get_parameter('a_brake').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.warning_margin = float(self.get_parameter('warning_margin').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.warning_speed = float(self.get_parameter('warning_speed').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.front_half_angle_rad = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        rate_hz = float(self.get_parameter('control_rate_hz').value)

        self.state = SafetyState.BOOT
        self.min_front_distance = float('inf')
        self.last_scan_time = None
        self.current_speed = 0.0
        self.desired_cmd = Twist()

        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_nav_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/safety/state', 10)

        self.timer = self.create_timer(1.0 / rate_hz, self.step)
        self.add_on_set_parameters_callback(self.on_params_changed)
        self.get_logger().info('safety_monitor_node started (state=BOOT)')


    def on_params_changed(self, params):
        for p in params:
            if p.name == 't_delay':
                self.t_delay = float(p.value)
            elif p.name == 'a_brake':
                if float(p.value) <= 0.0:
                    return SetParametersResult(successful=False, reason='a_brake must be > 0')
                self.a_brake = float(p.value)
            elif p.name == 'safety_margin':
                self.safety_margin = float(p.value)
            elif p.name == 'warning_margin':
                self.warning_margin = float(p.value)
            elif p.name == 'max_speed':
                self.max_speed = float(p.value)
            elif p.name == 'warning_speed':
                self.warning_speed = float(p.value)
            elif p.name == 'scan_timeout':
                self.scan_timeout = float(p.value)
            elif p.name == 'front_half_angle_deg':
                self.front_half_angle_rad = math.radians(float(p.value))
            elif p.name == 'control_rate_hz':
                rate = max(1.0, float(p.value))
                self.timer.cancel()
                self.timer = self.create_timer(1.0 / rate, self.step)
        self.get_logger().info('Updated safety parameters live')
        return SetParametersResult(successful=True)

    def scan_cb(self, msg: LaserScan):
        min_d = float('inf')
        angle = msg.angle_min
        for r in msg.ranges:
            if -self.front_half_angle_rad <= angle <= self.front_half_angle_rad:
                if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                    if r < min_d:
                        min_d = r
            angle += msg.angle_increment
        self.min_front_distance = min_d
        self.last_scan_time = self.get_clock().now()

    def odom_cb(self, msg: Odometry):
        self.current_speed = float(msg.twist.twist.linear.x)

    def cmd_nav_cb(self, msg: Twist):
        self.desired_cmd = msg

    def set_state(self, new_state: SafetyState):
        if new_state != self.state:
            self.get_logger().info(f'SafetyState: {self.state.value} -> {new_state.value}')
            self.state = new_state

    def step(self):
        now = self.get_clock().now()

        # Check sensor health (/scan age)
        scan_healthy = False
        if self.last_scan_time is not None:
            age_s = (now - self.last_scan_time).nanoseconds * 1e-9
            scan_healthy = age_s <= self.scan_timeout

        # Braking distance model: d_stop = v * t_delay + v^2 / (2 * a_brake)
        v = abs(self.current_speed)
        d_stop = v * self.t_delay + (v * v) / (2.0 * self.a_brake)
        d_emergency = d_stop + self.safety_margin
        d_warning = d_emergency + self.warning_margin

        # State machine transitions
        if self.state == SafetyState.BOOT:
            self.set_state(SafetyState.SELF_CHECK)
        elif self.state == SafetyState.SELF_CHECK:
            if scan_healthy:
                self.set_state(SafetyState.READY)
        elif self.state == SafetyState.READY:
            if not scan_healthy:
                self.set_state(SafetyState.EMERGENCY)
            else:
                self.set_state(SafetyState.SAFE_TO_MOVE)
        elif self.state == SafetyState.SAFE_TO_MOVE:
            if not scan_healthy or self.min_front_distance <= d_emergency:
                self.set_state(SafetyState.EMERGENCY)
            elif self.min_front_distance <= d_warning:
                self.set_state(SafetyState.WARNING)
        elif self.state == SafetyState.WARNING:
            if not scan_healthy or self.min_front_distance <= d_emergency:
                self.set_state(SafetyState.EMERGENCY)
            elif self.min_front_distance > d_warning:
                self.set_state(SafetyState.SAFE_TO_MOVE)
        elif self.state == SafetyState.EMERGENCY:
            self.set_state(SafetyState.STOP)
        elif self.state == SafetyState.STOP:
            if scan_healthy and self.min_front_distance > d_warning:
                self.set_state(SafetyState.RECOVERY)
        elif self.state == SafetyState.RECOVERY:
            if scan_healthy and self.min_front_distance > d_warning:
                self.set_state(SafetyState.SAFE_TO_MOVE)
            else:
                self.set_state(SafetyState.STOP)

        # Gate output velocity command
        out = Twist()
        if self.state == SafetyState.SAFE_TO_MOVE:
            out.linear.x = max(-self.max_speed, min(self.max_speed, self.desired_cmd.linear.x))
            out.angular.z = self.desired_cmd.angular.z
        elif self.state == SafetyState.WARNING:
            out.linear.x = max(
                -self.warning_speed, min(self.warning_speed, self.desired_cmd.linear.x)
            )
            out.angular.z = self.desired_cmd.angular.z
        else:
            # BOOT, SELF_CHECK, READY, EMERGENCY, STOP, RECOVERY -> hard zero
            out.linear.x = 0.0
            out.angular.z = 0.0

        self.cmd_pub.publish(out)
        self.state_pub.publish(String(data=self.state.value))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
