"""/cmd_vel (linear.x, linear.y, angular.z)  ->  /servo_angles. Motion logic is in gait.py."""
from dataclasses import asdict
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Float64MultiArray
from simple_ik.gait import GaitParams, Walker, smooth
from simple_ik.robot import LEGS, LOWER, UPPER, SEED, OFFSET, DIRECTION

RATE = 50.0
TIMEOUT = 1.5     # s without cmd_vel -> stop
STARTUP = 2.0     # s to go from straight legs to the standing pose


class WalkNode(Node):
    def __init__(self):
        super().__init__('walk_node')
        self.walker = Walker()
        for name, value in asdict(GaitParams()).items():
            setattr(self.walker.p, name, self.declare_parameter(name, value).value)
        self.add_on_set_parameters_callback(self.set_params)
        self.command = (0.0, 0.0, 0.0)
        self.last_cmd = self.get_clock().now()
        self.guess = SEED.copy()
        self.time = 0.0
        self.pub = self.create_publisher(Float64MultiArray, 'servo_angles', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / RATE, self.tick)

    def set_params(self, params):
        for x in params:
            if x.name in asdict(self.walker.p):
                v = x.value
                bad = not np.isfinite(v) or (x.name in ('period', 'ramp_time') and v <= 0) \
                    or (x.name == 'swing' and not 0.1 <= v <= 0.45) \
                    or (x.name.startswith('max_stride') and v <= 0)
                if bad:
                    return SetParametersResult(successful=False, reason=f'bad {x.name}')
        for x in params:
            if x.name in asdict(self.walker.p):
                setattr(self.walker.p, x.name, x.value)
        return SetParametersResult(successful=True)

    def on_cmd(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def solve(self, feet):
        q = np.zeros((2, 5))
        for i, leg in enumerate(LEGS):
            q[i], error = leg.inverse(feet[i], self.guess[i], LOWER[i], UPPER[i], restarts=1)
            if error > 0.005:
                return None
        return q

    def tick(self):
        dt = 1.0 / RATE
        starting = self.time < STARTUP
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        command = (0.0, 0.0, 0.0) if starting or age > TIMEOUT else self.command
        q = self.solve(self.walker.update(command, dt))
        if q is None:
            self.get_logger().warn('foot target unreachable, holding', throttle_duration_sec=1.0)
            return
        self.guess = q
        self.time += dt
        if starting:
            q = q * smooth(self.time / STARTUP)
        servo = OFFSET + DIRECTION * np.degrees(q)
        if servo.min() < 0 or servo.max() > 180:
            self.get_logger().warn('servo out of 0-180, holding', throttle_duration_sec=1.0)
            return
        self.pub.publish(Float64MultiArray(data=servo.flatten().tolist()))


def main():
    rclpy.init()
    rclpy.spin(WalkNode())
