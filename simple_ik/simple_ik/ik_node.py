"""/right_leg/target, /left_leg/target (x,y,z)  ->  /servo_angles (10, degrees) + /joint_states"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from simple_ik.robot import LEGS, LOWER, UPPER, SEED, OFFSET, DIRECTION


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.q = np.zeros((2, 5))       # current joint angles, rad
        self.guess = SEED.copy()        # solver starting point
        self.servo_pub = self.create_publisher(Float64MultiArray, 'servo_angles', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(Point, 'right_leg/target', lambda m: self.move(0, m), 10)
        self.create_subscription(Point, 'left_leg/target', lambda m: self.move(1, m), 10)
        # set False when a simulator already publishes /joint_states
        self.send_joints = self.declare_parameter('publish_joint_states', True).value
        if self.send_joints:
            self.create_timer(0.1, self.publish_joints)

    def move(self, i, msg):
        name = ('right', 'left')[i]
        target = np.array([msg.x, msg.y, msg.z])
        if not np.all(np.isfinite(target)):
            self.get_logger().warn(f'{name}: invalid target')
            return
        q, error = LEGS[i].inverse(target, self.guess[i], LOWER[i], UPPER[i])
        if error > 0.005:
            self.get_logger().warn(f'{name}: target unreachable')
            return
        servo = OFFSET[i] + DIRECTION[i] * np.degrees(q)
        if servo.min() < 0 or servo.max() > 180:
            self.get_logger().warn(f'{name}: servo out of 0-180: {np.round(servo, 1).tolist()}')
            return
        self.q[i] = self.guess[i] = q
        all_servos = OFFSET + DIRECTION * np.degrees(self.q)
        self.servo_pub.publish(Float64MultiArray(data=all_servos.flatten().tolist()))
        if self.send_joints:
            self.publish_joints()

    def publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [n for leg in LEGS for n in leg.names]
        msg.position = [float(v) for v in self.q.flatten()]
        self.joint_pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(IKNode())
