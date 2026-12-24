"""/servo_angles (10 values, degrees)  ->  /right_leg/foot_position, /left_leg/foot_position"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray
from simple_ik.robot import LEGS, OFFSET, DIRECTION


class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')
        self.pubs = [self.create_publisher(Point, f'{side}_leg/foot_position', 10)
                     for side in ('right', 'left')]
        self.create_subscription(Float64MultiArray, 'servo_angles', self.callback, 10)

    def callback(self, msg):
        if len(msg.data) != 10:
            self.get_logger().warn('send 10 servo angles')
            return
        q = np.radians((np.array(msg.data).reshape(2, 5) - OFFSET) / DIRECTION)
        for pub, leg, angles in zip(self.pubs, LEGS, q):
            x, y, z = (float(v) for v in leg.forward(angles)[0])
            pub.publish(Point(x=x, y=y, z=z))


def main():
    rclpy.init()
    rclpy.spin(FKNode())
