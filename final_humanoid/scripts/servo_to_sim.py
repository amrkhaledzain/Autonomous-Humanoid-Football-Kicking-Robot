#!/usr/bin/env python3
"""/servo_angles (degrees) -> one Gazebo position command (radians) per joint."""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from simple_ik.robot import LEGS, OFFSET, DIRECTION


class ServoToSim(Node):
    def __init__(self):
        super().__init__('servo_to_sim')
        self.pubs = [self.create_publisher(Float64, f'sim/{name}', 10)
                     for leg in LEGS for name in leg.names]
        self.create_subscription(Float64MultiArray, 'servo_angles', self.callback, 10)

    def callback(self, msg):
        if len(msg.data) != 10:
            self.get_logger().warn('servo_angles needs 10 values')
            return
        q = np.radians((np.array(msg.data) - OFFSET.flatten()) / DIRECTION.flatten())
        for pub, value in zip(self.pubs, q):
            pub.publish(Float64(data=float(value)))


def main():
    rclpy.init()
    rclpy.spin(ServoToSim())


if __name__ == '__main__':
    main()
