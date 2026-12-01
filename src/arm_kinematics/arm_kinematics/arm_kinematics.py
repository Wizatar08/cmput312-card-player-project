import rclpy
import moteus
import numpy as np
import math
from rclpy.node import Node
from geometry_msgs.msg import Point, Vector3

class ArmKinematics:

    L1 = 15
    L2 = 15
    L3 = 15

    def __init__(self):
        
        self.subscription = self.create_subscription(
            Point, 'arm_kinematics/go_to_position', self.inverse_kinematics, 10
        )
        self.subscription = self.create_subscription(
            Vector3, 'arm_kinematics/set_joint_angles', self.forward_kinematics, 10
        )

    def get_jacobian(self, q1_deg: float, q2_deg: float, q3_deg: float):
        J = np.zeros((3, 3))

        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        a = math.sin(q2 + q3)
        b = math.cos(q2 + q3)

        J[0, 0] = -(self.L3 * math.sin(q1) * a) - (self.L2 * math.sin(q2) * math.sin(q1))
        J[0, 1] = (self.L3 * math.cos(q1) * b) + (self.L2 * math.cos(q2) * math.sin(q1))
        J[0, 2] = self.L3 * math.cos(q1) * b
        J[1, 0] = (self.L3 * math.cos(q1) * a) + (self.L2 * math.sin(q2) * math.cos(q1))
        J[1, 1] = (self.L3 * math.sin(q1) * b) + (self.L2 * math.cos(q2) * math.sin(q1))
        J[1, 2] = self.L3 * math.sin(q1) * b
        J[2, 0] = 0
        J[2, 1] = (self.L3 * b) - (self.L2 * math.sin(q2))
        J[2, 2] = self.L3 * b

        return J

    def get_position(self, q1_deg: float, q2_deg: float, q3_deg: float):

        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        a = math.sin(q2 + q3)

        x = (self.L3 * math.cos(q1) * a) + (self.L2 * math.sin(q2) * math.cos(q1))
        y = (self.L3 * math.sin(q1) * a) + (self.L2 * math.sin(q2) * math.sin(q1))
        z = (self.L3 * a) + (self.L2 * math.cos(q2)) + self.L1


    def inverse_kinematics(self, msg: Point):
        x, y, z = msg.x, msg.y, msg.z

    def forward_kinematics(self, msg: Vector3):
        q1, q2, q3 = msg.x, msg.y, msg.z


def main():
    rclpy.init()
    node = ArmKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

