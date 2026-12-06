#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64
from gpiozero import DigitalOutputDevice, Servo


class EndEffector(Node):
    def __init__(self):
        super().__init__('end_effector')
        self.solenoid = DigitalOutputDevice(17)      # BCM pin
        self.servo = Servo(12)                       # BCM pin
        self.create_subscription(Bool, 'solenoid', self.on_solenoid, 10)
        self.create_subscription(Float64, 'servo', self.on_servo, 10)

    def on_solenoid(self, msg):
        # True is no suction and False is suction so negate value
        if msg.data:
            self.get_logger().info('Solenoid ON (no suction)')
        else:
            self.get_logger().info('Solenoid OFF (suction)')
        self.solenoid.value = not msg.data

    def on_servo(self, msg):
        self.servo.value = max(-1.0, min(1.0, msg.data / 90.0))


def main():
    rclpy.init()
    node = EndEffector()
    try:
        rclpy.spin(node)
    finally:
        node.solenoid.off()
        node.servo.detach()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
