#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray


class PanTiltTester(Node):
    def __init__(self):
        super().__init__('pan_tilt_tester')
        self.pub = self.create_publisher(
            Int32MultiArray, 'pt_controller/move', 10)

        # Wait for the controller to discover us before publishing,
        # otherwise the first message(s) may be dropped on a volatile QoS.
        self._wait_for_subscriber(timeout=5.0)

    def _wait_for_subscriber(self, timeout):
        deadline = time.monotonic() + timeout
        while self.pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                self.get_logger().warn(
                    'No subscriber on pt_controller/move after '
                    f'{timeout:.1f}s — is PanTiltController running?')
                return False
            time.sleep(0.05)
        self.get_logger().info('Controller connected')
        return True

    def send(self, x: int, y: int):
        msg = Int32MultiArray()
        msg.data = [int(x), int(y)]
        self.pub.publish(msg)
        self.get_logger().info(f'Sent ({x}, {y})')

    def run_sequence(self):
        sequence = [
            ( 500,  500, 1.0),
            (   0,    0, 1.0),
            (-500,  500, 1.0),
            (   0,    0, 1.0),
        ]
        for x, y, duration in sequence:
            self.send(x, y)
            time.sleep(duration)

        # Belt-and-braces: explicitly halt at the end.
        self.send(0, 0)


def main(args=None):
    rclpy.init(args=args)
    node = PanTiltTester()
    try:
        node.run_sequence()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
