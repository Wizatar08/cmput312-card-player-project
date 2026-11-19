import os

# Fix a crash
os.environ["GDK_BACKEND"] = "x11"
os.environ["QT_QPA_PLATFORM"] = "xcb"

import rclpy
import cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

class CardDetectionNode(Node):

    def __init__(self):
        super().__init__('visual_servoing_node')
        self.bridge = CvBridge()

        # Testing: get an image from path
        test_image_descriptor = ParameterDescriptor(type=ParameterType.PARAMETER_STRING)
        self.declare_parameter('test_image', "", descriptor=test_image_descriptor)
        self.test_image = self.get_parameter('test_image').get_parameter_value().string_value
        self.get_logger().info("Test image: " + self.test_image)
        if self.test_image != "":
            path = os.path.expanduser(self.test_image)
            image = cv2.imread(path)
            threshold_image = self.threshold_image(image)
            cv2.imshow("Threshold test image", threshold_image)
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        # Make a subscriber to the visual_servoing/receive_image topic
        self.subscription = self.create_subscription(
            Image, 'card_detection/receive_image', self.detect_cards_from_msg, 10
        )

    def detect_cards_from_msg(self, msg) -> None:
        # Convert message to image again
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.detect_cards_from_image(frame)

    def detect_cards_from_image(self, image) -> None:
        threshold_image = self.threshold_image(image)

    def threshold_image(self, image):
        # Greyscale and gaussian blur
        greyscale = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(greyscale, (5, 5), 0)
        _, threshold_image = cv2.threshold(blurred, 50, 255, cv2.THRESH_BINARY)
        return threshold_image




def main():
    rclpy.init()
    node = CardDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
