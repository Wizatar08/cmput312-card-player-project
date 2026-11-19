import os

# Fix a crash
os.environ["GDK_BACKEND"] = "x11"
os.environ["QT_QPA_PLATFORM"] = "xcb"

import rclpy
import cv2
import numpy as np
import math
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

class CardDetectionNode(Node):

    def __init__(self):
        super().__init__('visual_servoing_node')
        self.bridge = CvBridge()

        self.brightness = -1

        # Testing: get an image from path
        test_image_descriptor = ParameterDescriptor(type=ParameterType.PARAMETER_STRING)
        self.declare_parameter('test_image', "", descriptor=test_image_descriptor)
        self.test_image = self.get_parameter('test_image').get_parameter_value().string_value
        self.get_logger().info("Test image: " + self.test_image)
        if self.test_image != "":
            path = os.path.expanduser(self.test_image)
            image = cv2.imread(path)
            threshold_image = self.threshold_image(image, 0.5)
            cv2.imshow("Threshold test image", threshold_image)
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        # Make a subscriber to the visual_servoing/receive_image topic
        self.subscription = self.create_subscription(
            Image, 'card_detection/receive_image', self.detect_cards_from_msg, 10
        )

    def calibrate_brightness(self, image) -> None:
        # Look at some sample image coordinates and find the average brightness to determine threshold value
        self.get_logger().info("Starting brightness calibration")

        x_len, y_len = 10, 10
        pixel_brightness = np.zeros((x_len, y_len))
        height, width = image.shape[:2]
        for i in range(x_len):
            for j in range(y_len):
                b, g, r = image[math.floor(height * j / y_len), math.floor(width * i / x_len)]
                pixel_brightness[i, j] = 0.114 * b + 0.587 * g + 0.299 * r # Same conversions as cv2.COLOR_BGR2GRAY
        avg_brightness = np.mean(pixel_brightness)

        self.get_logger().info("Calibrate brightness complete, average brightness: %d" % (avg_brightness))
        self.brightness = avg_brightness

    # From a ROS2 message from a topic, get all cards from the image
    def detect_cards_from_msg(self, msg) -> None:
        # Convert message to image again
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.detect_cards_from_image(frame)

    # From a thresholded image, detect all cards from the image
    # TODO: Complete this function
    def detect_cards_from_image(self, image) -> None:
        threshold_image = self.threshold_image(image)

    # Convert a regular image to a thresholded image
    def threshold_image(self, image, scale=0.0, calibrate_brightness=False):
        # Calibrate brightness is not calibrated
        if self.brightness == -1 or calibrate_brightness:
            self.calibrate_brightness(image)

        # Greyscale and gaussian blur
        if (scale > 0):
            scaled = cv2.resize(image, (0,0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            greyscale = cv2.cvtColor(scaled, cv2.COLOR_BGR2GRAY)
        else:
            greyscale = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(greyscale, (5, 5), 0)
        _, threshold_image = cv2.threshold(blurred, self.brightness, 255, cv2.THRESH_BINARY)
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
