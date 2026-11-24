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
from ament_index_python.packages import get_package_share_directory


RANK_IMAGE_WIDTH = 70
RANK_IMAGE_HEIGHT = 125
SUIT_IMAGE_WIDTH = 70
SUIT_IMAGE_HEIGHT = 100

class Card:

    def __init__(self):
        self.rank = []
        self.suite = []
        self.image_coordinates = []
        self.image = None
        self.corner_images = [None, None]
        self.rank_images = [None, None]
        self.suit_images = [None, None]

class CardContour:

    def __init__(self):
        self.contour = None
        self.area = None
        self.perimeter = None
        self.sides = None
        self.points = None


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
            scaled_img = cv2.resize(image, (0,0), fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            cards = self.detect_cards_from_image(scaled_img)
            for i, c in enumerate(cards):
                if i == 2:
                    cv2.imshow("Card %d test image corner 1"% (i), c.corner_images[0])
                    cv2.imshow("Card %d test image corner 2" % (i), c.corner_images[1])
                    cv2.imshow("Card %d test image rank 1" % (i), c.rank_images[0])
                    cv2.imshow("Card %d test image rank 2" % (i), c.rank_images[1])
                    # print(c.rank_images[1].size)
                    # cv2.imshow("Card %d test image suit 1" % (i), c.suit_images[0])
                    # cv2.imshow("Card %d test image suit 2" % (i), c.suit_images[1])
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
        detailless_image = self.erode_and_dilate(threshold_image)
        contours = self.find_card_shapes(detailless_image)

        card_list = []
        for c in contours:
            card_obj = self.get_card_from_contour(image, c)
            card_list.append(card_obj)
            
        
        return card_list

    # Convert a regular image to a thresholded image
    def threshold_image(self, image, calibrate_brightness=False):
        # Calibrate brightness is not calibrated
        if self.brightness == -1 or calibrate_brightness:
            self.calibrate_brightness(image)

        # Greyscale and gaussian blur
        greyscale = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(greyscale, (5, 5), 0)
        _, threshold_image = cv2.threshold(blurred, self.brightness, 255, cv2.THRESH_BINARY)

        return threshold_image

    def erode_and_dilate(self, threshold_image):
        # Erode and dilate
        kernel = np.ones((3, 3), np.uint8)
        eroded_image = cv2.erode(threshold_image, kernel, iterations=5)
        dilated_image = cv2.dilate(eroded_image, kernel, iterations=5)
        return dilated_image

    # USe contouring to find all card shapes
    def find_card_shapes(self, thresholded_image, max_area = 100000, min_area = 15000) -> list[CardContour]:
        contours, hierarchy = cv2.findContours(thresholded_image, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        # contours: The contour objects, hierarchy: How much nesting there is for contours

        if len(contours) == 0:
            return []

        card_contours = []
        for i, c in enumerate(contours):
            area = cv2.contourArea(c)
            perimeter = cv2.arcLength(c, True)
            sides = cv2.approxPolyDP(c, 0.02 * perimeter, True)

            if area < max_area and area > min_area and len(sides) == 4 and hierarchy[0][i][3] == -1:
                cc = CardContour()
                cc.contour = c
                cc.area = area
                cc.perimeter = perimeter
                cc.sides = sides
                cc.points = np.float32(sides)
                card_contours.append(cc)

        return card_contours

    # Find a card from a contour
    def get_card_from_contour(self, image, card_contour: CardContour, target_width = 200, target_height = 300):
        card: Card = Card()

        corners = self.order_card_points(card_contour.points)
        center = np.mean(corners, axis=0)

        card.image_coordinates = (
            int(round(center[0])),
            int(round(center[1]))
        )

        destination = np.array([
            [0, 0],
            [target_width - 1, 0],
            [target_width - 1, target_height - 1],
            [0, target_height - 1]
        ], dtype=np.float32)

        transform = cv2.getPerspectiveTransform(corners, destination)
        card.image = cv2.warpPerspective(
            image,
            transform,
            (target_width, target_height),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0)
        )

        corner_images = [None, None]
        threshold_corners = [None, None]
        corner_width, corner_height, scale = 35, 90, 4

        corner_images[0] = cv2.resize(card.image[:corner_height, :corner_width], (0,0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        corner_images[1] = cv2.resize(card.image[-corner_height:, -corner_width:], (0,0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)

        for i in range(2):
            threshold_corners[i] = self.threshold_image(corner_images[i], True)
            rank_percent = math.floor(corner_height * scale * 0.65)

            # Find rank
            contours, _ = cv2.findContours(threshold_corners[i][0:rank_percent], cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            if len(contours) > 0:
                x_pos, y_pos, width, height = cv2.boundingRect(
                    sorted(contours, key=cv2.contourArea, reverse=True)[0]
                )
                card.rank_images[i] = cv2.resize(
                    threshold_corners[i][x_pos:x_pos+width , y_pos:y_pos+height],
                    (RANK_IMAGE_WIDTH, RANK_IMAGE_HEIGHT), 0, 0
                )

        for i in range(2):
            # Find suit
            contours, _ = cv2.findContours(threshold_corners[i][rank_percent:height], cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            if len(contours) > 0:
                x_pos, y_pos, width, height = cv2.boundingRect(
                    sorted(contours, key=cv2.contourArea, reverse=True)[0]
                )
                card.suit_images[i] = cv2.resize(
                    threshold_corners[i][x_pos:x_pos+width , y_pos:y_pos+height],
                    (RANK_IMAGE_WIDTH, RANK_IMAGE_HEIGHT), 0, 0
                )


            card.corner_images = threshold_corners

        return card

    def order_card_points(self, points):
        points = np.asarray(points, dtype=np.float32).reshape(4, 2)

        total = points.sum(axis=1)
        difference = points[:, 1] - points[:, 0]

        return np.array([
            points[np.argmin(total)],        # Top-left
            points[np.argmin(difference)],   # Top-right
            points[np.argmax(total)],        # Bottom-right
            points[np.argmax(difference)]    # Bottom-left
        ], dtype=np.float32)

        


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
