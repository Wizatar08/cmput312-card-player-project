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
from std_msgs.msg import Int32
from card_interfaces.msg import Card as CardMsg, CardArray
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from ament_index_python.packages import get_package_share_directory


RANK_IMAGE_WIDTH = 70
RANK_IMAGE_HEIGHT = 125
SUIT_IMAGE_WIDTH = 70
SUIT_IMAGE_HEIGHT = 100

# Max allowed difference (sum of |pixel diff| / 255) before a match is rejected as unknown
RANK_DIFF_MAX = 3000
SUIT_DIFF_MAX = 2000

RANK_NAMES = ["Ace", "Two", "Three", "Four", "Five", "Six", "Seven",
              "Eight", "Nine", "Ten", "Jack", "Queen", "King"]
SUIT_NAMES = ["Spades", "Hearts", "Diamonds", "Clubs"]
SUITS_BY_COLOUR = {
    "red": ["Hearts", "Diamonds"],
    "black": ["Spades", "Clubs"],
}

# Card detection uses a "whiteness" score: brightness - SATURATION_WEIGHT * saturation.
# Card faces are bright and colourless, while tables (grey, wood) and card backs are slightly tinted,
# so the saturation penalty separates cards from a bright table that brightness alone can't.
SATURATION_WEIGHT = 8
# Whiteness threshold = mean + THRESHOLD_STD_DEVIATIONS * std of the image's whiteness
THRESHOLD_STD_DEVIATIONS = 1.0

# Numebr of times an image is captured before recalibration
MAX_IMAGES_BEFORE_RECALIBRATION = 30

# Card outlines are accepted between these fractions of the whole image's area, so the limits
# work at any camera resolution. The small minimum lets far away cards still be found.
MIN_CARD_AREA_FRACTION = 0.001
MAX_CARD_AREA_FRACTION = 0.25
# A card is 88 x 63 mm (long / short side ~1.4). The range is wide to allow for perspective
# when the card is viewed at an angle, but still rejects long thin or square-ish shapes.
MIN_CARD_ASPECT = 1.15
MAX_CARD_ASPECT = 1.75

# Cards whose short side is narrower than this (in pixels) are found but not read: their corner
# symbols are too small to match reliably, so the camera/arm should move closer to read them.
MIN_READABLE_CARD_WIDTH = 90

class Card:

    def __init__(self):
        self.rank = "Unknown"
        self.suite = "Unknown"
        self.rank_diff = float("inf")
        self.suit_diff = float("inf")
        self.image_coordinates = []
        self.outline = None  # 4 corner points of the card in the original image (clockwise)
        self.distance = None  # Distance from the camera in metres (depth along the optical axis), None if unknown
        self.pixel_width = 0  # Length of the card's short side in the image, in pixels
        self.readable = False  # False if the card is too small in the image to read; rank/suit stay "Unknown"
        self.image = None
        self.corner_images = [None, None]
        self.rank_images = [None, None]
        self.suit_images = [None, None]
        self.symbol_colours = [None, None]  # "red" or "black" for each corner's ink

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
        self.auto_threshold = True
        self.images_since_recalibration = 0

        # Load the reference rank and suit images
        self.rank_references, self.suit_references = self.load_reference_images()

        # Testing: get an image from path
        test_image_descriptor = ParameterDescriptor(type=ParameterType.PARAMETER_STRING)
        self.declare_parameter('test_image', "", descriptor=test_image_descriptor)
        self.test_image = self.get_parameter('test_image').get_parameter_value().string_value
        self.get_logger().info("Test image: " + self.test_image)

        # Testing: folder to save each card's rank/suit crops to, for making new reference images
        save_crops_descriptor = ParameterDescriptor(type=ParameterType.PARAMETER_STRING)
        self.declare_parameter('save_crops_dir', "", descriptor=save_crops_descriptor)
        self.save_crops_dir = self.get_parameter('save_crops_dir').get_parameter_value().string_value

        if self.test_image != "":
            path = os.path.expanduser(self.test_image)
            image = cv2.imread(path)
            scaled_img = cv2.resize(image, (0,0), fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            cards = self.detect_cards_from_image(scaled_img)
            if self.save_crops_dir != "":
                self.save_card_crops(scaled_img, cards, os.path.expanduser(self.save_crops_dir))
            cv2.imshow("Detected cards", self.draw_cards(scaled_img, cards))
            for i, c in enumerate(cards):
                self.get_logger().info("Card %d at %s: %s of %s (rank diff %.0f, suit diff %.0f)" % (
                    i, str(c.image_coordinates), c.rank, c.suite, c.rank_diff, c.suit_diff)
                )
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        # Subscribe to the colour and aligned depth images from the camera node, paired up by timestamp
        # (the camera gives both the same stamp, the small slop is just a safety margin)
        self.image_subscription = Subscriber(self, Image, 'card_detection/receive_image')
        self.depth_subscription = Subscriber(self, Image, 'card_detection/receive_depth')
        self.manual_threshold_subscription = self.create_subscription(Int32, 'card_detection/set_manual_threshold', self.set_threshold_manually, 10)
        self.synchronizer = ApproximateTimeSynchronizer([self.image_subscription, self.depth_subscription], queue_size=10, slop=0.01)
        self.synchronizer.registerCallback(self.detect_cards_from_msg)
        self.final_image_publisher = self.create_publisher(Image, 'card_detection/image_save', 10)
        self.thresholded_publisher = self.create_publisher(Image, 'card_detection/thresholded_image', 10)
        # Every card found in each camera image
        self.cards_publisher = self.create_publisher(CardArray, 'card_detection/cards', 10)

    # Save every card's rank and suit crops so good ones can be renamed into new reference images.
    # Files are named card<number>_corner<0|1>_<rank|suit>_<current guess>.jpg, and overview.jpg
    # shows which number belongs to which card.
    def save_card_crops(self, image, cards: list[Card], directory) -> None:
        os.makedirs(directory, exist_ok=True)

        overview = self.draw_cards(image, cards)
        for i, card in enumerate(cards):
            # Card number at the card's first corner, so files can be matched to cards
            x, y = card.outline[0].astype(int)
            cv2.putText(overview, "#%d" % i, (x, max(y - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (255, 0, 255), 3, cv2.LINE_AA)

            for corner in range(2):
                crops = [("rank", card.rank_images[corner], card.rank),
                         ("suit", card.suit_images[corner], card.suite)]
                for kind, crop, guess in crops:
                    if crop is None:
                        continue
                    filename = "card%d_corner%d_%s_%s.jpg" % (i, corner, kind, guess)
                    cv2.imwrite(os.path.join(directory, filename), crop)

        cv2.imwrite(os.path.join(directory, "overview.jpg"), overview)
        self.get_logger().info("Saved crops of %d cards to %s" % (len(cards), directory))

    def calibrate_brightness(self, image) -> None:
        # Set the threshold just above the image's typical whiteness, so only the whitest regions (card faces) pass
        self.get_logger().info("Starting brightness calibration")

        whiteness = self.whiteness_image(image)
        threshold = np.mean(whiteness) + THRESHOLD_STD_DEVIATIONS * np.std(whiteness)

        self.get_logger().info("Calibrate brightness complete, whiteness threshold: %d" % (threshold))
        self.brightness = threshold

    # Combine brightness and colour: bright, colourless pixels (card faces) score high,
    # tinted pixels (table, card backs) are pushed down even when they're bright
    def whiteness_image(self, image):
        #blurred = cv2.GaussianBlur(image, (5, 5), 0)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        saturation = hsv[:, :, 1].astype(np.float32)
        brightness = hsv[:, :, 2].astype(np.float32)
        whiteness = brightness - SATURATION_WEIGHT * saturation
        return np.clip(whiteness, 0, 255).astype(np.uint8)

    # From a colour image and its aligned depth image (metres), get all cards and their distances
    def detect_cards_from_msg(self, msg, depth_msg) -> None:
        # Convert messages to images again
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        cards = self.detect_cards_from_image(frame)
        for card in cards:
            card.distance = self.find_card_distance(depth, card)
        final_image_result = self.draw_cards(frame, cards)

        # Send the labelled image out to be displayed (keeps the original image's stamp/frame)
        result_msg = self.bridge.cv2_to_imgmsg(final_image_result, encoding='bgr8')
        result_msg.header = msg.header
        self.final_image_publisher.publish(result_msg)

        # Send the thresholded (black/white, single channel) image out too, for tuning the threshold
        threshold_msg = self.bridge.cv2_to_imgmsg(self.latest_threshold_image, encoding='mono8')
        threshold_msg.header = msg.header
        self.thresholded_publisher.publish(threshold_msg)

        # Send the list of detected cards (same header, so it can be matched to the image)
        cards_msg = CardArray()
        cards_msg.header = msg.header
        cards_msg.cards = [self.card_to_msg(card) for card in cards]
        self.cards_publisher.publish(cards_msg)

        self.images_since_recalibration += 1

    # Convert a Card into a card_interfaces/Card message (images are left out)
    def card_to_msg(self, card: Card) -> CardMsg:
        card_msg = CardMsg()
        card_msg.rank = card.rank
        card_msg.suit = card.suite
        card_msg.rank_diff = float(card.rank_diff)
        card_msg.suit_diff = float(card.suit_diff)
        card_msg.readable = bool(card.readable)
        card_msg.x, card_msg.y = (int(v) for v in card.image_coordinates)
        card_msg.outline = [float(v) for v in np.asarray(card.outline).reshape(-1)]
        card_msg.pixel_width = float(card.pixel_width)
        card_msg.distance = float(card.distance) if card.distance is not None else float("nan")
        return card_msg

    def set_threshold_manually(self, msg: Int32):
        self.auto_threshold = False
        self.brightness = msg.data

    # Median depth over the pixels inside the card's outline. The median ignores the odd bad pixel,
    # and pixels with no depth reading (0) are skipped. Returns None if the card has no valid depth.
    def find_card_distance(self, depth, card: Card):
        if card.outline is None:
            return None
        mask = np.zeros(depth.shape[:2], dtype=np.uint8)
        cv2.fillPoly(mask, [card.outline.astype(np.int32)], 255)
        values = depth[(mask > 0) & (depth > 0) & np.isfinite(depth)]
        if values.size == 0:
            return None
        return float(np.median(values))

    # Return a copy of the image with each card outlined and its rank and suit written inside
    def draw_cards(self, image, cards: list[Card]):
        output = image.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale, thickness, padding = 0.7, 2, 4

        for card in cards:
            if card.outline is None:
                continue
            known = card.rank != "Unknown" and card.suite != "Unknown"
            # Green if fully identified, yellow if too far away to read, red otherwise
            if not card.readable:
                colour = (0, 220, 255)
            elif known:
                colour = (0, 200, 0)
            else:
                colour = (0, 0, 255)
            cv2.polylines(output, [card.outline.astype(np.int32)], True, colour, 3)

            # Centred lines of text, e.g. "Seven" / "of Clubs", on a dark background so they stay readable
            lines = [card.rank, "of " + card.suite] if card.readable else ["Too far"]
            if card.distance is not None:
                lines.append("%.2f m" % card.distance)
            sizes = [cv2.getTextSize(line, font, font_scale, thickness)[0] for line in lines]
            line_height = max(h for _, h in sizes) + 2 * padding
            total_height = line_height * len(lines)
            center_x, center_y = card.image_coordinates
            top = center_y - total_height // 2

            box_width = max(w for w, _ in sizes) + 2 * padding
            cv2.rectangle(output,
                          (center_x - box_width // 2, top),
                          (center_x + box_width // 2, top + total_height),
                          (0, 0, 0), cv2.FILLED)
            for k, (line, (w, h)) in enumerate(zip(lines, sizes)):
                baseline_y = top + k * line_height + padding + h
                cv2.putText(output, line, (center_x - w // 2, baseline_y),
                            font, font_scale, colour, thickness, cv2.LINE_AA)

        return output

    # From a thresholded image, detect all cards from the image
    # TODO: Complete this function
    def detect_cards_from_image(self, image) -> None:
        threshold_image = self.threshold_image(image)
        detailless_image = self.erode_and_dilate(threshold_image)
        contours = self.find_card_shapes(detailless_image)

        card_list = []
        for c in contours:
            card_obj = self.get_card_from_contour(image, c)
            # Far away cards are still returned (with their position), just not read
            if card_obj.readable:
                self.match_card(card_obj)
            card_list.append(card_obj)

        return card_list

    # Convert a regular image to a thresholded image
    def threshold_image(self, image, calibrate_brightness=False):
        # Calibrate brightness is not calibrated
        if (self.brightness == -1 or calibrate_brightness or self.images_since_recalibration >= MAX_IMAGES_BEFORE_RECALIBRATION) and self.auto_threshold:
            self.calibrate_brightness(image)
            self.images_since_recalibration = 0

        # Threshold on whiteness (brightness with a colour penalty) instead of plain greyscale
        whiteness = self.whiteness_image(image)
        _, threshold_image = cv2.threshold(whiteness, self.brightness, 255, cv2.THRESH_BINARY)

        # Kept so detect_cards_from_msg can publish it with the camera message's header
        self.latest_threshold_image = threshold_image
        return threshold_image

    # 1 iteration removes speckles; more than that eats away card shapes (5 lost most cards in testing)
    def erode_and_dilate(self, threshold_image, iterations=1):
        # Erode and dilate
        kernel = np.ones((3, 3), np.uint8)
        eroded_image = cv2.erode(threshold_image, kernel, iterations=iterations)
        dilated_image = cv2.dilate(eroded_image, kernel, iterations=iterations)
        return dilated_image

    # USe contouring to find all card shapes
    def find_card_shapes(self, thresholded_image) -> list[CardContour]:
        contours, hierarchy = cv2.findContours(thresholded_image, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        # contours: The contour objects, hierarchy: How much nesting there is for contours

        if len(contours) == 0:
            return []

        # Area limits scale with the image so they work at any camera resolution
        # (e.g. 0.001 of 1920x1080 is ~2000 px)
        image_area = thresholded_image.shape[0] * thresholded_image.shape[1]
        min_area = MIN_CARD_AREA_FRACTION * image_area
        max_area = MAX_CARD_AREA_FRACTION * image_area

        card_contours = []
        for i, c in enumerate(contours):
            area = cv2.contourArea(c)
            if area <= min_area or area >= max_area or hierarchy[0][i][3] != -1:
                continue
            perimeter = cv2.arcLength(c, True)
            sides = cv2.approxPolyDP(c, 0.02 * perimeter, True)
            if len(sides) != 4:
                continue

            # With the low minimum area, the card's shape is what rejects other bright patches
            (_, _), (w, h), _ = cv2.minAreaRect(c)
            aspect = max(w, h) / max(min(w, h), 1)
            if MIN_CARD_ASPECT < aspect < MAX_CARD_ASPECT:
                cc = CardContour()
                cc.contour = c
                cc.area = area
                cc.perimeter = perimeter
                cc.sides = sides
                cc.points = np.float32(sides)
                card_contours.append(cc)

        return card_contours

    # Find a card from a contour
    def get_card_from_contour(self, image, card_contour: CardContour, target_width = 500, target_height = 750):
        card: Card = Card()

        corners = self.order_card_points(card_contour.points)
        card.outline = corners
        center = np.mean(corners, axis=0)

        card.image_coordinates = (
            int(round(center[0])),
            int(round(center[1]))
        )

        # The corners are ordered so edges 0-1 and 2-3 are the short sides
        card.pixel_width = float(np.mean([
            np.linalg.norm(corners[1] - corners[0]),
            np.linalg.norm(corners[3] - corners[2]),
        ]))
        card.readable = card.pixel_width >= MIN_READABLE_CARD_WIDTH
        if not card.readable:
            return card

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
            flags=cv2.INTER_CUBIC,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0)
        )

        corner_images = [None, None]
        threshold_corners = [None, None]
        corner_width, corner_height, scale = 88, 225, 1

        corner_images[0] = cv2.resize(card.image[:corner_height, :corner_width], (0,0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        # The bottom-right corner is upside down, rotate it so it matches the top-left corner
        corner_images[1] = cv2.resize(
            cv2.rotate(card.image[-corner_height:, -corner_width:], cv2.ROTATE_180),
            (0,0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA
        )

        for i in range(2):
            # Inverted Otsu threshold: symbols become white on black like the reference images.
            # (Done locally so the whole-image brightness calibration isn't overwritten.)
            greyscale = cv2.cvtColor(corner_images[i], cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(greyscale, (5, 5), 0)
            _, threshold_corners[i] = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

            card.symbol_colours[i] = self.find_symbol_colour(corner_images[i], threshold_corners[i])

            # Split at the empty band between rank and suit (a fixed split cut through the suit symbol)
            rank_split = self.find_rank_suit_split(threshold_corners[i])
            card.rank_images[i] = self.extract_symbol(
                threshold_corners[i][:rank_split], RANK_IMAGE_WIDTH, RANK_IMAGE_HEIGHT, merge_blobs=True
            )
            card.suit_images[i] = self.extract_symbol(
                threshold_corners[i][rank_split:], SUIT_IMAGE_WIDTH, SUIT_IMAGE_HEIGHT
            )

        card.corner_images = threshold_corners

        return card

    # Find the row to split a thresholded corner into rank (above) and suit (below):
    # the middle of the longest run of empty rows between them
    def find_rank_suit_split(self, corner, search_start=0.3, search_end=0.85, default=0.65):
        height, width = corner.shape[:2]
        # Only look at the left part where the index is printed: skip the card's edge, and stop before
        # the right side where large centre pips / face card frames reach in and fill every row
        inner = corner[:, int(width * 0.08):int(width * 0.65)]
        filled = np.count_nonzero(inner, axis=1) > 0.02 * inner.shape[1]

        best_length, best_split = 0, int(height * default)
        run_start = None
        for y in range(int(height * search_start), int(height * search_end) + 1):
            is_empty = y < int(height * search_end) and not filled[y]
            if is_empty and run_start is None:
                run_start = y
            elif not is_empty and run_start is not None:
                if y - run_start > best_length:
                    best_length, best_split = y - run_start, (run_start + y) // 2
                run_start = None
        return best_split

    # Decide whether a corner's symbols are printed in red or black ink
    def find_symbol_colour(self, corner_image, threshold_corner, red_fraction=0.3):
        ink = threshold_corner > 0
        if np.count_nonzero(ink) == 0:
            return None
        hsv = cv2.cvtColor(corner_image, cv2.COLOR_BGR2HSV)
        hue, saturation = hsv[:, :, 0][ink], hsv[:, :, 1][ink]
        # OpenCV hue is 0-179, red wraps around both ends
        is_red = ((hue < 10) | (hue > 160)) & (saturation > 80)
        return "red" if np.count_nonzero(is_red) / is_red.size > red_fraction else "black"

    # Crop the largest white blob out of a thresholded region and resize it to the reference size.
    # merge_blobs joins blobs beside the largest one (needed for the two digits of "10").
    def extract_symbol(self, region, width, height, merge_blobs=False):
        contours, _ = cv2.findContours(region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        region_h, region_w = region.shape[:2]

        # Ignore blobs touching the edge of the region (card border, pieces of the large centre pips)
        def touches_edge(c):
            x, y, w, h = cv2.boundingRect(c)
            return x <= 1 or y <= 1 or x + w >= region_w - 1 or y + h >= region_h - 1
        inner = [c for c in contours if not touches_edge(c)]
        contours = inner if len(inner) > 0 else contours
        if len(contours) == 0:
            return None

        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        largest = contours[0]
        if cv2.contourArea(largest) <= 0:
            return None
        kept = [largest]
        if merge_blobs:
            _, ly, _, lh = cv2.boundingRect(largest)
            for c in contours[1:]:
                _, y, _, h = cv2.boundingRect(c)
                overlap = min(ly + lh, y + h) - max(ly, y)
                if cv2.contourArea(c) > 0.3 * cv2.contourArea(largest) and overlap > 0.5 * lh:
                    kept.append(c)

        x_pos, y_pos, w, h = cv2.boundingRect(np.vstack(kept))
        return cv2.resize(region[y_pos:y_pos+h, x_pos:x_pos+w], (width, height), interpolation=cv2.INTER_NEAREST)

    # Load the reference rank and suit images from the installed card_images folder
    def load_reference_images(self):
        image_dir = os.path.join(get_package_share_directory('card_detection'), 'card_images')

        def load(names, width, height):
            references = {}
            for name in names:
                path = os.path.join(image_dir, name + ".jpg")
                image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
                if image is None:
                    self.get_logger().warn("Could not load reference image: " + path)
                    continue
                image = cv2.resize(image, (width, height))
                # Re-binarize since the jpgs have compression artifacts
                _, image = cv2.threshold(image, 127, 255, cv2.THRESH_BINARY)
                references[name] = image
            return references

        ranks = load(RANK_NAMES, RANK_IMAGE_WIDTH, RANK_IMAGE_HEIGHT)
        suits = load(SUIT_NAMES, SUIT_IMAGE_WIDTH, SUIT_IMAGE_HEIGHT)
        self.get_logger().info("Loaded %d rank and %d suit reference images" % (len(ranks), len(suits)))
        return ranks, suits

    # Find the reference image with the smallest pixel difference to the given image
    def best_match(self, image, references):
        best_name, best_diff = "Unknown", float("inf")
        if image is None:
            return best_name, best_diff
        for name, reference in references.items():
            diff = np.sum(cv2.absdiff(image, reference)) / 255
            if diff < best_diff:
                best_name, best_diff = name, diff
        return best_name, best_diff

    # Compare both corners of the card against the references and keep the best rank and suit
    def match_card(self, card: Card) -> None:
        for i in range(2):
            rank, rank_diff = self.best_match(card.rank_images[i], self.rank_references)
            if rank_diff < card.rank_diff:
                card.rank, card.rank_diff = rank, rank_diff

            # Only compare against suits of the ink's colour (red: Hearts/Diamonds, black: Spades/Clubs)
            suit_references = self.suit_references
            if card.symbol_colours[i] in SUITS_BY_COLOUR:
                allowed = SUITS_BY_COLOUR[card.symbol_colours[i]]
                suit_references = {name: ref for name, ref in self.suit_references.items() if name in allowed}
            suit, suit_diff = self.best_match(card.suit_images[i], suit_references)
            if suit_diff < card.suit_diff:
                card.suite, card.suit_diff = suit, suit_diff

        if card.rank_diff > RANK_DIFF_MAX:
            card.rank = "Unknown"
        if card.suit_diff > SUIT_DIFF_MAX:
            card.suite = "Unknown"

    # Order the 4 corners clockwise as the card's top-left, top-right, bottom-right, bottom-left,
    # where the card's "top" is always a short edge. A sideways card is therefore rotated upright
    # by the warp instead of being squashed. (Which short edge becomes the top doesn't matter,
    # since both index corners are read and the bottom one is rotated 180 degrees.)
    def order_card_points(self, points):
        points = np.asarray(points, dtype=np.float32).reshape(4, 2)

        # Sort clockwise by angle around the centre (image y points down, so increasing angle is clockwise).
        # Unlike the x+y / y-x trick, this still works when the card is rotated ~45 degrees.
        center = points.mean(axis=0)
        angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
        points = points[np.argsort(angles)]

        # Start from the corner closest to the image's top-left to keep upright cards unchanged
        points = np.roll(points, -int(np.argmin(points.sum(axis=1))), axis=0)

        # If the first edge is the long one, the card is sideways: shift the start by one corner
        # so the first edge (which maps to the warped image's top) is a short edge
        first_edge = np.linalg.norm(points[1] - points[0])
        second_edge = np.linalg.norm(points[2] - points[1])
        if first_edge > second_edge:
            points = np.roll(points, -1, axis=0)

        return points.astype(np.float32)

        


def main():
    rclpy.init()
    node = CardDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
