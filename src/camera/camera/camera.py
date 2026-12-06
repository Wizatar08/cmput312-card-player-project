import os

# Fix a crash with OpenCV windows (same as cd_node)
os.environ["GDK_BACKEND"] = "x11"
os.environ["QT_QPA_PLATFORM"] = "xcb"

import threading

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

IMAGE_WINDOW_NAME = 'Card detection'
THRESHOLD_WINDOW_NAME = 'Thresholded image'

class CameraNode(Node):
    """Reads colour and depth frames from an Intel RealSense camera and publishes them as sensor_msgs/Image.

    The depth image is aligned to the colour image (same size, pixel (u, v) in one matches (u, v) in the
    other), stored as 32FC1 in metres (0 = no reading), and has the same header stamp as the colour image.
    """

    def __init__(self):
        super().__init__('camera')

        # Colour at the camera's highest resolution so far away cards still have readable corners.
        # The depth sensor can't go that high, so it runs at its own resolution and is aligned
        # (resampled) to the colour image below; both published images end up at the colour size.
        self.declare_parameter('width', 1920)
        self.declare_parameter('height', 1080)
        self.declare_parameter('depth_width', 1280)
        self.declare_parameter('depth_height', 720)
        self.declare_parameter('fps', 30)
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('serial', '') # Leave empty to use the first RealSense found; set to pick a specific camera
        self.declare_parameter('sharpness', 65)

        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.depth_width = self.get_parameter('depth_width').value
        self.depth_height = self.get_parameter('depth_height').value
        self.fps = self.get_parameter('fps').value
        self.serial = self.get_parameter('serial').value
        self.frame_id = self.get_parameter('frame_id').value
        self.sharpness = self.get_parameter('sharpness').value

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, 'card_detection/receive_image', 10)
        self.depth_publisher = self.create_publisher(Image, 'card_detection/receive_depth', 10)

        self.pipeline = rs.pipeline()
        config = rs.config()
        if self.serial:
            config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        config.enable_stream(rs.stream.depth, self.depth_width, self.depth_height, rs.format.z16, self.fps)
        profile = self.pipeline.start(config)

        device = profile.get_device()
        # Raw depth values are in device units; multiply by this to get metres
        self.depth_scale = device.first_depth_sensor().get_depth_scale()
        self.set_colour_sharpness(device, self.sharpness)
        # Reproject depth into the colour camera's view so both images share pixel coordinates
        self.align = rs.align(rs.stream.color)

        self.get_logger().info('Started RealSense %s (serial %s): colour %dx%d, depth %dx%d @ %d fps' % (
            device.get_info(rs.camera_info.name), device.get_info(rs.camera_info.serial_number),
            self.width, self.height, self.depth_width, self.depth_height, self.fps))

        self.running = True
        self.thread = threading.Thread(target=self.camera_loop, daemon=True)
        self.thread.start()


        # Show images from card detection in a single window, replacing the previous image each time
        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_thresholded_image = None
        self.image_subscription = self.create_subscription(Image, 'card_detection/image_save', self._on_image, 10)
        self.thresholded_image_subscription = self.create_subscription(Image, 'card_detection/thresholded_image', self._on_threshold_image, 10)
        # OpenCV only redraws its windows (and responds to moving/closing them) inside waitKey(),
        # so call it regularly rather than only when an image arrives
        self.gui_timer = self.create_timer(1.0 / 30, self._update_window)
        self.threshold_gui_timer = self.create_timer(1.0 / 30, self._update_threshold_window)

    # Set the colour sensor's sharpness, clamped to the range this camera supports.
    # Logs a warning instead of crashing if the camera doesn't have the option.
    def set_colour_sharpness(self, device, sharpness):
        if sharpness < 0:
            return
        try:
            color_sensor = device.first_color_sensor()
        except RuntimeError:
            self.get_logger().warn('No colour sensor found, sharpness not set')
            return
        if not color_sensor.supports(rs.option.sharpness):
            self.get_logger().warn('Colour sensor does not support sharpness, not set')
            return

        option_range = color_sensor.get_option_range(rs.option.sharpness)
        value = min(max(float(sharpness), option_range.min), option_range.max)
        color_sensor.set_option(rs.option.sharpness, value)
        self.get_logger().info('Colour sharpness set to %d (range %d-%d, default %d)' % (
            value, option_range.min, option_range.max, option_range.default))

    def camera_loop(self):
        while self.running and rclpy.ok():
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=5000)
            except RuntimeError as e:
                # Raised on timeout, e.g. if the camera is unplugged
                self.get_logger().warn('No frame from camera: %s' % e)
                continue

            frames = self.align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue

            # Both images get the same stamp so subscribers can pair them up exactly
            stamp = self.get_clock().now().to_msg()

            # Get image
            image = np.asanyarray(color_frame.get_data())
            msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id

            # Get depth array
            depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * self.depth_scale
            depth_msg = self.bridge.cv2_to_imgmsg(depth, encoding='32FC1')
            depth_msg.header.stamp = stamp
            depth_msg.header.frame_id = self.frame_id

            # Publish both. On Ctrl+C rclpy shuts down while this thread may be mid-publish, which raises;
            # that's expected, so just stop the loop quietly.
            try:
                self.publisher.publish(msg)
                self.depth_publisher.publish(depth_msg)
            except Exception:
                if not rclpy.ok():
                    break
                raise
    def _on_image(self, msg):
        self.latest_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def _on_threshold_image(self, msg):
        self.latest_thresholded_image = self.bridge.imgmsg_to_cv2(msg, 'mono8')

    def _update_window(self):
        if self.latest_image is not None:
            cv2.imshow(IMAGE_WINDOW_NAME, self.latest_image)
            self.latest_image = None
        cv2.waitKey(1)

    def _update_threshold_window(self):
        if self.latest_thresholded_image is not None:
            cv2.imshow(THRESHOLD_WINDOW_NAME, self.latest_thresholded_image)
            self.latest_thresholded_image = None
        cv2.waitKey(1)

    def destroy_node(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        self.pipeline.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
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
