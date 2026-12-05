import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Int32MultiArray
from serial import Serial


class PanTiltController(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        self.serial = Serial('/dev/ttyACM0', 115200, timeout=1)
        self.max_freq = 1000

        self._serial_message = b"0 0\r\n"
        self._thread = threading.Thread(target=self._thread_loop, daemon=True)
        self._init_serial()

        self.move_sub = self.create_subscription(
            Int32MultiArray, 'pt_controller/move', self.on_move, 10
        )
        timer_period = 0.001  # seconds
        self.timer = self.create_timer(timer_period, self.on_timer)

    # --- Callbacks --- #
    def on_timer(self):
        if self.serial.inWaiting() > 0:
            self._send_msg(self._serial_message)
            data_str = self.serial.read(self.serial.inWaiting()).decode("ascii")
            if re.search("[a-zA-Z]", data_str):
                self.get_logger().info(f"Serial: {data_str.strip()}")

    def on_move(self, msg: Int32MultiArray):
        speeds = msg.data
        if not len(speeds) == 2: 
            self.get_logger.warn("Expected 2 inputs")
        else:
            self._move(*speeds)


    # --- Helpers --- #
    def _init_serial(self):
        print("Initializing Serial")
        if not self.serial.isOpen():
            self.serial.open()
            time.sleep(0.5)  # wait for connection to open

        self.serial.reset_output_buffer()
        self.serial.reset_input_buffer()

        time.sleep(0.1)  # wait for connection to open
        startup_msg = self.serial.read_all().decode("utf-8")

        # Do this because the board is jank and doesnt reset properly sometimes
        while STARTUP_MSG not in startup_msg:
            print("Soft rebooting board")
            self.serial.write(b"\x04")
            self.serial.flush()
            time.sleep(0.1)  # wait for connection to open
            startup_msg = self.serial.read_all().decode("utf-8")

    def _send_msg(self, msg: bytes):
        self.serial.write(msg)
        self.serial.flush()

    def _move(self, x_freq: float, y_freq: float):
            # bound frequencies
            x_freq = x_freq if x_freq < self.max_freq else self.max_freq
            x_freq = x_freq if x_freq > -self.max_freq else -self.max_freq
            y_freq = y_freq if y_freq < self.max_freq else self.max_freq
            y_freq = y_freq if y_freq > -self.max_freq else -self.max_freq

            self._serial_message = f"{x_freq:.0f} {y_freq:.0f}\r\n".encode()

    def destroy_node(self):
        try:
            self.serial.close()
        finally:
            super().destroy_node()

def main(args=None):
    rclpy.init(args=args)

    node = PanTiltController()

    rclpy.spin(node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

