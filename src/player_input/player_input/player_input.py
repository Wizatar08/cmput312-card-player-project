"""
This file is the CLI for the blackjack game.
No package needed — run directly:
    source /opt/ros/<distro>/setup.bash
    python3 player_input.py
"""

import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class PlayerInput(Node):
    def __init__(self):
        super().__init__('player_input')
        self.player_clients = {
            'h': (
                self.create_client(Trigger, '/player_hit'),
                self._on_hit_response
            ),
            's': (
                self.create_client(Trigger, '/player_stand'),
                self._on_stand_response
            )
        }
        self.trigger = threading.Event()
        self.create_subscription(
            String, 'player_input/show', self.on_show, 10
        )
        self.create_service(
            Trigger, 'player_input/prompt', self.on_prompt
        )

        self.is_active = True

        self.worker_thread = threading.Thread(
            target=self.worker, daemon=True
        )
        self.worker_thread.start()

    # --- Helpers --- #

    def _on_hit_response(self, future):
        try:
            future.result()
        except Exception as e:
            self.get_logger().error(f'Hit service call failed: {e}')

    def _on_stand_response(self, future):
        try:
            future.result()
        except Exception as e:
            self.get_logger().error(f'Stand service call failed: {e}')

    # --- Worker thread --- #

    def worker(self):
        while rclpy.ok() and self.is_active:
            if not self.trigger.wait(timeout=0.5):
                continue
            self.trigger.clear()
            try:
                line = input('> ').strip().lower()
            except (EOFError, KeyboardInterrupt):
                return
            cli, callback = self.player_clients[line]
            if cli.wait_for_service(timeout_sec=1.0):
                cli.call_async(
                        Trigger.Request()
                ).add_done_callback(callback)
            else:
                print(f'command {line} unavailable')

    # --- Callbacks --- #

    def on_show(self, msg):                       # print trigger
        print(f'{msg.data}')

    def on_prompt(self, req, resp):                     # input trigger
        self.trigger.set()
        resp.success = True
        return resp


def main():
    rclpy.init()
    node = PlayerInput()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
