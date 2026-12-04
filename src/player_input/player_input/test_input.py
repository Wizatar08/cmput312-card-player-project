"""Fake game node: drives player_input through show -> prompt -> service cycles.

Publishes "hit or stand" to /player_input/show, then PUBLISHES PLAYER_TURN
to /game_state to trigger the prompt. Serves /player_hit and /player_stand;
each call logs the request and restarts the cycle.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Empty
from std_srvs.srv import Trigger


class TestInput(Node):
    def __init__(self):
        super().__init__('test_driver')
        self.show_pub = self.create_publisher(
            String, 'player_input/show', 10
        )

        self.prompt_cli = self.create_client(
            Trigger, 'player_input/prompt'
        )

        # Stand in for the game's services so player_input has somewhere to call.
        self.create_service(Trigger, '/player_hit',   self.on_hit)
        self.create_service(Trigger, '/player_stand', self.on_stand)

        self._prompt_timer = None
        # Small delay on startup so player_input has finished setting up.
        self.create_timer(1.0, self._start_once)
        self._started = False

    # ---- cycle --------------------------------------------------------------
    def _start_once(self):
        if self._started:
            return
        self._started = True
        self.run_cycle()

    def run_cycle(self):
        """Show the message, then prompt shortly after."""
        self.show_pub.publish(String(data='hit or stand'))
        self._schedule_prompt()

    def _schedule_prompt(self):
        if self._prompt_timer is not None:
            self._prompt_timer.cancel()
            self._prompt_timer.destroy()
        # Delay so the show message prints before the "> " prompt appears.
        self._prompt_timer = self.create_timer(0.3, self._prompt_once)

    def _prompt_once(self):
        self._prompt_timer.cancel()
        self._prompt_timer.destroy()
        self._prompt_timer = None
        if not self.prompt_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('failed to prompt player')
            return
        self.prompt_cli.call_async(Trigger.Request()).add_done_callback(
            self._on_prompt_done)

    def _on_prompt_done(self, future):
        if future.exception() is not None:
            self.get_logger().warn(f'prompt failed: {future.exception()}')
        else:
            self.get_logger().info('prompt sent')

    # ---- services (called by player_input) ----------------------------------
    def on_hit(self, req, resp):
        self.get_logger().info('HIT received')
        resp.success = True
        resp.message = 'hit accepted'
        self.run_cycle()
        return resp

    def on_stand(self, req, resp):
        self.get_logger().info('STAND received')
        resp.success = True
        resp.message = 'stand accepted'
        self.run_cycle()
        return resp


def main():
    rclpy.init()
    node = TestInput()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
