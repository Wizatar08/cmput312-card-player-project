"""
Keyboard controls for the blackjack game.
    ros2 run player_input player_input

Keys (then Enter):
    n  start a new game
    h  hit
    s  stand
    v  toggle the vacuum
    ?  show the keys
"""

import threading
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger


HELP = 'Keys: n = new game, h = hit, s = stand, v = toggle vacuum, ? = help'


class PlayerInput(Node):
    def __init__(self):
        super().__init__('player_input')

        # key -> (service client, what it does, message if game logic refuses it)
        self.game_commands = {
            'n': (self.create_client(Trigger, '/start_game'), 'New game',
                  "Can't start a new game, one is already in progress"),
            'h': (self.create_client(Trigger, '/player_hit'), 'Hit',
                  "Can't hit, it's not your turn"),
            's': (self.create_client(Trigger, '/player_stand'), 'Stand',
                  "Can't stand, it's not your turn"),
        }

        # Messages from the game to show the player
        self.create_subscription(String, 'player_input/show', self.on_show, 10)
        self.solenoid_pub = self.create_publisher(Bool, 'arm_kinematics/solenoid', 10)

        self.is_active = True
        self.is_vacuuming = False

        # input() blocks, so read the keyboard on its own thread
        self.worker_thread = threading.Thread(target=self.worker, daemon=True)
        self.worker_thread.start()

    # --- Commands --- #

    def _call_game(self, key):
        client, name, refused_msg = self.game_commands[key]
        if not client.wait_for_service(timeout_sec=1.0):
            print(f'{name}: game logic is not running')
            return

        def on_response(future):
            try:
                if future.result().success:
                    print(f'{name}: OK')
                else:
                    print(refused_msg)
            except Exception as e:
                print(f'{name} failed: {e}')

        client.call_async(Trigger.Request()).add_done_callback(on_response)

    def _toggle_vacuum(self):
        self.is_vacuuming = not self.is_vacuuming
        self.solenoid_pub.publish(Bool(data=self.is_vacuuming))
        print(f'Vacuum solenoid {"on" if self.is_vacuuming else "off"}')

    # --- Keyboard thread --- #

    def worker(self):
        print(HELP)
        while rclpy.ok() and self.is_active:
            try:
                key = input('> ').strip().lower()
            except (EOFError, KeyboardInterrupt):
                return

            if not key:
                continue
            if key in self.game_commands:
                self._call_game(key)
            elif key == 'v':
                self._toggle_vacuum()
            else:
                if key not in ('?', 'help'):
                    print(f'Unknown key "{key}"')
                print(HELP)

    # --- Callbacks --- #

    def on_show(self, msg):
        print(msg.data)


def main():
    rclpy.init()
    node = PlayerInput()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.is_active = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
