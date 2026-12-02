import rclpy
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Boolean
from geometry_msgs.msg import Point, Vector3

from custom_actions.action import DealCard

# TODO: Set Poses for the robot arm to go to
DECK_POSE = [0.0, 0.0, 0.0]
LEDGE_POSE = [0.5, 0.0, 0.0]
FLIP_OBSERVE_POSE = [0.5, 0.5, 0.0]
PLAYER_SEAT_POSE = [1.0, 0.0, 0.0]
DEALER_SEAT_POSE = [1.0, 0.5, 0.0]


def get_phases(go_to, vacuum, servo_to_card, target_pose, target):
    # Grip Positions
    CLOSE = False
    OPEN = True
    return [
        # name, action(s), face_up_only
        ("to_deck", [go_to(DECK_POSE)], False),
        ("grasp", [vacuum(CLOSE)], False),
        ("to_ledge", [go_to(LEDGE_POSE)], True),   # flip
        ("drop_to_flip", [vacuum(OPEN)], True),
        ("to_flip_observe", [go_to(FLIP_OBSERVE_POSE)], True),
        ("visual_servo", [servo_to_card()], True),
        ("grasp_flipped", [vacuum(CLOSE)], True),
        ("to_target", [go_to(target_pose(target))], False),
        ("release", [vacuum(OPEN)], False)
    ]


class FibonacciActionServer(Node):

    def __init__(self):
        super().__init__('fibonacci_action_server')
        self.publisher_position = self.create_publisher(
                Point,
                'arm_kinematics/go_to_position',
                10)
        self.publisher_angles = self.create_publisher(
                Vector3,
                'arm_kinematics/set_joint_angles',
                10)
        self.publisher_vacuum = self.create_publisher(
                Vector3,
                'end_effector/set_vacuum',
                10)
        self._action_server = ActionServer(
            self,
            DealCard,
            'deal_card',
            self.execute_callback)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')
        PHASES = get_phases(
            self.go_to_position,
            self.vacuum,
            self.servo_to_card,
            self.target_pose,
            goal_handle.request.target
        )
        for name, cmds, face_up_only in PHASES:
            if face_up_only and not goal_handle.request.face_up:
                self.get_logger().info(
                        f'Skipping phase {name} because card is face down')
                continue
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result = DealCard.Result(success=False)
                return result

            for cmd in cmds:
                self.get_logger().info(f'Executing command in phase {name}')
                try:
                    cmd()
                except Exception as e:
                    self.get_logger().error(
                            f'Error executing command in phase {name}: {e}')
                    goal_handle.abort()
                    result = DealCard.Result(success=False)
                    return result

        # End Dealing when Robot is Done Dealing
        goal_handle.succeed()
        result = DealCard.Result(success=True)
        return result

    # --- Command Functions --- #
    def go_to_position(self, position):
        msg = Point()
        msg.x, msg.y, msg.z = position
        self.publisher_position.publish(msg)
        self.get_logger().info(f'Published go_to_position: {msg}')

    def vacuum(self, is_open):
        msg = Boolean(data=is_open)
        self.publisher_vacuum.publish(msg)
        self.get_logger().info(f'Published vacuum: {msg}')

    def servo_to_card(self):
        # TODO: This relies on visual servoing,
        pass

    def target_pose(self, target):
        if target == "player":
            return PLAYER_SEAT_POSE
        if target == "dealer":
            return DEALER_SEAT_POSE
        else:
            raise ValueError(f"Unknown seat: {target}")


def main(args=None):
    try:
        with rclpy.init(args=args):
            fibonacci_action_server = FibonacciActionServer()

            rclpy.spin(fibonacci_action_server)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
