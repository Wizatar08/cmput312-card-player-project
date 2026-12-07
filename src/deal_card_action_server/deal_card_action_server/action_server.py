import math
import threading
import time
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, Float32
from std_srvs.srv import Trigger
from geometry_msgs.msg import Point, Vector3

from custom_actions.action import DealCard

# Wait-for-arrival settings (positions are in the same units as the poses, cm)
ARRIVAL_TOLERANCE = 10.0      # end effector must be this close to the target...
ARRIVAL_STABLE_READINGS = 3  # ...for this many position updates in a row (arm has settled)
MOVE_TIMEOUT_S = 15.0        # give up (abort the deal) if the arm hasn't arrived by then
VACUUM_SETTLE_S = 0.5        # time for the suction to grab/let go after switching

# World Coords
# Ground level: Z=5
# DECK_POSE_ABOVE = [3.5, 27.5, 10] 
# DECK_POSE = [3.5, 27.5, 10] 
# LEDGE_POSE = [2.2, -27.1, 23.2]
# FLIP_OBSERVE_POSE = [3.0, -23.9, 6]
# PLAYER_SEAT_POSE = [[-20.0, 17.6, 10], [-20.0, 17.6, 6] ]
# DEALER_SEAT_POSE = [[-20.0, -17.6, 10], [-20.0, 17.6, 6] ]

# Angles
RESET_POSE = [0, 117, -117]
DECK_POSE = [-94, -91, -30]
DECK_POSE_ABOVE = [-94, -45, -80]
# TODO: Set flipping positions in joint angle coordinates
LEDGE_POSE = [2.2, -27.1, 23.2]
FLIP_OBSERVE_POSE = [3.0, -23.9, 6]
PLAYER_SEAT_POSE = [
    [0, -97, -15], # Above
]
DEALER_SEAT_POSE = [
    [-40, -97, -15], # Above
]

def get_phases(go_to, vacuum, target_pose, target, turn_on_motor, next_deal, servo):
    # Grip Positions
    CLOSE = True
    OPEN = False
    return [
        # name, action(s), face_up_only
        # lambdas so each command runs when its phase is reached, not when the list is built
        ("reset", [lambda: go_to(RESET_POSE), lambda: servo(90.0)], False),
        ("to_deck", [lambda: go_to(DECK_POSE, True), lambda: turn_on_motor(3)], False),
        ("grasp", [lambda: vacuum(CLOSE), lambda: go_to(DECK_POSE_ABOVE)], False),
        ("to_ledge", [lambda: go_to(LEDGE_POSE)], True),   # flip
        ("drop_to_flip", [lambda: vacuum(OPEN)], True),
        ("to_flip_observe", [lambda: go_to(FLIP_OBSERVE_POSE)], True),
        ("grasp_flipped", [lambda: vacuum(CLOSE)], True),
        ("to_target", [lambda: go_to(target_pose(target)[0], True)], False),
        ("release", [lambda: vacuum(OPEN), next_deal], False)
        
    ]


class DealCardActionServer(Node):

    def __init__(self):
        super().__init__('fibonacci_action_server')
        self.publisher_position = self.create_publisher(
            Point,
            'arm_kinematics/go_to_position',
            10)
        self.servo_pub = self.create_publisher(
            Float32,
            'arm_kinematics/set_servo_angle',
            10)
        self.turn_off_motor_pub = self.create_publisher(
            Int32,
            'arm_kinematics/turn_off_motor',
            10)
        self.turn_on_motor_pub = self.create_publisher(
            Int32,
            'arm_kinematics/turn_on_motor',
            10)
        self.publisher_angles = self.create_publisher(
            Vector3,
            'arm_kinematics/set_joint_angles',
            10)
        self.publisher_vacuum = self.create_publisher(
            Bool,
            'arm_kinematics/solenoid',
            10)

        self.deal_cli = self.create_client(Trigger, '/deal_done')

        # Latest end effector position from arm_kinematics. Its own callback group lets it
        # keep updating (on another executor thread) while a deal blocks waiting for it.
        self._ee_lock = threading.Lock()
        self._ee_pos = None
        self._ee_count = 0   # increases with every position update
        # Invese Kinematics
        # self.create_subscription(
        #     Vector3, 'arm_kinematics/ee_world_coords', self.on_ee_coords, 10,
        #     callback_group=MutuallyExclusiveCallbackGroup())
        # Angles
        self.create_subscription(
            Vector3, 'arm_kinematics/joint_angles', self.on_ee_coords, 10,
            callback_group=MutuallyExclusiveCallbackGroup())

        self._action_server = ActionServer(
            self,
            DealCard,
            'deal_card',
            self.execute_callback)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')
        PHASES = get_phases(
            self.go_to_angles,
            # self.go_to_position,
            self.vacuum,
            self.target_pose,
            goal_handle.request.target,
            self.turn_on_motor,
            self.next_deal,
            self.set_servo_angle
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

    def on_ee_coords(self, msg: Vector3):
        with self._ee_lock:
            self._ee_pos = (msg.x, msg.y, msg.z)
            self._ee_count += 1

    # --- Command Functions --- #
    def go_to_position(self, position, turn_off_motor_3: bool = False):
        """Move the end effector to position and block until it gets there.
        With turn_off_motor_3, motor 3 is switched off (unpowered, free to move) as soon as it arrives."""
        msg = Point()
        msg.x, msg.y, msg.z = (float(v) for v in position)  # Point needs floats, not ints
        self.publisher_position.publish(msg)
        self.get_logger().info(f'Published go_to_position: {msg}')

        # Blocks until the arm has settled at the target (raises and aborts the deal if it never does)
        self.wait_for_arrival((msg.x, msg.y, msg.z))

        motor_msg = Int32(data=3)
        if turn_off_motor_3:
            self.turn_off_motor_pub.publish(motor_msg)
            self.get_logger().info('Arrived, turned off motor 3')
        else:
            self.turn_on_motor_pub.publish(motor_msg)

    def go_to_angles(self, angles, turn_off_motor_3: bool = False):
        """Move the end effector to position and block until it gets there.
        With turn_off_motor_3, motor 3 is switched off (unpowered, free to move) as soon as it arrives."""
        motor_msg = Int32(data=3)
        if not turn_off_motor_3:
            self.turn_on_motor_pub.publish(motor_msg)
        msg = Vector3()
        msg.x, msg.y, msg.z = (float(v) for v in angles)  # Point needs floats, not ints
        self.publisher_angles.publish(msg)
        self.get_logger().info(f'Published go_to_angles: {msg}')

        # Blocks until the arm has settled at the target (raises and aborts the deal if it never does)
        self.wait_for_arrival((msg.x, msg.y, msg.z))

        if turn_off_motor_3:
            self.turn_off_motor_pub.publish(motor_msg)
            self.get_logger().info('Arrived, turned off motor 3')
            time.sleep(0.2)  # Wait a bit before turning on the motor to avoid jerky motion

    def wait_for_arrival(self, target):
        """
        Block until the end effector has settled within ARRIVAL_TOLERANCE of target.
        Raises (which aborts the deal) on timeout, e.g. if the target had no IK
        solution or arm_kinematics isn't running.
        """
        with self._ee_lock:
            last_count = self._ee_count   # only trust updates that arrive after the command
        stable = 0
        distance = None
        deadline = time.monotonic() + MOVE_TIMEOUT_S

        while time.monotonic() < deadline:
            time.sleep(0.02)
            with self._ee_lock:
                if self._ee_count == last_count:
                    continue
                last_count = self._ee_count
                pos = self._ee_pos

            distance = math.dist(pos, target)
            stable = stable + 1 if distance <= ARRIVAL_TOLERANCE else 0
            if stable >= ARRIVAL_STABLE_READINGS:
                self.get_logger().info(f'Arrived at {target} (off by {distance:.2f})')
                return

        if distance is None:
            raise TimeoutError('no position updates from arm_kinematics (is it running?)')
        raise TimeoutError(
            f'arm did not reach {target} within {MOVE_TIMEOUT_S:.0f} s '
            f'(last seen {distance:.2f} away)')

    def turn_on_motor(self, motor: int):
        turn_on_msg = Int32()
        turn_on_msg.data = motor
        self.turn_on_motor_pub.publish(turn_on_msg)
        self.get_logger().info(f'Turning on motor {motor}')

    def vacuum(self, is_open):
        msg = Bool(data=is_open)
        self.publisher_vacuum.publish(msg)
        self.get_logger().info(f'Published vacuum: {msg}')
        time.sleep(VACUUM_SETTLE_S)
        turn_on_msg = Int32()
        turn_on_msg.data = 3
        self.turn_on_motor_pub.publish(turn_on_msg)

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

    def next_deal(self):
        self.get_logger().info('Calling /deal_done service...')
        self.deal_cli.wait_for_service()
        def on_response(future):
            try:
                future.result()
            except Exception as e:
                self.get_logger().error(f'/deal_done service call failed: {e}')

        self.deal_cli.call_async(Trigger.Request()).add_done_callback(on_response)

    def set_servo_angle(self, angle: float):
        self.servo_pub.publish(Float32(data=angle))
        self.get_logger().info(f'Set servo angle to {angle}')


def main(args=None):
    # (rclpy.init() can't be used as a context manager on Jazzy)
    rclpy.init(args=args)
    action_server = DealCardActionServer()
    # Multi-threaded so position updates are still received while a deal is waiting
    executor = MultiThreadedExecutor()
    executor.add_node(action_server)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        action_server.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()


