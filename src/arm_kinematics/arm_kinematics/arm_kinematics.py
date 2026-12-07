import argparse
import rclpy
import asyncio
import threading
import moteus
import numpy as np
import math
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import Float32, Bool, Int32
from gpiozero import AngularServo, DigitalOutputDevice

class ArmKinematics(Node):

    L1 = 12.5 + 6.2 + 0.3 # 19
    L2 = 11
    L3 = 20

    MOTOR_IDS = (1, 2, 3)
    # Motor revolutions per joint revolution (set to 1.0 if moteus's own
    # motor_position.rotor_to_output_ratio already accounts for the gearing)
    GEAR_RATIOS = (1.0, 1.0, 1.0)
    MULTI = (1.0, 1.0, -1.0)
    # Joint angle (deg) at which each motor reads 0 revolutions
    JOINT_OFFSETS_DEG = (0.0, 0.0, 0.0)

    CONTROL_PERIOD_S = 0.02     # 50 Hz; must be faster than the moteus watchdog timeout
    # Motion limits at the joint; lower = slower, gentler moves.
    # moteus plans a smooth trajectory to each new target using these.
    JOINT_VELOCITY_LIMIT_DEG_S = 45.0     # deg/s
    JOINT_ACCEL_LIMIT_DEG_S2 = 60.0       # deg/s^2
    MAXIMUM_TORQUE = [1.0, 2.0, 1.0]        # Nm

    # How long to keep driving the end effector servo after a command before letting it go.
    # Long enough for a full sweep; raise it if the servo stops short of the angle.
    SERVO_MOVE_TIME_S = 0.7

    # Servo angle that keeps the end effector facing straight down, as a function of link 3's angle from
    # vertical (q2 + q3):  servo = SERVO_DOWN_SIGN * (q2 + q3) + SERVO_DOWN_OFFSET_DEG
    # These depend on how the servo is mounted, so calibrate them (see point_servo_down).
    SERVO_DOWN_SIGN = 1.0
    SERVO_DOWN_OFFSET_DEG = 0.0

    # Joint angle limits
    Q1_MIN_DEG = -105.0
    Q1_MAX_DEG = 105.0
    Q2_MIN_DEG = -118.4
    Q2_MAX_DEG = 117.0

    def __init__(self):
        super().__init__('arm_kinematics')

        self.subscription_position = self.create_subscription(
            Point, 'arm_kinematics/go_to_position', self.on_go_to_position, 10
        )
        self.subscription_angles = self.create_subscription(
            Vector3, 'arm_kinematics/set_joint_angles', self.on_set_joint_angles, 10
        )
        self.servo_angle = self.create_subscription(
            Float32, 'arm_kinematics/set_servo_angle', self.on_set_servo_angles, 10
        )
        self.solenoid_switch = self.create_subscription(
            Bool, 'arm_kinematics/solenoid', self.on_solenoid, 10
        )
        self.turn_on_motor = self.create_subscription(
            Int32, 'arm_kinematics/turn_on_motor', self.on_turn_on_motor, 10
        )
        self.turn_off_motor = self.create_subscription(
            Int32, 'arm_kinematics/turn_off_motor', self.on_turn_off_motor, 10
        )

        self.controllers = []
        self.motor_is_on = []
        self.transport = None
        self._target_deg = None      # commanded joint angles, None = motors stopped
        self._current_deg = None     # last measured joint angles
        self._running = True
        self.get_logger().info("Starting arm_kinematics with no target position")

        # Initialize end effector servo motor.
        # initial_value=None: send no pulses until the first command, so it doesn't jump to centre on startup.
        # The Pi generates the pulses in software, so they jitter and a servo that is always being driven twitches
        # constantly; set_servo_angle stops the pulses again once the servo has had time to get there.
        self.servo_deg = None        # last commanded servo angle, None = never commanded
        self._servo_release_timer = None
        try:
            self.servo = AngularServo(12, min_angle=-180, max_angle=180)
        except:
            self.get_logger().error("Cannot find the end effector servo, all servo commands will be ignored")
            self.servo = None

        try:
            self.solenoid = DigitalOutputDevice(17)      # BCM pin
        except:
            self.get_logger().error("Cannot find the end effector solenoid, all servo commands will be ignored")
            self.solenoid = None

        # Publish arm data
        self.world_coords_publisher = self.create_publisher(Vector3, "arm_kinematics/ee_world_coords", 10)
        self.joint_angles_publisher = self.create_publisher(Vector3, "arm_kinematics/joint_angles", 10)
        self.publisher_timer = self.create_timer(0.1, self._publish_arm_data)

        # run control loop for the moteus (needs an async function)
        self._loop = asyncio.new_event_loop()
        self._loop_thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._loop_thread.start()
        self._control_task = asyncio.run_coroutine_threadsafe(self._control_loop(), self._loop)
        self._control_task.add_done_callback(self._on_control_loop_done)

    def _publish_arm_data(self):
        if self._current_deg is not None:
            current_pos = self.get_position(float(self._current_deg[0]), float(self._current_deg[1]), float(self._current_deg[2]))
            self.joint_angles_publisher.publish(Vector3(x=float(self._current_deg[0]), y=float(self._current_deg[1]), z=float(self._current_deg[2])))
            self.world_coords_publisher.publish(Vector3(x=float(current_pos[0]), y=float(current_pos[1]), z=float(current_pos[2])))

    def _joint_deg_to_motor_rev(self, i: int, deg: float) -> float:
        return (deg - self.JOINT_OFFSETS_DEG[i]) / 360.0 * self.GEAR_RATIOS[i] * self.MULTI[i]

    def _joint_deg_to_motor_rev_delta(self, i: int, deg: float) -> float:
        """Convert a joint rate (deg/s or deg/s^2) to motor rev units (no offset)."""
        return abs(deg) / 360.0 * self.GEAR_RATIOS[i]

    def _motor_rev_to_joint_deg(self, i: int, rev: float) -> float:
        # Exact inverse of _joint_deg_to_motor_rev (including MULTI), so measured angles use the same
        # convention as commanded ones
        return rev / (self.GEAR_RATIOS[i] * self.MULTI[i]) * 360.0 + self.JOINT_OFFSETS_DEG[i]

    def _on_control_loop_done(self, fut):
        if not fut.cancelled() and fut.exception() is not None:
            self.get_logger().fatal(f'moteus control loop crashed: {fut.exception()!r}')

    async def _control_loop(self):
        """
        Repeatedly send the current target to every motor. moteus controllers
        drop to a fault/stop state if they don't receive a command within their
        watchdog timeout, so position commands have to be streamed.
        """
        self.transport = moteus.get_singleton_transport()
        self.controllers = [moteus.Controller(id=i, transport=self.transport)
                            for i in self.MOTOR_IDS]
        self._torque = [None] * len(self.MOTOR_IDS)   # last measured torque per motor (Nm)
        self.motor_is_on = [True for i in range(len(self.controllers))]

        # Clear any faults from a previous run
        await self.transport.cycle([c.make_stop() for c in self.controllers])

        while self._running:

            target = self._target_deg

            # Build one command per motor every cycle
            commands = []
            for i, c in enumerate(self.controllers):
                if not self.motor_is_on[i]:
                    # Stop = motor unpowered and free to move by hand (still reports position)
                    commands.append(c.make_stop(query=True))
                elif target is None:
                    commands.append(c.make_query())
                else:
                    commands.append(c.make_position(
                        position=self._joint_deg_to_motor_rev(i, target[i]),
                        velocity=0.0,
                        velocity_limit=self._joint_deg_to_motor_rev_delta(
                            i, self.JOINT_VELOCITY_LIMIT_DEG_S),
                        accel_limit=self._joint_deg_to_motor_rev_delta(
                            i, self.JOINT_ACCEL_LIMIT_DEG_S2),
                        maximum_torque=self.MAXIMUM_TORQUE[i],
                        query=True,
                    ))

            try:
                results = await self.transport.cycle(commands)
                self._update_current_angles(results)
                if self._current_deg is not None:
                    q = self._current_deg
                    pos = self.get_position(q[0], q[1], q[2])
                    solenoid_str = 'N/A' if self.solenoid is None else ('On' if self.solenoid.value else 'Off')
                    servo_str = 'N/A' if self.servo is None or self.servo_deg is None else f'{self.servo_deg:.1f}'

                    torque_str = ', '.join('n/a' if t is None else f'{t*1000:.2f}' for t in self._torque)

                    self.get_logger().info(
                        f'Joint angles: ({q[0]:.1f}, {q[1]:.1f}, {q[2]:.1f}) deg\n'
                        f'World coords: ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f})\n'
                        f'Motor torque: ({torque_str})*10^-3 Nm\n'
                        f'Motor active: (1:{'On' if self.motor_is_on[0] else 'Off'}, 2:{'On' if self.motor_is_on[1] else 'Off'}, 3:{'On' if self.motor_is_on[2] else 'Off'})'
                        f'Solenoid: {solenoid_str}, Servo angle: {servo_str}',
                        throttle_duration_sec=1.0)
            except Exception as e:
                self.get_logger().error(f'moteus communication failed: {e}')

            await asyncio.sleep(self.CONTROL_PERIOD_S)

        await self.transport.cycle([c.make_stop() for c in self.controllers])

    def _update_current_angles(self, results):
        current = list(self._current_deg) if self._current_deg is not None else [None] * 3
        for r in results:
            if r.id in self.MOTOR_IDS:
                i = self.MOTOR_IDS.index(r.id)
                current[i] = self._motor_rev_to_joint_deg(i, r.values[moteus.Register.POSITION])
                self._torque[i] = r.values.get(moteus.Register.TORQUE)
        if all(v is not None for v in current):
            self._current_deg = np.array(current)

    def set_joint_targets(self, q_deg):
        """Command the arm to the given joint angles (degrees), and turn the servo so the end effector faces down there."""
        self._target_deg = np.array(q_deg, dtype=float)
        self.point_servo_down(self._target_deg)

    def point_servo_down(self, q_deg):
        """
        Turn the servo so the end effector faces straight down when the arm is at joint angles q_deg.
        Link 3 leans (q2 + q3) degrees from vertical, so the servo turns the same amount the other way.

        To calibrate: set the joint angles to (0, 90, 0) (link 3 horizontal) and adjust SERVO_DOWN_OFFSET_DEG
        until the end effector points down, then try (0, 45, 0): if it's now tilted twice as far
        instead of down, flip SERVO_DOWN_SIGN.
        """
        servo_deg = self.SERVO_DOWN_SIGN * (q_deg[1] + q_deg[2]) + self.SERVO_DOWN_OFFSET_DEG
        servo_deg = (servo_deg + 180.0) % 360.0 - 180.0
        if abs(servo_deg) > 90.0:
            self.get_logger().info(
                f'End effector needs servo angle {servo_deg:.1f} deg to face down, outside the servo range '
                f'(+-90), so it will be tilted')
        self.set_servo_angle(servo_deg)

    def set_servo_angle(self, servo_deg):
        if self.servo is None:
            return
        value = max(-1.0, min(1.0, servo_deg / 180.0))
        self.servo_deg = value * 180.0
        self.servo.value = value
        self.get_logger().info(f'Setting end effector servo to {self.servo_deg:.2f} deg, actual {value:.2f} deg')

        # Stop sending pulses once the servo has had time to reach the angle (restarting the wait if a new
        # command arrives first). It then holds its position by friction instead of jittering.
        if self._servo_release_timer is not None:
            self._servo_release_timer.cancel()
            self.destroy_timer(self._servo_release_timer)
        self._servo_release_timer = self.create_timer(self.SERVO_MOVE_TIME_S, self._release_servo)

    def _release_servo(self):
        self._servo_release_timer.cancel()
        self.destroy_timer(self._servo_release_timer)
        self._servo_release_timer = None
        self.servo.detach()

    def destroy_node(self):
        # Stop the control loop (which sends a final stop to the motors)
        self._running = False
        try:
            self._control_task.result(timeout=1.0)
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._loop_thread.join(timeout=1.0)
        super().destroy_node()

    # Callback function to start incerse kinematics
    def on_go_to_position(self, msg: Point):

        # Attempt to start inverse kinematics (log a fail if it cannot start)
        q = self.inverse_kinematics(msg, initial_guess=self._current_deg)
        if q is None and self._current_deg is not None:
            q = self.inverse_kinematics(msg)  # retry from the default guess
        if q is None:
            self.get_logger().info(
                f'No IK solution for ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f})')
            return

        self.get_logger().info(
            f'Moving to ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f}) '
            f'with joint angles ({q[0]:.1f}, {q[1]:.1f}, {q[2]:.1f}) deg')
        self.set_joint_targets(q)

    # Callback function for setting the joint angles
    def on_set_joint_angles(self, msg: Vector3):
        requested = np.array((msg.x, msg.y, msg.z), dtype=float)
        q = self._clamp_joint_limits(requested.copy())
        if not np.allclose(q[:2], (requested[:2] + 180.0) % 360.0 - 180.0):
            self.get_logger().info(
                f'Requested joint angles ({msg.x:.1f}, {msg.y:.1f}, {msg.z:.1f}) deg exceed limits '
                f'(q1 [{self.Q1_MIN_DEG:.0f}, {self.Q1_MAX_DEG:.0f}], q2 [{self.Q2_MIN_DEG:.0f}, {self.Q2_MAX_DEG:.0f}]), clamping')

        p = self.get_position(*q)
        self.get_logger().info(
            f'Setting joint angles ({q[0]:.1f}, {q[1]:.1f}, {q[2]:.1f}) deg, '
            f'end effector at ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})')
        self.set_joint_targets(q)

    # Callback function for setting the servo angle
    def on_set_servo_angles(self, msg: Float32):
        self.get_logger().info(f'Recieved set_servo_angle with {msg.data:.1f} deg')
        self.set_servo_angle(msg.data)

    def on_turn_on_motor(self, msg: Int32):
        i = msg.data
        if i in self.MOTOR_IDS:
            motor_id_index = self.MOTOR_IDS.index(i)
            self.motor_is_on[motor_id_index] = True

    def on_turn_off_motor(self, msg: Int32):
        i = msg.data
        if i in self.MOTOR_IDS:
            motor_id_index = self.MOTOR_IDS.index(i)
            self.motor_is_on[motor_id_index] = False

    # True is no suction and False is suction so negate value
    def on_solenoid(self, msg):
        if msg.data:
            self.get_logger().info('Solenoid ON (no suction)')
        else:
            self.get_logger().info('Solenoid OFF (suction)')

        if self.solenoid is not None:
            self.solenoid.value = not msg.data

    # Get J via all joint angles
    def get_jacobian(self, q1_deg: float, q2_deg: float, q3_deg: float):
        J = np.zeros((3, 3))

        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        a = math.sin(q2 + q3)
        b = math.cos(q2 + q3)

        J[0, 0] = -(self.L3 * math.sin(q1) * a) - (self.L2 * math.sin(q2) * math.sin(q1))
        J[0, 1] = (self.L3 * math.cos(q1) * b) + (self.L2 * math.cos(q2) * math.cos(q1))
        J[0, 2] = self.L3 * math.cos(q1) * b
        J[1, 0] = (self.L3 * math.cos(q1) * a) + (self.L2 * math.sin(q2) * math.cos(q1))
        J[1, 1] = (self.L3 * math.sin(q1) * b) + (self.L2 * math.cos(q2) * math.sin(q1))
        J[1, 2] = self.L3 * math.sin(q1) * b
        J[2, 0] = 0
        J[2, 1] = -(self.L3 * a) - (self.L2 * math.sin(q2))
        J[2, 2] = -(self.L3 * a)

        return J

    # Get (x, y, z) via all joint angles
    def get_position(self, q1_deg: float, q2_deg: float, q3_deg: float):

        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        a = math.sin(q2 + q3)
        b = math.cos(q2 + q3)

        x = (self.L3 * math.cos(q1) * a) + (self.L2 * math.sin(q2) * math.cos(q1))
        y = (self.L3 * math.sin(q1) * a) + (self.L2 * math.sin(q2) * math.sin(q1))
        z = (self.L3 * b) + (self.L2 * math.cos(q2)) + self.L1

        return np.array((x, y, z))


    # Solve for joint angles (degrees) that place the end effector at (x, y, z)  using Newton's method.
    # Returns a numpy array (q1, q2, q3) in degrees, or None if it fails to converge.
    def inverse_kinematics(self, msg: Point, initial_guess=None, tol: float = 1e-3, max_iters: int = 100, max_step_deg: float = 20.0):
        x, y, z = msg.x, msg.y, msg.z
        target = np.array((x, y, z), dtype=float)

        # Set initial angle guess
        if initial_guess is None:
            base = math.degrees(math.atan2(y, x))
            if self.Q1_MIN_DEG <= base <= self.Q1_MAX_DEG:
                q = np.array((base, 30.0, 30.0))
            else:
                # Target is behind the base: face the opposite way and lean back
                # (q1 + 180, -q2, -q3 reaches the same point)
                q = np.array((base - 180.0 if base > 0 else base + 180.0, -30.0, -30.0))
        else:
            q = np.array(initial_guess, dtype=float)
        q = self._clamp_joint_limits(q)

        for _ in range(max_iters):
            error = target - self.get_position(*q)
            if np.linalg.norm(error) < tol:
                # Wrap angles to [-180, 180)
                return (q + 180.0) % 360.0 - 180.0

            J = self.get_jacobian(*q)  # derivatives w.r.t. radians

            # Least-squares solve behaves like a pseudo-inverse near singularities
            dq_rad, *_ = np.linalg.lstsq(J, error, rcond=None)
            dq = np.degrees(dq_rad)

            # Limit step size so Newton doesn't overshoot wildly far from the solution
            step = np.max(np.abs(dq))
            if step > max_step_deg:
                dq *= max_step_deg / step

            q = q + dq

            q = self._clamp_joint_limits(q)

        return None

    # Keep q1 and q2 within joint limits (wrap first so e.g. 300 deg is treated as -60 deg)
    def _clamp_joint_limits(self, q):
        q[0] = np.clip((q[0] + 180.0) % 360.0 - 180.0, self.Q1_MIN_DEG, self.Q1_MAX_DEG)
        q[1] = np.clip((q[1] + 180.0) % 360.0 - 180.0, self.Q2_MIN_DEG, self.Q2_MAX_DEG)
        return q

    # Solve for end effector position (not including servo angle)
    def forward_kinematics(self, msg: Vector3):
        q1, q2, q3 = msg.x, msg.y, msg.z
        return self.get_position(q1, q2, q3)


def finite_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError('must be a finite number')
    return value


def main():

    rclpy.init()
    node = ArmKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()



