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
from std_msgs.msg import Float32
from gpiozero import AngularServo

class ArmKinematics(Node):

    L1 = 19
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

        self.controllers = []
        self.transport = None
        self._target_deg = None      # commanded joint angles, None = motors stopped
        self._current_deg = None     # last measured joint angles
        self._running = True
        self.get_logger().info("Starting arm_kinematics with no target position")

        # Initialize end effector servo motor
        #self.servo = AngularServo(12, min_angle=-90, max_angle=90)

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
        current_pos = self.get_position(float(self._current_deg[0]), float(self._current_deg[1]), float(self._current_deg[2]))
        self.joint_angles_publisher.publish(Vector3(x=float(self._current_deg[0]), y=float(self._current_deg[1]), z=float(self._current_deg[2])))
        self.world_coords_publisher.publish(Vector3(x=float(current_pos[0]), y=float(current_pos[1]), z=float(current_pos[2])))

    def _joint_deg_to_motor_rev(self, i: int, deg: float) -> float:
        return (deg - self.JOINT_OFFSETS_DEG[i]) / 360.0 * self.GEAR_RATIOS[i] * self.MULTI[i]

    def _joint_deg_to_motor_rev_delta(self, i: int, deg: float) -> float:
        """Convert a joint rate (deg/s or deg/s^2) to motor rev units (no offset)."""
        return abs(deg) / 360.0 * self.GEAR_RATIOS[i]

    def _motor_rev_to_joint_deg(self, i: int, rev: float) -> float:
        return rev / self.GEAR_RATIOS[i] * 360.0 + self.JOINT_OFFSETS_DEG[i]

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

        # Clear any faults from a previous run
        await self.transport.cycle([c.make_stop() for c in self.controllers])

        while self._running:

            target = self._target_deg
            if target is not None and (self._current_deg is None):
                self.set_servo_angle(target[1] + target[2])

            if target is None:
                commands = [c.make_query() for c in self.controllers]
            else:
                commands = [
                    c.make_position(
                        position=self._joint_deg_to_motor_rev(i, target[i]),
                        velocity=0.0,
                        velocity_limit=self._joint_deg_to_motor_rev_delta(
                            i, self.JOINT_VELOCITY_LIMIT_DEG_S),
                        accel_limit=self._joint_deg_to_motor_rev_delta(
                            i, self.JOINT_ACCEL_LIMIT_DEG_S2),
                        maximum_torque=self.MAXIMUM_TORQUE[i],
                        query=True,
                    )
                    for i, c in enumerate(self.controllers)
                    if target[i] is not None    # None = leave this joint alone
                ]

            try:
                results = await self.transport.cycle(commands)
                self._update_current_angles(results)
                if self._current_deg is not None:
                    q = self._current_deg
                    self.get_logger().info(
                        f'Joint angles: ({q[0]:.1f}, {q[1]:.1f}, {q[2]:.1f}) deg',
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
        if all(v is not None for v in current):
            self._current_deg = np.array(current)

    def set_joint_targets(self, q_deg):
        """Command the arm to the given joint angles (degrees)."""
        self._target_deg = np.array(q_deg, dtype=float)

    def set_servo_angle(self, servo_deg):
        #self.servo.angle = servo_deg
        pass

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
            self.get_logger().warn(
                f'No IK solution for ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f})')
            return

        self.get_logger().info(
            f'Moving to ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f}) '
            f'with joint angles ({q[0]:.1f}, {q[1]:.1f}, {q[2]:.1f}) deg')
        self.set_joint_targets(q)

    # Callback function for setting the joint angles
    def on_set_joint_angles(self, msg: Vector3):
        p = self.forward_kinematics(msg)
        self.get_logger().info(
            f'Setting joint angles ({msg.x:.1f}, {msg.y:.1f}, {msg.z:.1f}) deg, '
            f'end effector at ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})')
        self.set_joint_targets((msg.x, msg.y, msg.z))

    # Callback function for setting the servo angle
    def on_set_servo_angles(self, msg: Float32):
        self.set_servo_angle(msg.data)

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
            q = np.array((math.degrees(math.atan2(y, x)), 30.0, 30.0))
        else:
            q = np.array(initial_guess, dtype=float)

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

        return None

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

