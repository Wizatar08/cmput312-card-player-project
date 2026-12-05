#!/usr/bin/env python3
"""
A simple PID controller implemented as a ROS2 node.
To run the node with a new name, use the command:

ros2 run pid_controller pid_node --ros-args \
    -r __ns:=/<name> -p kp:=2.0 -p ki:=0.5 -p kd:=0.1 \
    -r setpoint:=/<name>/setpoint \
    -r measurement:=/<name>/measurement \
    -r control_output:=/<name>/cmd

or use the launch file
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import time


class PIDController(Node):
    def __init__(self):
        super().__init__('pid_controller')

        # --- Parameters --- #
        # We use parameters to allow tuning of the PID at runtime
        # Use the command `ros2 param set /pid_controller <param_name> <value>`
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.0)
        self.declare_parameter('output_min', -1.0)
        self.declare_parameter('output_max', 1.0)
        self.declare_parameter('integral_min', -1.0)
        self.declare_parameter('integral_max', 1.0)
        self.declare_parameter('control_rate_hz', 50.0)

        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value
        self.output_min = self.get_parameter('output_min').value
        self.output_max = self.get_parameter('output_max').value
        self.integral_min = self.get_parameter('integral_min').value
        self.integral_max = self.get_parameter('integral_max').value
        rate_hz = self.get_parameter('control_rate_hz').value

        # --- State --- #
        # This is the desired value (i.e. x = 0 to center the camera)
        self.setpoint = 0.0
        # This is the measured error from the setpoint
        self.measurement = 0.0
        # Current running track of the error over time (for integral term)
        self.integral = 0.0
        # Previous error (for derivative term)
        self.prev_error = 0.0
        # Previous time (for dt calculation)
        self.prev_time = time.monotonic()
        self.has_measurement = False

        # --- ROS Interfaces --- #
        self.create_subscription(
            Float64, 'setpoint', self.on_setpoint, 10
        )
        self.create_subscription(
            Float64, 'measurement', self.on_measurement, 10
        )
        self.pub = self.create_publisher(Float64, 'control_output', 10)

        # --- Timer --- #
        self.dt_expected = 1.0 / rate_hz
        self.timer = self.create_timer(self.dt_expected, self.control_loop)

        # Watch for runtime parameter changes
        self.add_on_set_parameters_callback(self.on_param)

        self.get_logger().info(
            f'PID ready: kp={self.kp}, ki={self.ki}, kd={self.kd}, '
            f'rate={rate_hz} Hz, output=[{self.output_min}, {self.output_max}]'
        )

    # --- Callbacks --- #
    def on_setpoint(self, msg: Float64):
        self.setpoint = msg.data

    def on_measurement(self, msg: Float64):
        self.measurement = msg.data
        self.has_measurement = True

    def on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'kp':
                self.kp = p.value
            elif p.name == 'ki':
                self.ki = p.value
            elif p.name == 'kd':
                self.kd = p.value
            elif p.name == 'output_min':
                self.output_min = p.value
            elif p.name == 'output_max':
                self.output_max = p.value
            elif p.name == 'integral_min':
                self.integral_min = p.value
            elif p.name == 'integral_max':
                self.integral_max = p.value
        return SetParametersResult(successful=True)

    # --- PID Logic --- #
    def control_loop(self):
        if not self.has_measurement:
            return  # wait until first measurement arrives

        now = time.monotonic()
        dt = now - self.prev_time
        if dt <= 0.0:
            return
        self.prev_time = now

        error = self.setpoint - self.measurement

        # Integral with anti-windup (clamping)
        self.integral += error * dt
        if self.integral > self.integral_max:
            self.integral = self.integral_max
        elif self.integral < self.integral_min:
            self.integral = self.integral_min

        # Derivative (on error)
        derivative = (error - self.prev_error) / dt
        self.prev_error = error

        # PID output
        pid_out = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

        # Saturate output
        if pid_out > self.output_max:
            pid_out = self.output_max
        elif pid_out < self.output_min:
            pid_out = self.output_min

        out = Float64()
        out.data = pid_out
        self.pub.publish(out)

        self.get_logger().debug(
            f'sp={self.setpoint:.3f} meas={self.measurement:.3f} '
            f'err={error:.3f} P={self.kp*error:.3f} I={self.ki*self.integral:.3f}'
            f'D={self.kd*derivative:.3f} u={pid_out:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PIDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
