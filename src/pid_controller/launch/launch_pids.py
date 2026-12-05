"""
Launch file to start multiple PID controller nodes with different parameters.
Use the command `ros2 launch pid_controller launch_pids.py` to start the nodes.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pids = [
        {'name': 'pidX', 'kp': 2.0, 'ki': 0.5, 'kd': 0.1},
        {'name': 'pidY', 'kp': 1.5, 'ki': 0.2, 'kd': 0.0},
        {'name': 'pidZ', 'kp': 3.0, 'ki': 1.0, 'kd': 0.2},
    ]
    nodes = []
    for pid in pids:
        nodes.append(Node(
            package='pid_controller',
            executable='pid_node',
            namespace=pid['name'],
            name='pid',
            parameters=[{
                'kp': pid['kp'], 'ki': pid['ki'], 'kd': pid['kd'],
                'control_rate_hz': 50.0,
            }],
            remappings=[
                ('setpoint', 'setpoint'),
                ('measurement', 'measurement'),
                ('control_output', 'cmd'),
            ],
            output='screen',
        ))
    return LaunchDescription(nodes)
