import os

# Fix a crash with OpenCV windows (same as cd_node)
os.environ["GDK_BACKEND"] = "x11"
os.environ["QT_QPA_PLATFORM"] = "xcb"

import shlex
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32
from geometry_msgs.msg import Point, Vector3


# Converters for primitive ROS field types
_CASTERS = {
    'double': float, 'float': float,
    'int8': int, 'int16': int, 'int32': int, 'int64': int,
    'uint8': int, 'uint16': int, 'uint32': int, 'uint64': int,
    'boolean': lambda s: s.lower() in ('1', 'true', 't', 'yes', 'y'),
    'string': str,
}


class CommandInputNode(Node):

    def __init__(self):
        super().__init__('command_input_node')

        # Map of topic name -> publisher. Add new topics here.
        topics = {
            'arm_kinematics/go_to_position': Point,
            'arm_kinematics/set_joint_angles': Vector3,
            #'arm_kinematics/set_servo_angle': Float32,
            'arm_kinematics/turn_on_motor': Int32,
            'arm_kinematics/turn_off_motor': Int32,
            'card_detection/set_manual_threshold': Int32
        }
        self.publishers_ = {
            topic: self.create_publisher(msg_type, topic, 10)
            for topic, msg_type in topics.items()
        }

        self.get_logger().info('Type "<topic> <values...>" and press Enter. Type "help" for topics.')

    def _resolve_topic(self, name):
        """Accept the full topic name or just its last segment (e.g. 'go_to_position')."""
        name = name.lstrip('/')
        if name in self.publishers_:
            return name
        matches = [t for t in self.publishers_ if t.split('/')[-1] == name]
        return matches[0] if len(matches) == 1 else None

    def _build_msg(self, msg_type, args):
        """Fill the message's fields in declaration order from the given string args."""
        msg = msg_type()
        fields = msg.get_fields_and_field_types()
        if len(args) != len(fields):
            raise ValueError(f'expected {len(fields)} values ({", ".join(fields)}), got {len(args)}')
        for (field, field_type), raw in zip(fields.items(), args):
            caster = _CASTERS.get(field_type)
            if caster is None:
                raise ValueError(f'unsupported field type "{field_type}" for field "{field}"')
            try:
                setattr(msg, field, caster(raw))
            except ValueError:
                raise ValueError(f'could not convert "{raw}" to {field_type} for field "{field}"')
        return msg

    def _print_help(self):
        print('Available topics:')
        for topic, pub in self.publishers_.items():
            fields = ' '.join(f'<{f}>' for f in pub.msg_type.get_fields_and_field_types())
            print(f'  {topic} {fields}')

  
    def read_terminal(self):
        while rclpy.ok():
            try:
                user_input = input('> ').strip()
            except EOFError:
                break
            if not user_input:
                continue

            try:
                name, *args = shlex.split(user_input)
            except ValueError as e:
                print(f'Parse error: {e}')
                continue

            if name.lower() in ('help', '?'):
                self._print_help()
                continue

            topic = self._resolve_topic(name)
            if topic is None:
                print(f'Unknown topic "{name}". Type "help" for a list.')
                continue

            publisher = self.publishers_[topic]
            try:
                msg = self._build_msg(publisher.msg_type, args)
            except ValueError as e:
                print(f'Error: {e}')
                continue

            publisher.publish(msg)
            self.get_logger().info(f'Published to {topic}: {msg}')


def main(args=None):
    rclpy.init(args=args)
    node = CommandInputNode()

    # Run input() in a separate thread so rclpy.spin() isn't blocked
    input_thread = threading.Thread(target=node.read_terminal, daemon=True)
    input_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
