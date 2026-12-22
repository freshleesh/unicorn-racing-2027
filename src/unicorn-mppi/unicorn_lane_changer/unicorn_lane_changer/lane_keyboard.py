"""Keyboard stand-in for the obstacle decision: 1..9 lane, r back to the global raceline, q quit.

    ros2 run unicorn_lane_changer lane_keyboard

Needs a terminal of its own; ros2 launch gives its nodes no keyboard.
"""
import json
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8, String


def request_of(key):
    """Line number of a key, or None."""
    if key in ('r', 'R'):
        return 0
    return int(key) if key in tuple('123456789') else None


class Keyboard(Node):
    def __init__(self):
        super().__init__('lane_keyboard')
        self.publisher = self.create_publisher(Int8, '/lane_changer/request', 10)
        self.state = None
        self.create_subscription(String, '/lane_changer/status', self.on_state, 10)

    def on_state(self, m):
        self.state = json.loads(m.data)

    def status(self):
        m = self.state
        if m is None:
            return 'waiting for /lane_changer/status'
        if not m['position_valid']:
            return f'{m["state"]}  (no fresh odometry, requests are ignored)'
        target = f'lane {m["target_line"]}' if m['target_line'] else 'raceline'
        return f'{m["state"]:<10} car in lane {m["current_lane"]}  target {target}  error {m["error"]:+.2f} m'


def main():
    if not sys.stdin.isatty():
        sys.exit('lane_keyboard needs a terminal: ros2 run unicorn_lane_changer lane_keyboard')
    rclpy.init()
    node = Keyboard()
    settings = termios.tcgetattr(sys.stdin)
    print('1..5: lane (1 = leftmost)   r: back to the global raceline   q: quit')
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0.0)[0]:
                key = sys.stdin.read(1)
                if key in ('q', 'Q', ''):
                    break
                line = request_of(key)
                if line is not None:
                    node.publisher.publish(Int8(data=line))
            print(f'\r\x1b[K{node.status()}', end='', flush=True)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
