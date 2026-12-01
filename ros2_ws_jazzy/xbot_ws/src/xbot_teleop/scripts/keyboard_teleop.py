#!/usr/bin/env python3
"""Drive XBot from keyboard input in a Linux terminal."""

import math
import os
import select
import signal
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


DIRECTIONS = {
    b'w': (1, 0),
    b's': (-1, 0),
    b'a': (0, 1),
    b'd': (0, -1),
}


class KeyboardTeleop(Node):
    """Send differential-drive velocity commands while keys are held."""

    def __init__(self):
        """Initialize the velocity publisher and read startup parameters."""
        super().__init__('keyboard_teleop')
        self._linear_speed = self.declare_parameter(
            'linear_speed', 0.2, ParameterDescriptor(read_only=True)).value
        self._angular_speed = self.declare_parameter(
            'angular_speed', 0.8, ParameterDescriptor(read_only=True)).value
        self._key_timeout = self.declare_parameter(
            'key_timeout', 0.6, ParameterDescriptor(read_only=True)).value
        if not (0.0 <= self._linear_speed < math.inf
                and 0.0 <= self._angular_speed < math.inf
                and 0.0 < self._key_timeout < math.inf):
            raise ValueError('Speeds must be finite and non-negative, and key_timeout positive.')

        self._publisher = self.create_publisher(Twist, 'cmd_vel', 1)

    def run(self, terminal_fd):
        """Read keys and repeat the active command until its timeout."""
        direction = None
        stop_at = 0.0

        while rclpy.ok():
            ready, _, _ = select.select([terminal_fd], [], [], 0.05)
            if ready:
                key = os.read(terminal_fd, 1)
                if key in (b'', b'q'):
                    break
                if key in (b' ', b'x'):
                    direction = None
                    self._publisher.publish(Twist())
                elif key in DIRECTIONS:
                    direction = DIRECTIONS[key]
                    stop_at = time.monotonic() + self._key_timeout

            if direction is not None:
                command = Twist()
                if time.monotonic() >= stop_at:
                    direction = None
                else:
                    command.linear.x = direction[0] * self._linear_speed
                    command.angular.z = direction[1] * self._angular_speed
                self._publisher.publish(command)

            rclpy.spin_once(self, timeout_sec=0)

    def stop(self):
        """Publish zero velocity before disconnecting from ROS."""
        self._publisher.publish(Twist())
        self._publisher.wait_for_all_acked(Duration(seconds=0.2))


def main():
    """Run the teleop node and restore terminal settings on exit."""
    if not sys.stdin.isatty():
        print('Run keyboard_teleop from an interactive terminal.', file=sys.stderr)
        return 1

    terminal_fd = sys.stdin.fileno()
    settings = termios.tcgetattr(terminal_fd)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = None
    try:
        node = KeyboardTeleop()
        print('w/s forward/reverse | a/d turn left/right | Space/x stop | q or Ctrl+C quit')
        tty.setcbreak(terminal_fd)
        node.run(terminal_fd)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node is not None and rclpy.ok():
                node.stop()
        finally:
            termios.tcsetattr(terminal_fd, termios.TCSADRAIN, settings)
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
