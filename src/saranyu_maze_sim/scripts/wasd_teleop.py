#!/usr/bin/env python3
"""
wasd_teleop: drone-style WASD keyboard control for Saranyu (publishes /cmd_vel).

  ros2 run saranyu_maze_sim wasd_teleop.py

Hold a key to move; release it and the drone stops (hovers). Speeds are fixed
steps with a hard cap, so holding a key can never make the speed run away.
Run it in its own terminal and keep that terminal focused.

Parameters (--ros-args -p name:=value):
  speed         0.5   starting horizontal speed [m/s]
  max_speed     1.0   cap for + key [m/s]
  climb_speed   0.4   R/F climb/descend speed [m/s]
  yaw_rate      0.8   Q/E turn rate [rad/s]
  hold_timeout  0.6   key counts as held this long after the last repeat [s]
  takeoff_alt   1.0   altitude sent by T [m]
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

HELP = r"""
 Saranyu WASD teleop  (hold to move, release to hover)
 -----------------------------------------------------
        W                 Q / E : turn left / right
      A S D               R / F : climb / descend   (or Up / Down arrows)
                          Space : stop & hover
  W/S forward/back        T / G : take off / land
  A/D slide left/right    + / - : speed up / down (0.1 m/s steps)
                          ] / [ : turn rate up / down
                          H     : show this help
 Ctrl-C to quit (sends a stop first)
"""

# key -> (axis, direction)
MOVE_KEYS = {
    'w': ('x', +1), 's': ('x', -1),
    'a': ('y', +1), 'd': ('y', -1),
    'q': ('yaw', +1), 'e': ('yaw', -1),
    'r': ('z', +1), 'f': ('z', -1),
}
ARROWS = {'[A': ('z', +1), '[B': ('z', -1)}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def read_key(fd):
    """Read one key press; returns a normalised string or ''."""
    ch = os.read(fd, 1).decode(errors='ignore')
    if ch != '\x1b':
        return ch
    seq = ''
    while select.select([fd], [], [], 0.005)[0] and len(seq) < 2:
        seq += os.read(fd, 1).decode(errors='ignore')
    return 'ESC' + seq


def main():
    if not sys.stdin.isatty():
        print('wasd_teleop needs an interactive terminal: run it with "ros2 run", '
              'not from a launch file.')
        return

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('saranyu_wasd_teleop')
    speed = float(node.declare_parameter('speed', 0.5).value)
    max_speed = float(node.declare_parameter('max_speed', 1.0).value)
    climb = float(node.declare_parameter('climb_speed', 0.4).value)
    yaw_rate = float(node.declare_parameter('yaw_rate', 0.8).value)
    hold_timeout = float(node.declare_parameter('hold_timeout', 0.6).value)
    takeoff_alt = float(node.declare_parameter('takeoff_alt', 1.0).value)

    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    alt_pub = node.create_publisher(Float64, '/saranyu/target_altitude', 10)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    active = {}            # axis -> (direction, time of last key event)
    period = 1.0 / 20.0    # publish at 20 Hz
    next_pub = time.monotonic()
    last_status = None
    note = ''

    try:
        tty.setcbreak(fd)
        print(HELP)
        while rclpy.ok():
            wait = max(0.0, next_pub - time.monotonic())
            if select.select([fd], [], [], wait)[0]:
                key = read_key(fd)
                now = time.monotonic()
                k = key.lower() if len(key) == 1 else key
                if k in MOVE_KEYS or key[3:] in ARROWS and key.startswith('ESC'):
                    axis, direction = MOVE_KEYS[k] if k in MOVE_KEYS else ARROWS[key[3:]]
                    active[axis] = (direction, now)
                elif k == ' ':
                    active.clear()
                    note = 'stop'
                elif k in ('+', '='):
                    speed = clamp(round(speed + 0.1, 2), 0.1, max_speed)
                    note = ''
                elif k in ('-', '_'):
                    speed = clamp(round(speed - 0.1, 2), 0.1, max_speed)
                    note = ''
                elif k == ']':
                    yaw_rate = clamp(round(yaw_rate + 0.1, 2), 0.2, 1.2)
                    note = ''
                elif k == '[':
                    yaw_rate = clamp(round(yaw_rate - 0.1, 2), 0.2, 1.2)
                    note = ''
                elif k == 't':
                    alt_pub.publish(Float64(data=takeoff_alt))
                    note = f'take-off to {takeoff_alt:.1f} m'
                elif k == 'g':
                    active.clear()
                    alt_pub.publish(Float64(data=0.0))
                    note = 'landing'
                elif k == 'h':
                    print('\n' + HELP)
                    last_status = None

            now = time.monotonic()
            if now < next_pub:
                continue
            next_pub = max(next_pub + period, now)

            for axis in [a for a, (_, t) in active.items() if now - t > hold_timeout]:
                del active[axis]
            d = {axis: direction for axis, (direction, _) in active.items()}

            cmd = Twist()
            cmd.linear.x = speed * d.get('x', 0)
            cmd.linear.y = speed * d.get('y', 0)
            cmd.linear.z = climb * d.get('z', 0)
            cmd.angular.z = yaw_rate * d.get('yaw', 0)
            pub.publish(cmd)

            status = (f'\r vx {cmd.linear.x:+.2f}  vy {cmd.linear.y:+.2f}  '
                      f'vz {cmd.linear.z:+.2f}  yaw {cmd.angular.z:+.2f}   |  '
                      f'speed {speed:.1f} m/s  turn {yaw_rate:.1f} rad/s  {note:<22}')
            if status != last_status:
                sys.stdout.write(status)
                sys.stdout.flush()
                last_status = status
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            pub.publish(Twist())
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\nStopped. Drone left hovering.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
