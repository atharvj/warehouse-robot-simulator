"""Isolated ROS guard test with a controllable /clock. No Gazebo required."""
import time

import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan


def check():
    rclpy.init()
    node = rclpy.create_node('freshness_probe')
    clock = node.create_publisher(Clock, '/clock', 1)
    laser = node.create_publisher(LaserScan, '/scan', 1)
    velocity = node.create_publisher(Twist, '/cmd_vel', 1)
    output = []
    node.create_subscription(Twist, '/drive', lambda m: output.append(m.linear.x), 1)
    tick = 100
    scan = LaserScan()
    scan.header.frame_id = 'laser'
    scan.angle_min, scan.angle_max, scan.angle_increment = -3.141593, 3.141593, .01745329
    scan.range_min, scan.range_max = .08, 16.
    scan.ranges = [3.] * 361
    cmd = Twist()
    cmd.linear.x = .3

    def phase(label, steps, expected, lag=0, paused=False, send=True):
        nonlocal tick
        output.clear()
        for _ in range(steps):
            if not paused:
                tick += 1
                clock.publish(Clock(clock=rclpy.time.Time(nanoseconds=tick*50000000).to_msg()))
                scan.header.stamp = rclpy.time.Time(nanoseconds=(tick-lag)*50000000).to_msg()
                laser.publish(scan)
            if send:
                velocity.publish(cmd)
            end = time.monotonic()+.05
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.005)
        print(label, output[-3:])
        if len(output) < 3 or any(x != expected for x in output[-3:]):
            raise RuntimeError(f'guard failed {label}')

    phase('healthy', 30, .3)
    phase('continuous stale', 14, 0., lag=40)
    phase('restored without new command', 5, 0., send=False)
    phase('new command', 10, .3)
    phase('expired command with live scans', 14, 0., send=False)
    phase('moving before future stamp', 10, .3)
    phase('future stamp', 10, 0., lag=-10)
    phase('moving before pause', 10, .3)
    phase('pause', 35, 0., paused=True)
    phase('resume without command', 5, 0., send=False)
    phase('moving', 10, .3)
    tick = 2
    phase('clock reset without command', 5, 0., send=False)
    phase('fresh after reset', 10, .3)
    print('PASS freshness and command expiry')
    rclpy.shutdown()


if __name__ == '__main__':
    check()
