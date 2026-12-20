"""One inline LiDAR impairment per run. No access to world pose."""
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def run(mode):
    rclpy.init()
    node = rclpy.create_node('lidar_fault', parameter_overrides=[Parameter('use_sim_time', value=True)])
    output = node.create_publisher(LaserScan, '/scan', 1)
    events = node.create_publisher(String, '/fault_event', 10)
    moving = onset = None
    restored = False
    frame = 0

    def started(msg):
        nonlocal moving
        if moving is None and msg.linear.x > .15:
            moving = node.get_clock().now().nanoseconds * 1e-9

    def event(name, t):
        print('LiDAR', name, mode, t)
        events.publish(String(data=f'{name} {mode} {t}'))

    def inject(msg):
        nonlocal onset, restored, frame
        t = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if moving is not None and onset is None and t >= moving + 2:
            onset = t
            event('start', t)
        if onset is not None and not restored:
            if mode != 'permanent' and t >= onset + 3:
                restored = True
                event('end', t)
            elif mode in ('loss', 'permanent'):
                return
            elif mode == 'stale':
                msg.header.stamp.sec -= 2
            elif mode == 'invalid':
                frame += 1
                if frame % 2:
                    msg.ranges[180] = float('nan')
                else:
                    msg.ranges = msg.ranges[:120]
        output.publish(msg)

    node.create_subscription(Twist, '/drive', started, 1)
    node.create_subscription(LaserScan, '/raw_scan', inject, 1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    run(sys.argv[1])
