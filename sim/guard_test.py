"""Turn around at pickup, then keep requesting reverse toward the real crate."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('guard_test')
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    data = {}
    for name, kind in [('scan', LaserScan), ('odom', Odometry), ('truth', Odometry), ('drive', Twist)]:
        node.create_subscription(kind, '/' + name, lambda msg, k=name: data.update({k: msg}), 5)

    def now():
        stamp = data['odom'].header.stamp
        return stamp.sec + stamp.nanosec*1e-9

    def turn_error():
        q = data['odom'].pose.pose.orientation
        return math.remainder(math.pi - 2*math.atan2(q.z, q.w), 2*math.pi)

    def command(until, speed=0., turn=False):
        end = time.monotonic() + 60
        next_send = 0
        while not until():
            if time.monotonic() > end:
                raise TimeoutError('guard test timed out')
            if time.monotonic() >= next_send:
                msg = Twist()
                msg.linear.x = speed
                if turn:
                    msg.angular.z = max(-.9, min(.9, turn_error()*2))
                pub.publish(msg)
                next_send = time.monotonic() + .04
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        command(lambda: len(data) == 4)
        command(lambda: abs(turn_error()) < .01, turn=True)
        start = now()
        command(lambda: now() - start >= .5)
        command(lambda: now() - start >= 12, -.32)
        stopped = data['truth'].pose.pose.position.x
        command(lambda: now() - start >= 13, -.32)
        pose = data['truth'].pose.pose
        yaw = 2*math.atan2(pose.orientation.z, pose.orientation.w)
        gap = -.4 - pose.position.x - .37*abs(math.cos(yaw)) - .245*abs(math.sin(yaw))
        drift = abs(pose.position.x-stopped)
        print(f'Yaw {yaw:.4f} rad, reverse travel {pose.position.x+4:.4f} m, '
              f'bumper gap {gap:.4f} m, hold drift {drift:.6f} m')
        if (abs(abs(yaw)-math.pi) > .08 or abs(pose.position.y) > .2
                or not .10 < gap < .26 or drift > .005 or data['drive'].linear.x != 0):
            raise RuntimeError('turn or reverse interlock failed')
        print('PASS reverse interlock')

        # A second live source makes the command channel ambiguous. Forward
        # motion would otherwise be clear after reversing up to the crate.
        competing = node.create_publisher(Twist, '/cmd_vel', 1)
        command(lambda: now() - start >= 13.5)
        before = data['truth'].pose.pose.position.x
        command(lambda: now() - start >= 14.5, .2)
        if abs(data['truth'].pose.pose.position.x-before) > .005 or data['drive'].linear.x:
            raise RuntimeError('competing publishers did not inhibit motion')
        node.destroy_publisher(competing)
        command(lambda: now() - start >= 15.5, .2)
        if before - data['truth'].pose.pose.position.x < .1:
            raise RuntimeError('motion did not resume after conflict cleared')
        print('PASS publisher interlock')
    finally:
        pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
