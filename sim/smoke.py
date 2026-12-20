"""Drive once, brake, then exercise command timeout. All distances in metres."""
from collections import Counter
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check(node, publisher):
    data, counts = {}, Counter()
    tf = Buffer()
    listener = TransformListener(tf, node)

    def record(topic, msg):
        data[topic] = msg
        counts[topic] += 1

    topics = {'truth': Odometry, 'odom': Odometry, 'joint_states': JointState,
              'scan': LaserScan, 'imu': Imu}
    for topic, kind in topics.items():
        node.create_subscription(kind, '/' + topic, lambda m, t=topic: record(t, m), 5)

    def wait_for(label, predicate, speed=None):
        deadline = time.monotonic() + 90
        next_command = 0
        while not predicate():
            now = time.monotonic()
            require(now < deadline, f'timeout during {label}, messages {counts}')
            if speed is not None and now >= next_command:
                cmd = Twist()
                cmd.linear.x = speed
                publisher.publish(cmd)
                next_command = now + .05
            rclpy.spin_once(node, timeout_sec=.02)

    def stamp(key='truth'):
        t = data[key].header.stamp
        return t.sec + t.nanosec * 1e-9

    def phase(label, seconds, speed):
        end = stamp() + seconds
        wait_for(label, lambda: stamp() >= end, speed)

    def x(key='truth'):
        return data[key].pose.pose.position.x

    def wheels():
        state = data['joint_states']
        return [state.position[state.name.index(side+'_axle')] for side in ('left', 'right')]

    def forward():
        scan = data['scan']
        return scan.ranges[round(-scan.angle_min / scan.angle_increment)]

    wait_for('bringup', lambda: all(counts[t] >= 3 for t in topics)
             and publisher.get_subscription_count() > 0
             and all(tf.can_transform('odom', frame, Time())
                     for frame in ('laser', 'left_wheel', 'right_wheel')))
    phase('settle', .5, 0.0)
    start = data['truth'].pose.pose.position
    first, odom, joints = forward(), x('odom'), wheels()
    gravity = data['imu'].linear_acceleration.z
    print('Spawn', start, 'forward', first, 'gravity', gravity)
    require(abs(start.x+4) < .02 and abs(start.y) < .02 and abs(start.z-.1) < .01, 'spawn')
    require(data['scan'].header.frame_id == 'laser' and abs(first-3.5) < .05, 'crate range')
    require(data['imu'].header.frame_id == 'base_link' and abs(gravity-9.81) < .4, 'IMU')
    phase('forward', 2.0, .4)
    phase('brake', .5, 0.0)
    stopped = x()
    phase('hold', 1.0, 0.0)
    distance = x() - start.x
    delta = x('odom') - odom
    encoders = [a-b for a, b in zip(wheels(), joints)]
    drift = abs(x()-stopped)
    laser = tf.lookup_transform('odom', 'laser', Time()).transform
    q = laser.rotation
    results = dict(spawn_x=start.x, gravity_z=gravity, range_start=first, range_end=forward(),
                   world_m=distance, odom_m=delta, wheels_rad=encoders,
                   laser_tf_x=laser.translation.x, drift_m=drift)
    print(json.dumps(results))
    require(.69 < distance < .91 and abs(data['truth'].pose.pose.position.y) < .03, 'motion')
    require(abs(delta-distance) < .04, 'odometry')
    require(all(abs(.1*angle-delta) < .02 for angle in encoders), 'wheel encoders')
    require(abs(first-forward()-distance) < .05, 'LiDAR displacement')
    require(abs(laser.translation.x-x('odom')-.1) < .01 and
            abs(laser.translation.z-.38) < .001 and
            abs(math.hypot(q.x, q.y, q.z, q.w)-1) < .001, 'TF')
    require(drift < .005 and abs(data['odom'].twist.twist.linear.x) < .01, 'stop')
    phase('restart', .6, .25)
    require(x()-stopped > .08, 'restart')
    phase('drop commands', 1.0, None)
    rest = x()
    phase('watchdog hold', .6, None)
    require(abs(x()-rest) < .005 and abs(data['odom'].twist.twist.linear.x) < .01, 'watchdog')
    require(all(abs(stamp(k)-stamp()) < .35 for k in topics), 'stale sensor')
    print('PASS', json.dumps(dict(messages=counts, watchdog_drift_m=abs(x()-rest))))


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('warehouse_smoke')
    publisher = node.create_publisher(Twist, '/cmd_vel', 1)
    try:
        check(node, publisher)
    finally:
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
