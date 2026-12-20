"""Start Gazebo, ROS bridge, TF and drive control in one isolated container."""
import argparse
import os
import signal
import subprocess as sp
from pathlib import Path
from time import sleep

from world import warehouse

TOPICS = [
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    '/drive@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
]


def launch(args):
    with open('/tmp/courier.urdf', 'w') as output:
        sp.run(['xacro', 'courier.xacro'], stdout=output, check=True)
    with open('/tmp/courier.sdf', 'w') as output:
        sp.run(['gz', 'sdf', '-p', '/tmp/courier.urdf'], stdout=output, check=True)
    warehouse('/tmp/courier.sdf', args.view)
    topics = TOPICS.copy()
    if args.view:
        topics.append('/view@sensor_msgs/msg/Image[gz.msgs.Image')
    processes = []

    def start(*cmd):
        child = sp.Popen(cmd, start_new_session=True)
        processes.append(child)
        return child

    try:
        start('gz', 'sim', '-s', '-r', '--headless-rendering', '/tmp/depot.sdf')
        start('ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *topics)
        start('ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
              '--ros-args', '-p', 'use_sim_time:=true', '-p',
              'robot_description:=' + Path('/tmp/courier.urdf').read_text())
        start('drive_guard')
        if args.view:
            start('python3', '-u', 'camera.py', args.view)
        test = start('python3', '-u', 'smoke.py') if args.smoke else None
        while True:
            for child in processes:
                if child.poll() is not None:
                    if child is test:
                        return child.returncode
                    raise RuntimeError(f'{child.args[0]} exited ({child.returncode})')
            sleep(.15)
    finally:
        for child in processes:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
        for child in processes:
            try:
                child.wait(timeout=2)
            except sp.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--smoke', action='store_true')
    parser.add_argument('--view', choices=['aisle', 'overview'])
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        raise SystemExit(launch(parser.parse_args()))
    except KeyboardInterrupt:
        pass
