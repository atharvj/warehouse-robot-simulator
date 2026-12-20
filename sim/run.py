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
    warehouse('/tmp/courier.sdf', args.view, args.blocked, reference=not args.mapping)
    topics = TOPICS.copy()
    if args.mapping:
        topics = [t for t in topics if not t.startswith('/truth@')]
    if args.view:
        topics.append('/view@sensor_msgs/msg/Image[gz.msgs.Image')
    processes = []

    def start(*cmd):
        child = sp.Popen(cmd, start_new_session=True)
        processes.append(child)
        return child

    try:
        start('gz', 'sim', '-s', '-r', '--headless-rendering', '/tmp/depot.sdf')
        remap = ['--ros-args', '-r', '/scan:=/raw_scan'] if args.fault else []
        start('ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *topics, *remap)
        if args.fault:
            start('python3', '-u', 'faults.py', args.fault)
        start('ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
              '--ros-args', '-p', 'use_sim_time:=true', '-p',
              'robot_description:=' + Path('/tmp/courier.urdf').read_text())
        if args.nav or args.tasks or args.goal:
            from navigation import start_navigation
            start('drive_guard', '--ros-args', '-p', 'use_sim_time:=true', '-r', '/cmd_vel:=/nav_cmd')
            start_navigation(start, args.map)
        else:
            start('drive_guard', '--ros-args', '-p', 'use_sim_time:=true')
        if args.view:
            start('python3', '-u', 'camera.py', args.view, *(['--record'] if args.record else []))
        test = start('python3', '-u', 'smoke.py') if args.smoke else None
        if args.mapping:
            from mapping import start_slam
            start_slam(start)
            test = start('python3', '-u', 'mapping.py')
        if args.guard_test:
            test = start('python3', '-u', 'guard_test.py')
        if args.tasks or args.goal:
            cmd = ['python3', '-u', 'delivery.py', *(args.tasks or ['custom']),
                   '--timeout', str(args.timeout)]
            if args.goal:
                cmd.extend(['--goal', *map(str, args.goal)])
            if args.fault:
                cmd.extend(['--fault', args.fault])
            if args.evaluate:
                cmd.append('--evaluate')
            if args.blocked:
                cmd.append('--blocked')
            test = start(*cmd)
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--smoke', action='store_true')
    mode.add_argument('--guard-test', action='store_true')
    mode.add_argument('--mapping', action='store_true')
    parser.add_argument('--map')
    mode.add_argument('--nav', action='store_true')
    mode.add_argument('--tasks', nargs='+', choices=['deliver', 'pickup', 'intermediate',
                                                   'cancel', 'unreachable'])
    mode.add_argument('--goal', type=float, nargs=2)
    parser.add_argument('--evaluate', action='store_true')
    parser.add_argument('--timeout', type=float, default=100.)
    parser.add_argument('--fault', choices=['control', 'loss', 'permanent', 'stale', 'invalid'])
    parser.add_argument('--blocked', action='store_true')
    parser.add_argument('--view', choices=['aisle', 'overview', 'route', 'survey'])
    parser.add_argument('--record', action='store_true')
    args = parser.parse_args()
    if args.fault:
        if args.tasks != ['deliver']:
            parser.error('--fault requires --tasks deliver')
        args.evaluate = True
        if args.fault == 'permanent':
            args.timeout = min(args.timeout, 9.)
    if args.mapping and (args.map or not Path('/captures').is_dir()):
        parser.error('--mapping needs an output directory mounted at /captures and no input map')
    if args.record and (not args.view or not Path('/captures').is_dir()):
        parser.error('--record needs --view and a /captures mount')
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        raise SystemExit(launch(args))
    except KeyboardInterrupt:
        pass
