"""Configure ROS SLAM Toolbox and explore a fixed loop with its TF estimate."""
import math
from pathlib import Path
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# The first scan defines (0,0) in the SLAM frame. The surveyed pickup pad
# is at (-4,0) with parallel axes. Apply that fixed translation on export.
PICKUP_X = -4.


def start_slam(start):
    defaults = Path('/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml')
    params = yaml.safe_load(defaults.read_text())
    params['slam_toolbox']['ros__parameters'].update(
        base_frame='base_link', scan_topic='/checked_scan', map_update_interval=0.5, max_laser_range=16.,
        minimum_time_interval=0.1, minimum_travel_distance=0.12,
        minimum_travel_heading=0.12, min_pass_through=1,
        use_map_saver=False, enable_interactive_mode=False)
    Path('/tmp/slam.yaml').write_text(yaml.safe_dump(params))
    start('ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
          'use_sim_time:=true', 'slam_params_file:=/tmp/slam.yaml')


def save(grid):
    info = grid.info
    origin = info.origin.position
    pixels = bytes(205 if v < 0 else 254 if v == 0 else 0 for v in grid.data)
    image = Image.frombytes('L', (info.width, info.height), pixels)
    image.transpose(Image.Transpose.FLIP_TOP_BOTTOM).save('/captures/warehouse.pgm')
    meta = dict(image='warehouse.pgm', resolution=round(info.resolution, 6),
                origin=[origin.x+PICKUP_X, origin.y, 0.], negate=0,
                occupied_thresh=.65, free_thresh=.196, mode='trinary')
    Path('/captures/warehouse.yaml').write_text(yaml.safe_dump(meta))
    print('SAVED', info.width, info.height, meta)


def explore():
    rclpy.init()
    node = rclpy.create_node('survey', parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf = Buffer()
    listener = TransformListener(tf, node)
    drive = node.create_publisher(Twist, '/cmd_vel', 1)
    latest = None

    def receive(grid):
        nonlocal latest
        latest = grid

    node.create_subscription(OccupancyGrid, '/map', receive, 1)
    try:
        for x, y in [(-5.7, 0), (-5.7, 3.5), (5.7, 3.5), (5.7, 0),
                     (5.7, -3.5), (-5.7, -3.5), (-5.7, 0), (-4., 0)]:
            print('Survey target', x, y)
            end = time.monotonic() + 120
            tick = 0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
                if time.monotonic() < tick or latest is None or not tf.can_transform('map','base_link',Time()):
                    continue
                tick = time.monotonic() + .05
                pose = tf.lookup_transform('map','base_link',Time()).transform
                dx, dy = x-PICKUP_X-pose.translation.x, y-pose.translation.y
                distance = math.hypot(dx, dy)
                if distance < .12:
                    drive.publish(Twist())
                    break
                yaw = 2*math.atan2(pose.rotation.z, pose.rotation.w)
                angle = math.remainder(math.atan2(dy,dx)-yaw, math.tau)
                cmd = Twist()
                cmd.angular.z = max(-.85, min(.85, 1.8*angle))
                if abs(angle) < .28:
                    cmd.linear.x = min(.55, distance)
                drive.publish(cmd)
            else:
                raise TimeoutError(f'Could not reach survey target {x,y}')
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        save(latest)
    finally:
        drive.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    explore()
