"""Launch only the lifecycle nodes needed for a known-map NavigateToPose task."""
from pathlib import Path

import yaml


def start_navigation(start, map_file=None):
    # Expand shared costmap settings before passing them to the ROS YAML parser.
    yaml.SafeDumper.ignore_aliases = lambda *_: True
    params = yaml.safe_load(Path('nav.yaml').read_text())
    if map_file:
        params['map_server']['ros__parameters']['yaml_filename'] = str(Path(map_file).resolve())
    params['/**'] = {'ros__parameters': {'use_sim_time': True}}
    Path('/tmp/nav.yaml').write_text(yaml.safe_dump(params, default_flow_style=None))
    servers = {
        'map_server': 'map_server', 'amcl': 'amcl', 'planner_server': 'planner',
        'controller_server': 'controller', 'bt_navigator': 'bt_navigator',
    }
    for name, package in servers.items():
        start('ros2', 'run', 'nav2_' + package, name, '--ros-args',
              '--params-file', '/tmp/nav.yaml', '-r', 'cmd_vel:=/nav_cmd')
    start('ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
          '-p', 'use_sim_time:=true', '-p', 'autostart:=true',
          '-p', 'node_names:=[' + ','.join(servers) + ']')
