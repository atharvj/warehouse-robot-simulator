# Warehouse Robot Simulator

A differential-drive courier in a 16 × 14 m Gazebo warehouse. Four stocked racks flank marked aisles. The robot starts on the green pickup pad facing a strapped crate. The blue pad marks delivery. Milestone 1 covers physics, sensing, manual motion and repeatable checks.

![Gazebo camera showing the courier on the pickup pad](docs/aisle.jpg)

[Overhead camera](docs/overview.jpg) · [After motion](docs/moved.jpg) · [Measured results](docs/validation.md)

## Run the test

Start Docker Desktop. These commands use the host's native architecture on Apple Silicon. The build needs internet access for Ubuntu and ROS packages. Runtime uses local assets and software rendering.

```sh
git clone https://github.com/atharvj/warehouse-robot-simulator.git
cd warehouse-robot-simulator
docker build -t warehouse:m1 .
docker run --rm warehouse:m1
```

The default command starts a headless Gazebo server, connects ROS, drives forward for two simulated seconds, brakes, then checks the command watchdog. Look for measurements and `PASS`. A failed check, missing data or unexpected node exit returns a nonzero status. Run a fresh container for each trial.

## Watch and drive

```sh
docker run --rm --name courier -p 127.0.0.1:8080:8080 warehouse:m1 python3 -u run.py --view aisle
```

Open [the local camera](http://127.0.0.1:8080/) after startup. Gazebo renders a 1152 × 720 RGB sensor at 3 Hz in simulation time. The HTTP endpoint streams its frames directly. Choose `--view overview` for a second angle. Omit `--view aisle` and the port mapping for a persistent headless server.

In a second terminal, send a short forward command and inspect odometry.

```sh
docker exec courier /ros_entrypoint.sh ros2 topic pub -r 10 --times 15 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'
docker exec courier /ros_entrypoint.sh ros2 topic echo --once /odom
docker stop courier
```

To capture the latest camera frame during a test, mount a writable directory.

```sh
mkdir -p captures
docker run --rm -v "$PWD/captures:/captures" warehouse:m1 python3 -u run.py --smoke --view overview
```

## How it works

- [Xacro](sim/courier.xacro) defines 0.10 m wheels, 0.575 m track, two low-friction supports, an IMU and a 360° scanner. [Python](sim/world.py) builds the SDF world and includes the converted robot.
- [Drive guard](sim/drive_guard.cpp) limits planar Twist commands and publishes to Gazebo via `/drive`. Commands expire after 400 ms of wall time. Stale scans stop motion after 1.5 s. A forward sector check blocks forward travel within 0.75 m. It does not protect reversing or turning.
- [Launch](sim/run.py) bridges `/clock`, `/joint_states`, `/odom`, `/scan`, `/imu` and `/tf`. Robot state publisher completes the tree from `odom` through `base_link` to the wheels and laser. The IMU is at the base origin.
- [Smoke test](sim/smoke.py) compares wheel odometry with Gazebo world pose on `/truth` and independent laser range change. World and odometry origins differ by the spawn offset.

No route planning, task allocation or fault injection is included. [MIT licensed](LICENSE).
