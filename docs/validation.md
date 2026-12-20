# Milestone 1 validation

Tested locally on December 20, 2026. Apple M2 Pro, 10 CPU cores, 16 GiB RAM, macOS 27.2.1. Docker Desktop 4.100.1 with Engine 29.9.3 reported 10 CPUs and 7.75 GiB available to Linux. Native aarch64 Linux 7.0.14-linuxkit ran Ubuntu 24.04.5 LTS.

| Component | Tested version |
| --- | --- |
| ROS 2 Jazzy | rclcpp 28.1.23 |
| Gazebo Harmonic | Sim 8.15.0 |
| ros_gz_bridge and ros_gz_sim | 1.0.25 |
| robot_state_publisher / Xacro | 3.3.4 / 2.1.1 |
| tf2_ros_py | 0.36.23 |
| Python / GCC | 3.12.3 / 13.3.0 |
| Mesa | 25.2.8 |

[REP 2000](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst) lists Noble ARM64 as Tier 1 for Jazzy. The [Gazebo pairing table](https://gazebosim.org/docs/latest/ros_installation/) recommends Harmonic with Jazzy. [Nav2's Jazzy quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/) uses modern Gazebo. Nav2 was not installed. Docker Desktop supplies the [Apple Silicon Linux VM](https://docs.docker.com/desktop/features/vmm/).

## Camera-enabled run

Measurements from the aisle camera session. The test waits for live topics and transforms and uses simulation time for motion phases. The guard uses wall time for command freshness. Each phase has a 90 s wall timeout.

| Check | Observation | Result |
| --- | --- | --- |
| Warehouse startup | Gazebo rendered both fixed camera views in separate sessions | Pass |
| Robot spawn | World XYZ (−4.000, 0.000, 0.100) m after settling | Pass |
| ROS communication | 3,237 joint states, 325 odometry and 193 world pose messages | Pass |
| Commanded motion | 0.4 m/s for 2 s, world displacement 0.81354 m, accepted 0.69–0.91 m | Pass |
| Odometry and encoders | 0.81360 m, both wheels turned 8.136 rad, agreement within 0.04 m | Pass |
| LiDAR | 65 scans, crate at 3.50021 m then 2.68625 m, displacement agreement within 0.05 m | Pass |
| IMU | 325 messages, stationary vertical acceleration 9.800 m/s² | Pass |
| TF | Both wheel chains resolved, odom to laser X 0.91360 m, Z 0.38 m, unit quaternion | Pass |
| Stop | 0.207 mm drift over 1 s after braking, 0.016 mm over 0.6 s after command expiry, limit 5 mm | Pass |
| Automation | Python reported PASS, including fresh timestamps after the second stop | Pass |

The overview run measured 0.80715 m of travel and 0.80720 m of wheel odometry. Camera frames are unmodified Gazebo RGB sensor output encoded as JPEG. The local MJPEG endpoint returned 686,622 bytes in a two-second sample.

## Fresh containers from the completed image

All three commands exited 0 without mounting any source code. The camera run mounted only the output directory.

| Mode | World travel | Odometry | Brake drift | Watchdog drift |
| --- | ---: | ---: | ---: | ---: |
| Default headless | 0.79756 m | 0.79760 m | 0.186 mm | 0.044 mm |
| Headless with `--network none` | 0.79676 m | 0.79680 m | 0.185 mm | 0.048 mm |
| Overview camera | 0.80315 m | 0.80320 m | 0.194 mm | 0.049 mm |

In a separate manual session the README's 15 commands produced 0.4896 m of odometry. The final ARM64 image reported 3,395,111,161 bytes. Host free space went from roughly 70 to 66 GiB including Docker cache and concurrent host activity.

## Limitations

- Headless EGL with Mesa software rendering was tested. No hardware acceleration or native desktop GUI was tested. Simulation speed varies with CPU load. Command dispatch can vary by a few physics steps.
- SDFormat warns about the Gazebo `gz_frame_id` extension on load. It preserves the values, and the test checks both resulting sensor frame IDs.
- The image tag and apt repositories receive updates. The versions above record the test environment. Future builds may pick up newer patches.
- The test covers straight travel and stopping with ideal sensors. It does not establish turning accuracy, collision avoidance or delivery success.
