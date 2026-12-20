# Warehouse Robot Simulator validation

## Milestone 2 · Autonomous navigation

Tested on December 20, 2026 with the M2 Pro setup below, Nav2 1.3.14 and Gazebo Sim 8.15.0. Each trial in `./validate.sh` launched a fresh ARM64 container with Docker networking disabled. Trial 1 continued to pickup after delivery. The other nine outbound runs ended at delivery. This short series checks repeatability under one layout and sensor model.

**10/10 deliveries passed.** Mean simulated time 19.879 s, distance 9.966 m, final position error 10.20 cm and final localization error 2.47 cm. The smallest clearance was 10.51 cm. No geometric contacts or recovery actions were observed on these ten runs. Maximum stopped drift was 0.065 mm over the final second.

### Recorded trials

Time runs from goal acceptance to action result. Travel includes the 1.5 s settling period. Error is final distance from the requested point. Localization is the final separation between TF and world XY. Clearance is the minimum gap between the robot and static obstacles. All lengths in the table are metres. Recovery counts are individual costmap clears reported through action feedback. Each complete retry clears two maps.

| Scenario | Outcome | Time (s) | Travel | Error | Clearance | Localization | Contacts | Clears |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Delivery 1 | arrived | 19.760 | 9.950 | 0.105 | 0.131 | 0.025 | 0 | 0 |
| Pickup | arrived | 25.994 | 9.989 | 0.161 | 0.108 | 0.048 | 0 | 0 |
| Delivery 2 | arrived | 19.852 | 9.973 | 0.102 | 0.127 | 0.030 | 0 | 0 |
| Delivery 3 | arrived | 20.094 | 9.988 | 0.112 | 0.105 | 0.047 | 0 | 0 |
| Delivery 4 | arrived | 19.958 | 9.955 | 0.106 | 0.133 | 0.008 | 0 | 0 |
| Delivery 5 | arrived | 19.824 | 9.960 | 0.115 | 0.139 | 0.033 | 0 | 0 |
| Delivery 6 | arrived | 19.810 | 9.960 | 0.107 | 0.131 | 0.037 | 0 | 0 |
| Delivery 7 | arrived | 19.828 | 9.969 | 0.086 | 0.130 | 0.007 | 0 | 0 |
| Delivery 8 | arrived | 19.936 | 9.966 | 0.093 | 0.135 | 0.003 | 0 | 0 |
| Delivery 9 | arrived | 19.906 | 9.972 | 0.097 | 0.136 | 0.023 | 0 | 0 |
| Delivery 10 | arrived | 19.822 | 9.967 | 0.098 | 0.134 | 0.034 | 0 | 0 |
| Sealed aisle | arrived | 35.338 | 16.685 | 0.106 | 0.541 | 0.012 | 0 | 0 |
| Intermediate | arrived | 4.368 | 1.892 | 0.108 | 1.099 | 0.008 | 0 | 0 |
| Unreachable | failed | 0.520 | 0.000 | 4.000 | 1.105 | 0.000 | 0 | 4 |
| Cancel | canceled | 2.010 | 1.090 | 8.629 | 1.004 | 0.009 | 0 | 0 |

### How the evidence was collected

- The map uses the same Gazebo collision boxes as the simulator, projected onto a 5 cm grid. The pickup pose seeds AMCL at (−4, 0) while odometry starts at zero. Nav2 receives the map, TF, scans and wheel odometry. The evaluator reads `/truth` independently. No goal or velocity is computed from it.
- At each approximately 30 Hz ground-truth pose, [the evaluator](../sim/evaluate.py) rotates and translates the 0.74 × 0.49 m chassis and two wheel projections, then computes polygon distance to the union of the unrounded collision boxes. The supporting floor is excluded. A separate SDF check verified occupied and free cells at both pads, the crate, both bypasses, a rack, an outer aisle and a wall in both layouts. A chassis placed at the crate intersected the obstacle union as expected. Zero distance starts a contact episode. This is sampled geometry, with up to 34 ms between samples on the ten deliveries. At the commanded limits of 0.60 m/s and 1.2 rad/s, a corner at radius 0.45 m moves at most about 3.9 cm in that interval. The results are not continuous physics contact logs.
- Scored arrivals require less than 20 cm world position error, 18 cm localization error, 1 cm stopped drift and more than 2 cm clearance. Nav2's own goal tolerances are 10 cm and 0.12 rad in estimated coordinates. The action can finish inside that tolerance and settle farther from the true target.
- In the normal runs the centerline excursion was 0.96–1.00 m. The changed world adds two solid boxes between the crate and racks before map generation. The evaluator requires more than 2.8 m lateral excursion. The sealed layout reached 3.52 m. This tests planning for a different known layout. It does not test moving traffic.
- The unreachable goal is inside the freight crate. The cancellation scenario requests action cancellation after 2 simulated seconds and checks that travel occurred and then stopped. The client also canceled an active action on Ctrl-C in a separate interactive session. Forcing a 1.5 s timeout returned status 1 and Nav2 logged cancellation and stop.

### Development failure and regressions

The first development delivery failed after 37.872 simulated seconds and four clear actions. A draft guard rejected all steering within a full spin radius of 0.465 m. At the stall the closest obstacle was 0.463 m from the axle, with 1.65 m free in the front sector. The final guard checks a padded chassis and wheels at 50 ms steps over the requested 0.30 s arc. The original 0.75 m forward threshold stayed unchanged. This development failure predates the ten-run series. An early launch also used an old image without Nav2 packages while the new image was building. It never accepted a goal.

The ten-run suite used the navigation implementation at [4325660](https://github.com/atharvj/warehouse-robot-simulator/commit/4325660). After adding the competing-publisher interlock and interactive cancellation handling, a fresh GitHub clone of [b366415](https://github.com/atharvj/warehouse-robot-simulator/commit/b366415) built using cached Docker layers. Its 4.76 GB ARM64 image passed these offline checks without source mounts.

| Check | Observed |
| --- | --- |
| Outbound and return | 20.004 s and 25.946 s, 8.93 cm and 13.42 cm final error, zero contacts |
| Sealed aisle and intermediate | 16.677 m detour and 1.892 m intermediate trip, zero contacts |
| Unreachable and canceled | Aborted after four clears with no travel, canceled at 2.024 s with 0.16 mm stopped drift |
| Original smoke test | World 0.80635 m, odometry 0.80640 m, 65 scans, 325 IMU samples, TF and both stop checks passed |
| Turn and reverse | 3.1954 rad yaw, 3.004 m reverse, 21.37 cm bumper clearance, 0.177 mm drift while commanding reverse |
| Publisher conflict | Motion inhibited with a second input publisher and resumed after its removal |

The guard uses wall time for freshness even if simulation pauses. A single laser plane cannot see all low objects. The forward and reverse checks and short turning projection are conservative interlocks for this simulation. This test covers static layouts, ideal sensors and one robot.

### Recording

The [delivery clip](delivery.mp4) contains 148 Gazebo RGB frames at 6 fps, including localization and arrival. The camera overlays the Nav2 path and the TF position trail. The filmed run measured 19.838 simulated seconds, 9.966 m of travel and 12.92 cm minimum clearance. To record again with FFmpeg on the host, use a fresh output directory.

```sh
mkdir -p captures
docker run --rm --network none -v "$PWD/captures:/captures" warehouse:m2 python3 -u run.py --tasks deliver --view route --record --evaluate
ffmpeg -f mjpeg -framerate 6 -i captures/delivery.mjpeg -c:v libx264 -crf 19 -pix_fmt yuv420p -movflags +faststart captures/delivery.mp4
```

## Milestone 1 validation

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

### Camera-enabled run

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

### Fresh containers from the completed image

All three commands exited 0 without mounting any source code. The camera run mounted only the output directory.

| Mode | World travel | Odometry | Brake drift | Watchdog drift |
| --- | ---: | ---: | ---: | ---: |
| Default headless | 0.79756 m | 0.79760 m | 0.186 mm | 0.044 mm |
| Headless with `--network none` | 0.79676 m | 0.79680 m | 0.185 mm | 0.048 mm |
| Overview camera | 0.80315 m | 0.80320 m | 0.194 mm | 0.049 mm |

In a separate manual session the README's 15 commands produced 0.4896 m of odometry. The final ARM64 image reported 3,395,111,161 bytes. Host free space went from roughly 70 to 66 GiB including Docker cache and concurrent host activity.

### Limitations

- Headless EGL with Mesa software rendering was tested. No hardware acceleration or native desktop GUI was tested. Simulation speed varies with CPU load. Command dispatch can vary by a few physics steps.
- SDFormat warns about the Gazebo `gz_frame_id` extension on load. It preserves the values, and the test checks both resulting sensor frame IDs.
- The image tag and apt repositories receive updates. The versions above record the test environment. Future builds may pick up newer patches.
- The test covers straight travel and stopping with ideal sensors. It does not establish turning accuracy, collision avoidance or delivery success.
