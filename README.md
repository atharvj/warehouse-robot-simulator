# Warehouse Robot Simulator

Give a simulated differential-drive robot a destination in a 16 × 14 m warehouse. ROS 2 Nav2 plans a route around the freight crate and shelving, then steers from the green pickup pad to the blue delivery pad. Gazebo Harmonic simulates the drive, encoders, LiDAR, IMU and cameras.

[![A Gazebo overhead frame with the planned and traveled paths](docs/route.jpg)](docs/delivery.mp4)

[Watch the 25-second delivery](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/delivery.mp4) · [Aisle camera](docs/aisle.jpg) · [Validation and limitations](docs/validation.md)

Across ten fresh headless runs the courier arrived **10/10 times**, averaging 19.88 simulated seconds and 9.97 m. Minimum measured clearance was 10.5 cm. The [test report](docs/validation.md) also covers an earlier failed run and the safety change it prompted.

## Run a delivery

Start Docker Desktop. The first build downloads Ubuntu and ROS packages. Tested on native ARM64 Linux on Apple Silicon with software rendering.

```sh
git clone https://github.com/atharvj/warehouse-robot-simulator.git
cd warehouse-robot-simulator
docker build -t warehouse:m2 .
docker run --rm --network none warehouse:m2 python3 -u run.py --tasks deliver --evaluate
```

The container prints progress, scores the run and exits. Add `--blocked` to seal the center aisle. Use `--tasks deliver pickup` for a round trip or replace `--tasks deliver` with `--goal -2 0` for a custom goal in map metres. The default action timeout is 100 simulated seconds.

## Watch and control

```sh
docker run --rm --name courier -p 127.0.0.1:8080:8080 warehouse:m2 python3 -u run.py --nav --view route
```

Open [the live camera](http://127.0.0.1:8080/) and use a second terminal. Cyan shows the Nav2 plan. Gold follows the estimated robot position. The fixed `aisle` and `overview` cameras are also available.

```sh
docker exec -it courier /ros_entrypoint.sh python3 -u delivery.py deliver
docker exec -it courier /ros_entrypoint.sh python3 -u delivery.py pickup
docker stop courier
```

Press Ctrl-C in the client terminal during travel to request cancellation. For manual Twist control, launch without `--nav` and select `--view aisle`. In that mode the guard listens to `/cmd_vel` instead of `/nav_cmd`.

## Navigation

1. [World generation](sim/world.py) builds the racks, floor, crate and [Xacro robot](sim/courier.xacro). The [grid generator](sim/grid.py) rasterizes the same static collision boxes at 5 cm resolution.
2. [AMCL](sim/nav.yaml) matches laser scans to the map. Pickup is (−4, 0) in the map and (0, 0) in wheel odometry. TF connects `map → odom → base_link → laser`.
3. [The client](sim/delivery.py) sends one NavigateToPose action per destination. NavFn plans through the inflated global costmap. Regulated Pure Pursuit checks the local costmap and steers. The [behavior tree](sim/delivery.xml) allows two clear-and-replan attempts on failure.
4. The [C++ guard](sim/drive_guard.cpp) checks command and scan freshness, competing publishers, forward and rear clearances and turning arcs before sending Twist to Gazebo. Only [evaluation](sim/evaluate.py) and regression tests read the simulated world pose.

## Tests

```sh
docker run --rm --network none warehouse:m2
docker run --rm --network none warehouse:m2 python3 -u run.py --guard-test
./validate.sh
```

The first command runs the original smoke test. The suite starts ten independent deliveries plus return, detour, intermediate, unreachable and cancellation checks. Logs stay in `captures/`. See [validation](docs/validation.md) for the measurements and recording command.

[MIT license](LICENSE)
