# Warehouse Robot Simulator

A differential-drive robot maps a 16 × 14 m warehouse, navigates around a freight crate and stops when its LiDAR data becomes unreliable. Gazebo Harmonic simulates the drive, encoders, IMU, laser and cameras. ROS 2 Jazzy runs locally in Docker.

[![Overhead Gazebo camera with Nav2 plan and traveled route](docs/route.jpg)](docs/delivery.mp4)

[Watch mapping](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/survey.mp4) · [Watch LiDAR loss and recovery](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/lidar.mp4) · [Watch a delivery](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/delivery.mp4)

## Build and drive

Start Docker Desktop. The first build downloads packages. The examples run on native ARM64 Linux on Apple Silicon with software rendering.

```sh
git clone https://github.com/atharvj/warehouse-robot-simulator.git
cd warehouse-robot-simulator
docker build -t warehouse:m3 .
docker run --rm --network none warehouse:m3 python3 -u run.py --tasks deliver --evaluate
```

The default known map comes from Gazebo collision geometry. Use `--tasks deliver pickup` for a round trip, `--goal -2 0` for a custom destination in metres, or add `--blocked` to close the central aisle. AMCL estimates the pose, NavFn plans the route and Regulated Pure Pursuit steers through a C++ drive guard.

## Map the warehouse

[Survey mode](sim/mapping.py) follows a fixed exploration loop using the pose estimated by ROS SLAM Toolbox. It starts with no map and no ground-truth bridge. A second container loads the saved map into Nav2 and starts AMCL.

```sh
mkdir -p captures
docker run --rm -v "$PWD/captures:/captures" -p 127.0.0.1:8080:8080 warehouse:m3 python3 -u run.py --mapping --view survey
docker run --rm --network none -v "$PWD/captures:/captures:ro" warehouse:m3 python3 -u run.py --tasks deliver --map /captures/warehouse.yaml --evaluate
```

Open [the local camera](http://127.0.0.1:8080/) while mapping. For headless mapping omit the port and `--view survey`. To skip exploration, use `--map maps/warehouse.yaml` with the bundled survey. That map covered **93.35% of reference free space**. Five independent deliveries succeeded, averaging 19.69 simulated seconds and 9.97 m.

## Interrupt the laser

```sh
docker run --rm -p 127.0.0.1:8080:8080 warehouse:m3 python3 -u run.py --tasks deliver --fault loss --view route
```

Watch [the live route](http://127.0.0.1:8080/). The [injector](sim/faults.py) interrupts scans for three simulated seconds. The [guard](sim/drive_guard.cpp) stops motion and discards the previous command. Once scans and localization recover, the [client](sim/delivery.py) can send the goal again once. Permanent loss ends in a stopped timeout. Other modes are `permanent`, `stale`, `invalid` and `control`.

For an interactive session, use `--nav --view route` without a task, name the container `--name courier` before the image name and run `docker exec -it courier /ros_entrypoint.sh python3 -u delivery.py deliver` in another terminal. Ctrl-C cancels the client goal. Manual mode without Nav2 accepts `/cmd_vel` and supports `--view aisle` or `--view overview`.

## Verify

```sh
docker run --rm --network none warehouse:m3
docker run --rm --network none warehouse:m3 python3 -u run.py --guard-test
./validate.sh
./validate_m3.sh
```

The scripts run independent offline containers and write logs under `captures/`. See [validation](docs/validation.md) for measurement definitions, individual trials, failures and recording instructions.

[MIT license](LICENSE)
