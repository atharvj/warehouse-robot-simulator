# Warehouse Robot Simulator

A simulated robot maps an unfamiliar warehouse, steers around obstacles to make deliveries, and stops when its laser sensor becomes unreliable.

[![The robot leaves the green pickup pad, passes a crate and reaches the blue delivery pad](docs/delivery.gif)](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/delivery.mp4)

The blue line shows the planned route. Yellow traces the robot’s estimated position. This preview plays a Gazebo recording at 2.5× speed.

**Full recordings (MP4)** · [Autonomous delivery](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/delivery.mp4) · [Building the map](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/survey.mp4) · [Laser failure and recovery](https://github.com/atharvj/warehouse-robot-simulator/raw/refs/heads/main/docs/lidar.mp4)

## Run a delivery

Use Docker Desktop on Apple Silicon or Docker Engine on Linux x86-64. The build downloads ROS 2 Jazzy and Gazebo Harmonic. Once built, the simulation runs offline without a GPU or physical robot.

```sh
git clone https://github.com/atharvj/warehouse-robot-simulator.git
cd warehouse-robot-simulator
docker build -t warehouse:local .
docker run --rm --network none warehouse:local python3 -u run.py --tasks deliver --evaluate
```

This headless run uses a known map built from the warehouse layout. Add `--map maps/warehouse.yaml` to use a map made by the robot instead. The terminal prints progress and a final `RESULT` with the measured distance, clearance and arrival error.

## Watch the robot

Run one command at a time and open [the live camera](http://127.0.0.1:8080/) while it runs. The camera closes when the task finishes.

**Map the warehouse.** The robot follows a survey loop without an input map. The live view shows the laser map developing alongside the warehouse. The image and its coordinates are saved in `captures/`.

```sh
mkdir -p captures
docker run --rm -p 127.0.0.1:8080:8080 -v "$PWD/captures:/captures" warehouse:local python3 -u run.py --mapping --view survey
```

**Interrupt the laser.** Three simulated seconds of missing scans trigger a stop. The robot waits until it can locate itself again before requesting a new route to the same destination. Replace `loss` with `permanent` to see it stay stopped until the test times out.

```sh
docker run --rm -p 127.0.0.1:8080:8080 warehouse:local python3 -u run.py --tasks deliver --fault loss --view route
```

## How it works

- **Gazebo and ROS 2** simulate the warehouse, wheels and sensors. SLAM Toolbox builds the map. Nav2 uses laser readings and wheel motion to estimate position, plan a route and steer.
- **[C++ drive guard](sim/drive_guard.cpp)** checks clearances, scan timestamps and command age before passing speed commands to the simulated wheels.
- **[Python delivery client](sim/delivery.py) and [tests](sim/evaluate.py)** send goals, handle cancellation and recovery, and compare the robot’s estimate with its actual simulated motion. Only the tests use Gazebo’s ground-truth position.

## Verify

```sh
docker run --rm --network none warehouse:local
./check.sh guard --guard-test
./validate.sh
./validate_m3.sh
```

The first command checks motion, sensors, transforms and stopping. The scripts test drive protection, known-map navigation, saved-map deliveries and sensor failures. They require a POSIX shell and save logs in `captures/`.

In release testing, the robot completed **10/10 known-map deliveries** and **5/5 deliveries on the saved survey**. The latter averaged 19.66 simulated seconds and 9.98 m of travel. These tests cover simulated faults only. See [validation measurements and limitations](docs/validation.md), [GitHub Actions](https://github.com/atharvj/warehouse-robot-simulator/actions/workflows/simulation.yml) and the [MIT license](LICENSE).
