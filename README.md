# AMR-0: a warehouse robot on ROS 2 Nav2

A small warehouse robot that I designed, built in simulation, mapped a warehouse with, and
taught to run shelf-to-shelf missions on its own. ROS 2 Jazzy, Gazebo Harmonic, Nav2,
SLAM Toolbox, robot_localization.

![AMR-0 running missions, seen from above](media/amr0_missions.gif)

## What it does

| | Result | How it was measured |
|---|---|---|
| Builds a map | 15 × 10 m warehouse mapped by driving one lap; checkpoints within 12 cm | SLAM Toolbox position vs Gazebo ground truth |
| Knows where it is | Within 1–11 cm on a full lap; recovers after being picked up and moved | AMCL vs ground truth ([Stage 3](docs/results/stage3_localization.md)) |
| Drives itself | 10/10 goals through 1.2 m aisles, never touching anything; stops 2–13 cm from target | True clearance and stop error from Gazebo ([Stage 4](docs/results/stage4_navigation.md)) |
| Runs missions | 42/42 shelf stops in 10 missions, all on the first attempt | Mission log CSV ([Stage 5](docs/results/stage5_missions.md)) |

Each result comes with the failures found on the way and how they were fixed. Example:
the planner failed 17 times in a row leaving an outbound bay, and switching NavFn from
A\* to Dijkstra cut recoveries from 28 to 3.

## The robot

AMR-0 is a differential-drive robot with forks at the back, modelled in Blender and
described in URDF. Sensors: a 2D laser at the front corner (236° view), an IMU, wheel
encoders, and a camera in the mast that looks back over the forks.

![AMR-0](media/3_robot.png)

Wheel odometry and the IMU are fused by an EKF (`robot_localization`). AMCL corrects the
drift against the saved map.

![How the nodes connect](docs/diagrams/2_runtime_nodes.png)

## Run it

Ubuntu 24.04 with ROS 2 Jazzy (a distrobox works):

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash

ros2 launch amr_gazebo sim.launch.py                          # robot in the warehouse
ros2 launch amr_navigation mapping.launch.py                  # build a map
ros2 launch amr_navigation navigation.launch.py               # click "Nav2 Goal" in RViz
ros2 launch amr_mission mission.launch.py mission:=restock_A  # a whole mission
colcon test && colcon test-result --verbose                   # unit tests
```

Two problems you may hit on a development machine:

- Gazebo hangs on "Requesting list of world names": Docker or a VPN is confusing its
  network discovery. `export GZ_IP=127.0.0.1` (the launch files already set it).
- Nav2 hangs at "Configuring ..." with *failed to send response ... (timeout)*: Fast DDS
  shared-memory files left behind by ROS processes that were killed. Use the network
  loopback instead: `export FASTDDS_BUILTIN_TRANSPORTS=UDPv4`.

## Repository

```
src/
  amr_description/      robot model: URDF, meshes
  amr_gazebo/           simulation: world, sensors, ros2_control, EKF, launch
  amr_navigation/       SLAM, saved map, AMCL, Nav2 settings, RViz views
  amr_mission/          stations, missions, mission runner
  amr_costmap_plugins/  C++ Nav2 costmap layer that remembers blocked aisles
design/                 Blender robot script, warehouse and station generator
tools/
  tests/                simulation tests measured against ground truth
  film/                 cameras and encoding for the footage
docs/
  report-1.md           technical report: how and why everything was built
  results/              per-stage results, CSV logs
docker/, .github/       container build and CI
```

## Progress

| Stage | | Status |
|---|---|---|
| 1 | Robot model and sensors | done |
| 2 | Warehouse and SLAM map | done |
| 3 | Localization (AMCL) | done |
| 4 | Autonomous navigation | done |
| 5 | Missions | done (v0.1) |
| 6 | Docker and CI | in progress |
| 7 | Custom C++ costmap layer: blocked-aisle memory | in progress |
| 8 | Camera check of shelf labels | in progress |
| 9 | 50-mission evaluation | to do |

## Documentation

- [Technical report 1](docs/report-1.md): robot design, modelling, sensors, EKF, SLAM, with
  the concepts explained
- [Results](docs/results/): one page per stage, with the raw CSVs

## License

Apache-2.0 (as declared in each package.xml)
