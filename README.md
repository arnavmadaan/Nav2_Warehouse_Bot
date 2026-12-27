# AMR-0: a warehouse robot on ROS 2 Nav2

A small warehouse robot that I designed, built in simulation, mapped a warehouse with, and
taught to run shelf-to-shelf missions on its own, with a custom C++ Nav2 plugin and a
camera check of every shelf. ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox,
robot_localization, OpenCV. One-minute tour: [`media/amr0_highlights_60s.mp4`](media/amr0_highlights_60s.mp4).

![AMR-0 running missions, seen from above](media/amr0_missions.gif)

## What it does

| | Result | How it was measured |
|---|---|---|
| Builds a map | 15 × 10 m warehouse mapped by driving one lap; checkpoints within 12 cm | SLAM Toolbox position vs Gazebo ground truth |
| Knows where it is | Within 1–11 cm on a full lap; recovers after being picked up and moved | AMCL vs ground truth ([Stage 3](docs/results/stage3_localization.md)) |
| Drives itself | Through 1.2 m aisles without touching anything. Two 10-goal runs: 10/10 reached with a 15 cm goal tolerance (stops 10–22 cm from target), 9/10 with a 6 cm tolerance (stops 2–13 cm) | True clearance and stop error from Gazebo ([Stage 4](docs/results/stage4_navigation.md)) |
| Runs missions | All 10 missions run twice: 84/84 stops reached, every one on the first attempt | Mission log CSV ([Stage 5](docs/results/stage5_missions.md), [latest runs](docs/results/charger_stops.csv)) |
| Remembers blocked aisles | Own C++ costmap layer: return trips 16% faster (median 44.0 s vs 52.3 s) and 3.2 m shorter after a costmap clear, 25 paired scenarios (50 runs), 150/150 trips, no contact, closest approach 15 cm | Ground truth, same seeds with and without ([Stage 7](docs/results/stage7_blocked_aisle_memory.md), [Stage 9](docs/results/stage9_evaluation.md)) |
| Obeys traffic zones | With `zones:=true`: 12/12 goals reached, never closer than 35 cm to a no-go zone, and at most 0.20 m/s where the limit is 0.20 (one run) | Ground truth, with and without zones ([Zones](docs/results/zones.md)) |
| Knows when to give up | Own C++ behaviour-tree nodes: an impossible goal is refused in under 1 s without moving (stock Nav2: 16–19 s of turning and backing up), and out-of-date blockages are forgotten (3/3 reached, stock 0/3) | Ground truth, both trees ([Behaviour tree](docs/results/behavior_tree.md)) |
| Checks the shelf | Camera reads the shelf's ArUco label: 5/5 confirmed on missions, a wrong shelf caught | Mission log ([Stage 8](docs/results/stage8_camera_check.md)) |
| Builds and tests anywhere | `docker build` runs all 48 unit tests; `docker run` runs a mission headless | [Stage 6](docs/results/stage6_docker_ci.md) |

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

## The custom Nav2 plugin

Stock Nav2 forgets an obstacle as soon as its costmaps are cleared, which its own recovery
behaviours do. If an aisle was blocked, the robot heads straight back into it.
`amr_costmap_plugins::BlockedAisleLayer` remembers unexpected obstacles (ones that aren't
on the saved map): it forbids the spot while the memory is fresh and keeps a fading cost
round it. It forgets the spot early once the robot looks at it and sees it empty. Details
and the design mistakes on the way are in [Stage 7](docs/results/stage7_blocked_aisle_memory.md).

![Return trip, stock vs memory](docs/results/stage9/paths_seed14.png)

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
ros2 launch amr_navigation navigation.launch.py memory:=true  # with the blocked-aisle memory
ros2 launch amr_navigation navigation.launch.py zones:=true   # with the no-go and slow zones
colcon test && colcon test-result --verbose                   # unit tests
```

Two problems you may hit on a development machine:

- Gazebo hangs on "Requesting list of world names": Docker or a VPN is confusing its
  network discovery. `export GZ_IP=127.0.0.1` (the launch files already set it).
- Nav2 sometimes hangs at start-up with *failed to send response ... (timeout)*: Fast DDS,
  ROS's default messaging layer, losing service replies (worse with shared-memory files
  left by killed processes, and under heavy load). Cyclone DDS fixed it here:
  `sudo apt install ros-jazzy-rmw-cyclonedds-cpp` and
  `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.

## Repository

```
src/
  amr_description/      robot model: URDF, meshes
  amr_gazebo/           simulation: world, sensors, ros2_control, EKF, launch
  amr_navigation/       SLAM, saved map, AMCL, Nav2 settings, RViz views
  amr_mission/          stations, missions, mission runner
  amr_costmap_plugins/  C++ Nav2 costmap layer that remembers blocked aisles
  amr_bt_nodes/         C++ behaviour-tree nodes and AMR-0's navigation tree
design/                 Blender robot script, warehouse and station generator
tools/
  tests/                simulation tests measured against ground truth
  film/                 cameras and encoding for the footage
docs/
  report-1.md, report-2.md  technical reports: how and why everything was built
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
| 6 | Docker and CI | done (CI passing on GitHub) |
| 7 | Custom C++ costmap layer: blocked-aisle memory | done |
| 8 | Camera check of shelf labels | done |
| 9 | Evaluation, 25 paired scenarios (50 runs) | done (v1.0); rerun after fixes (v1.1) |
| 10 | No-go and slow zones | done |
| 11 | Custom C++ behaviour-tree nodes | done |

## Documentation

- [Technical report 1](docs/report-1.md): robot design, modelling, sensors, EKF, SLAM, with
  the concepts explained
- [Technical report 2](docs/report-2.md): navigation, missions, Docker, the costmap layer,
  the camera check and the evaluation, with the problems met on the way
- [Results](docs/results/): one page per stage, with the raw CSVs and every evaluation path

## License

Apache-2.0 (as declared in each package.xml)
