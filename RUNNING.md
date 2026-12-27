# Running AMR-0 locally

Every command runs from the project folder.

## 1. Get ROS

You need Ubuntu 24.04 with ROS 2 Jazzy; a container such as distrobox works. The packages to
install are listed in the [README](README.md#run-it). To try it without installing ROS, go to
step 6.

## 2. Set up the terminal (every new terminal)

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # avoids Nav2 start-up hangs
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST # keep ROS on this computer
source install/setup.bash                       # after the first build
```

## 3. Build

```bash
colcon build --symlink-install
source install/setup.bash
```

Rebuild after you change C++ code or add files. Python and config changes are picked up
without a rebuild (because of `--symlink-install`).

## 4. Run

Pick one. Each command opens Gazebo and RViz. Press `Ctrl+C` to stop.

```bash
# Robot in the warehouse, nothing else
ros2 launch amr_gazebo sim.launch.py

# Drive it by hand (in a second terminal, while the sim runs)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

# Build a new map with SLAM (drive around, then save it)
ros2 launch amr_navigation mapping.launch.py
ros2 run nav2_map_server map_saver_cli -f my_map

# Navigation: click "Nav2 Goal" in RViz and the robot drives there
ros2 launch amr_navigation navigation.launch.py

# Navigation with the blocked-aisle memory layer turned on
ros2 launch amr_navigation navigation.launch.py memory:=true

# Navigation with the no-go and slow zones (can be combined with memory:=true)
ros2 launch amr_navigation navigation.launch.py zones:=true

# A whole mission (starts the sim and navigation too)
ros2 launch amr_mission mission.launch.py mission:=restock_A
ros2 launch amr_mission mission.launch.py mission:=all        # every mission
```

Missions: `restock_A`, `restock_B`, `pick_to_out`, `long_haul`, `cross_aisle`, `charge`,
`south_run`, `shelf_tour`, `out_and_back`, `full_loop` (edit them in
`src/amr_mission/config/missions.yaml`).

Useful options on any launch: `gui:=false` (no Gazebo window), `rviz:=false` (no RViz).

## 5. Tests

```bash
# Unit tests (fast, no simulator)
colcon test && colcon test-result --verbose

# Blocked-aisle evaluation: start navigation first, then in a second terminal
ros2 launch amr_navigation navigation.launch.py memory:=true
python3 tools/eval/blocked_aisle_eval.py --arm memory --seeds 0-4 --csv eval_memory.csv
#   (use memory:=false and --arm stock for the comparison, then:)
python3 tools/eval/analyse.py eval_stock.csv eval_memory.csv results_folder

# No-go and slow zones: start navigation with zones:=true first
python3 tools/tests/zones_test.py

# Impossible and blocked goals: start navigation with zones:=true first
python3 tools/tests/refusal_test.py --tree amr      # or --tree stock, to compare

# The memory layer's failure-mode test (needs navigation running with memory:=true)
python3 tools/tests/stale_memory_test.py --arm bt   # or --arm stock, to compare
```

## 6. Docker (no ROS install needed)

Run these on the normal machine, not inside a ROS container:

```bash
docker build -f docker/Dockerfile -t amr0 .   # builds and runs all unit tests
docker run --rm amr0                           # runs mission restock_A headless, then exits
```

## If something hangs

```bash
pkill -f "gz sim"; pkill -f ros2     # stop leftover simulators and nodes
export GZ_IP=127.0.0.1               # Gazebo stuck on "Requesting list of world names"
```

If the robot never appears ("Waiting messages on topic [robot_description]"), ROS is using the
wrong network, for example a Docker one. Set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in every
terminal, as in step 2.
