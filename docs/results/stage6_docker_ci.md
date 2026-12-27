# Stage 6: Docker and CI

**Goal.** Anyone can build, test and run the project with one command, and every push
is checked automatically.

## Docker

```bash
docker build -f docker/Dockerfile -t amr0 .     # builds the workspace and runs all unit tests
docker run --rm amr0                            # runs mission restock_A headless, then exits
```

- Based on `ros:jazzy-ros-base`. Dependencies come from the `package.xml` files through
  `rosdep`, copied in before the code so code edits don't re-download them.
- The image build **fails if any unit test fails**.
- Gazebo renders the laser in software (Mesa), so no GPU or screen is needed.
- `GZ_IP=127.0.0.1` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keep Gazebo and ROS
  traffic inside the container.
- Image size 5.9 GB (Gazebo, Nav2 and their dependencies).

### Checked on 22 Dec 2026

| Check | Result |
|---|---|
| `docker build` from scratch | ok, 23 unit tests pass inside the build |
| `docker run --rm amr0` | restock_A: **4/4 stops**, 48.6 m in 70 s of sim time, then the container exits by itself |

Checked again on 23 Dec 2026, after the costmap layer fixes: `docker build --no-cache`
passes, with 28 unit test results inside the build.

Getting the container to exit took a launch change: `mission.launch.py` gained
`stop_when_done:=true`, which shuts the whole launch down when the mission runner exits.

## CI (`.github/workflows/ci.yml`)

On every push and pull request, in a `ros:jazzy-ros-base` container on Ubuntu 24.04:
rosdep install, `colcon build`, `colcon test`, `colcon test-result --verbose`.
The same steps the Docker build runs (and passed) above. The full simulation is not run
in CI: GitHub's runners have no GPU and a mission takes minutes.

First run on GitHub on 23 Dec 2026: passed (build and all 28 tests, about 3 minutes).

## The unit tests at v1.1

Later work (zones, behaviour tree, turning room at stations) brought the total to 48 tests.

`colcon test-result` reports 28: 25 tests plus one CTest wrapper entry for each of the
three CMake packages.

| Package | Tests | What they protect |
|---|---|---|
| amr_gazebo | 4 | wheel size and spacing match the controller; both wheels driven; laser resolution; the EKF (not the controller) owns the odom transform |
| amr_navigation | 5 | every footprint covers the real robot outline; stamped velocity commands on all four nodes; Nav2 uses the fused odometry; the saved map covers the warehouse; SLAM loop search can't jump between aisles |
| amr_mission | 3 | missions name real stations; every station clears racks by more than 8 cm; every shelf has its own label |
| amr_costmap_plugins | 13 | memory maths (gtest): ignores scattered hits, learns solid obstacles, needs several sightings, spread cost never lethal, fades on time, refreshes, spreads and stops at 1 m, prunes, forgets, lethal core only while fresh, unlearns after three clear views |
