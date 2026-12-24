# Report 2: localization, autonomous navigation, missions, a custom Nav2 plugin, camera checks and evaluation

**Project:** Nav2 Warehouse Bot
**Covers:** Stages 3 to 9, built from 20 to 23 December 2026 (Report 1 covers Stages 1 and 2)
**Status:** finished, tagged `v1.0`. AMR-0 finds itself on the saved map, drives itself between named shelves, checks each shelf's label with its camera, and remembers blocked aisles through a custom C++ Nav2 plugin. It has been measured against Gazebo's ground truth at every stage.

Like Report 1, this report does two jobs. Each part says **what was built and how**, and explains **the idea behind it**, so you can explain and defend every decision.

---

## Contents

1. [The project in one page](#1-the-project-in-one-page)
2. [What changed since Report 1](#2-what-changed-since-report-1)
3. [Project map (diagrams)](#3-project-map-diagrams)
4. [How everything was tested](#4-how-everything-was-tested)
5. [Stage 3: knowing where it is on the map (AMCL)](#5-stage-3-knowing-where-it-is-on-the-map-amcl)
6. [Stage 4: driving itself (Nav2)](#6-stage-4-driving-itself-nav2)
7. [Stage 5: missions](#7-stage-5-missions)
8. [Stage 6: Docker and CI](#8-stage-6-docker-and-ci)
9. [Stage 7: the custom C++ costmap layer](#9-stage-7-the-custom-c-costmap-layer)
10. [Stage 8: checking the shelf with the camera](#10-stage-8-checking-the-shelf-with-the-camera)
11. [Stage 9: evaluation, 50 scenarios](#11-stage-9-evaluation-50-scenarios)
12. [Filming: how the footage was made](#12-filming-how-the-footage-was-made)
13. [Problems found and how they were fixed](#13-problems-found-and-how-they-were-fixed)
14. [All results in one place](#14-all-results-in-one-place)
15. [How to build and run it](#15-how-to-build-and-run-it)
16. [Known limits](#16-known-limits)
17. [Questions you should be able to answer](#17-questions-you-should-be-able-to-answer)

---

## 1. The project in one page

**Goal:** a warehouse robot that drives itself between shelves, avoids obstacles, remembers blocked aisles, and is measured on many missions, all in simulation with the same software a real robot would use.

**What exists now (new in this report in bold):**

| Piece | What it is |
|---|---|
| AMR-0, warehouse, EKF, SLAM map | From Report 1 |
| **Localization** | AMCL, a particle filter, finds the robot on the saved map. Error stays within about 11 cm and does not grow |
| **Navigation** | Nav2: route planner, path-following controller, costmaps, recovery behaviours. Through 1.2 m aisles with no contact: 10/10 goals with a 15 cm goal tolerance, 9/10 with 6 cm |
| **Missions** | 42 named stations generated from the world script, 10 missions. 42/42 stops on the first try |
| **Docker and CI** | One command builds the project and runs every unit test; one more runs a mission with no screen |
| **Custom C++ Nav2 plugin** | A costmap layer that remembers blocked aisles through costmap clears. Return trips 16% faster over 25 paired scenarios (50 runs) |
| **Camera check** | The mast camera reads an ArUco label at every shelf and reports a wrong shelf |
| **Evaluation** | 150 trips measured against ground truth, with charts, raw logs and every path |
| **Footage** | Top-down and RViz recordings of every stage, a 60-second highlight reel |

**Pipeline in one sentence:** the saved map and each laser scan tell AMCL where the robot is → a mission names the next station → Nav2 plans a route on a costmap (saved map + live laser + remembered blockages) → a controller follows it, smoothed and safety-checked → at a shelf, the camera confirms the label → every stop is logged.

![AMR-0 running missions, seen from above](../media/amr0_missions.gif)

One-minute tour of every stage: `media/amr0_highlights_60s.mp4`.

---

## 2. What changed since Report 1

| Area | Change |
|---|---|
| New package `amr_mission` (Python) | Mission runner, label check, stations and missions, a launch file that runs everything |
| New package `amr_costmap_plugins` (C++) | The blocked-aisle memory layer and its gtests |
| `amr_navigation` | `localization.launch.py`, `navigation.launch.py`, `nav2_params.yaml`, `blocked_memory.yaml`, `navigation.rviz`, config tests |
| `amr_gazebo` / `amr_description` | Mast camera (sensor, frame, lazy bridge); ArUco labels on every shelf face |
| `design/` | `build_markers.py` (ArUco images); `build_warehouse.py` now also writes `shelves.yaml` and places labels |
| `tools/` | Ground-truth helpers (`sim_tools.py`, `geometry.py`), test scripts, the evaluation and analysis, filming tools |
| `docker/`, `.github/workflows/ci.yml` | Container image and CI workflow |
| `docs/results/` | One page per stage with raw CSVs |
| `media/` | Preview clips per stage, highlight reel. Full-length footage in `media/footage/` (not in git) |

**Git history** (local only, not pushed):

| Commit | Stage |
|---|---|
| `09722d1` | Stage 3: AMCL localization |
| `ec9f705` | Stage 4: Nav2 navigation |
| `9fdd1ee` | Stage 5: missions, README (**tag `v0.1`**) |
| `3415683` | First version of the blocked-aisle layer |
| `01d3d84` | Stage 6: Docker and CI |
| `f8ee3f4` | Stage 8: camera check |
| `d6acff5` | Stage 7: improved layer, evaluated |
| `929132e` | Stage 9: evaluation, highlight reel, final README (**tag `v1.0`**) |
| `ce01239` | Report 2 |
| (tag `v1.1`) | Fixes after the evaluation: phantom learning, occlusion, local static layer, forget on retry; evaluation rerun; future plan |

Stage 8 was committed before Stage 7 finished, because the Stage 7 evaluation needed long simulation runs and Stage 8 could be built meanwhile.

---

## 3. Project map (diagrams)

### 3.1 What runs during a mission

```mermaid
flowchart LR
  subgraph SIM["Gazebo (amr_gazebo)"]
    LZ["laser /scan"]
    IMU["IMU /imu"]
    WH["wheels /odom"]
    CAM["camera /camera/image<br/>(lazy)"]
  end
  EKF["EKF<br/>odom → base_footprint"]
  MAP["map_server<br/>/map"]
  AMCL["AMCL<br/>map → odom"]
  subgraph NAV2["Nav2"]
    BT["bt_navigator<br/>(behaviour tree)"]
    PL["planner_server<br/>NavFn + global costmap"]
    CT["controller_server<br/>RPP + local costmap"]
    BH["behavior_server<br/>spin, back up, wait"]
    VS["velocity_smoother"]
    CM["collision_monitor"]
  end
  MR["mission_runner<br/>(amr_mission)"]
  MC["marker_check<br/>(OpenCV ArUco)"]
  DD["diff_drive_controller"]

  WH --> EKF
  IMU --> EKF
  LZ --> AMCL
  MAP --> AMCL
  MAP --> PL
  LZ --> PL
  LZ --> CT
  LZ --> CM
  MR -- "NavigateToPose" --> BT
  BT --> PL
  BT --> CT
  BT --> BH
  CT -- cmd_vel_nav --> VS
  BH -- cmd_vel_nav --> VS
  VS -- cmd_vel_smoothed --> CM
  CM -- cmd_vel --> DD
  CAM --> MC
  MC --> MR
```

### 3.2 The costmap stack

```mermaid
flowchart TB
  S["static_layer<br/>saved map: walls and racks"] --> O["obstacle_layer<br/>live laser hits, cleared by ray tracing"]
  O --> B["blocked_aisle_layer (custom, memory:=true)<br/>unexpected obstacles, remembered"]
  B --> I["inflation_layer<br/>cost falls off with distance from anything solid"]
  I --> P["NavFn route planner"]
```

### 3.3 Start-up order

```mermaid
flowchart LR
  A["sim.launch.py<br/>Gazebo, bridges, EKF"] --> B["localization.launch.py<br/>map_server, AMCL"]
  B --> C["navigation.launch.py<br/>8 Nav2 servers"]
  C --> D["mission.launch.py<br/>mission_runner"]
```

Each launch file includes the one before it, so `mission.launch.py` starts everything.

---

## 4. How everything was tested

**The rule:** every number is measured against **ground truth**, never against what the robot believes. A robot that thinks it is in the right place can still be 20 cm off.

| Truth source | How it is read | Used for |
|---|---|---|
| Robot's true pose | Gazebo's own pose stream (`gz topic -e`), parsed by `TruthStream` in `tools/sim_tools.py` | Stop error, path drawn, distance driven |
| True geometry | Solid boxes read from `warehouse.sdf` by `tools/geometry.py` | Smallest real gap between the robot's outline and anything solid |

**`clearance()`** puts AMR-0's real outline (body plus forks, from the URDF) at the true pose and measures the shortest distance to every rack and wall box. A gap of 0 means contact.

**Hidden test environment.** Test runs must not disturb anything else on the laptop (other ROS projects in particular). Every run used:

| Setting | Effect |
|---|---|
| `ROS_DOMAIN_ID=77` | ROS traffic in its own numbered channel |
| `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | ROS never looks beyond this computer |
| `GZ_PARTITION=amr_test`, `GZ_IP=127.0.0.1` | Gazebo traffic kept separate and local |
| `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` | Cyclone DDS (see problem 9 in section 13) |
| `Xvfb :87`, `DISPLAY=:87` | A virtual screen, so RViz and cameras render without a window |

A clean-up script before and after each run stopped only processes carrying these settings.

**Unit tests** (`colcon test`): 28 results, all passing. Section 8 lists them.

---

## 5. Stage 3: knowing where it is on the map (AMCL)

### The problem

The EKF from Report 1 gives a smooth estimate of movement, but it drifts and never corrects itself. After a wheel slip it stayed over 1 m wrong for good. To drive to a shelf, the robot needs its position **on the map**, with an error that does not grow.

### Concept: the particle filter

**AMCL** (Adaptive Monte Carlo Localization) keeps hundreds or thousands of guesses of where the robot might be. Each guess is a **particle**: a position and heading. It repeats three steps:

1. **Move.** When the robot moves, every particle moves the same amount, plus random noise. The noise reflects how unsure odometry is.
2. **Weigh.** Each particle asks: "if the robot were here, would the laser scan match the map?" Good matches get high weight.
3. **Resample.** Draw a new set of particles, favouring the heavy ones. Wrong guesses die out; right ones multiply.

The cloud starts spread out and collapses onto the true position. Its centre is the estimate.

**Why particles and not a Kalman filter?** A Kalman filter holds a single bell curve: one best guess. A lost robot in a warehouse with three identical aisles has **several** plausible positions at once. Particles can hold all of them until the scans rule all but one out.

**What AMCL publishes:** the `map → odom` transform. Together with the EKF's `odom → base_footprint`, that places the robot on the map. The EKF stays smooth for the controller; AMCL corrects drift slowly in the background. Only one node may publish `map → odom`, so **AMCL and SLAM never run together**.

### Concept: the likelihood field

To weigh a particle quickly, AMCL precomputes for every map cell the distance to the nearest wall. A laser beam ending 2 cm from a wall scores well; one ending 80 cm from anything scores badly. `sigma_hit: 0.2` sets how quickly the score falls off. `z_hit` and `z_rand` (0.5 each) mix in a chance that a beam hit something not on the map, such as a person, so one odd beam can't kill a good particle.

### Concept: KLD sampling and recovery

- **KLD sampling** adapts the number of particles. When the cloud is spread out (lost), it uses up to `max_particles`; once it has collapsed, a few hundred are enough. `pf_err` and `pf_z` set how closely the particles must represent the true spread.
- **Recovery.** AMCL tracks two running averages of how well scans match: a fast one and a slow one. If the fast one drops well below the slow one, matches have suddenly got worse, so the robot is probably lost. It then injects random particles across the map, with probability `1 − fast/slow`. `recovery_alpha_slow/fast` set the two averaging rates; Nav2's defaults (0, 0) turn this off.

### Settings: `amcl` in `config/nav2_params.yaml`

| Setting | Default | AMR-0 | Why |
|---|---|---|---|
| `robot_model_type` | | `DifferentialMotionModel` | It drives like a wheelchair, not sideways |
| `alpha1`–`alpha4` | 0.2 | 0.1 | Odometry noise. The EKF is good, so trust it more (alpha5 is only used by sideways-moving robots) |
| `laser_max_range` | 100 | 12 | The real sensor's range |
| `max_beams` | 60 | 60 | 236° ÷ 60 = one beam every 4°; enough, and fast |
| `max_particles` | 2000 | 5000 | Enough to cover the whole map when lost |
| `min_particles` | 500 | 500 | |
| `recovery_alpha_slow/fast` | 0 / 0 | 0.001 / 0.1 | Lets a lost robot find itself |
| `update_min_d` | 0.25 | 0.2 | Update after 20 cm of driving |
| `set_initial_pose` | false | true, (0, 0, 0) | The robot always starts at the map origin |

`localization.launch.py` starts the simulator, `map_server` (serves `warehouse.yaml`), AMCL, a lifecycle manager for both, and RViz.

### Concept: lifecycle nodes

Nav2 nodes don't start working the moment they launch. They are **lifecycle nodes**: they start *unconfigured*, then are *configured* (read parameters, allocate memory) and *activated* (start publishing), in order, by a **lifecycle manager**. This guarantees, for example, that the map exists before AMCL needs it. The manager talks to each node through ROS **services**, which matters for problem 9 in section 13.

### Results (`tools/tests/localization_test.py`)

| Test | Result |
|---|---|
| Lap of every aisle, 13 checkpoints, two runs | Worst error **11.2 cm / 9.3 cm**, heading within 2.7° |
| Wheels spin 4 s against a wall | Right after: AMCL 90–103 cm off, EKF 110–119 cm. After 2 m more driving: AMCL **4–9 cm**; the EKF stays ~110 cm off for good |
| Kidnapped: dropped in aisle A1 and told it is lost | 2000 particles: **failed**, settled 2.5 m off in the wrong aisle. 5000 particles: found itself after 4.7 m and 11 m of driving, then stayed within 1–9 cm |

**Honest reading:**
- In clean driving AMCL is *less* precise than the EKF (about 5 cm vs 1 cm), because it can only be as good as the map, whose walls are 3–9 cm off. Its value is that its error **doesn't grow**.
- **Perceptual aliasing** again: the middle of every aisle looks the same, so a lost robot first locks onto a look-alike aisle. It only becomes sure near distinctive places: the gap in rack B, the office, the roller door.

Footage: `media/03_lost_robot_side_by_side_2x.mp4`.

---

## 6. Stage 4: driving itself (Nav2)

### Concept: what Nav2 is made of

Nav2 is a set of servers, each doing one job, coordinated by a behaviour tree:

| Server | Job | Plugin used here |
|---|---|---|
| `planner_server` | Plans the whole route on the **global costmap** | NavFn (Dijkstra) |
| `controller_server` | Follows the route, about 20 times a second, on the **local costmap** | Regulated Pure Pursuit |
| `smoother_server` | Smooths a path if asked | Simple smoother |
| `behavior_server` | Recovery moves: spin, back up, drive straight, wait | Nav2's standard ones |
| `bt_navigator` | Runs the **behaviour tree** that decides what to do next | Nav2's default tree |
| `velocity_smoother` | Limits acceleration on the commands | |
| `collision_monitor` | Last safety check before the wheels | |
| `waypoint_follower` | Visits a list of points | Not used by missions (they send one goal at a time) |

### Concept: actions

A goal like "drive to shelf A-2S" takes a minute. ROS **actions** are made for that: the client sends a goal, gets **feedback** while it runs (distance left, number of recoveries), can cancel it, and finally gets a **result**. `NavigateToPose` is the action the mission runner uses. `BasicNavigator` (from `nav2_simple_commander`) is a Python wrapper around it.

### Concept: behaviour trees

The `bt_navigator` runs a **behaviour tree**: a tree of small steps, ticked many times a second. Nav2's default tree is, simplified:

```
Recovery loop (up to 6 retries):
    Plan a path (again every second), then follow it.
    If that fails: clear the costmaps, spin, wait, back up, and try again.
```

It reads like a flowchart but restarts cleanly from any point. "Recoveries" in the results are passes through the bottom branch.

### Concept: costmaps

A **costmap** is a grid (5 cm cells here) where each cell holds a number from 0 to 255:

| Value | Meaning |
|---|---|
| 0 | Free |
| 1–252 | Allowed, but the higher the less wanted |
| 253 | *Inscribed*: the robot's centre here means part of it certainly touches something |
| 254 | *Lethal*: an obstacle is in this cell |
| 255 | Unknown |

It is built in **layers**, each adding to the grid in turn (diagram 3.2):
- **static layer**: the saved map.
- **obstacle layer**: live laser hits. Each beam also **clears** the cells it passed through (ray tracing), so moved obstacles disappear.
- **inflation layer**: spreads cost outwards from everything solid, so routes keep a distance:

  *cost = 252 · e<sup>−k·(d − r<sub>inscribed</sub>)</sup>*, for distances *d* between the inscribed radius and `inflation_radius`.

  *k* is `cost_scaling_factor`. A smaller *k* means cost falls off more slowly, so routes keep further from walls.

There are two costmaps:

| | Global | Local |
|---|---|---|
| Used by | Planner | Controller |
| Frame | `map` | `odom` (smooth, moves with the robot) |
| Size | Whole warehouse | 4 × 4 m window round the robot |
| Layers | static, obstacle, inflation | obstacle, inflation |
| Inflation | radius 0.9 m, k = 3.0 | radius 0.6 m, k = 3.5 |
| Updates | 1 Hz | 5 Hz |

The local costmap uses a 2D obstacle layer instead of Nav2's default 3D voxel layer: a 2D laser gives no height information to store.

### The footprint

Nav2 needs the robot's outline. A circle is simplest, but a circle big enough to cover the forks (0.52 m radius) would not fit through aisle A3. So the footprint is the **real outline**, as a polygon:

```
[[0.37, 0.245], [0.37, -0.245], [-0.17, -0.245], [-0.17, -0.13],
 [-0.52, -0.13], [-0.52, 0.13], [-0.17, 0.13], [-0.17, 0.245]]
```

That is the body (front 0.37 m, 0.49 m wide) and the fork pair behind it (to −0.52 m, 0.26 m wide), each about 2 cm larger than the true collision shape. A unit test checks the footprint always covers the real outline.

### Concept: the route planner (NavFn)

NavFn spreads a "wave" outwards from the goal across the costmap, like ripples in water, and each cell records how expensive it is to reach the goal from there. The route then runs downhill from the robot. Each cell's step price is *50 + 0.8 × its cost*, so a cell of cost 200 counts as about 4 free cells. Lethal cells (254) block it; inscribed cells (253) are expensive but allowed.

- **Dijkstra** (used here) spreads the wave evenly in all directions until it reaches the robot.
- **A\*** aims the wave at the robot. It is faster on big maps, but in NavFn it can fail when the robot starts in a high-cost spot (problem 4 in section 13).

`allow_unknown: false`: never plan through unmapped space.

### Concept: the controller (Regulated Pure Pursuit)

**Pure pursuit** picks a point on the path a fixed distance ahead (the **lookahead**, 0.3–0.9 m here, longer at higher speed) and drives the arc that reaches it. It is like steering a car by looking a few metres ahead. **Regulated** adds three slow-downs: in tight turns, near obstacles, and when approaching the goal (to 5 cm/s for the last 0.6 m). `use_rotate_to_heading` turns on the spot first, rather than swinging the forks wide in an aisle.

Speeds: up to 0.5 m/s forward, never backwards (`allow_reversing: false`).

### Concept: the command chain

The controller's speed commands reach the wheels through two filters:

```
controller → cmd_vel_nav → velocity_smoother → cmd_vel_smoothed → collision_monitor → cmd_vel → wheels
```

- **velocity_smoother**: limits acceleration (1.0 m/s², 3.0 rad/s²) so the robot doesn't jerk.
- **collision_monitor**: projects the footprint 1.2 s ahead along the current command; if laser points fall inside, it slows the robot so it would stop in time. It is independent of the planner: a last line of defence.

All four nodes that send velocity have `enable_stamped_cmd_vel: true`: Jazzy's wheel controller expects time-stamped commands, and a unit test checks this.

### Concept: goal and progress checkers

- **Goal checker** decides "arrived": within 6 cm and about 6° (0.10 rad). Nav2's default is 25 cm. Forks must line up with a shelf.
- **Progress checker** decides "stuck": less than 0.5 m of movement in 10 s triggers a recovery.

### The launch file

`navigation.launch.py` includes `localization.launch.py` and adds the eight Nav2 servers and their lifecycle manager. It is written by hand rather than using `nav2_bringup`, so each server and remapping is visible. With `memory:=true` it gives the planner one extra parameter file (Stage 7).

### Results (`tools/tests/nav_goals_test.py`)

Ten goals in a row covering both ends of aisles A1 and A2, the gap in rack B, narrow aisle A3, the south lane, a charger, an inbound bay, an outbound bay and home.

| Run | Goal tolerance | Reached | Smallest gap | True stop error |
|---|---|---|---|---|
| 1 | 15 cm | **10/10** | 8.7 cm | 10.3–22.1 cm |
| 2 (filmed) | 6 cm | 9/10 | 10.4 cm | **1.7–13.4 cm** |

No contact in either run. Average speed about 0.33 m/s including turns.

**What was learned:**
1. **Stopping accuracy was set by the goal tolerance, not by localization.** At 15 cm the robot declared "arrived" on entering the circle. At 6 cm it creeps in; what is left is AMCL's own error.
2. **The failed goal was the laptop, not the navigation.** See problem 3 in section 13.
3. **The south lane is the hardest place**: 1.4 m wide, wall on one side, rack posts on the other, and the robot is 0.87 m long. Both runs' smallest gaps and most recoveries were there.

Footage: `media/04_navigation_side_by_side_3x.mp4` (RViz beside the top view).

---

## 7. Stage 5: missions

### Stations are generated, not typed

`design/build_warehouse.py` already knows where every shelf is, because it builds them. It now also writes `src/amr_mission/config/shelves.yaml`: 42 stations (shelf faces, three inbound bays, three outbound bays, two chargers, home). A station can never drift away from its shelf, because both come from the same numbers.

At a shelf the robot parks **with its back to the shelf** (forks and camera face it), centre 0.75 m from the shelf face. Names read `<rack>-<bay><face>`: `B-3S` is rack B, bay 3, south face.

Aisle A3 has no shelf stations: at 1.2 m wide, turning round in it would leave about 10 cm each side.

### The mission runner (`amr_mission/mission_runner.py`)

`config/missions.yaml` lists 10 missions, for example `restock_A: [IN-1, A-2S, A-5S, home]`.

For each stop it:
1. Sends a `NavigateToPose` goal and watches the feedback (recoveries) with a 180 s limit.
2. If it fails: **clears the costmaps** (an obstacle may have moved) and tries once more. If that fails too, it logs the stop as failed and **carries on** with the mission: one blocked shelf shouldn't cancel the rest.
3. Optionally runs a check at the stop (the camera, Stage 8).
4. Writes one CSV row: result, attempts, time, distance driven (from the EKF), stop error and heading error (from AMCL, as a real robot would; ground truth is measured separately), recoveries, notes.

`mission.launch.py` runs everything with one command. `stop_when_done:=true` shuts the whole launch down when the runner exits: needed for Docker (Stage 6).

A unit test checks that every mission names real stations and that the robot's outline at every station clears racks and walls by more than 8 cm.

### Results: all 10 missions, one filmed run

**42 of 42 stops reached, all on the first attempt.** 300 m in 15.4 minutes. Median stop error (AMCL) 5.7 cm.

| Mission | Stops | Distance | Time | Recoveries |
|---|---|---|---|---|
| restock_A | 4/4 | 22.6 m | 70 s | 3 |
| restock_B | 4/4 | 21.3 m | 70 s | 1 |
| pick_to_out | 5/5 | 40.0 m | 112 s | 0 |
| long_haul | 5/5 | 36.4 m | 105 s | 0 |
| cross_aisle | 4/4 | 19.0 m | 70 s | 2 |
| charge | 1/1 | 3.6 m | 11 s | 0 |
| south_run | 4/4 | 27.8 m | 94 s | 4 |
| shelf_tour | 5/5 | 35.1 m | 122 s | 4 |
| out_and_back | 4/4 | 54.2 m | 152 s | **21** |
| full_loop | 6/6 | 39.5 m | 118 s | 0 |

The 21 recoveries in `out_and_back` led to the planner fix (problem 4 in section 13): afterwards, recoveries on the same stops fell from 28 to 3.

This was tagged **`v0.1`**, with a README, a GIF and the results table.

Footage: `media/05_missions_side_by_side_8x.mp4`, `media/amr0_missions.gif`.

---

## 8. Stage 6: Docker and CI

### Concept: containers

A **Docker image** is a frozen copy of an operating system with the project and everything it needs installed. Anyone runs it the same way on any Linux, Mac or Windows machine, without installing ROS. Images are built in **layers**, one per instruction, and Docker reuses layers that haven't changed.

### `docker/Dockerfile`

1. Start from `ros:jazzy-ros-base` (Ubuntu 24.04 with ROS 2 Jazzy).
2. Copy **only the `package.xml` files**, then run `rosdep install`, which reads them and installs every dependency. Because the code isn't copied yet, editing code doesn't invalidate this slow layer.
3. Copy the code, `colcon build`, `colcon test`, `colcon test-result`. **The image build fails if any unit test fails.**
4. Default command: run mission `restock_A` headless and exit.

Gazebo renders the laser in software (Mesa), so no GPU or screen is needed. Image size 5.9 GB.

```bash
docker build -f docker/Dockerfile -t amr0 .
docker run --rm amr0
```

**Checked:** the build passed its tests, and `docker run` completed restock_A (4/4 stops) and exited by itself.

### Concept: continuous integration (CI)

**CI** runs the build and tests automatically on every push, on GitHub's computers. A broken change shows a red cross before anyone merges it. `.github/workflows/ci.yml` runs the same steps as the Dockerfile in a `ros:jazzy-ros-base` container. The full simulation is not run there: GitHub's runners have no GPU and a mission takes minutes.

**Not yet run on GitHub:** the repository hasn't been pushed.

### The unit tests (28 results)

`colcon test-result` counts 25 tests plus one wrapper entry for each of the three CMake packages.

| Package | Tests | What they protect |
|---|---|---|
| amr_gazebo | 4 | Wheel size and spacing match the controller; both wheels driven; laser resolution; the EKF (not the controller) owns the odom transform |
| amr_navigation | 5 | Every footprint covers the real outline; stamped velocity on all four nodes; Nav2 uses the fused odometry; the map covers the warehouse; SLAM loop search can't jump between aisles |
| amr_mission | 3 | Missions name real stations; every station clears racks by more than 8 cm; every shelf has its own label |
| amr_costmap_plugins | 13 | The memory maths (section 9) |

A from-scratch `docker build --no-cache` on 23 Dec ran all 28 and passed.

---

## 9. Stage 7: the custom C++ costmap layer

This is the part of the project that goes beyond configuring existing software.

### The problem

Nav2 forgets. When the robot finds an aisle blocked (say, a pallet left in the way), the obstacle stays in its costmap only until the costmaps are cleared. They are cleared often: Nav2's own recovery behaviours do it, and so do many deployments, routinely, to get rid of stale obstacles. The next time a route through that aisle is shortest, the robot drives back towards the pallet, sees it again and turns round, wasting time on every trip.

### Concept: costmap plugins

Each costmap layer is a **plugin**: a C++ class loaded at run time by name, through `pluginlib`. Nav2 doesn't need to be recompiled; the YAML file names the class (`amr_costmap_plugins::BlockedAisleLayer`) and `plugins.xml` tells `pluginlib` which library contains it.

A layer implements two main methods, called on every costmap update:

| Method | Job |
|---|---|
| `updateBounds(robot pose, &min_x, &min_y, &max_x, &max_y)` | Say which area this layer wants to change. Nav2 only redraws that area |
| `updateCosts(grid, i0, j0, i1, j1)` | Write costs into the grid within that window |

Layers run in order, so a layer sees everything the layers below it wrote. Two more matter here:
- `reset()`: called by "clear costmap". Most layers wipe themselves.
- `isClearable()`: whether clearing applies at all.

### The design

**Two parts**, so the hard logic can be tested without ROS:

| File | What it is |
|---|---|
| `blocked_memory.{hpp,cpp}` | `BlockedMemory`: plain C++ (no ROS). Stores blocked spots, ages them, says what cost each point has |
| `blocked_aisle_layer.{hpp,cpp}` | `BlockedAisleLayer`: the Nav2 plugin. Reads the costmap and saved map, feeds the memory, paints it back |

**Where it sits:** in the global costmap only, after the obstacle layer and before inflation (diagram 3.2). After the obstacle layer, so it can see live laser hits; before inflation, so its blockages are inflated like any other obstacle.

**The memory** stores spots in 0.25 m cells (coarser than the 5 cm costmap, so it stays small). Each cell holds how many updates it was seen in, when it was last seen, and how many updates it has been seen empty.

**Every update (1 Hz), the layer does three things in order:**

**1. Learn.** Every laser point that the layers below call lethal, where the saved map is free, is an *unexpected* obstacle. Four safeguards decide whether it goes into the memory:
- **Close enough** (`learn_range: 4.0`): only points within 4 m of the robot count. Far beams graze racks at shallow angles and land in the wrong cell.
- **A solid cluster** (`min_points: 3`): a memory cell is learned only if at least 3 unexpected points fall in it in one update. A crate face gives dozens per cell; a stray hit gives one.
- **Several sightings** (`min_hits: 3`): that has to happen in 3 separate updates.
- **20 cm margin** (`map_margin`): "free on the saved map" means free for 20 cm all round. AMCL's few centimetres of error make walls appear slightly shifted; without the margin, every wall edge would be remembered.

**2. Unlearn.** A remembered spot counts as **seen free** when all of these hold:
- it is within 3 m (`clear_range`) and in front of the laser (within ±1.9 rad; the laser sees ±2.06),
- no rack or wall lies between it and the robot on the saved map, and nothing solid lies between them in the live costmap (the layer walks the line between them). Without the live check, the robot standing behind a crate "saw" the crate's own far side as free, through the crate, and forgot it,
- nothing in the costmap there is lethal now,
- it lies inside this update's window (outside it, the grid is stale).

After 3 such updates (`clear_after`), the spot is forgotten: the pallet was moved. A new sighting resets the count. This step runs before step 3, because step 3 paints the memory onto the grid and would hide what is really there.

**3. Paint.** For each remembered cell, with *strength s = e<sup>−age/600 s</sup>* (age = time since last seen):
- **The blockage itself** (within 0.35 m, `core_radius`) is **lethal** while *s ≥ 0.5*: for 600 × ln 2 ≈ **7 minutes** after it was last seen.
- **Around it,** out to 1 m (`radius`), a cost of *200 × s × falloff*: full strength to 0.5 m, falling linearly to 0 at 1 m. 1 m on each side spans a 1.8 m aisle.
- After 7 minutes it is only expensive, and it fades over about an hour (it is dropped once its cost would round below 1).
- It never lowers a cost another layer set.

**Surviving a clear:** `reset()` keeps the memory, and `isClearable()` returns false. A ROS service, `/global_costmap/blocked_aisle_layer/forget`, wipes it on request (the evaluation uses this between scenarios).

**Settings:** `src/amr_navigation/config/blocked_memory.yaml`, loaded with `navigation.launch.py memory:=true`.

**`updateBounds` detail:** it reports the area covered by the memory now **plus** the area it painted last time. Without the second part, a forgotten blockage would never be repainted as free.

### The tests (gtest, 13)

`test/test_blocked_memory.cpp`, testing `BlockedMemory` alone:

| Test | Checks |
|---|---|
| OneSightingIsNotEnough | One update gives no cost |
| TwoUpdatesConfirmAtFullCost | Two updates give full cost (200) |
| NeverReachesLethal | The spread cost stays below 253, whatever `max_cost` is set to |
| FadesExponentiallyWithTime | After 600 s, cost is 37% (1/e) |
| SeeingItAgainRefreshesTheMemory | A new sighting resets the age |
| SpreadsRoundTheCellAndStops | Full to 0.5 m, falls off, 0 beyond 1 m |
| PruneDropsFadedAndStaleCells | Faded cells, and single sightings older than a minute, are removed |
| ForgetClearsEverything | The forget call works |
| FreshBlockageIsBlockedThenOnlyExpensive | Lethal core for 7 minutes, then not |
| ForgottenAfterBeingSeenFreeThreeTimes | The unlearning rule |
| SightingInBetweenResetsTheFreeCount | A sighting restarts the count |
| ScatteredHitsAreIgnored | Single points spread over many cells teach it nothing |
| SolidObstacleIsLearned | A line of points (a crate face) is learned and blocks |

### The test scenario

A crate (0.5 × 1.8 m, the full aisle width) is placed across aisle A1 or A2, between the aisle's first shelf and the gap in rack B. Then:

1. home → **W**, the first shelf in that aisle, just past the crate (the robot sees it)
2. W → an outbound bay at the far east end (the robot goes round)
3. **the costmaps are cleared**
4. outbound bay → W again. From the east, the short way is straight through the blocked aisle, and the crate is out of sight round corners.

Trip 4 is the one that shows whether the robot remembers. `tools/eval/blocked_aisle_eval.py` runs it, spawning and removing the crate through Gazebo and measuring with ground truth.

### First version, and why it was changed

Report 1's plan said the remembered cost should stay **below lethal**, so that a wrong memory could never trap the robot. That version was built (commit `3415683`) and tested on four scenarios:

| Return trip | Stock Nav2 | First version |
|---|---|---|
| Time | 50–55 s | **54–60 s** |
| Distance | 20.2–23.0 m | 20–21 m |

It was no better. The robot still started down the blocked aisle and turned off only at the gap. The reason is the planner's arithmetic: NavFn prices a cell at *50 + 0.8 × cost*, so a cost-200 cell counts as about 4 free cells. Crossing the remembered patch therefore cost roughly the same as 4–5 m of extra floor, and the detour round was 3–5 m. The planner was close to indifferent, and often chose the aisle.

**A probe, to separate the layer from the driving.** `tools/tests/memory_probe.py` places the robot beside the crate, moves it to the far end, clears the costmaps and asks the planner for a route back, without driving:

| | Cost at the crate after the clear | Planned route |
|---|---|---|
| Stock Nav2 | 0 | 11.4 m, **through the crate** |
| First version | 77 | 12.7 m, round |

So the memory survived the clear, but in real driving the cost wasn't decisive. The improved version therefore makes the blockage **forbidden while fresh**, and adds the **unlearning** step, so that a wrong memory still can't trap the robot for long: it clears as soon as the robot looks at the spot and sees it empty.

The probe first gave nonsense values. Nav2 publishes the full costmap once and afterwards only the changed parts, and the probe read the stale full copy. The global costmap now has `always_send_full_costmap: true` (62 kB a second), which also keeps RViz exact.

### Demo: four scenarios, filmed (improved version)

| Scenario | Stock Nav2 | With the layer |
|---|---|---|
| 0, A2 blocked | 55.3 s, 20.2 m | 49.0 s, 20.2 m |
| 1, A1 blocked | 49.9 s, 21.0 m | 39.4 s, 16.4 m |
| 2, A1 blocked | 51.8 s, 22.1 m | 42.2 s, 17.4 m |
| 3, A1 blocked | 52.9 s, 23.0 m | 44.4 s, 18.3 m |

Stock Nav2 heads for the blocked aisle, sees the crate from the end of the aisle or from the gap in rack B, and turns round. With the layer the robot goes the right way from the start. The full evaluation is in section 11.

Footage: `media/07_blocked_aisle_memory_2x.mp4` (stock left, memory right, same return trip, from above).

---

## 10. Stage 8: checking the shelf with the camera

### Why

Navigation says "I am where I was told to go". That is only as good as the station list and the localization. A typo in the station file sends the robot confidently to the wrong shelf, and nothing in Nav2 can notice. A warehouse robot should check before it picks anything up.

### Concept: ArUco markers

An **ArUco marker** is a square black-and-white pattern, like a simple QR code, that encodes a number. The 4×4 dictionary used here (`DICT_4X4_50`) holds 50 numbers with patterns chosen to be very different from each other, so one is rarely mistaken for another. OpenCV finds the square outlines, reads the grid of cells inside, and looks the pattern up.

### The labels

- `design/build_markers.py` makes the marker images (`src/amr_gazebo/media/markers/`).
- `design/build_warehouse.py` puts one on every shelf face (16 cm square, centre 30 cm off the floor) and writes each station's marker number into `shelves.yaml`. The world and the station list come from the same script, so they can't disagree.

### The camera

| Property | Value | Why |
|---|---|---|
| Where | Housing on top of the mast (`camera_link`) | Already in the Blender design |
| Pointing | Backwards over the forks, 35° down | The robot parks with its back to the shelf, so the label is mid-picture |
| Resolution | 640 × 480, 5 frames/s, 70° wide | Enough to read a 16 cm marker at under 1 m; light on the laptop |
| Noise | Gaussian, σ 0.005 | Not perfectly clean |

**Lazy bridge.** Rendering a camera costs a lot of computing. In `sim.launch.py` the camera has its own `ros_gz_bridge` with `lazy: true`: it only subscribes to Gazebo's camera when a ROS node is listening. So Gazebo only renders it during a check.

### The check (`amr_mission/marker_check.py`)

`MarkerCheck.check(expected)`:
1. Subscribes to `camera/image` and collects 3 frames (8 s timeout), then unsubscribes so the camera stops rendering.
2. Converts each to greyscale and runs the ArUco detector. The union of numbers seen across the 3 frames counts.
3. Returns *confirmed* if the expected number is among them, otherwise *expected 13, saw [12]* (or *no image*).
4. With `--label-images DIR`, saves each frame with the verdict written on it.

**OpenCV versions.** OpenCV 4.7 replaced the ArUco functions with an `ArucoDetector` class. Ubuntu 24.04 ships 4.6. The code uses whichever exists, so it works on both.

The mission runner calls it at each shelf stop when started with `--check-labels`. A mismatch turns the stop's result into `WRONG_STATION`, and the mission carries on.

### Results

| Test | Result |
|---|---|
| Standing still at six shelves, both sides of the racks | 6/6 labels read, no other label in view |
| Driving missions (restock_A + cross_aisle) | 8/8 stops, **5/5 labels confirmed**, robot 2.9–9.8 cm from the station |
| Wrong shelf: B-3S's position edited one bay (1.3 m) west | Navigation reached it 3.6 cm from the (wrong) station and was satisfied. The camera: **`WRONG_STATION (expected label 13, saw [12])`**. The mission carried on and confirmed the next two shelves |

Without the camera, that stop would have been logged as a success.

![What the camera saw](../media/08_camera_checks.jpg)

Footage: `media/08_wrong_shelf_caught.mp4`.

---

## 11. Stage 9: evaluation, 50 scenarios

### The question

Does the memory layer make the robot better at its job, and does it make anything worse?

### Concept: a paired comparison

Each scenario is set by a **seed**, a number that fixes the random choices: which aisle is blocked (A1 or A2), where the crate goes (4 places), which shelf is the target, and which outbound bay the robot goes to between. The **same 25 seeds** are run with stock Nav2 and with the layer. Each scenario is therefore compared with itself, so differences come from the layer, not from easier scenarios in one group.

25 scenarios × 3 trips × 2 setups = **150 trips**, all measured against ground truth.

**Medians** are reported alongside means: one unusually long trip moves a mean but barely moves a median.

**Extra distance** = return trip distance − outbound trip distance. Both trips go round the same crate between the same two places, so a robot that remembers the crate drives about the same distance both ways. This measure doesn't depend on which shelf or bay a seed picked.

### Results

The evaluation was run twice. The first run (22 Dec) showed a 0.5 cm closest approach, which led to the fixes in the next subsection. Both setups were then run again (23 Dec). These are the second run's numbers:

| | Stock Nav2 | With memory layer |
|---|---|---|
| Trips reached (all legs) | 75/75 | 75/75 |
| **Median return trip time** | 52.3 s | **44.0 s** (−16%) |
| Mean return trip time | 53.9 s | 44.1 s (−18%) |
| **Median return trip distance** | 20.6 m | **17.4 m** |
| Median extra distance, return vs outbound | +4.7 m | +0.1 m |
| Return trips > 2 m longer than outbound | 19 of 25 | 6 of 25 |
| Recoveries on return trips | 23 | 5 |
| **Smallest gap to anything, all trips** | 5.7 cm | **15.3 cm** |
| Trips with contact | 0 | 0 |
| Median true stop error | 8.8 cm | 8.4 cm |

The first run, for comparison: 42.8 s vs 53.7 s (−20%), smallest gap 0.5 cm with the layer and 3.5 cm without.

![Return trip time per scenario](results/stage9/return_trip_time.png)

- **Faster in 20 of 25 scenarios**: by a median of 12 s with A1 blocked and 5 s with A2 blocked, and up to 46 s.
- **Slower in 5**, by 0.2–5.1 s. In four of them the crate was at x = 5.0, next to the gap in rack B. The shortest way round goes through that gap anyway, so both setups drove the same route (within 0.7 m) and there was nothing to save.
- With **A2 blocked** and the robot coming from the outbound bays, stock Nav2's laser sees the crate straight down the aisle almost at once, so there is little to forget. With **A1 blocked** the crate is hidden behind rack B until the robot is in the aisle.

![Paths, scenario 14](results/stage9/paths_seed14.png)

Scenario 14: stock Nav2 (blue) drives up to aisle A1, finds the crate, needs 21 recovery behaviours to turn round in the cross-gap (its 5.7 cm closest approach was there) and goes back. With the layer (orange) the robot goes along A2 straight away.

### The near-contact, and what it uncovered

The first run's closest approach, 0.5 cm, was in the memory run (scenario 23, outbound trip), at the entrance of narrow aisle A3. It was first put down to the controller cutting the corner. That was wrong, and checking it found two real bugs.

**What actually happened.** Replaying the robot's track with its heading showed it entering A3 and then **turning on the spot** inside the 1.2 m aisle. The planner's route had flipped to the other way round. The fork tips sweep a circle of radius 0.51 m; the rack was 0.51 m away, behind the robot, where the laser can't see.

**Why the route flipped.** The launch log showed the layer remembering 58 cells, later 77. The crate accounts for about 16. A small logger (every remembered cell the saved map says is free, with the robot's pose) showed where the rest came from: single stray laser hits. Beams grazing racks 3–6 m down an aisle, and the edges of objects the map had drawn slightly too small. Each was seen twice over a few seconds, which was all the old rule asked. These "phantom" blockages made the planner jump between routes.

**Two other suspects, ruled out by test:**
- *The robot pitching when it brakes*, tilting the laser into the floor: logged pitch stayed at 0.
- *The scan arriving late* relative to the robot's pose while it turns, smearing walls into free space: spinning on the spot at up to 1 rad/s produced no phantom cells.

**The second bug, found while fixing the first.** With the stricter learning rule, seed 0's memory dropped from 7 cells to 1 while the crate was still there. The robot, on the far side of the crate, "saw" the crate's hidden face as free, because the unlearning step checked only the saved map for things in the way, and the crate isn't on the saved map. Now the live costmap counts too.

**Fixes:**

| Fix | Where |
|---|---|
| Learn only clusters: ≥ 3 points in a cell in one update, within 4 m, in ≥ 3 updates | `blocked_memory.cpp` (`observeScan`), `blocked_aisle_layer.cpp`, `blocked_memory.yaml` |
| Anything solid in the live costmap blocks the view when unlearning | `blocked_aisle_layer.cpp` (`inClearView`) |
| The local costmap includes the saved map (a static layer), so the controller's check before turning on the spot knows about racks behind the robot | `nav2_params.yaml` |
| After a failed attempt the mission runner clears the costmaps **and** asks the layer to forget | `mission_runner.py` |

The local costmap change affects stock Nav2 too, so both setups were run again. In the second run the most cells remembered at once was 23.

### The layer's failure mode, tested

`tools/tests/stale_memory_test.py` sets up the worst case. A crate is put across aisle A1
exactly where the robot must stand to serve shelf A-3S. The robot looks at it from both
sides, so the memory covers the station. Then the robot is moved to outbound bay 1, the
crate is removed out of its sight, the costmaps are cleared, and the mission runner is
sent to A-3S (two attempts, as in normal missions).

| | Old runner (no forgetting) | New runner |
|---|---|---|
| Result | **FAILED** after 2 attempts, 37 s | **Reached A-3S** on attempt 2, 47 s |
| What happened | The planner found no path ("failed to create plan"), recovery behaviours ran, and clearing the costmaps didn't help, because the layer keeps its memory through a clear | Attempt 1 failed the same way; the runner cleared the costmaps **and the memory**; attempt 2 planned and drove there |
| Distance driven | 0.7 m (recovery moves only) | 8.4 m |

Without the fix the shelf would have stayed unreachable until the memory faded (about 7
minutes). The cost of the fix: if the crate really were still there, the robot would drive
to it, see it again and relearn it. That is the stock Nav2 behaviour, so forgetting never
does worse than having no layer.

This is handled by the mission runner, not inside Nav2: a goal sent straight from RViz still
waits for the memory to fade. A behaviour-tree node that calls the forget service is in the
[future plan](future-plan.md). One more thing the test showed: while the robot is being
teleported, the memory picks up extra cells (up to 55), most likely because the laser and
the robot's estimated position briefly disagree. Real driving has no teleports.

### Honest notes

- **The 6 memory trips more than 2 m longer than outbound** were A2-blocked scenarios, 2.1–3.0 m longer. The outbound and return trips took different ways round the same crate. Not the memory failing.
- **The gain fell from 20% to 16%** because the layer now learns less, and because the stock robot changed too.
- **Why the layer was a few seconds slower** in the four x = 5.0 scenarios was not investigated.

### Tools

| File | Job |
|---|---|
| `tools/eval/blocked_aisle_eval.py` | Runs scenarios, writes a CSV row per trip and every trip's path |
| `tools/eval/analyse.py` | Summary table, per-scenario chart, path pictures for the two biggest gains |
| `docs/results/stage9/` | Raw CSVs, paths, charts, summary |

Between scenarios the evaluation teleports the robot home, tells AMCL where it is, clears the costmaps and calls the layer's forget service, so no scenario inherits anything.

---

## 12. Filming: how the footage was made

Two views were recorded for every major stage, for the YouTube video.

| View | How |
|---|---|
| **Top-down** | `tools/film/cameras.py` adds a camera above the warehouse in Gazebo and saves each frame as a JPG, timed by **simulation** time, 15 frames a simulated second. If the laptop runs slower than real time, the video still plays at true speed. `tools/film/encode.sh` turns the frames into an MP4 |
| **RViz** (what the robot believes: map, laser, particles, costmaps, planned path) | RViz on the virtual screen, recorded by `ffmpeg` screen capture, then cropped to the 3D view |

The two are cut to the same moments by file time stamps and placed side by side. Preview clips (sped up) are committed in `media/`; full-length recordings are in `media/footage/` (337 MB, not in git).

| Clip | Shows |
|---|---|
| `02_mapping_side_by_side_4x.mp4` | SLAM building the map |
| `03_lost_robot_side_by_side_2x.mp4` | The kidnapped robot finding itself |
| `04_navigation_side_by_side_3x.mp4` | Ten goals |
| `05_missions_side_by_side_8x.mp4` | All ten missions |
| `07_blocked_aisle_memory_2x.mp4` | Stock vs memory, same return trip |
| `08_wrong_shelf_caught.mp4` | Wrong bay, and what the camera saw |
| `amr0_highlights_60s.mp4` | One minute through all stages, with titles |

---

## 13. Problems found and how they were fixed

| # | Symptom | Cause | Fix | Lesson |
|---|---|---|---|---|
| 1 | Kidnapped robot settled 2.5 m off, in the wrong aisle | 2000 particles were too thin to cover the map; aisles look alike | 5000 particles, and recovery (random particles when matches suddenly get worse) turned on | Size particle counts for the lost case, not the tracking case |
| 2 | Robot stopped 10–22 cm from goals | Goal tolerance 15 cm: "arrived" on entering the circle | 6 cm; true error became 2–13 cm | Check what limits accuracy before blaming localization |
| 3 | One goal aborted while the robot drove normally (filming) | Under load the planner fell to 1.4 updates/s; the behaviour tree waits only 20 ms for a server to accept a request | `default_server_timeout: 200` | A timeout tuned for a fast machine fails on a busy one |
| 4 | Planner failed 17 times in a row leaving an outbound bay; 21 recoveries in one mission | NavFn's A\* fails when the robot starts in high cost (here, close to the east wall) | Dijkstra (`use_astar: false`). Recoveries on the same stops: 28 → 3, planner errors 17 → 0 | Known failure modes of a library are worth searching for |
| 5 | Docker container never exited after the mission | Launch keeps running when one node exits | `stop_when_done:=true` shuts the launch down when the runner exits | |
| 6 | Memory layer no better than stock (first version) | A non-lethal cost is weighed against the detour; here they were about equal | Lethal while fresh, plus forgetting when seen empty | Check the consumer's arithmetic, not just the producer's |
| 7 | Probe read nonsense costmap values | Nav2 sends the full costmap once, then partial updates | `always_send_full_costmap: true` | |
| 8 | Two memory tests failed | `last_hit_update` started at −1, which clashed with an observation at time −1 in a test | Start at −infinity | Never use a real value as "never happened" |
| 9 | About 1 start in 5 hung at *"failed to send response … (timeout)"* | Fast DDS, ROS's default messaging layer, losing service replies. Most likely causes: shared-memory files left by killed processes, and heavy load | The test runs use Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`), installed in the `nav2-amr` box only. No hang since | Lifecycle start-up depends on services; the messaging layer is part of the system |
| 10 | First navigation runs failed to start | Two simulators running (leftovers) plus builds at the same time | Clean-up script before and after every run, stopping only test processes | |
| 11 | The "went into the blocked aisle" measure counted part of the legitimate detour | It measured any distance inside the aisle | Replaced with distance past the gap, and the return − outbound distance | Check that a metric measures what its name says |
| 12 | 0.5 cm closest approach at the A3 entrance (evaluation, first run) | Not corner-cutting: the layer learned 58–77 phantom cells from stray laser hits, the route flipped, and the robot turned on the spot in the aisle with a rack in the laser's blind spot | Learn only clusters (≥ 3 points per cell, within 4 m, in ≥ 3 updates); static layer in the local costmap. Closest approach 0.5 → 15.3 cm | Replay the track before naming a cause; a plausible story is not a diagnosis |
| 13 | Crate forgotten while it was still there | Unlearning checked only the saved map for things in the way, so the crate's hidden face looked free from behind | The live costmap also blocks the view | Test the forgetting rule from every side, not just the front |

---

## 14. All results in one place

| Stage | Measure | Result |
|---|---|---|
| 3 | Lap of every aisle, worst position error | 11.2 cm / 9.3 cm |
| 3 | Kidnapped robot | Found itself after 4.7–11 m (5000 particles) |
| 4 | Goals reached | 10/10 (unfilmed), 9/10 filmed (timeout, fixed) |
| 4 | True stop error | 1.7–13.4 cm |
| 4 | Smallest gap to anything | 8.7 cm; no contact |
| 5 | Mission stops | 42/42, all first attempt; 300 m in 15.4 min |
| 5 | Recoveries after the planner fix | 28 → 3 on the same stops |
| 6 | Docker | Builds with tests passing; runs a mission headless and exits |
| 7 | Planner probe after a clear | Stock routes through the crate; layer routes round |
| 8 | Labels | 6/6 standing, 5/5 driving; wrong shelf caught |
| 9 | Return trip after a clear | Median 44.0 s vs 52.3 s (−16%), 17.4 m vs 20.6 m; closest approach 15.3 cm |
| 9 | Trips reached, contacts | 150/150, 0 |
| — | Unit tests | 28 results, all passing |

Raw data for every stage: `docs/results/`.

---

## 15. How to build and run it

Inside the `nav2-amr` distrobox (`distrobox enter nav2-amr`), from the project folder:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch amr_navigation localization.launch.py              # AMCL only
ros2 launch amr_navigation navigation.launch.py                 # + Nav2; click "Nav2 Goal" in RViz
ros2 launch amr_navigation navigation.launch.py memory:=true    # + the blocked-aisle layer
ros2 launch amr_mission mission.launch.py mission:=restock_A    # a whole mission
ros2 launch amr_mission mission.launch.py mission:=all gui:=false

ros2 run amr_mission mission_runner --mission restock_A --check-labels --label-images checks/
ros2 service call /global_costmap/blocked_aisle_layer/forget std_srvs/srv/Empty

colcon test && colcon test-result --verbose
```

If start-up hangs at "failed to send response":

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

With Docker, no ROS install needed:

```bash
docker build -f docker/Dockerfile -t amr0 .
docker run --rm amr0
```

---

## 16. Known limits

- **Simulation only.** Flat floor, no people, perfect lighting, wheels that barely slip.
- **Turning on the spot in a narrow aisle is the tightest thing the robot does.** The fork tips sweep 0.51 m; the A3 aisle leaves 0.6 m each side. The controller now checks that turn against the saved map, but a moved rack it can't see would not be caught.
- **The layer's failure mode is handled by the mission runner, not by Nav2 itself.** A plain Nav2 goal sent from RViz still waits for the memory to fade. A custom behaviour-tree node that calls the forget service is in the [future plan](future-plan.md).
- **Only one kind of obstacle tested:** a crate across the whole aisle. A half-blocked aisle, or many small obstacles, were not.
- **Label check confirms which shelf, not alignment.** The marker's pose in the picture could also measure how well the forks line up.
- **Labels are clean.** Dirt, tears and glare were not tested.
- **CI has not run on GitHub,** because the repository hasn't been pushed.
- **Single robot.** Names and frames assume one AMR.

---

## 17. Questions you should be able to answer

**Why AMCL instead of keeping SLAM running?**
The map is known and fixed. SLAM keeps changing the map and costs more; AMCL only finds the robot on a fixed map. Both publish `map → odom`, so only one may run.

**Why a particle filter instead of a Kalman filter for localization?**
A lost robot can be in several places at once (identical aisles). A Kalman filter holds one bell curve; particles can hold many guesses until scans rule them out.

**Why did 2000 particles fail the kidnap test and 5000 succeed?**
When lost, particles have to cover the whole map. With 2000 the right aisle had too few, and the filter settled on a look-alike. More particles plus random injection gave the true position a chance to win.

**AMCL was less precise than the EKF in clean driving. Why use it?**
Its error doesn't grow. The EKF's does, forever, and jumps after a slip.

**What is a costmap, and why are there two?**
A grid of how undesirable each spot is. The global one covers the map for planning; the local one is a small window in the smooth `odom` frame for the controller, updated faster.

**What do 253 and 254 mean?**
254: an obstacle is in the cell. 253: the robot's centre here means part of it definitely touches something.

**Why a polygon footprint and not a circle?**
The forks make the robot long. A circle covering them wouldn't fit through the 1.2 m aisle.

**Why Regulated Pure Pursuit?**
Simple, predictable, light on the CPU, and it slows itself in tight places. It is Nav2's usual choice for a differential-drive robot.

**What happens between the controller and the wheels?**
A velocity smoother limits acceleration, then a collision monitor projects the footprint 1.2 s ahead and slows the robot if the laser sees something in the way.

**Why Dijkstra over A\*?**
NavFn's A\* failed repeatedly when the robot started close to a wall. Dijkstra had no such failures, and on a 15 × 10 m map its extra search costs nothing noticeable.

**What is a behaviour tree, and what is a recovery?**
A tree of small steps that decides what Nav2 does next. When planning or following fails, the tree clears costmaps, spins, waits or backs up, then retries. Each pass is a recovery.

**What is a lifecycle node?**
A node that starts unconfigured and is configured and activated in order by a manager, so dependencies are ready first.

**How does your costmap layer decide something is a blockage?**
It is lethal in the layers below, the saved map is free there with a 20 cm margin, and at least 3 points of it fell in one 25 cm cell, within 4 m of the robot, in 3 separate updates. Single stray hits are ignored.

**Why did the first version fail?**
Its cost was below lethal. NavFn prices a cost-200 cell at about 4 free cells, so crossing the patch cost about as much as the 3–5 m detour, and the planner often went through.

**Making it lethal could trap the robot. How is that handled?**
Lethal only for 7 minutes after it was last seen, and forgotten as soon as the robot looks at the spot from within 3 m, with a clear line of sight, and sees it empty three times. A service can also wipe it.

**Why separate `BlockedMemory` from the layer?**
So the logic is plain C++ and can be unit-tested without starting ROS or Nav2.

**Why does `updateBounds` include the area painted last time?**
Nav2 only redraws the area a layer reports. Without it, a forgotten blockage would never be redrawn as free.

**Why does the layer run before inflation?**
So remembered blockages are inflated like any obstacle and the robot keeps a distance from them.

**How do you know the 16% isn't luck?**
The same 25 seeds ran in both setups, so each scenario is compared with itself. It was faster in 20 of 25; in 4 of the 5 slower ones both setups drove the same route, so there was nothing to gain.

**What was the 0.5 cm near-miss?**
Phantom blockages learned from stray laser hits made the route flip inside a narrow aisle, and the robot turned on the spot with a rack behind it, in the laser's blind spot. Fixed by learning only clusters of points and by giving the local costmap the saved map.

**Why medians?**
One unusually long trip shifts the mean a lot and the median little.

**What does the camera check add if navigation already reached the station?**
It checks the station list itself. A wrong entry sends the robot confidently to the wrong shelf; only something that looks at the shelf can notice.

**Why is the camera bridge lazy?**
Rendering a camera is expensive. Lazy means Gazebo only renders it while something listens, which is only during a check.

**What does the Dockerfile do to make rebuilds fast?**
It copies only `package.xml` files before installing dependencies, so changing code doesn't redo the slow install layer.

**What does CI test, and what doesn't it?**
It builds everything and runs the 28 unit tests on every push. It doesn't run the simulation: no GPU, and it takes minutes.

**Why did start-ups hang, and how did you find it?**
Lifecycle start-up depends on service replies, and Fast DDS was dropping them under load and with stale shared-memory files. The error named the failed reply; switching the messaging layer to Cyclone DDS removed the hangs.

**How was everything measured?**
Against Gazebo's true pose and the true geometry from the world file: the robot's real outline against every solid box, and where it really stopped against the goal.
