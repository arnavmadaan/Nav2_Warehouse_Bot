# AMR-0 after v1.0: plan for further ideas

Written 23 December 2026. Nothing here is built yet. Each idea says **what** it adds, **why** it is worth it (what it shows someone hiring for robotics), **how** it would be built (files, packages, settings), **how it will be tested** against ground truth, the **risks**, and a rough **size**. Anything that changes the robot's or warehouse's look (forks, people, lighting) will be designed with you before it is built.

Every part named below is already installed in the `nav2-amr` box (Nav2 1.3.14 with `opennav_docking`, MPPI and Smac; ros2_controllers 4.43; Gazebo Harmonic's detachable-joint, actor and trajectory-follower plugins).

## Summary and suggested order

| # | Idea | Size | Builds on | Shows |
|---|---|---|---|---|
| 1 | Keepout and slow zones (**done**) | 1 day | — | Nav2 costmap filters, map tooling |
| 2 | Controller and planner comparison (MPPI, Smac Hybrid-A\*) | 2 days | 1 | Tuning and measuring alternatives honestly |
| 3 | Custom behaviour-tree node | 2 days | — | C++ BehaviorTree.CPP, Nav2 internals |
| 4 | Walking people | 2–3 days | 3 | Dynamic obstacles, safety |
| 5 | Own EKF vs `robot_localization` | 3 days | — | State estimation from first principles |
| 6 | Precise docking with the camera | 3 days | — | Perception → control, Nav2 docking server |
| 7 | Lifting forks: pick up and drop pallets | 4–5 days | 6 | ros2_control, manipulation in sim, task logic |
| 8 | Two robots and a dispatcher | 5+ days | 4 | Multi-robot ROS, fleet logic |
| 9 | Better lighting and camera moves for the video | 1 day | — | The YouTube video |

Suggested path: **1 → 3 → 6 → 7** gives a robot that really does warehouse work (zones, smarter recovery, docks precisely, moves pallets) and is the strongest story for a video and an interview. 2, 4, 5 and 8 deepen it. 9 can slot in whenever you film.

Each idea gets the same treatment as Stages 3–9: a branch, unit tests where the logic allows, a ground-truth test, a page in `docs/results/`, a short clip, and an honest write-up of what failed.

---

## 1. Keepout and slow zones

**Done:** see [the results](results/zones.md).

**What.** Areas the robot must never enter (behind the chargers, the office door) and areas where it must slow down (the inbound bays where people work, narrow aisle A3).

**Why.** Every real deployment needs this; it uses Nav2's *costmap filters*, a part of Nav2 the project hasn't touched.

**How.**
1. **Masks.** `design/build_masks.py` (new) draws two greyscale images the size of `warehouse.pgm`, from the same geometry `build_warehouse.py` uses, so zones can't drift from the layout:
   - `keepout_mask.pgm`: black where forbidden.
   - `speed_mask.pgm`: grey level = speed limit as a percentage (for example 40% in A3 and the inbound area).
2. **Servers.** For each mask, a second `nav2_map_server` (`filter_mask_server`) serves the image on its own topic, and a `nav2_map_server/costmap_filter_info_server` publishes what kind of filter it is (`type 0` keepout, `type 1` speed in percent).
3. **Costmaps.** Add `nav2_costmap_2d::KeepoutFilter` to both costmaps' `filters:` list, and `nav2_costmap_2d::SpeedFilter` to the global one. The speed filter publishes `/speed_limit`, which `controller_server` obeys.
4. Launch argument `zones:=true` in `navigation.launch.py`, the same pattern as `memory:=true`.

**Test.** `tools/tests/zones_test.py`: the 10 Stage 4 goals plus goals placed so that the straight route crosses a keepout zone. Ground truth: the robot's true outline never overlaps a keepout zone; true speed (from successive truth poses) inside a slow zone stays at or below the limit + 5%.

**Risks.** A keepout zone that closes the only way to a station makes it unreachable; the mask script checks every station is still connected (flood fill on the mask), as a unit test.

---

## 2. Controller and planner comparison

**What.** Run the same tests with Nav2's **MPPI** controller instead of Regulated Pure Pursuit, and with the **Smac Hybrid-A\*** planner instead of NavFn.

**Why.** The near-contact found in v1.0 happened when the robot turned on the spot inside a narrow aisle. NavFn plans for a point, not for the robot's shape, and RPP turns on the spot whenever the path doubles back. Smac Hybrid-A\* plans with the real footprint and the robot's turning limits, and MPPI samples thousands of possible motions and scores them against the costmap. Showing which actually helps, with numbers, is a good interview story.

**How.**
1. `config/controllers/mppi.yaml`: `nav2_mppi_controller::MPPIController`, `motion_model: DiffDrive`, critics `ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic, PathAlignCritic, PathFollowCritic, PathAngleCritic, PreferForwardCritic`. Start smaller than the defaults for the laptop (`batch_size: 1000`, `time_steps: 40`, 20 Hz) and raise it if the real-time factor holds.
2. `config/planners/smac_hybrid.yaml`: `nav2_smac_planner::SmacPlannerHybrid`, `motion_model_for_search: DUBIN` (AMR-0 never reverses), `minimum_turning_radius: 0.3` (Hybrid-A\* needs a positive radius, even though AMR-0 can turn on the spot), and `analytic_expansion_ratio` tuned for short aisles.
3. Launch arguments `controller:=rpp|mppi` and `planner:=navfn|smac` load the matching file on top of `nav2_params.yaml`.

**Test.** Four combinations × (10 goals + all 10 missions + the 25 Stage 9 scenarios), all ground truth: success, time, smallest gap, true stop error, recoveries, CPU use (`psutil` on the controller and planner processes), and the real-time factor.

**Risks.** MPPI is CPU-heavy; on this laptop it may slow the simulation below real time, which makes its numbers unfair. The write-up reports the real-time factor next to every result.

---

## 3. Custom behaviour-tree node

**What.** A C++ BehaviorTree.CPP node, `ForgetBlockedMemory`, used inside Nav2's own recovery branch, plus a custom tree that uses it.

**Why.** It moves the "forget the remembered blockage and try again" logic from the Python mission runner into Nav2 itself, where every goal benefits from it, not only missions. Writing BT nodes is a common Nav2 job and builds on earlier behaviour-tree work.

**How.**
1. New package `amr_bt_nodes` (C++).
2. `ForgetBlockedMemory` inherits `nav2_behavior_tree::BtServiceNode<std_srvs::srv::Empty>`, which already handles calling a service from a tree with a timeout. Port: `service_name` (default `/global_costmap/blocked_aisle_layer/forget`).
3. Registered with `BT_REGISTER_NODES`, built as a plugin library, and listed in `bt_navigator`'s `plugin_lib_names`.
4. `behavior_trees/amr_navigate.xml`: Nav2's default tree with one change. In the recovery branch, after *clear costmaps* has failed to help **twice** (a `RecoveryNode` count), call `ForgetBlockedMemory`. Once, not every time: forgetting on the first hiccup would throw away good memory.
5. Remove the same logic from `mission_runner.py`.

**Test.** gtest with Nav2's BT test fixtures (a fake service server): the node succeeds when the service answers and fails on timeout. Ground-truth test: `tools/tests/stale_memory_test.py` already sets this case up (crate on the station, seen from both sides, removed out of sight) and shows the mission runner's fix working (failed → arrived in 47 s). Add an `--arm bt` that sends a plain Nav2 goal with no mission runner. Expected: the first plans fail, the tree clears the costmaps twice, then forgets, and the robot arrives in well under the 7 minutes it would wait otherwise.

**Risks.** Nav2's BT XML format and node ports differ between versions; pin to Jazzy's default tree.

---

## 4. Walking people

**What.** People crossing aisles and standing in the way, while missions run.

**Why.** A warehouse with no people is the easy case. This tests the collision monitor, the costmap's clearing, and an important weakness of the memory layer: **it would remember a person who stood still for a few seconds as a blocked aisle.**

**How.**
1. **People.** Two options; to be decided with you:
   - Gazebo *actors* (animated people, `<actor>` with a `<script><trajectory>`): look right on video, but are heavier to render and their poses are harder to read as ground truth.
   - Simple upright boxes (0.4 × 0.4 × 1.7 m) moved by Gazebo's trajectory-follower system: cheap, exact ground truth.
   Likely both: boxes for the measured runs, actors for filming.
2. **Safety.** Add a `stop` polygon to `collision_monitor` (a box 0.3 m round the footprint: stop immediately) in front of the existing slow-down.
3. **Memory layer.** A new rule: a cell is learned only if its sightings span at least `min_still_time` (say 20 s). A person who pauses doesn't qualify; a pallet does. One new parameter in `BlockedMemory`, with gtests.

**Test.** People on fixed, seeded paths across A1, A2 and the main lane during all 10 missions. Ground truth: smallest true gap between robot and each person (both poses from Gazebo), stops per mission, mission time. With the memory layer on: number of remembered places should stay at the real blockages only (logged as in the v1.0 fix).

**Risks.** The laser sees a person as two legs or one box; at 0.5 m/s a person can step in from behind a rack faster than the robot can stop. Report it honestly if so.

---

## 5. Own EKF compared with `robot_localization`

**What.** A small extended Kalman filter written from scratch, run side by side with `robot_localization` on the same recorded data.

**Why.** It shows you understand state estimation, not just how to configure it.

**How.**
1. Package `amr_ekf` (C++ with Eigen, or Python with NumPy first, then C++).
2. State: x, y, θ, v, ω. Prediction: the unicycle model (x += v·cosθ·dt, …), with its Jacobian. Updates: wheel forward speed and turn rate, IMU turn rate. The same noise values as `config/ekf.yaml`, so the comparison is fair.
3. Publishes `/amr_ekf/odometry` (not the TF, so it never fights `robot_localization`).
4. Record ROS bags (`ros2 bag record /odom /imu /clock` plus Gazebo truth) of: two clean laps, the wheel-slip test from Report 1, and a mission.

**Test.** Unit tests: prediction of a straight line and a circle; one update moves the estimate the expected Kalman-gain fraction. Replay each bag through both filters and compare with ground truth: position and heading error over time, and the slip case's heading error (Report 1: wheels 168°, `robot_localization` 0.09°).

**Risks.** None to the robot: it runs alongside, never in control.

---

## 6. Precise docking with the camera

**What.** The robot backs up to a charger (and later a pallet) to within about 1 cm and 1°, guided by an ArUco marker, instead of stopping "within 6 cm" like a normal goal.

**Why.** Nav2's goal accuracy is limited by AMCL (Stage 4: 2–13 cm). Forks need better. This closes the loop from camera to motion, which the shelf-label check only started.

**How.**
1. **Marker pose.** Extend `marker_check.py` into a node, `marker_pose`, that estimates each marker's 3D pose with OpenCV's `solvePnP` (marker size 0.16 m, the camera's intrinsics from `/camera/camera_info`, which needs adding to the camera bridge), and publishes the dock's pose in the `odom` frame.
2. **Docking server.** Nav2's `opennav_docking` `docking_server` with `opennav_docking::SimpleChargingDock`:
   - `use_external_detection_pose: true`, reading the pose from step 1;
   - backwards docking (the camera and forks face backwards);
   - a dock database YAML (`config/docks.yaml`) with `charger-1`, `charger-2`, generated by `build_warehouse.py`, which also puts a marker on each charger.
   It drives to a staging pose 0.7 m out with normal Nav2, then servos on the marker to contact.
3. **Charging** is simulated: a small node publishes a `sensor_msgs/BatteryState` that drains while driving and charges when the robot's true pose is on the charger.
4. Mission step type `dock: charger-1` in `missions.yaml`.

**Test.** 20 docks from random staging positions (seeded). Ground truth: final position and angle error against the true charger pose. Target: under 2 cm and 2°. Also: a mission ending in a dock.

**Risks.** The marker is low and close behind the robot when docked; the camera's view angle may lose it in the last centimetres. If so, mount a second marker higher, or finish the last few cm on odometry. This needs a small design decision with you.

---

## 7. Lifting forks: pick up and drop pallets

**What.** The forks move up and down; the robot docks under a pallet, lifts it, carries it to another station, and puts it down.

**Why.** It turns a mobile robot into a warehouse robot, adds ros2_control beyond wheels, and gives the video its best moment.

**How.**
1. **Robot model** (design with you first: a carriage that slides up the mast, in Blender as before). `fork_joint` changes from `fixed` to `prismatic`, 0–0.12 m travel, with a speed and force limit.
2. **Control.** In `controllers.yaml`, a `joint_trajectory_controller` for the fork joint, with `position` command and `position`/`velocity` state interfaces through `gz_ros2_control`. A small `fork` service node in `amr_mission`: `lift`, `lower`, wait until reached.
3. **Pallets in simulation.** Physically lifting with friction is unreliable in Gazebo. Instead, use Gazebo's **detachable-joint** system: on `lift`, if the true pose shows the forks fully under a pallet, a fixed joint attaches the pallet to the fork link; `lower` detaches it. The check makes it fail properly if the robot is misaligned, so precision still matters.
4. **Footprint.** When carrying, the footprint grows by the pallet's outline. The fork node publishes the new polygon on both costmaps' `footprint` topics, and the old one after dropping.
5. **Mission steps.** `pick: P-3` (dock under pallet P-3 with idea 6, lift, check attached), `drop: OUT-2` (drive, lower, back out). New pallets and markers placed by `build_warehouse.py`.
6. **Stability.** Report 1 found AMR-0 tips at 6 kg on the forks (recommended 2 kg). Raising the load raises the centre of mass, so re-run the tipping test at full lift, and limit acceleration when loaded (second `velocity_smoother` limit set).

**Test.** 10 pick-and-drop missions: pallet true pose at the drop point vs. target (target under 3 cm), no tipping (truth pitch under 5°), no contact. Unit tests: footprint switching, the fork service's state machine.

**Risks.** Gazebo contact physics with a moving joint can jitter; the detachable joint avoids most of it. The biggest is CPU: everything above runs at once.

---

## 8. Two robots and a dispatcher

**What.** AMR-1 and AMR-2 in the same warehouse, and a small dispatcher that hands missions to whichever robot is free.

**Why.** Fleets are where warehouse robotics is; multi-robot ROS (namespaces, TF, shared maps) is a common interview topic.

**How.**
1. **Namespaces.** Every robot's nodes under `/amr_1/…` and `/amr_2/…`. The launch files already remap `/tf` to a relative `tf`, so in a namespace it becomes `/amr_1/tf`: that part is ready.
2. **Simulation.** `sim.launch.py` takes `robots:=2`; spawns two models (`amr_1`, `amr_2`) with `gz_ros2_control`'s `<ros><namespace>`; one bridge per robot with prefixed topics; one EKF per robot.
3. **Nav2.** `navigation.launch.py` with a `namespace` argument starts one AMCL and one full Nav2 per robot (Nav2's params files support `<robot_namespace>` substitution). One shared `map_server`.
4. **Dispatcher** (`amr_mission/dispatcher.py`): a queue of missions; assigns each to the idle robot closest to its first stop; **reserves narrow aisle A3** so only one robot uses it at a time (the other waits at its entrance or takes a different route); logs per robot.
5. **The other robot is an obstacle**, so the memory layer must not remember it: the still-time rule from idea 4 covers this. The robots also share remembered blockages: what AMR-1 learns, AMR-2 avoids (one robot's layer publishes its memory; the other subscribes). That is a genuinely new feature, and a nice result to measure.

**Test.** 20 missions dispatched to two robots vs one robot doing all 20: total time, robot–robot smallest true gap, A3 conflicts, deadlocks (any robot stuck over 60 s). Shared memory: the blocked-aisle scenario where AMR-1 finds the crate and AMR-2 makes the return trip.

**Risks.** CPU: two Nav2 stacks and two lasers on a laptop. Likely needs the Gazebo window off, the laser at 5 Hz, and a lower real-time factor (reported).

---

## 9. Better lighting and camera moves for the video

**What.** A filming-only version of the world: brighter, warmer light over each aisle, shadows, slightly richer materials, and smooth camera moves.

**Why.** The video is part of the deliverable. Kept separate so tests stay fast.

**How.**
1. `build_warehouse.py --film` writes `warehouse_film.sdf`: spot lights above each aisle and bay, shadows on, the same geometry (so all results still apply).
2. `tools/film/cameras.py` gains moving cameras: a dolly along an aisle and an orbit round the robot, driven by Gazebo's trajectory-follower system or by setting the camera pose each frame from a spline.
3. `sim.launch.py world:=warehouse_film`.

**Test.** A test frame from each camera, looked at together before filming anything long. Check the real-time factor with the film world (lights and shadows cost GPU).

**Risks.** The Iris Xe GPU: shadows from many lights may drop the frame rate. Since frames are taken in simulation time, video speed is unaffected; only recording takes longer.

---

## What I need from you before starting

- Which ideas, and in what order (the suggested path is 1 → 3 → 6 → 7).
- For 4: real-looking people, plain boxes, or both.
- For 6 and 7: the look of the lifting carriage and where charger markers go; I'll show sketches and renders first, as with AMR-0.
