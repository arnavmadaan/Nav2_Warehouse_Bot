# Stage 4: driving itself with Nav2

**Goal.** Give AMR-0 a place on the map and have it plan a route and drive there on its
own: through narrow aisles, round racks, and backwards-facing parking, without touching
anything.

**Test.** `tools/tests/nav_goals_test.py` sends 10 goals in a row through the whole
warehouse: both ends of aisles A1 and A2, through the gap in rack B, the 1.2 m aisle A3,
the south lane, a charger, an inbound bay, an outbound bay and home. Every number below is
measured against Gazebo's ground truth, not against what the robot believes:

- **min gap**: smallest distance between the robot's real outline and any rack or wall
  during the drive (computed from the true pose with `tools/geometry.py`)
- **stop error**: distance between where the robot really stopped and the goal

## Results

| Run | Goal tolerance | Reached | Smallest gap | Stop error | Notes |
|---|---|---|---|---|---|
| 1 | 15 cm | **10/10** | 8.7 cm | 10.3 – 22.1 cm | no filming |
| 2 | 6 cm | 9/10 | 10.4 cm | **1.7 – 13.4 cm** | filmed (RViz + top camera + screen recorder) |

Never touched anything in either run. Average speed about 0.33 m/s including turns.

Run 2 per goal ([csv](stage4_goals_filmed.csv)):

| Goal | Result | Time | Distance | Min gap | Stop error |
|---|---|---|---|---|---|
| A1 west | ok | 14.0 s | 4.3 m | 55.6 cm | 13.4 cm |
| A1 east | ok | 20.6 s | 8.6 m | 58.7 cm | 2.5 cm |
| A2 via gap | ok | 18.8 s | 6.1 m | 29.9 cm | 11.1 cm |
| OUT bay 2 | ok | 17.1 s | 5.8 m | 49.0 cm | 1.7 cm |
| A3 narrow | ok | 17.6 s | 5.5 m | 24.0 cm | 4.8 cm |
| south lane | ok (4 recoveries) | 31.0 s | 7.4 m | 10.4 cm | 10.9 cm |
| charger 1 | ok | 29.6 s | 11.9 m | 20.3 cm | 11.0 cm |
| IN bay 2 | ok | 23.4 s | 5.5 m | 20.2 cm | 6.0 cm |
| A2 east | **failed** | 21.0 s | 9.6 m | 62.3 cm | – |
| home | ok (2 recoveries) | 32.3 s | 8.0 m | 39.3 cm | 4.8 cm |

## What we learned

1. **Stopping accuracy was set by the goal tolerance, not by localization.** With a 15 cm
   tolerance the robot declared "arrived" as soon as it entered the 15 cm circle, so it
   really stopped 10–22 cm off. At 6 cm it crawls in at 5 cm/s for the last few
   centimetres and the error falls to 2–13 cm. What is left is AMCL's own error (Stage 3
   measured 1–11 cm).
2. **The failed goal was the computer, not the navigation.** Filming meant running the
   simulator, RViz, a second rendering camera and a screen recorder on one laptop. The
   route planner fell to 1.4 updates a second, and Nav2's task tree only waits **20 ms**
   for the planner to accept a request (`default_server_timeout`). It timed out and
   aborted the goal, although the robot was driving normally. Raised to 200 ms.
3. **The south lane is the hardest place.** It needed recoveries in both runs: it is 1.4 m
   wide with the wall on one side and rack D's posts on the other, and the robot is 0.87 m
   long. The smallest gap of each run (8.7 cm, 10.4 cm) was there.

## Settings that matter (`src/amr_navigation/config/nav2_params.yaml`)

- **Controller: Regulated Pure Pursuit.** Chases a point 0.3–0.9 m ahead on the path,
  slows near obstacles and in tight turns, turns on the spot to face the path first.
- **Planner: NavFn with A\*,** never through unknown space.
- **Footprint:** the real outline of the robot including the forks, not a circle.
  A circle big enough to cover the forks (0.52 m radius) would not fit in aisle A3.
- **Velocity commands** pass through a smoother (limits acceleration) and a collision
  monitor (stops if the next 1.2 s of motion would hit something) before the wheels.
- **Goal checker:** 6 cm, about 6°.

## Footage

- `media/04_navigation_side_by_side_3x.mp4`: RViz (costmaps and plan) beside the top view, 3x speed
- `media/footage/04_navigation_rviz.mp4`, `media/footage/04_navigation_topdown.mp4`: full length
