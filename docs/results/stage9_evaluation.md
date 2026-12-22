# Stage 9: evaluation, 50 scenarios

**Question.** Does the blocked-aisle memory layer (Stage 7) make the robot better at its
job, and does it make anything worse?

**Method.** The blocked-aisle scenario from Stage 7, 25 times with stock Nav2 and 25 times
with the memory layer: the **same 25 seeded scenarios** for both, so every scenario is a
paired comparison. A seed picks the blocked aisle (A1 or A2), where the crate goes (four
spots between the first shelf and the gap in rack B), which first-shelf station is the
target, and which outbound bay the robot goes to in between. Each scenario is three trips
(home → first shelf → outbound bay → *costmaps cleared* → first shelf), so 150 trips in all.
Everything is measured from Gazebo's ground truth. Run with
`tools/eval/blocked_aisle_eval.py`, analysed with `tools/eval/analyse.py`. The raw logs
and every trip's path are in [`stage9/`](stage9/).

## Results

| | Stock Nav2 | With memory layer |
|---|---|---|
| Trips reached (all legs) | 75/75 | 75/75 |
| Return trips reached | 25/25 | 25/25 |
| **Median return trip time** | 53.7 s | **42.8 s** (−20%) |
| Mean return trip time | 53.4 s | 43.8 s |
| **Median return trip distance** | 20.4 m | **16.5 m** |
| Median extra distance, return vs outbound | +4.8 m | +0.1 m |
| Return trips more than 2 m longer than outbound | 20 of 25 | 4 of 25 |
| Recoveries on return trips | 9 | 7 |
| Smallest gap to anything, all trips | 3.5 cm | 0.5 cm |
| Trips with contact | 0 | 0 |
| Median true stop error | 8.1 cm | 7.9 cm |

*Extra distance* compares the return trip with the outbound one. Both go round the same
crate between the same two places, so a robot that remembers the crate drives about the
same distance both ways.

![Return trip time per scenario](stage9/return_trip_time.png)

The memory layer was faster in 22 of the 25 scenarios, and slower in three, all with A2
blocked, by 1.1–2.2 s (#9, #12, #24). Five scenarios came out within 2 s of each other
either way. When A2 is blocked and the robot comes from the outbound bays, stock Nav2's
laser sees the crate straight down the aisle almost at once, so there is little to forget.
The biggest gains are with A1 blocked, where the crate is hidden behind rack B until the
robot is in the aisle: up to 27 s.

![Paths, scenario 6](stage9/paths_seed6.png)

Scenario 6: stock Nav2 (blue) drives up the east end towards aisle A1, sees the crate 7 m
away and turns back. With the memory layer (orange) the robot goes along A2 straight away.

## Honest notes

- **The four memory trips that were > 2 m longer than outbound** were all A2-blocked
  scenarios where the outbound trip went through narrow aisle A3 and the return trip
  chose aisle A1. Both routes avoid the crate; the planner preferred a different way
  round. This is not the memory failing.
- **The 0.5 cm closest approach** (memory run, scenario 23, outbound trip) was at the
  west entrance of narrow aisle A3. The crate was already known on that trip in both
  setups, and the same corner gave the tightest moments in Stage 4. That is the
  controller cutting that corner, not the layer: Regulated Pure Pursuit steering into a
  1.2 m aisle at an angle. The fix would be a slower approach speed near obstacles or a
  wider footprint margin, and it is not done yet.
- **Only one kind of obstacle.** The evaluation tests the case the layer was built for. It
  does not test the layer's failure mode: a remembered spot the robot can't look at, so
  it can't learn the obstacle is gone. That spot stays forbidden for about 7 minutes
  (unless the `forget` service is called), and if it was the only way to a shelf, that
  shelf is unreachable for that long.
- **Simulation only.** Perfect odometry noise model, perfectly flat floor, no people.

## Footage

- `media/amr0_highlights_60s.mp4`: one minute through all stages, for the video
- `media/07_blocked_aisle_memory_2x.mp4`: the comparison from above
