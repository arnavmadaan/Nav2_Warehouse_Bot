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

Second run, 23 Dec 2026, after the fixes described below. The first run (22 Dec) gave
20% faster return trips but a 0.5 cm closest approach; its numbers are at the end.

| | Stock Nav2 | With memory layer |
|---|---|---|
| Trips reached (all legs) | 75/75 | 75/75 |
| Return trips reached | 25/25 | 25/25 |
| **Median return trip time** | 52.3 s | **44.0 s** (−16%) |
| Mean return trip time | 53.9 s | 44.1 s (−18%) |
| **Median return trip distance** | 20.6 m | **17.4 m** |
| Median extra distance, return vs outbound | +4.7 m | +0.1 m |
| Return trips more than 2 m longer than outbound | 19 of 25 | 6 of 25 |
| Recoveries on return trips | 23 | 5 |
| **Smallest gap to anything, all trips** | 5.7 cm | **15.3 cm** |
| Trips with contact | 0 | 0 |
| Median true stop error | 8.8 cm | 8.4 cm |

*Extra distance* compares the return trip with the outbound one. Both go round the same
crate between the same two places, so a robot that remembers the crate drives about the
same distance both ways.

![Return trip time per scenario](stage9/return_trip_time.png)

The memory layer was faster in 20 of the 25 scenarios. The median gain was 12 s with A1
blocked and 5 s with A2 blocked. When A2 is blocked and the robot comes from the outbound
bays, stock Nav2's laser sees the crate straight down the aisle almost at once, so there is
little to forget. With A1 blocked the crate is hidden behind rack B until the robot is in
the aisle.

It was slower in five, by 0.2–5.1 s (#7, #8, #9, #12, #20). In four of them the crate was
at x = 5.0, right next to the gap in rack B. There the shortest way round goes through that
gap anyway, so both setups drove the same route (distances within 0.7 m) and the layer had
nothing to save. Why it was a few seconds slower there was not investigated.

![Paths, scenario 14](stage9/paths_seed14.png)

Scenario 14, the biggest gain (46 s): stock Nav2 (blue) drives up to aisle A1, finds the
crate, needs 21 recovery behaviours to get turned round in the cross-gap, and goes back.
Its 5.7 cm closest approach was there. With the memory layer (orange) the robot goes along
A2 straight away.

## What changed between the two runs

The first run's 0.5 cm closest approach (memory, scenario 23, outbound trip) was first
written off as the controller cutting the corner into narrow aisle A3. That was wrong.
Replaying the track showed the robot entering A3, then **turning on the spot** inside the
1.2 m aisle because the planner's route had flipped. The fork tips sweep a 0.51 m circle;
the rack was 0.51 m away, behind the robot where the laser can't see.

The route flipped because the layer had learned **blockages that weren't there**: up to
58–77 remembered cells, where the crate only accounts for about 16. Logging every
remembered cell that the saved map says is free showed where they came from: single stray
laser hits, beams grazing racks 3–6 m down an aisle, and the edges of objects the map had
drawn slightly too small. Two other suspects were tested and ruled out: the robot pitching
when it brakes (pitch stayed at 0), and the scan arriving late relative to the robot's
position while it turns (no false cells while spinning at up to 1 rad/s).

Fixes:

1. **The layer learns only solid obstacles.** A 25 cm cell is learned only if at least 3
   laser points land in it in one update, within 4 m of the robot, in at least 3 updates.
   A crate face gives dozens of points per cell; a stray hit gives one.
2. **It no longer forgets a crate by looking at its back.** A remembered cell was being
   forgotten when the robot "saw it free" from the far side of the crate, through the
   crate itself. Now anything solid in the live costmap between the robot and the cell
   blocks the view.
3. **The local costmap now includes the saved map** (a static layer), so the controller's
   check before turning on the spot knows about racks the laser can't see behind it. This
   changes stock Nav2 too, which is why both arms were run again.
4. **The mission runner asks the layer to forget after a failed attempt** (the layer's
   failure mode, below).

In this run, the most remembered at once was 23 cells.

## Honest notes

- **The six memory trips more than 2 m longer than outbound** were all A2-blocked
  scenarios, 2.1–3.0 m longer. The outbound and return trips picked different ways round
  the same crate. This is not the memory failing.
- **The layer's failure mode.** A remembered spot the robot can't look at can't be
  forgotten by looking, and its core stays forbidden for about 7 minutes. If it is the only
  way to a shelf, the planner fails. The mission runner now clears the costmaps and the
  memory after a failed attempt and tries again. Tested with `tools/tests/stale_memory_test.py`:
  without the fix the stop failed; with it the robot arrived on the second attempt, in 47 s.
  Details in [Stage 7](stage7_blocked_aisle_memory.md).
- **Simulation only.** Perfect odometry noise model, perfectly flat floor, no people.

## Footage

- `media/amr0_highlights_60s.mp4`: one minute through all stages, for the video
- `media/07_blocked_aisle_memory_2x.mp4`: the comparison from above

## First run, 22 Dec 2026 (before the fixes)

| | Stock Nav2 | With memory layer |
|---|---|---|
| Median return trip time | 53.7 s | 42.8 s (−20%) |
| Median return trip distance | 20.4 m | 16.5 m |
| Return trips more than 2 m longer than outbound | 20 of 25 | 4 of 25 |
| Recoveries on return trips | 9 | 7 |
| Smallest gap to anything | 3.5 cm | 0.5 cm |

The time gain fell from 20% to 16% because the layer now learns less, and the local
costmap change made the stock robot slightly slower too. The closest approach went from
0.5 cm to 15.3 cm.

