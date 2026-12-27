# Stage 7: a custom C++ costmap layer that remembers blocked aisles

**The problem.** Nav2 forgets. When the robot finds an aisle blocked (a pallet left in the
way), the obstacle is in its costmap only until the costmaps are cleared. Nav2's own
recovery behaviours clear them, and so do many deployments, routinely, to get rid of stale
obstacles. The next time a route through that aisle is shortest, the robot drives back
towards the pallet, sees it again, and turns round.

**The layer.** `amr_costmap_plugins::BlockedAisleLayer`, a Nav2 costmap plugin
(`src/amr_costmap_plugins`). It sits in the global costmap after the obstacle layer:

```
static_layer -> obstacle_layer -> blocked_aisle_layer -> inflation_layer
```

Every costmap update (1 Hz) it:

1. **Learns.** A laser point the layers below call lethal, within 4 m of the robot, where
   the saved map is clear for 20 cm round it, is an *unexpected* obstacle. A 0.25 m memory
   cell is learned only if at least 3 such points land in it in one update, and only once
   that has happened in 3 separate updates. A crate face gives dozens of points per cell; a
   stray laser hit gives one. (The first version learned any single point seen twice, and
   that went wrong: see *Fixes after the evaluation*.) The 20 cm margin matters: a few cm
   of localization error makes walls look slightly moved, and without it every wall edge
   would be remembered.
2. **Unlearns.** A remembered spot that is within 3 m, in front of the laser, with no rack
   between it and the robot on the saved map or in the live costmap, and is empty now,
   counts as *seen free*.
   Three such updates and it is forgotten: the pallet was moved.
3. **Paints.** The remembered blockage is lethal while the memory is fresh (strength
   ≥ 0.5, about 7 minutes after it was last seen), with a fading, non-lethal cost spread
   1 m round it. After that it is only expensive, and it fades away completely over about
   an hour (`exp(-age / 600 s)`).

Nav2's "clear costmap" calls `reset()` on every layer; this layer keeps its memory through
that (`isClearable()` is false). A service, `/global_costmap/blocked_aisle_layer/forget`,
wipes it on request.

The memory maths is plain C++ with no ROS (`blocked_memory.{hpp,cpp}`) and has 13 gtests:
scattered hits ignored, a solid obstacle learned, several sightings needed, never above lethal, fades on time, refreshes when seen again, spreads
and stops at 1 m, prunes, forgets on request, blocked only while fresh, forgotten after
three clear views, and a sighting resets the clear count.

Turn it on with `ros2 launch amr_navigation navigation.launch.py memory:=true`
(settings in `config/blocked_memory.yaml`).

## The test scenario

A crate (0.5 × 1.8 m, the full aisle width) is put across aisle A1 or A2, between the
first shelf and the gap in rack B. Then:

1. home → **W**, the first shelf in that aisle, just past the crate (the robot sees it)
2. W → an outbound bay at the far east end (the robot goes round)
3. **the costmaps are cleared**
4. outbound bay → W again. From the east the short way is straight through the blocked
   aisle, and the crate is out of sight round corners.

`tools/eval/blocked_aisle_eval.py` runs it with ground truth from Gazebo.

## What went wrong on the way

**First version: expensive, never forbidden.** The remembered blockage was given a high
but non-lethal cost, so that a wrong memory could never trap the robot. In the first demo
the robot still started down the blocked aisle and only turned off at the gap. The
reason is the planner's sums. NavFn weighs a high-cost cell at about 5 free cells, and
the detours here are only 3–5 m, so going "through" the remembered crate still looked
cheapest. Hence the version above: the blockage is forbidden while fresh, and is
forgotten as soon as the robot sees the spot empty.

**A probe instead of guesses.** To separate the layer from the driving, `tools/tests/memory_probe.py`
puts the robot beside the crate, moves it to the far end, clears the costmaps and asks
the planner for a route back:

| | Costmap at the crate after the clear (0–100) | Planned route |
|---|---|---|
| Stock Nav2 | 0 | 11.4 m, **through the crate** |
| With the layer (first, non-lethal version) | 77 | 12.7 m, goes round |

That probe first gave nonsense, because Nav2 publishes the full costmap only once and
then sends only the changed parts. The global costmap now has `always_send_full_costmap: true`
(62 kB a second), which also keeps RViz exact.

**Unreliable start-ups.** About one test start in five hung with *failed to send response
… (timeout)*. Two causes were found and removed in turn: Fast DDS shared-memory files left
behind by test processes that were killed, and Fast DDS's service replies under heavy
load. The test runs now use Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`), with
no hang since.

## Demo: four scenarios, filmed

Return trip after the clear:

| Scenario | Stock Nav2 | With the layer |
|---|---|---|
| 0, A2 blocked | 55.3 s, 20.2 m | 49.0 s, 20.2 m |
| 1, A1 blocked | 49.9 s, 21.0 m | 39.4 s, 16.4 m |
| 2, A1 blocked | 51.8 s, 22.1 m | 42.2 s, 17.4 m |
| 3, A1 blocked | 52.9 s, 23.0 m | 44.4 s, 18.3 m |

Stock Nav2 heads for the blocked aisle, sees the crate from the end of the aisle or from
the gap in rack B, and turns round. With the layer the robot goes the right way from the
start. The 25-scenario evaluation is in [Stage 9](stage9_evaluation.md).

## Fixes after the evaluation

The first 50-scenario evaluation ([Stage 9](stage9_evaluation.md)) had a 0.5 cm closest
approach with the layer on. Tracing it found two bugs in this layer:

- **Phantom blockages.** The old rule (any lethal point, seen in two updates) learned
  single stray laser hits: beams grazing racks far down an aisle, and the edges of objects
  the map drew slightly small. Up to 77 cells were remembered where the crate accounts for
  about 16. They made the planner's route flip, and once the robot turned on the spot
  inside narrow aisle A3 with a rack in the laser's blind spot. Now a cell needs a cluster
  of at least 3 points in one update, within 4 m, in 3 updates (`min_points`,
  `learn_range`, `min_hits`). The most remembered in the rerun was 23.
- **Forgetting a crate by looking at its back.** From behind the crate, its hidden face
  counted as "seen free", because only the saved map was checked for things in the way.
  The live costmap now blocks the view too.

Also, outside the layer: the local costmap now includes the saved map, so the controller
knows about racks behind the robot when it turns on the spot.

## The failure mode: a blockage that went away out of sight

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

At this stage the mission runner did the forgetting, so a goal sent straight from RViz still
waited for the memory to fade. It has since moved into Nav2 itself, as a
[behaviour-tree node](behavior_tree.md), and the test now compares the two trees. One more thing the test showed: while the robot is being
teleported, the memory picks up extra cells (up to 55), most likely because the laser and
the robot's estimated position briefly disagree. Real driving has no teleports.

## Footage

- `media/07_blocked_aisle_memory_2x.mp4`: the same return trip, stock beside memory, from above
