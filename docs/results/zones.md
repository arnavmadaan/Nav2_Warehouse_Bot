# No-go and slow zones

**Goal.** Give the robot traffic rules: places it may never enter and places where it must
slow down, whatever route the planner would like.

```bash
ros2 launch amr_navigation navigation.launch.py zones:=true
```

| Zone | Rule |
|---|---|
| People crossing (the gap in rack B) | no-go |
| In front of the office door | no-go |
| Narrow aisle A3 | 40% of top speed (0.20 m/s) |
| Inbound bays | 40% of top speed (0.20 m/s) |

## How it works

- `design/build_warehouse.py` holds the zones next to the racks and writes them to
  `config/zone_areas.yaml`. `design/build_masks.py` draws them as two pictures the size of
  the map: black = forbidden, darker = slower.
- Two Nav2 map servers publish the pictures. Nav2's `KeepoutFilter` turns the first into
  obstacles in both costmaps; its `SpeedFilter` turns the second into a speed limit that the
  controller obeys.

## Results

`tools/tests/zones_test.py`: the 10 Stage 4 goals, two on either side of the crossing, and
one inside it. One run each way, all measured from Gazebo's exact robot pose.

| | Zones off | Zones on |
|---|---|---|
| Normal goals reached | 12/12 | 12/12 |
| Smallest gap to a no-go zone | drove through it | **35 cm** |
| Goal inside the no-go zone | drove in | refused |
| Top speed in aisle A3 | 0.50 m/s | **0.20 m/s** |
| Top speed in the inbound bays | 0.50 m/s | **0.20 m/s** |
| Smallest gap to a rack or wall, normal goals | 7.5 cm | 6.3 cm |

![True paths, coloured by speed](zones/paths.png)

Raw data: [off](zones/zones_off.csv), [on](zones/zones_on.csv).

The zones also work together with the blocked-aisle memory (`memory:=true zones:=true`): the
same test passed 12/12 with the same speed limits ([data](zones/zones_and_memory.csv)). No aisle was
blocked in that run, so it only shows that the two layers load and run side by side.

The rules cost time: A2 to A1 across the crossing took 12.0 s (2.7 m) without them and
23.8 s (10.2 m) the long way round.

## What went wrong, and what we learned

1. **The zones failed silently.** On the first try the robot drove straight through the
   crossing. The mask topic had a relative name, which each costmap looked up inside its own
   namespace, so the mask never arrived. Nav2 logged a warning and carried on without the
   zones. The topic names are now absolute, and a unit test checks them. A real robot should
   refuse to move until its masks have arrived.
2. **Filters run after inflation.** Listed the usual way (under `filters`), a keepout zone
   isn't inflated, and the planner only looks at the robot's centre, so the body could hang
   over the edge. Here the keepout filter is a normal layer before the inflation layer.
3. **A global speed filter would react late.** The global costmap updates once a second, which is
   50 cm of driving. The speed filter sits in the local costmap (5 times a second), and the
   slow zones are drawn 30 cm larger so that braking is finished at the edge.

## Known limits

- **An impossible goal was refused clumsily** (now [fixed](behavior_tree.md)). Asked to go inside the no-go zone, the robot never
  entered it, but Nav2's standard recovery routine spun and backed up 15 times in 17 s before giving up,
  and came within 5 cm of a rack. AMR-0's own behaviour tree now
  tells "impossible" from "blocked" and refuses in about a second without moving.
- The limits apply while Nav2 follows a route. Recovery moves such as backing up aren't limited.
