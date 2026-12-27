# Impossible or only blocked: own behaviour-tree nodes

**Goal.** When Nav2 can't find a path, its stock behaviour tree always reacts the same way:
clear the costmaps, spin, wait, back up, again and again. That is wrong in two cases:

- **The goal can never be reached** (inside a rack or a no-go zone). Moving can't help, and
  the moves themselves brought the robot within 6 cm of a rack.
- **A remembered blockage is out of date.** Clearing the costmaps doesn't touch the
  [memory layer](stage7_blocked_aisle_memory.md), so the goal fails until the memory fades.

## How it works

The package `amr_bt_nodes` has two C++ BehaviorTree.CPP nodes and the tree that uses them.
`navigation.launch.py` uses this tree for every single goal.

- **`GoalImpossible`** takes the saved map plus the no-go zones, keeps 20 cm away from
  everything on them, and searches for any route from the robot to within 30 cm of the goal
  (the planner's own tolerance). It ignores what the laser sees: if there is no route even
  with every temporary obstacle gone, the goal is impossible. If it can't tell (no map yet,
  robot position unknown), it says so and the robot keeps trying.
- **`ForgetBlockedMemory`** asks the memory layer to forget. If the layer isn't running, it
  fails quietly and the tree goes on to the next step.

What the tree does now ([`amr_navigate.xml`](../../src/amr_bt_nodes/behavior_trees/amr_navigate.xml)):

| What failed | Reaction |
|---|---|
| No path, and none can exist | give up at once, standing still |
| No path, but one could exist | clear costmaps → forget remembered blockages → wait 5 s → only then spin or back up |
| The path follower | Nav2's usual clear, spin, wait, back up |

## Results

All measured from Gazebo's exact robot pose, in simulation.

**Impossible or blocked goals** (`tools/tests/refusal_test.py`, three repeats of each case;
the ranges cover all of them):

| | Stock tree | AMR-0's tree |
|---|---|---|
| Impossible goal (9 runs each): time to give up | 16–19 s | **0.2–0.9 s** |
| ... turned on the spot | 190–198° | **0°** |
| ... backed up | 33–35 cm | **0 cm** |
| ... smallest gap to a rack | 5–7 cm | **67 cm** (where it started) |
| Crate on the goal for 12 s (3 runs each) | arrived 3/3, 22–24 s | arrived 3/3, 22–23 s |

**Out-of-date memory** (`tools/tests/stale_memory_test.py`, three runs each, a plain Nav2
goal with no mission runner): a crate is remembered on the robot's spot at shelf A-3S and
then removed out of sight.

| | Stock tree | AMR-0's tree |
|---|---|---|
| Reached the shelf | 0/3 (gave up after 15–18 s) | **3/3** in 27–31 s, stopping 3–6 cm from it |

This used to be handled by the mission runner. It now works for every single goal, including
one clicked in RViz, so the code was removed from the runner.

**Nothing else got worse:** the [zones test](zones.md) passed again (12/12 goals, all
checks), and all 10 missions reached 42/42 stops, 41 of them on the first attempt.

**A weak spot this uncovered: charger 1.** One mission stop, charger 1 to D-2S, needed a second
attempt. To see whether the new tree was to blame, the trip charger 1 → D-2S was repeated six
times with each tree:

| | Stock tree | AMR-0's tree |
|---|---|---|
| Trips from charger 1 that reached D-2S | 3/6 | 2/6 |

So the tree wasn't the cause: the robot often got stuck there with either one. The controller
stopped because it predicted a collision.

**Fixed.** When the robot turned round to leave, its forks passed about 5 cm from the charger;
every other station leaves at least 24 cm. With the 2 cm margin on the robot's outline, the
5 cm map cells and a stop a few centimetres off, that was not enough. Both charger stops moved
20 cm further out (`CHARGER_STOP` in `design/build_warehouse.py`), and a new unit test checks
the turning room at every station; the old one only checked the parked position.

| After the fix | Stops reached on the first attempt |
|---|---|
| Charger 1 → D-2S, 12 round trips | 24/24 |
| Charger 2 → D-2S, 12 round trips | 24/24 |
| All 10 missions, twice | 84/84 |

The 42/42 of [Stage 5](stage5_missions.md) was a single run with the old stops, so it had some
luck in it. These runs replace it ([data](charger_stops.csv)).

Raw data: [refusals](behavior_tree/refusals.csv), [memory](behavior_tree/stale_memory.csv),
[missions](behavior_tree/missions.csv), [charger leg](behavior_tree/charger_leg.csv).

## What went wrong, and what we learned

1. **The first answer was always "can't tell".** The first time a node checks its
   subscriptions, the map has often not arrived yet. A unit test caught it. The node now
   waits up to 0.2 s for the map and the zones.
2. **Nav2's own service node would have broken normal runs.** `BtServiceNode` throws an error
   while the tree loads if its service is missing, so one tree couldn't have worked both with
   and without the memory layer. The node here checks at the moment it is needed.
3. **The first "blocked goal" test was wrong.** With a crate in an aisle, the robot drove 23 m
   round to try the other side: it had only seen the near face, so that was reasonable. The
   crate now stands in a corner, where the robot sees both open sides.
4. **The laptop went to sleep during a test**, and Nav2 restarted itself on waking. The
   interrupted repeat was thrown away and run again.

## Known limits

- For a goal that is only blocked, the new tree is no better than the stock one: both
  arrived. It waits once before moving, then spins and backs up like the stock tree.
- `GoalImpossible` treats the robot as a circle, as the planner does. A goal that its
  centre could reach but its forks couldn't isn't recognised as impossible.
- Routes with several goals at once (`NavigateThroughPoses`) still use Nav2's stock tree.
