# Stage 5: missions

**Goal.** Turn "drive to a point" into warehouse work: named stations (shelf faces,
inbound and outbound bays, chargers) and missions that visit them in order, with every
stop logged.

## How it works

- `src/amr_mission/config/shelves.yaml` lists 42 stations. It is **generated** by
  `design/build_warehouse.py`, the same script that builds the warehouse, so a station can
  never drift away from its shelf. At a shelf the robot parks with its back (forks and mast
  camera) to the shelf, robot centre 0.75 m from the shelf face.
  Aisle A3 has no shelf stations: at 1.2 m wide, turning round in it would leave about
  10 cm each side.
- `config/missions.yaml` lists 10 missions.
- `mission_runner` sends each stop to Nav2's `NavigateToPose`. If a stop fails it clears
  the costmaps and tries once more, then gives up on that stop and carries on with the
  mission. Every stop becomes a CSV row: result, attempts, time, distance, stop error,
  heading error, recoveries.
- A unit test checks that every mission names real stations and that the robot's outline
  at every station clears racks and walls by more than 8 cm.

```bash
ros2 launch amr_mission mission.launch.py mission:=restock_A     # one mission
ros2 launch amr_mission mission.launch.py mission:=all           # all ten
```

## Results: all 10 missions, one run (filmed)

**42 of 42 stops reached, all on the first attempt.** 300 m driven in 15.4 minutes.
Later repeats showed that the robot could get stuck leaving a charger. After that was
[fixed](behavior_tree.md), all ten missions were run twice more: 84/84, all on the first attempt.

| Mission | Stops | Reached | Distance | Time | Worst stop error | Recoveries |
|---|---|---|---|---|---|---|
| restock_A | IN-1 → A-2S → A-5S → home | 4/4 | 22.6 m | 70 s | 6.1 cm | 3 |
| restock_B | IN-2 → B-1N → B-5S → home | 4/4 | 21.3 m | 70 s | 6.7 cm | 1 |
| pick_to_out | C-3N → OUT-1 → B-2S → OUT-2 → home | 5/5 | 40.0 m | 112 s | 7.4 cm | 0 |
| long_haul | IN-3 → D-6S → OUT-3 → A-6S → home | 5/5 | 36.4 m | 105 s | 8.2 cm | 0 |
| cross_aisle | B-3S → A-4S → C-4N → home | 4/4 | 19.0 m | 70 s | 9.9 cm | 2 |
| charge | charger-1 | 1/1 | 3.6 m | 11 s | 4.5 cm | 0 |
| south_run | D-2S → D-4S → OUT-3 → home | 4/4 | 27.8 m | 94 s | 10.2 cm | 4 |
| shelf_tour | A-1S → B-2N → C-2N → D-3S → home | 5/5 | 35.1 m | 122 s | 7.1 cm | 4 |
| out_and_back | OUT-2 → IN-1 → OUT-1 → home | 4/4 | 54.2 m | 152 s | 8.5 cm | 21 |
| full_loop | A-3S → B-6N → C-6N → D-5S → charger-2 → home | 6/6 | 39.5 m | 118 s | 10.3 cm | 0 |
Stop error here is what the robot *believes* (AMCL), median 5.7 cm. Stage 4 measured the
true stop error against Gazebo's ground truth: 2–13 cm.

## A problem the missions found

`out_and_back`'s second stop (outbound bay 2 to inbound bay 1) took 60 s and 17
recoveries. The route planner (NavFn in A\* mode) failed 17 times in a row with *"Failed to
create a plan from potential when a legal potential was found"*. The robot was parked in
the outbound bay with the east wall close behind it. A\* in NavFn is known to fail like this
when the start sits in high cost. Switched NavFn back to its default Dijkstra search and
reran three missions ([csv](stage5_missions_dijkstra_check.csv)):

| | A\* (run above) | Dijkstra |
|---|---|---|
| out_and_back + south_run + restock_A stops reached | 12/12 | 12/12 |
| recoveries on those 12 stops | 28 | **3** |
| outbound bay 2 → inbound bay 1 | 59.5 s, 17 recoveries | 36.6 s, 0 recoveries |
| planner errors | 17 | **0** |

Dijkstra searches the whole map rather than heading for the goal, which on this 15 × 10 m
map costs nothing that matters.

## Footage

- `media/05_missions_side_by_side_8x.mp4`: all ten missions, RViz beside the top view, 8x speed
- `media/amr0_missions.gif`: the first missions from above, for the README
- `media/footage/05_missions_{rviz,topdown}.mp4`: full length (15 min)
