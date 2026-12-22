# Stage 3: localization on the saved map (AMCL)

**Run:** `ros2 launch amr_navigation localization.launch.py`, then `python3 tools/tests/localization_test.py`
**Measured against:** Gazebo's true robot pose. Three runs on 22 Dec 2026.

## Settings changed from Nav2's defaults
| Setting | Default | AMR-0 | Why |
|---|---|---|---|
| `alpha1`–`alpha5` | 0.2 | 0.1 | The EKF odometry is good; trust it more |
| `laser_max_range` | 100 | 12 | The real sensor's range |
| `max_particles` | 2000 | 5000 | Enough to cover the whole map when lost (KLD sampling drops to ~500 once it knows where it is) |
| `recovery_alpha_slow/fast` | 0 / 0 | 0.001 / 0.1 | Lets a lost robot inject random guesses and find itself |
| `set_initial_pose` | false | true, (0, 0, 0) | The robot always starts at the map origin |
| `update_min_d` | 0.25 | 0.2 | Update a little more often |

## Results
| Test | Result |
|---|---|
| Lap of every aisle, 13 checkpoints | Worst error **11.2 cm / 9.3 cm** (two runs), heading within 2.7° |
| Wheels spin 4 s against a wall | Right after: AMCL **90–103 cm** off, wheels+IMU alone 110–119 cm. After 2 m of driving: AMCL **4–9 cm**; wheels+IMU stay ~110 cm off for good |
| Kidnapped (dropped in aisle A1, told it is lost) | 2000 particles: **failed**, settled 2.5 m off in the wrong aisle. 5000 particles: found itself after **4.7 m** in one run and **11 m** in another, then stayed within 1–9 cm |

## What this shows
- In clean driving, AMCL is *less* precise than wheels+IMU (about 5 cm vs 1 cm here) because it can only be as good as the map, whose walls are 3–9 cm off. Its value is that its error **doesn't grow**: wheels+IMU drift forever, AMCL is pulled back by every scan.
- **Perceptual aliasing** again: the middle of every aisle looks the same, so a lost robot first locks onto a look-alike aisle. It only becomes sure near distinctive places (the gap in rack B, the office and the roller door at the east end).
- In the first run, the wheels+IMU estimate drifted 9.6 m after the slip test. This didn't happen again in two reruns (it stayed at ~1.1 m), so the cause was not confirmed. Most likely the robot was driven into the wall a second time while AMCL was still wrong.

## Footage
`media/03_lost_robot_side_by_side_2x.mp4` (preview). Full length in `media/footage/03_localization_*.mp4`.
