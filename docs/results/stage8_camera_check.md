# Stage 8: checking the shelf with the camera

**Goal.** Navigation says "I am where I was told to go". That is only as good as the
station list and the localization. A warehouse robot should check that the shelf it is
parked at is really the one it was sent to, before it picks anything up.

## How it works

- **Labels.** Every shelf station has its own ArUco marker (4×4 dictionary, 16 cm
  square, centre 30 cm off the floor) on the shelf face. `design/build_markers.py` makes
  the images; `design/build_warehouse.py` places them and writes each station's marker
  number into `shelves.yaml`, so the world and the station list can't disagree.
- **Camera.** 640×480 at 5 frames a second, in the housing on top of the mast, looking
  back over the forks and 35° down: the robot parks with its back to the shelf, so the
  label is in the middle of the picture. Its ROS bridge is *lazy*: Gazebo only renders
  the camera while something is subscribed, so the rest of the time it costs nothing.
- **Check.** `amr_mission/marker_check.py` subscribes for 3 frames, runs OpenCV's ArUco
  detector (works with OpenCV 4.6 on Ubuntu 24.04 and the newer 4.7+ API) and compares
  the numbers it sees with the station's. The mission runner calls it at every shelf
  stop when started with `--check-labels`; a mismatch makes the stop `WRONG_STATION`.

```bash
ros2 run amr_mission mission_runner --mission restock_A --check-labels --label-images checks/
```

## Results

**Standing still at six shelves** (robot placed exactly on the station, both sides of
the racks): 6/6 labels read correctly, no other label in view.

**Driving missions** (restock_A + cross_aisle, [csv](stage8_labels_correct.csv)):
8/8 stops reached, **5/5 shelf labels confirmed** after real navigation, with the robot
2.9–9.8 cm from the station.

**Wrong shelf** ([csv](stage8_labels_wrong_station.csv)): the station list was edited so
that B-3S pointed one bay (1.3 m) too far west, the kind of error a typo in a config file
makes. Navigation was perfectly happy: it reached "B-3S" 3.6 cm from the (wrong)
station. The camera was not:

> `B-3S: WRONG_STATION ... (expected label 13, saw [12])`

The mission carried on and confirmed the next two shelves. Without the camera that stop
would have been logged as a success.

![What the camera saw](../../media/08_camera_checks.jpg)

## Limits

- Labels are clean, flat and well lit in simulation. Real labels get dirty, torn and
  glare-washed; the 3-frame vote helps, but it has not been tested against that.
- The check confirms *which* shelf, not how well the forks line up with it. The marker's
  pose in the image could measure that too (the camera is calibrated in simulation).

## Footage

- `media/08_wrong_shelf_caught.mp4`: the robot drives to the wrong bay, then what its camera saw
- `media/08_camera_checks.jpg`: three confirmed labels and the caught mistake
