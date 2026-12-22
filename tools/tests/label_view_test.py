#!/usr/bin/env python3
"""Stage 8 check: can the mast camera read the shelf labels?

Needs only the simulator (ros2 launch amr_gazebo sim.launch.py gui:=false).
Puts the robot exactly at shelf stations (and some deliberately wrong spots), grabs camera
frames, and reports which label it reads. Saves each view as a JPG for the report.

    python3 tools/tests/label_view_test.py OUT_DIR [station ...]
"""
import math
import sys
from pathlib import Path

import cv2
import rclpy
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/amr_mission'))
from amr_mission.marker_check import MarkerCheck, image_to_gray  # noqa: E402
from sim_tools import teleport  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    stations = yaml.safe_load(open(ROOT / 'src/amr_mission/config/shelves.yaml'))['stations']
    shelves = [k for k, v in stations.items() if 'marker' in v]
    names = sys.argv[2:] or shelves
    rclpy.init()
    node = rclpy.create_node('label_view_test')
    check = MarkerCheck(node, frames=3, timeout=15.0)
    good = 0
    for name in names:
        s = stations[name]
        teleport(s['x'], s['y'], math.radians(s['yaw']))
        check.seen()                       # throw away frames taken mid-move
        ids, n = check.seen()
        ok = s['marker'] in ids and len(ids) == 1
        good += ok
        print(f"station={name} marker={s['marker']} seen={sorted(ids)} frames={n} "
              f"{'OK' if ok else 'FAIL'}", flush=True)
        if check.last_image is not None:
            gray = image_to_gray(check.last_image)
            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            cv2.putText(img, f'{name}: expect {s["marker"]}, read {sorted(ids)}', (12, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 0) if ok else (0, 0, 255), 2)
            cv2.imwrite(str(out / f'{name}.jpg'), img)
    print(f'RESULTS: {good}/{len(names)} labels read correctly')
    teleport(0, 0, 0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
