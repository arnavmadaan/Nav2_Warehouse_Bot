#!/usr/bin/env python3
"""Stage 3 test: does AMCL keep the robot in the right place on the saved map?

Needs: ros2 launch amr_navigation localization.launch.py
Runs three checks and prints a results table:
  1. lap      every aisle, AMCL pose vs true pose at 13 checkpoints
  2. slip     push into a wall so the wheels spin, then see if the laser corrects it
  3. kidnap   pick the robot up, put it in another aisle, and tell AMCL it is lost
              (particles spread over the whole map); drive until it finds itself
"""
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import rclpy  # noqa: E402
from std_srvs.srv import Empty  # noqa: E402

from sim_tools import Robot, angle_diff, teleport, truth  # noqa: E402

LAP = [(0, 2.8), (10.8, 2.8), (10.8, 0), (6.75, 0), (6.75, 2.8), (6.75, 0), (0.3, 0),
       (0.3, -2.5), (10.8, -2.5), (10.8, -4.65), (1, -4.65), (-0.6, -3.6), (0, 0)]
PARTS = [a for a in sys.argv[1:] if a in ('lap', 'slip', 'kidnap')] or ['lap', 'slip', 'kidnap']
MARKS = next((open(a, 'w') for a in sys.argv[1:] if a.endswith('.txt')), None)   # wall-clock marks for filming


def mark(name):
    if MARKS:
        MARKS.write(f'{name} {time.time():.2f}\n')
        MARKS.flush()


def check(r, label, odom=True):
    r.stop()
    p = r.map_pose()
    err, head, t = r.error_to_truth(p)
    o = r.odom_pose()       # wheels + IMU alone (odom started at the map origin)
    extra = (f'   (wheels+IMU alone {100 * math.hypot(o[0] - t[0], o[1] - t[1]):6.1f} cm, '
             f'heading {math.degrees(angle_diff(o[2], t[2])):6.1f} deg)') if odom else ''
    print(f'  {label:28} AMCL error {100 * err:6.1f} cm  heading {head:6.2f} deg{extra}', flush=True)
    return err, abs(head)


def main():
    r = Robot('localization_test')
    r.wait_ready(need_map=True)
    r.stop(2)
    results = {}

    if 'lap' in PARTS:
        lap(r, results)
    if 'slip' in PARTS:
        slip(r, results)
    if 'kidnap' in PARTS:
        kidnap(r, results)
    report(results)
    r.stop()


def lap(r, results):
    print('1. lap through every aisle (AMCL pose vs truth)')
    mark('lap_start')
    t0, w0 = r.now(), time.time()
    errs = [check(r, 'start')]
    for x, y in LAP:
        r.drive_to(x, y)
        errs.append(check(r, f'({x}, {y})'))
    results['lap'] = (max(e for e, _ in errs), max(h for _, h in errs))
    print(f'  lap: {r.now() - t0:.0f} s sim, real-time factor {(r.now() - t0) / (time.time() - w0):.2f}, '
          f'closest laser reading {r.closest:.2f} m')
    mark('lap_end')



def slip(r, results):
    print('2. wheel slip: push into the west wall for 4 s')
    mark('slip_start')
    r.drive_to(-1.2, -0.6)
    r.drive_to(-1.6, -0.6, tol=0.08)          # face the wall
    check(r, 'at the wall, before pushing')
    r.go(0.4, 0, 4.0)                          # wheels spin against the wall
    e_now, _ = check(r, 'right after pushing')
    r.go(-0.3, 0, 2.5)                         # back off and give AMCL new scans
    check(r, 'backed off')
    r.drive_to(0.0, -0.6)
    check(r, 'at (0, -0.6)')
    r.drive_to(0.0, 0.0)
    e_after, h_after = check(r, 'after driving 2 m on')
    results['slip'] = (e_now, e_after)
    mark('slip_end')



def kidnap(r, results):
    print('3. kidnapped robot: moved to aisle A1, AMCL told it is lost')
    mark('kidnap_start')
    r.stop(1)
    teleport(2.6, 2.8, 0.0)                    # west end of aisle A1, facing east
    r.stop(2)
    client = r.node.create_client(Empty, '/reinitialize_global_localization')
    client.wait_for_service(timeout_sec=10)
    fut = client.call_async(Empty.Request())
    rclpy.spin_until_future_complete(r.node, fut, timeout_sec=10)
    mark('kidnap_lost')
    # Drive along A1 with the wheels alone (we can't use the map pose: it's lost).
    # Odometry is continuous, so steer to targets given relative to where we were dropped.
    ox, oy, oyaw = r.odom_pose()
    t = truth()
    def odom_target(wx, wy):
        dx, dy = wx - t[0], wy - t[1]
        c, s = math.cos(oyaw - t[2]), math.sin(oyaw - t[2])
        return ox + c * dx - s * dy, oy + s * dx + c * dy
    found_at = None
    # Through the gap in rack B, along A2 and up past the office: the far end has
    # landmarks (office, roller door) that the look-alike middle of the aisles lacks.
    for wx, wy in [(4.4, 2.8), (6.75, 2.8), (6.75, 1.4), (6.75, 0.0), (9.5, 0.0),
                   (10.8, 0.6), (10.8, 2.8), (8.5, 2.8)]:
        tx, ty = odom_target(wx, wy)
        end = r.now() + 60
        while r.now() < end:
            r.drive_to(tx, ty, pose_fn=r.odom_pose, vmax=0.35, timeout=1.0)
            p = r.odom_pose()
            if math.hypot(p[0] - tx, p[1] - ty) < 0.12:
                break
        e, h = check(r, f'at ({wx}, {wy})', odom=False)
        if found_at is None and e < 0.2:
            found_at = (wx, wy)
    results['kidnap'] = (found_at, e)
    mark('kidnap_end')


def report(results):
    print('\nRESULTS')
    if 'lap' in results:
        print(f"  lap: worst position error {100 * results['lap'][0]:.1f} cm, worst heading {results['lap'][1]:.2f} deg")
    if 'slip' in results:
        print(f"  slip: {100 * results['slip'][0]:.1f} cm off just after slipping, "
              f"{100 * results['slip'][1]:.1f} cm after driving on")
    if 'kidnap' in results:
        print(f"  kidnap: first within 20 cm at {results['kidnap'][0]}, final error {100 * results['kidnap'][1]:.1f} cm")


if __name__ == '__main__':
    main()
