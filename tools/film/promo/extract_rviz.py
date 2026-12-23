#!/usr/bin/env python3
"""Turn the flat RViz recordings back into data for the 3D scenes (run in the nav2-amr box).

    python3 tools/film/promo/extract_rviz.py

media/footage/promo/data/mapping.npz   when each map cell was first seen free / as a wall, robot path
media/footage/promo/data/locate.npz    particle positions, laser points and robot pose over time

Everything comes from the recordings: map cells, particles and laser dots are read by colour
and converted to metres by lining the picture up with the finished map.
"""
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'media/footage/promo/data'
OUT.mkdir(parents=True, exist_ok=True)
RES, OX, OY = 0.05, -2.46, -5.467
pgm = cv2.imread(str(ROOT / 'src/amr_navigation/maps/warehouse.pgm'), 0)
occ = pgm == 0
MH, MW = pgm.shape


def frames(path, t0, t1, step):
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS)
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(t0 * fps))
    k = int(t0 * fps)
    nxt = t0
    while k / fps < t1:
        ok = cap.grab()
        if not ok:
            break
        if k / fps >= nxt - 1e-6:
            yield k / fps, cap.retrieve()[1]
            nxt += step
        k += 1


def calibrate(img):
    """Pixels per metre and pixel of the map origin, by sliding the finished map over the picture."""
    dark = (img.max(2) < 32).astype(np.float32)
    dark = cv2.GaussianBlur(dark, (0, 0), 1.5)
    best = None
    for ppm in np.arange(97.0, 101.01, 0.25):
        s = ppm * RES
        t = cv2.resize(occ.astype(np.float32), None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        pad = 120
        d = cv2.copyMakeBorder(dark, pad, pad, pad, pad, cv2.BORDER_CONSTANT)
        r = cv2.matchTemplate(d, t, cv2.TM_CCOEFF_NORMED)
        _, v, _, (x, y) = cv2.minMaxLoc(r)
        if best is None or v > best[0]:
            best = (v, ppm, x - pad, y - pad)
    v, ppm, x, y = best
    print(f'  fit {v:.3f}  {ppm:.2f} px/m  map corner at {x},{y}')
    return ppm, x, y + MH * RES * ppm                       # pixel of (OX, OY)


def to_world(px, cal):
    ppm, x0, y0 = cal
    return np.stack([OX + (px[:, 0] - x0) / ppm, OY + (y0 - px[:, 1]) / ppm], 1)


def robot(img):
    """Centre of the white body (whiter than free floor)."""
    w = (img.min(2) > 212).astype(np.uint8)
    w = cv2.morphologyEx(w, cv2.MORPH_CLOSE, np.ones((9, 9)))
    n, lab, st, c = cv2.connectedComponentsWithStats(w)
    if n < 2:
        return None
    i = 1 + st[1:, 4].argmax()
    return c[i] if st[i, 4] > 300 else None


def path_of(ts, ps, vmax=None):
    ok = [i for i, p in enumerate(ps) if p is not None]
    if vmax:                                    # drop picks that jump further than the robot can drive
        keep = [ok[0]]
        for i in ok[1:]:
            j = keep[-1]
            if np.hypot(*(ps[i] - ps[j])) < vmax * (ts[i] - ts[j]) + 0.15:
                keep.append(i)
        ok = keep
    return np.interp(ts, [ts[i] for i in ok], [ps[i][0] for i in ok]), \
        np.interp(ts, [ts[i] for i in ok], [ps[i][1] for i in ok])


print('mapping')
src = ROOT / 'media/footage/02_mapping_rviz.mp4'
last = [f for _, f in frames(src, 168, 172, 3)][0]
cal = calibrate(last)
ppm, x0, y0 = cal
gx = (x0 + (np.arange(MW) + 0.5) * RES * ppm)
gy = (y0 - (MH - np.arange(MH) - 0.5) * RES * ppm)
mx, my = np.meshgrid(gx, gy)
free_t = np.full((MH, MW), np.inf); occ_t = np.full((MH, MW), np.inf)
ts, ps = [], []
for t, f in frames(src, 0, 172, 0.2):
    c = cv2.remap(cv2.blur(f, (3, 3)), mx.astype(np.float32), my.astype(np.float32), cv2.INTER_NEAREST).astype(int)
    b, g, r = c[..., 0], c[..., 1], c[..., 2]
    grey = np.abs(r - b) < 14
    free = grey & (g > 170); wall = (c.max(2) < 45) & (c.max(2) < 38) | ((r > 200) & (g < 110) & (b < 130))
    free_t[free & np.isinf(free_t)] = t
    occ_t[wall & occ & np.isinf(occ_t)] = t
    ts.append(t); p = robot(f); ps.append(None if p is None else to_world(np.array([p]), cal)[0])
x, y = path_of(ts, ps, 0.9)
np.savez(OUT / 'mapping.npz', free_t=free_t, occ_t=occ_t, occ=occ, t=np.array(ts), x=x, y=y)
print('  walls timed', np.isfinite(occ_t).sum(), 'of', occ.sum(), ' free cells', np.isfinite(free_t).sum(),
      ' robot seen in', sum(p is not None for p in ps), 'of', len(ps))
print('  path', [(round(a), round(b, 1), round(c, 1)) for a, b, c in zip(ts[::50], x[::50], y[::50])])

print('localization')
src = ROOT / 'media/footage/03_localization_rviz.mp4'
cal = calibrate([f for _, f in frames(src, 262, 268, 3)][0])
ts, ps, parts, laser = [], [], [], []
rng = np.random.default_rng(1)
for t, f in frames(src, 186, 269, 0.1):
    b, g, r = f[..., 0].astype(int), f[..., 1].astype(int), f[..., 2].astype(int)
    blue = (b > 200) & (r < 90) & (g > 120)
    red = (r > 200) & (g < 110) & (b < 130)
    for m, store, n in ((blue, parts, 3000), (red, laser, 500)):
        yy, xx = np.nonzero(m)
        k = rng.choice(len(xx), min(n, len(xx)), replace=False) if len(xx) else np.zeros(0, int)
        store.append(to_world(np.stack([xx[k], yy[k]], 1).astype(float), cal).astype(np.float32))
    ts.append(t); p = robot(f); ps.append(None if p is None else to_world(np.array([p]), cal)[0])
x, y = path_of(ts, ps)
np.savez(OUT / 'locate.npz', t=np.array(ts), x=x, y=y,
         parts=np.array(parts, dtype=object), laser=np.array(laser, dtype=object), allow_pickle=True)
for i in range(0, len(ts), 40):
    q = parts[i]
    print(f'  {ts[i]:5.1f} s robot {x[i]:5.1f},{y[i]:5.1f}  particles {len(q):4d}  spread '
          f'{q.std(0).round(2) if len(q) else "-"}  mean {q.mean(0).round(1) if len(q) else "-"}')
