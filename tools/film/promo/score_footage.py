#!/usr/bin/env python3
"""Score the filmed clips: missing frames and camera shake, per 4-second window (run in the box).

    python3 tools/film/promo/score_footage.py media/footage/film/A_full_loop/lead ...

gap    longest hole between recorded frames in the window, s (0.04 = none missing)
miss   share of frames missing
shake  high-frequency sideways motion of the far background, pixels at 1920 wide
move   average image motion, so standing still is visible
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import cv2
import numpy as np


def score(d):
    d = Path(d)
    st = [l.split() for l in open(d / 'stamps.txt')]
    st = [(int(a), float(b)) for a, b in st if (d / f'{int(a):05d}.jpg').exists()]
    t = np.array([b for _, b in st]); t0 = t[0]
    dx, mv, prev = [], [], None
    for i, _ in st:
        g = cv2.imread(str(d / f'{i:05d}.jpg'), cv2.IMREAD_REDUCED_GRAYSCALE_8)
        g = g[:70].astype(np.float32)
        if prev is None:
            dx.append(0); mv.append(0)
        else:
            (x, y), _ = cv2.phaseCorrelate(prev, g, cv2.createHanningWindow(g.shape[::-1], cv2.CV_32F))
            dx.append(x * 8); mv.append(np.abs(prev - g).mean())
        prev = g
    dx, mv = np.array(dx), np.array(mv)
    pos = np.cumsum(dx)
    out = [str(d)]
    for s in np.arange(0, t[-1] - t0 - 4, 2):
        k = np.where((t - t0 >= s) & (t - t0 < s + 4))[0]
        p = pos[k]; w = min(15, len(p) // 2 * 2 - 1)
        sm = np.convolve(np.pad(p, w // 2, 'edge'), np.ones(w) / w, 'valid')
        out.append(f'{s:5.0f} gap {np.diff(t[k]).max():.2f} miss {1 - len(k) / 100:4.0%} '
                   f'shake {np.sqrt(((p - sm)[4:-4] ** 2).mean()):5.1f} pan {p[-1] - p[0]:7.0f} move {mv[k].mean():4.1f} dark {0}')
    return '\n'.join(out)


if __name__ == '__main__':
    with ProcessPoolExecutor() as ex:
        for r in ex.map(score, sys.argv[1:]):
            print(r)
