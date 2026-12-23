"""Measure how smoothly the finished picture moves: per 2 s, frozen frames and uneven steps.
    ffmpeg -i FILM.mp4 -vf scale=640:360 -pix_fmt gray -f rawvideo - | python3 check_motion.py [first second]
"""
import sys
import cv2
import numpy as np
dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
t0 = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
prev, sp, n = None, [], 0


def report(end):
    s = np.array(sp); m = np.convolve(np.pad(s, 7, 'edge'), np.ones(15) / 15, 'valid')
    e = np.abs(s - m)[1:-1]
    print(f'{end - len(sp) / 60:6.1f}s  move {s.mean():5.2f} px  uneven {100 * np.median(e) / max(m.mean(), .3):3.0f}%  '
          f'worst {e.max():5.2f} px at {end - (len(sp) - 1 - int(e.argmax())) / 60:.2f}  frozen {int(((s < .25 * m) & (m > .8)).sum())}')


while True:
    b = sys.stdin.buffer.read(640 * 360)
    if len(b) < 640 * 360:
        break
    g = cv2.GaussianBlur(np.frombuffer(b, np.uint8).reshape(360, 640), (0, 0), 1)
    n += 1
    if prev is not None:
        fl = dis.calc(prev, g, None)[:250]
        # only where there are real edges: elsewhere the only thing to follow is film grain
        e = np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))[:250]
        k = e > max(40, np.percentile(e, 92))
        sp.append(float(np.median(np.hypot(fl[..., 0], fl[..., 1])[k])) * 3 if k.sum() > 200 else 0.0)
    prev = g
    if n % 120 == 0:
        report(t0 + n / 60)
        sp = []
