"""Measure a music track: tempo, where the beats fall, and how its loudness and brightness change every 8 s.
usage: tempo.py FILE.wav ...   (mono 22050 Hz)"""
import sys
import numpy as np
from scipy.io import wavfile

for f in sys.argv[1:]:
    r, x = wavfile.read(f)
    x = x / 32768
    h, n = 256, 1024
    starts = range(0, len(x) - n, h)
    S = np.array([np.abs(np.fft.rfft(x[i:i + n] * np.hanning(n))) for i in starts], np.float32)
    on = np.maximum(np.diff(np.log1p(20 * S), axis=0), 0).sum(1)
    on -= np.convolve(on, np.ones(87) / 87, 'same')
    t = (np.arange(len(on)) + 1) * h / r + n / 2 / r
    best = max(((abs((on * np.exp(-2j * np.pi * t * b / 60)).sum()), b) for b in np.arange(60, 180, .02)))
    b = best[1]
    ph = -np.angle((on * np.exp(-2j * np.pi * t * b / 60)).sum()) / (2 * np.pi) * 60 / b
    print(f"{f.split('/')[-1]}: {b:.2f} bpm, first beat {ph % (60 / b):.3f}s, strength {best[0] / np.abs(on).sum():.2f}")
    k = 8 * r
    fr = np.fft.rfftfreq(n, 1 / r)
    print('   level dB  ', ' '.join(f'{20 * np.log10(np.sqrt((x[i:i + k] ** 2).mean()) + 1e-6):4.0f}' for i in range(0, len(x) - k, k)))
    print('   bright Hz ', ' '.join(f'{(S[i // h:(i + k) // h] * fr).sum() / S[i // h:(i + k) // h].sum():4.0f}' for i in range(0, len(x) - k, k)))
    # biggest changes in sound between one 2 s stretch and the next: where new sections start
    m = 2 * r // h
    F = np.array([np.log1p(20 * S[i:i + m]).mean(0) for i in range(0, len(S) - m, m // 4)])
    d = np.linalg.norm(F[4:] - F[:-4], axis=1)
    top = sorted(np.argsort(-d)[:14])
    print('   changes at', ' '.join(f'{(i + 4) * (m // 4) * h / r:.1f}' for i in top))
