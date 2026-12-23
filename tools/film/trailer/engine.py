"""Film engine for the AMR-0 trailer: smooth footage, grading, animated type and pinned labels.

Runs in the nav2-amr box (OpenCV, Pillow). The edit itself is in cut.py.
Times called v are seconds on the finished film.
"""
import json
import math
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
FOOT = ROOT / 'media/footage'
W, H, FPS = 1920, 1080, 60
AMBER = np.array([1.0, 0.62, 0.16], np.float32)
WHITE = np.array([1.0, 1.0, 1.0], np.float32)
FONT_DIRS = [Path('/run/host/usr/share/fonts'), Path('/usr/share/fonts')]


# ------------------------------------------------------------------ timing curves
def clamp(u):
    return min(1.0, max(0.0, u))


def smooth(u):
    u = clamp(u)
    return u * u * u * (u * (6 * u - 15) + 10)


def out_expo(u):
    u = clamp(u)
    return 1.0 if u >= 1 else 1 - 2 ** (-10 * u)


# ------------------------------------------------------------------ footage
class Clip:
    """A filmed or rendered sequence that can be sampled at any moment, not just at its frames.

    Between two recorded frames the picture is rebuilt from the motion between them, so frames
    the simulator never delivered, and slow motion, both look continuous.
    """
    def __init__(self, src, fps=25.0, rig=False, mask_at=None):
        d = FOOT / src
        if (d / 'stamps.txt').exists():
            rows = [l.split() for l in open(d / 'stamps.txt')]
            rows = [(d / f'{int(a):05d}.jpg', float(b)) for a, b in rows]
            rows = [r for r in rows if r[0].exists()]
            self.files = [r[0] for r in rows]
            t = np.array([r[1] for r in rows])
            self.t = t - t[0]
        else:
            self.files = sorted(p for p in d.iterdir() if p.suffix == '.png' and p.stem.isdigit())
            self.t = np.arange(len(self.files)) / fps
        self.mask_at = mask_at
        self.rig = rig                      # camera is fixed to the robot: robot pixels never move
        self.pair = None
        self.img = {}
        self.mask = None

    def load(self, i):
        if i not in self.img:
            if len(self.img) > 3:
                self.img.pop(next(iter(self.img)))
            self.img[i] = cv2.imread(str(self.files[i]))
        return self.img[i]

    def robot_mask(self, s):
        """Pixels that stay the same while the world goes past: the robot itself."""
        k = np.linspace(np.searchsorted(self.t, max(0, s - 2.5)), np.searchsorted(self.t, s + 2.5) - 1, 24).astype(int)
        st = np.stack([cv2.resize(cv2.imread(str(self.files[min(i, len(self.files) - 1)])), (W // 2, H // 2),
                                  interpolation=cv2.INTER_AREA) for i in k]).astype(np.float32)
        dev = np.abs(st - np.median(st, 0)).mean(3)
        still = (np.percentile(dev, 80, axis=0) < 5).astype(np.uint8)
        still = cv2.morphologyEx(still, cv2.MORPH_OPEN, np.ones((5, 5)))
        still = cv2.morphologyEx(still, cv2.MORPH_CLOSE, np.ones((9, 9)))
        n, lab, stat, _ = cv2.connectedComponentsWithStats(still)
        keep = np.zeros_like(still)
        for j in range(1, n):
            x, y, w, h, a = stat[j]
            if a > 1500 and y + h > H // 2 * 0.62 and y > 20:      # skip sky and walls at the top
                keep[lab == j] = 1
        return cv2.GaussianBlur(cv2.resize(keep.astype(np.float32), (W, H)), (0, 0), 1.6)[..., None]

    def at(self, s):
        s = min(max(s, 0.0), self.t[-1])
        j = int(np.clip(np.searchsorted(self.t, s, 'right'), 1, len(self.t) - 1))
        i = j - 1
        w = (s - self.t[i]) / (self.t[j] - self.t[i])
        if w < 0.02 or w > 0.98:
            return self.load(i if w < 0.5 else j)
        a, b = self.load(i), self.load(j)
        if self.pair != (i, j):
            ga, gb = (cv2.cvtColor(cv2.resize(x, (W // 2, H // 2), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
                      for x in (a, b))
            dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
            dis.setFinestScale(1)
            f = dis.calc(ga, gb, None); g = dis.calc(gb, ga, None)
            self.flow = [cv2.resize(x, (W, H)) * 2 for x in (f, g)]
            self.pair = (i, j)
        fab, fba = self.flow
        gx, gy = GRID
        ta = -(1 - w) * w * fab + w * w * fba
        tb = (1 - w) ** 2 * fab - w * (1 - w) * fba
        A = cv2.remap(a, gx + ta[..., 0], gy + ta[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32)
        B = cv2.remap(b, gx + tb[..., 0], gy + tb[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32)
        # where the two disagree (something was hidden), trust the nearer frame
        diff = cv2.GaussianBlur(np.abs(A - B).mean(2), (0, 0), 2.0)
        soft = np.clip((diff - 10) / 30, 0, 1)
        ww = w + ((1.0 if w > 0.5 else 0.0) - w) * soft
        out = A + (B - A) * ww[..., None]
        if self.rig:
            if self.mask is None:
                self.mask = self.robot_mask(s if self.mask_at is None else self.mask_at)
            still = a.astype(np.float32) * (1 - w) + b.astype(np.float32) * w
            out = out + (still - out) * self.mask
        return np.clip(out, 0, 255).astype(np.uint8)


GRID = tuple(g.astype(np.float32) for g in np.meshgrid(np.arange(W), np.arange(H)))


def move(img, zoom=1.0, cx=0.5, cy=0.5, dx=0.0, dy=0.0):
    """Zoom about a point, with sub-pixel accuracy so slow moves glide."""
    if zoom == 1.0 and not dx and not dy:
        return img, lambda p: p
    M = np.array([[zoom, 0, (1 - zoom) * cx * W + dx], [0, zoom, (1 - zoom) * cy * H + dy]], np.float32)
    out = cv2.warpAffine(img, M, (W, H), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
    return out, lambda p: (p[0] * zoom + M[0, 2], p[1] * zoom + M[1, 2])


# ------------------------------------------------------------------ look
def curve(points):
    x, y = zip(*points)
    from scipy.interpolate import PchipInterpolator
    return np.clip(PchipInterpolator(x, y)(np.linspace(0, 1, 256)), 0, 1).astype(np.float32)


_yy, _xx = np.mgrid[0:H, 0:W].astype(np.float32)
_r = np.hypot((_xx - W / 2) / (W / 2), (_yy - H / 2) / (H / 2))
VIGNETTE = (1 - 0.42 * np.clip(_r - 0.35, 0, None) ** 1.7)[..., None].astype(np.float32)
SIM_CURVES = [curve(p) for p in (                                       # B, G, R: dark, cool, contrasty
    [(0, 0.012), (0.2, 0.075), (0.45, 0.225), (0.7, 0.47), (0.86, 0.78), (1, 0.98)],
    [(0, 0.006), (0.2, 0.060), (0.45, 0.198), (0.7, 0.445), (0.86, 0.77), (1, 0.98)],
    [(0, 0.004), (0.2, 0.052), (0.45, 0.186), (0.7, 0.430), (0.86, 0.76), (1, 0.98)])]


def grade(img, kind):
    if kind == 'sim':
        # near-grey areas: drop the faint colour steps left by the camera's JPEGs, or grading turns them into stripes
        f = img.astype(np.float32)
        lum = f @ np.array([0.114, 0.587, 0.299], np.float32)
        near = 1 - np.clip((f.max(2) - f.min(2) - 9) / 9, 0, 1)
        img = np.clip(f + (lum[..., None] * np.array([1.012, 1.0, 0.994], np.float32) - f) * near[..., None], 0, 255)
        lo = img.astype(np.uint8); fr = img - lo
        x = np.dstack([SIM_CURVES[c][lo[..., c]] * (1 - fr[..., c]) + SIM_CURVES[c][np.minimum(lo[..., c], 254) + 1] * fr[..., c] for c in range(3)])
        g = x.mean(2, keepdims=True)
        x = g + (x - g) * 1.25
        x = x * VIGNETTE
    elif kind == 'world':
        x = (img.astype(np.float32) / 255.0)
        x = np.clip(x * 1.10, 0, 1) * (0.35 + 0.65 * VIGNETTE)
    else:
        x = img.astype(np.float32) / 255.0 * (0.5 + 0.5 * VIGNETTE)
    # bloom: light spills softly around the brightest parts
    s = cv2.resize(np.clip(x, 0, 1), (W // 4, H // 4), interpolation=cv2.INTER_AREA)
    s = np.clip(s - 0.62, 0, 1) * 1.6
    b = cv2.GaussianBlur(s, (0, 0), 5) * 0.35 + cv2.GaussianBlur(s, (0, 0), 22) * 0.30
    x = x + cv2.resize(b, (W, H), interpolation=cv2.INTER_LINEAR) * (0.8 if kind != 'sim' else 0.35)
    return np.clip(x, 0, 1).astype(np.float32)


# ------------------------------------------------------------------ type
@lru_cache(None)
def font(size, weight=600):
    for d in FONT_DIRS:
        p = d / 'Adwaita/AdwaitaSans-Regular.ttf'
        if p.exists():
            f = ImageFont.truetype(str(p), size)
            axes = f.get_variation_axes()
            f.set_variation_by_axes([min(max({'wght': weight}.get(_tag(a), a['maximum'] if 'ptical' in str(a['name']) else a['default']),
                                             a['minimum']), a['maximum']) for a in axes])
            return f
    raise SystemExit('Adwaita Sans not found')


def _tag(a):
    n = a['name'].decode() if isinstance(a['name'], bytes) else a['name']
    return 'wght' if n.lower().startswith('weight') else n


SS = 2      # type is drawn at twice the size and placed with sub-pixel accuracy


@lru_cache(None)
def word_art(text, size, weight, track):
    """One word as a coverage mask at double size: (mask, advance, ascent)."""
    f = font(size * SS, weight)
    x, xs = 0.0, []
    for i, ch in enumerate(text):
        xs.append(x)
        x += f.getlength(text[i:i + 2]) - f.getlength(text[i + 1:i + 2]) if i + 1 < len(text) else f.getlength(ch)
        x += track * size * SS
    pad = 8 * SS
    asc, desc = f.getmetrics()
    im = Image.new('L', (int(x) + 2 * pad, asc + desc + 2 * pad), 0)
    d = ImageDraw.Draw(im)
    for ch, a in zip(text, xs):
        d.text((pad + a, pad), ch, font=f, fill=255)
    return np.asarray(im, np.float32) / 255.0, x / SS, asc / SS, pad / SS


def text_width(text, size, weight=600, track=-0.018):
    sp = font(size * SS, weight).getlength(' ') / SS + track * size
    return sum(word_art(w, size, weight, track)[1] for w in text.split(' ')) + sp * (len(text.split(' ')) - 1)


def stamp(frame, mask, x, y, color, alpha, clip=None):
    """Lay a double-size mask on the frame at a fractional position; clip=(y0, y1) hides the rest."""
    if alpha <= 0.002:
        return
    h, w = mask.shape
    x0, y0 = int(math.floor(x)) - 1, int(math.floor(y)) - 1
    w1, h1 = int(w / SS) + 4, int(h / SS) + 4
    M = np.array([[1 / SS, 0, x - x0 + (1 / SS - 1) / 2], [0, 1 / SS, y - y0 + (1 / SS - 1) / 2]], np.float32)
    m = cv2.warpAffine(cv2.GaussianBlur(mask, (0, 0), 0.55), M, (w1, h1), flags=cv2.INTER_LINEAR)
    X0, Y0, X1, Y1 = max(x0, 0), max(y0, 0), min(x0 + w1, W), min(y0 + h1, H)
    if clip:
        c0, c1 = clip
        ys = np.arange(y0, y0 + h1, dtype=np.float32) + 0.5
        m = m * (np.clip(ys - c0, 0, 1) * np.clip(c1 - ys, 0, 1))[:, None]
    if X1 <= X0 or Y1 <= Y0:
        return
    m = m[Y0 - y0:Y1 - y0, X0 - x0:X1 - x0, None] * alpha
    r = frame[Y0:Y1, X0:X1]
    r += (color[::-1] - r) * m


def line_in(frame, text, x, y, size, v, t0, t1, weight=600, track=-0.018, color=WHITE, alpha=1.0,
            align='l', stagger=0.055, rise=0.75, leave=0.40):
    """A line of type: each word rises out of its own baseline, then the line eases away.
    y is the baseline."""
    if not t0 <= v <= t1:
        return
    if align == 'c':
        x = x - text_width(text, size, weight, track) / 2
    elif align == 'r':
        x = x - text_width(text, size, weight, track)
    sp = font(size * SS, weight).getlength(' ') / SS + track * size
    go = smooth((v - (t1 - leave)) / leave)
    for k, w in enumerate(text.split(' ')):
        m, adv, asc, pad = word_art(w, size, weight, track)
        u = out_expo((v - t0 - k * stagger) / rise)
        a = alpha * clamp((v - t0 - k * stagger) / (rise * 0.45)) * (1 - go)
        if a > 0:
            stamp(frame, m, x - pad, y - asc - pad + (1 - u) * size * 0.9 - go * 10, color, a,
                  clip=(y - asc - 4, y + size * 0.30) if u < 0.999 else None)
        x += adv + sp


def shade(frame, amount, side='bottom'):
    """A soft falloff behind type, the full width of the frame, so nothing looks boxed."""
    if amount <= 0.002:
        return
    frame *= 1 - amount * SHADES[side]


SHADES = {'bottom': (np.clip((_yy / H - 0.52) / 0.48, 0, 1) ** 1.5 * (1 - 0.45 * _xx / W) * 0.82)[..., None],
          'left': (np.clip(1 - _xx / W / 0.62, 0, 1) ** 1.4 * 0.80)[..., None],
          'right': (np.clip((_xx / W - 0.42) / 0.58, 0, 1) ** 1.4 * 0.80)[..., None],
          'centre': (np.exp(-((_xx - W / 2) / 760) ** 2 - ((_yy - H / 2) / 300) ** 2) * 0.62)[..., None]}


def aa_line(frame, p, q, color, alpha, width=1.6):
    """A thin, properly smoothed line at fractional positions."""
    x0, x1 = sorted((p[0], q[0])); y0, y1 = sorted((p[1], q[1]))
    X0, Y0 = max(int(x0) - 4, 0), max(int(y0) - 4, 0)
    X1, Y1 = min(int(x1) + 5, W), min(int(y1) + 5, H)
    if X1 <= X0 or Y1 <= Y0 or alpha <= 0:
        return
    gx, gy = GRID[0][Y0:Y1, X0:X1], GRID[1][Y0:Y1, X0:X1]
    dx, dy = q[0] - p[0], q[1] - p[1]
    L2 = max(dx * dx + dy * dy, 1e-6)
    u = np.clip(((gx - p[0]) * dx + (gy - p[1]) * dy) / L2, 0, 1)
    d = np.hypot(gx - p[0] - u * dx, gy - p[1] - u * dy)
    m = np.clip(width / 2 + 0.5 - d, 0, 1)[..., None] * alpha
    r = frame[Y0:Y1, X0:X1]
    r += (color[::-1] - r) * m


def ring(frame, c, radius, color, alpha, width=1.6, fill=False):
    X0, Y0 = max(int(c[0] - radius) - 4, 0), max(int(c[1] - radius) - 4, 0)
    X1, Y1 = min(int(c[0] + radius) + 5, W), min(int(c[1] + radius) + 5, H)
    if X1 <= X0 or Y1 <= Y0 or alpha <= 0:
        return
    d = np.hypot(GRID[0][Y0:Y1, X0:X1] - c[0], GRID[1][Y0:Y1, X0:X1] - c[1])
    m = np.clip(radius + 0.5 - d, 0, 1) if fill else np.clip(width / 2 + 0.5 - np.abs(d - radius), 0, 1)
    r = frame[Y0:Y1, X0:X1]
    r += (color[::-1] - r) * (m[..., None] * alpha)


def callout(frame, anchor, v, t0, t1, title, lines=(), offset=(170, -120), run=60, size=38, alpha=1.0):
    """A label pinned to a part: dot, thin line that draws itself out, then the words."""
    if not t0 <= v <= t1:
        return
    go = 1 - smooth((v - (t1 - 0.4)) / 0.4)
    a = alpha * go
    ax, ay = anchor
    side = 1 if offset[0] >= 0 else -1
    ex, ey = ax + offset[0], ay + offset[1]
    width = max([text_width(title, size)] + [text_width(s, 25, 450, 0) for s in lines])
    fx = ex + side * (width + 16)
    k = smooth((v - t0) / 0.35)
    ring(frame, (ax, ay), 5.0 * k, AMBER, a, fill=True)
    ring(frame, (ax, ay), 5 + 13 * k, AMBER, 0.75 * a, 1.6)
    p = ((v - t0) % 2.0) / 2.0
    ring(frame, (ax, ay), 18 + 26 * p, AMBER, 0.45 * a * (1 - p) * k, 1.4)
    d = math.hypot(offset[0], offset[1])
    sx, sy = ax + offset[0] / d * 18, ay + offset[1] / d * 18
    u = smooth((v - t0 - 0.12) / 0.45)
    aa_line(frame, (sx, sy), (sx + (ex - sx) * u, sy + (ey - sy) * u), WHITE, 0.85 * a * (u > 0))
    u2 = smooth((v - t0 - 0.45) / 0.55)
    if u2 > 0:
        aa_line(frame, (ex, ey), (ex + (fx - ex) * u2, ey), WHITE, 0.85 * a)
    tx = ex + 8 if side > 0 else ex - width - 8
    line_in(frame, title, tx, ey - 16, size, v, t0 + 0.5, t1, 620, alpha=alpha)
    for i, s in enumerate(lines):
        line_in(frame, s, tx, ey + 36 + i * 34, 25, v, t0 + 0.68 + i * 0.12, t1, 450, 0.0, alpha=0.80 * alpha, stagger=0.02)


def headline(frame, v, t0, t1, text, sub=None, size=78, pos='bl'):
    """Main message. Bottom left by default; 'c' is centred."""
    if not t0 <= v <= t1:
        return
    a = smooth((v - t0) / 0.6) * (1 - smooth((v - (t1 - 0.4)) / 0.4))
    rows = text.split('\n')
    lead = size * 1.12
    if pos == 'c':
        shade(frame, a, 'centre')
        y = H / 2 + size * 0.34 - lead * (len(rows) - 1) / 2 - (24 if sub else 0)
        x, al = W / 2, 'c'
    else:
        shade(frame, a, 'bottom')
        y = H - 104 - (58 if sub else 0) - lead * (len(rows) - 1)
        x, al = 120, 'l'
    for i, r in enumerate(rows):
        line_in(frame, r, x, y + i * lead, size, v, t0 + 0.10 + 0.14 * i, t1, 640, -0.024, align=al)
    if sub:
        line_in(frame, sub, x, y + (len(rows) - 1) * lead + 56, 32, v, t0 + 0.38 + 0.14 * len(rows), t1, 430, -0.004,
                alpha=0.82, align=al, stagger=0.022)


def note(frame, text, alpha):
    """Small print, bottom right: what kind of picture this is."""
    if alpha > 0.01:
        m = text_width(text, 24, 500, 0.01)
        line_in(frame, text, W - 120 - m, H - 104, 24, 1.0, 0.0, 1e9, 500, 0.01, alpha=0.62 * alpha, rise=0.01, stagger=0)


def finish(x, i, rng):
    """Fine film grain (which also hides banding in the dark areas), then 8 bits."""
    n = GRAIN[(i * 7) % len(GRAIN)]
    oy, ox = rng.integers(0, 200, 2)
    g = n[oy:oy + H, ox:ox + W, None]
    lum = x.mean(2, keepdims=True)
    return np.clip((x + g * (0.007 + 0.006 * np.sqrt(np.clip(lum, 0, 1)))) * 255 + 0.5, 0, 255).astype(np.uint8)


_g = np.random.default_rng(5)
GRAIN = [cv2.GaussianBlur(_g.normal(0, 1, (H + 200, W + 200)).astype(np.float32), (0, 0), 0.7) * 1.6 for _ in range(4)]


def anchors(name):
    d = json.loads((FOOT / 'promo' / f'{name}.json').read_text())
    k = sorted(map(int, d))
    return {p: np.array([d[str(i)][p][:2] for i in k], float) for p in d[str(k[0])]}


def lookup(track, idx):
    i = np.arange(len(track))
    return float(np.interp(idx, i, track[:, 0])), float(np.interp(idx, i, track[:, 1]))
