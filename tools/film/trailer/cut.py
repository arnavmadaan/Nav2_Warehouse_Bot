"""The edit: which picture, when, and what it says. Cuts sit on the music's 4 and 8 second phrases.

    python3 cut.py still 5 12.5 ...   test frames, as one contact sheet
    python3 cut.py raw a b            raw frames a..b to standard output (render.sh encodes them)
"""
import sys
from functools import lru_cache

from engine import *

END = 142.0
CREDIT = "Music: 'Inspired' by Kevin MacLeod (incompetech.com), licensed under CC BY 4.0. creativecommons.org/licenses/by/4.0"

# start, end, kind, footage, footage fps, first second of footage, speed, fixed to robot, zoom from, to, crossfade in
SHOTS = [
    (0, 8, 'studio', 'promo/studio/reveal', 25, 0.0, 0.74, False, 1, 1, 0),
    (8, 20, 'studio', 'promo/studio/orbit', 25, 0.0, 0.495, False, 1, 1, .5),
    (20, 28, 'studio', 'promo/studio/detail', 25, 0.0, 0.49, False, 1, 1, .5),
    (28, 36, 'studio', 'promo/studio/glide', 25, 0.0, 0.60, False, 1, 1, .5),
    (36, 52, 'world', 'promo/world3d/map', 30, 0.0, 1.0, False, 1, 1, .5),
    (52, 60, 'world', 'promo/world3d/locate', 30, 0.0, 1.0, False, 1, 1, .5),
    (60, 68, 'world', 'promo/world3d/route', 30, 0.0, 1.0, False, 1, 1, .5),
    (68, 72, 'sim', 'film/L_labels/lead', 0, 55.5, 1.0, True, 1.0, 1.03, 0),
    (72, 76, 'sim', 'film/E_memory/chase', 0, 41.5, 1.0, True, 1.0, 1.03, 0),
    (76, 80, 'sim', 'film/A_full_loop/profile', 0, 1.0, 0.75, True, 1.18, 1.21, 0),
    (80, 84, 'sim', 'film/L_labels/pov', 0, 36.0, 0.5, False, 1.0, 1.0, 0),
    (84, 88, 'sim', 'film/L_labels/pov', 0, 50.2, 0.5, False, 1.0, 1.0, 0),
    (88, 92, 'sim', 'film/A_full_loop/crane', 0, 95.0, 1.0, True, 1.0, 1.03, 0),
    (92, 100, 'sim', 'film/E_memory/chase', 0, 10.4, 0.62, True, 1.0, 1.0, .4),
    (100, 108, 'world', 'promo/world3d/memory', 30, 0.0, 1.0, False, 1, 1, .4),
    (108, 112, 'world', 'promo/world3d/zones', 30, 0.0, 1.0, False, 1, 1, .4),
    (112, 116, 'world', 'promo/world3d_clean/people', 30, 0.0, 1.0, False, 1, 1, 0),
    (116, 120, 'world', 'promo/world3d_clean/dock', 30, 0.0, 1.0, False, 1, 1, 0),
    (120, 124, 'world', 'promo/world3d_clean/lift', 30, 0.0, 1.0, False, 1, 1, 0),
    (124, 128, 'world', 'promo/world3d/fleet', 30, 0.0, 1.0, False, 1, 1, 0),
    (128, 142, 'studio', 'promo/studio/orbit', 25, 5.9, -0.20, False, 1.0, 1.0, .6),
]
PLAN = 'Underway, simulated'


@lru_cache(6)
def clip(src, fps, rig, start):
    return Clip(src, fps or 25, rig, start + 2)


@lru_cache(None)
def pins(name):
    return anchors(name)


def label_box(s):
    """Corners of the shelf label at footage second s, or None when it wasn't being read."""
    d = labels()
    t = np.array(sorted(d))
    j = int(np.searchsorted(t, s))
    if j == 0 or j >= len(t) or t[j] - t[j - 1] > 0.3:
        return None
    w = (s - t[j - 1]) / (t[j] - t[j - 1])
    return d[t[j]][0], np.array(d[t[j - 1]][1]) * (1 - w) + np.array(d[t[j]][1]) * w


@lru_cache(None)
def labels():
    return {float(k): v for k, v in json.loads((FOOT / 'promo/data/label_track.json').read_text()).items()}


def crate_spot(img):
    """Top corner region of the orange crate in the picture."""
    hsv = cv2.cvtColor(cv2.resize(img, (W // 4, H // 4), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (8, 150, 100), (17, 235, 235))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9)))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, 4]))
    return (float(cen[k][0] * 4), float(cen[k][1] * 4)) if st[k, 4] > 900 else None


def picture(shot, v):
    a, b, kind, src, fps, s0, speed, rig, z0, z1, _ = shot
    s = s0 + (v - a) * speed
    img = clip(src, fps, rig, s0).at(s)
    side = (0.0, 0.9) if z0 > 1.1 else (0.5, 0.5)
    img, place = move(img, z0 + (z1 - z0) * clamp((v - a) / (b - a)), *side)
    return grade(img, kind), place, s, img


def words(x, shot, v, s, place, raw):
    a, b = shot[:2]
    name = shot[3].split('/')[-1]
    H_ = lambda t0, t1, *k, **kw: headline(x, v, t0, t1, *k, **kw)
    if shot[2] == 'world':
        pin = lambda k: lookup(pins(f'world3d/{name}_0000')[k], s * 30)
    else:
        pin = lambda k: lookup(pins(f'data/studio_{name}')[k], s * 25)
    if a == 0:
        H_(0.9, 3.9, 'Warehouses run on small trips.', size=66)
        H_(4.0, 7.8, 'AMR-0', 'The robot that makes them on its own', size=130)
    elif a == 8:
        callout(x, pin('camera'), v, 8.9, 13.6, 'Mast camera', ['Reads the label on every shelf'], (210, -50))
        callout(x, pin('wheel_r'), v, 11.2, 16.2, 'Two driven wheels', ['Turns on the spot'], (-200, 120))
        callout(x, pin('forks'), v, 15.4, 19.7, 'Forks', ['For lifting pallets', PLAN], (-30, -180))
    elif a == 20:
        callout(x, pin('laser'), v, 20.9, 27.7, 'Laser scanner',
                ['Sees 236° around, up to 12 metres', 'One reading every half degree', 'Accurate to about 1 cm'], (-250, -250), size=46)
    elif a == 28:
        H_(28.6, 35.6, 'It feels every move.', 'Wheel sensors and a motion sensor, 125 readings a second')
    elif a == 36:
        callout(x, pin('laser'), v, 37.0, 40.9, 'Laser sweep', ['10 times a second'], (200, -170))
        H_(36.5, 41.2, 'First, it maps the building.')
        H_(41.5, 46.4, 'Every wall it sees\ngoes on the map.', 'Shown in the order the laser found them')
        H_(46.7, 51.6, 'Mapped in one drive.', '15 × 10 metres, in 5 cm squares')
        note(x, 'Real map data, walls raised for display', smooth((v - 41.5) / .6) * (1 - smooth((v - 51.2) / .4)))
    elif a == 52:
        H_(52.5, 56.2, 'It starts without knowing where it is.', 'Each dot is one possible position')
        H_(56.4, 59.7, 'The laser rules out the wrong ones.', 'Position error after that: 1 to 9 cm')
    elif a == 60:
        H_(60.5, 64.2, 'Pick a shelf.', 'It plans a route on the map')
        H_(64.4, 67.8, 'Then it\ndrives the route.', 'Path recorded from a simulated run')
    elif a == 68:
        H_(68.1, 71.8, 'No tracks.\nNo remote.', 'It steers by its laser and its map')
        note(x, 'Filmed in simulation', smooth((v - 68.3) / .5))
    elif a == 72:
        H_(72.1, 75.8, 'Always\nchecking ahead.', 'Watching for obstacles all the way')
    elif a == 76:
        H_(76.1, 79.8, '42 stops.\n42 reached.', '300 metres, in simulation')
    elif a in (80, 84):
        got = label_box(s)
        if got:
            mid, q = got
            t0 = a + (min(t for t in labels() if labels()[t][0] == mid) - shot[5]) / shot[6]
            k = smooth((v - t0) / 0.35)
            c = q.mean(0)
            q = c + (q - c) * (1.12 + 0.35 * (1 - k))
            for i in range(4):
                for j in (i - 1, (i + 1) % 4):
                    aa_line(x, q[i], q[i] + (q[j] - q[i]) * 0.24, AMBER, k, 4)
            edge = q[np.argsort(q[:, 0])[:2]].mean(0)
            callout(x, edge, v, t0 + 0.15, b + 1, f'Shelf label {mid}', ['Read by the mast camera'], (-230, -60), size=46)
        if a == 80:
            H_(80.1, 83.8, 'At each shelf, it looks.')
        else:
            H_(84.1, 87.8, 'The label proves\nit is the right one.')
        note(x, "AMR-0's own camera view", 1)
    elif a == 88:
        H_(88.1, 91.7, 'Then it goes\nback to charge.')
    elif a == 92:
        spot = crate_spot(raw)
        if spot and v < 98.4:
            callout(x, spot, v, 93.0, 98.4, 'Aisle blocked', ['Spotted by the laser'], (330, -110) if spot[0] < 1100 else (-330, -110))
        H_(92.4, 95.9, 'Something\nin the way?')
        H_(96.1, 99.7, 'It sees it,\nand remembers.')
    elif a == 100:
        callout(x, pin('crate'), v, 100.6, 104.4, 'Remembered', ['Aisle 1 is blocked'], (230, -110))
        H_(100.5, 104.2, 'From then on, it skips that aisle.')
        H_(104.4, 107.7, '16% faster return trips', 'Median 44 s against 52 s with standard Nav2, 25 paired tests')
    elif a == 108:
        callout(x, pin('keep'), v, 108.7, 111.8, 'Stay out', (), (-150, -190))
        callout(x, np.add(pin('slow'), (62, 50)), v, 109.0, 111.8, 'Go slow', (), (190, -170))
        H_(108.3, 111.8, 'No-go and slow zones', PLAN)
    elif a == 112:
        H_(112.1, 115.8, 'Working around people', PLAN)
    elif a == 116:
        H_(116.1, 119.8, 'Docking by camera', PLAN)
    elif a == 120:
        H_(120.1, 123.8, 'Lifting pallets', PLAN)
    elif a == 124:
        H_(124.1, 127.6, 'More than one robot', PLAN)
    elif a == 128:
        k = smooth((v - 128) / 1.2)
        x += (cv2.resize(cv2.GaussianBlur(cv2.resize(x, (W // 4, H // 4), interpolation=cv2.INTER_AREA), (0, 0), 7), (W, H),
                         interpolation=cv2.INTER_CUBIC) - x) * k
        x *= 1 - 0.55 * k
        line_in(x, 'AMR-0', W / 2, 520, 190, v, 128.7, 141.4, 680, -0.03, align='c', rise=1.1, leave=1.2)
        line_in(x, 'It finds its own way.', W / 2, 602, 42, v, 129.4, 141.4, 450, -0.008, align='c', alpha=.9, leave=1.2)
        line_in(x, 'github.com/arnavmadaan/Nav2_Warehouse_Bot', W / 2, 860, 30, v, 131.2, 141.4, 500, 0, align='c', alpha=.85, leave=1.2)
        line_in(x, CREDIT, W / 2, 1010, 20, v, 132.2, 141.4, 430, 0, align='c', alpha=.55, stagger=.01, leave=1.2)


def frame(v):
    i = max(k for k, s in enumerate(SHOTS) if s[0] <= v)
    shot = SHOTS[i]
    x, place, s, raw = picture(shot, v)
    words(x, shot, v, s, place, raw)
    xf = shot[10]
    if i and v - shot[0] < xf:
        w = smooth((v - shot[0]) / xf)
        y = picture(SHOTS[i - 1], v)[0]
        x = y + (x - y) * w
    x = x * smooth(v / 1.2) * (1 - smooth((v - END + 1.8) / 1.6))
    return np.clip(x, 0, 1)


if __name__ == '__main__':
    if sys.argv[1] == 'still':
        im = [cv2.resize(finish(frame(float(v)), 0, np.random.default_rng(0)), (960, 540), interpolation=cv2.INTER_AREA) for v in sys.argv[2:]]
        while len(im) % 3:
            im.append(np.zeros_like(im[0]))
        cv2.imwrite('media/footage/promo/still.jpg',
                    np.vstack([np.hstack(im[i:i + 3]) for i in range(0, len(im), 3)]))
    else:                                              # raw frames a..b (frame numbers) to standard output
        cv2.setNumThreads(1)
        for n in range(int(sys.argv[2]), int(sys.argv[3])):
            sys.stdout.buffer.write(finish(frame(n / FPS), n, np.random.default_rng(n)).tobytes())
