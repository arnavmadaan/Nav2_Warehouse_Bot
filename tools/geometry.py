"""Plain-Python geometry for checking clearances: no ROS needed, so unit tests can use it."""
import math
from pathlib import Path


# ---- true clearance: the robot's real outline against the world's solid boxes -------------
# AMR-0's collision outline seen from above (metres, x forward, from the axle centre):
# body 0.35 ahead to 0.15 behind, 0.45 wide; forks out to 0.496 behind, 0.218 wide.
OUTLINE = [(0.35, 0.225), (0.35, -0.225), (-0.15, -0.225), (-0.15, -0.109), (-0.496, -0.109),
           (-0.496, 0.109), (-0.15, 0.109), (-0.15, 0.225)]


def world_boxes(sdf_path=None, max_z=0.6):
    """Solid boxes from the world file that reach robot height, as (xmin, xmax, ymin, ymax).
    Only fixed models; the world's boxes are never rotated about z."""
    import xml.etree.ElementTree as ET
    if sdf_path is None:
        sdf_path = Path(__file__).resolve().parent.parent / 'src/amr_gazebo/worlds/warehouse.sdf'
    boxes = []
    for model in ET.parse(sdf_path).getroot().iter('model'):
        if (model.findtext('static') or 'false').strip() != 'true':
            continue
        mx, my, mz = (float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()[:3])
        for col in model.iter('collision'):
            size = col.find('geometry/box/size')
            if size is None:
                continue
            cx, cy, cz = (float(v) for v in (col.findtext('pose') or '0 0 0 0 0 0').split()[:3])
            sx, sy, sz = (float(v) for v in size.text.split())
            if mz + cz - sz / 2 > max_z:
                continue
            x, y = mx + cx, my + cy
            boxes.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return boxes


def _seg_dist(p, q, a, b):
    """Shortest distance between segments pq and ab (2D)."""
    def pt_seg(p, a, b):
        ax, ay = b[0] - a[0], b[1] - a[1]
        L = ax * ax + ay * ay
        t = 0 if L == 0 else max(0, min(1, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
        return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    if (cross(p, q, a) * cross(p, q, b) < 0) and (cross(a, b, p) * cross(a, b, q) < 0):
        return 0.0
    return min(pt_seg(p, a, b), pt_seg(q, a, b), pt_seg(a, p, q), pt_seg(b, p, q))


def _inside(pt, poly):
    x, y, inside = pt[0], pt[1], False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def clearance(x, y, yaw, boxes, outline=OUTLINE):
    """Gap in metres between the robot's outline at (x, y, yaw) and the nearest box.
    0 means touching or overlapping."""
    c, s = math.cos(yaw), math.sin(yaw)
    poly = [(x + c * u - s * v, y + s * u + c * v) for u, v in outline]
    reach = max(math.hypot(u, v) for u, v in outline)
    best = math.inf
    for x0, x1, y0, y1 in boxes:
        if x0 - reach - best > x or x > x1 + reach + best or y0 - reach - best > y or y > y1 + reach + best:
            continue
        rect = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        if any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in poly) or any(_inside(r, poly) for r in rect):
            return 0.0
        for i in range(len(poly)):
            for j in range(4):
                best = min(best, _seg_dist(poly[i], poly[(i + 1) % len(poly)], rect[j], rect[(j + 1) % 4]))
    return best
