"""3D explainer shots for the promo, built from the project's own data.

    blender -b design/amr0.blend -P design/promo_world.py -- OUT_DIR SHOT [SHOT ...] [--test N] [--from A --to B]

Shots
    map      the real SLAM run in 3D: every wall rises when the laser first saw it
    locate   the real particle cloud from the lost-robot test, collapsing onto the answer
    route    the real warehouse model, a route drawn, AMR-0 driving a recorded path
    memory   the remembered blocked aisle and the way round it (recorded path)
    zones, people, dock, lift, fleet      the roadmap, as concept shots

Data: media/footage/promo/data/*.npz (tools/film/promo/extract_rviz.py), the recorded paths
in media/footage/film/E_memory/eval.tracks.csv, and src/amr_gazebo/worlds/warehouse.sdf.
Each shot also writes OUT_DIR/<shot>.json: where named 3D points are on screen in every
frame, so labels can be pinned to them.
"""
import csv
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

ROOT = Path(bpy.data.filepath).resolve().parents[1]
ARGS = sys.argv[sys.argv.index('--') + 1:]


def opt(name, default=None):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


OUT = Path(ARGS[0])
TEST = opt('--test')
FROM, TO = int(opt('--from', 0)), int(opt('--to', 10 ** 6))
FPS = int(opt('--fps', 30))
AMBER, CYAN, WHITE = (1.0, 0.30, 0.01), (0.02, 0.42, 1.0), (0.9, 0.92, 0.95)
WALL_H = 0.42

scene = bpy.context.scene
scene.render.engine = 'BLENDER_EEVEE'
scene.render.resolution_x, scene.render.resolution_y = 1920, 1080
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = 'PNG'
scene.render.image_settings.compression = 15
scene.view_settings.view_transform = 'AgX'
scene.view_settings.look = 'AgX - Medium High Contrast'
for k, v in (('taa_render_samples', 24), ('use_raytracing', True), ('use_shadows', True),
             ('shadow_ray_count', 2), ('shadow_step_count', 6)):
    if hasattr(scene.eevee, k):
        setattr(scene.eevee, k, v)


scene.eevee.taa_render_samples = int(opt('--samples', 24))
scene.eevee.use_raytracing = '--no-rt' not in ARGS
scene.eevee.shadow_ray_count = int(opt('--rays', 2))
scene.eevee.shadow_step_count = int(opt('--steps', 6))
scene.render.resolution_percentage = int(opt('--pct', 100))

# ---------------------------------------------------------------- helpers
def ease(u):
    u = min(1.0, max(0.0, u))
    return u * u * u * (u * (6 * u - 15) + 10)


def lerp(a, b, u):
    return a + (b - a) * u


def material(name, color, rough=0.6, emit=0.0, alpha=1.0, attr=None, metal=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*color, 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    b.inputs['Emission Color'].default_value = (*color, 1)
    b.inputs['Emission Strength'].default_value = emit
    b.inputs['Alpha'].default_value = alpha
    if attr:                                     # colour attribute drives the glow (rgb) and alpha (a)
        a = nt.nodes.new('ShaderNodeVertexColor')
        a.layer_name = attr
        nt.links.new(a.outputs['Color'], b.inputs['Emission Color'])
        b.inputs['Emission Strength'].default_value = emit
        if alpha < 1:
            nt.links.new(a.outputs['Alpha'], b.inputs['Alpha'])
    if alpha < 1:
        m.surface_render_method = 'BLENDED'
        m.use_transparent_shadow = True
        m.show_transparent_back = False
    return m


def obj(name, mat, verts=(), faces=()):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    me.materials.append(mat)
    o = bpy.data.objects.new(name, me)
    scene.collection.objects.link(o)
    return o


def remesh(o, verts, faces, colors=None):
    """Replace an object's geometry (and per-vertex colour)."""
    me = o.data
    me.clear_geometry()
    me.from_pydata(verts, [], faces)
    if colors is not None and len(verts):
        c = me.color_attributes.new('col', 'FLOAT_COLOR', 'POINT')
        c.data.foreach_set('color', np.asarray(colors, np.float32).ravel())
    me.update()


CUBE_F = np.array([(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)])


def boxes(centres, sizes):
    """Vertices and faces for many boxes. centres/sizes: (n, 3)."""
    c, s = np.asarray(centres, float)[:, None], np.asarray(sizes, float)[:, None] / 2
    k = np.array([(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)])
    v = (c + s * k).reshape(-1, 3)
    f = (CUBE_F[None] + 8 * np.arange(len(c))[:, None, None]).reshape(-1, 4)
    return v, f


def ribbon(o, pts, width, z=0.02, colors=None):
    """A flat strip along a path."""
    p = np.asarray(pts, float)
    if len(p) < 2:
        return remesh(o, [], [])
    d = np.gradient(p, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    n = np.stack([-d[:, 1], d[:, 0]], 1) * width / 2
    v = np.concatenate([np.c_[p + n, np.full(len(p), z)], np.c_[p - n, np.full(len(p), z)]])
    m = len(p)
    f = [(i, i + 1, m + i + 1, m + i) for i in range(m - 1)]
    remesh(o, v.tolist(), f, None if colors is None else np.concatenate([colors, colors]))


class Path2:
    """A smoothed path travelled by distance, with heading."""
    def __init__(self, pts, smooth=9):
        p = np.asarray(pts, float)
        keep = np.r_[True, np.hypot(*np.diff(p, axis=0).T) > 0.012]
        p = p[keep]
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        g = np.arange(0, s[-1], 0.03)
        p = np.stack([np.interp(g, s, p[:, 0]), np.interp(g, s, p[:, 1])], 1)
        k = np.ones(smooth) / smooth
        for _ in range(3):
            q = np.pad(p, ((smooth // 2, smooth // 2), (0, 0)), 'edge')
            p = np.stack([np.convolve(q[:, 0], k, 'valid'), np.convolve(q[:, 1], k, 'valid')], 1)
        self.p = p
        self.s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        self.len = self.s[-1]

    def at(self, d):
        d = min(max(d, 0), self.len)
        x, y = np.interp(d, self.s, self.p[:, 0]), np.interp(d, self.s, self.p[:, 1])
        a, b = max(0, d - 0.12), min(self.len, d + 0.12)
        dx = np.interp(b, self.s, self.p[:, 0]) - np.interp(a, self.s, self.p[:, 0])
        dy = np.interp(b, self.s, self.p[:, 1]) - np.interp(a, self.s, self.p[:, 1])
        return x, y, math.atan2(dy, dx)

    def part(self, a, b):
        k = (self.s >= a) & (self.s <= b)
        return self.p[k]


# ---------------------------------------------------------------- the robot, from the design file
for o in [o for o in bpy.data.objects if o.type == 'LIGHT' or o.name == 'floor']:
    bpy.data.objects.remove(o)
PARTS = [o for o in bpy.data.objects if o.type == 'MESH']
FORK_PARTS = ('fork', 'carriage', 'carriage_band')


class Robot:
    def __init__(self, copy=False):
        self.root = bpy.data.objects.new('robot', None)
        scene.collection.objects.link(self.root)
        self.forks = bpy.data.objects.new('forks', None)
        scene.collection.objects.link(self.forks)
        self.forks.parent = self.root
        self.wheels = []
        for y in (0.2, -0.2):
            w = bpy.data.objects.new('wheel', None)
            w.location = (0, y, 0.08)
            w.parent = self.root
            scene.collection.objects.link(w)
            self.wheels.append(w)
        bpy.context.view_layer.update()
        self.objs = []
        for src in PARTS:
            o = src
            if copy:
                o = src.copy()
                o.parent = None
                o.matrix_world = Matrix()
                scene.collection.objects.link(o)
            base = src.name.split('.')[0]
            par, inv = self.root, Matrix()
            if base in ('tyre', 'hub', 'hub_cap', 'rim_back'):
                cy = sum((Vector(c)).y for c in src.bound_box) / 8
                par = self.wheels[0 if cy > 0 else 1]
                inv = Matrix.Translation((0, -par.location.y, -0.08))
            elif base in FORK_PARTS:
                par = self.forks
            o.parent = par
            o.matrix_parent_inverse = inv
            o.matrix_basis = Matrix()
            self.objs.append(o)
        self.travel = 0.0
        self.last = None

    def pose(self, x, y, yaw, travel=0.0, lift=0.0):
        self.root.location = (x, y, 0)
        self.root.rotation_euler = (0, 0, yaw)
        for w in self.wheels:
            w.rotation_euler = (0, travel / 0.08, 0)
        self.forks.location = (0, 0, lift)

    def hide(self, h):
        for o in self.objs:
            o.hide_render = h


ORIG = {o.name: o.matrix_world.copy() for o in PARTS}
bot = Robot()


# ---------------------------------------------------------------- stage
def world(color, strength):
    w = scene.world or bpy.data.worlds.new('w')
    scene.world = w
    w.use_nodes = True
    b = w.node_tree.nodes.get('Background')
    b.inputs[0].default_value = (*color, 1)
    b.inputs[1].default_value = strength


def area(loc, target, size, power, color=(1, 1, 1)):
    d = bpy.data.lights.new('a', 'AREA')
    d.specular_factor = 0.15
    d.shape, d.size, d.size_y, d.energy, d.color = 'RECTANGLE', size[0], size[1], power, color
    o = bpy.data.objects.new('a', d)
    o.location = loc
    o.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()
    scene.collection.objects.link(o)
    return o


cam_d = bpy.data.cameras.new('cam')
cam = bpy.data.objects.new('cam', cam_d)
scene.collection.objects.link(cam)
scene.camera = cam
cam_d.clip_end = 200


def look(eye, tgt, lens=40, focus=None, fstop=None):
    cam.location = eye
    cam.rotation_euler = (Vector(tgt) - Vector(eye)).to_track_quat('-Z', 'Y').to_euler()
    cam_d.lens = lens
    cam_d.dof.use_dof = False        # EEVEE's camera blur sprays coloured pixels at low sample counts
    if fstop:
        cam_d.dof.focus_distance = (Vector(focus or tgt) - Vector(eye)).length
        cam_d.dof.aperture_fstop = fstop


def orbit(cx, cy, r, deg, z):
    a = math.radians(deg)
    return Vector((cx + r * math.cos(a), cy + r * math.sin(a), z))


def floor_dark():
    m = material('floor_dark', (0.012, 0.015, 0.02), 0.35)
    v, f = boxes([(5.2, -0.4, -0.05)], [(80, 80, 0.1)])
    obj('floor_dark', m, v, f)


def grid_lines():
    """A faint one-metre grid under the map."""
    m = material('grid', (0.12, 0.2, 0.3), 0.8, 0.10)
    c, s = [], []
    for x in np.arange(-6, 17.01, 1):
        c.append((x, -0.4, 0.001)); s.append((0.008, 22, 0.001))
    for y in np.arange(-11, 11.01, 1):
        c.append((5.5, y, 0.001)); s.append((23, 0.008, 0.001))
    obj('grid', m, *boxes(c, s))


# ---------------------------------------------------------------- the laser map
RES, OX, OY = 0.05, -2.46, -5.467


def cell_xy(iy, ix, h):
    return OX + (ix + 0.5) * RES, OY + (h - iy - 0.5) * RES


class LaserMap:
    """Occupancy map: floor tiles and wall columns, each with the time it was first seen."""
    def __init__(self):
        d = np.load(ROOT / 'media/footage/promo/data/mapping.npz')
        self.d, self.occ = d, d['occ']
        self.h, self.w = self.occ.shape
        iy, ix = np.nonzero(self.occ)
        self.wx, self.wy = cell_xy(iy, ix, self.h)
        self.wt = d['occ_t'][iy, ix]
        self.wt[np.isinf(self.wt)] = 125.0
        n = len(ix)
        self.v, f = boxes(np.c_[self.wx, self.wy, np.zeros(n)], np.tile((RES, RES, 0.0), (n, 1)))
        self.walls = obj('walls', material('map_wall', (0.55, 0.6, 0.66), 0.5, 1.0, attr='col'), self.v, f)
        c = self.walls.data.color_attributes.new('col', 'FLOAT_COLOR', 'POINT')
        jy, jx = np.nonzero(np.isfinite(d['free_t']) & ~self.occ)
        fx, fy = cell_xy(jy, jx, self.h)
        self.ft = d['free_t'][jy, jx]
        self.fv, ff = boxes(np.c_[fx, fy, np.full(len(fx), 0.002)], np.tile((RES * 1.0, RES * 1.0, 0.002), (len(fx), 1)))
        self.floor = obj('seen', material('map_floor', (0.05, 0.075, 0.105), 0.45, 1.0, alpha=0.99, attr='col'), self.fv, ff)
        self.floor.data.color_attributes.new('col', 'FLOAT_COLOR', 'POINT')

    def show(self, t, height=WALL_H, warm=2.5):
        """Map as known at recording time t. New walls rise and glow, then cool down."""
        age = t - self.wt
        up = np.clip(age / 1.4, 0, 1)
        up = 1 - (1 - up) ** 3
        z = np.repeat(up * height, 8) * np.tile([0, 0, 0, 0, 1, 1, 1, 1], len(self.wt))
        v = self.v.copy(); v[:, 2] = z - np.repeat(age < 0, 8) * 1.0
        self.walls.data.vertices.foreach_set('co', v.astype(np.float32).ravel())
        hot = np.where(age >= 0, np.exp(-np.maximum(age, 0) / warm), 0)
        top = np.tile([0.25, 0.25, 0.25, 0.25, 1, 1, 1, 1], len(self.wt))
        g = np.repeat(hot, 8) * top
        col = np.c_[1.0 * g * 2.2 + 0.012, 0.42 * g * 2.2 + 0.014, 0.03 * g * 2.2 + 0.018, np.ones(len(g))]
        self.walls.data.color_attributes['col'].data.foreach_set('color', col.astype(np.float32).ravel())
        self.walls.data.update()
        fa = t - self.ft
        a = np.repeat(np.clip(fa / 0.8, 0, 1), 8)
        h2 = np.repeat(np.where(fa >= 0, np.exp(-np.maximum(fa, 0) / 1.6), 0), 8)
        col = np.c_[0.02 * h2 + 0.0015, 0.22 * h2 + 0.003, 0.42 * h2 + 0.005, a]
        self.floor.data.color_attributes['col'].data.foreach_set('color', col.astype(np.float32).ravel())
        self.floor.data.update()

    def scan(self, x, y, yaw, step=0.5):
        """Laser distances from a pose, cast through the finished map (236 deg, 12 m)."""
        a = yaw + np.radians(np.arange(-118, 118.01, step))
        lx, ly = x + 0.245 * math.cos(yaw), y + 0.245 * math.sin(yaw)
        r = np.arange(0.1, 12, 0.03)
        px, py = lx + np.outer(np.cos(a), r), ly + np.outer(np.sin(a), r)
        ix = ((px - OX) / RES).astype(int); iy = self.h - 1 - ((py - OY) / RES).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        hit = ~ok
        hit[ok] = self.occ[iy[ok], ix[ok]]
        k = np.where(hit.any(1), hit.argmax(1), len(r) - 1)
        return lx, ly, a, r[k]


class LaserFan:
    def __init__(self, z=0.212):
        self.z = z
        self.fan = obj('fan', material('fan', CYAN, 1, 0.42, alpha=0.5, attr='col'))
        self.dots = obj('dots', material('dots', (0.1, 0.62, 1.0), 1, 4.0))

    def show(self, lx, ly, a, d, gain=1.0):
        n = len(a)
        e = np.c_[lx + np.cos(a) * d, ly + np.sin(a) * d, np.full(n, self.z)]
        v = np.r_[[[lx, ly, self.z]], e]
        f = [(0, i, i + 1) for i in range(1, n) if abs(d[i] - d[i - 1]) < 0.6]
        fade = np.clip(1 - d / 9.0, 0.08, 1) * 0.20 * gain
        c = np.c_[np.tile(CYAN, (n + 1, 1)), np.r_[0.42 * gain, fade]]
        remesh(self.fan, v.tolist(), f, c)
        k = slice(None, None, 2)
        vb, fb = boxes(e[k], np.tile((0.035, 0.035, 0.035), (len(e[k]), 1)))
        remesh(self.dots, vb.tolist(), fb.tolist())


# ---------------------------------------------------------------- the real warehouse model
def warehouse(skip=()):
    groups = {}
    tree = ET.parse(ROOT / 'src/amr_gazebo/worlds/warehouse.sdf')
    for model in tree.iter('model'):
        if model.get('name') in skip:
            continue
        base = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        for vis in model.iter('visual'):
            size = vis.find('geometry/box/size')
            if size is None:
                continue
            p = [float(v) for v in (vis.findtext('pose') or '0 0 0 0 0 0').split()]
            col = tuple(float(v) for v in (vis.findtext('material/diffuse') or '.7 .7 .7 1').split()[:3])
            s = [float(v) for v in size.text.split()]
            groups.setdefault((model.get('name') == 'floor' and s[0] > 10, col), []).append(
                ((base[0] + p[0], base[1] + p[1], base[2] + p[2]), s))
    for (is_floor, col), bs in groups.items():
        lum = sum(col) / 3
        c, rough, emit = tuple(v ** 2.2 for v in col), 0.6, 0.0
        if is_floor:
            c, rough = (0.075, 0.082, 0.092), 0.32
        elif lum > 0.85 and max(col) - min(col) < 0.05:
            c = tuple(v * 0.35 for v in c)
        elif max(col) - min(col) > 0.5:                     # painted lines and beams
            emit = 0.12
        else:
            c = tuple(v * 0.75 for v in c)
        v, f = boxes([b[0] for b in bs], [b[1] for b in bs])
        obj('wh', material('wh', c, rough, emit), v, f)
    area((5.2, 1.4, 5.5), (5.2, 1.4, 0), (14, 1.0), 420, (0.92, 0.96, 1.0))
    area((5.2, -2.4, 5.5), (5.2, -2.4, 0), (14, 1.0), 420, (0.92, 0.96, 1.0))
    area((-5, -7, 5), (3, -1, 0), (4, 4), 380, (1.0, 0.86, 0.7))
    area((13, 7, 5), (6, 1, 0), (4, 4), 300, (0.6, 0.78, 1.0))
    world((0.012, 0.016, 0.022), 1.0)


def map_stage():
    floor_dark(); grid_lines()
    area((5.2, -0.4, 9), (5.2, -0.4, 0), (16, 10), 520, (0.85, 0.92, 1.0))
    area((-6, -8, 4), (4, -1, 0), (5, 3), 420, (1.0, 0.8, 0.6))
    area((16, 6, 4), (6, 0, 0), (5, 3), 420, (0.5, 0.72, 1.0))
    world((0.006, 0.009, 0.014), 1.0)


def tracks(run, leg):
    f = ROOT / f'media/footage/film/{run}/eval.tracks.csv'
    return Path2([(float(r[3]), float(r[4])) for r in csv.reader(open(f)) if r[2] == leg])


def disc(r, n=64, r0=0.0):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    o = np.c_[np.cos(a) * r, np.sin(a) * r, np.zeros(n)]
    i = np.c_[np.cos(a) * r0, np.sin(a) * r0, np.zeros(n)]
    return np.r_[o, i], [(k, (k + 1) % n, n + (k + 1) % n, n + k) for k in range(n)]


def zone(name, x0, x1, y0, y1, color, h=0.35):
    """A see-through floor zone: tinted floor, glowing edge and low light walls."""
    fl = obj(name, material(name + 'f', color, 1, 0.9, alpha=0.28),
             [(x0, y0, .012), (x1, y0, .012), (x1, y1, .012), (x0, y1, .012)], [(0, 1, 2, 3)])
    e = 0.035
    v, f = boxes([((x0 + x1) / 2, y0, .015), ((x0 + x1) / 2, y1, .015), (x0, (y0 + y1) / 2, .015), (x1, (y0 + y1) / 2, .015)],
                 [(x1 - x0, e, .01), (x1 - x0, e, .01), (e, y1 - y0, .01), (e, y1 - y0, .01)])
    ed = obj(name + 'e', material(name + 'e', color, 1, 3.0), v, f)
    p = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    v = [(a, b, 0.012) for a, b in p] + [(a, b, h) for a, b in p]
    c = [(*color, 0.42)] * 4 + [(*color, 0.0)] * 4
    wl = obj(name + 'w', material(name + 'w', color, 1, 1.1, alpha=0.5, attr='col'))
    remesh(wl, v, [(i, (i + 1) % 4, 4 + (i + 1) % 4, 4 + i) for i in range(4)], c)
    return [fl, ed, wl]


class Person:
    """A plain mannequin in a hi-vis vest, walking."""
    def __init__(self, vest=(0.95, 0.33, 0.02)):
        skin, dark = material('body', (0.62, 0.64, 0.68), 0.6), material('trouser', (0.03, 0.04, 0.06), 0.7)
        v = material('vest', vest, 0.6, 0.25)
        self.root = bpy.data.objects.new('person', None)
        scene.collection.objects.link(self.root)

        def limb(r1, r2, h, mat, loc, parent):
            bpy.ops.mesh.primitive_cone_add(vertices=24, radius1=r1, radius2=r2, depth=h, location=(0, 0, 0))
            o = bpy.context.object
            for p in o.data.polygons:
                p.use_smooth = True
            o.data.transform(Matrix.Translation(loc))
            b = o.modifiers.new('b', 'BEVEL'); b.width, b.segments, b.limit_method = min(r1, r2) * 0.8, 4, 'ANGLE'
            o.data.materials.append(mat); o.parent = parent
            return o
        limb(0.135, 0.19, 0.56, v, (0, 0, 1.13), self.root)
        limb(0.055, 0.055, 0.12, skin, (0, 0, 1.45), self.root)
        bpy.ops.mesh.primitive_uv_sphere_add(radius=0.105, segments=32, ring_count=16, location=(0, 0, 0))
        hd = bpy.context.object
        hd.data.transform(Matrix.Scale(1.18, 4, (0, 0, 1))); hd.data.transform(Matrix.Translation((0, 0, 1.62)))
        for p in hd.data.polygons:
            p.use_smooth = True
        hd.data.materials.append(skin); hd.parent = self.root
        self.piv = []
        for y, top, mats, h, r in ((0.085, 0.88, dark, 0.86, 0.075), (-0.085, 0.88, dark, 0.86, 0.075),
                                   (0.225, 1.36, skin, 0.62, 0.045), (-0.225, 1.36, skin, 0.62, 0.045)):
            p = bpy.data.objects.new('piv', None)
            p.location = (0, y, top); p.parent = self.root
            scene.collection.objects.link(p)
            limb(r * 0.7, r, h, mats, (0, 0, -h / 2), p)
            self.piv.append(p)

    def pose(self, x, y, yaw, walked, moving=1.0):
        s = math.sin(walked / 0.72 * math.pi) * 0.42 * moving
        self.root.location = (x, y, 0); self.root.rotation_euler = (0, 0, yaw)
        for p, k in zip(self.piv, (s, -s, -s * 0.8, s * 0.8)):
            p.rotation_euler = (0, k, 0)


def pallet(x, y, z=0.0, yaw=0.0):
    """The project's pallet with a carton on it. Returns an empty to move it by."""
    e = bpy.data.objects.new('pallet', None); scene.collection.objects.link(e)
    wood, carton = material('wood', (0.35, 0.2, 0.09), 0.85), material('carton', (0.42, 0.26, 0.13), 0.85)
    c, s = [], []
    for k in range(5):
        c.append((0, -0.2 + 0.1 * k, 0.118)); s.append((0.5, 0.075, 0.016))
    for k in (-1, 0, 1):
        c.append((0, k * 0.21, 0.055)); s.append((0.5, 0.05, 0.11))
    a = obj('pal', wood, *boxes(c, s)); b = obj('box', carton, *boxes([(0, 0, 0.126 + 0.14)], [(0.42, 0.38, 0.28)]))
    t = obj('tape', material('tape', (0.6, 0.45, 0.28), 0.4), *boxes([(0, 0, 0.126 + 0.14)], [(0.424, 0.05, 0.284)]))
    for o in (a, b, t):
        o.parent = e
    e.location, e.rotation_euler = (x, y, z), (0, 0, yaw)
    return e


# ---------------------------------------------------------------- shots: setup() -> frame(u, t) -> anchors
def shot_map():
    map_stage()
    lm, fan = LaserMap(), LaserFan()
    d = lm.d
    t, x, y = d['t'], d['x'], d['y']
    k = t <= 128
    raw = np.c_[x[k], y[k]]
    q = np.ones(7) / 7
    sx, sy = np.convolve(np.pad(raw[:, 0], 3, 'edge'), q, 'valid'), np.convolve(np.pad(raw[:, 1], 3, 'edge'), q, 'valid')
    vx, vy = np.gradient(sx), np.gradient(sy)
    yaw, cur = np.zeros(len(sx)), 0.0                       # heading from the driving direction
    for i in range(len(sx)):
        if math.hypot(vx[i], vy[i]) > 0.045:
            cur = math.atan2(vy[i], vx[i])
        yaw[i] = cur
    yaw = np.unwrap(yaw)
    w = np.hanning(11); w /= w.sum()
    yaw = np.convolve(np.pad(yaw, 5, 'edge'), w, 'valid')
    tr = np.r_[0, np.cumsum(np.hypot(np.diff(sx), np.diff(sy)))]
    trail = obj('trail', material('trail', AMBER, 1, 2.2))
    T1 = 126.0

    def frame(u, _):
        # starts near real pace so the first walls can be watched, then runs ahead
        rt = 1.0 + (T1 - 1.0) * (0.42 * u + 0.58 * u ** 2.1)
        px, py, a = np.interp(rt, t[k], sx), np.interp(rt, t[k], sy), np.interp(rt, t[k], yaw)
        lm.show(rt + 45 * ease((u - 0.88) / 0.12))          # last few lanes fill in as the shot ends
        fan.show(*lm.scan(px, py, a), gain=1 - 0.9 * ease((u - 0.9) / 0.1))
        bot.pose(px, py, a, np.interp(rt, t[k], tr))
        m = t[k] <= rt
        ribbon(trail, np.r_[np.c_[sx[m], sy[m]], [[px, py]]], 0.035, 0.012)
        c = ease(u * 1.05)
        eye = Vector((lerp(-3.6, 3.2, c), lerp(-2.6, -12.4, c), lerp(1.5, 10.6, c)))
        f = 1 - ease((u - 0.02) / 0.5)
        tgt = Vector((lerp(5.1, px + 0.9, f * 0.9), lerp(-0.75, py, f * 0.9), 0.1))
        look(eye, tgt, lerp(32, 38, c))
        return {'laser': (px + 0.245 * math.cos(a), py + 0.245 * math.sin(a), 0.22), 'robot': (px, py, 0.5)}
    return 16.0, frame


def shot_locate():
    map_stage()
    lm = LaserMap(); lm.show(1e4)
    d = np.load(ROOT / 'media/footage/promo/data/locate.npz', allow_pickle=True)
    t, parts = d['t'], d['parts']
    cloud = obj('cloud', material('cloud', CYAN, 1, 2.6))
    rs, rf = disc(1.0, 96, 0.955)
    ring = obj('ring', material('ring', AMBER, 1, 3.0), rs, rf)
    fan = LaserFan()
    rng = np.random.default_rng(3)
    rank = rng.random(3000)

    def frame(u, _):
        rt = lerp(191.0, 263.0, 1 - (1 - min(1, u / 0.80)) ** 1.15)
        i = int(np.clip(np.searchsorted(t, rt), 0, len(t) - 1))
        p = parts[i]
        n = min(len(p), 1500)
        q = p[:n]
        h = 0.03 + 0.05 * rank[:n]
        remesh(cloud, *[a.tolist() for a in boxes(np.c_[q, h], np.tile((0.028, 0.028, 0.028), (n, 1)))])
        fx, fy = float(np.median(parts[-60][:, 0])), float(np.median(parts[-60][:, 1]))
        k = ease((u - 0.76) / 0.10)
        bot.hide(k < 0.02)
        bot.pose(fx, fy, math.pi)
        s = lerp(3.0, 0.55, k)
        ring.scale = (s, s, 1); ring.location = (fx, fy, 0.03); ring.hide_render = k < 0.02
        lx, ly, a, dd = lm.scan(fx, fy, math.pi)
        fan.show(lx, ly, a, dd * max(0.02, ease((u - 0.82) / 0.12)), gain=1.0 if u > 0.82 else 0.0)
        fan.dots.hide_render = u < 0.90
        c = ease(u)
        eye = Vector((lerp(5.2, 13.4, c), lerp(-11.5, -4.6, c), lerp(9.0, 5.6, c)))
        look(eye, (lerp(5.1, 8.9, c), lerp(-0.7, 1.6, c), 0), lerp(36, 40, c))
        return {'robot': (fx, fy, 0.55)}
    return 8.0, frame


def route_shot(run, leg, seconds, camera, crate=False, d0=0.0, d1=None, draw=0.28, steady=False):
    warehouse()
    path = tracks(run, leg)
    d1 = d1 or path.len
    ahead = obj('ahead', material('ahead', AMBER, 1, 2.4))
    done = obj('done', material('done', AMBER, 1, 0.5))
    tip = obj('goal', material('goal', AMBER, 1, 3.0), *disc(0.30, 64, 0.25))
    gx, gy, _ = path.at(path.len)
    tip.location = (gx, gy, 0.02)
    if crate:
        obj('crate', material('crate', (0.75, 0.2, 0.02), 0.6), *boxes([(4.4, 2.8, 0.4)], [(0.5, 1.8, 0.8)]))
        zone('blocked', 3.95, 4.85, 1.95, 3.65, (1.0, 0.09, 0.03), 0.9)

    def frame(u, t):
        g = ease(u / draw)
        dd = lerp(d0, d1, ease((u - 0.10) / 0.90) if d1 < path.len else ease((u - 0.10) / 0.86))
        if steady:                                 # same pace as the camera
            dd = lerp(d0, d1, ease(u) * 0.35 + u * 0.65)
        x, y, a = path.at(dd)
        bot.pose(x, y, a, dd)
        ribbon(ahead, path.part(dd + 0.3, max(dd + 0.3, d0 + g * (path.len - d0))), 0.05, 0.02)
        ribbon(done, path.part(d0, dd), 0.05, 0.018)
        s = 1 + 0.12 * math.sin(t * 6.28)
        tip.scale = (s, s, 1); tip.hide_render = g < 0.98
        camera(u, x, y, a)
        return {'robot': (x, y, 0.55), 'goal': (gx, gy, 0.05), 'crate': (4.4, 2.8, 0.95)}
    return seconds, frame


def shot_route():
    path = tracks('E_memory', 'to_east')
    s = path.s
    ux, uy = np.gradient(path.p[:, 0]), np.gradient(path.p[:, 1])
    w = np.hanning(121); w /= w.sum()                        # the camera turns gently, about 3.6 m of path wide
    fx, fy = (np.convolve(np.pad(v, 60, 'edge'), w, 'valid') for v in (ux, uy))
    ang = np.unwrap(np.arctan2(fy, fx))

    def camera(u, x, y, a):
        d = lerp(2.4, 13.6, ease(u) * 0.35 + u * 0.65)
        h = float(np.interp(d, s, ang))
        back, up = lerp(3.0, 2.3, ease(u)), lerp(3.1, 1.75, ease(u))
        look(Vector((x - back * math.cos(h), y - back * math.sin(h), up)),
             (x + 1.3 * math.cos(h), y + 1.3 * math.sin(h), 0.25), 30)
    return route_shot('E_memory', 'to_east', 8.0, camera, d0=2.4, d1=13.6, draw=0.3, steady=True)


def shot_memory():
    def camera(u, x, y, a):
        c = ease(u)
        # starts on the blocked aisle, then rises to show the free one beside it
        look(Vector((lerp(0.9, -3.9, c), lerp(2.75, 1.5, c), lerp(1.75, 5.6, c))),
             (lerp(4.4, 3.6, c), lerp(2.8, 1.25, c), lerp(0.35, 0, c)), lerp(30, 31, c))
    return route_shot('E_memory', 'back_west', 8.0, camera, crate=True, d0=2.0, draw=0.4)


def shot_zones():
    warehouse()
    z = zone('keep', -2.2, -1.0, -5.0, -2.6, (1.0, 0.09, 0.03), 0.8)
    s = zone('slow', 2.2, 10.0, -2.98, -2.02, AMBER, 0.45)
    p = Path2([(-0.2, -0.6), (0.1, -1.5), (0.7, -2.3), (1.6, -2.5), (4, -2.5), (8, -2.5)], 21)
    line = obj('line', material('line', WHITE, 1, 2.2))

    def frame(u, t):
        d = lerp(0.4, 4.9, u) - 0.5 * max(0, u - 0.5)
        x, y, a = p.at(d)
        bot.pose(x, y, a, d)
        ribbon(line, p.part(d + 0.3, p.len * ease(u / 0.3)), 0.04, 0.03)
        c = ease(u)
        look(Vector((lerp(-3.9, -3.1, c), lerp(1.2, 0.1, c), lerp(4.6, 3.9, c))), (lerp(1.2, 2.3, c), -2.9, 0), 30)
        return {'keep': (-1.6, -3.6, 0.5), 'slow': (4.2, -2.5, 0.3)}
    return 4.0, frame


def shot_people():
    warehouse()
    a, b = Person(), Person((0.85, 0.62, 0.02))
    halo = obj('halo', material('halo', AMBER, 1, 2.4), *disc(1.0, 96, 0.965))
    soft = obj('soft', material('soft', AMBER, 1, 0.5, alpha=0.12), *disc(1.0, 96, 0.0))

    def frame(u, t):
        # AMR-0 slows to a stop and waits while a person crosses
        d = 1.75 * (1 - (1 - min(1, u / 0.55)) ** 2)
        bot.pose(-1.15 + d, 0.0, 0.0, d)
        w = 1.15 * t
        a.pose(1.62, 1.75 - w * 0.8, -math.pi / 2, w * 0.8)
        b.pose(3.4 + 0.75 * t, 0.42, 0.0, 0.75 * t)
        for o in (halo, soft):
            o.location = (1.62, 1.75 - w * 0.8, 0.02); o.scale = (0.75, 0.75, 1)
        c = ease(u)
        look(Vector((lerp(-1.75, -1.45, c), lerp(-2.7, -2.4, c), lerp(1.0, 1.15, c))), (lerp(0.75, 0.95, c), 0.15, 0.72), 25,
             focus=(0.8, 0.1, 0.6), fstop=5.0)
        return {'person': (1.62, 1.75 - w * 0.8, 1.85)}
    return 4.0, frame


def shot_dock():
    warehouse()
    beam = obj('beam', material('beam', CYAN, 1, 1.2, alpha=0.5, attr='col'))
    tgt = obj('tgt', material('tgt', CYAN, 1, 3.0))

    def frame(u, t):
        d = 1.55 * (1 - ease(u / 0.92))
        x = -1.52 + d
        yaw = 0.10 * d * math.sin(d * 2.2)
        y = -3.2 + 0.10 * d
        bot.pose(x, y, math.pi + yaw, -d)
        x0, z = x - 0.27, 0.12
        v = [(x0, y - 0.05, z), (x0, y + 0.05, z), (-2.17, -3.2 + 0.19, z), (-2.17, -3.2 - 0.19, z)]
        remesh(beam, v, [(0, 1, 2, 3)], [(*CYAN, 0.55)] * 2 + [(*CYAN, 0.12)] * 2)
        e = 0.012
        vb, fb = boxes([(-2.15, -3.2, .32), (-2.15, -3.2, .06), (-2.15, -3.01, .19), (-2.15, -3.39, .19)],
                       [(e, .38, e), (e, .38, e), (e, e, .26), (e, e, .26)])
        remesh(tgt, vb.tolist(), fb.tolist())
        c = ease(u)
        look(Vector((lerp(0.35, -0.35, c), lerp(-5.0, -4.75, c), lerp(0.75, 0.62, c))), (lerp(-1.1, -1.6, c), -3.2, 0.26), 36,
             focus=(-1.6, -3.2, 0.2), fstop=3.2)
        return {'dock': (-2.1, -3.2, 0.42)}
    return 4.0, frame


def shot_lift():
    warehouse(skip=('pallet_1', 'pallet_2'))
    pal = pallet(-1.75, 2.1)
    other = pallet(-1.75, 3.1)

    def frame(u, t):
        # reverses onto the pallet, lifts, drives off
        back = ease(u / 0.40)
        up = ease((u - 0.40) / 0.22)
        go = ease((u - 0.60) / 0.55)
        x = lerp(-0.55, -1.17, back) + go * 0.9
        lift = 0.20 * up
        bot.pose(x, 2.1, 0.0, x, lift)
        pal.location = (-1.75 + go * 0.9, 2.1, max(0, lift - 0.03))
        c = ease(u)
        look(Vector((lerp(-0.2, 0.15, c), lerp(-0.05, 0.25, c), lerp(0.85, 0.62, c))), (lerp(-1.25, -0.95, c), 2.1, 0.27), 34,
             focus=(-1.2, 2.0, 0.25), fstop=3.5)
        return {'load': (-1.75 + go * 0.9, 2.1, 0.6 + lift)}
    return 4.0, frame


def shot_fleet():
    warehouse()
    two = Robot(copy=True)
    pa = Path2([(-0.6, 0), (2, 0), (9.9, 0), (10.7, -0.5), (10.95, -2.0)], 21)
    pb = Path2([(10.6, 2.6), (9.6, 2.8), (2.2, 2.8), (0.6, 2.7), (-0.4, 2.1)], 21)
    la, lb = obj('la', material('la', AMBER, 1, 2.4)), obj('lb', material('lb', CYAN, 1, 2.8))
    for r, m in ((bot, 0), (two, 1)):
        pass
    ga = obj('ga', material('ga', AMBER, 1, 3.0), *disc(0.30, 64, 0.25)); ga.location = (10.95, -2.0, 0.02)
    gb = obj('gb', material('gb', CYAN, 1, 3.0), *disc(0.30, 64, 0.25)); gb.location = (-0.4, 2.1, 0.02)

    def frame(u, t):
        da, db = lerp(1.0, 6.2, u), lerp(0.8, 5.8, u)
        x, y, a = pa.at(da); bot.pose(x, y, a, da)
        X, Y, A = pb.at(db); two.pose(X, Y, A, db)
        g = ease(u / 0.3)
        ribbon(la, pa.part(da + 0.3, lerp(da + 0.3, pa.len, g)), 0.06, 0.02)
        ribbon(lb, pb.part(db + 0.3, lerp(db + 0.3, pb.len, g)), 0.06, 0.02)
        c = ease(u)
        look(Vector((lerp(-2.6, -4.8, c), lerp(1.4, 1.3, c), lerp(3.4, 7.4, c))), (lerp(4.0, 4.6, c), lerp(1.4, 0.4, c), 0), 28)
        return {'a': (x, y, 0.55), 'b': (X, Y, 0.55)}
    return 4.0, frame


SHOTS = {k[5:]: v for k, v in list(globals().items()) if k.startswith('shot_')}

if __name__ == '__main__':
    name = next(a for a in ARGS[1:] if a in SHOTS)        # one shot per Blender run
    seconds, frame = SHOTS[name]()
    n = int(round(seconds * FPS))
    out = OUT / name
    out.mkdir(parents=True, exist_ok=True)
    todo = [int(float(v) * n) for v in TEST.split(',')] if TEST else range(max(FROM, 0), min(TO, n))
    track = {}
    for i in range(n) if not TEST else todo:
        render = i in todo
        if not render and TEST:
            continue
        if not render and FROM > 0:
            continue
        anchors = frame(i / (n - 1), i / FPS)
        bpy.context.view_layer.update()
        track[i] = {k: [round(v, 5) for v in (lambda c: (c.x * 1920, (1 - c.y) * 1080, c.z))(
            world_to_camera_view(scene, cam, Vector(p)))] for k, p in anchors.items()}
        if render:
            scene.render.filepath = str(out / (f'test_{i:04d}' if TEST else f'{i:04d}'))
            t0 = time.time()
            bpy.ops.render.render(write_still=True)
            print('FRAME', i, round(time.time() - t0, 1), flush=True)
    if not TEST:
        (OUT / f'{name}_{FROM:04d}.json').write_text(json.dumps(track))
    print('DONE', name, len(track))
