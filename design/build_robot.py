"""Builds the AMR-0 look in Blender and renders it.

    blender -b --factory-startup -P design/build_robot.py -- [view ...] [--fast]
    blender -b --factory-startup -P design/build_robot.py -- --export

Views: front, side, rear, carrying. --export skips the pictures and writes the
meshes the robot model uses, to src/amr_description/meshes.

Units are metres and match the URDF: x forward, y left, z up, and the origin is
on the floor midway between the drive wheels.
"""
import math, subprocess, sys
from pathlib import Path
import bpy, bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
FAST = "--fast" in ARGS
OUT = Path(__file__).resolve().parent

# ---- sizes ----------------------------------------------------------------
X_FRONT, X_REAR = 0.35, -0.15
HALF_W = 0.225
WHEEL_R, WHEEL_W, WHEEL_Y = 0.08, 0.04, 0.20
BUMPER_LO, BUMPER_HI = 0.042, 0.086
SHELL_LO = 0.090
HOOD_Z, ROOF_Z = 0.182, 0.345
LIDAR_X = 0.245
MAST_X, MAST_Y, MAST_TOP = -0.178, 0.085, 0.56
FORK_Y, FORK_LEN = 0.085, 0.29

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene

# ---- materials ------------------------------------------------------------
def material(name, color, rough, metal=0.0, coat=0.0, glow=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Coat Weight"].default_value = coat
    b.inputs["Coat Roughness"].default_value = 0.04
    if glow:
        b.inputs["Emission Color"].default_value = (*color, 1)
        b.inputs["Emission Strength"].default_value = glow
    return m

WHITE = material("pearl_white", (0.83, 0.84, 0.85), 0.28, coat=1.0)
GLASS = material("black_glass", (0.006, 0.006, 0.008), 0.06, coat=1.0)
SATIN = material("satin_black", (0.014, 0.014, 0.016), 0.38)
RUBBER = material("rubber", (0.018, 0.018, 0.018), 0.75)
STEEL = material("dark_steel", (0.10, 0.10, 0.11), 0.33, metal=1.0)
LED = material("led_white", (0.9, 0.96, 1.0), 0.3, glow=5)
LED_RED = material("led_red", (1.0, 0.02, 0.015), 0.3, glow=3)
RED = material("stop_red", (0.6, 0.01, 0.01), 0.3, coat=1.0)
WOOD = material("pallet", (0.42, 0.27, 0.14), 0.7)
CARD = material("carton", (0.48, 0.33, 0.19), 0.8)

# ---- mesh helpers ---------------------------------------------------------
def make(name, bm, mat, smooth=35):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    me.materials.append(mat)
    if smooth:
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(smooth))
    return ob

def apply_mods(ob):
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.clear()
    ob.data = me

def boolean(ob, cutter, op, smooth=35):
    m = ob.modifiers.new("b", "BOOLEAN")
    m.operation, m.object, m.solver = op, cutter, "EXACT"
    apply_mods(ob)
    bpy.data.objects.remove(cutter)
    ob.data.shade_smooth()
    ob.data.set_sharp_from_angle(angle=math.radians(smooth))
    return ob

def box(name, centre, size, mat, r=0.0, seg=4):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1)
    for v in bm.verts:
        v.co = Vector(c + a * s for c, a, s in zip(centre, v.co, size))
    if r:
        bmesh.ops.bevel(bm, geom=bm.edges[:], offset=r, segments=seg,
                        profile=0.5, affect="EDGES")
    return make(name, bm, mat)

def lathe(name, profile, mat, centre, axis="z", seg=96):
    """Spin (radius, height) points round an axis; height points along it."""
    bm = bmesh.new()
    rings = []
    for r, h in profile:
        ring = []
        for i in range(seg if r > 1e-6 else 1):
            a = 2 * math.pi * i / seg
            c, s = r * math.cos(a), r * math.sin(a)
            p = {"z": (c, s, h), "y": (c, h, s), "-y": (c, -h, s)}[axis]
            ring.append(bm.verts.new(Vector(p) + Vector(centre)))
        rings.append(ring)
    for a, b in zip(rings, rings[1:]):
        for i in range(seg):
            j = (i + 1) % seg
            f = [a[i % len(a)], a[j % len(a)], b[j % len(b)], b[i % len(b)]]
            f = list(dict.fromkeys(f))
            if len(f) > 2:
                bm.faces.new(f)
    for ring in (rings[0], rings[-1]):
        if len(ring) > 2:
            bm.faces.new(ring)
    return make(name, bm, mat)

def prism(points, lo, hi, axis):
    """Closed outline pushed along an axis. Used only for cutting."""
    bm = bmesh.new()
    def at(u, v, t):
        return (u, v, t) if axis == "z" else (t, u, v)
    a = [bm.verts.new(at(u, v, lo)) for u, v in points]
    b = [bm.verts.new(at(u, v, hi)) for u, v in points]
    n = len(points)
    bm.faces.new(a); bm.faces.new(b)
    for i in range(n):
        bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    return make("cutter", bm, SATIN, smooth=0)

def rounded(corners, r, seg=10):
    """Round the corners of a convex outline."""
    out = []
    n = len(corners)
    for i in range(n):
        p, a, b = (Vector(corners[k % n]) for k in (i, i - 1, i + 1))
        s, e = p + (a - p).normalized() * r, p + (b - p).normalized() * r
        for k in range(seg + 1):
            t = k / seg
            out.append(tuple((1 - t) ** 2 * s + 2 * t * (1 - t) * p + t * t * e))
    return out

# ---- the body surface -----------------------------------------------------
def ease(t):
    t = min(1, max(0, t))
    return t * t * t * (t * (6 * t - 15) + 10)

def roofline(x):
    z = HOOD_Z + (ROOF_Z - HOOD_Z) * ease((0.185 - x) / 0.255)
    nose = max(0, (x - 0.16) / (X_FRONT - 0.16))
    return z - 0.030 * nose ** 2.2

def plan_width(x, half):
    def end(d, length, n):
        return (max(0, 1 - max(0, d / length) ** n)) ** (1 / n)
    return half * end(x - (X_FRONT - 0.15), 0.15, 2.9) * end((X_REAR + 0.05) - x, 0.05, 3.2)

def roll(x, r):
    """Round the top edge over at the nose and tail."""
    d = min(X_FRONT - x, x - X_REAR, r)
    return r - math.sqrt(max(0, r * r - (r - d) ** 2))

def lean_in(z):
    return 1 - 0.20 * ease((z - 0.15) / 0.26)

def loft(name, mat, lo, top, half=HALF_W, grow=0.0, r_top=0.030, r_lo=0.006):
    """Skin the body shape between height `lo` and the function `top`."""
    nx, arc, side = 110, 9, 18
    bm = bmesh.new()
    rings = []
    mid, hl = (X_FRONT + X_REAR) / 2, (X_FRONT - X_REAR) / 2
    for i in range(nx + 1):
        c = -math.cos(math.pi * i / nx)
        xs = mid + hl * c
        x = mid + (hl + grow) * c
        w = max(plan_width(xs, half) + grow, 1e-4) if 0 < i < nx else 1e-4
        zt, zb = top(xs) + grow - roll(xs, r_top), lo - grow
        rt, rb = min(r_top, w * .95, (zt - zb) * .45), min(r_lo, w * .95, (zt - zb) * .45)
        pts = [(0, zb)]
        pts += [(w - rb + rb * math.sin(a), zb + rb - rb * math.cos(a))
                for a in (math.pi / 2 * k / arc for k in range(arc + 1))]
        z0, z1 = zb + rb, zt - rt
        pts += [(w, z0 + (z1 - z0) * k / side) for k in range(1, side)]
        pts += [(w - rt + rt * math.cos(a), zt - rt + rt * math.sin(a))
                for a in (math.pi / 2 * k / arc for k in range(arc + 1))]
        pts += [((w - rt) * k / 6, zt) for k in range(5, 0, -1)] + [(0, zt)]
        left = [(y * lean_in(z), z) for y, z in pts]
        full = left + [(-y, z) for y, z in reversed(left[1:-1])]
        rings.append([bm.verts.new((x, y, z)) for y, z in full])
    n = len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(rings[0]); bm.faces.new(rings[-1])
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=3e-4)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-5)
    return make(name, bm, mat)

def skin_panel(name, mat, cutter, grow):
    return boolean(loft(name, mat, SHELL_LO, roofline, grow=grow), cutter, "INTERSECT")

def arch_cutters(ob):
    for s in (1, -1):
        c = lathe("cutter", [(0, 0), (0.0905, 0), (0.0905, 0.2), (0, 0.2)], SATIN,
                  (0, s * 0.174, WHEEL_R), "y" if s > 0 else "-y")
        boolean(ob, c, "DIFFERENCE")

shell = loft("shell", WHITE, SHELL_LO, roofline)
bvh = BVHTree.FromObject(shell, bpy.context.evaluated_depsgraph_get())
arch_cutters(shell)
bumper = loft("bumper", SATIN, BUMPER_LO, lambda x: BUMPER_HI, grow=0.002, r_top=0.005, r_lo=0.012)
arch_cutters(bumper)
loft("core", SATIN, 0.05, lambda x: min(0.16, roofline(x) - 0.035), half=0.172, grow=-0.006, r_top=0.004)

# One sheet of black glass runs from the hood over the roof.
glass = rounded([(0.172, -0.150), (0.172, 0.150), (-0.118, 0.128), (-0.118, -0.128)], 0.035)
skin_panel("glass", GLASS, prism(glass, 0.12, 0.6, "z"), 0.0022)
# Front light line, and the camera window under it.
z = 0.133
skin_panel("light_front", LED, prism([(-.5, z - .0020), (.5, z - .0020), (.5, z + .0020), (-.5, z + .0020)], 0.262, 0.6, "x"), 0.0010)
cam = rounded([(-0.048, 0.101), (0.048, 0.101), (0.048, 0.121), (-0.048, 0.121)], 0.0098)
skin_panel("camera_window", GLASS, prism(cam, 0.25, 0.6, "x"), 0.0011)
for s in (1, -1):
    a, b = sorted((s * 0.125, s * 0.185))
    skin_panel("light_rear", LED_RED, prism([(a, .168), (b, .168), (b, .172), (a, .172)], -0.5, -0.10, "x"), 0.0010)

# ---- laser ----------------------------------------------------------------
lz = roofline(LIDAR_X) - 0.003
lathe("lidar_base", [(0, 0), (.040, 0), (.040, .006), (.037, .008), (0, .008)], SATIN, (LIDAR_X, 0, lz))
lathe("lidar", [(0, .008), (.0335, .008), (.0335, .033), (.0325, .037), (.029, .039), (0, .039)], GLASS, (LIDAR_X, 0, lz))

# ---- wheels ---------------------------------------------------------------
def wheel(s):
    ax, c = ("y" if s > 0 else "-y"), (0, s * WHEEL_Y, WHEEL_R)
    h = WHEEL_W / 2
    lathe("tyre", [(.060, -h), (.074, -h), (.0785, -h + .003), (.080, -h + .008), (.080, h - .008),
                   (.0785, h - .003), (.074, h), (.0625, h), (.0610, h - .002), (.060, h - .006)], RUBBER, c, ax)
    lathe("rim_back", [(0, -h + .002), (.0605, -h + .002), (.0605, h - .009), (0, h - .009)], SATIN, c, ax)
    hub = lathe("hub", [(0, h - .008), (.0595, h - .008), (.0595, h - .0030), (.0585, h - .0018),
                        (.040, h + .0002), (.016, h - .0010), (0, h - .0010)], WHITE, c, ax)
    for k in range(5):                       # five slim swept slots
        a0 = 2 * math.pi * k / 5 + math.pi / 2
        def pt(r, a):
            return (r * math.cos(a), r * math.sin(a))
        line = [pt(r, a0 + s * (r - .022) * 9) for r in (.022, .029, .036, .043, .050)]
        half = [.0012, .0022, .0030, .0035, .0030]
        L, R = [], []
        for i, (p, w) in enumerate(zip(line, half)):
            q0, q1 = Vector(line[max(0, i - 1)]), Vector(line[min(4, i + 1)])
            d = (q1 - q0).normalized(); nrm = Vector((-d.y, d.x)) * w
            L.append(Vector(p) + nrm); R.append(Vector(p) - nrm)
        bm = bmesh.new()
        ol = L + R[::-1]
        y0, y1 = s * (WHEEL_Y + h - .02), s * (WHEEL_Y + h + .02)
        a = [bm.verts.new((p.x, y0, p.y + WHEEL_R)) for p in ol]
        b = [bm.verts.new((p.x, y1, p.y + WHEEL_R)) for p in ol]
        bm.faces.new(a); bm.faces.new(b)
        for i in range(len(ol)):
            j = (i + 1) % len(ol)
            bm.faces.new((a[i], a[j], b[j], b[i]))
        boolean(hub, make("cutter", bm, SATIN, 0), "DIFFERENCE")
    lathe("hub_cap", [(0, h - .004), (.0115, h - .004), (.0115, h + .0002), (.0105, h + .001), (0, h + .001)], GLASS, c, ax)
WHEELS = {}
for side_name, s in (("left", 1), ("right", -1)):
    before = set(scene.objects)
    wheel(s)
    WHEELS[side_name] = [o for o in scene.objects if o not in before]
bm = bmesh.new()
bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=0.025)
for v in bm.verts:
    v.co += Vector((0.28, 0, 0.025))
CASTER = make("caster", bm, STEEL)

# ---- lift: mast stays put, carriage is separate so it can move later -------
for s in (1, -1):
    box("mast", (MAST_X, s * MAST_Y, (0.05 + MAST_TOP) / 2), (0.026, 0.020, MAST_TOP - 0.05), SATIN, 0.004)
    box("mast_foot", (-0.155, s * MAST_Y, 0.085), (0.05, 0.026, 0.05), SATIN, 0.004)
    box("mast_tie", (-0.155, s * MAST_Y, 0.285), (0.05, 0.016, 0.018), SATIN, 0.003)
box("mast_top", (MAST_X, 0, MAST_TOP - 0.009), (0.026, 2 * MAST_Y + 0.020, 0.018), SATIN, 0.004)

# Camera housing on top, tilted to look back and down over the load.
tilt = Matrix.Translation((MAST_X - 0.004, 0, MAST_TOP + 0.022)) @ Matrix.Rotation(math.radians(-35), 4, "Y")
parts = [box("camera", (0, 0, 0), (0.036, 0.104, 0.034), SATIN, 0.008),
         box("camera_face", (-0.0175, 0, 0), (0.003, 0.092, 0.023), GLASS, 0.0014)]
for y, rad in ((-0.030, 0.0065), (0.0, 0.0045), (0.030, 0.0065)):
    ring = lathe("camera_lens", [(0, 0), (rad, 0), (rad, .0012), (rad - .0012, .0012), (rad - .0012, .0004), (0, .0004)], STEEL, (0, 0, 0), seg=40)
    ring.data.transform(Matrix.Translation((-0.0188, y, 0)) @ Matrix.Rotation(math.radians(-90), 4, "Y"))
    parts.append(ring)
for o in parts:
    o.data.transform(tilt)
box("camera_neck", (MAST_X, 0, MAST_TOP + 0.004), (0.018, 0.034, 0.022), SATIN, 0.003)

CARRIAGE = []
cx = MAST_X - 0.024
CARRIAGE.append(box("carriage", (cx, 0, 0.075), (0.014, 0.235, 0.085), WHITE, 0.005))
CARRIAGE.append(box("carriage_band", (cx - 0.0068, 0, 0.098), (0.003, 0.205, 0.016), GLASS, 0.0012))
for s in (1, -1):
    bm = bmesh.new()                         # tapered fork with a rounded root
    x0, x1 = cx - 0.004, cx - 0.004 - FORK_LEN
    side = [(x0, .100), (x0 - .011, .100), (x0 - .011, .040), (x0 - .014, .033), (x0 - .021, .030),
            (x1 + .012, .022), (x1, .019), (x1, .016), (x0, .016)]
    a = [bm.verts.new((x, s * FORK_Y - .024, z)) for x, z in side]
    b = [bm.verts.new((x, s * FORK_Y + .024, z)) for x, z in side]
    bm.faces.new(a); bm.faces.new(b)
    for i in range(len(side)):
        j = (i + 1) % len(side)
        bm.faces.new((a[i], a[j], b[j], b[i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    tips = [e for e in bm.edges if all(abs(v.co.x - x1) < 1e-5 for v in e.verts) and abs(e.verts[0].co.z - e.verts[1].co.z) > 1e-4]
    bmesh.ops.bevel(bm, geom=tips, offset=.014, segments=6, profile=.5, affect="EDGES")
    CARRIAGE.append(make("fork", bm, STEEL, 30))

# Emergency stop, set into the back edge of the roof.
lathe("stop_ring", [(0, 0), (.017, 0), (.017, .003), (0, .003)], SATIN, (-0.105, 0.0, ROOF_Z - .0005))
lathe("stop_button", [(0, .003), (.0115, .003), (.0115, .009), (.0100, .011), (0, .0115)], RED, (-0.105, 0.0, ROOF_Z - .0005))

# ---- name -----------------------------------------------------------------
font = subprocess.run(["fc-match", "-f", "%{file}", "JetBrainsMono Nerd Font:style=Regular"],
                      capture_output=True, text=True).stdout
def name_on_side(s, centre_x, base_z, size):
    cu = bpy.data.curves.new("name", "FONT")
    cu.body, cu.size, cu.align_x, cu.resolution_u = "AMR-0", size, "CENTER", 8
    cu.font = bpy.data.fonts.load(font)
    ob = bpy.data.objects.new("name", cu)
    scene.collection.objects.link(ob)
    apply_me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(ob)
    bm = bmesh.new(); bm.from_mesh(apply_me)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.subdivide_edges(bm, edges=[e for e in bm.edges if e.calc_length() > .006], cuts=2)
    for v in bm.verts:                       # lay the letters onto the curved side
        x, z = centre_x - s * v.co.x, base_z + v.co.y
        hit = bvh.ray_cast(Vector((x, s * 1.0, z)), Vector((0, -s, 0)))[0]
        v.co = (x, (hit.y if hit else s * .2) + s * .0007, z)
    make("name", bm, SATIN, 0)
print("FONT", font)
for s in (1, -1):
    name_on_side(s, -0.005, 0.212, 0.052)

# ---- export: one mesh per moving part, each centred on its own joint ---------
def export(name, objects, origin):
    for o in scene.objects:
        o.select_set(False)
    for o in objects:
        o.data.transform(Matrix.Translation(-Vector(origin)))
        o.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.join()
    path = OUT.parent / "src/amr_description/meshes" / f"{name}.glb"
    path.parent.mkdir(exist_ok=True)
    # ROS uses z up, so switch off glTF's usual y-up conversion.
    bpy.ops.export_scene.gltf(filepath=str(path), export_format="GLB", use_selection=True,
                              export_yup=False, export_apply=True)
    ob = bpy.context.view_layer.objects.active
    lo = [min(v.co[i] for v in ob.data.vertices) for i in range(3)]
    hi = [max(v.co[i] for v in ob.data.vertices) for i in range(3)]
    print("EXPORT", name, "faces", len(ob.data.polygons), [round(v, 3) for v in lo], [round(v, 3) for v in hi])

if "--export" in ARGS:
    moving = set(CARRIAGE) | {CASTER} | {o for w in WHEELS.values() for o in w}
    body = [o for o in scene.objects if o not in moving]
    export("body", body, (0, 0, WHEEL_R))
    export("forks", CARRIAGE, (cx, 0, 0))
    for side_name, s in (("left", 1), ("right", -1)):
        export(f"{side_name}_wheel", WHEELS[side_name], (0, s * WHEEL_Y, WHEEL_R))
    sys.exit()

# ---- studio and camera ----------------------------------------------------
def staging():
    w = bpy.data.worlds.new("w"); scene.world = w; w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (0.42, 0.44, 0.47, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.35
    floor = material("floor", (0.20, 0.205, 0.215), 0.32)
    bowl = [(0, 0), (3.5, 0)]                # floor that curves up into the wall
    bowl += [(3.5 + 2.5 * math.sin(a), 2.5 - 2.5 * math.cos(a)) for a in (math.pi / 2 * k / 24 for k in range(1, 25))]
    bowl += [(6.0, 5.0)]
    bm = lathe("floor", bowl, floor, (0, 0, 0), seg=128)
    bmd = bmesh.new(); bmd.from_mesh(bm.data)
    bmesh.ops.delete(bmd, geom=[f for f in bmd.faces if len(f.verts) > 4], context="FACES")
    bmd.to_mesh(bm.data); bmd.free()
    def light(loc, target, size, power):
        d = bpy.data.lights.new("l", "AREA"); d.shape = "RECTANGLE"
        d.size, d.size_y, d.energy = *size, power
        o = bpy.data.objects.new("l", d); scene.collection.objects.link(o)
        o.location = loc
        o.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    light((0.75, 0, 1.9), (0, 0, 0), (0.8, 0.8), 30)
    light((1.6, 1.7, 1.0), (0, 0, .15), (0.5, 1.6), 16)
    light((1.5, -1.9, 0.8), (0, 0, .15), (0.4, 1.6), 9)
    light((-1.9, 1.2, 1.1), (0, 0, .2), (0.5, 1.6), 15)
    light((-1.7, -1.6, 1.2), (0, 0, .2), (0.5, 1.6), 9)
staging()

VIEWS = {"front": ((1.30, 1.05, 0.62), (-0.05, 0, 0.235), 52),
         "side": ((-0.06, 2.3, 0.30), (-0.06, 0, 0.265), 66),
         "rear": ((-1.35, 0.98, 0.66), (-0.10, 0, 0.235), 50),
         "carrying": ((-1.30, -1.15, 0.62), (-0.10, 0, 0.25), 50)}

def carry():
    for o in CARRIAGE:
        o.location.z += 0.11
    px, pz = cx - 0.165, 0.130
    for i in range(5):
        box("slat", (px - .125 + i * .0625, 0, pz + .046), (.046, .32, .010), WOOD, .001)
    for y in (-.145, 0, .145):
        box("runner", (px, y, pz + .0205), (.296, .028, .041), WOOD, .001)
    box("carton", (px, 0, pz + .051 + .075), (.24, .26, .15), CARD, .003)
    box("tape", (px, 0, pz + .051 + .0752), (.2404, .035, .1506), SATIN, .001)

scene.render.engine = "CYCLES"
scene.cycles.samples = 24 if FAST else 56
scene.cycles.use_denoising = True
scene.cycles.use_adaptive_sampling, scene.cycles.adaptive_threshold = True, 0.03
scene.render.resolution_x, scene.render.resolution_y = (960, 600) if FAST else (1600, 1000)
scene.view_settings.look = "AgX - Medium High Contrast"
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "amr0.blend"))
for v in [a for a in ARGS if a in VIEWS] or list(VIEWS):
    if v == "carrying":
        carry()
    loc, target, lens = VIEWS[v]
    cd = bpy.data.cameras.new(v); cd.lens = lens
    co = bpy.data.objects.new(v, cd); scene.collection.objects.link(co)
    co.location = loc
    co.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    scene.camera = co
    scene.render.filepath = str(OUT / "renders" / f"{v}.png")
    bpy.ops.render.render(write_still=True)
