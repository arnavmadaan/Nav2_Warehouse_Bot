"""Animated studio shots of AMR-0 for the promo video, from design/amr0.blend.

    blender -b design/amr0.blend -P design/promo_shots.py -- OUT_DIR [shot ...] [--test]

Shots: reveal, orbit, detail, glide. Each is rendered as OUT_DIR/<shot>/0001.png ...
at 1920x1080, 25 frames a second. --test renders only the middle frame of each shot.
"""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

ARGS = sys.argv[sys.argv.index('--') + 1:]
OUT = Path(ARGS[0])
TEST = '--test' in ARGS
SHOTS = [a for a in ARGS[1:] if not a.startswith('--')] or ['reveal', 'orbit', 'detail', 'glide']
FPS = 25

scene = bpy.context.scene
scene.render.engine = 'BLENDER_EEVEE'
scene.render.resolution_x, scene.render.resolution_y = 1920, 1080
scene.render.resolution_percentage = 100
scene.render.fps = FPS
scene.render.image_settings.file_format = 'PNG'
try:
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
except TypeError:
    pass
ee = scene.eevee
for attr, val in (('taa_render_samples', 32), ('use_raytracing', True),
                  ('use_shadows', True), ('shadow_ray_count', 2), ('shadow_step_count', 8)):
    if hasattr(ee, attr):
        setattr(ee, attr, val)

robot = [o for o in bpy.data.objects if o.type == 'MESH' and o.name != 'floor']
lights = [o for o in bpy.data.objects if o.type == 'LIGHT']
base_energy = {l.name: l.data.energy for l in lights}

# The whole robot on one parent, so it can glide; each wheel on a pivot at its axle.
rig = bpy.data.objects.new('rig', None)
scene.collection.objects.link(rig)
WHEEL_R, WHEEL_Y = 0.08, 0.20


def is_wheel_part(o):
    return o.name.split('.')[0] in ('tyre', 'hub', 'hub_cap', 'rim_back')


pivots = {}
for side, y in (('left', WHEEL_Y), ('right', -WHEEL_Y)):
    p = bpy.data.objects.new(f'wheel_{side}', None)
    p.location = (0, y, WHEEL_R)
    scene.collection.objects.link(p)
    p.parent = rig
    pivots[side] = p
bpy.context.view_layer.update()          # pivots must have their world position before parenting
for o in robot:
    if is_wheel_part(o):
        bb = [o.matrix_world @ Vector(c) for c in o.bound_box]
        cy = sum(v.y for v in bb) / 8
        p = pivots['left' if cy > 0 else 'right']
        mw = o.matrix_world.copy()
        o.parent = p
        o.matrix_world = mw
    else:
        mw = o.matrix_world.copy()
        o.parent = rig
        o.matrix_world = mw

cam_data = bpy.data.cameras.new('promo_cam')
cam = bpy.data.objects.new('promo_cam', cam_data)
scene.collection.objects.link(cam)
scene.camera = cam
target = bpy.data.objects.new('cam_target', None)
scene.collection.objects.link(target)
track = cam.constraints.new('TRACK_TO')
track.target = target
track.track_axis, track.up_axis = 'TRACK_NEGATIVE_Z', 'UP_Y'
cam_data.dof.use_dof = True
cam_data.dof.focus_object = target


def ease(u):
    return u * u * (3 - 2 * u)


def key_path(frames, f_cam, f_tgt, lens, fstop, f_light=None, f_robot=None, spin=0.0):
    """Keyframe every frame from functions of u in [0, 1]."""
    for f in range(1, frames + 1):
        u = (f - 1) / max(frames - 1, 1)
        cam.location = f_cam(u)
        target.location = f_tgt(u)
        cam_data.lens = lens(u) if callable(lens) else lens
        cam_data.dof.aperture_fstop = fstop
        cam.keyframe_insert('location', frame=f)
        target.keyframe_insert('location', frame=f)
        cam_data.keyframe_insert('lens', frame=f)
        k = f_light(u) if f_light else 1.0
        for l in lights:
            l.data.energy = base_energy[l.name] * k
            l.data.keyframe_insert('energy', frame=f)
        x = f_robot(u) if f_robot else 0.0
        rig.location = (x, 0, 0)
        rig.keyframe_insert('location', frame=f)
        for p in pivots.values():
            p.rotation_euler = (0, x / WHEEL_R + spin * u, 0)
            p.keyframe_insert('rotation_euler', frame=f)
    scene.frame_start, scene.frame_end = 1, frames


def polar(r, ang_deg, z, cx=0.1, cy=0.0):
    a = math.radians(ang_deg)
    return Vector((cx + r * math.cos(a), cy + r * math.sin(a), z))


SHOT_DEFS = {
    # out of the dark: lights rise while the camera pushes in low from the front-left
    'reveal': dict(frames=150,
                   f_cam=lambda u: polar(2.6 - 0.7 * ease(u), 28 + 8 * u, 0.32 + 0.05 * u),
                   f_tgt=lambda u: Vector((0.1, 0, 0.26)),
                   lens=50, fstop=2.8, f_light=lambda u: 0.02 + 0.98 * ease(min(1, u * 1.4))),
    # slow quarter orbit, front-right to rear-right, mid height
    'orbit': dict(frames=150,
                  f_cam=lambda u: polar(2.1, -30 - 100 * ease(u), 0.75),
                  f_tgt=lambda u: Vector((0.05, 0, 0.3)), lens=45, fstop=4.0),
    # close slide past the lidar towards the mast camera, shallow focus
    'detail': dict(frames=100,
                   f_cam=lambda u: Vector((0.95 - 0.22 * ease(u), -0.52 + 0.1 * ease(u), 0.36 + 0.03 * u)),
                   f_tgt=lambda u: Vector((0.245, 0.0, 0.21)),
                   lens=75, fstop=2.0),
    # tracking shot: the robot glides forward, wheels turning, camera alongside and low
    'glide': dict(frames=125,
                  f_cam=lambda u: Vector((0.9 * u - 0.1, -1.25, 0.16)),
                  f_tgt=lambda u: Vector((0.9 * u + 0.05, 0, 0.18)),
                  lens=35, fstop=2.8, f_robot=lambda u: 0.9 * u),
}

for shot in SHOTS:
    d = SHOT_DEFS[shot]
    key_path(d['frames'], d['f_cam'], d['f_tgt'], d['lens'], d['fstop'],
             d.get('f_light'), d.get('f_robot'))
    out = OUT / shot
    out.mkdir(parents=True, exist_ok=True)
    if TEST:
        scene.frame_set(d['frames'] // 2)
        scene.render.filepath = str(out / 'test.png')
        bpy.ops.render.render(write_still=True)
    else:
        scene.render.filepath = str(out / '####')
        bpy.ops.render.render(animation=True)
    for o in [cam, target, rig, cam_data] + list(pivots.values()) + [l.data for l in lights]:
        o.animation_data_clear()
    print('rendered', shot, flush=True)
