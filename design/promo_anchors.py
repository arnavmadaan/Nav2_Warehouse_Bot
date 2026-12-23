"""Where the robot's parts are on screen in the studio shots, so labels can be pinned to them.

    blender -b design/amr0.blend -P design/promo_anchors.py -- OUT_DIR
Same cameras as promo_shots.py; writes OUT_DIR/studio_<shot>.json without rendering.
"""
import json, re, sys
from pathlib import Path
import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector
OUT = Path(sys.argv[sys.argv.index('--') + 1])
src = (Path(bpy.data.filepath).parent / 'promo_shots.py').read_text()
src = src[:src.index('for shot in SHOTS:')]
sys.argv = ['x', '--', str(OUT)]
exec(compile(src, 'promo_shots', 'exec'))
def centre(names):
    pts = [o.matrix_world @ Vector(c) for o in bpy.data.objects if o.name in names for c in o.bound_box]
    return sum(pts, Vector()) / len(pts)
bpy.context.view_layer.update()
P = {'laser': centre(['lidar']), 'camera': centre(['camera']), 'forks': centre(['fork', 'fork.001']),
     'stop': centre(['stop_button']), 'wheel_l': centre(['tyre'])*1, 'wheel_r': centre(['tyre.001'])*1,
     'caster': centre(['caster']), 'light': centre(['light_front']), 'shell': centre(['shell']), 'mast': centre(['mast_top'])}
print('PARTS', {k: [round(c, 3) for c in v] for k, v in P.items()})
for shot, d in SHOT_DEFS.items():
    key_path(d['frames'], d['f_cam'], d['f_tgt'], d['lens'], d['fstop'], d.get('f_light'), d.get('f_robot'))
    out = {}
    for f in range(1, d['frames'] + 1):
        scene.frame_set(f); bpy.context.view_layer.update()
        off = Vector((rig.location.x, 0, 0))
        out[f - 1] = {k: [round(c.x * 1920, 2), round((1 - c.y) * 1080, 2), round(c.z, 3)]
                      for k, c in ((k, world_to_camera_view(scene, cam, v + off)) for k, v in P.items())}
    (OUT / f'studio_{shot}.json').write_text(json.dumps(out))
    print('ANCHORS', shot, out[0], out[d['frames'] - 1])
