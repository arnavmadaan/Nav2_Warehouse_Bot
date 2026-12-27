"""Writes the warehouse: src/amr_gazebo/worlds/warehouse.sdf

    python3 design/build_warehouse.py

Units are metres. The origin is where the robot starts, facing +x down aisle A2,
so positions in this world match positions in the robot's own map.

      west wall                                                 east wall
      +--bench--+ rack A ====================================== +office+
      | IN        aisle A1 (1.8 m)                                     |
      |         # rack B ===============   ==================== #      |
      | start ->  aisle A2 (1.8 m)                                     |
      |           rack C ======================================    OUT |
      |           aisle A3 (1.2 m, narrow)                             |
      | CHARGE         rack D =================================        |
      |           south lane (1.5 m)                                   |
      +----------------------------------------------------------------+
"""
import random
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "src/amr_gazebo/worlds/warehouse.sdf"
random.seed(7)                      # same boxes every time

WEST, EAST, SOUTH, NORTH = -2.3, 12.7, -5.4, 4.6
WALL_H, WALL_T = 1.2, 0.12
BAY, RACK_X, RACK_H = 1.3, 2.2, 1.65
LEVELS = (0.72, 1.22)               # shelf heights
# name, y centre, depth, bays present (0 = west end). Every bay needs boxes on the floor:
# an empty one looks to the laser like a way through the shelf.
RACKS = [("A", 4.10, 0.8, (0, 1, 2, 3, 4, 5)),
         ("B", 1.40, 1.0, (0, 1, 2, 4, 5)),      # gap at bay 3 is a shortcut
         ("C", -1.40, 1.0, (0, 1, 2, 3, 4, 5)),
         ("D", -3.50, 0.8, (1, 2, 3, 4, 5))]
# Shelf faces the robot can work at: rack, which face ('N' looks north), aisle it's reached from.
# Aisle A3 (1.2 m) is drive-through only: turning round in it would leave ~10 cm each side.
FACES = [("A", "S", "A1"), ("B", "N", "A1"), ("B", "S", "A2"), ("C", "N", "A2"), ("D", "S", "south lane")]
STAND = 0.75                        # robot centre to shelf face at a shelf station
MARKER = (0.16, 0.30)               # ArUco label: size, centre height (seen by the mast camera)
IN_BAYS = [(-1.75, 3.1), (-1.75, 2.1), (-1.75, 1.1)]
OUT_BAYS = [(12.15, -1.0), (12.15, -2.0), (12.15, -3.0)]
CHARGERS = [-3.2, -4.4]
CHARGER_STOP = -1.4                 # robot centre when charging: ~73 cm from the charger, so the
                                    # forks (they sweep 54 cm) have room when it turns to leave
# Traffic rules, not objects: areas as x from, x to, y from, y to. Used by build_masks.py.
KEEPOUT = {"people crossing": (RACK_X + 3 * BAY, RACK_X + 4 * BAY, .9, 1.9),   # the gap in rack B
           "office door": (11.3, EAST, 2.6, 3.2)}
SLOW = {"aisle A3": (RACK_X, RACK_X + 6 * BAY, -3.1, -1.9, 40),                # last: % of top speed
        "inbound bays": (WEST, -.2, .6, 3.6, 40)}

COLORS = {                          # red, green, blue, roughness
    "floor": (.74, .75, .76, .5), "wall": (.90, .91, .92, .8), "black": (.035, .035, .04, .5),
    "rack": (.06, .065, .075, .5), "amber": (1.0, .55, .05, .5), "deck": (.30, .31, .33, .7),
    "white": (.92, .93, .94, .4), "line": (1.0, .62, .06, .7), "blue": (.10, .42, .85, .6),
    "green": (.08, .68, .36, .6), "glass": (.05, .07, .09, .1), "wood": (.66, .46, .27, .9),
    "carton1": (.72, .53, .34, .9), "carton2": (.63, .45, .28, .9), "carton3": (.79, .62, .43, .9),
    "tote": (.16, .19, .23, .5), "steel": (.62, .64, .66, .4)}

class Model:
    """A thing in the world made of plain boxes. Boxes are given as min and max corners."""
    def __init__(self, name, pose=(0, 0, 0), mass=None):
        self.name, self.pose, self.mass, self.parts, self.n = name, pose, mass, [], 0

    def _box(self, kind, x, y, z, extra=""):
        self.n += 1
        c = " ".join(f"{(a + b) / 2:.4f}" for a, b in (x, y, z))
        s = " ".join(f"{abs(b - a):.4f}" for a, b in (x, y, z))
        self.parts.append(f'<{kind} name="{kind[0]}{self.n}"><pose>{c} 0 0 0</pose>'
                          f'<geometry><box><size>{s}</size></box></geometry>{extra}</{kind}>')

    def look(self, color, x, y, z, glow=False):
        r, g, b, rough = COLORS[color]
        rgb = f"{r} {g} {b} 1"
        self._box("visual", x, y, z, f"<material><ambient>{rgb}</ambient><diffuse>{rgb}</diffuse>"
                  + (f"<emissive>{rgb}</emissive>" if glow else "")
                  + f"<pbr><metal><metalness>0</metalness><roughness>{rough}</roughness></metal></pbr></material>")

    def solid(self, x, y, z):
        self._box("collision", x, y, z)

    def both(self, color, x, y, z):
        self.look(color, x, y, z); self.solid(x, y, z)

    def xml(self):
        x, y, z = self.pose
        inertia = ""
        if self.mass:
            i = self.mass * 0.012
            inertia = (f"<inertial><pose>0 0 0.1 0 0 0</pose><mass>{self.mass}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy>"
                       f"<izz>{i}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")
        return (f'<model name="{self.name}"><static>{"false" if self.mass else "true"}</static><pose>{x} {y} {z} 0 0 0</pose>'
                f'<link name="link">{inertia}\n' + "\n".join(self.parts) + "\n</link></model>")

models = []
def model(*a, **k):
    models.append(Model(*a, **k)); return models[-1]

# ---- floor and painted lines -------------------------------------------------
m = model("floor")
m.look("floor", (WEST, EAST), (SOUTH, NORTH), (-.02, 0))
m.parts.append('<collision name="ground"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>')
def paint(color, x0, x1, y0, y1, top=.002):
    m.look(color, (x0, x1), (y0, y1), (0, top))
def outline(color, x0, x1, y0, y1, w=.04):
    paint(color, x0, x1, y0, y0 + w); paint(color, x0, x1, y1 - w, y1)
    paint(color, x0, x0 + w, y0 + w, y1 - w); paint(color, x1 - w, x1, y0 + w, y1 - w)
RACK_END = RACK_X + 6 * BAY
for lo, hi in ((1.9, 3.7), (-.9, .9), (-3.1, -1.9)):          # aisle edges
    for y in (lo + .10, hi - .14):
        paint("line", RACK_X, RACK_END, y, y + .04)
for i in range(6):                                            # crossing in front of the start
    paint("white", 1.25, 1.75, -.80 + i * .30, -.65 + i * .30, .0025)
for x, y in IN_BAYS:
    outline("blue", x - .45, x + .45, y - .40, y + .40)
for x, y in OUT_BAYS:
    outline("green", x - .45, x + .45, y - .40, y + .40)
for y in CHARGERS:
    outline("line", WEST + .10, WEST + 1.15, y - .42, y + .42)

# ---- walls ---------------------------------------------------------------
m = model("walls")
for x, y in (((WEST - WALL_T, WEST), (SOUTH - WALL_T, NORTH + WALL_T)), ((EAST, EAST + WALL_T), (SOUTH - WALL_T, NORTH + WALL_T)),
             ((WEST, EAST), (SOUTH - WALL_T, SOUTH)), ((WEST, EAST), (NORTH, NORTH + WALL_T))):
    m.both("wall", x, y, (0, WALL_H))
    m.look("black", (x[0] - .004, x[1] + .004), (y[0] - .004, y[1] + .004), (0, .10))
    m.look("black", (x[0] - .01, x[1] + .01), (y[0] - .01, y[1] + .01), (WALL_H, WALL_H + .03))
m.look("steel", (EAST - .03, EAST), (-3.5, -.5), (.10, 1.12))      # roller door behind OUT
for k in range(6):
    m.look("black", (EAST - .034, EAST - .03), (-3.5, -.5), (.25 + k * .15, .258 + k * .15))

# ---- racks -----------------------------------------------------------------
def stock(m, x0, x1, y, depth, z, height, gap):
    """Fill one shelf with boxes of mixed widths."""
    x = x0 + gap
    while x < x1 - gap - .25:
        w = min(random.choice((.32, .42, .55)), x1 - gap - x)
        h = height * random.uniform(.60, .95)
        d = depth / 2 - random.uniform(.05, .10)
        m.look(random.choice(("carton1", "carton1", "carton2", "carton3", "tote", "white")), (x, x + w), (y - d, y + d), (z, z + h))
        x += w + random.uniform(.03, .09)

for name, y, depth, bays in RACKS:
    m = model(f"rack_{name}")
    lo, hi = y - depth / 2, y + depth / 2
    posts = sorted({b for b in bays} | {b + 1 for b in bays})
    for p in posts:
        x = RACK_X + p * BAY
        for yy in (lo, hi - .06):
            m.look("rack", (x - .03, x + .03), (yy, yy + .06), (0, RACK_H))
        m.look("rack", (x - .012, x + .012), (lo + .06, hi - .06), (.95, 1.0))
    run = []
    for b in bays:                                           # join neighbouring bays
        if run and run[-1][1] == b: run[-1][1] = b + 1
        else: run.append([b, b + 1])
    for a, b in run:
        xa, xb = RACK_X + a * BAY, RACK_X + b * BAY
        m.solid((xa - .03, xb + .03), (lo, hi), (0, RACK_H))
        for z in LEVELS:
            m.look("deck", (xa, xb), (lo + .04, hi - .04), (z - .02, z))
            for yy in (lo + .005, hi - .035):
                m.look("amber", (xa + .03, xb - .03), (yy, yy + .03), (z - .08, z))
    for b in bays:
        x0, x1 = RACK_X + b * BAY + .05, RACK_X + (b + 1) * BAY - .05
        m.look("wood", (x0 + .04, x1 - .04), (lo + .05, hi - .05), (.02, .11))
        stock(m, x0, x1, y, depth, .11, .48, .05)
        stock(m, x0, x1, y, depth, LEVELS[0], .38, .04)
        if random.random() < .75:
            stock(m, x0, x1, y, depth, LEVELS[1], .42, .06)

# ---- one-off landmarks, so no two places look the same to the laser ---------
m = model("pillars")
for x, y in ((.9, 1.4), (11.4, 1.4)):
    m.both("white", (x - .15, x + .15), (y - .15, y + .15), (0, WALL_H + .4))
    for k in range(4):
        m.look("amber" if k % 2 else "black", (x - .156, x + .156), (y - .156, y + .156), (k * .12, k * .12 + .12))

m = model("office")
m.both("white", (11.5, EAST), (3.2, NORTH), (0, 1.5))
m.look("glass", (11.494, 11.5), (3.45, 4.45), (.55, 1.25))
m.look("glass", (11.75, 12.5), (3.194, 3.2), (.05, 1.25))
m.look("black", (11.48, EAST), (3.18, NORTH), (1.5, 1.54))

m = model("bench")
m.look("wood", (-1.0, .8), (3.95, 4.55), (.70, .74))
for x in (-.96, .70):
    m.look("rack", (x, x + .06), (4.0, 4.5), (0, .70))
m.look("rack", (-.90, .70), (4.2, 4.5), (.12, .50))
m.solid((-1.0, .8), (3.95, 4.55), (0, .74))
m.look("black", (-.5, -.1), (4.38, 4.41), (.82, 1.08)); m.look("carton1", (.2, .6), (4.1, 4.4), (.74, .98))

for i, y in enumerate(CHARGERS, 1):
    m = model(f"charger_{i}")
    m.both("white", (WEST, WEST + .14), (y - .17, y + .17), (0, .62))
    m.look("black", (WEST + .14, WEST + .146), (y - .12, y + .12), (.06, .50))
    m.look("green", (WEST + .146, WEST + .150), (y - .09, y + .09), (.44, .455), glow=True)
    m.look("steel", (WEST + .146, WEST + .165), (y - .06, y + .06), (.10, .13))

# ---- pallets the robot can carry: sized to its forks, 1 kg each --------------
for i, ((x, y), color) in enumerate(zip(IN_BAYS[:2], ("carton1", "tote")), 1):
    m = model(f"pallet_{i}", (x, y, .001), mass=1.0)
    for s in (-.145, 0, .145):
        m.both("wood", (-.148, .148), (s - .014, s + .014), (0, .041))
    for k in range(5):
        m.look("wood", (-.148 + k * .0625, -.102 + k * .0625), (-.16, .16), (.041, .051))
    m.solid((-.148, .148), (-.16, .16), (.041, .051))
    m.both(color, (-.12, .12), (-.13, .13), (.051, .24))

# ---- shelf labels and the station list -------------------------------------
# Each shelf station gets an ArUco marker (design/build_markers.py) on the shelf face,
# where the mast camera looks when the robot parks with its back to the shelf.
stations = ["# Made by design/build_warehouse.py: change that file, not this one.",
            "# Named places AMR-0 can drive to, in map coordinates (metres, degrees).",
            "# yaw is the way the robot FACES. At a shelf it parks with its back (forks and mast",
            "# camera) to the shelf, fork tips ~25 cm from the shelf face; `marker` is the ArUco",
            "# label on that shelf. Shelf names: <rack>-<bay><face>, bays 1-6 from the west.",
            "stations:",
            "  home:      {x: 0.0, y: 0.0, yaw: 0}"]
stations += [f"  IN-{i}:      {{x: -0.8, y: {y}, yaw: 0}}" for i, (_, y) in enumerate(IN_BAYS, 1)]
stations += [f"  OUT-{i}:     {{x: 10.95, y: {y}, yaw: 180}}" for i, (_, y) in enumerate(OUT_BAYS, 1)]
stations += [f"  charger-{i}: {{x: {CHARGER_STOP}, y: {y}, yaw: 180}}" for i, y in enumerate(CHARGERS, 1)]
m = model("shelf_labels")
marker_id = 0
for rack, side, aisle in FACES:
    y, depth, bays = next((r[1], r[2], r[3]) for r in RACKS if r[0] == rack)
    face = y + depth / 2 if side == "N" else y - depth / 2
    out = 1 if side == "N" else -1
    for b in bays:
        x = RACK_X + BAY * (b + 0.5)
        half, zc = MARKER[0] / 2, MARKER[1]
        # A thin plate standing 5 mm proud of the shelf face, textured with the marker.
        y0, y1 = sorted((face + out * 0.001, face + out * 0.005))
        c = f"{x:.4f} {(y0 + y1) / 2:.4f} {zc:.4f}"
        flip = "" if side == "N" else " 0 0 3.14159"   # turn the plate so the label faces the aisle
        m.parts.append(f'<visual name="marker_{marker_id}"><pose>{c}{flip if flip else " 0 0 0"}</pose>'
                       f'<geometry><box><size>{MARKER[0]} {y1 - y0:.4f} {MARKER[0]}</size></box></geometry>'
                       f'<material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><pbr><metal>'
                       f'<albedo_map>../media/markers/aruco_{marker_id}.png</albedo_map>'
                       f'<roughness>0.8</roughness><metalness>0</metalness></metal></pbr></material></visual>')
        ry = face + out * STAND
        stations.append(f"  {rack}-{b + 1}{side}:{' ' * (6 - len(f'{b + 1}{side}'))}"
                        f"{{x: {x:.2f}, y: {ry:.2f}, yaw: {90 * out}, marker: {marker_id}}}    # from {aisle}")
        marker_id += 1
STATIONS_OUT = OUT.parent.parent.parent / "amr_mission/config/shelves.yaml"
STATIONS_OUT.write_text("\n".join(stations) + "\n")

zones = ["# Made by design/build_warehouse.py: change that file, not this one.",
         "# Traffic zones in map coordinates (metres). design/build_masks.py draws them as masks.",
         "keepout:      # the robot may never enter"]
area = lambda a: "x: [{:.2f}, {:.2f}], y: [{:.2f}, {:.2f}]".format(*a[:4])  # noqa: E731
zones += [f"  {k}: {{{area(a)}}}" for k, a in KEEPOUT.items()]
zones += ["slow:         # percent of top speed"] + [f"  {k}: {{{area(a)}, percent: {a[4]}}}" for k, a in SLOW.items()]
(OUT.parent.parent.parent / "amr_navigation/config/zone_areas.yaml").write_text("\n".join(zones) + "\n")

labels = ('<model name="labels"><static>true</static><link name="link"><visual name="text"><geometry><mesh>'
          '<uri>../meshes/labels.glb</uri></mesh></geometry></visual></link></model>')

OUT.write_text(f"""<?xml version="1.0"?>
<!-- Made by design/build_warehouse.py: change that file, not this one. -->
<sdf version="1.10">
<world name="warehouse">
<physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><grid>false</grid><shadows>true</shadows><ambient>0.55 0.56 0.58 1</ambient><background>0.16 0.17 0.19 1</background></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>5 0 10 0 0 0</pose><direction>-0.35 0.45 -1</direction>
<diffuse>0.85 0.85 0.82 1</diffuse><specular>0.2 0.2 0.2 1</specular></light>
<light type="directional" name="fill"><cast_shadows>false</cast_shadows><pose>5 0 10 0 0 0</pose><direction>0.6 -0.5 -0.6</direction>
<diffuse>0.25 0.26 0.30 1</diffuse><specular>0 0 0 1</specular></light>
""" + "\n".join(x.xml() for x in models) + "\n" + labels + "\n</world>\n</sdf>\n")
print(OUT, sum(x.n for x in models), "boxes")
