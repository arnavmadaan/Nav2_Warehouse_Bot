# Report 1: AMR-0 robot, warehouse simulation, sensor fusion and mapping

**Project:** Nav2 Warehouse Bot
**Covers:** everything built up to 20 December 2026
**Status:** the robot drives in a simulated warehouse, tracks its own movement, and builds an accurate map. It does not yet plan its own routes: that is the next stage.

This report does two jobs at once. Each part says **what was built and how**, and explains **the idea behind it**, so you can explain and defend every decision.

---

## Contents

1. [The project in one page](#1-the-project-in-one-page)
2. [Software and tools](#2-software-and-tools)
3. [Repository structure](#3-repository-structure)
4. [Project map (diagrams)](#4-project-map-diagrams)
5. [ROS 2 basics this project rests on](#5-ros-2-basics-this-project-rests-on)
6. [Part A: designing AMR-0](#6-part-a-designing-amr-0)
7. [Part B: describing the robot to software (URDF)](#7-part-b-describing-the-robot-to-software-urdf)
8. [Part C: coordinate frames (TF)](#8-part-c-coordinate-frames-tf)
9. [Part D: simulation in Gazebo](#9-part-d-simulation-in-gazebo)
10. [Part E: motors and wheel control (ros2_control)](#10-part-e-motors-and-wheel-control-ros2_control)
11. [Part F: sensors (laser and IMU)](#11-part-f-sensors-laser-and-imu)
12. [Part G: the warehouse world](#12-part-g-the-warehouse-world)
13. [Part H: knowing how far it moved (odometry and the EKF)](#13-part-h-knowing-how-far-it-moved-odometry-and-the-ekf)
14. [Part I: building a map (SLAM)](#14-part-i-building-a-map-slam)
15. [Launch files: how everything starts](#15-launch-files-how-everything-starts)
16. [Problems found and how they were fixed](#16-problems-found-and-how-they-were-fixed)
17. [Tests and results](#17-tests-and-results)
18. [How to build and run it](#18-how-to-build-and-run-it)
19. [Questions you should be able to answer](#19-questions-you-should-be-able-to-answer)
20. [What is left to do](#20-what-is-left-to-do)

---

## 1. The project in one page

**Goal of the whole project:** a warehouse robot that drives itself between shelves, avoids obstacles, remembers blocked aisles, and is measured on many missions. Everything runs in simulation, using the same software a real robot would use.

**What exists now:**

| Piece | What it is |
|---|---|
| **AMR-0** | A forklift-style robot designed for this project: 3D model, weight, motors, wheels, forks |
| **Sensors** | A laser scanner (236° view, 12 m range) and an IMU (motion sensor) |
| **Warehouse** | A 15 × 10 m building with four shelf rows, three aisles, loading bays, chargers and landmarks |
| **Sensor fusion** | An Extended Kalman Filter that blends wheel readings and the IMU into one estimate of movement |
| **Mapping** | SLAM Toolbox draws a map from the laser while the robot drives. Walls land within about 3 cm of their true place |
| **Saved map** | `warehouse.pgm` and `warehouse.yaml`, ready for the robot to navigate with |

**Pipeline in one sentence:** Gazebo simulates the robot and its sensors → the readings reach ROS 2 → the wheels and IMU give a smooth estimate of movement → the laser corrects drift and draws the map → RViz shows what the robot knows.

![The warehouse](../media/1_overview.png)

---

## 2. Software and tools

| Tool | Version | Role here |
|---|---|---|
| **ROS 2 Jazzy** | Jazzy Jalisco (Ubuntu 24.04) | The framework: programs talk to each other through it |
| **Gazebo Harmonic** | 8 | Physics simulator: gravity, friction, collisions, sensors |
| **ros_gz** (`ros_gz_sim`, `ros_gz_bridge`) | Jazzy | Starts Gazebo from ROS and passes messages between them |
| **ros2_control**, `gz_ros2_control` | Jazzy | Standard motor control layer, with a simulated hardware plugin |
| **diff_drive_controller** | Jazzy | Turns "drive at this speed" into wheel speeds, and reports odometry |
| **robot_localization** | 3.8.4 | The EKF (sensor fusion) |
| **slam_toolbox** | 2.8.5 | Mapping (SLAM) |
| **nav2_map_server** | 1.3.14 | Saves the map to files |
| **Nav2** | 1.3.14 | Installed, used from the next stage onward |
| **RViz 2** | Jazzy | Shows what the robot "knows": its model, frames, laser, map |
| **xacro** | Jazzy | Macro language that generates the robot description |
| **Blender** | 5.3 | 3D design of the robot and floor lettering, driven by Python scripts |
| **Python 3** | 3.12 | Launch files, world generator, design scripts |
| **colcon** | | Builds the ROS 2 packages |

---

## 3. Repository structure

The project folder is a **colcon workspace**: ROS 2 packages live in `src/`, and `colcon build` creates `build/`, `install/` and `log/` next to it (those are not committed).

```
Nav2_Warehouse_Bot/
│
├── design/                         Source of every 3D asset and the world
│   ├── build_robot.py              Blender script: builds AMR-0, renders pictures, exports meshes
│   ├── build_warehouse.py          Python script: writes the whole warehouse as warehouse.sdf
│   ├── build_labels.py             Blender script: floor lettering (A1, IN, OUT, CHARGE) as one mesh
│   ├── amr0.blend                  The Blender file the robot script produces
│   └── renders/                    front, side, rear, carrying (product pictures)
│
├── src/                            ROS 2 packages
│   │
│   ├── amr_description/            WHAT the robot is: shape, sizes, weight, joints
│   │   ├── urdf/amr.urdf.xacro     The robot description
│   │   ├── meshes/                 body, forks, left_wheel, right_wheel (.glb, from build_robot.py)
│   │   ├── launch/display.launch.py  Show the model in RViz with sliders, no simulator
│   │   ├── rviz/display.rviz
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   ├── amr_gazebo/                 The robot ALIVE in a simulated world
│   │   ├── urdf/amr_sim.urdf.xacro Adds motors, laser, IMU, friction to the description
│   │   ├── config/
│   │   │   ├── controllers.yaml    Wheel controller settings
│   │   │   └── ekf.yaml            Sensor fusion settings
│   │   ├── worlds/
│   │   │   ├── warehouse.sdf       The warehouse (generated, do not edit by hand)
│   │   │   └── empty.sdf           Flat floor, for testing the robot alone
│   │   ├── meshes/labels.glb       Floor lettering (from build_labels.py)
│   │   ├── launch/sim.launch.py    Starts simulator, robot, controllers, EKF, RViz
│   │   ├── scripts/drive_keyboard  Drive with the keyboard
│   │   ├── rviz/sim.rviz
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   └── amr_navigation/             What the robot KNOWS about the world
│       ├── config/slam.yaml        Mapping settings
│       ├── launch/mapping.launch.py  Simulation + SLAM + map view
│       ├── maps/
│       │   ├── warehouse.pgm       The saved map (image)
│       │   └── warehouse.yaml      Scale and position of that image
│       ├── rviz/mapping.rviz
│       ├── CMakeLists.txt
│       └── package.xml
│
├── media/                          Pictures and clips for documentation and video
├── docs/report-1.md                This report
└── .gitignore                      build/, install/, log/, Plan/, Chat Exports/, *.blend1
```

**Why three packages?** Each has one job, and each depends only on the one above it:

- `amr_description` knows nothing about simulation. A real AMR-0 would reuse it unchanged.
- `amr_gazebo` adds everything that only exists in simulation (simulated motors, simulated sensors, the world).
- `amr_navigation` only needs laser readings and frames, so it would work with the real robot too.

This split is a common ROS convention (`*_description`, `*_gazebo`, `*_navigation`) and reviewers look for it.

**What is "generated" and what is "source":**

| You edit | It produces |
|---|---|
| `design/build_robot.py` | `design/amr0.blend`, `design/renders/*.png`, `src/amr_description/meshes/*.glb` |
| `design/build_labels.py` | `src/amr_gazebo/meshes/labels.glb` |
| `design/build_warehouse.py` | `src/amr_gazebo/worlds/warehouse.sdf` |
| Driving the robot with `mapping.launch.py` | `src/amr_navigation/maps/warehouse.*` |

---

## 4. Project map (diagrams)

GitHub draws these diagrams automatically. In VS Code, use a Mermaid preview extension.

### 4.1 How the files feed each other

```mermaid
flowchart LR
  subgraph DESIGN["design/ (source scripts)"]
    BR["build_robot.py<br/>(Blender)"]
    BL["build_labels.py<br/>(Blender)"]
    BW["build_warehouse.py<br/>(Python)"]
  end

  subgraph DESC["amr_description"]
    MESH["meshes/*.glb"]
    URDF["amr.urdf.xacro<br/>shape, mass, joints"]
  end

  subgraph GZ["amr_gazebo"]
    SIMURDF["amr_sim.urdf.xacro<br/>+ motors, laser, IMU"]
    WORLD["warehouse.sdf"]
    LBL["labels.glb"]
    CTRL["controllers.yaml"]
    EKFY["ekf.yaml"]
    SIML["sim.launch.py"]
  end

  subgraph NAV["amr_navigation"]
    SLAMY["slam.yaml"]
    MAPL["mapping.launch.py"]
    MAP["maps/warehouse.pgm + .yaml"]
  end

  BR -->|exports| MESH
  BR -->|renders| PICS["design/renders/*.png"]
  BL -->|exports| LBL
  BW -->|writes| WORLD
  MESH --> URDF
  URDF -->|included by| SIMURDF
  LBL --> WORLD
  SIMURDF --> SIML
  WORLD --> SIML
  CTRL --> SIML
  EKFY --> SIML
  SIML -->|included by| MAPL
  SLAMY --> MAPL
  MAPL -->|drive + save| MAP
  MAP -.->|next stage| NEXT["Localization + Nav2"]
```

### 4.2 What runs, and the messages between programs

Boxes are programs (ROS calls them **nodes**). Arrows are **topics**, named data streams.

```mermaid
flowchart TB
  subgraph GAZEBO["Gazebo server (one process)"]
    PHYS["Physics<br/>4 ms steps"]
    LIDAR["gpu_lidar sensor"]
    IMUS["IMU sensor"]
    subgraph CM["controller_manager (gz_ros2_control plugin)"]
      JSB["joint_state_broadcaster"]
      DDC["diff_drive_controller"]
    end
  end

  GUI["Gazebo window<br/>(separate process, optional)"]
  BRIDGE["ros_gz_bridge"]
  RSP["robot_state_publisher"]
  SPAWN["create (spawn)"]
  EKF["ekf_filter_node<br/>(robot_localization)"]
  SLAM["slam_toolbox"]
  KEY["drive_keyboard<br/>(teleop_twist_keyboard)"]
  RVIZ["RViz"]

  GAZEBO -.->|scene| GUI
  LIDAR -->|gz /scan| BRIDGE
  IMUS -->|gz /imu| BRIDGE
  PHYS -->|gz /clock| BRIDGE
  BRIDGE -->|/scan LaserScan| SLAM
  BRIDGE -->|/imu Imu| EKF
  BRIDGE -->|/clock| ALL["every node<br/>(use_sim_time)"]

  KEY -->|/cmd_vel TwistStamped| DDC
  DDC -->|/odom Odometry| EKF
  JSB -->|/joint_states| RSP
  RSP -->|/robot_description| SPAWN
  SPAWN -->|robot model| GAZEBO

  RSP -->|/tf, /tf_static<br/>body parts| TF(("TF tree"))
  EKF -->|/tf odom→base_footprint| TF
  EKF -->|/odometry/filtered| RVIZ
  SLAM -->|/tf map→odom| TF
  SLAM -->|/map OccupancyGrid| RVIZ
  TF --> SLAM
  TF --> RVIZ
  BRIDGE -->|/scan| RVIZ
```

### 4.3 The frame tree (who publishes each link)

```mermaid
flowchart TB
  MAP["map"] -->|slam_toolbox<br/>corrects drift| ODOM["odom"]
  ODOM -->|EKF<br/>smooth, drifts slowly| BF["base_footprint<br/>(floor, under the axle)"]
  BF -->|fixed, +0.08 m up| BL["base_link<br/>(axle centre)"]
  BL -->|moving: wheel turns| LW["left_wheel_link"]
  BL -->|moving: wheel turns| RW["right_wheel_link"]
  BL -->|fixed| CA["caster_link"]
  BL -->|fixed, could lift later| FK["fork_link"]
  BL -->|fixed| LI["lidar_link"]
  BL -->|fixed| IM["imu_link"]
```

### 4.4 Start-up order

```mermaid
sequenceDiagram
  participant L as sim.launch.py
  participant G as Gazebo server
  participant R as robot_state_publisher
  participant S as spawn
  participant J as joint_state_broadcaster
  participant D as diff_drive_controller
  participant V as RViz
  L->>G: start (headless, warehouse.sdf)
  L->>R: start with the robot description
  L->>S: start
  S->>G: insert AMR-0 at z = 0.02 m
  Note over G: gz_ros2_control loads,<br/>controller_manager starts inside Gazebo
  S-->>L: exits when done
  L->>J: spawn (only now)
  J-->>L: exits when active
  L->>D: spawn with controllers.yaml
  D-->>L: exits when active
  L->>V: open RViz
  Note over L: bridge and EKF start immediately<br/>and wait for data
```

---

## 5. ROS 2 basics this project rests on

If you know these ideas well, everything else makes sense.

**Node.** One program with one job (the EKF, the laser bridge, the map maker). Nodes don't call each other directly. They exchange messages.

**Topic.** A named stream of messages, like `/scan` or `/cmd_vel`. Any node can **publish** (send) to it, and any node can **subscribe** (listen). Publishers don't know who is listening. That is why you can swap the keyboard for Nav2 later without changing the robot: both just publish to `/cmd_vel`.

**Message type.** Every topic has a fixed format. Ones used here:

| Topic | Type | Contains |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Forward speed (m/s) and turning speed (rad/s), with a timestamp |
| `/odom` | `nav_msgs/Odometry` | Position, heading and speed estimated from the wheels, with uncertainty |
| `/odometry/filtered` | `nav_msgs/Odometry` | The EKF's blended estimate |
| `/imu` | `sensor_msgs/Imu` | Turning rates and accelerations |
| `/scan` | `sensor_msgs/LaserScan` | 473 distances, one every 0.5° |
| `/joint_states` | `sensor_msgs/JointState` | Angle and speed of each wheel |
| `/map` | `nav_msgs/OccupancyGrid` | The map: a grid of free / occupied / unknown squares |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Where each frame is relative to its parent |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time |

**Parameters.** Settings a node reads at start-up, usually from a YAML file (`controllers.yaml`, `ekf.yaml`, `slam.yaml`).

**Package.** A folder with a `package.xml` (name and dependencies) and a `CMakeLists.txt` (what to install). Ours contain no compiled code, so the `CMakeLists.txt` files only copy folders into `install/`. Example:
`install(DIRECTORY urdf launch config meshes rviz worlds DESTINATION share/${PROJECT_NAME})`.
Launch files then find files with `get_package_share_directory('amr_gazebo')`, which points into `install/`.

**colcon and ament.** `colcon build` builds every package in `src/`. `ament_cmake` is the build system each package uses. After building, `source install/setup.bash` tells your terminal where the packages are.

**Launch file.** A Python file that starts many nodes with the right settings and in the right order. See section 15.

**Simulation time (`use_sim_time`).** Gazebo can run slower or faster than real time. Every node must use Gazebo's clock (from `/clock`), not the computer's clock. Otherwise timestamps don't match and nodes reject or misuse data. One of the bugs in section 16 was exactly this.

---

## 6. Part A: designing AMR-0

![AMR-0, front](../design/renders/front.png)

| | |
|---|---|
| ![side](../design/renders/side.png) | ![rear](../design/renders/rear.png) |
| ![carrying](../design/renders/carrying.png) | ![in the warehouse](../media/3_robot.png) |

### 6.1 The brief

**White, clean and sleek, black bumper and trim, black wheels with white hubs, forks instead of a box on top, the name "AMR-0" in JetBrains Mono, and a Tesla-like look.**

Tesla's design language was read as: few separate parts, one continuous body surface, smooth curves that change gradually, a single black glass panel, thin light strips instead of round lamps, and no visible screws or seams.

### 6.2 Why the robot is a script, not hand-modelled

The whole robot is built by **`design/build_robot.py`** (433 lines). It is Python that drives Blender's API (`bpy` for the scene, `bmesh` for building meshes vertex by vertex). Nothing was modelled with the mouse.

- **Sizes stay exact.** The URDF says the wheel radius is 0.08 m. The script says `WHEEL_R = 0.08`. The model can't drift away from the physics.
- **Repeatable.** Run the script again and you get the same robot. A change to one number (for example `ROOF_Z`) reshapes the whole body.
- **Reviewable.** A 433-line script fits in a GitHub diff. A `.blend` file is a binary blob nobody can review.

```bash
blender -b --factory-startup -P design/build_robot.py -- front side   # render chosen views
blender -b --factory-startup -P design/build_robot.py -- --fast        # quicker, lower quality
blender -b --factory-startup -P design/build_robot.py -- --export      # write meshes for ROS, no pictures
```

`-b` runs Blender without a window, and `--factory-startup` ignores your personal Blender settings, so it behaves the same on any machine. Everything after `--` goes to the script.

### 6.3 Coordinate system and main sizes

The script uses exactly the URDF's frame: **x forward, y left, z up, metres**, origin on the floor midway between the drive wheels. All the sizes are constants at the top:

| Constant | Value | Meaning |
|---|---|---|
| `X_FRONT`, `X_REAR` | 0.35, −0.15 | Nose and tail of the body. The axle is 0.15 m from the tail, so the body extends far forward to carry the laser and battery |
| `HALF_W` | 0.225 | Half the body width: 0.45 m wide |
| `WHEEL_R`, `WHEEL_W`, `WHEEL_Y` | 0.08, 0.04, 0.20 | Wheel radius, width, distance from centre (0.40 m apart) |
| `BUMPER_LO`, `BUMPER_HI` | 0.042, 0.086 | Black bumper band height |
| `SHELL_LO` | 0.090 | Where the white shell starts above the floor |
| `HOOD_Z`, `ROOF_Z` | 0.182, 0.345 | Height of the low front hood and the raised rear roof |
| `LIDAR_X` | 0.245 | Laser position |
| `MAST_X`, `MAST_Y`, `MAST_TOP` | −0.178, 0.085, 0.56 | Mast rails: position, half spacing, height |
| `FORK_Y`, `FORK_LEN` | 0.085, 0.29 | Fork tine spacing and length |

Overall, including forks: about **0.85 m long, 0.45 m wide, 0.6 m tall**.

### 6.4 Materials

One function, `material()`, creates every surface using Blender's **Principled BSDF**, a physically based shader. Each material is set by base colour, **roughness** (0 = mirror, 1 = chalk), **metallic**, **coat** (a clear lacquer layer on top, like car paint) and optional **emission** (glow).

| Material | Look | Used on |
|---|---|---|
| `pearl_white` | Light grey-white, roughness 0.28, full clear coat | Body shell, wheel hubs, fork carriage |
| `black_glass` | Near black, roughness 0.06, clear coat | Roof and hood panel, camera window, laser dome, hub caps |
| `satin_black` | Black, roughness 0.38 | Bumper, inner core, mast, lettering |
| `rubber` | Black, roughness 0.75 | Tyres |
| `dark_steel` | Metallic, roughness 0.33 | Forks, caster, camera lenses |
| `led_white`, `led_red` | Glowing (strength 5 and 3) | Front light line, rear lights |
| `stop_red` | Red with clear coat | Emergency stop button |

Pure white is never used: real white paint reflects about 80–85%, and pure white looks flat and over-exposed in renders.

### 6.5 Building blocks (mesh helper functions)

Every shape comes from six helpers. Knowing these means you know how the entire robot is made.

| Helper | What it does | Example parts |
|---|---|---|
| `box(name, centre, size, mat, r)` | A cube scaled to size, with every edge **bevelled** (rounded) by radius `r` | Mast rails, camera body, carriage |
| `lathe(name, profile, mat, centre, axis)` | Spins a 2D outline of (radius, height) points 360° around an axis, in 96 steps. Like a potter's wheel | Tyres, hubs, laser, stop button, the curved backdrop |
| `prism(points, lo, hi, axis)` | Pushes a flat closed outline along an axis to make a solid | Only used as a **cutter** |
| `rounded(corners, r)` | Rounds the corners of an outline using quadratic Bézier curves | Glass panel and camera window outlines |
| `boolean(ob, cutter, op)` | Blender's **Boolean modifier** with the exact solver: `DIFFERENCE` cuts the cutter's shape out, `INTERSECT` keeps only the overlap. The cutter is then deleted | Wheel arches, hub slots, panels |
| `make(name, bm, mat, smooth)` | Turns a `bmesh` into an object, fixes face directions, and applies **smooth shading with an angle limit** (edges sharper than 35° stay crisp, gentler ones look smooth) | Every part |

### 6.6 The body: a lofted surface

The body is the hardest part, and the most "designed". It is one continuous surface made by **lofting**: building many cross-sections along the length of the robot and joining neighbouring ones with faces.

The function `loft()` does this with **111 cross-sections** from nose to tail. They are spaced with a cosine curve, so they bunch up at the nose and tail where the shape changes fastest.

Each cross-section is a rounded rectangle (seen from the front), whose size comes from four shape functions:

1. **`roofline(x)` (side profile):** how tall the body is at each point along its length. It rises from the hood (0.182 m) to the roof (0.345 m) using a **smootherstep** curve, `ease(t) = 6t⁵ − 15t⁴ + 10t³`. Smootherstep starts and ends with zero slope *and* zero curvature, so the hood flows into the windscreen with no visible crease. This is what gives the "Tesla" continuous line. The nose then dips slightly (`0.030 · nose^2.2`).
2. **`plan_width(x)` (top view):** how wide it is. Full width along the middle, rounding off at the nose and tail with a **superellipse** curve (exponents 2.9 and 3.2). A superellipse is between a rectangle and an ellipse: squarer than a circle, softer than a box.
3. **`roll(x)`:** rolls the top edge down at the very nose and tail with a circular profile, so the roof doesn't end in a sharp lip.
4. **`lean_in(z)`:** the sides **lean inward by up to 20%** as they rise (tumblehome, as on cars), so the robot looks planted and narrower at the top.

Each section's corners are rounded: 30 mm radius at the top edge, 6 mm at the bottom. Then the mesh is cleaned (`remove_doubles`, `dissolve_degenerate`) to delete the tiny faces that appear at the tips.

The same `loft()` function makes three layers:

| Layer | Material | How |
|---|---|---|
| `shell` | Pearl white | The main body, from 0.09 m up to the roofline |
| `bumper` | Satin black | A band from 0.042 to 0.086 m, grown 2 mm larger so it wraps around the shell's base |
| `core` | Satin black | A smaller, inset body (half width 0.172 m) that fills the gap above the wheels and below the shell, so you never see through the robot |

**Wheel arches:** `arch_cutters()` makes a cylinder slightly bigger than the wheel (radius 0.0905 m) and Boolean-subtracts it from both shell and bumper.

### 6.7 Panels that sit on the body

The glass roof, light line and camera window must follow the body's curves exactly. Drawing them separately would never line up. So `skin_panel()` uses a trick:

1. Make **a second copy of the body**, grown outward by 1–2 mm (`grow` in `loft()`).
2. Make a `prism` shaped like the panel's outline.
3. **Intersect** the two. What remains is a thin skin, exactly the panel's shape, floating 1–2 mm above the body.

This made:
- **Black glass panel**: one piece from the hood over the roof, wider at the front (0.30 m) than the back (0.256 m), with rounded corners.
- **Front light line**: a 4 mm strip across the nose at 0.133 m height, glowing white.
- **Camera window**: a small rounded black window under the light line.
- **Rear lights**: two short red strips at the tail.

### 6.8 Wheels

Each wheel is built by `wheel(s)` (s = 1 left, −1 right) from lathed profiles:

- **Tyre:** black rubber, 0.060 to 0.080 m radius, with rounded shoulders.
- **Inner rim:** satin black, so the inside of the wheel looks deep.
- **Hub:** pearl white, slightly dished, with **five slim curved slots**. Each slot is a curved path swept outward and twisted (`a0 + s·(r − 0.022)·9`), widest in the middle. The slots are mirrored on the two sides of the robot so the wheels look like a matching pair. Each slot is cut from the hub with a Boolean.
- **Hub cap:** a small black glass disc in the centre.

The caster is a plain steel sphere (radius 0.025 m) at x = 0.28 m.

### 6.9 Laser, mast, camera, forks

- **Laser:** a black glass cylinder (radius 33.5 mm, 31 mm tall) on a satin base, set into the hood at x = 0.245 m. Its height is read from `roofline()` so it sits exactly on the surface.
- **Mast:** two satin rails at the rear, 0.56 m tall, with feet, a tie bar and a top bar.
- **Camera housing:** on top of the mast, **tilted 35° to look back and down** over the forks, with a glass face and three steel lens rings. It is only a housing for now; the real camera sensor comes in Stage 8.
- **Fork carriage:** a white plate with a black glass band. Two **tapered tines** are drawn as a side outline (thick at the root, 3 mm thin at the tip) pushed sideways into a solid, with bevelled tips (6 segments) so they look forged. The carriage is a separate group so it can slide up and down later.
- **Emergency stop:** a red mushroom button set into the back edge of the roof.

### 6.10 The name on the sides

"AMR-0" in **JetBrains Mono** is placed on both sides, following the curved shell:

1. Find the font file with `fc-match`, create a text object, and convert it to a mesh.
2. Split it into triangles and subdivide long edges, so there are enough points to bend.
3. Build a **BVH tree** of the shell (a fast lookup structure for ray tests).
4. For every vertex of the letters, **cast a ray** from outside the robot toward it, find where it hits the shell, and place the vertex 0.7 mm above that point.

The letters wrap onto the curved, leaning side exactly like a decal.

### 6.11 Exporting for ROS

With `--export`, the script writes four meshes to `src/amr_description/meshes/`:

| File | Contains | Centred on |
|---|---|---|
| `body.glb` | Shell, bumper, core, glass, lights, laser, mast, camera, stop button, name | `base_link` (axle centre, 0.08 m up) |
| `forks.glb` | Carriage and tines | The fork joint |
| `left_wheel.glb`, `right_wheel.glb` | Tyre, rim, hub, cap | Each wheel's axle |

**Why separate files?** ROS moves each link by its own joint. If the wheel were part of the body mesh, it couldn't spin. Each mesh is shifted so its origin is **exactly on its joint**: rotating the wheel link then spins the wheel about its axle.

**Format:** `.glb` (binary glTF), a modern format that keeps materials and colours. Blender normally converts to glTF's **y-up** convention; `export_yup=False` keeps ROS's **z-up**. Getting this wrong makes the robot appear lying on its back.

The script prints each part's face count and bounding box, which was used to check that each part landed where the URDF expects it.

### 6.12 Product renders

Without `--export`, the script builds a photo studio and renders:

- **Backdrop:** a floor that curves up into a wall (an infinity cove), made by lathing a curved profile.
- **Lighting:** five rectangular area lights: a large soft key light above, plus four side lights at different strengths to shape reflections along the body.
- **Renderer:** Cycles (path tracing), 56 samples (24 with `--fast`), adaptive sampling and denoising, 1600 × 1000, with the "AgX Medium High Contrast" colour look.
- **Views:** front, side, rear, and "carrying", which raises the forks 0.11 m and adds a pallet with a taped carton.

A full set takes about 8 minutes on this laptop.

### 6.13 From design to physics: visual vs collision shapes

The detailed meshes have many thousands of triangles. Testing collisions against that every 4 ms would be slow and unstable. So every robot link has two shapes:

- **Visual:** the `.glb` mesh. Only drawn, never touched.
- **Collision:** a few plain boxes, cylinders and spheres that approximate it. The physics engine uses only these.

AMR-0's collision model:

| Part | Collision shape |
|---|---|
| Lower body and bumper | Box 0.50 × 0.45 × 0.14 m |
| Raised back | Box 0.24 × 0.40 × 0.165 m |
| Mast and camera | Box 0.04 × 0.19 × 0.54 m |
| Fork carriage | Box 0.014 × 0.235 × 0.085 m |
| Each tine | Box 0.29 × 0.048 × 0.014 m |
| Each wheel | Cylinder, radius 0.08 m, **only 4 mm thick** (section 16, problem 1) |
| Caster | Sphere, radius 0.025 m |

### 6.14 Weight and balance

The forks are at the back, behind the drive wheels. A load there tries to tip the robot backward around the axle. The design counters this by placing the **22 kg body mass low and forward** (centre 0.12 m in front of the axle, 0.11 m up), like a heavy battery. The front caster takes the extra weight.

A simple moment balance about the axle (load × distance behind = body × distance in front) gave a limit of roughly **5 kg** on the forks. Simulation agreed: 4 kg stayed level under hard driving, and 6 kg tipped. The recommended working load is **2 kg**, leaving a margin for braking and turning.

---

## 7. Part B: describing the robot to software (URDF)

File: `src/amr_description/urdf/amr.urdf.xacro`

### Concept: URDF

**URDF (Unified Robot Description Format)** is XML that describes a robot as a tree of:

- **Links:** rigid parts. Each can have a `visual`, a `collision` and an `inertial` (mass and how that mass is spread).
- **Joints:** connections between two links. Types used here:
  - `fixed`: never moves (laser mount, caster, forks for now)
  - `continuous`: spins forever (wheels)
  - `prismatic`: slides in a line (what the forks will become to lift)

**Xacro** is a macro language on top of URDF: variables (`xacro:property`), maths (`${wheel_separation/2}`) and reusable blocks (`xacro:macro`). Running `xacro amr.urdf.xacro` outputs plain URDF.

### How AMR-0 is described

**Properties** set every size once, at the top:
`wheel_radius 0.08`, `wheel_separation 0.40`, `body_mass 22.0`, `lidar_x 0.245`, `lidar_z 0.195` and so on.

**Two macros avoid repeated code:**

- `solid_box`: adds a collision box, with heights measured from the floor (it subtracts the axle height automatically).
- `box_weight`: adds mass and computes the **inertia** of a solid box:

  I<sub>xx</sub> = m/12 · (w² + h²), I<sub>yy</sub> = m/12 · (l² + h²), I<sub>zz</sub> = m/12 · (l² + w²)

  Inertia is how hard it is to start something rotating about each axis. Wrong inertia makes simulated robots wobble, spin or explode.

**Wheels** are one macro used twice (`side = 1` left, `-1` right). The joint is rolled −90° so the cylinder lies on its side, and it spins about its z axis. Wheel inertia uses the solid cylinder formula (I<sub>zz</sub> = ½ m r²).

**Mass budget:** body 22 kg + forks 2 kg + wheels 2 × 0.5 kg + caster 0.1 kg = **25.1 kg**. The body's centre of mass is placed **low and forward** (x = 0.12 m, z = 0.11 m), like a battery, to balance a load on the rear forks.

**Sensor links** (`lidar_link`, `imu_link`) are empty links. They only mark where readings are measured from. The sensors themselves are added in the simulation file.

### How to check it

```bash
ros2 launch amr_description display.launch.py
```

This starts `robot_state_publisher`, a slider window that pretends to be the motors (`joint_state_publisher_gui`), and RViz. No physics: only geometry and frames.

---

## 8. Part C: coordinate frames (TF)

### Concept

A robot has many reference points: the floor under it, the laser, each wheel, the map. A laser reading "obstacle 2 m ahead **of the laser**" is useless until it is converted to "obstacle at (x, y) **on the map**". **TF2** keeps a live tree of where every frame is relative to its parent, so any node can ask "where is frame A in frame B, at time t?".

**Conventions (REP 103 / REP 105):**
- x forward, y left, z up. Metres, radians.
- `base_footprint`: the robot's position on the floor.
- `base_link`: the robot's body (here, at the axle centre, 0.08 m up).
- `odom`: a world frame that moves **smoothly**, but drifts over time.
- `map`: a world frame that is **correct over the long term**, but may jump when corrected.

### Who publishes what (see diagram 4.3)

| Link | Published by | Why there |
|---|---|---|
| `map → odom` | slam_toolbox | It compares the laser with the map, so it knows how much `odom` has drifted |
| `odom → base_footprint` | EKF | Smooth movement from wheels + IMU |
| `base_footprint → base_link` and other fixed parts | robot_state_publisher (`/tf_static`) | Read from the URDF |
| `base_link → *_wheel_link` | robot_state_publisher (`/tf`) | From wheel angles in `/joint_states` |

**Rule:** each link must have exactly one publisher. Two publishers make the robot flicker between positions in RViz. That is why the wheel controller's own `odom → base_footprint` is switched off (`enable_odom_tf: false`) now the EKF publishes it.

**Why two world frames?** If the map correction were applied directly to the robot's position, the robot would jump. A controller following a path would jerk. With the split, short-term motion stays smooth (`odom`), and the correction sits in a separate link (`map → odom`).

---

## 9. Part D: simulation in Gazebo

### Concept

**Gazebo Harmonic** simulates rigid bodies: gravity, contact, friction, joints, and sensors (cameras, lasers, IMUs) rendered by a 3D engine (Ogre 2). It reads worlds in **SDF (Simulation Description Format)**, which is like URDF but can describe whole worlds, lights and plugins. When a URDF robot is inserted, Gazebo converts it to SDF.

**Plugins** add behaviour. In the warehouse world:

| Plugin | Job |
|---|---|
| `Physics` | Moves everything, steps of **4 ms** (250 per second) |
| `UserCommands` | Lets other programs insert and move models (needed to spawn the robot) |
| `SceneBroadcaster` | Sends the scene to the window |
| `Imu` | Runs IMU sensors |
| `Sensors` (ogre2) | Renders the laser (and later the camera) |

### The simulation version of the robot

File: `src/amr_gazebo/urdf/amr_sim.urdf.xacro`. It **includes** the plain description and adds only simulation parts:

1. A `<ros2_control>` block: two wheel motors (section 10).
2. The `gz_ros2_control` plugin, pointed at `controllers.yaml`.
3. A slippery caster (friction `mu = 0.01`), or it would drag like a brake.
4. The laser and IMU sensors (section 11).

### Design choice: headless server + separate window

`sim.launch.py` starts the Gazebo **server** with `-s -r --headless-rendering`, and the **window** separately with `gz sim -g`:

- The simulation and sensors run without a screen. Tests can run in the background or on a server.
- Closing the window does not stop the simulation.
- On a laptop, the window can be turned off (`gui:=false`) to save CPU.

`-r` starts the simulation running instead of paused.

### Spawning

`ros_gz_sim create` reads the robot description from the `/robot_description` topic and inserts it as model `amr`, 0.02 m above the floor so it drops cleanly instead of starting inside the floor.

---

## 10. Part E: motors and wheel control (ros2_control)

### Concept: ros2_control

`ros2_control` separates **hardware** from **control logic**:

- A **hardware interface** exposes **command interfaces** (what you can set, e.g. wheel velocity) and **state interfaces** (what you can read, e.g. wheel position and velocity).
- **Controllers** read the states and write the commands, in a fixed-rate loop run by the **controller manager**.

In simulation the hardware is `gz_ros2_control/GazeboSimSystem`. On a real robot you would replace **only that one line** with the motor driver's plugin. The controllers and their settings stay the same. That is the main selling point of ros2_control.

Here the controller manager runs **inside the Gazebo process** at 125 Hz (every second physics step).

### Concept: differential drive

AMR-0 steers like a tank: two driven wheels on one axle, no steering wheel. Different wheel speeds make it turn.

With wheel radius *r* = 0.08 m, wheel separation *L* = 0.40 m, and wheel speeds ω<sub>L</sub>, ω<sub>R</sub> (rad/s):

- Forward speed: **v = r (ω<sub>R</sub> + ω<sub>L</sub>) / 2**
- Turning speed: **ω = r (ω<sub>R</sub> − ω<sub>L</sub>) / L**

The controller inverts these. Given `/cmd_vel` (v, ω), it computes
ω<sub>L</sub> = (v − ωL/2) / r and ω<sub>R</sub> = (v + ωL/2) / r.

**Odometry** runs them forwards: it integrates v and ω over time into a position (x, y) and heading θ. It needs no outside reference, so errors add up: a 1% error in *r* is a 1% error in distance, forever.

A differential-drive robot **cannot move sideways**. This is a *non-holonomic constraint*, and the EKF uses it (section 13).

### Settings: `config/controllers.yaml`

| Setting | Value | Why |
|---|---|---|
| `update_rate` | 125 Hz | Fast enough for smooth control, light on the CPU |
| `wheel_separation`, `wheel_radius` | 0.40, 0.08 | **Must match the URDF**, or distances and turns come out wrong |
| `base_frame_id` | `base_footprint` | Robot position on the floor |
| `enable_odom_tf` | `false` | The EKF publishes this link instead |
| `twist_covariance_diagonal` | `[0.0004, 0.0001, 1, 1, 1, 0.01]` | How uncertain each wheel speed is (see section 13) |
| `position_feedback` | `false` | Use measured wheel speed. The default (speed worked out from position) read 3.5% too fast |
| `cmd_vel_timeout` | 0.5 s | Stops the robot if commands stop arriving |
| Speed limits | 1.0 m/s, 2.0 rad/s | |
| Acceleration limits | +1.0 / −2.0 m/s², +3 / −6 rad/s² | Braking faster than speeding up |

**Two controllers are loaded:**
- `joint_state_broadcaster` publishes `/joint_states` (wheel angles), so the wheels turn in RViz.
- `diff_drive_controller` takes `/cmd_vel` and publishes `/odom`.

**ROS 2 Jazzy detail:** in Jazzy, `diff_drive_controller` expects `TwistStamped` (speed + timestamp), not plain `Twist`. The keyboard script sets `stamped:=true`. Nav2 will need `enable_stamped_cmd_vel: true` in the next stage.

### Keyboard driving

`scripts/drive_keyboard` wraps `teleop_twist_keyboard` with `stamped:=true`, `use_sim_time:=true`, speed 0.4 m/s and turn 1.0 rad/s.

---

## 11. Part F: sensors (laser and IMU)

### The laser (2D LiDAR)

**Concept.** A 2D LiDAR spins a laser and measures the distance to the first thing it hits at each angle. You get one flat "slice" of the world. It is the main sensor for indoor mapping and localization.

**AMR-0's laser** (`gpu_lidar` in `amr_sim.urdf.xacro`):

| Setting | Value |
|---|---|
| Field of view | **236°**, centred forward |
| Readings | 473 per scan (one every 0.5°) |
| Rate | 10 scans per second |
| Range | 0.06 to 12 m |
| Noise | Gaussian, standard deviation 1 cm |
| Height | 0.195 m above the floor |
| Frame | `lidar_link` (set with `gz_frame_id` so the scan frame matches the URDF) |

**Why 236° and not 360°?** The laser sits at the front, below the roof line. Behind it, the robot's own body blocks the view. The angle was **measured** in simulation: the body starts appearing at 240°, so the scan was limited to 236° to avoid the robot "seeing itself" as an obstacle. Mounting it on top for 360° was considered. It was kept low because a low slice sees pallets, boxes and legs, which a high slice would miss. For multiple robots, the low slice also sees the other AMRs' bodies.

**`gpu_lidar`** uses the graphics card to render the scan. Important consequence: it sees **visual** shapes, not collision shapes. That mattered in the warehouse (section 16).

### The IMU

**Concept.** An **IMU (Inertial Measurement Unit)** measures rotation speed (gyroscope, rad/s) and acceleration (accelerometer, m/s²). It does not need the wheels, so it is not fooled when wheels slip. But integrating it over time drifts, so it is good at short-term turning and bad at long-term position.

**AMR-0's IMU:** 125 Hz, Gaussian noise of 0.002 rad/s (turning) and 0.02 m/s² (acceleration), in `imu_link`.

### Getting readings into ROS: `ros_gz_bridge`

Gazebo has its own message system (gz-transport), separate from ROS. The bridge translates selected topics:

```
/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan
/imu@sensor_msgs/msg/Imu[gz.msgs.IMU
```

Format: `topic@ROS_type[Gazebo_type`. The `[` means one way, Gazebo → ROS.

---

## 12. Part G: the warehouse world

![Warehouse layout](../media/2_layout.png)

File: `design/build_warehouse.py` → `src/amr_gazebo/worlds/warehouse.sdf`

```bash
python3 design/build_warehouse.py
```

### Why a script instead of drawing it

- Changing an aisle width is one number. The racks, painted lines and boxes all follow.
- The shelf boxes are random but **seeded** (`random.seed(7)`), so every run makes the same warehouse. Tests are repeatable.
- The script is short (215 lines) and reviewable on GitHub. The 1,000+ line SDF it writes is not meant to be read.

### Layout

The **origin (0, 0) is where the robot starts**, facing +x down aisle A2. Because of this, world coordinates and map coordinates are the same, which makes testing much easier.

```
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
```

| Feature | Detail |
|---|---|
| Building | 15 × 10 m (x −2.3 to 12.7, y −5.4 to 4.6), walls 1.2 m high |
| Racks | Four rows (A, B, C, D), six 1.3 m bays each, 1.65 m tall, two shelf levels |
| Aisles | A1 and A2 are 1.8 m wide. **A3 is 1.2 m**, a deliberate tight test |
| Shortcut | A gap in rack B (x 6.1 to 7.4) joins A1 and A2 |
| IN bays | Three blue bays on the west wall. Two hold **pallets** (1 kg, sized to the forks, free to move) |
| OUT bays | Three green bays on the east wall, by a roller door |
| Chargers | Two docks on the west wall |
| Landmarks | Pillars at (0.9, 1.4) and (11.4, 1.4), an office in the north-east, a workbench in the north-west |
| Floor | Painted aisle lines, a crossing, bay outlines, and lettering (A1, A2, A3, IN, OUT, CHARGE) from `build_labels.py` |

### Concept: why landmarks matter

A laser only sees shapes. Long aisles of identical racks look the same from many places, so a robot can confuse one aisle for another. This is called **perceptual aliasing**. The pillars, office, bench, chargers and missing rack D bay make places look different. This problem did happen once (section 16).

### How the script works

- `Model` holds one object made of boxes. `look()` adds a visible box, `solid()` adds a collision box, `both()` adds both.
- `paint()` and `outline()` draw floor markings as boxes 2 mm tall, so they sit on top of the floor without flickering against it.
- **Racks** are built bay by bay (1.3 m each): black posts at every bay edge, cross-beams at 0.95–1.0 m, two grey shelf decks (0.72 m and 1.22 m) with amber beam edges, and a wooden pallet on the floor of every bay.
- `stock()` fills each shelf from left to right with boxes of random width (0.32, 0.42 or 0.55 m), height (60–95% of the gap) and colour (three carton browns, grey totes, white bins), with small random gaps. The top shelf is filled only 75% of the time, so the racks don't look copied.
- **Walls** have a black skirting band at the bottom and a black cap on top. The east wall has a steel roller door behind the OUT bays.
- **Pillars** have black and amber hazard stripes. **Chargers** have a black face, a glowing green status light and steel contacts.
- **Floor lettering** comes from `build_labels.py`: Blender turns each label (A1, A2, A3, IN, OUT, CHARGE) into a flat mesh in JetBrains Mono Bold, rotated so it reads from the west, joined into one `labels.glb`.
- **Collision is simplified:** each continuous run of racks is **one solid box** in physics. The detailed posts, decks and cartons are visual only. This keeps physics fast.
- **Static vs dynamic:** everything is `static` (fixed, never simulated) except the pallets, which have mass and can be pushed or carried.
- Physics step 4 ms, real-time factor target 1.0, shadows on, two directional lights.

---

## 13. Part H: knowing how far it moved (odometry and the EKF)

### The problem

The robot needs to know how it has moved. Each source has a weakness:

| Source | Good at | Bad at |
|---|---|---|
| Wheel odometry | Distance travelled on good grip | Slipping wheels: it believes it moved when it didn't. Small errors in turning add up quickly |
| IMU gyroscope | Turning, even when wheels slip | Position (it would need double integration of noisy acceleration) |

### Concept: the Kalman filter

A **Kalman filter** keeps a best guess (the **state**: position, heading, speeds) and how unsure it is (the **covariance**). It repeats two steps:

1. **Predict:** move the guess forward using a motion model ("at this speed for 20 ms, it moved this much"). Uncertainty grows.
2. **Update:** when a measurement arrives, blend it in. How much it is trusted depends on the ratio of the two uncertainties. The more certain source wins. Uncertainty shrinks.

The weighting is the **Kalman gain**: roughly *K = P / (P + R)*, where *P* is the filter's uncertainty and *R* the measurement's. Small *R* (a precise sensor) → *K* near 1 → trust the measurement.

An **Extended** Kalman Filter (EKF) does the same for non-linear motion (a robot moving along a curve), by linearising around the current guess.

**Covariance** here is just variance: σ². A setting of 0.0004 means a standard deviation of √0.0004 = 0.02 m/s.

### How it is set up: `config/ekf.yaml`

Node: `ekf_filter_node` from `robot_localization`, running at 50 Hz.

- `two_d_mode: true`: the floor is flat, so ignore height, roll and pitch.
- `world_frame: odom`: this filter is the **smooth, local** estimate. It publishes `odom → base_footprint` and `/odometry/filtered`.

Each input has a 15-entry table choosing which values to use (x, y, z, roll, pitch, yaw, their speeds, then accelerations):

| Input | Uses | Why |
|---|---|---|
| Wheels (`/odom`) | forward speed **vx**, sideways speed **vy**, turning speed **vyaw** | Speeds, not positions: positions from two sources would fight. **vy is always 0** (it can't move sideways), and feeding that in with high confidence stops the filter inventing sideways drift |
| IMU (`/imu`) | turning speed **vyaw** only | Accelerometers are too noisy to integrate into position |

**The trust levels** come from the wheel controller's `twist_covariance_diagonal`:
- vx: 0.0004 (σ = 2 cm/s), trusted
- vy: 0.0001, very trusted (it is a physical fact)
- vyaw: 0.01 (σ = 0.1 rad/s), **deliberately untrusted**, so turning comes mainly from the IMU, whose noise is 0.002 rad/s.

### Result in one line

When the wheels slipped against a crate, wheels alone got the heading wrong by **168°**. The EKF was off by **0.09°**. Section 17 has the full results.

### Known limit

If the wheels spin while the robot is stuck, the EKF still believes it moved **forward**, because only the wheels report forward speed. The laser-based correction (`map → odom`) is what fixes this, and the next stage depends on it.

---

## 14. Part I: building a map (SLAM)

![Finished map](../media/6_finished_map.png)

### Concept: SLAM

**SLAM (Simultaneous Localization and Mapping)** solves a chicken-and-egg problem: to build a map you need to know where you are, and to know where you are you need a map. It does both at once.

**slam_toolbox** (used here, by Steve Macenski, also the Nav2 lead) works like this:

1. **Scan matching.** Each new scan is slid and rotated until it lines up best with recent scans. This corrects small odometry errors.
2. **Pose graph.** Each saved scan becomes a **node** (a robot position). Each match between scans becomes an **edge** (a measured relative movement, with uncertainty).
3. **Loop closure.** When the robot returns somewhere it has been, it matches the current scan against old ones. That adds an edge from "now" back to "then".
4. **Optimisation.** A solver (Ceres) adjusts all positions so all edges agree as well as possible. Drift collected around the loop is spread out and removed.
5. **Occupancy grid.** Scans are drawn into a grid at their corrected positions. Each square becomes **free**, **occupied** or **unknown**.

It also publishes `map → odom`: the difference between where odometry thinks the robot is and where SLAM thinks it is.

**Online async mode** (`online_async_launch.py`): mapping runs live while you drive, and processes the newest scan rather than queueing every scan. This keeps it real time on a laptop.

### Settings: `config/slam.yaml`

| Setting | Value | Meaning |
|---|---|---|
| `resolution` | 0.05 | One map square is 5 × 5 cm |
| `max_laser_range` | 12 m | Matches the laser |
| `minimum_travel_distance` / `heading` | 0.25 m / 0.25 rad | Add a scan to the graph only after moving this much |
| `map_update_interval` | 2 s | Redraw the map image |
| `do_loop_closing` | true | |
| `loop_search_maximum_distance` | 3.0 m | Only look for loop closures within 3 m |
| `loop_search_space_dimension` | **1.5 m** (default 8 m) | Search 0.75 m either side. **Less than the 2.5 m gap between aisles**, so it can't snap to the wrong aisle |
| `distance_variance_penalty` | **0.15** (default 0.5) | Trust odometry more when matching |
| `angle_variance_penalty` | **0.35** (default 1.0) | Same, for heading |

The last three were the result of a failed mapping run (section 16).

### The saved map

```bash
ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/warehouse
```

- `warehouse.pgm`: a 306 × 203 pixel greyscale image. White = free, black = occupied, grey = unknown.
- `warehouse.yaml`: what the image means:

  ```yaml
  image: warehouse.pgm
  mode: trinary          # three values: free, occupied, unknown
  resolution: 0.050      # metres per pixel
  origin: [-2.460, -5.467, 0]   # world position of the bottom-left pixel
  occupied_thresh: 0.65  # above this probability = occupied
  free_thresh: 0.196     # below this = free
  ```

306 × 0.05 = 15.3 m and 203 × 0.05 = 10.15 m: the 15 × 10 m building plus its walls.

---

## 15. Launch files: how everything starts

### `amr_gazebo/launch/sim.launch.py`

| Argument | Default | Effect |
|---|---|---|
| `world` | `warehouse` | Or `empty` |
| `gui` | `true` | Open the Gazebo window |
| `rviz` | `true` | Open RViz |

What it starts, in order (diagram 4.4):

1. **Gazebo server** (headless) with the chosen world, and the **window** if `gui` is true.
2. **Bridge** for `/clock`, `/scan`, `/imu`.
3. **robot_state_publisher**, given the robot description made by running `xacro` on `amr_sim.urdf.xacro`.
4. **Spawn** the robot.
5. **Event handlers** chain the rest: spawn exits → start `joint_state_broadcaster` → it exits → start `diff_drive_controller` (with `/cmd_vel` and `/odom` remapped to short names) → it exits → open RViz. Without this chain, the controller spawners could run before Gazebo has the robot and fail.
6. **EKF**, which starts straight away and waits for data.

### `amr_navigation/launch/mapping.launch.py`

Includes `sim.launch.py` (with its RViz off), starts `slam_toolbox` with `slam.yaml`, and opens RViz with `mapping.rviz`. Arguments: `gui`, `map_view`.

---

## 16. Problems found and how they were fixed

These are the best material for interviews: each one is a real debugging story with a measured cause and fix.

| # | Symptom | Cause | Fix | Lesson |
|---|---|---|---|---|
| 1 | Turns came out about **10% wrong** | The wheel collision cylinder was full width (4 cm). The robot rocked onto the inner edges, so the effective wheel separation was smaller than 0.40 m | Made the collision cylinder **4 mm** thick, so contact is at the wheel centre | The physics model must match the numbers the controller assumes |
| 2 | Robot **kept rolling** after releasing the key | The keyboard stamped commands with computer time, the controller used simulation time, so commands never looked expired | `use_sim_time:=true` in `drive_keyboard` | Every node must use the same clock |
| 3 | Laser view first estimated at 270° | Estimate, not measurement | Measured: the body appears at 240°. Set to **236°** | Measure, don't assume |
| 4 | EKF position drifted, distance **3.5% too long** | The controller's default works out wheel speed from position changes, which read high in simulation. The exact source inside the simulator was not pinned down | `position_feedback: false`: use the measured joint velocity. Result matched ground truth | Check each input against ground truth before fusing |
| 5 | Map showed a **way through a shelf** that is solid in physics | Three shelf bays had nothing at floor level. Physics treats racks as one solid box, but `gpu_lidar` sees visuals, so it saw through | Every bay now has a pallet and boxes at floor level | Visual and collision geometry must agree where a sensor looks |
| 6 | Second mapping run **failed**: the map shifted sideways by over 2 m, then the robot came within 7 cm of a rack | Loop closure searched an 8 m square. Aisles look alike, so it matched the robot to a **similar-looking aisle** and "corrected" the map to the wrong place | `loop_search_space_dimension: 1.5`. Drift is only centimetres, so a small search is enough and can't reach another aisle. Also trusted odometry more (variance penalties) so long plain lanes don't slide | Perceptual aliasing. Tune search sizes to the real drift, not the defaults |
| 7 | Two publishers of `odom → base_footprint` once the EKF was added | Both the wheel controller and the EKF published it | `enable_odom_tf: false` on the controller | One publisher per TF link |

![Failed attempt: map in black, true layout in red](../media/7_failed_attempt.png)

---

## 17. Tests and results

### How testing was done

Tests used **scripted Python ROS nodes** that drove the robot along fixed waypoints, recorded the robot's estimates, and compared them with **ground truth**: the exact pose from Gazebo, and the exact geometry from `build_warehouse.py`. Simulation runs were hidden (separate Gazebo partition, separate ROS domain, virtual display) so they didn't interfere with anything else.

> These test scripts were working files and are **not yet in the repository**. Moving them in as proper tests is on the to-do list.

### Robot

| Test | Result |
|---|---|
| Carry 1, 2, 4 kg on the forks, hard driving | Stayed level |
| Carry 6 kg | **Tipped back.** A rough calculation predicted about 5 kg. **Recommended load: 2 kg** |
| Laser against a known wall at 2.505 m | Read **2.507 m** |
| Laser seeing its own body | None, at 236° |
| IMU vs wheels on a clean turn | Agree to **0.001 rad** |

### Warehouse

| Test | Result |
|---|---|
| 27 m loop through every aisle (scripted route) | No collisions, pallets unmoved, ran at real-time speed |

### Sensor fusion (EKF)

| Test | Wheels only | Wheels + IMU (EKF) |
|---|---|---|
| Two laps, about 54 m, final position error | 1.99 cm / 4.72 cm | 3.64 cm / 3.44 cm |
| Wheels spinning against a crate, heading error | **168°** | **0.09°** |

**Honest reading:** in clean driving, fusion makes **no clear difference** in position (the simulated wheels barely slip). Its value is **robustness**: when wheels slip, heading stays correct. Position still goes wrong by over 1 m in the slip case, because forward distance only comes from wheels.

### Mapping

| Run | Settings | Robot position error at checkpoints | Wall position error |
|---|---|---|---|
| 1 | Defaults (and a flawed measurement) | up to 33 cm | |
| 2 | Defaults | **Failed** (wrong aisle) | |
| 3 (saved map) | Tuned | **≤ 8.8 cm** | median **3.5 cm**, 95% within 9.0 cm |
| 4 (opposite direction) | Tuned | ≤ 14.6 cm | median **2.5 cm**, 95% within 6.3 cm |

Run 3 took 164 s at real-time speed. Run 4 checks the result wasn't luck from one particular route.

### Not tested yet

- Smoothness with the Gazebo window open on a real screen while mapping.
- `mapping.launch.py` with `gui:=true` (the window was off during tests).
- The Phase 2 plot of true path vs wheels vs EKF (measured as numbers, not plotted).

---

## 18. How to build and run it

Inside the ROS 2 Jazzy environment, from the project folder:

```bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` links config and launch files instead of copying them, so edits apply without rebuilding.

| Goal | Command |
|---|---|
| Look at the robot model only | `ros2 launch amr_description display.launch.py` |
| Robot in the warehouse | `ros2 launch amr_gazebo sim.launch.py` |
| Robot on an empty floor | `ros2 launch amr_gazebo sim.launch.py world:=empty` |
| Without the Gazebo window | `ros2 launch amr_gazebo sim.launch.py gui:=false` |
| Draw a map | `ros2 launch amr_navigation mapping.launch.py` |
| Drive (second terminal) | `ros2 run amr_gazebo drive_keyboard` |
| Save the map | `ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/warehouse` |
| Rebuild the world | `python3 design/build_warehouse.py` |
| Rebuild robot meshes | `blender -b --factory-startup -P design/build_robot.py -- --export` |

**Useful inspection commands:**

```bash
ros2 node list                         # what is running
ros2 topic list                        # every data stream
ros2 topic echo /odometry/filtered     # watch a stream
ros2 topic hz /scan                    # how often it arrives (should be ~10)
ros2 topic info -v /cmd_vel            # who publishes/subscribes, and the type
ros2 run tf2_tools view_frames         # draw the TF tree to a PDF
ros2 run tf2_ros tf2_echo map base_footprint   # robot position on the map
ros2 control list_controllers          # controller states
```

---

## 19. Questions you should be able to answer

**Why split the robot into three packages?**
So the description works for a real robot unchanged, simulation-only parts are in one place, and navigation doesn't care whether data is simulated.

**What's the difference between `odom` and `map`?**
`odom` is smooth but drifts; `map` is accurate over time but can jump. The EKF publishes `odom → base_footprint`, SLAM publishes `map → odom`. Controllers use the smooth one for short-term motion. Planning uses the accurate one.

**Why fuse only velocities in the EKF, not positions?**
Two sources of absolute position that slowly disagree would pull the estimate back and forth. Speeds don't conflict that way, and the filter integrates them itself.

**Why is the wheel turning speed set as untrusted?**
Wheels slip during turns, and the IMU gyro measures turning directly with far less noise. Giving wheels a large variance makes the filter take heading from the IMU.

**Why does the laser only see 236°?**
It sits at the front, and the robot's body blocks the view behind it. 236° was measured, with a margin, so the robot never sees itself.

**What is loop closure, and how did it go wrong?**
Recognising a place seen before, and correcting accumulated drift. The default search area was so large that it matched a similar-looking aisle, and the map shifted 2 m. Shrinking the search to 1.5 m, smaller than the gap between aisles, fixed it.

**What does ros2_control give you?**
The same controllers work in simulation and on hardware. Only the hardware plugin changes.

**How does a differential drive turn?**
By running the wheels at different speeds. ω = r(ω<sub>R</sub> − ω<sub>L</sub>)/L.

**Why separate visual and collision geometry?**
Physics on detailed meshes is slow and unstable. Simple shapes are fast. But sensors like `gpu_lidar` see visuals, so the two must agree where the sensor looks.

**What is `use_sim_time` and why did it matter?**
It makes a node use Gazebo's clock. Without it, the keyboard's timestamps didn't match the controller's, so the robot never stopped.

**Why generate the world from a script?**
It is repeatable (seeded random boxes), easy to change (one number per aisle width), and reviewable.

**How did you measure map accuracy?**
By comparing occupied map cells with the true wall and rack positions from the world script, and the SLAM pose with Gazebo's true pose at checkpoints.

---

## 20. What is left to do

### Housekeeping (before the next stage)

- [ ] Commit the current work: EKF, mapping package, filled shelf bays, `media/`, this report.
- [ ] Create the GitHub repository and push (needs `gh auth login` first).
- [ ] Write the `README.md`: one-paragraph summary, a GIF, the diagrams from section 4, how to run, results.
- [ ] Add a `LICENSE` (Apache-2.0 is the ROS norm).
- [ ] Move the test scripts into the repository (for example `src/amr_navigation/test/` or a `tools/` folder), so results can be reproduced.
- [ ] Make the Phase 2 plot: true path vs wheels-only vs EKF.
- [ ] Test the mapping launch with the Gazebo window open, on your own screen.
- [ ] Update `Plan/Implementation_Plan.md` for the design changes (own robot, rear forks, 236° laser).

### Stage 3 (remaining part): localization on the saved map

- [ ] Run **AMCL** (a particle filter) with `warehouse.yaml` through `nav2_map_server`. It publishes `map → odom` in place of SLAM. **Never run both together**, as both publish that link.
- [ ] Tune its laser model and particle counts for a 236° scan.
- [ ] **Done when:** it stays in the correct aisle for a full lap, and recovers after the wheel-slip test.

### Stage 4: Nav2 navigation

- [ ] Nav2 parameters from `nav2_bringup` defaults, changing only: footprint (AMR-0 is not round: body and forks as a polygon), speeds, inflation, topics, and `enable_stamped_cmd_vel: true`.
- [ ] Start with the **Regulated Pure Pursuit** controller (light on CPU); compare MPPI later.
- [ ] A `navigation.launch.py` that starts the simulation, map server, AMCL and Nav2.
- [ ] **Done when:** 10 goals in a row succeed, including every aisle and narrow A3, with no contact.

### Stage 5: missions and first release (`v0.1`)

- [ ] New package `amr_mission`: `mission_runner.py` reads `shelves.yaml`, sends goals with Nav2's `BasicNavigator`, handles failure and timeout, and writes a CSV row per stop.
- [ ] One launch file runs everything. Window and RViz optional.
- [ ] Results from 10 missions in the README, failures included.
- [ ] **Tag `v0.1`.** This is the first version worth putting on a CV.

### Stage 6: tests and CI

- [ ] Dockerfile from a ROS 2 Jazzy base image.
- [ ] GitHub Actions: `colcon build` and `colcon test` on every push. Leave the full simulation out of CI.
- [ ] **Done when:** the badge is green on a clean clone.

### Stage 7: custom C++ costmap layer (the part that sets this project apart)

- [ ] New package `amr_costmap_plugins`: a Nav2 costmap layer that **remembers blocked aisles**. When it sees an obstacle not in the saved map, it adds a cost there that fades over time.
- [ ] Cost stays below "lethal", so the robot prefers other routes but can still use the aisle.
- [ ] Not cleared by Nav2's normal clearing recovery.
- [ ] Memory and fading maths in a plain C++ class, covered by gtest.
- [ ] **Done when:** the same blocked-aisle scenario has been run with and without it, and the results are reported honestly either way.

### Stage 8: camera check at shelves

- [ ] Add a real camera sensor in the existing mast housing (low resolution, bridged lazily so it only renders when used).
- [ ] ArUco markers on shelves; confirm the marker ID on arrival. Check the OpenCV version first (its ArUco API changed in 4.7).
- [ ] **Done when:** each stop logs expected and seen IDs, and a wrong shelf is reported as wrong.

### Stage 9: evaluation and final release (`v1.0`)

- [ ] 50 missions with fixed random seeds: 25 with the costmap layer, 25 without, on the same scenarios.
- [ ] Record success, time, replans, closest approach to obstacles, final position error.
- [ ] Results table, plots, a 60-second video, final README. **Tag `v1.0`.**

### Later ideas, already discussed

- [ ] **Forks that lift**: change `fork_joint` from `fixed` to `prismatic`, add a lift controller, and a pick-up and drop-off mission.
- [ ] **Several robots**: give each robot its own name (namespace and frame prefix), so `amr_1/odom` and `amr_2/odom` don't collide.
- [ ] Better lighting in the simulation for video footage.
- [ ] Your own EKF compared with `robot_localization`, or a custom BehaviorTree.CPP node.
