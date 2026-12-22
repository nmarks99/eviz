# eviz

`eviz` (*EPICS visualization*) is an application for displaying 3D renderings of arbitrary systems
based on the values of EPICS PVs. `eviz` is inspired by [rviz](https://github.com/ros2/rviz) both
in name and purpose.

## Usage

3D models can be drawn in `eviz` from two sources:
- .urdf + mesh (.glb) files
- pvAccess structure defining a set of geometric primitives (dubbed "Markers" like rviz)

### URDF

For systems with complex geometry that are not easily represented by some combinatation of boxes, cylinders,
and spheres (e.g. robot arms and other multi axis motion systems) a .urdf file and accompanying mesh files (.glb)
are used to draw the model.

### Markers

Geometric primitives (`box`, `sphere`, `cylinder`) can be rendered dynamically from a pvAccess
structure PV (for example, collision obstacles or planned waypoints). Below a detailed
description of markers is provided.

`eviz` expects the markers structure to look like this:

```
structure
    structure[] markers
        string   name
        string   type
        double[] position
        double[] orientation
        double[] dimensions
        double[] color
```


| Field         | Required | Description |
|---------------|----------|-------------|
| `name`        | no       | Label only. Need not be unique. Not used by eviz yet. |
| `type`        | yes      | `box`, `sphere` or `cylinder`. |
| `position`    | no       | `[x, y, z]` in meters, world frame. Missing or empty means origin. |
| `orientation` | no       | `[roll, pitch, yaw]` in radians, fixed axis XYZ, `R = Rz(yaw) * Ry(pitch) * Rx(roll)` (same as URDF). Missing or empty means identity. |
| `dimensions`  | yes      | Depends on `type`, see below. All values must be positive, in meters. |
| `color`       | no       | `[r, g, b, a]`, each 0 to 1. Missing or empty means red `[1, 0, 0, 1]`. |

**Dimensions**

| Type       | `dimensions`          | Geometry |
|------------|-----------------------|----------|
| `box`      | `[x, y, z]`           | Full edge lengths along local X, Y, Z. Centered on its pose. |
| `sphere`   | `[radius]`            | Centered on its pose. |
| `cylinder` | `[radius, height]`    | Axis along local Z. Centered on its pose. |

A few other notes on markers:
- The world frame is Z-up, the same as URDF/ROS.
- Every update is a full snapshot. Markers absent from an update are removed.
- A marker that fails validation (unknown type, wrong number of dimensions,
  non-positive dimension, wrong array length, non-finite value) is skipped
  and a warning is printed. Other markers are still drawn.
- Extra fields are ignored.

## Building

Requires CMake (>= 3.22), a C++17 compiler, EPICS Base, and PVXS. `raylib`, `tinyxml2`, `toml++`,
and `pace` are fetched automatically by CMake.

```sh
export EPICS_BASE=/path/to/epics/base
export EPICS_HOST_ARCH=linux-x86_64
export PVXS=/path/to/pvxs

cmake -B build
cmake --build build
```

## Viewer Controls

- **Right-click + drag**: Orbit camera
- **Scroll wheel** / **Numpad `+`/`-`**: Zoom
- **W / A / S / D**: Move camera

## Usage

To use `eviz`, provide a toml configuration file which defines what you want to display.

```sh
eviz config.toml
```

### TOML Configuration

#### `[viewer]`

| Key | Required | Default | Description |
|-----|----------|---------|-------------|
| `background_color` | no | `"#191919"` | Hex color `#RRGGBB`. |
| `grid` | no | `true` | Draw ground plane grid. |

#### `[system.<name>]`

Defines a URDF model instance. Multiple systems may be defined with unique `<name>` keys.

| Key | Required | Default | Description |
|-----|----------|---------|-------------|
| `urdf` | yes | | Path to `.urdf` file (relative to the `.toml` file, or absolute). |
| `parent` | no | world | Attach to another system's link as `"<system>.<link>"`. |
| `xyz` | no | `[0, 0, 0]` | Position offset `[x, y, z]` in meters. |
| `rpy` | no | `[0, 0, 0]` | Orientation `[roll, pitch, yaw]` in radians. |
| `opacity` | no | `1.0` | Opacity from `0.0` to `1.0`. |
| `visible_pv` | no | | PV controlling visibility (shown when connected and non-zero). |
| `show_when_disconnected` | no | `false` | Draw the system even if joint PVs are disconnected. |

#### `[system.<name>.joints]`

Binds URDF joints to EPICS PVs in one of two forms:

**Array PV** (one waveform PV for multiple joints):

| Key | Required | Default | Description |
|-----|----------|---------|-------------|
| `pv` | yes | | Array PV name. |
| `names` | yes | | Ordered list of URDF joint names matching array indices. |
| `units` | no | | `"rad"` or `"deg"` (revolute/continuous); `"m"` or `"mm"` (prismatic). Mutually exclusive with `scale`. |
| `scale` | no | `1.0` | Multiplier applied to raw PV value (`raw * scale + offset`). |
| `offset` | no | `0.0` | Offset added after scaling (in radians or meters). |

**Per-joint PVs** (one table per joint):

```toml
[system.gripper.joints]
robotiq_hande_left_finger_joint = { pv = "fingerleft", units = "mm" }
```

Each joint entry accepts `pv` (required), `units` or `scale`, and `offset`.

#### `[[markers]]`

Array of tables; each entry subscribes to a marker PV.

| Key | Required | Description |
|-----|----------|-------------|
| `pv` | yes | pvAccess PV providing a `markers` structure. |

#### Full example
```toml
[viewer]
background_color = "#191919"
grid = true

[system.ur5e]
urdf = "resources/Universal-Robots/ur5e/ur5e.urdf"
xyz = [0.0, 0.0, 0.0]
rpy = [0.0, 0.0, 3.14159265]

[system.ur5e.joints]
pv = "ur:Receive:Joints"
units = "deg"
names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint"
]

[system.gripper]
urdf = "resources/Robotiq/hande/robotiq_hande.urdf"
parent = "ur5e.tool0"
xyz = [0.0, 0.0, 0.0]
rpy = [0.0, 0.0, 0.0]
show_when_disconnected = true

[system.gripper.joints]
# only left is needed. Right finger joint set to <mimic> left
robotiq_hande_left_finger_joint = { pv = "fingerleft", units="mm"}

[[markers]]
pv = "ur:mple:Markers"
```
