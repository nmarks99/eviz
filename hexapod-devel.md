# Aerotech HEX300-230HL hexapod in eviz

## Source files

- Aerotech supplies `.SLDASM`/`.SLDPRT` files (`resources/hexapod/`). These are a static catalog assembly at the home pose and contain no kinematic data.
- Onshape import drops the SolidWorks mates. The Onshape URDF exporter only makes joints from Onshape mates, so it merged all parts into one `root` link with 0 joints.
- A hexapod cannot be a URDF tree in any case. Each strut has ball joints at both ends and forms a closed loop (base, strut, platform). URDF has no ball joints and no closed loops.

## Current state (works)

`resources/hexapod/aerotech_hex300_230hl_e1/urdf/hex300_6dof.urdf`:

- `base` link: base parts, lower ball mounts, strut housings and rods (struts fixed to the base).
- `platform` link: top plate `MFB32729`, upper ball mounts `MFB32722` (z about 0.207), rod ends `MFB32756`. Visuals moved down by 0.230 m so the platform origin is at the pivot.
- 6-DOF chain from base to platform, origin at `0 0 0.230`:
  `base -> tx -> ty -> tz` (prismatic) `-> rx -> ry -> rz` (revolute) `-> platform`.
- The parts were split into links by computed position, not by part name. Check that each part is on the correct link.

Mesh fixes:

- eviz rejects `package://` URIs. The new URDF uses relative paths.
- raylib `LoadModel` cannot read STL. The STLs were converted to GLB in `meshes_glb/` (`uv run --with trimesh`). The URDF colors are baked into the GLBs because eviz ignores URDF `<material>`.

`hexapod.toml`:

```toml
[system.hexapod]
urdf = "resources/hexapod/aerotech_hex300_230hl_e1/urdf/hex300_6dof.urdf"
xyz = [0.0, 0.0, 0.0]
rpy = [0.0, 0.0, 0.0]

[system.hexapod.joints]
tx = { pv = "hex:X", units = "mm" }
ty = { pv = "hex:Y", units = "mm" }
tz = { pv = "hex:Z", units = "mm" }
rx = { pv = "hex:A", units = "deg" }
ry = { pv = "hex:B", units = "deg" }
rz = { pv = "hex:C", units = "deg" }
```

Open items:

- Rotation order: the URDF chain is X, then Y, then Z. Compare it with the Aerotech A/B/C convention.
- Pivot: z = 0.230 (top of the platform). Compare it with the controller pivot.
- The struts do not move, so expect gaps or overlaps at the upper mounts.

## Why eviz cannot animate the struts now

- Each strut pose depends on both the base and the platform (closed loop).
- URDF and eviz are tree-only. `RobotModel` rejects links that have more than one parent.
- eviz does only forward kinematics from joint values in PVs. There is no solver and no constraints.
- A binding is `value * scale + offset` on one PV. The strut angles and length are nonlinear functions of all 6 pose values. eviz does not parse `<mimic>`, and mimic is linear only.

## How ROS/RViz handles it

RViz has no solver either. It draws each link at its TF frame. For parallel mechanisms, the usual approaches are:

1. An IK node publishes the passive joint values on `/joint_states`. This is the most common approach.
2. A node broadcasts the strut TF frames directly.
3. A simulator (Gazebo/SDF) solves the closed loop.
4. Markers draw the struts between computed endpoints.

eviz has no equivalent of option 2 (set a link pose from a PV). Option 1 works now with no eviz change.

## Plan: option 1 (compute the strut joints outside eviz)

No extra math libraries are needed (`<cmath>`, `std::array`). Eigen is optional.

### Constants

- `b[i]`: lower ball joint centers in the base frame (6).
- `p[i]`: upper ball joint centers in the platform frame (6).
- `h`: pivot height (0.230 m).
- `R0[i]`: home orientation of strut i (z axis along the strut). `L0[i]`: strut length at home.
- Get the ball centers from CAD (measure them in Onshape) or from the controller geometry.

### For each pose update (X, Y, Z, A, B, C)

1. `T = Trans(X, Y, Z + h) * Rx(A) * Ry(B) * Rz(C)`. This must match the URDF chain exactly.
2. For each strut i:
   - `v = T * p[i] - b[i]`
   - `L = |v|`
   - `v' = R0[i]^T * v`
   - `alpha = atan2(-v'.y, v'.z)` (revolute x)
   - `beta = asin(v'.x / L)` (revolute y)
   - `d = L - L0[i]` (prismatic z)
3. Publish 18 values (`alpha`, `beta`, `d` for each strut).

### URDF changes

For each strut, add a branch from the base:
`base -> strut_i_ux` (revolute x) `-> strut_i_uy` (revolute y) `-> strut_i_ext` (prismatic z).

- The joint origin is `b[i]`, with `rpy` equal to `R0[i]`.
- Housing meshes (MPH25114, MFB32723) go on `uy`. Rod meshes (MFB32754, MFB32756) go on `ext`.
- Re-express each visual origin relative to its new link frame. Use a script.

### Publishing

- Publish values in rad and m and leave out `units` (scale 1.0). This lets one waveform PV carry all 18 values through a joint array binding.
- IOC options:
  - C++: a PVXS server or an asynPortDriver soft IOC that monitors the 6 pose PVs and writes the 18-value array.
  - No C++: the same math in a Lua or pyDevSup record.

### Verify

- At the home pose, all 18 values are about 0.
- The upper ball centers stay attached to the platform for any pose.
