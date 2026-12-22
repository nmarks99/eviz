# Resources

Robot and gripper descriptions (`.urdf`) and visual meshes (`.glb`) bundled with `eviz`.

## Models

- `Universal-Robots/ur3e`, `Universal-Robots/ur5e`
  - Source: [Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)
  - License: BSD-3-Clause (`Universal-Robots/LICENSE`)
- `Robotiq/hande`
  - Source: [robotiq_hande_description](https://github.com/macmacal/robotiq_hande_description)
  - License: Apache-2.0 (`Robotiq/LICENSE`)

## Generating `.urdf` and `.glb` Files

### URDF

Expand the upstream `.xacro` into a flat `.urdf` using `xacro`, then update `<visual>` mesh filenames to relative `visual/<name>.glb` paths (eviz resolves mesh paths relative to the `.urdf` directory and does not support `package://` URIs).

Example for Universal Robots:

```sh
xacro -o ur3e.urdf urdf/ur.urdf.xacro name:=ur3e ur_type:=ur3e
```

### Meshes (`.dae` to `.glb`)

Visual `.dae` meshes are converted to binary glTF (`.glb`) with Blender, baking object transforms into the vertices and preserving Z-up orientation:

```sh
blender --background --python-expr '
import bpy, os

src_dir = "/path/to/meshes/visual"
dst_dir = "/path/to/output/visual"

for fname in sorted(os.listdir(src_dir)):
    if not fname.endswith(".dae"):
        continue
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.collada_import(filepath=os.path.join(src_dir, fname))
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    bpy.ops.export_scene.gltf(
        filepath=os.path.join(dst_dir, fname[:-4] + ".glb"),
        export_format="GLB",
        export_yup=False,
    )
'
```
