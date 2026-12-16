# MK1 survey rover

The [editable Blender scene](rover.blend), [generation script](../../../tools/blender_rover.py) and [exported model](rover.glb) are original RustyEngine assets distributed under the project's [MIT license](../../../LICENSE). All graphics, including the fleet number and tire tread, are mesh geometry with flat PBR colors. There are no external textures, fonts or linked assets.

The Cargo package ships the runtime model and engineering files. Use the source checkout for the editable scene, scripts and commands below.

The model uses seven distinct meshes and ten visual materials. The rails share a mesh, as do the front and rear tires on each side. Counting instances, the assembled rover has 7,312 triangles. The [engineering definition](robot.toml) owns mass, colliders, motors and physical material IDs. The decorative details on the deck and tires add no independent mass.

Keep the rotating scanner and camera housings under `Sensor_LiDAR` and `Sensor_Camera` respectively. The importer records the mount of each descendant mesh so bracket damage rotates the head and its sensor frame together. The posts stay on the chassis. The orange stripe on top of the scanner points along the center of the scan fan. Reimport older exports after adding these mesh children.

## Rebuild or edit

The simulator uses the checked-in files directly. To regenerate the model, run these commands from the repository root. The first overwrites `rover.glb`. The second validates both sources and writes [robot.resolved.json](robot.resolved.json).

```sh
blender --background --factory-startup --python-exit-code 1 --python tools/blender_rover.py
cargo run --locked --no-default-features --example import_robot -- assets/robots/rover_mk1/robot.toml
```

The reference export used the Blender 5.3.0 Python package and Khronos glTF Blender I/O 5.3.43. With the matching `bpy` package installed, `python tools/blender_rover.py` also runs the first step. Blender is only a build tool for the artwork. Rerun the importer after changing either the GLB or the TOML, including after an export from a different Blender version.

To edit the fixture directly, open [rover.blend](rover.blend) in Blender and select the **Survey rover** scene. Keep `Wheel_FL`, `Wheel_FR`, `Wheel_RL` and `Wheel_RR` as siblings of `Chassis` below `Rover_MK1`. Center each wheel origin on the axle and keep all local hinge axes pointing +X. Apply scale, preserve the named Empties and leave wheel animation to the simulator. The motor housings stay on the chassis.

Export your edited scene as `rover.glb` with normals, applied scale, **+Y Up** and no animations, then run only the importer command above. The generation script rebuilds the original design from code and would overwrite a hand-edited export.

## Check privacy before sharing

Blender can save a local directory in the file browser of an inactive workspace. Even a shorter replacement path can leave old bytes in that field. Keep a private backup of your work. For a trusted, self-contained MK1 edited locally, run the first command with `bpy` 5.3.0 installed. It clears the browser directories and replaces the scene after scanning the saved copy. Reopen it in Blender to verify the result.

```sh
python tools/blender_privacy.py --clean-mk1
python3 tools/blender_privacy.py
```

The second command runs a read-only check without Blender. Both commands need the `zstd` executable to inspect compressed scenes. The check looks for common home paths, GLB resource URIs and PNG text, timestamp and EXIF metadata. Review custom names, materials and visible image content separately.

## Frame checks

Blender coordinates are in metres with +X right, +Y forward and +Z up. Export binary glTF with **+Y Up** enabled. The exporter performs the single conversion from `(x, y, z)` to `(x, z, −y)`.

| Empty | Blender XYZ, m | RustyEngine XYZ, m |
| --- | --- | --- |
| `Axis_Right` | (0.7, 0, 0) | (0.7, 0, 0) |
| `Axis_Forward` | (0, 1.1, 0) | (0, 0, −1.1) |
| `Axis_Up` | (0, 0, 0.8) | (0, 0.8, 0) |
| `Sensor_IMU` | (0, 0, 0) | (0, 0, 0) |
| `Sensor_LiDAR` | (0, 0, 0.48) | (0, 0.48, 0) |
| `Sensor_Camera` | (0, 0.65, 0.44) | (0, 0.44, −0.65) |

The camera points forward and down by 9° around X. It sits just ahead of the lens. Each axle center is 0.68 m from the centerline, 0.54 m ahead of or behind the chassis center, and 0.20 m below it.
