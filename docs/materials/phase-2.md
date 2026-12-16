# Phase 2 — Blender rover import

**15 December 2026 · [Roadmap](../../MATERIALS_AND_DAMAGE_ROADMAP.md#phase-2--blender-rover-import) · R02 forest comparison**

The [Phase 3 update](phase-3.md) separated the two sensor heads into movable meshes. The mesh counts and hashes below describe the original Phase 2 package.

The original [MK1 artwork and engineering inputs](../../assets/robots/rover_mk1/README.md) reproduce the 112 kg procedural rover in the forest. Both the imported drive and the batched replay matched all 160 headless pose and sensor samples exactly on the test machine. The mass inputs, including the equipment mass labeled `measured` in the fixture, are synthetic test values. They establish a regression reference for this simulator.

![MK1 in the forest ford at tick 1308, rendered from the viewer geometry in Blender](mk1-ford.png)

**Visual check at tick 1,308.** The display-free viewer advanced 327 frames of four ticks each, then paused while the visual stream settled at 58 m draw distance. The exported scene contained 40 rover mesh instances, 32 terrain and vegetation batches and five water meshes. Blender Cycles rendered those world-space vertices, triangle indices, colors and transforms on the CPU with its own lighting and a 31 mm external camera. The camera was at (+1.86, +0.70, −3.05) m relative to the chassis and aimed 0.14 m above its origin. A separate live drive verified the native Metal viewer.

**Live MCP drive on Apple M4 Max.** On forest seed 12345, the inspector identified the 112 kg GLB assembly. The first three 12-tick actions used throttle 0.85 and turn +0.26. Full throttle and steering corrections based on the goal bearing and gyro followed, with forward LiDAR clearance checks and onboard camera observations. This run used different controls from the straight comparison below.

At tick 1,356, the side view and onboard camera captured the same ford crossing. The inspector showed wet mud beneath all four tires, 0.119–0.122 m of freshwater at the wheels and 2.08 m/s forward speed. Three tires carried load at that instant. The first-person image was clear of the inspector and map. At tick 1,951 (16.26 s), all four tires were loaded on dry dirt and MCP reported `goal` for `reach_north_v1`. Repeating the final observation after capture left the tick and readings unchanged.

## Run it

From the repository root, run the first command for the desktop viewer or the second for a CPU-only drive. Omit `--robot rover_mk1` to repeat with procedural visuals. Use **V** to preview the onboard camera, **Sensors & axles** to display the sensor and hinge directions, and **Colliders** to show Rapier shapes.

```sh
cargo run --locked -- --world forest --seed 12345 --robot rover_mk1
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --robot rover_mk1 --steps 2400 --throttle 1 --diagnostics
cargo test --locked --no-default-features --test robot_import -- --nocapture
cargo test --locked --no-default-features --lib robotics::
cargo test --locked --features agent-viewer,mcp-client --bin rusty-engine mk1_
```

For a live drive, follow the [MCP instructions](../mcp/README.md#watch-a-live-drive), adding `--robot rover_mk1` to the viewer and `--straight` to the example controller. The attached relay uses the viewer's assembly. The standalone MCP server retains the original reference episode. No robot metadata or debug geometry was added to the driving observations.

## Import contract

1. Author the rig in metres. Apply scale, leave the four wheel origins at the axles, keep the motor housings on the chassis and use the named sensor Empties. See the [Blender source](../../tools/blender_rover.py) and [marker coordinates](../../assets/robots/rover_mk1/README.md#frame-checks). The Blender exporter maps right, forward and up to +X, −Z and +Y. The converter verifies three distinct marker lengths and composes each parent transform exactly once.
2. Place the binary GLB beside [robot.toml](../../assets/robots/rover_mk1/robot.toml). Use the engineering file for physical materials, box and rounded tire dimensions, motors and fixed-part mass inputs. Optional node extras `material_id` and `part_id` must agree with their engineering assignments. Shader names and decoration have no physical role.
3. After editing either source, run `cargo run --locked --no-default-features --example import_robot -- path/to/robot.toml`. The [converter](../../src/robotics/rig.rs) validates the assembly and emits a sibling [robot.resolved.json](../../assets/robots/rover_mk1/robot.resolved.json). Ship all three files. Both runners verify the SHA-256 of each source at load time. The CPU runner reads the GLB for its digest and uses the resolved transforms without decoding any render meshes. Blender and an external solver are unnecessary at runtime.
4. Use `--robot path/to/robot.toml` with the viewer or headless runner. In Rust use `Robot::load(path, &materials)` followed by `headless_app_with_robot(config, materials, robot)`. The assembly persists across resets. The [renderer](../../src/robotics/view.rs) reuses the same mesh assets and follows the rigid bodies through separate visual entities.
5. Schema 1 supports a centered box hull, four equally sized skid-steer wheels, level symmetric axles, and a centered, aligned IMU. It accepts a single named root and static indexed triangles with normals and flat PBR colors in an embedded buffer. Textures, skins, morph targets and animation tracks are outside this profile. Keep mounts and the assembly inside the stream's 32 m radius limit. The camera and LiDAR can have their own orientations. Blender details are visual only.

### Mass and validation

The explicit 88 kg hull override uses the reference box center and inertia. Each of four wheels weighs 6 kg. For a part-based experiment remove `hull.mass_override_kg` and recompile. The [mass calculation](../../src/robotics/mass.rs) then rotates each fixed part's tensor and applies the parallel-axis theorem at the combined center. Wheels always contribute through their own bodies. A 1.40 m aluminum tube with a 40 mm square section, 3 mm wall and 2,700 kg/m³ density weighs 1.67832 kg. Two rails plus the 84.64336 kg package give 88 kg with a higher center. Custom catalogs must provide a density for every geometry-derived material.

The [invalid export tests](../../src/robotics/tests.rs) mutate a copy of the actual binary fixture. They cover missing and duplicate mounts, mirrored wheel axes, coordinate conversion, conflicting assignments, stale inputs, impossible tube walls and invalid masses. A nested camera parent test checks both rotation and translation. Additional CLI checks rejected a renamed camera with `missing node Sensor_Camera`, a 26 mm wall with `parts[0].wall_m must be positive and leave an open bore`, and a changed torque with a stale definition hash before startup.

## Forest results

Forest v1, seed 12345, `reference_v1` material schema 1, robot schema 1, 120 Hz, two Rapier substeps per tick. Start from rest at XZ (0, 6) m facing −Z, with wheel contact height determined by the four tire patches. The [R02 tests](../../tests/robot_import.rs) read the bodies, hinges and motors back from Rapier.

| Trial | Expected | Observed |
| --- | --- | --- |
| Assembly | Five bodies, four independent +X hinges, 112 kg | 88 kg hull and four 6 kg wheels, 95 N·m per motor and −15 rad/s at full forward demand |
| Geometry | 0.32 m radius, 0.24 m width, 1.36 m track, 1.08 m wheelbase | All four anchors within 0.000001 m of the reference |
| Rest | Four loaded tires, speed below 0.01 m/s after 60 ticks | Passed |
| Known target | Noise disabled, ray 12 within 0.01 m of the fir surface | 10.1331 m expected and observed |
| Right pivot | Throttle 0, turn +0.5 for 120 ticks, translation below 0.1 m | +48.58° heading, XZ displacement (0.004, −0.009) m |
| Reverse right | Throttle −1, turn +0.5 for 120 ticks, rightward yaw and negative forward speed | +27.61° heading, XZ displacement (−0.415, 0.961) m |
| Ford | Straight from spawn, tick 1,308 | Four tires loaded, 0.135 m center depth and 2.136 m/s forward |
| Brake | 1,800 full-throttle ticks, then 120 neutral ticks, stop in under 1.5 m | Brake at XZ (0.0398, −53.1222) m, stopped in 0.907 m |
| Independent free drive | 2,400 full-throttle ticks, turn 0, within 0.001 m of the reference | XYZ (−0.0731, 3.7429, −73.6222) m |
| Camera | Local (0, 0.44, −0.65) m facing forward and 9° down | Mounted view passed within 0.00001 per component |

The brake route sampled every 12 ticks. A reset cleared motors and samples, then replay advanced in 12-tick batches. LiDAR sampled ticks 1, 13, …, 1,909 and IMU sampled through 1,920. Same-machine tolerances were 0.001 m position, 0.002 rad rotation, 0.005 m range, 0.01 m/s² acceleration and 0.005 rad/s angular rate. The [viewer replay](../../src/viewer/robot_tests.rs) also met these limits with meshes withheld through tick 120. Four more resets retained five independent visual roots, 27 shared mesh handles and 40 primitive instances, with no duplicated joints or sensor samples.

The [attached viewer tests](../../src/viewer/agent/tests.rs) exercised both configurations over local transport and compared each decision with the procedural episode. They cover the partial final action, pause, duplicate requests, repeated observations, takeover and inspector rows for wet mud. The camera capture path uses the same mount as the desktop preview. Colliders and sensor gizmos remain on the operator layer.

## Timing and reproducibility

The [benchmark](../../examples/material_bench.rs) ran three fresh 2,400-tick drives per build in sequence. Each measured update includes streaming, both physics substeps and sensors. The measurement excludes initialization, model conversion, rendering and benchmark queries. It gives headless throughput on one machine. Small timing differences can reflect scheduling noise.

| Build | Median | 95th percentile | Maximum | Over 1/120 s | Ticks/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Phase 1 reference | 364.083 µs | 558.208 µs | 3.282 ms | 0 / 7,200 | 2,548.0 |
| Phase 2 procedural | 362.500 µs | 558.833 µs | 3.228 ms | 0 / 7,200 | 2,551.8 |
| Phase 2 imported | 359.000 µs | 559.125 µs | 1.767 ms | 0 / 7,200 | 2,573.9 |

Each run peaked at five awake dynamic bodies and 37 colliders. All three have zero changed world objects and zero retained damage-log bytes. The baseline executable was built from the [Phase 1 tree](phase-1.md) before the importer changes. Reproduce the current comparisons with these commands.

```sh
cargo run --locked --no-default-features --example material_bench
cargo run --locked --no-default-features --example material_bench -- assets/robots/rover_mk1/robot.toml
```

Source base `0048bd50587a4762de48946e2324af1bcec9848e7c56439a3ade3d8999355b82` plus the Phase 1 and Phase 2 working tree. macOS arm64, Apple M4 Max, Rust 1.100.1, Bevy 0.20.1, bevy_rapier3d 0.37.0 and Rapier 0.36.1. Cargo dev/test profiles with locked dependencies. Blender 5.3.0 exported the GLB. Reopening the editable Blender scene and exporting it again produced the same GLB digest. Other platforms remain untested.

| Input | SHA-256 |
| --- | --- |
| [Editable Blender scene](../../assets/robots/rover_mk1/rover.blend) | `cc8925696badefc06947195d511438d240667ec7535bc2e4492210981c3e44eb` |
| Robot definition | `4fbe31c6b9ada229b5365784227c17b816c32cfe54424d1e9c11bbce61734187` |
| GLB | `08d94bfb7b5c0fd186516ad3241ef4225a95aaa1530aebd76de60696db16bd65` |
| Resolved rig | `81ba0d9014065a3ec867a0255d746c4d416ce88c6006bb19bdff1e7e8c3ce0ba` |
| Material catalog including solid densities | `78e0cee2a639122fb1bfa1c635cbe125fb2f396f2d941cb8493923d7440569da` |

The [release matrix](../../MATERIALS_AND_DAMAGE_ROADMAP.md#release-checks) passed with the default viewer (74 tests), headless (62), headless with MCP (75), and `agent-viewer,mcp-client` including all targets (100). These groups overlap. Formatting, Clippy with warnings denied and the whitespace check passed.
