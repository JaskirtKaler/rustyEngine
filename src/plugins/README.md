# Simulation plugins

## Overview

The course, rover, force models and sensors share one Bevy world. Each plugin with visuals has a separate viewer plugin. A headless episode needs only the simulation plugins.

## Interface

| Owner | What to use |
| --- | --- |
| `TerrainPlugin` | Installs the selected ground. Use `WorldConfig::sample(x, z)` for either environment and `SimConfig::surface(sample.material)` for grip. The original `surface_at` and `ground_at` apply only to the track. [World source](../world.rs) |
| `PhysicsChunks` | Index of signed coordinates to static entities. Each `GroundChunk` stores a heightfield and its source data. One optional `ObstacleBatch` per coordinate holds all cylinders and spheres in one compound collider. [Physical streaming](./streaming.rs) |
| `VisualChunks` | Camera residency, mesh asset IDs, detail transitions, upload and timing counters. `ViewSettings` controls distances, map and diagnostics. [Viewer streaming](./forest_view.rs) |
| `RobotPlugin` | Write normalized `DriveInput { throttle, turn }`. Query `DriveTelemetry` on the `Rover` for forward speed, rightward yaw rate, grade, depth and loaded tire count. The side and longitudinal coordinate of each `Wheel` identify its corner. [robot.rs:DriveInput] [robot.rs:DriveTelemetry] [robot.rs:Wheel] |
| `RoboticsPhysicsPlugin` | Computes contact friction, ground resistance, buoyancy, water drag and air drag from the local surface, vehicle pose and velocity. [physics_modules.rs:wheel_loads] [physics_modules.rs:hull_force] |
| `SensorsPlugin` | Read `LidarScan.distances`, `LidarScan::min_max()` and `ImuReading` from resources. [sensors.rs:LidarScan] [sensors.rs:min_max] [sensors.rs:ImuReading] |
| Viewer | `TerrainViewPlugin`, `RobotViewPlugin`, `SensorViewPlugin` and `InspectorUiPlugin` add meshes, input, gizmos and the panel. [terrain.rs:TerrainViewPlugin] [robot.rs:RobotViewPlugin] [sensors.rs:SensorViewPlugin] [ui.rs:InspectorUiPlugin] |

## Invariants

- On the track the ramp descends 0.70 m over 4 m, beginning at Z = −5 m. Water has a level of Y = 0 m. In the forest the bed and local water height use the same triangle diagonal as the collider. The generated water mesh clips each wet triangle at the shoreline. Only the bed is solid. [Generator](../world/forest.rs) · [Mesh construction](./forest_mesh.rs)
- Steering, terrain loads and LiDAR use the rover's physical stream. Display meshes use a separate camera stream. Ground and foliage batches reuse eight complementary dither pairs. At each switch between dithered and solid rendering the mesh must be marked changed so Bevy refreshes its material pipeline. Unique mesh assets and their entities retire together. Three shared materials live with the viewer. See [budgets and invariants](../../FOREST_DESIGN.md).
- One chassis and four wheels form five independent bodies with X-axis hinges. Positive throttle drives toward local −Z. Positive turn rotates the nose right even when reversing. Each motor has a 95 N·m torque limit and a 15 rad/s free speed. [robot.rs:spawn_robot] [robot.rs:target_speed] [robot.rs:drive_motors]
- The controller ramps steering on the fixed clock. It uses forward speed and chassis yaw to set the difference between left and right wheel targets. Straight driving retains the original motor gain. Neutral commands brake the wheels with a higher gain. All modes rely on Rapier tire contact for traction. Reset replaces the steering state with the chassis. [robot.rs:Steering] [robot.rs:drive_motors]
- After writeback, `DriveTelemetry` measures speed in m/s and yaw in rad/s. Grade is rise over run in the heading direction. Grade and water depth come from the terrain under the chassis centre. Loaded tire count uses vertical solver impulses, counting a tire once even when it spans adjacent tiles. [robot.rs:measure_drive]
- Motors and forces update before Rapier synchronization. Friction transitions from static to sliding over 0.5 m/s of slip. Rolling resistance estimates equal wheel loads. Mud adds linear damping. Hull buoyancy uses four vertical columns and assumes modest pitch and roll. [physics_modules.rs:RoboticsPhysicsPlugin] [physics_modules.rs:slip_fraction] [physics_modules.rs:wheel_loads] [physics_modules.rs:hull_force]
- Sensors sample after writeback, before the completed tick counter advances. Both `sample_tick` fields start at `None`. The first sample records completed tick 1. With default periods LiDAR then records ticks 13, 25 and so on, even when all beams drop out. The IMU samples every tick and reports body-frame specific force and angular rate. The two noise streams use separate per-tick seeds. [sensors.rs:sample_lidar] [sensors.rs:sample_imu]
- The 16 rays cover 180° from left to right. They ignore the rover, its wheels and sensor colliders. A miss gives 30 m. A dropped sample gives `None` and contributes nothing to the range extrema. [robot.rs:LIDAR_MOUNT] [sensors.rs:direction] [sensors.rs:sample_lidar] [sensors.rs:min_max]

## Side effects

- The track alone creates perimeter rails and four box landmarks. The forest creates a dry clearing and uses ground-relative spawn height for all five bodies. Each tick updates joint targets, friction, forces, impulses and any sensors due to sample. [terrain.rs:spawn_course] [robot.rs:spawn_robot] [robot.rs:drive_motors] [physics_modules.rs:wheel_loads] [physics_modules.rs:hull_loads] [sensors.rs:SensorsPlugin]
- The [overhead map](./ui/forest_map.rs) uses existing physical samples and the last sensor pose. Camera panning can take the orange circle outside its footprint. The map never generates tiles or casts rays.
- WASD writes `DriveInput` before fixed updates. Either Shift key halves the steering command. Keyboard focus in the inspector releases the drive command. The viewer copies the physics poses to separate mesh hierarchies. The panel edits playback and environment resources. Debug mode draws cyan rays, green contact normals and orange force vectors. [robot.rs:read_keyboard] [robot.rs:sync_visuals] [ui.rs:inspector] [sensors.rs:draw_sensors]
- **V** switches the operator between orbit and the [mounted view](../viewer/first_person.rs). It hides the map in the mounted view. The operator camera owns egui and sees layers 0 and 1. The independent MCP camera sees only layer 0, excluding debug gizmos. Visual streaming covers both cameras with one upload budget and uses the finer detail in overlaps.
- The [agent panel](./ui/agent_panel.rs) appears only with an explicit viewer endpoint. Approved control disables keyboard driving, playback and environment edits. The user retains camera controls and can revoke access with **Esc**. Held drive keys stay inactive until released. [Capture](../viewer/capture.rs) waits for zero uploads, queued chunks and fades before requesting the selected image.
- Optional props load scene zero from a glTF file only in the viewer. To add a prop, spawn `PropVisual("props/rock.glb")`, a transform, `RigidBody::Fixed` and a primitive collider together. Store the model under `assets/props/`. The collider remains part of the headless course. [terrain.rs:PropVisual] [terrain.rs:attach_props]

## Verification

Run `cargo test --locked --lib` for terrain, dynamics and sensor checks. Use `cargo test --locked --test episodes` for track rollouts and `cargo test --locked --test forest -- --nocapture` for forest replay and residency checks.
