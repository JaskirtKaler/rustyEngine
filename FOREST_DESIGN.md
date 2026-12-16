# Earth · temperate forest

The [driving guide](README.md#drive-the-forest-route) uses seed 12345 and generator v1. The original test track remains the default. The [independent review](critic_report.md) records the decisions that shaped this implementation.

## What owns the world

The two consumers of [WorldConfig](src/world.rs) share a definition and a pure source. Neither consumer needs the other one's resident tiles. This lets a paused camera fly away while the rover retains its contact geometry and scan targets.

| Responsibility | Owner | Lifetime |
| --- | --- | --- |
| Environment, seed, generator version and optional inclusive bounds | WorldConfig resource | Choose the environment at startup. A seed or version change within a forest resets the episode. |
| Ground, surface water and obstacle descriptions | WorldConfig::chunk and [forest generator](src/world/forest.rs) | One request per absolute address. Unavailable addresses return None and are filtered from both request sets. |
| Fixed geometry | [PhysicsChunks](src/plugins/streaming.rs) | Each coordinate owns one GroundChunk and at most one ObstacleBatch. Eviction despawns both. |
| Draw geometry | [VisualChunks](src/plugins/forest_view.rs) | Each coordinate owns terrain, optional props, optional water and any outgoing opaque batches. Eviction removes mesh IDs and entities. Three shared material handles persist. |
| Scan and map | [Sensors](src/plugins/sensors.rs) and [inspector map](src/plugins/ui/forest_map.rs) | The map reads loaded ground and the last sampled beams. The inspector queries the same bed and water as the loads. |

A request passes through generation and mesh or collider construction synchronously. It becomes active at the ECS command flush. Retirement drops its owned resources. The next pass derives missing coordinates again from the latest pose. There are no outstanding tasks, queued results or historical tile cache. Pending in the viewer counts requests beyond the current upload budget.

## Why separate synchronous streams

One camera-driven set could evict the support under a wheel. Prebuilding a finite scene would make startup and memory costs grow with travel range. Background physics jobs would need a deterministic insert order, cancellation and a way to finish late jobs before each fixed step. Synchronous generation costs CPU time on the requesting tick but guarantees coverage for this rover. Only visual work can wait for another display frame. The measured runs below support keeping this simpler path for now.

## Generation contract

- One unit is a metre. Signed XZ chunk indices use floor division by 32. The minimum edge belongs to the chunk, the maximum edge belongs to the next. Ground samples include both ends for adjacency. A tile has 33 × 33 samples, X major with contiguous Z. An extra one-metre halo supplies identical central-difference shading normals along shared edges.
- Generator v1 computes absolute lattice coordinates in i64 and smooth value noise in f64. The SplitMix64 permutation in [world.rs](src/world.rs) uses explicit wrapping arithmetic. The key is `mix(seed ^ mix(version))`. Sites use `mix(mix((key ^ tag) ^ x) ^ z)` with signed coordinates cast to u64. The top 24 bits yield a fraction in [0, 1). Tags 1 and 2 drive the hills, 3 and 4 the channel and lake, 5 obstacle identity and 6 stand density. The independent grass and tint stream mixes the same key with a separate salt and absolute vertex coordinates.
- A 4 m cell owns at most one solid object, so a tile has at most 64. The cell hash is the object's stable ID. Its center determines ownership even when the trunk crosses an edge. Positions use local XZ offsets with absolute bed elevation. Rocky ground, moisture, canopy density, slope and protected paths determine placement. The ford, dry clearing, main trail, spur and tall fir are deliberate navigation anchors across seeds.
- Every physical cell uses the diagonal from (0,1) to (1,0). Surface probes interpolate the supporting triangle, take its face normal and classify the nearest material. Wet beds keep mud friction. The stream descends east into a level lake. A clipped triangle surface describes water wherever its height exceeds the bed. Each wheel uses local depth for drag and each of four hull probes uses it for drag and buoyancy. There is no water collider or fluid solver.
- The generated hills and vegetation continue beyond the regional river and lake. No authored map edge limits traversal. Shared sample tests reach coordinates near ±32 km. Analytic bed and Rapier ray checks reach approximately ±8.2 km with height error under 0.1 mm at the tested points. These are sampled checks. Full rover dynamics at those distances remain unverified. A future floating origin should keep absolute integer addresses and shift all physics, sensor and render poses together between fixed ticks.

## Detailed Implementation Plan

The implemented schedule lives in [CoreSimPlugin](src/lib.rs).

1. Startup requests the spawn square. PostStartup synchronizes the static colliders before spawning the chassis and four wheels. In First, source changes and reset are processed before the clock, even when paused. Reset keeps matching static spawn data, discards the rest and increments the visual epoch. It clears the old Rapier contact and handle history, registers static geometry again and spawns the rover. The camera returns to its starting orbit before visual tile selection. A changed source invalidates all previous tiles. For an unchanged forest, a reset reuses settled static meshes only when their detail matches a fresh selection at the reset camera. Pending fades and tiles retained solely by hysteresis are retired. Phase 4 must also invalidate edited tiles.
2. Every FixedUpdate requests the square within 36 m of the scanner in each horizontal axis. The 30 m fan gets 2 m for hull, wheels and mount rotation, 2 m for objects reaching over an edge (maximum radius 1.05 m) and 2 m for motion during a tick. Nominal free wheel speed is 4.8 m/s, or 0.04 m per tick. The full square covers corners and immediate reversals. Between-tick pose edits are reconciled at the new pose. Arbitrary within-tick displacements beyond the allowance are outside the model.
3. Required addresses come first, followed by a half-second velocity prediction capped at 6 m. Distance to footprint and signed coordinate break ties. Keep tiles touching the 48 m square radius. At most four addresses per axis intersect that 96 m span under floor ownership. The live bound is 16 tiles, 32 static colliders and the five rover colliders. Standalone static colliders avoid queued mass updates for retired bodies.
4. Deferred physics commands apply before SimSet::Loads. Rapier synchronizes, advances two 1/240 s substeps and writes back. SimSet::Sense samples due sensors, then the episode counter advances. This repeats for every fixed tick regardless of display batching.
5. Update moves the orbit camera before VisualStream. Each frame prioritizes nearby tiles and adds a 16 m penalty behind the camera. The upload budget is four new or replacement tiles, at most 12 new mesh assets. The old opaque batches fade over eight frames using Bevy's complementary VisibilityRange dithering. A replacement during a fade retires the oldest pair. Water has the same geometry at all levels.

## Viewer tuning and bounds

| Setting | Default | Effect |
| --- | --- | --- |
| Full detail | 25 m | 1 m ground grid, individual trunks, crowns, boulders and grass |
| Medium | 75 m | 4 m interior fans and simpler vegetation |
| Draw distance | 200 m | 8 m interior fans, distant silhouettes and no far shadow casting |
| Transition margin | 6 m | Retain finer detail and delay eviction during small reversals |

The inspector controls the first three values in metres. Distances use the nearest point of each tile footprint. All [mesh levels](src/plugins/forest_mesh.rs) keep one-metre segments around each fan, including the chunk perimeter. Wet and steep patches retain the full grid. Fog begins at 42% of draw distance and reaches the sky color at the limit.

At the maximum distance of 250 m the retained radius is 256 m. The enclosing square spans at most 17 × 17 tiles, or 289. At the 200 m default the conservative bound is 14 × 14. Each address owns at most three current meshes. At most 4 × 8 outgoing pairs add 64 meshes during transitions. These are logical residency limits after an update. Renderer buffers, transient allocations and OS memory require independent profiling.

## Rendering regression at the river

The first visual stream changed VisibilityRange without telling Bevy to reselect the material shader. An incoming tile could finish its fade and lose its range while keeping a shader that discarded the entire surface. Its entities, terrain, sensor targets and map symbols remained present. [VisualTile::fade](src/plugins/forest_view.rs) now marks Mesh3d changed when an existing mesh enters or leaves a fade. Eight fixed pairs of ranges also bound the set of values retained by the renderer.

The regression test uses Bevy's material specialization change list to check cached shader choices across the reported XZ positions (3.85, −46.70) and (2.40, −58.09). It failed on the original code and passed after the fix. A separate CPU preview of a straight drive modeled the shader's invalid-range discard. At tick 1300 in the ford the stale count went from 48 to zero. At tick 1960 beyond the ford it went from 72 to zero. These counts cover installed mesh entities and do not measure GPU draw calls.

## Verification on this checkout

Run the [standard checks](README.md#system-verification) and the following measurements with the locked dependencies.

```sh
cargo test --locked --no-default-features --test forest -- --nocapture --test-threads=1
cargo test --locked --no-default-features --test surfaces -- --nocapture
cargo test --locked --lib ford_tiles
cargo test --locked --bin rusty-engine reset_recenters
cargo test --locked --bin rusty-engine forest_camera -- --nocapture
cargo run --locked -- --headless --world forest --seed 12345 --steps 2400 --throttle 1 --diagnostics
```

Local observations from optimized development and test builds with Rust 1.100.1 on macOS follow. Durations are single-run maxima and vary with scheduling.

| Exercise | Measured result |
| --- | --- |
| 2,400 full-throttle ticks | All wheels crossed the Z = −32 seam and the ford. Final XYZ (−0.0731, 3.7429, −73.6222) m. LiDAR 15.126 to 30 m. Longest full update in the timed driving test was 3.51 ms. |
| Powered revisit | Continued to Z = −116.11 m. The landmark tile left the active set. Reversed back to (−1.14, 2.92, 6.04) m and recovered identical tile data. |
| Two 1 km out-and-back trips in 40 m pose jumps | 4 km scripted, peak 16 tiles and 32 static colliders. Worst tile generation 0.094 ms, reconciliation 0.943 ms, full jump update 1.35 ms. Corner oscillation generated no further tiles. Repeated paused resets reused the spawn set. |
| Camera offset of 700 m and draw distances 80, 200 and 250 m | Peak 229 visual tiles and 460 unique forest meshes. Longest CPU visual streaming pass 0.945 ms. The test checks actual mesh assets and entities, transition cleanup and paused seed changes. |
| Viewer against headless | 200 frames alternating 4, 12 and 20 fixed ticks against a one-tick reference. At each comparison the position error stayed below 1 mm, rotation below 0.002 rad and each range error below 5 mm. |
| Reset and replay | The viewer test clicks Reset episode while running and paused with a displaced camera and W held. The physical replay compares pose and scan once per second on two 2,400-tick drives separated by reset. |

The [surface comparison](tests/surfaces.rs) lets the rover settle for half a second, then runs one second of full throttle from rest. The wheel patches have no slope along the direction of travel. The wet test drives along the channel at about 11.5 cm mean wheel depth to avoid including bank slope in the result.

| Surface | Travel in one second | Final speed |
| --- | ---: | ---: |
| Dirt | 2.298 m | 3.861 m/s |
| Grass | 2.073 m | 3.570 m/s |
| Submerged mud | 0.820 m | 1.347 m/s |
| Same submerged mud with water drag disabled | 0.912 m | 1.631 m/s |

Mud grip and soil damping still apply with water drag disabled. The difference between the last two rows isolates drag in this setup. The dry and wet runs use the existing coefficients, which still need calibration against a physical rover.

No full update measured in those timed driving and jump loops exceeded the 8.33 ms tick interval. The stream timer includes source and collider construction and queuing ECS commands. It excludes command application and Rapier. The viewer timer excludes GPU work. The display-free tests exercised egui, camera movement and mesh construction. The native launcher reached Bevy but found no GPU in this session. Lighting, dither appearance, frame pacing, native input and GPU memory still need a graphics-capable run.

## Driving trials

Run `cargo test --locked --no-default-features --test terrain_driving -- --nocapture` to reproduce the [forest maneuvers](tests/terrain_driving.rs) on seed 12345. All four wheels point straight ahead, so the tires must slide sideways during a turn. Small differences in wheel speed used to produce too little torque to start that slide. The controller now measures yaw and adjusts each side's speed target on every physics tick.

| Maneuver | Local result |
| --- | --- |
| Start on dirt, full throttle, steer right for 1.5 s | Quarter, half and full steering changed heading by 19.5°, 44.8° and 84.7°. |
| Take the east spur from spawn | Start the right turn near Z = −8.75 m. Releasing at 082° took 2.32 s. After three more seconds of throttle, heading was 90.76° and the rover was 0.52 m from the centerline. |
| Start on a 16% dirt incline | Two seconds of neutral input gave 0.018 m of drift. In a separate powered run, a 0.25 s half-steer correction yielded a 9° heading change and 0.75 m elevation gain in two seconds. |
| Release throttle while climbing the far bank at 3.90 m/s | The rover moved 0.91 m in the first second and drifted 0.015 m in the next two seconds. |
| Steer right one second while crossing the ford | Forward speed was 0.64 m/s at 0.12 m water depth. Three wheels carried contact load at the end of the turn. |

The level hull bottom sits 0.36 m above the bed. In the default freshwater model, supporting 112 kg requires about 0.069 m of submerged hull height over its 1.04 × 1.56 m footprint. That puts the level-ground flotation estimate near 0.43 m of water. Slope, hull tilt and vertical motion affect when each tire lifts off. The dashboard counts wheels carrying a vertical contact impulse. A floating rover has no propeller and cannot drive itself to shore.

## Extension points

The source accepts optional inclusive ChunkBounds. Outside those bounds, chunk requests return None and streaming skips the coordinate. An authored source must also supply its own surface probes and a boundary policy for driving and sensing. Current forest probes evaluate the procedural field. There is no finite-map loader. Future persistence can use (seed, version, coordinate, object ID) to apply saved edits consistently before creating visuals and colliders. Rocks, trees and ground are currently static.
