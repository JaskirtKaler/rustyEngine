# RustyEngine handoff — a streaming Earth forest

Work in the existing RustyEngine checkout as a Rust, Bevy ECS and simulation engineer. Design, implement and verify a first playable forest environment for the rover. Start with a short assessment of the current code and your proposed system order, then carry the work through to a runnable result. Keep the working test track available.

## What I want to experience

I want to load Earth, choose a temperate forest and drive out of a clearing into rolling hills and shallow valleys. There should be dense stands of trees, open ground, scattered boulders, muddy banks and a stream that leads to a lake. From a ridge I should recognize the distant tree line and shoreline. As I approach, I should see individual trunks, stones and finer terrain. The rover should be able to find a shallow crossing or follow a dry route.

I should be able to keep driving without reaching an authored map edge. Generate new terrain ahead, free distant chunks in every direction, and recreate the same landmarks when I come back, even after a fresh launch with the same seed. Eventually I want large finite maps to use this same streaming and rendering machinery.

**The central rule is that moving the camera or changing graphics settings must never change the rover's physical world or sensor results.** The same scenario must also run without a window or GPU.

## Inspect the project first

- Read the root README, `src/README.md`, `src/plugins/README.md`, `Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/sim_state.rs`, the relevant plugins and `tests/episodes.rs`. Check current Git status. The local simulator files were untracked when this prompt was written. Preserve that work and build on it.
- Use Graphify for design context if this repository is indexed. Check the indexed revision against the checkout and inspect uncommitted files directly. If the graph is unavailable, proceed from the local files. Do not assume a fresh clone contains this simulator.
- Stress-test the plan against seams, replay, memory growth and sensor coverage. Use the Elephant-Goldfish Model for an independent design review if available and authorized. Identify any review you actually performed and any unresolved risks.
- Respect the pinned dependencies and current plugin boundaries. The current simulator uses Bevy 0.20.1 and Rapier 0.37.0. It has a 120 Hz fixed step, two physics substeps, a 16-ray LiDAR with 30 m range and separate viewer and headless paths. Confirm these details against the checkout.

## Scope and defaults

The first release needs one procedurally generated Earth biome, continuous traversal, reproducible revisits, bounded active data and distance-based rendering. Preserve the current course as the default so existing commands and tests continue to work.

Treat the following as proposed defaults. Adjust numeric settings based on measurements and explain any changes.

- Use 32 m square chunks in the XZ plane, metres as world units and Y up. Use a configurable seed and an explicit generator version.
- Allow both runners to select the environment and seed before startup, for example with `--world forest --seed 12345`. Keep `headless_app()` working and provide a configurable library entry point. Report the selected seed and version so a run can be reproduced.
- Assume a static generated landscape for this milestone. Persistence of moved rocks, tire tracks, fallen trees and terrain edits is undecided. Give generated objects stable identities so a later system could apply saved changes on top of the generated world. Leave save files and dynamic world editing for a later decision.
- Defer additional planets, biomes, a map editor, a full fluid simulation and a production authored-map loader. Keep a clear way to supply finite data and explicit map bounds later.

## Design the ECS around data ownership

Use the following as a starting point. Adapt names and plugin boundaries to the code. Avoid adding a plugin or entity for every small feature.

| Owner | Responsibility |
| --- | --- |
| World configuration resource | Environment, seed, generator version, chunk scale and optional bounds |
| Streaming resources | Coordinate-to-entity index, desired chunks, pending jobs, budgets and eviction margin |
| Chunk entity | Signed coordinate, lifecycle state, terrain samples or a handle to them, and ownership of associated assets and entities |
| Simulation systems | Required terrain, surface queries, fixed colliders, water, forces and sensor coverage |
| Viewer systems | Camera visibility, render distance, mesh resolution, vegetation batches, shadows and transitions |

Keep a narrow interface between the chunk source and the consumer. The source takes a world definition and absolute chunk coordinate and returns data independent of Bevy rendering. A future finite source should be able to report an out-of-bounds coordinate without triggering endless generation retries. Reuse the existing test track through the simplest compatible path.

Use an explicit lifecycle such as requested → generating → ready → active → retiring. Track physics and visual residency separately. A chunk may have simulation data with no visible mesh or a distant visual with no active physics. Deduplicate requests and give every mesh, collider, task and child entity a clear owner and cleanup path.

## Generate one connected landscape

1. Use signed integer chunk coordinates and local offsets. Handle negative positions with floor or Euclidean division. For a 32 m chunk, X = −0.01 m belongs to chunk −1 and X = 32 m belongs to chunk 1. Keep absolute generation coordinates separate from local floating-point transforms. Document tested precision limits and the path to a floating origin.
2. Derive repeatable random streams from a stable, specified mix of world seed, version, absolute coordinates and feature type. Keep cosmetic scatter independent from obstacle placement. Never use frame timing, load order, ECS entity IDs or task completion order as random inputs.
3. Sample broad hills and valleys in continuous world coordinates. Share edge samples and use neighboring samples for consistent normals. Make neighboring meshes meet even when their resolutions differ. Match terrain queries to the collision surface between sample points.
4. Plan connected water features across chunk boundaries. A deterministic regional stream path descending into a lake is sufficient. Carve the bed and banks, keep the lake surface level, and handle changes in river elevation. The existing track has a single water level. Extend queries to distinguish local bed height, ground normal, ground material and optional water height. Use them consistently for wheel grip, buoyancy, drag, the inspector and rendering. Water should have a solid bed and a non-solid surface.
5. Distribute trees, rocks, grass and clearings using slope, moisture and distance to water. Assign each border object one owner. Keep the spawn area dry, stable, clear of obstacles and connected to a drivable route. Spawn the chassis and all four wheels relative to the ground. Prevent test-track rails and landmarks from leaking into the forest.

## Stream safely and render efficiently

- Compute the simulation area from the rover and sensor origin. Include wheel and hull extents, all reachable LiDAR targets, obstacles extending across chunk edges and a margin for movement and loading time. A rover one metre from a border already needs the adjacent chunk for a 30 m scan. Handle diagonal corners and sudden reversals too.
- Make the required static geometry available before the rover spawns and before any fixed tick that needs it. Integrate changes before force sampling and Rapier synchronization. Preserve sensor sampling after writeback. Several fixed ticks may run in a single display frame. Keep headless execution independent of viewer updates and wall-clock delays.
- Prioritize required chunks, then nearby chunks and predicted travel direction. Retain an outer margin before eviction to avoid repeatedly loading the same border. Bound in-flight work, completed results, cached data and per-frame visual uploads. Discard stale results after reset, seed changes or eviction. Release unique assets and reuse shared ones.
- Establish a deterministic synchronous path first. If generation causes stalls, use Bevy's task pools for pure generation work and apply results through ECS at defined boundaries. Keep physics insertion order stable. Provide a reliable fallback for missed deadlines, such as completing required data synchronously. Never advance over missing ground, report a false LiDAR miss or silently lose a requested headless tick.
- Start visual experiments with full detail inside 25 m, simplified vegetation and terrain to 75 m, distant silhouettes and coarse terrain to 200 m, then fog and culling. Keep these distances tunable. Reuse low-poly meshes and materials, batch cosmetic foliage, simplify distant shadows and avoid visible cracks or abrupt switching. Keep obstacles that affect sensors or motion physically consistent at every visual detail level.
- Add lightweight diagnostics for active chunks, pending jobs, collider counts, visual detail levels and generation time. Use them to check whether unloading actually releases resources. Keep diagnostics optional and graphics dependencies behind the viewer feature.

## Demonstrate that it works

Build in testable increments. First prove deterministic adjacent terrain and safe spawn, then stream physical terrain and obstacles, then add visual detail and measure performance. Include these checks in the finished work.

1. **Revisit and replay.** Generate A, leave until A is actually evicted, and return. Compare canonical terrain, water and object data against the original and a fresh run. Repeat with shuffled generation order and a different seed. Compare stable data independently of runtime entity and asset IDs.
2. **Boundaries.** Test positive and negative coordinates, corners, neighboring heights and normals, mismatched visual detail, river continuity, unique prop ownership and wheel travel across a seam. Include a known obstacle across a boundary and verify the LiDAR hit.
3. **Simulation independence.** Replay the same seed and controls headlessly and with viewer systems. Pan or zoom the camera away, change visual distance and vary fixed-tick batching. Compare trajectories and scans using the project's established tolerances. Keep the existing pause, single-step, reset and test-track tests passing.
4. **Long travel.** Exercise repeated forward travel, reversal, boundary oscillation and a reset far from spawn. Verify bounded resident data and no stale colliders, orphaned tasks or duplicate obstacles. Report measured peak counts, test distance and any observed stalls. Separate measurements from estimates.
5. **Usable example.** Supply a tested seed and directions or coordinates for a river crossing, a lake and a recognizable landmark. Explain how to drive away and return to verify regeneration visually.

Run the existing checks and exercise the new CLI. If you change flag spelling, update the examples.

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 2400 --throttle 1
cargo run --locked -- --world forest --seed 12345
```

Update the relevant READMEs with the ECS ownership model, system ordering, generation rules, tuning settings, limitations and reproduction commands. Finish with a concise summary of changed files, tests and measurements, any checks you could not run, and what remains for future finite maps or persistent world edits. Report actual verification results and call out any untested visual behavior.
