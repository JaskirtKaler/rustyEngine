# Phase 3.5 — Privacy and reset measurements

**15 December 2026** · [Roadmap](../../MATERIALS_AND_DAMAGE_ROADMAP.md#phase-35--privacy-and-long-runs) · Forest v1 · Seed 12345 · Blender MK1

## What changed

The [Rapier integration](../../src/damage/substeps.rs) now registers all three physics message types before installing Rapier. Version 0.37.0 inserted buffers that Bevy 0.20.1 did not rotate. Readers advanced their cursors while the backing storage kept old entries, including across physics backend replacement. The fix uses Bevy's normal reader window. It adds no manual queue clearing during a physics step.

Two [regressions](../../tests/damage.rs) failed on the previous code and passed with the registrations. One reads fresh mass changes and checks retirement over 32 damaged episodes. The other enables collision and contact-force notifications on the tires and verifies delivery and expiry after disabling them. The stock landing produces no optional notifications. The estimates below count mass changes only.

## Reset workload

The [soak example](../../examples/reset_soak.rs) reuses one app. Each short episode drops the MK1 for four 120 Hz ticks with two physics substeps per tick, then requests one reset frame. The synthetic mount fails on tick 3 and detaches on tick 4. The longer control uses the regular [corner drop](../../assets/damage/d03-corner.json) for 100 ticks. Both use zero throttle and turn.

```sh
cargo run --locked --no-default-features --example reset_soak -- 2000
cargo run --locked --no-default-features --example reset_soak -- 10000
cargo run --locked --no-default-features --example reset_soak -- 500 corner
```

Sample immediately before reset. Assert stable live entity, collider, body, joint and damage record counts. On reset check tick zero, cleared histories and no detached components. The process exits with an error if a stale physics message survives at any boundary. The baseline fails this final assertion after printing its samples.

The comparison uses two builds of the Phase 3 simulation from the same working tree based on `0048bd5`. Only queue registration differs. To reproduce the old build in a disposable copy, remove the three `add_message` calls immediately before the Rapier plugin and leave the rest of the plugin chain intact. Use the same example, toolchain, Cargo profile and machine for both builds. Keep the active simulation on the fixed version.

## Measured results

Tested on arm64 macOS, Apple M4 Max, Rust 1.100.1, locked dependencies and the repository's optimized development profile. The [memory samples](d035-memory.csv) use the same observation points across queue builds. The archive checks use the complete Phase 3.5 implementation.

| At episode 10,000 | Original | Registered | Reduction |
| --- | ---: | ---: | ---: |
| Stale mass messages | 100,000 | 0 | 100,000 |
| Estimated occupied entries | 1,600,000 B | 0 B | 1.53 MiB |
| Process live heap | 5,991,328 B | 3,910,896 B | 1.98 MiB |
| Resident process memory | 24,576,000 B | 23,199,744 B | 1.31 MiB |
| Live entities / colliders / bodies / joints | 65 / 29 / 5 / 3 | 65 / 29 / 5 / 3 | Unchanged |
| Descriptors in sampled slots | 3 | 3 | Unchanged |

Ten stale messages per short episode meant **160 bytes of occupied entries per reset**. If that same rate continued to one million episodes, the old build would retain about 153 MiB of entries before spare capacity. This is an extrapolation for the short fixture. The step up in original heap usage between episodes 6,000 and 7,000 is consistent with a growing backing buffer. The measured heap difference includes allocator effects and unrelated process allocations.

The extracted package passed a separate 2,000-cycle short test and 500 full corner drops. Each long landing had 66 live entities, 30 colliders, five bodies, three joints, five impact records and two transitions. All three queues were empty at every checked boundary. The release binary reproduced the [180-tick report](d03-landing.json) byte for byte. The wheel failed at tick 77 and detached at tick 78. A 2,400-tick full-throttle crossing with the normal drive preset had zero impacts and kept all four wheels. The rebuilt local MCP example reached the goal at tick 1,921.

### CPU cycles

After compilation and live driving ended, seven [paired trials](d035-cpu.csv) each ran 2,000 short episodes per build. Each process started fresh. The order alternated between pairs. The longer memory run overlapped compilation, so its timing is excluded.

| Per 2,000 episodes | Original median | Registered median |
| --- | ---: | ---: |
| Stale messages | 20,000 | 0 |
| Live heap | 4,394,336 B | 3,863,136 B |
| Process cycles | 35.089 billion | 35.066 billion |
| Instructions | 42.650 billion | 42.614 billion |
| Elapsed | 4.275 s | 4.250 s |

The difference between the two cycle medians is 0.07%. Comparing each matched pair gave a median **0.86% increase** in cycles, ranging from 2.71% fewer to 5.03% more. The two calculations differ because the middle runs in each column come from different pairs. There is **no reliable CPU cycle saving** to budget. The fixed build used less live heap in every pair, with a median reduction of 556,144 bytes (0.53 MiB). Retiring old records bounds storage even when readers already skip consumed entries.

## How to read the measurements

- **Occupied queue bytes** estimate the space for a Bevy message ID and one mass message, 16 bytes per entry here. Reserved capacity can exceed occupancy. Two small rotating buffers can remain allocated after their lengths reach zero.
- **Live bytes** come from macOS malloc statistics across the process. **RSS** includes resident pages from code, caches and other allocations. An allocator can retain freed pages for reuse. The two measures overlap and must never be added together.
- **Cycles and instructions** are process counters from macOS `proc_pid_rusage` sampled between startup and the last pre-reset observation. Wall time includes other scheduling effects. The last reset is checked after the last timing sample. The descriptor count checks slots 0–1023. On Linux the example samples RSS and descriptors via procfs. Unsupported measurements print zero.
- These are headless CPU measurements. Camera images, GPU memory and stored PNG files are separate budgets. A single long drive can produce a different number of mass changes than repeated resets.

## Forest performance

The [drive benchmark](../../examples/material_bench.rs) ran three fresh 2,400-tick MK1 episodes per configuration. The normal drive used full throttle. The corner drive held neutral for 180 ticks before applying full throttle. Both used zero turn. These measurements cover physics, streaming and sensors. They exclude rendering, startup and the benchmark's own queries.

| Build and fixture | Median µs/tick | 95th percentile µs/tick | Ticks/s | Peak colliders | Peak history bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Phase 3 drive | 401.67 | 644.04 | 2,282 | 37 | 0 |
| Phase 3.5 drive | 396.79 | 661.04 | 2,296 | 37 | 0 |
| Phase 3 corner | 394.92 | 635.75 | 2,329 | 42 | 1,600 |
| Phase 3.5 corner | 393.67 | 655.88 | 2,316 | 42 | 1,600 |

All four groups peaked at five awake dynamic bodies and zero changed world objects. No tick exceeded 8.33 ms. Median times improved slightly and the 95th percentiles increased slightly. Use the paired reset measurements for the queue comparison.

## Assets and private data

The MK1 scene had a private file-browser directory in its compressed Blender data. Replacing the text with a shorter path left stale bytes. The [cleaner](../../tools/blender_privacy.py) overwrites the field first and checks the expanded scene before replacing the file. Blender 5.3 reopened the cleaned scene with matching geometry, transforms, hierarchy and materials. All 17 objects, 7 meshes, 10 materials and 7,312 triangles remained. The exported GLB matched byte for byte. The cleaned scene SHA-256 is `e798e3c5d804cf7ef37011f1bcedc1ed61f398ce644e05cb80e035e887fad408`. Earlier phase reports retain historical input hashes.

Both documentation PNGs retain their compressed pixel data. Twelve metadata records were removed per image. The two public MCP transcripts use consistent dummy identifiers. The MIT attribution is retained. The [Cargo manifest](../../Cargo.toml) includes the runtime model, preset, tests and source. It omits editable scenes, recorded sessions, local settings and operator reports.

### Import and output limits

| Input | Limit |
| --- | --- |
| Each definition, material preset or damage config | 256 KiB |
| GLB file | 16 MiB |
| GLB JSON or derived rig | 1 MiB each |
| Scene graph | 512 nodes, 512 child links, 32 levels |
| Meshes, primitives, instances | 256, 512, 2,048 |
| Decoded geometry | 250,000 vertices and 750,000 indices |
| Names and node extras | 128 bytes and 4,096 bytes |

Use a stable, operator-selected package directory containing regular sibling files. The converter stages a validated rig beside its destination before renaming. Custom rigs must reproduce from their inputs. A [reference manifest](../../src/robotics/reference.sha256) identifies bundled files, including the material catalog. The release test reimports every shipped robot. Digests identify bytes and provide a comparison against the reviewed build. They cannot establish a third party's identity.

Use `--diagnostics` on a headless MK1 rollout to record the input hashes. A damage report creates a new file by default. Add `--overwrite-damage-log` only when the previous report can be replaced. The example controller limits one recorder to 256 MiB under `target/agent-captures` relative to its working directory. It refuses additional writes when full. Prior recordings and old build directories were left untouched.

### Viewer and evaluation

Rebuild both ends for private link v3. Before approval the controller gets mode and approval state only. The viewer enforces the narrower of the selected operator limit and requested profile. Sensors-only clients pass the reset placeholder `"0"`, use LiDAR and request first-person images. The viewer keeps the current world seed. Developer mode allows task observations and window captures. See the [MCP contract](../mcp/README.md) and [isolation guidance](../../SECURITY.md).

The repeated capture test exercises completion, cancellation before submission and cancellation during readback. It checks retirement of image handles, extra cameras and screenshot entities using simulated readback. On macOS, launch an agent-enabled viewer with `--diagnostics` for local Metal allocation samples on capture and after 12 idle frames. These cover all device resources in the process, including the viewer. Compare several idle readings after shader and scene warm-up. They stay out of controller replies.

### Live Metal comparison

The first viewer already contained the physics queue fix. The comparison changed reset-time rendering. In the original renderer every reset discarded the whole forest mesh set. The [updated stream](../../src/plugins/forest_view.rs) retains static meshes only if the terrain source is identical and the reset camera would request the same detail on a fresh start. Tiles in transition and out-of-range tiles retire. A changed seed rebuilds the scene. The drop target reuses one mesh and material while shape and size match. Dynamic bodies and joints still reset every time. In Phase 4, explicitly invalidate any edited tiles as well.

A stationary 58 m viewer test reused all 37 meshes across 16 tiles with **zero new tile uploads on 16 resets**. Changing the seed resumed uploads at the normal four-tile budget. This avoids 592 repeated forest mesh creations in that fixture.

Both live runs used the same Mac, seed, MK1 and corner drop, the default viewer distances, sensors-only MCP and 31 first-person PNGs per build. The original viewer used two connections. The updated viewer ran both stages in one. Hold neutral to tick 180, drive at 0.55 throttle with zero turn to tick 288 and capture every 36 ticks including tick zero. Reset, take six frames at tick zero, then repeat 16 resets with one frame apiece. Each idle observation follows 12 quiet viewer frames. See the [per-frame Metal readings](d035-metal.csv).

| GPU metric in MiB | Original renderer | Mesh reuse |
| --- | ---: | ---: |
| First idle sample of the 16-reset series | 398.28 | 405.78 |
| Last idle sample of the series | 414.66 | 406.16 |
| First-to-last change | +16.38 | +0.38 |
| Largest active sample across all 31 frames | 443.94 | 433.77 |

The observed idle increase was **16 MiB smaller**. The original series had a single large step and then leveled off. Different initial allocations, viewer process lifetimes and device caching limit comparisons. This run establishes lower growth under these conditions. It cannot establish a permanent GPU saving per reset or exclude slower growth. These figures overlap with system memory on this machine. Keep them separate from the physics heap measurements.

Both sessions returned to tick zero and released control. The first-person PNGs at ticks 0, 144 and 288 matched byte for byte across builds. Visual inspection showed the terrain and changed camera orientation without the desktop inspector or map. Pending status contained just the mode and controller state. The live client checked every observation for the three LiDAR fields and every capture for hidden camera pose. Cancellation, takeover, rejected views and reconnects were also exercised in automated tests using simulated readback.

### Verification commands

```sh
python3 tools/blender_privacy.py
python3 tools/release_check.py --binaries
cargo test --locked --no-default-features --lib shipped_robot_packages_reproduce
cargo test --locked --no-default-features --features mcp
cargo test --locked --features agent-viewer,mcp-client --all-targets
```

The scene scanner needs the `zstd` executable. The [release checker](../../tools/release_check.py) builds path-remapped executables under `target/distribution/release` and examines the contents of the actual Cargo archive under `target/distribution/package`. Distribute only reviewed files. The whole Cargo output tree includes intermediate files with machine-specific paths. Repeat the checks after building on another host.

The local locked suites passed with 83 headless tests, 98 default viewer tests, 99 headless MCP tests and 133 tests across all targets with viewer, agent and client. The suites overlap. Formatting, Clippy with warnings denied, Git whitespace checks, all 72 package entries and all three remapped release programs passed.

The [verification workflow](../../.github/workflows/verification.yml) runs only on manual request. Pushes and pull requests leave it idle. To request the hosted checks, choose **Actions → Simulator verification → Run workflow**. The jobs cover the locked feature suites, reset checks and linting on macOS and Windows, plus asset privacy, packaging, model conversion and dependency checks. The results above come from local macOS tests.

For intentional asset changes, inspect the source changes and regenerate the resolved data first. Update the checked-in fingerprints and review the diff before release.

```sh
cargo run --locked --no-default-features --example import_robot -- assets/robots/rover_mk1/robot.toml
shasum -a 256 assets/robots/*/{robot.toml,*.glb,robot.resolved.json} src/materials/reference.json | LC_ALL=C sort -k2 > src/robotics/reference.sha256
cargo test --locked --no-default-features --lib shipped_robot_packages_reproduce
```

The 15 December 2026 local audit used cargo-audit 0.23.0 with advisory database revision `e6a4960f4488`. It reported zero entries in the vulnerability category and nine unsoundness warnings for `heapless 0.8.0`, RUSTSEC-2026-0574 through RUSTSEC-2026-0582. This version comes through Rapier, Parry and rstar. Track a compatible dependency update and rerun physics parity tests. No warnings were suppressed. Gitleaks 8.30.1 found no matches in the reviewed files, local history or extracted model strings. These checks cover the local checkout and scanned artifacts only.
