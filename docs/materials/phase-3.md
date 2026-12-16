# Phase 3 — Impacts and breakable joints

**15 December 2026 · [Roadmap](../../MATERIALS_AND_DAMAGE_ROADMAP.md#phase-3--impacts-and-breakable-joints) · D03 · Forest v1 · Seed 12345**

The MK1 lost its front-left wheel on the granite rock in the spawn clearing, 0.64 simulated seconds after release. The three-wheel rover then crossed the ford and reached the north goal in a live MCP drive. A separate four-wheel drive crossed the same water with zero damage events.

**The thresholds are synthetic.** D03 tests how the simulator and a driving agent respond to loss of a wheel or sensor alignment. It cannot predict the drop height that breaks a manufactured mount.

![The front-left mount is exposed as the detached wheel rolls onto the verge](d03-forest.png)

At tick 288 the loose wheel was 3.945 m from the chassis, moving at 0.966 m/s and spinning at 2.881 rad/s. The [viewer test](../../src/viewer/robot_tests.rs) checks all six tire primitives at the loose body's position. The illustration uses that viewer's world-space scene in Blender Cycles on the CPU. The live MCP check used the native Metal renderer separately.

## Repeat the experiment

Run from the repository root. The desktop drop starts **paused**. Release the drive keys and press **Play**. Wait 1.5 simulated seconds before pressing **W**. Press **V** for the shifted camera, or **Sensors & axles** to inspect the axes. **Reset episode** restores the intact assembly above the same target. A running reset resumes on the next frame. Pause before resetting to inspect tick zero.

```sh
cargo run --locked -- --world forest --seed 12345 --robot rover_mk1 --damage assets/damage/d03-corner.json
cargo run --locked --no-default-features -- --world forest --seed 12345 --robot rover_mk1 --headless --steps 180 --damage assets/damage/d03-corner.json --damage-log target/d03-landing.json --diagnostics
cargo test --locked --no-default-features --test damage -- --nocapture
cargo test --locked --no-default-features --lib damage:: -- --nocapture
```

| Preset | Initial condition | Expected result with neutral controls |
| --- | --- | --- |
| [Corner](../../assets/damage/d03-corner.json) | Pitch −18°, roll +9°, 2 m above a granite rock | One loose front-left wheel, 106 kg attached, both heads turned 12° right |
| [Level](../../assets/damage/d03-level.json) | Level, 2 m above a granite plate | Four attached wheels and original alignment |
| [Drive](../../assets/damage/d03-drive.json) | Normal grounded forest spawn, same limits | Intact on the standard ford route |
| Omit `--damage` | Original Phase 2 behavior | Damage measurement and failures disabled |

The [JSON reader](../../src/damage/config.rs) accepts version 1. A preset containing only `{"version":1}` records impacts without breaking parts. Missing limits disable their respective transitions. All impulses and limits use N·s. A measured value **equal to or above** the limit triggers failure.

- `mount_limit_ns` removes the hinge and its motor. `coupling_limit_ns` sets the motor's speed target, gain and torque capacity to zero while retaining a free hinge. Separation takes precedence when one impact meets both limits.
- `bracket.limit_ns` triggers on external contact impulse. Use `lidar_yaw_deg` and `camera_yaw_deg` for independent offsets, positive right in the chassis frame. `lidar_failed: true` makes every beam invalid from the next scheduled poll. A valid miss still measures 30 m. The bracket is a synthetic shock trigger shared by the two heads.
- `drop.height_m` is the initial vertical clearance from the lowest oriented support point to the target top. The fixture uses metres, degrees, world XYZ `velocity_mps` and `angular_rad_s`, with pitch about +X followed by roll about +Z. Each body starts with the corresponding point velocity. The centered IMU uses the initial velocity for its first difference.
- Set `drop.shape` to `terrain` to use the world bed. A `rock` or `plate` requires a `material` with a registered tire contact pair. The rock has a 0.30 m radius and sits under the lowest point. The 3 × 3 m plate and rock both rise 0.18 m above the flat spawn bed. This geometry is sized for the MK1. The material selects contact properties. The visual target is gray.

**Impact history → Copy JSON report** copies an ordered local record. The headless command writes the same record with constant drive inputs. See the [180-tick reference output](d03-landing.json). It includes the initial chassis transform and motion, robot input digests, preset, seed, events, transitions and pending count. Keep the input sequence for interactive runs separately.

## Controlled landings

Both drops start at rest with 2 m clearance, zero wind, 9.81 m/s² gravity, and neutral controls through tick 180. The initial chassis centers are (0, 5.100, 6) m level and (0, 5.371, 6) m tilted. The first contact occurred on the second substep of tick 77 at about 6.24 m/s. The table shows the first loaded interval for each wheel. Subsequent bounces are separate events after separation.

| Landing | Wheel | Tick and substep | Contact N·s | Mount N·s |
| --- | --- | --- | ---: | ---: |
| Level on plate | Front left | 77.2 | 229.350 | 179.141 |
| Level on plate | Front right | 77.2 | 223.889 | 176.203 |
| Level on plate | Rear left | 77.2 | 226.976 | 176.544 |
| Level on plate | Rear right | 77.2 | 224.484 | 177.878 |
| Corner on rock | Front left | 77.2 | 258.236 | **205.794** |
| Subsequent dirt contact | Front right | 84.2 | 204.100 | 156.881 |
| Subsequent dirt contact | Rear right | 86.1 | 189.916 | 144.104 |
| Subsequent dirt contact | Rear left | 91.1 | 185.742 | 139.922 |

The front-left impact occurred at (−0.669, 2.584, 5.548) m. Its mount reaction exceeded 190 N·s. The contact impulse exceeded the separate 245 N·s bracket limit. At tick 77 both changes were pending. At tick 78 Rapier had three hinges, the original five bodies and 112 kg total moving mass. The loose 6 kg wheel kept its collider, velocity, spin and environmental loads. The remaining three tires shared the hull weight in the rolling-resistance estimate.

A second [controlled test](../../tests/damage.rs) kept the granite plate and changed only the landing attitude. The tilted landing also lost the front-left wheel at 207.340 N·s of mount impulse and 259.814 N·s of external impulse. For the path comparison, the rock, pose, sensor offset settings and commands were identical. Only the mount limit was omitted in the intact run. Both runs used 180 neutral ticks followed by 108 full-throttle ticks at zero turn.

| Run | XZ at tick 180, m | Heading at 180 | XZ at tick 288, m | Heading at 288 |
| --- | --- | ---: | --- | ---: |
| Front left detached | (0.185, 6.113) | 13.103° | (0.494, 4.566) | 1.907° |
| Hinge retained | (0.203, 5.979) | 17.745° | (0.592, 4.450) | 8.098° |

The [normal drive](../../assets/damage/d03-drive.json) recorded zero impacts while resting, traversing tile seams, crossing the ford and braking. The independent full-throttle 2,400-tick route reached XYZ (−0.0731, 3.7429, −73.6222) m with the original four-wheel assembly, matching the Phase 2 reference.

## Live MCP verification

Launch the [attached viewer](../mcp/README.md#watch-a-live-drive) with these arguments. Grant control in its MCP panel.

```sh
cargo run --locked --features agent-viewer -- --world forest --seed 12345 --robot rover_mk1 --damage assets/damage/d03-corner.json --agent-endpoint forest-d03
```

On Apple M4 Max with Metal, the approved relay reset the viewer and held neutral for 15 decisions of 12 ticks. The first nine driving decisions used full throttle and zero turn. Subsequent decisions used full throttle and the waypoint bearing plus IMU gyro feedback. At each decision, turn was clamped to ±0.45 from `1.45 × atan2(right, max(forward, 2)) + 0.17 × gyro_y`. Values below 0.025 in magnitude were zeroed. The controller checked front LiDAR clearance and used periodic camera captures for inspection. This was a waypoint-guided run with developer views enabled.

| Tick | Native viewer check |
| ---: | --- |
| 72 | MK1 descending toward the spawn rock |
| 84 | Front-left separation, mount 205.79 N·s, contact 258.24 N·s, both heads +12° |
| 288 | Loose tire visible to the left, three loaded tires, 2.93 m/s, unobstructed onboard image |
| 1,524 | All three tires on wet mud, depths 0.111 / 0.130 / 0.130 m in front-right, rear-left, rear-right order |
| 2,117 | `reach_north_v1` reported `goal` after 17.64 s, three loaded tires on dry dirt, 1.957 m remaining |
| Reset | Tick zero, 112 kg, four wheels, empty history, both sensor ages −1, control released |

Repeated observation after the final captures reproduced the same readings and tick. The live run used the initial D03 build. Follow-up changes clarify the drop and event tick labels, initialize the IMU for nonzero launch speeds, and keep physical ground under a distant loose wheel. The automated viewer and physics checks cover these changes. A CPU replay of the live control law on the final build also reached the goal at tick 2,117 with one loose wheel, 13 impact events and target coordinates (−0.0451, 1.9569) m in the rover frame.

## Measurement and timing

1. [Substep instrumentation](../../src/damage/substeps.rs) runs two 1/240 s Rapier solves with one set of inputs and one writeback per 1/120 s tick. It reads pre-solve body motion and the selected solver contacts after each solve. When D03 is disabled the original two-substep Rapier path runs unchanged.
2. [Event reduction](../../src/damage/events.rs) groups positive normal impulses by substep, part and opposing object. Terrain has one identity across tile seams. Forest props use tile and compound index within the current seed and generator version. Attached parts are filtered from one another. Detached wheels can be opponents. A new hit needs a closing speed of at least 0.5 m/s and four clear substeps since that pair last bore load.
3. The event records the point and normal of the strongest contact in the first loaded substep, maximum closing speed in that group and summed normal impulse over loaded substeps of the onset tick. Sustained support contributes no further events. The measured interval is one or two substeps. Dividing impulse by this interval gives an average force over the sampled interval. Peak stress and fracture strength remain unknown.
4. Rapier 0.36.1 exposes only the final internal iteration of the joint impulse. D03 records that diagnostic separately. The mount estimate uses wheel momentum change minus gravity, applied continuous loads and external normal impulses. For each loaded substep, project the remainder onto the net contact normal and sum the magnitudes. The method isolates the normal reaction on a single contact plane. Simultaneous nonparallel contacts are approximate because the default friction model omits the full shear history. Multiple simultaneous opponents can share a wheel reaction. Do not add their mount readings together.
5. [Attachment changes](../../src/damage/mod.rs) are queued once per affected attachment, applied before streaming and motor loads on the next actual tick and cleared on reset. The event history retains the latest 128 impacts with an eviction count. Up to nine attachment transitions remain available for the episode. A maximum of four loose wheels retain small physical neighborhoods so their terrain stays loaded after the chassis leaves. D03 never changes a generated forest object.
6. Sensors read the active mount when sampled. The [MK1 model](../../assets/robots/rover_mk1/README.md) now places its scanner and camera housings below the existing mount Empties. The visual posts remain fixed. The physical frames and engineering inputs are unchanged. Debug axes, mounted preview, capture and streaming use the live frames. The protocol, reward and termination rules remain unchanged. The existing sensors-only profile exposes no damage fields or operator overlays.

### Regression checks

| Test | Acceptance and result |
| --- | --- |
| [Substeps](../../src/damage/substeps.rs) | A 2 kg bouncing ball left the plate before the second solve. Exactly one event survived, within 0.001 N·s of momentum change. A separate hinge fixture yielded 49.933147 N·s against 49.933136 N·s from the chassis. Summing last-iteration readings alone gave 0.104167 N·s. |
| [Thresholds and control](../../tests/damage.rs) | Replayed the measured load against limits 0.01 N·s higher, equal, and 0.01 N·s lower. The first stayed intact and both others separated once. Coupling failure retained its hinge with zero motor limit, target and impulse. |
| [Sensor fixture](../../src/plugins/sensors.rs) and [viewer](../../src/viewer/robot_tests.rs) | A +24° scanner shift moved a fixed target from beam 10 to 8. A −13° camera shift matched the visual head and preview. A separate 4.50 m wall reading became a 1.36 m loose-wheel hit. Sensor loss produced invalid beams on the next poll. |
| [MCP retries](../../tests/mcp_server.rs) and [takeover](../../src/viewer/agent/tests.rs) | A short drop failed at tick 3, effective tick 4. Repeating a 12-tick action returned the original reply with one event and one loose wheel. Takeover at tick 3 canceled the remaining nine ticks. A manual step applied the queued change. Reset at tick 3 canceled it and replay reproduced it. |
| Reset and batching | Two complete corner resets restored unsampled sensors, four joints and no debris. Replay matched the original contact within 0.001 N·s. Twelve individual ticks and one batch produced identical records. Both executable builds emitted byte-identical 180-tick JSON. |
| Streaming | After 180 neutral and 2,220 full-throttle ticks the rover was at (4.820, 3.191, −65.334) m. The wheel remained above its loaded ground at (−3.176, 2.520, 2.167) m. Reset clears the extra residency. |

## Reproducibility

Source base `0048bd50587a4762de48946e2324af1bcec9848e7c56439a3ade3d8999355b82` plus the Phase 1–3 working tree. Apple M4 Max, arm64 macOS, Rust 1.100.1, locked Bevy 0.20.1, bevy_rapier3d 0.37.0, Rapier 0.36.1, Cargo dev/test profiles. World, robot, material, D03 and task schemas are independently versioned at 1. Other platforms and physical hardware remain untested.

| Input | SHA-256 |
| --- | --- |
| MK1 engineering definition | `4fbe31c6b9ada229b5365784227c17b816c32cfe54424d1e9c11bbce61734187` |
| Editable Blender scene | `3f053ccdd936327af28f05ba52fde5e03710ae285735c8aaedb3fd25870a2ff4` |
| MK1 GLB | `5473466c4bfaee50d22aea7009cea73b958c70d3739a7756a887c799ce2bcbec` |
| Resolved frames | `cc296027850d21fd476f1ca8ed164b2fdf0fc0be5858d490d9678df78f35b999` |
| Material catalog | `78e0cee2a639122fb1bfa1c635cbe125fb2f396f2d941cb8493923d7440569da` |
| Corner preset | `85e54df2ec3205477ed97c4f924994479fc8d0db391c1ad82435d3a44efe79a4` |
| Level preset | `6e6980a2c42d097143ef9da3e87a7b180747e184f1d5519a6fbe7f020caf93e4` |
| Drive preset | `070bac65f5ea1ec3baa310f756f9ac58ad9b28e675f8e3b0ce77d55a798d15a6` |

The image above uses Blender 5.3.0, a 49 mm external camera positioned at (−6.50, 0.32, −2.10) m relative to the chassis in world axes and aimed at (−1.85, −0.125, −0.90) m. The display-free viewer advanced 45 frames of four neutral ticks and 27 frames of four full-throttle ticks. It settled at a 58 m draw distance with 49 MK1 primitives, 32 forest batches, five water meshes and one test target. The CPU render uses separate lighting.

## CPU cost and release checks

The [benchmark](../../examples/material_bench.rs) ran three fresh 2,400-tick drives per build, sequentially on the same machine. It times the complete headless update including streaming, both physics solves and due sensors. Initialization, rendering and benchmark queries are excluded. The first three runs start at full throttle. The corner test holds neutral for 180 ticks before applying full throttle. Turn is zero throughout.

| MK1 run | Median µs | 95th percentile µs | Max ms | Ticks/s | Peak colliders | Peak history bytes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Phase 2 baseline | 340.875 | 474.834 | 5.382 | 2,763.0 | 37 | 0 |
| Phase 3 disabled | 349.125 | 488.042 | 3.785 | 2,691.5 | 37 | 0 |
| Ground start, D03 enabled | 381.541 | 529.083 | 1.784 | 2,474.5 | 37 | 0 |
| Corner drop, D03 enabled | 379.500 | 519.709 | 2.092 | 2,508.1 | 42 | 1,600 |

All four configurations peaked at five awake dynamic bodies and zero changed world objects. No update exceeded the 8.33 ms tick budget. The last row includes the test target, one detached body among the five and extra terrain residency around it. History memory counts allocated event and transition buffers, excluding transient contact scratch space. The Phase 2 executable was built before the D03 changes with the [original model](phase-2.md). Reproduce the current measurements with the following commands.

```sh
cargo run --locked --no-default-features --example material_bench -- assets/robots/rover_mk1/robot.toml
cargo run --locked --no-default-features --example material_bench -- assets/robots/rover_mk1/robot.toml assets/damage/d03-drive.json
cargo run --locked --no-default-features --example material_bench -- assets/robots/rover_mk1/robot.toml assets/damage/d03-corner.json
```

The [release matrix](../../MATERIALS_AND_DAMAGE_ROADMAP.md#release-checks) passed with 89 default viewer tests, 75 headless tests, 89 headless MCP tests and 118 tests with `agent-viewer,mcp-client` across all targets. These suites overlap. Formatting, whitespace checks and Clippy with warnings denied passed for the default and full viewer configurations.
