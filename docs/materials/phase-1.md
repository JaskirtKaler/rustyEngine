# Phase 1 — Physical materials

**15 December 2026 · [Roadmap](../../MATERIALS_AND_DAMAGE_ROADMAP.md#phase-1--physical-materials) · M01 passed**

The [reference catalog](../../src/materials/reference.json) reproduced all four launch measurements and the 20-second forest drive. The live rover crossed the freshwater ford and reached the north goal at tick 1,892. All catalog values are **synthetic, low-confidence simulation inputs**. These tests establish regression behavior only.

## M01 launch comparison

[Surface fixture](../../tests/surfaces.rs) · Forest generator v1 · seed 12345 · reference rover · 120 Hz with two Rapier substeps per tick

Each launch starts from rest, with the original chassis clearance above the highest wheel patch. Settle for 60 ticks in neutral, then apply throttle 1 and turn 0 for 120 ticks. Dirt and grass start at XZ (0, 6) and (−5, 6) m facing −Z. Both mud runs start at (−2, −42) m facing +X along the ford. The drag control sets only the fluid drag coefficient to zero. Buoyancy and soil damping remain active.

| Surface | Mean depth, m | Effective grip μ | Before, m | Phase 1, m | Before, m/s | Phase 1, m/s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Dirt | 0.000000 | 0.630–0.800 | 2.298391 | 2.298391 | 3.861469 | 3.861469 |
| Grass | 0.000000 | 0.450–0.650 | 2.072565 | 2.072565 | 3.570324 | 3.570324 |
| Wet mud | 0.115319 | 0.300–0.500 | 0.820059 | 0.820059 | 1.346994 | 1.346994 |
| Wet mud, drag off | 0.115318 | 0.300–0.500 | 0.911870 | 0.911870 | 1.631074 | 1.631074 |

Distance and final speed are projected along the initial forward axis. Mean depth covers 480 wheel samples. Depth and grip extrema matched in both builds. The original fixture recorded the wheel coefficient. Phase 1 also reads back the coefficient used by the solver. Both endpoints of each range matched. The tests allow absolute differences below 0.001 m for depth and distance, 0.005 m/s for speed and 0.001 for grip against the rounded baseline. Removing water drag added 0.091811 m of travel and 0.284080 m/s of final speed.

## Forest drive and replay

The [free drive](../../tests/forest.rs) starts at the unmodified spawn facing −Z. Apply full throttle and zero turn from tick zero without a settling period. Both builds returned a nearest valid LiDAR range of 10.124 m and forward speed of 0.566 m/s at tick 12. Both ended at XYZ (−0.0731, 3.7429, −73.6222) m at tick 2,400. This drive continues beyond the agent goal.

All four tires contacted wet mud at tick 1,308. Reset cleared the contacts and sensor history and preserved the selected preset. A second run met the same-machine limits of less than 0.001 m position error, 0.002 rad orientation error and 0.005 m range error at one-second intervals. A separate powered run traveled past Z = −116 m and returned to the start area. The 4 km streaming test peaked at 16 resident tiles and 32 static colliders.

### Live viewer

The [MCP viewer](../mcp/README.md#watch-a-live-drive) ran the same fixed input on Metal using `reach_north_v1`. Actions advanced 12 ticks each until the final 8-tick action. Captures used the paused decision boundaries. The first attempt returned a black window capture at the ford. A visible-window retry completed the drive after the inspector height adjustment.

| Tick | Contact on all four tires | Depth, front / rear | Grip, FL / FR / RL / RR | Forward speed |
| ---: | --- | --- | --- | ---: |
| 120 | Dry dirt | 0 / 0 m | 0.792 / 0.786 / 0.786 / 0.788 | 3.86 m/s |
| 1,308 | Wet mud under freshwater | 0.115 / 0.126 m | 0.500 / 0.300 / 0.300 / 0.499 | 2.14 m/s |
| 1,892 | Dry dirt, goal reached | 0 / 0 m | 0.781 / 0.787 / 0.787 / 0.783 | 3.82 m/s |

The side view showed all four rows and the freshwater and tire sources. The simultaneous 960 × 540 onboard frame had no inspector or map. A repeated observation after the goal capture matched the terminal observation. The [viewer test](../../src/viewer/agent/tests.rs) checks the visible text before tessellation, including the provenance and confidence labels added after this live run. The MCP observation schema is unchanged.

## Controls and limits

- **Split tread.** One free wheel rests across a mud pad and a granite pad in the ford. At 0 m/s, the solver used 0.50 on mud and 0.74 on granite. At 1 m/s it used 0.30 and 0.56. Both pads supported load. Reversing entity creation and compound child order preserved both results. The test uses a deliberately different collider coefficient of 0.2 to expose any second combination.
- **Resistance.** [Wheel loads](../../src/plugins/physics_modules.rs) split one resistance estimate equally among distinct supporting pairs from the previous solve. Duplicate mud contacts and a pine contact with zero support left the mixed rolling coefficient at 0.05 and damping at 9 N·s/m in both orders. This is an equal-share approximation.
- **Contact resolution.** The reference tire blends static and sliding grip over 0–0.5 m/s of tread slip. Uniform ground keeps Rapier contact reuse and combines the wheel coefficient with 1. A tread spanning beds, an obstacle or nonzero restitution uses the [contact hook](../../src/plugins/contacts.rs). Rapier solves a coefficient per manifold. The hook uses the deepest support anchor with geometric tie-breaking. Keep different coplanar supports on separate colliders because Rapier can merge contacts within a compound. The inspector samples the last substep. It cannot reconstruct transient impacts.
- **Water.** The track basin has 0.70 m of freshwater above `basin_bed`. Its static/sliding grip is 0.55/0.35, rolling coefficient 0.025 and damping 0 N·s/m. Forest mud retains 0.50/0.30, 0.08 and 18 N·s/m. Freshwater and saltwater profiles have densities of 1,000 and 1,025 kg/m³ and salinities of 0 and 35 g/kg. The current worlds use freshwater. Salinity has no chemical effects.
- **Validation.** [Catalog tests](../../src/materials/tests.rs) reject bad units, duplicate IDs, unresolved references, non-finite values and incomplete pairs before spawn. A CLI check rejected a wrong density unit at `fluids[0].density.unit` with the file name and exit code 2. Scaling just the dirt static and sliding coefficients to 25% in a custom preset reduced tick-12 speed from 0.566 to 0.134 m/s.
- **Visual independence.** Changing only the tire color and roughness in a second [viewer](../../src/main.rs) left pose, LiDAR ranges, IMU readings and sample ticks identical at all 60 four-tick comparisons. The paint test compares sensor data and motion. Camera pixels can vary with appearance.

## Cost on the same machine

The [benchmark](../../examples/material_bench.rs) timed each complete headless update, including physical streaming, both substeps and sensors. Startup, rendering and benchmark queries are excluded. Each executable ran three fresh 2,400-tick straight drives per comparison. The second comparison followed the final inspector label change. Percentiles use nearest rank. Timing varied more between comparisons than between builds within either comparison.

| Build | Median | 95th percentile | Maximum | Ticks over 1/120 s | Ticks/s | Peak awake / bodies / colliders |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 · Before | 321.334 µs | 367.958 µs | 4.271 ms | 0 / 7,200 | 3,061.8 | 5 / 5 / 37 |
| 1 · Phase 1 | 322.167 µs | 380.334 µs | 4.583 ms | 0 / 7,200 | 3,034.4 | 5 / 5 / 37 |
| 2 · Before | 349.333 µs | 594.167 µs | 5.240 ms | 0 / 7,200 | 2,604.3 | 5 / 5 / 37 |
| 2 · Phase 1 | 354.000 µs | 602.792 µs | 3.459 ms | 0 / 7,200 | 2,560.7 | 5 / 5 / 37 |

Both builds have zero changed world objects and zero bytes of retained damage logs. The registry and current wheel contact vectors are runtime state. No cumulative history is recorded. The collider count includes the five rover colliders.

## Reproduction

Baseline revision `0048bd50587a4762de48946e2324af1bcec9848e7c56439a3ade3d8999355b82` and the Phase 1 changes in this tree. Apple M4 Max, macOS arm64, Rust 1.100.1, Bevy 0.20.1, bevy_rapier3d 0.37.0, Rapier 0.36.1. Cargo dev/test profiles, locked dependencies. Measurements use the headless build with default features disabled. Graphics and numeric tolerances on other platforms remain unverified.

| Input | SHA-256 |
| --- | --- |
| Before, `src/plugins/robot.rs` | `d75b7dd581b10fef97375560fddb2c06db6b9dd6847e60b2df806b245bd552cd` |
| Before, `src/sim_state.rs` | `5f8f3f03936a2f17060570881e9aab7a6e74dc65404f1c59b98bab4625ae826c` |
| Phase 1, `src/plugins/robot.rs` | `0fd6783f0e5caa12f4f9c0778c64315a3ba31758ae6d911e7270aa4c197105ae` |
| Schema 1, `reference_v1`, `src/materials/reference.json` | `593f2d15a8dc5ea0d1ebf1ee9c9f4775cfbc6e7a733245c559c19bc9d51522ac` |

Run from the repository root. For the baseline, use the original checkout with only the benchmark example copied in. The extra decimal places in M01 came from increasing print precision in the original fixture before changing its physics.

```sh
cargo test --locked --no-default-features --test surfaces --test forest -- --nocapture
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 12 --throttle 1 --diagnostics
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 2400 --throttle 1 --diagnostics
cargo run --locked --no-default-features --example material_bench
cargo run --locked -- --world forest --seed 12345 --materials src/materials/reference.json
```

The [release checks](../../MATERIALS_AND_DAMAGE_ROADMAP.md#release-checks) passed for default viewer (59 tests), headless (49), headless with MCP (62), and `agent-viewer,mcp-client` with all targets (84). These groups overlap. Formatting and Clippy with warnings denied passed. The episode and viewer suites cover 12-tick decisions against individual ticks, partial goal completion, rejection before approval, retries, repeated observation, takeover, pause and reset.
