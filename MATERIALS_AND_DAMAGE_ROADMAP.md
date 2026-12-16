# RustyEngine materials and damage roadmap

**Implementation guide · 15 December 2026 · Phases 1–3 complete · Phase 3.5 verified on macOS · Phases 4–9 planned**

Can a rover roll down a hill, strike a rock, and still drive straight? Would a thicker aluminum rail help once we account for its weight? What changes if the same damaged rover crosses a saltwater inlet instead of a freshwater ford?

This roadmap turns those questions into repeatable experiments. Start with the existing forest rover. Give each part a material, a shape and a job. Measure what happens to it during a drive, then let a damaged part change how the rover moves or what the agent can sense.

**First playable milestone — Phase 3.** A Blender rover lands on one wheel. Its mount can fail, the wheel can separate, and the agent must cope with the loss of drive. Reset restores the intact rover. Phase 5 adds a way to study why a particular frame rail bends. Phase 6 introduces water exposure that can outlast a crossing.

[Run the baseline](#run-the-baseline) · [Shared design](#shared-design) · [Acceptance scenarios](#acceptance-scenarios) · [Release checks](#release-checks)

## Phase tracker

The phase numbers belong to this roadmap. The [MCP milestones](MCP_AGENT_GUIDE.md) have their own numbering. Mark a phase complete after its acceptance tests pass and the evidence is recorded.

| Phase | Deliverable | Depends on | First demonstration |
| --- | --- | --- | --- |
| [1](#phase-1--physical-materials) | Physical materials ✓ | Current simulator | [M01 results and live forest crossing](docs/materials/phase-1.md) |
| [2](#phase-2--blender-rover-import) | Blender rover import ✓ | 1 | [R02 imported MK1 and procedural forest comparison](docs/materials/phase-2.md) |
| [3](#phase-3--impacts-and-breakable-joints) | Impacts and breakable joints ✓ | 1–2 | [D03 MK1 landing, three-wheel ford crossing and reset](docs/materials/phase-3.md) |
| [3.5](#phase-35--privacy-and-long-runs) | Privacy and long runs · macOS verified | 3 | [D03.5 reset measurements and release checks](docs/materials/phase-3.5.md) |
| [4](#phase-4--trees-rocks-and-terrain) | Trees, rocks and terrain | 1, 3.5 | Break a sapling, move a rock, leave the area and return |
| [5](#phase-5--frame-bending-and-permanent-deformation) | Frame bending and permanent deformation | 2–3 | Compare two rail thicknesses in the same landing |
| [6](#phase-6--freshwater-saltwater-and-corrosion) | Freshwater, saltwater and corrosion | 1–3 | Cross the same ford with an intact seal and a damaged seal |
| [7](#phase-7--fatigue-heat-and-wear) | Fatigue, heat and wear | 3, 5–6 | Repeat a rough route and measure accumulated changes |
| [8](#phase-8--electrical-systems-and-battery) | Electrical systems and battery | 2–3, 6–7 | Isolate a flooded circuit and try to finish the route |
| [9](#phase-9--optional-finite-element-analysis) | Optional finite element analysis | 5 and calibrated material data | Compare a rail model with an independent structural analysis |

Phases 4, 5 and 6 can proceed independently after Phase 3.5 using controlled test fixtures. The final combined rollover scenario needs all three.

## Run the baseline

These commands work today. Run them from the repository root before changing the physics. Keep a copy of the results alongside the revision and build settings used for the experiment.

```sh
cargo test --locked --no-default-features --test episodes --test forest --test terrain_driving --test surfaces --test agent_episode
cargo test --locked --no-default-features --test surfaces -- --nocapture
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 12 --throttle 1 --diagnostics
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 2400 --throttle 1 --diagnostics
```

**Measured reference at revision `0048bd5`.** The five test targets passed 24 tests. The one-second launches in [surfaces.rs](tests/surfaces.rs) produced the following results. These are simulated measurements for regression testing. They do not establish real tire or soil properties.

| Forest surface | Mean water depth | Distance in 1 s | Speed at 1 s |
| --- | ---: | ---: | ---: |
| Dirt | 0 m | 2.298 m | 3.861 m/s |
| Grass | 0 m | 2.073 m | 3.570 m/s |
| Ford mud with water drag | 0.115 m | 0.820 m | 1.347 m/s |
| Same ford mud with water drag disabled | 0.115 m | 0.912 m | 1.631 m/s |

On the separate straight drive, the nearest valid LiDAR reading was 10.124 m at tick 12. At tick 2,400 the rover reached XYZ `(−0.0731, 3.7429, −73.6222)` m. The free drive continues past the MCP goal. Use the [episode tests](tests/agent_episode.rs) to check task termination.

For same-machine replay, keep the existing [forest test](tests/forest.rs) limits of less than 0.001 m position difference, 0.002 rad orientation difference and 0.005 m range difference at matched samples. Recheck tolerances on each supported platform. The printed reference values are rounded.

## Shared design

### What exists and where to extend it

| Current owner | Existing behavior | Planned change |
| --- | --- | --- |
| [Simulation core](src/lib.rs) | Fixed 120 Hz clock, two Rapier substeps per tick, full backend reset | Order damage updates and give all new episode state a reset owner |
| [Surface parameters](src/sim_state.rs) and [world samples](src/world.rs) | Terrain grip, rolling resistance, bed shape and optional water level | Resolve solid, fluid and contact properties independently |
| [Rover](src/plugins/robot.rs) | An 88 kg hull, four 6 kg wheels, four motorized hinges, separate visual transforms | Load named parts, attachment points and motor limits from a validated definition |
| [Environmental loads](src/plugins/physics_modules.rs) | Tire slip, soil resistance, water drag and four hull buoyancy probes | Use per-part dimensions, mass, load and sealed volume |
| [Physical streaming](src/plugins/streaming.rs) and [viewer streaming](src/plugins/forest_view.rs) | Independent tile sets with static obstacle batches and generated meshes | Apply the same saved object changes to both streams |
| [Sensors](src/plugins/sensors.rs) and [rover camera](src/viewer/first_person.rs) | Chassis-relative LiDAR, IMU and a viewer camera | Move sensor origins with their actual mounts and model invalid readings |
| [Agent sessions](src/agent/session.rs) and [MCP tools](docs/mcp/README.md) | Paused decisions, retries, headless and attached operation | Keep diagnostic information separate from what a driving policy can observe |

### Separate materials, parts and condition

Consider the front-left frame rail. Its **material** identifies an alloy and temper. Its **part definition** gives its length, hollow section, attachment points and coating. Its **condition** records a permanent bend or a damaged coating during one episode. Two rails can share a material without sharing damage.

| Proposed owner | Data it owns | Lifetime |
| --- | --- | --- |
| `src/materials/` | Versioned material definitions, contact pairs, fluid profiles and sources | Read-only for a run |
| `src/robotics/` | Robot definition, validated assembly, mass properties, mounts, joints and actuator limits | One selected robot revision |
| `src/damage/` | Impact records, part condition, joint failures and structural calculations | One episode |
| `src/degradation/` | Exposure, ingress, corrosion, wear, heat and fatigue history | One episode or an explicitly loaded endurance snapshot |
| `src/world/` | Original generated objects plus a separate record of changed objects | Seeded source and per-episode changes |
| Viewer and agent adapters | Rendered damage, inspector panels and permitted observations | Read the completed simulation state |

The [material registry](src/materials/mod.rs), [reference preset](src/materials/reference.json) and [robot assembly](src/robotics/mod.rs) are available. Select the imported reference with `--robot rover_mk1`. Select a [D03 preset](docs/materials/phase-3.md) with `--damage` to enable impacts and breakable attachments. Frame deformation remains future work.

### One simulation clock

1. At the start of tick `n`, apply joint, collider and actuator changes queued by tick `n−1`. Reconcile nearby geometry before loading the wheels and hull.
2. Apply motors and environmental loads in `SimSet::Loads`. Capture the pre-impact motion needed by the collision model.
3. Collect contact and joint impulses across both 1/240 s substeps. Prove that a brief contact ending before the second substep is observable. If the current integration only exposes the final contact state, add substep instrumentation before relying on it.
4. After Rapier writeback, reduce the records in stable part order. Update exposure and condition once per completed tick. Record both the impact tick and when each mechanical change takes effect.
5. Sample due sensors in `SimSet::Sense` against the geometry active for that tick. Finish the tick, then publish one consistent snapshot. A mount change queued at tick 80 first affects geometry at tick 81. A slower LiDAR reports the change on its next scheduled scan.

Keep the original rover and `reach_north_v1` available with damage disabled. Pausing, waiting for a model, observing, capturing an image or replaying a cached request must consume zero extra simulation time. Time scaling changes how many ticks run. Exposure and wear use simulated time.

### Reset and replay

The current [reset chain](src/lib.rs) rebuilds Rapier and despawns entities marked `Rover` or `Wheel`. Give every imported part, detached object and pending change an episode owner. On reset, remove the outgoing episode's entities and queues, restore edited static geometry, register the static colliders, then spawn the new assembly. Leave the chosen preset, pause state and playback speed intact.

Extend the [server retry tests](tests/mcp_server.rs) and [viewer takeover tests](src/viewer/agent/tests.rs) with a failure scheduled for the third tick of a 12-tick action.

| Operation | Expected result |
| --- | --- |
| Complete the action and repeat the identical request | One recorded impact, one detached part and the original reply. No second charge to wear or battery |
| In a fresh run, take back control after three ticks | The failure is recorded, the remaining nine ticks are cancelled and the queued detachment applies on the next actual tick |
| Reset while the detachment is queued | A complete rover at tick zero. The first subsequent tick cannot apply the previous episode's change |
| Replay the original inputs after reset | The same part fails at the same tick in the controlled fixture. Compare continuous measurements within the declared tolerances |

## Phase 1 — Physical materials

**Goal.** Resolve what touched what, how the pair interacts and where the values came from. Preserve the existing rover handling as a reference preset.

### Build

1. Introduce stable material IDs and a versioned registry. Start with the existing track and forest surfaces, generic tire rubber, one aluminum alloy and temper, one steel grade, pine, fir, granite and freshwater. Add saltwater as a distinct fluid profile. A catalog entry can exist before all its behaviors are supported.
2. Store units, provenance, applicability and confidence per property. Distinguish measured data, published data, fitted estimates and synthetic test values. Require valid data for each enabled model. A missing strength must never become zero or an arbitrary breaking threshold.
3. Separate the solid bed from the fluid above it. The track currently uses `SurfaceType::Water` for its basin. Preserve its existing bed coefficients through an explicit mapping. The forest already returns mud plus a water level at the ford.
4. Resolve contact by material pair and condition. Use the current slip blend for the reference tires. The existing wheel-centre lookup assigns one friction value to the whole tire. For mixed contact, resolve tire–mud and tire–rock separately at contact points. Test that Rapier combines each coefficient exactly once.
5. Add inspector readouts for material IDs, contact pair, applied grip, fluid depth and source of the active values. Keep render colors and Blender shader names independent.

| Data family | Properties to support as the phases need them |
| --- | --- |
| Bulk solids | Density in kg/m³, elastic modulus and yield stress in Pa, material grade and test conditions |
| Contact pairs | Static and sliding friction, restitution, surface condition and rolling resistance |
| Wood and stone | Species or rock type, grain direction where applicable, moisture, defects and failure data |
| Fluids | Density in kg/m³, salinity in g/kg, temperature and conductivity in S/m |
| Durability | Coating, seal and exposure models, fatigue curves, wear and thermal data |

### Acceptance

- [x] Reject duplicate IDs, broken references, non-finite values and invalid units before spawning a rover. Identify the offending file and field.
- [x] Reproduce the surface ordering, drag comparison and seeded drive above with the reference preset. Keep the track basin and forest ford tests separate.
- [x] Place one tire across a rock and mud. Show distinct contact pairs, stable results under reversed enumeration and no doubled resistance.
- [x] Change only a visual material. Confirm that motion and sensor readings remain unchanged.

See the [Phase 1 report](docs/materials/phase-1.md) for the before and after measurements, live inspector readings, limits and reproduction commands.

## Phase 2 — Blender rover import

**Goal.** Drive the same four-wheel skid-steer design with a procedural body or an imported model. Keep headless simulation independent of rendering and Blender.

### Author the first robot

Use metres. Place the chassis origin at its reference centre. Model each rotating wheel separately with its origin at the axle centre. Keep the motor housing on the chassis. Use named Empties for sensor frames. Apply scale, preserve the hierarchy and leave wheel rotation to the physics solver. Export a binary glTF file with the Y-up conversion. Blender can carry optional IDs in custom properties through glTF extras. [Blender glTF export guide](https://docs.blender.org/manual/en/latest/addons/scene_gltf2.html)

```text
Rover_MK1
├── Chassis
│   ├── Frame_Left
│   ├── Frame_Right
│   ├── Battery_Box
│   ├── Sensor_LiDAR
│   ├── Sensor_Camera
│   └── Sensor_IMU
├── Wheel_FL
├── Wheel_FR
├── Wheel_RL
└── Wheel_RR
```

Use `assets/robots/rover_mk1/rover.glb` for the appearance and a sibling `robot.toml` for engineering inputs. A proposed excerpt for one rail follows. Its dimensions are an experimental choice.

```toml
schema_version = 1
id = "rover_mk1"
model = "rover.glb"
drive = "skid_steer"

[[parts]]
id = "frame_left"
node = "Frame_Left"
material = "aluminum_6061_t6"
shape = "rectangular_tube"
length_m = 1.40
width_m = 0.040
height_m = 0.040
wall_m = 0.003
mass_source = "geometry"
```

### Build

1. Resolve named nodes and parent transforms once into a versioned robot description that a CPU-only build can read. Record source hashes and reject stale conversions. Use the GLB for visual details and the engineering definition for material, collider, joint and motor properties. Report conflicting assignments.
2. Define the authoring convention as Blender +X right, +Y forward and +Z up. Verify the final RustyEngine frame of +X right, −Z forward and +Y up with three asymmetric markers. Apply coordinate conversion once. Reject missing or duplicate mounts, mirrored wheel axes, invalid tube walls and non-positive masses.
3. Spawn the current five-body layout first. Use simple colliders and X-axis hinges. Give each part either a measured mass or a mass derived from material density and solid volume. Aggregate fixed parts into the hull mass, centre of mass and inertia exactly once. Preserve explicit mass overrides for the reference vehicle.
4. Replace hardcoded geometry in spawn height, drive targets, drag, rolling loads, displacement, sensor mounts and physical streaming coverage. Keep render hierarchies separate from the Rapier bodies. The current [GLB prop loader](src/plugins/terrain.rs) handles fixed props only.
5. Match the existing 0.32 m wheel radius, 0.24 m width, 1.36 m track, 1.08 m wheelbase, 95 N·m torque limit per motor and 15 rad/s free speed in the reference fixture. Keep the IMU at the chassis centre initially. Off-centre acceleration requires rotational terms.

### Acceptance

- [x] Import one redistributable GLB fixture and reject a deliberately invalid fixture with a useful message. Show colliders, joint axes and sensor frames in the viewer.
- [x] Verify four tire contacts at rest, straight motion, right pivot, reverse steering, braking, a known LiDAR target and the first-person camera direction.
- [x] Match the 112 kg reference assembly and replay its drive in headless and viewer builds. Loading a visual asset late must leave the physics unchanged.
- [x] Reset repeatedly without duplicated meshes, bodies, joint motors or sensor samples. Retain the procedural rover for users without custom assets.

See the [MK1 authoring guide](assets/robots/rover_mk1/README.md) and [R02 measurements and limitations](docs/materials/phase-2.md).

## Phase 3 — Impacts and breakable joints

**Goal.** Make an impact produce an observable mechanical consequence. Start with a replaceable wheel mount and a sensor bracket. Use explicitly labeled test thresholds until physical measurements are available.

### Build

1. Add a drop fixture with selectable height, pitch, roll, contact shape and material. Record initial pose, linear and angular velocity, part ID, opposing object ID, point, normal, relative closing speed and impulse in N·s. Retain the joint reaction separately from the external contact.
2. Group contacts into impact events using stable IDs and a separation criterion. Distinguish a landing from a parked wheel supporting weight. Avoid counting the two sides of one contact, a tile seam or a sustained contact as repeated hits.
3. For a first test, compare a measured mount impulse with a configurable fixture limit in the same units. Normal impulse divided by the measured interval gives an average force estimate. Inferring peak stress or a real fracture load requires a structural model and calibration.
4. Record one transition per affected attachment. A failed drive coupling disables torque. A detached wheel loses its joint and retains its motion as debris. Exclude it from drive targets, supporting-wheel counts and attached mass. Exclude only the rover's attached assembly from LiDAR so detached debris can be detected.
5. Give brackets an explicit angular offset or loss of function. Apply the new transform in the scanner, mounted camera, physical streaming region and debug drawing. Preserve the last sample timestamp until the next reading. A failed sensor must be distinguishable from an unobstructed maximum-range reading.
6. Show the operator the damaged part, event tick, measured load, threshold source and resulting constraint. Reflect a missing wheel or rotated bracket in the 3D view. Keep a bounded event history and export an ordered test record on request.

**Worked comparison.** A 112 kg rover losing 2 m of centre-of-mass height releases about 2,197 J of gravitational potential energy at 9.81 m/s². Compare a level landing on four tires with a corner landing on a rock. Report how the measured impulses are distributed. Assigning all 2,197 J to one mount would make both landings fail for the same reason.

### Acceptance

- [x] Resting, ordinary braking, a terrain seam and a shallow crossing produce no false breakages. A brief first-substep impact appears exactly once.
- [x] Test below, at and above a synthetic mount limit. Define equality as failure for this fixture. Record the effective tick and confirm the joint is removed once.
- [x] After detachment, verify zero drive torque on the loose wheel, at most three supporting wheels and a LiDAR return when debris is placed in a beam. Compare the resulting path with the intact run.
- [x] Tilt a bracket by a known angle and scan a fixed target. Confirm that the observed direction, visual mount and first-person view agree for their respective sensors.
- [x] Reset after a failure. Verify fresh joints, intact parts, no debris, no pending transitions and unsampled sensors at tick zero.

See the [Phase 3 report](docs/materials/phase-3.md) for measured impulses, fixture limits, the live MCP result and replay checks. The [corner drop](assets/damage/d03-corner.json) starts above a granite rock. The [drive preset](assets/damage/d03-drive.json) starts on the ground with the same limits.

## Phase 3.5 — Privacy and long runs

**Goal.** Keep the Phase 3 landing and three-wheel drive reproducible across thousands of episodes. Remove private development data before sharing assets. Let the operator decide what a paired controller can see.

### Build

1. Clear Blender's saved file-browser directory, including unused bytes. Reopen the compressed scene, compare the exported GLB and strip text metadata from reference images. Keep the MIT notice. Package only runtime inputs, source, tests and notices. Remap build paths and inspect the actual archive and executables.
2. Register Rapier's mass, collision and contact-force messages before Rapier inserts its buffers. Let Bevy advance their lifetimes so readers get fresh messages and old episodes release their entries. Exercise optional producers separately.
3. Use one persistent MK1 forest world per [reset run](examples/reset_soak.rs). Record the same post-impact boundary in both builds. Separate occupied queue bytes, live heap, resident memory, instructions and CPU cycles. Track camera targets and device allocations independently.
4. Bind each controller to the narrower of the operator limit and requested profile. Keep the seed, adapter and previous session out of the pending handshake. Enforce sensor visibility in the viewer before returning observations, errors, cached results or captures. Use the [connection contract](docs/mcp/README.md).
5. Constrain configuration size, decoded geometry and file access. Verify derived rigs against their sources, preserve existing reports unless replacement is explicit and limit capture storage. Keep private recordings outside evaluation inputs.
6. Run [release checks](.github/workflows/verification.yml) for both feature suites, regenerated model data, file inventory, dependency advisories and redacted secret scans. Follow the [private reporting procedure](SECURITY.md) for findings.

### Acceptance

- [x] Scan the decompressed scene, embedded GLB, reference images and Cargo archive. Confirm the sanitized scene exports the original runtime mesh.
- [x] Compare 2,000 identical damage/reset cycles. The fixed queue has zero stale mass messages at every measured boundary. Recheck with 10,000 cycles and a longer corner drop.
- [x] Verify optional contact notifications reach readers and retire. Preserve the original landing report, forest replay, streaming bounds and sensor reset.
- [x] Reuse only matching static terrain meshes and fixture assets. Test 16 same-world resets, invalidate on reseed and compare the actual Metal readings and rover images before and after reuse.
- [x] Check pending, approved, interrupted and reconnected controllers with both profiles on macOS. Inspect live camera pixels and GPU usage separately.
- [ ] Repeat the locked suites on Windows and verify the real named-pipe connection and camera on a graphics-capable Windows desktop.
- [x] Reject oversized or inconsistent assets, linked files and unintended report replacement. Check all distributed binaries and keep dependency warnings visible.

See [D03.5](docs/materials/phase-3.5.md) for local results, limitations and reproduction commands. Keep platform checks open until measured.

## Phase 4 — Trees, rocks and terrain

**Goal.** Make an obstacle's material, dimensions and support determine how it responds. A rooted trunk, a fallen log and a loose boulder can each require a different collision response.

**Initial resource budget.** In the first fixture allow up to 16 additional awake debris bodies, 64 changed objects per tile and 1,024 changed objects per episode. Keep records within 1 MiB per episode. These are starting limits for testing. Persist sleeping poses before eviction. At the limit, leave an additional object static, record the saturation and preserve earlier edits. Test evict, revisit and reset at the boundary. Measure memory and the 95th percentile tick against D03.5 before raising the limits.

### Build

1. Keep the existing pine, fir and boulder locations for the reference forest. Assign materials using stable object IDs and a separate seeded stream. Record the material mapping version. Bump the world generator version if placements or terrain generation change.
2. For trees, describe species, diameter, grain direction, moisture, decay and root restraint. Use a simple breakable base for the first sapling. Compare dry and wet specimens with known dimensions before generalizing to a forest. The [USDA Wood Handbook](https://research.fs.usda.gov/treesearch/62244) discusses the effects of grain, moisture and natural variability.
3. For granite and sandstone, separate rock type from size, shape and anchoring. Begin with fixed bedrock and movable stones. Defer fragmentation until a calibrated fracture model and debris budget exist. Treat wet grass, mud and loose gravel as surface conditions with independent tests.
4. Preserve the [forest streaming design](FOREST_DESIGN.md). Store a mapping from each compound collider's subshape to `Obstacle.id`. When an object becomes dynamic, remove its static subshape and corresponding batched visual before activating a single replacement. Track both the original tile and the object's current location.
5. Store changes separately from generated tiles, keyed by world version, seed, signed home tile and obstacle ID. Both streams and the overhead map must apply these changes. Retain moving debris within an explicit simulation budget. Save a resting pose when it leaves the active area. Define what happens on budget exhaustion and report any approximation.
6. Rebuild modified resident tiles on reset, including retained spawn tiles. Clearing the saved changes alone leaves edited colliders in place. Keep damage local to the current episode by default.

### Acceptance

- [ ] Hit two objects in one batch and identify the right obstacle in each report. Repeat across a tile boundary and with the camera looking away.
- [ ] In controlled fixtures, a small sapling yields, a restrained trunk remains rooted, a loose stone moves and anchored rock stays fixed. Change only one property between paired trials.
- [ ] Move a rock across a boundary, evict both tiles and revisit them. Confirm one visible rock, one physical obstacle and matching LiDAR returns. Reset restores its original location.
- [ ] Preserve the reference [forest residency tests](tests/forest.rs) for at most 16 physical tiles and 32 static tile colliders. Measure dynamic bodies, changed objects and debris separately through long travel and repeated resets.

## Phase 5 — Frame bending and permanent deformation

**Goal.** Distinguish temporary flex, permanent misalignment and separation. Explain the failure of a particular rail or joint using its geometry and loading history.

### Build

1. Represent selected rails and brackets as beam elements between named attachments. Store cross-section, span, orientation, supports, alloy, temper and joint details. Begin with a single simply supported rail, then connect the two side rails and crossmembers.
2. Check the small-deflection elastic case first. For symmetric bending about a principal axis, use `σ = M / S`, where `M` is bending moment and `S` is section modulus. For a centred static force `F` on a simply supported span `L`, the peak moment is `F × L / 4`. Use this fixture to verify units and load paths. [Mechanics of materials reference](https://web.mst.edu/jthomas/classes/2210/fe_review/guides/2013.07.26.pdf#page=5)
3. Give each supported material a documented yielding rule. Track residual bend after unloading. Model separation only with an independently defined failure rule. Flag buckling, unsupported joints and loads outside the validated range. An elastic calculation alone cannot predict a rollover fracture.
4. Feed permanent deformation back into collider geometry, hinge alignment and sensor frames. Update mass properties consistently when pieces separate. Use one owner for each force so the beam model and Rapier cannot both apply the same impact.
5. Provide a viewer overlay for original geometry, bent geometry, load path and affected mounts. Show units and distinguish calculated stress, synthetic limits and measured data.

### Experiment — 3 mm versus 5 mm rails

Use the same 40 × 40 mm outer section, 1.40 m length, alloy, support conditions and drop orientation. For square tubing, solid area is `b² − (b − 2t)²`. The sections contain 444 mm² and 700 mm² of metal respectively. At equal length and density, the thicker rail adds about 58% **rail mass**. Recompute the vehicle mass and inertia before comparing impacts.

Run a separate equal-load bench comparison to isolate stiffness, then repeat the vehicle drop with each assembly's actual mass. Record deflection, residual angle, contact impulse, steering drift and whether the route remains drivable. Repeat with a documented steel grade as a separate material experiment.

### Acceptance

- [ ] Check the analytical beam case and convergence under refinement against a tolerance declared before the run. Verify elastic recovery below the yield criterion and residual displacement in a yielding fixture.
- [ ] Replay a controlled rollover and identify the first failing part, load location and effective tick. Confirm that subsequent contact geometry and driving behavior reflect the change.
- [ ] Preserve mass across separation and account for momentum, external impulses and dissipated energy. Reject unstable or unsupported results in the report.

## Phase 6 — Freshwater, saltwater and corrosion

**Goal.** Separate the immediate effect of immersion from damage that develops after water reaches a component or after repeated exposure.

| Mechanism | Inputs | Observable consequence |
| --- | --- | --- |
| Buoyancy and drag | Fluid density, immersed geometry, relative speed and displaced volume | Wheel unloading, reduced steering, drift or flotation |
| Ingress | Water level at each opening, seal condition, orientation and exposure time | Water retained in a housing, added mass and changes to sealed displacement |
| Electrical exposure | Wet connector or circuit, conductivity, protection state and power | Fault input for Phase 8 |
| Corrosion | Alloy and coating, chloride exposure, temperature, retained residue and wet/dry history | Local section loss or a change in joint capacity where supported by data |

### Build

1. Keep the ford bed fixed and select freshwater, brackish water or seawater independently. Store density, salinity, conductivity and temperature as separate properties with documented units and sources. Dissolved ions influence conductivity. [USGS water conductivity](https://www.usgs.gov/special-topics/water-science-school/science/conductivity-electrical-conductance-and-water)
2. Sample each seal, vent and connector in its actual orientation. Allow prior impact damage to open a leak path. Track retained water, drainage and drying. Include entrained water mass and lost displacement using a consistent volume balance.
3. Keep the current four-probe buoyancy approximation for modest tilt. For an overturned or flooded hull, implement and test orientation-aware displacement first, or flag the trial as outside the model's range.
4. Track exposure in simulated seconds and preserve residue after leaving the water. Chlorides can promote pitting on susceptible alloys. Keep coating condition and the relevant corrosion mechanism explicit. [NASA Kennedy Space Center corrosion guidance](https://public.ksc.nasa.gov/corrosion/forms-of-corrosion/)
5. Use a documented exposure index until measured rates justify section loss. An uncalibrated exposure score cannot supply a service-life prediction. To study longer times, load a declared exposure history between trials or advance a separate aging experiment. Log its duration and assumptions without speeding up driving physics.

### Acceptance

- [ ] Run a dry control and a two-by-two comparison of fresh versus salt water and intact versus damaged seals. Hold depth, path, temperature and exposure time fixed in the exposure fixture.
- [ ] Vary only density to isolate buoyancy and drag. Then hold hydrodynamics constant and vary only chemistry. Compare wheel loading, ingress, retained residue and exposure separately.
- [ ] Test a brief dip, repeated wet/dry cycles and a prolonged soak. A short crossing alone must never trigger an unconditional frame failure. Verify that a protected component can remain dry.
- [ ] Pause and observe repeatedly with zero change in exposure. Normal reset clears all history. Until Phase 7 adds endurance snapshots, initialize extended trials from a declared test exposure history.

## Phase 7 — Fatigue, heat and wear

**Goal.** Compare a single hard landing with many smaller loads, and distinguish a temporary performance limit from permanent damage.

### Build

1. Capture signed stress histories at selected joints and rail sections. Count load reversals with a documented cycle-counting method. Validate it on constant and mixed amplitudes before using a material-specific fatigue curve. Keep unresolved cycles when saving an endurance run.
2. Start with a motor thermal model that tracks heat input, heat capacity, ambient temperature and cooling. Use controlled heat inputs until Phase 8 supplies motor losses. Apply a documented torque reduction curve and recovery rule.
3. Estimate tire wear from loaded slip and frictional work. Track tread loss, effective radius and changes to grip only where data supports the relationship. Include bearing wear as a separate model. Do not charge the drivetrain twice for energy already dissipated by contact.
4. Track temporary temperature effects, irreversible wear and residual structural damage in separate fields. Record any interactions with corrosion and explicitly disable unsupported combinations.
5. Save an opt-in endurance snapshot between missions with units, part IDs, material revisions, elapsed simulated time and any unresolved history. A standard episode reset must still give a new rover.

### Acceptance

- [ ] Count the expected cycles in a known waveform even when it is split across two saves. A stationary, unloaded fixture accumulates no cyclic fatigue.
- [ ] Compare a loaded hill climb, a cooldown and a second climb. Check that thermal limits recover while wear persists. Verify zero wear on a free-spinning unloaded wheel under the chosen tire model.
- [ ] Repeat the same obstacle loop continuously and across an endurance save. Compare per-part histories and failure order. Repeat at different display rates with identical physics inputs. Reject saves with incompatible robot or material versions.

## Phase 8 — Electrical systems and battery

**Goal.** Let actuator demand, remaining energy, heat and water ingress determine which subsystems can operate. Begin with a simplified power budget.

### Build

1. Define battery capacity in Wh, starting state of charge, voltage model, power limits, motor efficiency data, sensor loads and the wiring relationship between supply branches and components.
2. Integrate actual delivered power over simulated time. For constant power use `energy_Wh = power_W × seconds / 3600`. Include idle consumption and motor losses at stall. Mechanical shaft power alone misses electrical demand at zero shaft speed. Leave regeneration disabled until its limits and losses are modeled.
3. Resolve the available motor torque from the mechanical limit, battery supply, controller state and thermal limit. Apply the limit before the next physics solve. Feed losses to Phase 7 once. Log requested and delivered torque separately.
4. Route a wet-connector or enclosure event through a defined protection model. Allow a branch to isolate, a sensor to lose power or a controller to reduce output. Specify which faults latch and which recover after drying or a modeled repair.
5. Give each sensor an explicit availability state. Keep missing data distinguishable from a valid reading of zero. Use a versioned diagnostics profile or new task when exposing new fields to an agent.

### Acceptance

- [ ] A 60 W reference load for 60 simulated seconds consumes 1 Wh. Verify the energy balance under idle, stall, ascent and coast. Paused time consumes no energy.
- [ ] Disconnect one drive branch. Confirm that only its assigned actuators lose torque, steering behavior changes and unaffected sensors keep sampling.
- [ ] Compare sealed and leaking housings under the same immersion. A powered wet branch follows its protection policy. A dry isolated branch stays available.
- [ ] Replay a low-energy mission and a complete supply loss. Define the outcome for each new task explicitly. Preserve the existing waypoint task's termination and reward rules.

## Phase 9 — Optional finite element analysis

**Goal.** Investigate components where the real-time model lacks enough detail. Start with one rail or bracket that already has a repeatable load case and physical reference data.

### Build

1. Export an offline case package containing part geometry and units, material law and provenance, attachment conditions, coordinate frames, load histories with sample intervals, event IDs and solver settings. Keep the default simulator independent of any external solver.
2. Identify the question first. Use a static bench case for an elastic deflection check. A transient impact needs an adequate time history, contact treatment and material behavior. Flag inadequate temporal resolution instead of inventing a peak load from one impulse.
3. Check boundary conditions, reaction balance and mesh refinement. Compare deflection and strain at named measurement locations against the Phase 5 calculation and independent physical observations. Record uncertainty and which quantities remain unresolved.
4. If justified, fit a reduced response curve to a subset of the cases. Version the curve, operating range and error bounds. Validate on held-out cases before offering it as an optional real-time model.

### Acceptance

- [ ] Reproduce the analytical rail case and document convergence of the chosen metrics. Include a failed or out-of-range case and the reason it was rejected.
- [ ] Run the export twice from the same replay. Match geometry, frames, units, loads and identifiers. Reject incompatible results before importing any curve.
- [ ] Publish a comparison table with predicted and measured values, uncertainty and applicability. Without independent measurements, classify the result as a comparison between models.
- [ ] Build and run the normal headless simulator and viewer without an external solver installed.

## Acceptance scenarios

Give each experiment a stable ID. Use a small controlled test fixture to isolate the effect first, then replay it on a forest route. Hold the controller and seed fixed for mechanical comparisons. Evaluate adaptive agents in a separate run.

| ID | Experiment | Change one factor | Record |
| --- | --- | --- | --- |
| M01 | Surface launch | Dirt, grass, wet mud, wet mud without drag | Speed, distance, fluid depth, effective friction |
| R02 | Imported rover | Procedural versus GLB visuals on the same assembly | Mass, axes, wheel contacts, trajectories, sensor timestamps |
| D03 | Rock landing | Level versus one-wheel landing from the same height | Impact order, impulse, failed mount, subsequent yaw |
| D03.5 | Episode lifetime | Original versus registered queues | Stale messages, live bytes, RSS, CPU cycles, bodies, colliders and descriptors |
| W04 | Forest obstacle | Rooted versus loose obstacle, then eviction and return | Stable ID, final pose, collisions, LiDAR and map |
| B05 | Hill rollover | Rail wall thickness, then alloy in a separate trial | Mass, residual bend, displaced mounts, ability to drive |
| C06 | Water crossing | Fluid profile and seal state in a controlled matrix | Exposure time, water retained, residue and corrosion evidence |
| F07 | Endurance loop | Rest interval between passes | Cycles, temperature, wear, remaining capability |
| E08 | Wet power branch | Protected versus unprotected test branch | Energy, fault timing, available torque and sensor gaps |
| V09 | Rail benchmark | Mesh resolution, then a held-out load case | Deflection, strain, reaction balance and error |

### Combined forest mission

Once the relevant phases pass individually, introduce a separate versioned mission. Keep the existing northbound route available for comparison.

1. Start with the same robot definition and a known diagnostic target. Record its initial alignment. Drive a clean reference route through the ford.
2. On a controlled slope, replay a rollover that loads the left frame rail and one wheel mount. Keep an undamaged control run with the same subsequent commands.
3. Attempt the crossing with the resulting alignment and seal condition. Repeat from the same pre-crossing state with a different fluid. Allow immersion time to vary on the driven route and report it as a result.
4. After the crossing, compare steering drift, reachable distance, sensor availability, energy use and water retained. Repeat after a declared aging interval to separate an immediate fault from accumulated degradation.
5. Give an agent the option to continue, reroute or stop. Score destination reached, additional damage and energy separately. Preserve the complete event history for the evaluator.

### What the agent can see

| Interface | Allowed information | Check |
| --- | --- | --- |
| Local inspector and evaluator | Exact component condition, event timeline, material source, collider and pose overlays | Explain a failure at a specific tick |
| Existing MCP task | Current [v1 fields](docs/mcp/README.md#environment-api-v1) and normal task rules | Old clients and transcripts still work |
| Existing `--sensors-only` connection | LiDAR distances, validity mask, age, first-person images and current protocol metadata | No hidden damage values, outside views, IMU, goal cue or reward |
| Proposed diagnostic task | Explicitly declared measurements such as branch current, temperature or wheel speed, with age and validity | Every field corresponds to a modeled sensor |

Check tool schemas, replies, cached retries, errors and captured overlays for accidental disclosure. A bent bracket may visibly change the camera image. Exact simulator knowledge of its bend angle belongs in the evaluator unless a sensor measures it.

## Release checks

### For every phase

- [ ] Keep the existing reference preset runnable. Give new behavior an explicit configuration and version. Separate the material schema, robot definition, world generator and task version.
- [ ] Add a positive case, a no-effect control, an invalid input and a reset/replay test. Compare a single 12-tick decision with 12 individual ticks, including failure or task completion partway through an action.
- [ ] Cover pause, repeated observe and capture, duplicate operations, interrupted actions, manual takeover and reset. Count only completed simulation ticks. Clear debris, altered tiles, pending events, wear, exposure, sensor history and drive commands.
- [ ] Record median and 95th percentile physics time per tick, peak active bodies, colliders, changed objects, log memory and headless throughput on the same machine. Compare against the baseline with and without the feature. Investigate overruns of the 8.33 ms real-time tick interval.
- [ ] Test headless and viewer paths. Check changed visuals on a graphics-capable desktop using the [live MCP instructions](docs/mcp/README.md#watch-a-live-drive). Record any untested platform or sensor.
- [ ] Save a reproducible report with the source revision, build features, robot and material hashes, world seed and version, initial state, input sequence, sample units, expected range, measured values and limitations. Use repository-relative paths and exclude personal identifiers, credentials and live session data.

Use these existing repository checks in addition to the new phase tests.

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
cargo test --locked --no-default-features --features mcp
cargo test --locked --features agent-viewer,mcp-client --all-targets
```

### Evidence to retain

| Evidence | What it establishes |
| --- | --- |
| Automated test and deterministic fixture | The implementation follows its specified rules within recorded tolerances |
| Controlled comparison with a changed input | The observed change can be attributed to the tested factor under those conditions |
| Independent physical measurements with uncertainty | The prediction has a measured error over a stated range of material, geometry and loading conditions |

An uncalibrated mount threshold can test how an agent handles a lost wheel. Predicting the drop height that breaks a manufactured bracket requires evidence for that bracket, its connections and the impact conditions. Keep that distinction visible in the inspector and every exported report.

### Phase 3 handoff

The [reference preset](src/materials/reference.json) and [MK1 definition](assets/robots/rover_mk1/robot.toml) reproduce the five-body rover. Keep [M01](docs/materials/phase-1.md), [R02](docs/materials/phase-2.md) and [D03](docs/materials/phase-3.md) as controls. The tire inspector reports the final solver snapshot. [D03 instrumentation](src/damage/substeps.rs) samples both substeps. Phase 4 can build on the stable tile and subshape identifiers and the loose-wheel residency check. Generated forest obstacles are still fixed.
