# Rusty Engine

A local 3D rover simulator in Rust. Drive a four-wheel differential rover on a 24 × 30 m test track or explore a streaming temperate forest on Earth. Both environments run without asset downloads and support headless episodes.

## First run

Use stable Rust 1.97.1 or newer. On macOS use the Xcode command-line tools. On Windows use the MSVC toolchain with the C++ build tools and Windows SDK. The viewer needs a graphics adapter. The first build compiles the Bevy dependencies with optimizations enabled.

| Goal | Command |
| --- | --- |
| Drive on the default test track | `cargo run --locked` |
| Explore the forest | `cargo run --locked -- --world forest --seed 12345` |
| Drive the imported MK1 | `cargo run --locked -- --world forest --seed 12345 --robot rover_mk1` |
| Run the same binary without a window | `cargo run --locked -- --headless --steps 120 --throttle 1` |
| Build without graphics or windowing dependencies | `cargo run --locked --no-default-features -- --headless --steps 720 --throttle 1` |
| Iterate with Bevy dynamic linking | `cargo run --locked --features dev` |
| Build the standalone desktop executable | `cargo build --locked --release` |

Try the 120-step run first. The rover starts at (0, 0.52, 6) m. It should travel about 2.4 m down the asphalt in one simulated second. The 720-step run reaches the basin. Add `--turn 0.75` to steer right. Without input the rover stays at the launch point. Each run prints final position, velocity and LiDAR range extrema.

## Drive and inspect

| Control | Action |
| --- | --- |
| W / S | Forward / reverse |
| A / D | Rotate the nose left / right. Use alone to pivot or with W / S to drive a curve |
| Shift + A / D | Half steering for small corrections, with the same throttle input |
| Release WASD | Brake wheels with connected motors |
| Right drag / left drag | Orbit / pan |
| Scroll / F | Zoom / recenter |
| V / Rover camera | Switch between the chassis-mounted view and the previous orbit. The map hides in the mounted view |
| Pause, Step, Reset episode | Freeze, advance one tick, or return to spawn and recenter the camera |
| Sensors & axles / Colliders | Show sensor frames, hinges, rays, contact normals and forces / show Rapier shapes |

On the track, ice is on the left and mud is on the right. Drive straight past the amber markings to enter the water. The inspector reports the surface under each wheel. Its 16 bars show LiDAR distances from left to right. A full bar represents 30 m and an empty slot represents a missing sample.

**Drive / turn** shows forward speed and turn rate. Positive values mean forward and right. **Grade / load** shows the slope along the rover's heading and how many tires are supporting weight. A positive grade means the nose points uphill. In water the panel also shows the depth to the bed under the chassis. Once all four tires lose contact, the wheels cannot propel or steer the floating rover. Use the shallow ford to cross.

**Reset episode** keeps your environment, pause state and time scale. It clears the scan, motion and physics history. Release any drive keys held during reset and press them again to move. If paused, use **Step** or **Play** for a new scan.

## Drive the forest route

These commands use **Earth · temperate forest**, seed **12345**, generator **v1**. The second runs the same start and 20 seconds of full throttle without a display.

```sh
cargo run --locked -- --world forest --seed 12345
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 2400 --throttle 1
```

1. Start at X = 0, Z = 6 facing north (−Z). Look right for the 13 m fir at (8.60, −0.25). Its trunk crosses the chunk edge. The first scan sees it about 10.13 m away with noise disabled.
2. Hold **W** along the dirt trail. To take the east spur at full speed, start holding **D** near Z = −8.75 m. Release **D** when the heading at the top of the map reaches **082°**. Momentum should carry you close to east (090°) on the trail at Z = −16. Use **Shift + A / D** to correct your line. The lake lies north of the spur's end at (48, −16).
3. For the ford, continue straight at the junction. The crossing at (0, −42) is 14 cm deep. The wheel display marks submerged mud as **Wet Mud**. At 20 seconds the powered test reaches Z ≈ −73.62.
4. To see regeneration, set **View distances** to 25 / 50 / 50 m. Drive north to about Z = −116 (29 seconds from spawn). The starting fir's tile has left both streams. Reverse with **S** and follow the trail back to the clearing. The same fir should reappear. Use **F** to recenter the camera.

The north-up overhead map spans 68 m around the rover. Lavender lines show the last LiDAR scan and dots show measurements under 30 m. The orange ring shows the camera's full-detail radius. Pan while paused to move the ring independently. The map hides on small windows. Add `--diagnostics` to either command for chunk counts and timings, or enable **Diagnostics** in the inspector.

## Drive the Blender rover

Run these commands from the repository root. The first opens the MK1 in the forest and the second drives it through the ford without a window. Omit `--robot` for the original procedural rover.

```sh
cargo run --locked -- --world forest --seed 12345 --robot rover_mk1
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --robot rover_mk1 --steps 2400 --throttle 1 --diagnostics
```

The **Physical materials** panel identifies the imported assembly and mass. Turn on **Sensors & axles** to see the hinges in red and the sensor axes in red (+X), green (+Y) and blue (forward, −Z). Toggle **Colliders** to compare the physical shapes to the artwork. Press **V** for the rover camera. For an attached MCP drive, add `--robot rover_mk1` to the viewer command below.

The [MK1 package](./assets/robots/rover_mk1/README.md) includes the GLB, engineering definition and resolved frames. Blender is only needed to edit or regenerate the artwork. To try a custom model, copy the package and edit its GLB and TOML, then run the [converter](./examples/import_robot.rs) and select your new definition.

```sh
cargo run --locked --no-default-features --example import_robot -- path/to/robot.toml
cargo run --locked -- --world forest --seed 12345 --robot path/to/robot.toml
```

See the [R02 forest comparison](./docs/materials/phase-2.md) for the supported model format, physics checks and replay results.

## Test a broken wheel mount

The [D03 corner drop](./assets/damage/d03-corner.json) starts paused above a granite rock in the forest clearing. Press **Play** with the drive keys released. At about 0.64 s the front-left mount fails and the camera and LiDAR turn 12° right. Wait until 1.5 s, then press **W** to drive on three wheels. **Reset episode** restores the wheel and repeats the drop. Expand **Impact history** to inspect the contact and mount impulses or copy the JSON report.

```sh
cargo run --locked -- --world forest --seed 12345 --robot rover_mk1 --damage assets/damage/d03-corner.json
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --robot rover_mk1 --damage assets/damage/d03-corner.json --steps 180 --damage-log target/d03-landing.json
```

Use [d03-drive.json](./assets/damage/d03-drive.json) for a normal ground start with breakable mounts or [d03-level.json](./assets/damage/d03-level.json) for a level landing. Omit `--damage` to disable damage. The limits are synthetic test settings. The [Phase 3 report](./docs/materials/phase-3.md) covers calibration limits, MCP playback, reset and the three-wheel ford crossing.

## Inspect physical materials

Run the forest with the built-in `reference_v1` preset and expand **Physical materials**. Each row shows the tire's contact partner and condition, the coefficient Rapier used and the fluid depth under that wheel. A raised wheel can show **No contact** above a wet bed. Cross the ford to see `mud` and `freshwater` together. The separate track basin uses `basin_bed`.

To try different values, copy the [reference catalog](./src/materials/reference.json), give the copy its own preset name and cite the source for each change. Use `--materials PATH.json` in either runner. The catalog is validated before the rover spawns. The example below loads the original file explicitly.

```sh
cargo run --locked -- --world forest --seed 12345 --materials src/materials/reference.json
cargo test --locked --no-default-features --test surfaces -- --nocapture
```

The [Phase 1 report](./docs/materials/phase-1.md) compares the launches, mixed tire contact and seeded drive. The coefficients are synthetic. Frame deformation, wear and corrosion remain future work.

## Repeat runs and package a build

Damage reports create a new file by default. Choose another name for a second run or add `--overwrite-damage-log` to replace that report. Keep recorded episodes under ignored output directories. The example recorder stops at 256 MiB without deleting earlier files.

Run `cargo run --locked --no-default-features --example reset_soak -- 2000` for a persistent forest reset check. See [Phase 3.5](./docs/materials/phase-3.5.md) for memory and CPU measurements, model limits and distribution checks. Use `python3 tools/release_check.py --binaries` before distributing a build. Local development builds may include workstation paths.

## Drive with an MCP agent

To watch an agent drive the rover on screen, run these commands from the project root in a desktop terminal.

```sh
cargo build --locked --release --no-default-features --features mcp --bin rusty-engine-mcp
cargo run --locked --features agent-viewer -- --world forest --seed 12345 --agent-endpoint forest-demo
```

Rebuild both ends together for private link v3. Before connecting, you can select **Limit new agents to sensors only**. Check the profile shown before granting access. [Connect Codex or another MCP client](./docs/mcp/README.md#connect-gpt-through-codex) to the release binary with `--mode attach --endpoint forest-demo`. Click **Allow control** in the viewer. The agent can drive, read sensors and capture the scene. Each action runs for up to 12 viewer updates. The clock pauses between decisions. **Take back control** or **Esc** stops the drive.

For [camera and LiDAR navigation](./docs/mcp/README.md#navigate-with-the-rover-camera-and-lidar), append `--sensors-only` to the server arguments. The agent can request `first_person` frames without seeing the inspector, map, world pose or waypoint cue. You can still watch from outside. To check the camera with one short step, use `--first-person` in place of `--capture` in the example below.

To test the same connection with the [Rust example controller](./examples/forest_agent.rs), use a second terminal with no other controller connected.

```sh
cargo run --locked --no-default-features --features mcp-client --example forest_agent -- --endpoint forest-demo --capture
```

Omit `--endpoint forest-demo --capture` for a private headless run. The example deliberately turns off course, then uses the goal bearing and gyroscope to steer toward the north waypoint. Add `--straight` for the reference drive. See the [tool contracts and recorded runs](./docs/mcp/README.md#environment-api-v1).

## System overview

The project pins Bevy 0.20.1, bevy_rapier3d 0.37.0 with parallel physics, and bevy_egui 0.43.2. The default build includes the desktop viewer. The `dev` feature opts into a separate Bevy dynamic library for iteration. See [Cargo.toml](./Cargo.toml) and the [linker settings](./.cargo/config.toml).

```mermaid
flowchart LR
    Window["Viewer · WASD and inspector"] --> Core["CoreSimPlugin"]
    CLI["Headless · fixed actions"] --> Core
    Core --> Physics["Rover and scanner coverage"]
    Physics --> Loads["Motors and environmental forces"]
    Course["World source"] --> Physics
    Course --> Render["Camera-dependent meshes"]
    Window --> Render
    Loads --> Step["Rapier · two substeps"]
    Step --> Sensors["LiDAR and IMU"]
    Sensors --> Output["Telemetry"]
```

### Subdirectories and system boundaries

- [Runtime](./src/README.md) covers the CLI, library entry points, clock, reset and configuration. Start at [CoreSimPlugin](./src/lib.rs) when changing system order.
- [Plugins](./src/plugins/README.md) describes the physical model, terrain queries, sensor conventions, optional GLB props and viewer integration.
- [Forest design and measurements](./FOREST_DESIGN.md) covers generation, residency, precision and verification. The [design review](./critic_report.md) records decisions and remaining risks.
- [The MCP design guide](./MCP_AGENT_GUIDE.md) describes the episode core, local server and attached viewer (A–C), plus future training work.
- [Materials and damage roadmap](./MATERIALS_AND_DAMAGE_ROADMAP.md) tracks physical materials, Blender rover imports, breakable parts, environmental damage and structural validation.
- [Episode tests](./tests/episodes.rs) show how to control a headless Bevy app from Rust.

### Global invariants

- One world unit equals one metre. Y is up, forward is local −Z, and right is +X. Positions use metres, mass uses kilograms and angular rates use radians per second. [src/plugins/robot.rs:spawn_robot] [src/lib.rs:update_gravity]
- Physics runs at 120 Hz. Every tick samples forces, advances Rapier twice at 1/240 s, writes back poses, samples due sensors and increments the tick. The time-scale control changes how many ticks run. [src/lib.rs:CoreSimPlugin] [src/lib.rs:update_clock] [src/sim_state.rs:HZ]
- Per-tick noise seeds support replay. The tests compare trajectories and ranges with tolerances on the same machine. Floating-point and parallel solver behavior can vary across platforms. [src/plugins/sensors.rs:sample_lidar] [src/plugins/sensors.rs:sample_imu]

### Global side effects

The viewer creates a window, reads input and can load optional local props. Headless runs use in-memory state and print one summary to stdout. Reset clears motion, joints, sensor history and the episode counter. [src/main.rs:viewer::run] [src/main.rs:run_rollout] [src/lib.rs:reset_episode]

## System verification

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo test --locked --no-default-features
cargo test --locked --no-default-features --features mcp
cargo test --locked --features agent-viewer,mcp-client --all-targets
```

The display-free viewer tests check material pipeline changes near the ford, feed keyboard input and click the inspector's reset button. [Forest tests](./tests/forest.rs) include physical travel, eviction and replay. Check lighting, crossfades and materials on a graphics-capable desktop.

Run `cargo test --locked --no-default-features --test surfaces -- --nocapture` to compare [one-second launches](./tests/surfaces.rs) on dirt, grass and the submerged ford bed. The test repeats the wet run with only water drag disabled to separate drag from mud grip and soil resistance.

Run `cargo test --locked --no-default-features --test terrain_driving -- --nocapture` to replay the [steering and braking trials](./tests/terrain_driving.rs). These include the east turn, a hill start, a shallow crossing and a floating rover. For a single run, append `--diagnostics` to a headless command to print the drive readings.

## What still needs validation

1. Measure speed, braking distance and turning radius on each dry surface. The motor, grip and soil coefficients are starting estimates. The four-point buoyancy model assumes modest hull tilt.
2. Run the same scenarios on macOS and Windows and record tolerances, including repeatability after resets. Test the release viewer on each GPU.
3. Before training, define observations, action duration, reward, termination and episode seeds. The planned Python Gymnasium bridge can use `headless_app()`. PyO3 and training code are outside this first milestone.

## Keeping the code map current

When updating a plugin, revise its interface, invariants and side effects in the nearest README. In [Graphify](https://app.graphify.com), select the repository or fork you're working on under Repositories. Compare the indexed commit with `git rev-parse HEAD` before relying on the graph. Inspect local changes directly until a push is indexed.

[MIT license](./LICENSE)
