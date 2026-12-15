# Simulation runtime

## Overview

The default binary selects the viewer or a headless rollout. The optional MCP binary runs its own forest or connects to the desktop viewer. The library owns the clock and the order in which the [simulation plugins](./plugins/README.md) run. All paths use the same Rapier configuration.

## Interface

- [Episode](./agent/mod.rs) owns a paused app on one thread. Use `Episode::new(seed)`, `observe()`, `step(Action { throttle, turn })` and `reset(seed)`. The [task](./agent/reach_north.rs) evaluates each tick. [Observations](./agent/observation.rs) omit absolute pose, materials and other evaluator data.
- [The MCP binary](./bin/rusty-engine-mcp.rs) handles stdio framing and tool schemas. [Session](./agent/session.rs) checks operation numbers and episode handles, then caches the last committed mutation. Local mode owns a private episode. Attach mode forwards typed requests over the [private link](./agent/link.rs) and leaves the session in the viewer. See [connection examples](../docs/mcp/README.md).
- With `agent-viewer` and `--agent-endpoint NAME`, the [viewer driver](./viewer/agent.rs) checks approval and requests at most one tick in `First` before the clock. It checks sensors and task completion in `Last`. An agent reset restores default parameters and unit time scale. A disconnect or takeover cancels remaining ticks, neutralizes drive input and invalidates the session.
- [Capture](./viewer/capture.rs) waits for streaming and pipeline readiness and encodes PNGs on a background worker. Developer views temporarily override the window camera. The [mounted camera](./viewer/first_person.rs) renders the scene into its own 960 × 540 target. It shares its pose and optics with the **V** preview. Completion, timeout and takeover release the temporary camera or restore the window pose.
- `CoreSimPlugin` installs the physical world, robot, force models and sensors. `headless_app()` returns a Bevy app with startup complete at tick zero. One `app.update()` at normal speed advances one physics tick. [lib.rs:CoreSimPlugin] [lib.rs:headless_app]
- `headless_app_with(WorldConfig::forest(12345))` selects the forest. Set the environment before startup. The CLI accepts `--world track|forest`, `--seed` as a u64 and `--diagnostics` in both modes. Forest runs print the selected seed and generator version. The fixed track ignores the seed. [world.rs](./world.rs)
- `SimConfig` holds environmental coefficients and sensor settings. `SimConfig::surface` maps six materials to `SurfaceParams`. `SimControl` exposes tick, playback, step, reset and debug state. [sim_state.rs:SimConfig] [sim_state.rs:SurfaceType] [sim_state.rs:SurfaceParams] [sim_state.rs:SimControl]
- The binary defaults to the desktop viewer when compiled with `viewer`. With `--headless`, it accepts `--steps` as an unsigned integer and `--throttle` and `--turn` in [−1, 1]. Defaults are 600 ticks and zero input. Add `--diagnostics` for forward speed, rightward turn rate in degrees per second, grade in percent, water depth in metres and loaded wheel count. [main.rs:parse_args] [main.rs:run_rollout]

## Invariants

1. Startup creates the selected course or the required forest tiles. In `PostStartup`, Rapier registers the static geometry before the rover. In `First`, a changed forest seed or version requests an episode reset even when paused. Reset runs before the clock. Scaling changes accumulated time. A step pauses playback and deposits one tick, even at 10×. [lib.rs:CoreSimPlugin] [lib.rs:reset_episode] [lib.rs:update_clock]
2. Each `FixedUpdate` covers 1/120 s. The physical stream applies its entity changes before `SimSet::Loads`. Gravity, motor commands and environmental loads reach Rapier before `SyncBackend`. Rapier performs two substeps and writes back poses and velocities. This order repeats for every tick in a display frame. [sim_state.rs:DT] [lib.rs:CoreSimPlugin] [plugins/streaming.rs:stream]
3. Add observation systems to `SimSet::Sense` to read that result before the episode counter advances. Sensor periods count physics ticks. [sim_state.rs:SimSet] [lib.rs:advance_tick]
4. Grip multipliers scale static and kinetic coefficients together. Read bed elevation, face normal, material and optional water height from `WorldConfig::sample(x,z)`. Water height moved out of `SurfaceParams` so a submerged muddy bed keeps its own grip.
5. In the viewer, `Update` moves the camera and then runs `VisualStream`. Rendering and egui can inspect the physical world. Changing viewing distances never adds colliders. See [forest design](../FOREST_DESIGN.md).

## Side effects

- Manual reset clears the default Rapier backend and its old handles, re-registers static geometry, replaces the rover and joints, clears drive and sensor state and resets the fixed clock. It preserves tuned parameters, playback speed and pause state. In a forest it drops distant tiles, reuses matching spawn data and increments the visual epoch. The viewer recenters before selecting tiles and suppresses held drive keys until release. The reset frame stays at tick zero. If playback was active, it resumes on the following frame. [lib.rs:reset_physics_backend] [lib.rs:reset_episode] [lib.rs:CoreSimPlugin]
- The viewer opens a window, creates lighting and tracks the rover with a camera. The headless driver prints final tick, simulation time, pose coordinates, linear velocity and LiDAR extrema. Invalid options print usage on stderr and exit with status 2. [main.rs:viewer::run] [main.rs:setup_view] [main.rs:orbit_camera] [main.rs:run_rollout] [main.rs:main]

## Verification

Run `cargo test --locked` and `cargo test --locked --no-default-features`. The default build includes a display-free test of viewer systems and egui paint output. Run `cargo test --locked --features agent-viewer,mcp-client --all-targets` for attachment, parity with headless steps and simulated frame readback. Validate actual PNGs on a desktop with a GPU.
