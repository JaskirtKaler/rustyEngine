# Connecting agents to RustyEngine with MCP

**Implementation guide · proposed environment API v1 · 14 December 2026**

Build the first release around one question. Can a user connect an agent, start a seeded forest, drive for one decision, leave the agent thinking for a minute, and continue from exactly the same physics tick?

The existing Rust library can run that simulation today. The MCP server, viewer connection, task rewards and Gymnasium adapter below are proposed work. Start with the [baseline commands](#1-establish-the-baseline) in the current checkout. Later commands assume the corresponding milestone is built.

**First deliverable.** Complete sections 1–6 to let a user connect an agent and drive by sensor readings. Section 7 connects the same tools to a visible desktop run. Section 8 covers training speed and evaluation.

[Run the baseline](#1-establish-the-baseline) · [Design the environment](#2-define-one-environment-contract) · [Build the server](#5-implement-the-local-mcp-server) · [Connect an agent](#6-connect-a-user-and-run-an-episode) · [See rendered frames](#7-connect-the-live-gpu-viewer) · [Train a policy](#8-train-and-evaluate-a-policy) · [Release checks](#9-ship-in-verifiable-increments)

## What a user will get

- **An agent using tools** can call reset, observe the rover, choose controls, see the outcome and adapt. The engine waits between actions. A user can also ask an agent to run a policy and explain a failed crossing.
- **A user watching the forest** can start the native viewer and let an agent control that exact episode. A capture returns the rendered scene plus its simulation tick.
- **A user training a policy** can use a learner to update model parameters from many transitions. MCP carries actions and results for interactive experiments. For sustained training, a local Gymnasium adapter can call the same Rust implementation directly and avoid one model or protocol round trip per decision.

An agent must have a learning mechanism, such as a trainer that updates a policy or an explicit memory strategy. Merely connecting it to MCP does not update its weights.

```mermaid
flowchart TB
    Client["User's MCP client or coding agent"] --> Server["rusty-engine-mcp over standard I/O"]
    Server -->|local mode| CPU["Headless episode owner"]
    Server -->|attach mode| GPU["Running desktop viewer"]
    Trainer["Python learner"] --> Gym["Gymnasium adapter"]
    Gym --> CPU
    CPU --> API["Shared Rust episode rules"]
    GPU --> API
    API --> Core["CoreSimPlugin · 120 Hz physics and sensors"]
    GPU --> Capture["Bevy render and PNG capture"]
```

The boxes show reusable code paths. Each independent training environment owns a separate simulation. An MCP process chooses **local** or **attach** at startup. Attach mode delegates to the viewer and never creates a second copy of its world.

## 1. Establish the baseline

Run these from the project root before adding dependencies. Preserve the existing desktop launch, test track, CLI flags and headless build.

```sh
cargo test --locked --no-default-features --test episodes --test forest --test terrain_driving --test surfaces
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 12 --throttle 1 --diagnostics
cargo run --locked --no-default-features -- --headless --world forest --seed 12345 --steps 2400 --throttle 1 --diagnostics
```

Read these files before implementing the first tool.

| Existing code | How to use it |
| --- | --- |
| [src/lib.rs](src/lib.rs) | `headless_app_with` starts at tick zero. `CoreSimPlugin` owns the clock, reset and ordering of Rapier and sensor systems. |
| [src/world.rs](src/world.rs) and [forest design](FOREST_DESIGN.md) | Select `WorldConfig::forest(seed)` before startup. Keep the generator version and signed world coordinates in replay metadata. |
| [src/sim_state.rs](src/sim_state.rs) | `SimControl` counts completed ticks. `SimConfig` specifies noise, sampling periods and environmental parameters. |
| [robot.rs](src/plugins/robot.rs) and [sensors.rs](src/plugins/sensors.rs) | Apply `DriveInput`. Read `Rover`, `DriveTelemetry`, `LidarScan` and `ImuReading`. |
| [src/main.rs](src/main.rs) | `run_rollout` exits after printing a summary. Build the server on the library so one Bevy app survives across tool calls. |
| [forest_view.rs](src/plugins/forest_view.rs) and [ui.rs](src/plugins/ui.rs) | The camera selects visual tiles independently from physics. Reuse the active camera and diagnostics for optional capture. |

**Observed reference.** On this checkout, a full-throttle, straight, 2,400-tick CLI run ends near XYZ `(−0.0731, 3.7429, −73.6222)` m. This is a free drive. A task can end earlier. The existing tests compare with tolerances on the same machine. Preserve that standard across adapters.

## 2. Define one environment contract

Keep the episode logic independent of MCP, Python and graphics. The first implementation can live in `src/agent/`, exported from `src/lib.rs`. The suggested files below group related responsibilities.

| Proposed module | Responsibility |
| --- | --- |
| `types.rs` | Plain Rust types for actions, observations, episode settings, outcomes and errors. No Bevy entity IDs or references cross the interface. |
| `episode.rs` | Validate requests, own the current task state, advance exact ticks and return immutable results. |
| `observation.rs` | Copy sensor values and timestamps into a stable schema. Separate policy input from evaluator diagnostics. |
| `tasks/reach_north.rs` | Compute the waypoint objective, progress, end conditions and versioned reward. |
| `src/bin/rusty-engine-mcp.rs` | Adapt the SDK to the episode interface. Select local mode by default and viewer attachment when requested. Keep transport dependencies optional. |

### Pilot task — `reach_north_v1`

These are **proposed defaults** for testing the interface. Publish a new task version when the objective, observation meaning or reward changes.

| Property | Definition |
| --- | --- |
| World | Earth forest, generator v1, example seed `"12345"`. Accept unsigned 64-bit seeds as canonical decimal strings to preserve precision in JSON clients. |
| Start and goal | Spawn at XZ `(0, 6)` m. Reach a horizontal radius of 2 m around `(0, −58)` m, beyond the ford. Starting distance is 64 m. |
| Action | Finite `throttle` and `turn` in [−1, 1]. Positive throttle moves along local −Z. Positive turn steers the nose right, even in reverse. Zero throttle and zero turn brake. |
| Decision duration | Hold one action for up to 12 completed physics ticks, or 0.1 simulated seconds. Check for an ending after each tick. |
| Success | On the first tick with distance ≤ 2 m, return `terminated=true` and `reason="goal"`. |
| Time limit | At 3,600 ticks, return `truncated=true` and `reason="time_limit"` unless success occurred on that tick. This external limit is 30 simulated seconds, at most 300 decisions. |
| Reward | Let `d` be horizontal distance in metres. Return `(d_before - d_after) / 64` plus `1` once on success. Use the actual ending tick for partial actions. |

A detour may reach the waypoint without using the ford. This task measures reaching the goal. To teach crossing technique, define a separate task with a required crossing region and physical success criteria. A simulator fault is an error, never an ordinary transition with fabricated reward.

### Observation returned to the policy

Use a fixed shape for every observation, including reset. Return numbers in SI units. Frame axes for sensor vectors are chassis X right, Y up and Z backward.

| Field | Shape and meaning |
| --- | --- |
| `lidar_m` | 16 floats, left to right across 180°. A valid miss is 30 m. Fill missing readings with 0 and check the mask. |
| `lidar_valid` | 16 booleans. False for a dropped beam or a scan that has never run. A valid zero-distance hit stays distinguishable. |
| `lidar_age_ticks` | Completed ticks since sampling. Use −1 before the first scan. An all-dropped scan still has a sample time. |
| `imu_accel_mps2`, `imu_gyro_rad_s` | Two XYZ triples. Acceleration is body-frame specific force, including the stationary gravity response. Use zeros before sampling. |
| `imu_age_ticks` | Same convention as LiDAR. The default IMU samples on every physics tick. |
| `goal_right_forward_m` | Two floats for the supplied navigation cue. Rotate the horizontal world displacement `(goal_x − x, 0, goal_z − z)` into the chassis frame and return `[local.x, −local.z]`. This cue uses simulator pose. Declare it as part of this task. |

**Timestamp the sample inside each sampler.** Add `Option<u64>` sample ticks, cleared on reset. The samplers currently run after physics writeback and before `advance_tick`. When a sample is taken, store `SimControl.tick + 1`. Derive age by subtracting that stamp from completed ticks. With the default periods, LiDAR samples at completed ticks 1, 13, 25 and so on. At tick 12 its age is 11 and the IMU age is 0. Do not silently run physics during reset to fill in sensors.

Keep absolute pose, terrain material, water depth, tire contact count, grade and debug camera data outside the policy schema. In evaluation, omit privileged values from **all** model-visible outputs, including metadata, screenshots and tool descriptions containing answers. A separate developer profile can expose them. Read `DriveTelemetry` directly. The CLI converts yaw to degrees per second and grade to percent for humans.

## 3. Implement exact stepping and reset

Give the Bevy app a single owner. In local mode, create and operate it on the same thread. Send owned commands and replies across a bounded queue between the async MCP handlers and that thread. The worker waits for requests, so real time spent reasoning, awaiting a network reply or reviewing a tool call consumes zero simulation ticks.

1. On first reset, build `headless_app_with(WorldConfig::forest(seed))`. Verify tick zero, pause and set unit time scale. Freeze task and sensor settings for the episode.
2. For a same-configuration reset, set `reset_requested`, clear pending step requests and run one reset update. Verify tick zero, cleared sensor stamps, neutral drive, centered steering and fresh task state. Recreate the app on world or configuration changes for v1. This avoids accidentally retaining previous tuning. Keep the normal interactive reset behavior intact.
3. For a step, check episode ownership, expected tick, action bounds and remaining budget before touching the ECS. Apply the action and run the following logic on the owner. This is pseudocode for headless mode.

```text
before = snapshot()
set DriveInput to the validated action
repeat up to 12 times
    old_tick = SimControl.tick
    set paused = true and step_requested = true
    app.update()
    require SimControl.tick == old_tick + 1
    read the post-physics pose and task state
    stop on goal or the time limit
clear DriveInput and keep the simulation paused
after = snapshot()
compute reward from before and after
commit the result and return the actual tick difference
```

4. Read telemetry and sensors after the update, including `SimSet::Sense` and the counter increment. Reading or recapturing the state must never consume another tick. Keep the final snapshot until reset. Reject subsequent steps after either ending flag.
5. If the clock invariant fails, clear input, mark the episode faulted and require reset. Report the last confirmed tick. Never retry an unknown number of physics ticks automatically.

**First implementation checkpoint.** Write a Rust integration test that calls this interface without a protocol server. Step once, observe twice, verify tick 12, reset and verify tick zero. Repeat an action sequence against the existing one-tick headless runner.

### A measured example for regression tests

A temporary Rust harness exercised the existing simulator with paused single steps, full throttle and zero turn, then reset and repeated the route. It applied the pilot goal and reward above. Both macOS reference runs reached the goal at tick 1,892. The harness called the simulator directly.

| Completed tick | Observed result |
| ---: | --- |
| 0 | Z = 6.0000 m. No LiDAR sample yet. |
| 12 | Z ≈ 5.97153 m. Progress reward ≈ 0.00044489. |
| 120 | Z ≈ 3.70116 m after ten decisions. |
| 1,300 | Z ≈ −42.0023 m, depth ≈ 0.1399 m. This is an internal tick in a decision. |
| 1,892 | Z ≈ −56.0203 m. Decision 158 advances 8 ticks from 1,884. Total undiscounted reward ≈ 1.96907. |

Use the trace to catch overshoot, stale observations and double stepping. Assert the stopping rule and compare with a local reference. Allow for platform and solver differences in exact numerical values.

## 4. Publish four MCP tools first

Keep tool names stable and distinguish the environment API version from the MCP protocol and terrain generator versions. Publish typed JSON input and output schemas with bounds, required fields and unknown-field rejection. Use the SDK to encode `structuredContent` and a compatible text form. Return a separate PNG block only when requested. See the [MCP tools specification](https://modelcontextprotocol.io/specification/2026-07-28/server/tools).

| Tool | Arguments | Result |
| --- | --- | --- |
| `rover_status` | `{}` | API and task versions, mode, capture support, tick rate, action duration, server instance ID, next operation number, active episode ID or null, current tick and state. No advancement. |
| `rover_reset` | `instance_id`, `op`, `task`, `seed`, `expected_episode_id` and `expected_tick` | Validate the old state before replacing it. Return a fresh opaque `episode_id`, tick zero, observation, run settings and next operation number. |
| `rover_observe` | `episode_id` | Last committed snapshot with tick, observation, ending flags, reason and next operation number. No advancement or reward payment. |
| `rover_step` | `instance_id`, `op`, `episode_id`, `expected_tick`, `throttle`, `turn` | A transition with before and after ticks, observation, reward, ending flags, reason and next operation number. |

Use read-only annotations for status and observe. Explain in the reset description that it replaces an episode. Mark step as state-changing. Keep the tool list stable for each launch mode. Status describes which capabilities are usable.

### Example exchange

These examples show **tool arguments and structured data**. The client SDK supplies the JSON-RPC envelope. A real client copies identifiers and counters from replies. Assume the initial status reported instance `s1`, operation 1 and no active episode.

Call `rover_reset` with the following arguments.

```json
{
  "instance_id": "s1",
  "op": 1,
  "expected_episode_id": null,
  "expected_tick": 0,
  "task": "reach_north_v1",
  "seed": "12345"
}
```

Suppose the returned episode ID is `e1`. Its initial observation has no sensor samples and a goal cue of `[0, 64]`. Call `rover_step` once.

```json
{
  "instance_id": "s1",
  "op": 2,
  "episode_id": "e1",
  "expected_tick": 0,
  "throttle": 1.0,
  "turn": 0.0
}
```

The proposed response below uses rounded values from the Rust harness. The envelope and timestamp fields illustrate the proposed API.

```json
{
  "api_version": 1,
  "instance_id": "s1",
  "episode_id": "e1",
  "next_op": 3,
  "from_tick": 0,
  "tick": 12,
  "ticks_advanced": 12,
  "observation": {
    "lidar_m": [13.931, 30, 30, 11.704, 20.127, 30, 30, 30, 30, 30, 30, 30, 10.124, 19.973, 21.424, 30],
    "lidar_valid": [true, true, true, true, true, true, true, true, true, true, true, true, true, true, true, true],
    "lidar_age_ticks": 11,
    "imu_accel_mps2": [0.03121, 10.00584, -5.57960],
    "imu_gyro_rad_s": [-0.003955, -0.000500, -0.000716],
    "imu_age_ticks": 0,
    "goal_right_forward_m": [0.000723, 63.971527]
  },
  "reward": 0.00044489,
  "terminated": false,
  "truncated": false,
  "reason": null
}
```

A subsequent `rover_observe` with `{"episode_id":"e1"}` must return tick 12. The next action uses `op=3` and `expected_tick=12`.

### Prevent double steps and accidental resets

Give one local client exclusive control of one world. Keep the operation counter on the simulation owner and increment it across resets. Issue a fresh random instance ID on restart. Episode and instance IDs identify state. They do not authenticate clients.

1. Serialize commands on the owner. Start with a small bounded queue and one mutation in flight. Validate the caller, instance and input schema.
2. Before checking the live tick, check the last committed operation. An exact retry with the same number, tool and normalized arguments gets the cached result. Different arguments under that number return `operation_conflict`. Reject older numbers and skipped numbers. A single cached reply suffices for a sequential client.
3. For a new operation, validate the active episode and expected tick. Use `null` and 0 only for the first reset. Reject stale requests before changing anything. Commit the operation number and its result together. Validation errors consume no ticks or operation numbers.
4. If the client times out after dispatch, finish the accepted bounded action, cache the result and pause. Recover by retrying the exact request or checking status. A new instance means the old session is lost. On disconnect, release the controller and freeze any attached viewer.
5. Report application errors such as `stale_episode`, `tick_conflict`, `episode_finished`, `busy` and `capture_unavailable` as tool failures with `isError=true`, a short recovery instruction and safe current state. Use SDK protocol errors for malformed protocol requests. Never encode a failed operation as a successful zero-reward transition.

## 5. Implement the local MCP server

Use a dedicated executable named `rusty-engine-mcp`. A local client starts it over standard I/O. No listening port, desktop permission or GPU is necessary for sensor-only runs. Keep one process alive for the whole interaction. Separate launches produce separate environments.

1. Merge the following entries into [Cargo.toml](Cargo.toml). Preserve existing sections. The `default-run` setting keeps ordinary `cargo run` unambiguous. This manifest sketch follows the [official Rust SDK](https://github.com/modelcontextprotocol/rust-sdk) and [rmcp feature list](https://docs.rs/rmcp/latest/rmcp/). Resolve compatible versions when implementing, review the lockfile diff and keep the tested lockfile.

```toml
[package]
default-run = "rusty-engine"

[[bin]]
name = "rusty-engine-mcp"
path = "src/bin/rusty-engine-mcp.rs"
required-features = ["mcp"]

[features]
mcp = ["dep:rmcp", "dep:tokio", "dep:serde", "dep:serde_json", "dep:schemars"]

[dependencies]
rmcp = { version = "3", optional = true, default-features = false, features = ["server", "macros", "schemars", "transport-io", "base64"] }
tokio = { version = "1", optional = true, features = ["rt-multi-thread", "macros", "sync", "io-std", "time"] }
serde = { version = "1", optional = true, features = ["derive"] }
serde_json = { version = "1", optional = true }
schemars = { version = "1", optional = true }
```

2. Define typed tool parameters, schema generation and a small SDK router. Recheck numeric ranges, finiteness, ID lengths and seed overflow in Rust. Keep framework-specific wrappers outside the simulator. Set conservative request and reply size limits.
3. Run an owner thread with a bounded channel and per-request reply channels. Construct the Bevy app on that thread. Route the four tools to the shared episode implementation. Shut down on stdin EOF, release the worker and join it. Fail clearly if a worker stops responding.
4. Reserve stdout exclusively for MCP messages. Route diagnostics and logging to stderr. Exercise server discovery, listing and calls with a real client. Let the SDK handle protocol negotiation, including any supported legacy initialization. Record the versions actually tested. See [stdio transport](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports/stdio) and [version compatibility](https://modelcontextprotocol.io/specification/2026-07-28/basic/versioning).
5. After adding the source and manifest entries, resolve dependencies once without `--locked`, then use locked builds. The following commands are for the **future implementation**.

```sh
cargo check --no-default-features --features mcp --bin rusty-engine-mcp
cargo build --locked --release --no-default-features --features mcp --bin rusty-engine-mcp
cargo test --locked --no-default-features --features mcp
cargo test --locked --no-default-features
cargo test --locked
cargo clippy --locked --no-default-features --features mcp --all-targets -- -D warnings
cargo fmt --all -- --check
```

Keep the binary dependency tree free of viewer-only dependencies in local mode. Add an integration test that spawns the compiled binary with pipes, calls all four tools through a client and closes stdin. Check every line on stdout and enforce a shutdown timeout.

## 6. Connect a user and run an episode

After the server exists, test it with the [MCP Inspector](https://modelcontextprotocol.io/docs/tools/inspector). Use a supported Node version and a reviewed Inspector release. Launch the interactive Inspector **once** from the repository root.

```sh
npx @modelcontextprotocol/inspector "$PWD/target/release/rusty-engine-mcp"
```

Select stdio, connect, inspect the input schemas, then run status → reset → step → observe in that same connection. Check the returned tick. Repeat the identical step and confirm it still reports tick 12. Reconnecting between tools would discard the process-owned world.

### Example Codex client configuration

Distribute a tested release binary for each supported OS and architecture. For a local build, replace the example path with the absolute path to the release binary. In Codex, use **Settings → MCP servers → Add server** with STDIO or use the following TOML entry in the user's configuration. Keep personal paths out of shared repository configuration. See [Codex MCP setup](https://learn.chatgpt.com/docs/extend/mcp?surface=cli).

```toml
[mcp_servers.rusty_engine]
command = "/absolute/path/to/rustyEngine/target/release/rusty-engine-mcp"
args = ["--mode", "local"]
```

Restart the configured server and check `/mcp` where supported. For another MCP client, use its stdio command and arguments fields. If the process exits immediately, run the Inspector against the same executable, inspect stderr and check the client's allowed local tools. A cloud-only client may need a separately hosted service.

**First user prompt**

> Use the RustyEngine tools. Check the server status. If an episode already exists, report its status and stop. Otherwise start reach_north_v1 with seed 12345. Advance one decision at full throttle with zero turn. Read the observation twice. Report both ticks, the nearest valid LiDAR distance, the scan age and the step reward. Stop there.

With the measured baseline, expect both reads to show tick 12, the nearest valid beam near 10.124 m, scan age 11 and a step reward near 0.000445. The duplicate reads should leave the operation counter at 3.

For the full route, use this client logic. Read the actual returned step size on every iteration.

```text
state = status()
episode = reset_if_idle(state, task="reach_north_v1", seed="12345")
while episode is active
    action = policy(episode.observation)
    result = step(episode.instance_id, episode.next_op, episode.episode_id, episode.tick, action)
    record(episode.observation, action, result)
    episode = result
    if result.terminated or result.truncated: break
```

For a cheap regression run, make `policy` always return `[1, 0]`. A scripted client can perform this loop without spending a model call per movement. Later, add a bounded batch tool if measurements justify it. Return each transition and stop at the first ending.

## 7. Connect the live GPU viewer

After local MCP works, add visual review on the user's GPU. The current headless runner builds no rendered frame. Attaching to a viewer lets the agent see the same terrain, materials and LOD transitions as the user, even when the agent's shell has no graphics device.

### Proposed startup sequence

1. Build the viewer with an optional `agent-viewer` feature. Start it in a graphics-capable desktop session. Enable the connection explicitly and show an on-screen control indicator with a local **Take back control** action.
2. Have the viewer create a private, per-user local endpoint. Use a Unix domain socket in a private runtime directory on macOS or Linux and an ACL-restricted named pipe on Windows. Use a per-launch pairing credential, keep it out of model messages and logs, and require local approval before control. Reject a second controller.
3. Start the MCP executable in attach mode. It forwards the same typed commands to the viewer. Let the viewer own the episode handle, operation counter and retry cache. Report the viewer's seed, build and adapter in the developer status. Fail clearly on incompatible versions, disconnect or missing GPU. Never silently switch to a fresh headless episode. For v1, require the same forest seed and task configuration in attach mode. Keep a manually driven run available for inspection, and require an explicit reset before scoring a new agent episode.
4. Prefer a small typed command protocol. Bevy's [remote protocol example](https://bevy.org/news/bevy-0-15/#bevy-remote-protocol-brp) is another integration option. Keep generic entity mutation, arbitrary file paths, shell execution and open network listeners out of the agent interface.

The following illustrates the **proposed** commands. The first launch creates the named endpoint. The second line represents the command and arguments the MCP client would launch.

```sh
cargo run --locked --features agent-viewer -- --world forest --seed 12345 --agent-endpoint forest-demo
/absolute/path/to/rusty-engine-mcp --mode attach --endpoint forest-demo
```

### Apply commands through ECS

- Add an inbox to the viewer. While an agent owns control, pause the virtual clock at unit time scale and suppress WASD, inspector playback, reset and configuration edits that would override a command. Keep the user takeover action available. Queue the first requested tick only after reset has completed.
- Before `update_clock` in `First`, request at most one fixed tick per viewer update for the initial implementation. Never call `app.update()` inside an ECS system. Collect post-step results after the fixed schedule, stop on task completion, and keep drawing while idle. Compare against local mode after every decision.
- On takeover or connection loss, stop before the next tick, clear the remaining queue and neutralize input. Invalidate the old control lease. An interrupted action must report its completed tick count through recovery status. Do not resume an abandoned command when another agent connects.

### Capture what the GPU renders

Add `rover_capture(episode_id, expected_tick, view)` only for explicitly enabled visual sessions. Start with fixed presets such as `follow`, `ford_side` and `overview`. Keep developer views separate from a future camera-based learning task.

1. Reserve the paused state until capture completes. Validate episode and tick. Reposition the existing orbit camera before `VisualStream`. The current system expects a single 3D camera.
2. For a settled image, wait for `VisualChunks.pending == 0`, zero new uploads, no remaining fades and ready render pipelines. Add a fade count or readiness flag to [forest_view.rs](src/plugins/forest_view.rs). The current budget is four tile uploads per update and eight fade frames. Set a timeout and return a useful error if readiness never arrives.
3. Use Bevy's [primary-window screenshot API](https://bevy.org/examples/window/screenshot/). Await `ScreenshotCaptured`, verify the frame matches the requested episode and tick, and encode a size-limited PNG. Include tick, view, actual pixel dimensions, camera pose and capture status. State whether the inspector is visible. A learning camera must exclude the inspector, minimap and debug overlays.
4. Return the image as MCP image content plus structured metadata. Limit concurrent readbacks and image size. For a caller without image support, return an explicit capability message. Restore the previous camera afterward. No physics may advance while waiting.
5. Test spawn, the ford near Z = −42 m and the far bank. Use a separate developer replay for exact internal ticks 1,300 and 1,960. The pilot ends earlier than 1,960 and its 12-tick decisions do not land on 1,300. Capture a short burst during a detail change as well as settled images. Look for vanishing tiles, water gaps, wrong shadows and black frames.

Track CPU streaming time, frame interval and GPU cost separately. The [existing diagnostics](src/plugins/ui.rs) count chunks and CPU work. Use [Apple's Metal tools](https://developer.apple.com/documentation/xcode/analyzing-the-performance-of-your-metal-app) for GPU utilization on macOS. Benchmark without capture overhead, then measure the cost of capture separately.

## 8. Train and evaluate a policy

### Start with a repeatable learning loop

1. Use the fixed straight drive as a wiring test. Compare it against idle and random policies. A rover can solve this specific seed by holding forward. That result alone says little about navigation.
2. Add a separately versioned task with reachable goals on different routes, such as the east spur and the north trail. Validate goals per seed, including clearance and a traversable route. Some landmarks are deliberately fixed across seeds. Hold out both route configurations and world seeds.
3. Record one transition per decision. Save task, schema, generator and engine versions, configuration, seed, action, pre- and post-observations, elapsed ticks, reward, both ending flags and reason. Keep run identity out of the policy input. Write logs to an application-controlled directory only when enabled.
4. Have the user's training code consume transitions, update a policy and save checkpoints. Evaluate frozen checkpoints on held-out episodes. Report success rate, simulated time to goal, return, timeout rate and decisions per wall-clock second. Compare against the scripted baseline under identical settings.
5. Measure end-to-end step latency with the Rust API, MCP and the viewer independently. If training throughput matters, use the direct wrapper below. For parallel experiments, start with one isolated worker process per environment and cap concurrency based on measured CPU and memory use.

### Optional Gymnasium adapter

Expose the shared Rust episode code through a native binding such as PyO3. Keep the Bevy owner thread and avoid duplicating reward or reset logic in Python. Follow [Gymnasium's environment API](https://gymnasium.farama.org/api/env/) and [time-limit guidance](https://gymnasium.farama.org/tutorials/gymnasium_basics/handling_time_limits/).

| Gymnasium call | Mapping |
| --- | --- |
| `reset(seed=..., options=...)` | Call `super().reset(seed=seed)`. Define and log a reproducible mapping to the world seed, with an explicit world-seed option for replay. Return `(observation, info)`. |
| `step(action)` | Use a float32 `Box` of shape `(2,)` bounded by −1 and 1 in throttle, turn order. Return `(observation, reward, terminated, truncated, info)`. |
| `observation_space` | Define a `Dict` with the exact fields above. Use float32 arrays, a 16-element binary validity mask and signed integer ages that can represent −1. Verify reset and partial terminal steps belong to the space. |
| `render()` | Advertise RGB only if an actual renderer supplies a frame for this environment. Keep diagnostic camera views separate. |
| `close()` | Stop work, release the app, join workers and allow repeated close calls. |

Run [`gymnasium.utils.env_checker.check_env`](https://gymnasium.farama.org/api/utils/) and a parity test across Rust, MCP and Python with identical action sequences. Define whether observation normalization happens inside the task or the policy. Preserve the final observation on truncation for algorithms that bootstrap at external time limits.

Today the sensor RNG streams are derived from tick and sensor type. Changing the terrain seed does not independently randomize sensor noise. If training requires independent noise draws, add a separate sensor seed, retain a compatible default and record it in each replay.

## 9. Ship in verifiable increments

| Increment | Deliverable | Evidence required before release |
| --- | --- | --- |
| A · Episode core | Rust actions, observations and pilot task | No drift while idle. Reset clears sensors. One decision advances 12 ticks. Goal reached mid-action stops immediately. An idle run times out at tick 3,600. |
| B · Local MCP | Standalone server and client setup | Inspector and one real agent connect. Two simultaneous step requests for the same state advance once. Invalid inputs, delayed retries, duplicate resets and stale handles leave the correct world intact. Separate processes stay isolated. |
| C · Visual control | Attached viewer and PNG tool | On a GPU machine, capture the same tick before and after a camera change. Validate frame content, ownership, timeout, local takeover and loss of connection. Confirm the next physical state matches headless. |
| D · Learning | Versioned tasks, logs and Gymnasium binding | Validate spaces, compare transitions, benchmark throughput and evaluate against baselines on unseen routes. |
| E · Hosted access, if needed | Isolated service for remote users | Authenticate users, authorize each episode, bound concurrent jobs, images, memory and lifetime, and verify cross-user isolation and worker cleanup. |

For E, use [Streamable HTTP](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports/streamable-http) with transport security, origin validation and the [MCP authorization model](https://modelcontextprotocol.io/specification/2026-07-28/basic/authorization). Keep local HTTP development bound to loopback. Never expose the desktop viewer's private endpoint directly. A hosted offering needs its own worker lifecycle and quota policy.

### Troubleshooting during integration

| Symptom | First check |
| --- | --- |
| Tools appear but the rover keeps resetting | Verify the client keeps one stdio process alive and the instance ID is unchanged. |
| Messages fail to parse | Capture stdout in a test. Remove CLI banners, tracing and other text from the protocol stream. |
| One action moves twice | Look up the operation number, cached response and tick precondition on the owner thread. |
| A scan appears old | Inspect sample tick, period and validity mask before treating it as a rendering fault. |
| Rover turns differently in the viewer | Check keyboard ownership, time scale, actual fixed ticks and the sign and units of yaw. |
| The image shows another location | Check attach mode, episode ID, camera, stream readiness and the tick at readback. |
| Training return improves only on seed 12345 | Compare with the straight-line policy and test unseen routes as well as unseen seeds. |

**First handoff.** Implement A and B together, leaving a working local release binary and a recorded client transcript. Keep existing simulator commands working. Then implement C against that same contract so the user can watch an agent cross the river and request a real frame. Use the measured performance and training use cases to prioritize D and E.
