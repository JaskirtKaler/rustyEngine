# Drive the forest over MCP

An MCP client starts one `rusty-engine-mcp` process over standard I/O. Pick the mode for your drive.

| Mode | Where the rover lives | Good for |
| --- | --- | --- |
| `--mode attach --endpoint forest-demo` | The forest you see in the desktop window | Watching a GPT agent drive, taking rendered screenshots and taking back control |
| `--mode local` (default) | A private headless simulation inside the server | Replaying actions and evaluating sensor policies without a GPU |

## Watch a live drive

Run from the repository root. Build the server once and rebuild after changes. Launch the viewer from a desktop session with GPU access, such as Terminal on the Mac.

```sh
cargo build --locked --release --no-default-features --features mcp --bin rusty-engine-mcp
cargo run --locked --features agent-viewer -- --world forest --seed 12345 --agent-endpoint forest-demo
```

Leave the viewer open. Choose **one controller** below. The endpoint belongs to the local OS user. The viewer permits one connection at a time. Rebuild both binaries and restart the viewer and client together after upgrading to private link v3.

To restrict every incoming controller, select **Limit new agents to sensors only** in the viewer before connecting. The viewer applies the narrower of that limit and the relay's request. The inspector shows the resulting profile and capabilities before you approve. To change permissions, disconnect, adjust the limit and reconnect. While approval is pending, status returns only `{"mode":"attach","controller":"pending"}`. The private handshake negotiates the protocol and profile without exposing the world seed.

### Connect GPT through Codex

1. In a second terminal at the repository root, get the absolute path with `printf '%s\n' "$PWD/target/release/rusty-engine-mcp"` on macOS or Linux. The Windows executable ends in `.exe`.
2. In the [Codex MCP settings](https://learn.chatgpt.com/docs/extend/mcp?surface=cli), add a stdio server called `rusty_live`. Use the executable path as one value, even if it contains spaces. Set the four arguments in the order below. Alternatively, put this in the project's trusted `.codex/config.toml` after replacing the path. Keep machine-specific paths out of version control.

```toml
[mcp_servers.rusty_live]
command = "/absolute/path/to/rustyEngine/target/release/rusty-engine-mcp"
args = ["--mode", "attach", "--endpoint", "forest-demo"]
```

3. Restart the connection with the viewer open. Check that `rusty_live` offers five tools, including `rover_capture`. If you also have a headless `rusty_engine` entry, use only the tools under `rusty_live` for this run.
4. When the viewer displays a request from the connection you just started, check the profile and click **Allow control**. Read status again. The example below needs `profile` set to `developer`. The first reset will replace the current manual drive. The inspector shows the latest throttle, turn and distance to the goal. To stop, click **Take back control** or press **Esc**. Disconnecting also leaves the viewer paused. Each new connection needs approval.

Try this prompt in the connected chat.

> Drive the rover I can see in Rusty Engine. Use the rusty_live MCP tools only. Call rover_status and verify attach mode. Wait for my approval in the viewer. If an episode is already active, report it and stop. Otherwise reset reach_north_v1 with the viewer_seed from status. Drive toward the waypoint until the episode ends. At each decision use the goal's right and forward components and the LiDAR mask to choose throttle and steering. Use the latest next_op and tick. Stop if I reclaim control. Capture a ford_side frame when the goal is about 16 m ahead and an overview when you arrive. Show me the images, final tick and outcome.

The live window draws continuously. Each decision advances up to 12 physics ticks, one per viewer update. The rover holds still while the model thinks or the client awaits approval. At 60 viewer updates per second, 0.1 simulated seconds takes at least 0.2 wall-clock seconds. For smoother continuous movement, the example below makes the next decision locally.

### Navigate with the rover camera and LiDAR

Use the same viewer and replace the `args` line in the Codex configuration above. Reconnect and click **Allow control**. Use the same endpoint name in both processes.

```toml
args = ["--mode", "attach", "--endpoint", "forest-demo", "--sensors-only"]
```

With `profile` set to `sensors_only`, reset with the literal string `"0"`. This placeholder always reuses the current forest. The viewer keeps its seed private and allows only `first_person` after reset. Observations contain just `lidar_m`, `lidar_valid` and `lidar_age_ticks`. The viewer omits the goal vector, IMU, settings and reward even on retries. Operation numbers, timing, episode and ending information remain available. The relay also filters responses and advertises only the permitted fields and views.

This protects data sent through the viewer connection. For a blind navigation evaluation, isolate the policy from shell, files and desktop tools. Keep reports, captures, public replay scripts and training seeds outside its environment. Use held-out layouts and goals.

> Use only rusty_live. Wait for approval and check that rover_capture lists only first_person. If idle, reset with seed "0". Inspect the first_person image at the returned tick. Pick a gap off the dirt path and drive through the trees using the camera and valid LiDAR ranges. Take small steps near obstacles and recheck the image after turning. Stop in a clearing or if I take back control.

1. After reset, call `rover_capture` with `view` set to `"first_person"`, the returned `episode_id` and the latest `tick` as `expected_tick`. A capture returns one 960 × 540 RGB PNG at that tick. It consumes no physics ticks or operations.
2. The lens sits 0.65 m forward and 0.44 m above the chassis origin. It follows chassis pitch and roll with a 9° downward tilt and 64° vertical field of view. It omits the inspector, map, debug lines and absolute pose. The two camera pose fields are null. You can press **V** to preview the mount in the viewer or keep watching from outside. The desktop inspector stays available.
3. At reset the scan is unsampled (`lidar_age_ticks = -1`). If the camera shows room, make a short, slow first step. Read the 16 beams left to right across 180°. Ignore invalid beams. A valid 30 m reading is the range limit. The scan can predate the image by up to 11 ticks with default settings. Check the image for obstacles between beams and for slopes where the scanner can hit the ground.

To test this mode without a model, disconnect other controllers and run the example below. Approve the connection. It resets the viewer, checks the first scan after one low-throttle step and saves `0000-first_person.png` and `0012-first_person.png` under `target/agent-captures/<episode_id>/`.

```sh
cargo run --locked --no-default-features --features mcp-client --example forest_agent -- --endpoint forest-demo --first-person
```

### Test the trained MK1 controller

Follow the [Forest Scout launch steps](../../README.md#train-the-mk1-to-compensate-for-drive-loss). The `--adaptive MODEL.json` option loads the model before requesting control and asks for `sensors_only`. It waits up to ten minutes for approval and resets the viewer once. It requires a new settled `first_person` frame and a matching scan at each decision. A reported range outage is usable input. A missing reply, a stale sample or an invalid image ends the run without another step.

Each line on stdout records a decision at its starting tick or the final outcome. `pull_left` means the rover appears to pull left, so the command turns right. `scan_lost` remains visible during a steering correction. A `stopped` outcome leaves the simulation paused. The optional `--capture` flag saves onboard images at mode changes, every 20 decisions and at the end. Omitting it disables recording while retaining the same camera input. See the [trainer](../../examples/train_forest.rs) and [evaluation results](../materials/scout-evaluation.json).

### Watch the Rust example controller

With the same viewer open and other controllers disconnected, run this in a second terminal.

```sh
cargo run --locked --no-default-features --features mcp-client --example forest_agent -- --endpoint forest-demo --capture
```

Click **Allow control** within 90 seconds. The example uses the viewer's current seed, starts a fresh episode and drives using a fixed Rust policy. It works without GPT or a model API key. Add `--straight` to disable the steering challenge. Omit `--capture` for an uninterrupted demo.

With capture enabled, check the PNGs under `target/agent-captures/<episode_id>/`. Expect a follow view at spawn, two views at the ford and an overview at the end. The two ford filenames should have the same tick. Look for the same rover position and crossing from the follow and side cameras. These are screenshots of the viewer including the inspector.

The example recorder counts files under `target/agent-captures` relative to the working directory, including one level of episode folders. It stops before the next file would exceed 256 MiB. Run one recorder at a time. Archive old episodes outside this directory to make space. Existing files are preserved.

### Check a live session

| Symptom | What to check |
| --- | --- |
| The tool list has only four items | The client is in local mode or running an older executable. Rebuild, point it to the new release binary and restart the connection. |
| Can't attach | Check the viewer is open, both processes use the same OS account and endpoint name, and another client hasn't reserved the connection. Close the example or disconnect the other server. |
| The rover won't move | Verify `controller` is `approved`, then reset with `viewer_seed` for developer access or `"0"` for sensors only and send `rover_step`. |
| No visible 3D scene | Launch the viewer where a graphics adapter is available. The attached process forwards commands. Running it alone cannot create a rendered window. |
| Capture is unavailable | Check `capture_supported`, keep the window visible and let the terrain finish loading. Retry with the same episode and current tick. |

## Run the headless example

Run these commands at the repository root. The first builds the server. Each subsequent command starts a new server, drives one episode and reports the outcome.

```sh
cargo build --locked --release --no-default-features --features mcp --bin rusty-engine-mcp
cargo run --locked --no-default-features --features mcp-client --example forest_agent
cargo run --locked --no-default-features --features mcp-client --example forest_agent -- --straight
```

The [example](../../examples/forest_agent.rs) uses the Rust MCP SDK as a client. It holds full throttle, deliberately turns right for the first three actions, then uses the goal cue and measured gyroscope Y to correct its heading. The straight run removes the initial turn and all steering feedback. Both use fixed rules and seed `12345`. Neither trains a model or demonstrates general obstacle avoidance.

## Connect a headless coding agent

Choose a standard I/O server in your MCP client. Set its command to the absolute path of the compiled executable, keeping the path as one value even if it contains spaces. The arguments are optional. For [Codex](https://developers.openai.com/codex/mcp/), the corresponding configuration is

```toml
[mcp_servers.rusty_engine]
command = "/absolute/path/to/rustyEngine/target/release/rusty-engine-mcp"
args = ["--mode", "local"]
```

On Windows use the path to `rusty-engine-mcp.exe`. Restart the connection and check for the four tools below. Do not launch a new process between calls. Reconnecting discards the previous episode.

Try this prompt in a connected client.

> Check rover_status. If a session has an episode, report its state and stop. Otherwise reset reach_north_v1 with seed "12345", step once at throttle 1 and turn 0, then observe twice. Report each tick, the nearest valid LiDAR reading, its age, the reward from the step and the next operation number.

## Environment API v1

| Tool | Inputs | Behavior |
| --- | --- | --- |
| `rover_status` | `{}` | Returns the current instance, operation counter, active episode or null, state, tick and capabilities. |
| `rover_reset` | `instance_id`, `op`, `expected_episode_id`, `expected_tick`, `task`, `seed` | Replaces the episode after checking the previous state. Use the task from status and a canonical unsigned 64-bit decimal seed string. |
| `rover_step` | `instance_id`, `op`, `episode_id`, `expected_tick`, `throttle`, `turn` | Applies controls in [−1, 1] for at most 12 ticks at 120 Hz. Positive turn points the nose right. Returns actual ticks advanced, reward, observation and ending flags. |
| `rover_observe` | `episode_id` | Reads the last snapshot, including the final state. No reward or time advancement. |
| `rover_capture` (attach only) | `episode_id`, `expected_tick`, `view` | Returns a PNG image block and metadata for `first_person`, `follow`, `ford_side` or `overview`. Leaves the tick and operation counter unchanged. |

These descriptions cover the default tool set. [Camera and LiDAR mode](#navigate-with-the-rover-camera-and-lidar) restricts the views and observation fields and omits reward.

1. Copy the latest `next_op` into `op` and `tick` into `expected_tick`. On reset, supply the current `episode_id` as `expected_episode_id`, including an explicit null when idle. Reset issues a new handle. The counter continues across resets.
2. Use the returned `observation` as the policy input. The 16 LiDAR beams span left to right. Use `lidar_valid` to distinguish missing values from hits. Sensor age is −1 when no sample is available. The two-element goal cue gives right and forward displacement in metres in the chassis frame. IMU readings use X right, Y up and Z backward.
3. Stop on `terminated` (within 2 m of the north waypoint) or `truncated` (3,600 completed ticks). Progress reward is the decrease in horizontal distance divided by 64. Reaching the goal pays one additional point on the first successful tick.
4. If a reply is lost, retry the **identical** last mutation or query status. Only the last mutation is cached. A duplicate reply repeats its reward, so count it once. A wrong instance, stale handle, skipped operation or conflicting request cannot advance the world. An application error sets `isError`. Read the error code and recovery message. A simulation fault requires reset.

In an E08 electrical trial, loss of power clears that sensor's samples immediately. Until the next powered poll, `lidar_age_ticks` or `imu_age_ticks` is −1. Ignore the corresponding zero placeholders. All unavailable LiDAR beams have `lidar_valid` set to false. A powered scan with every beam dropped still has a nonnegative age. If the camera is unavailable, `first_person` returns `capture_unavailable` without advancing time. The waypoint, reward and ending rules stay the same even if the rover loses all power. Battery and branch diagnostics stay local to the evaluator and operator.

With approved developer access, status reports both the episode `tick` and the displayed `viewer_tick`. You can inspect a paused manual run before replacing it. Call `rover_capture` with `episode_id` set to null, `expected_tick` copied from `viewer_tick` and `view` set to `"first_person"`. Reset still uses the idle episode tick of zero. Once reset completes, the episode and viewer ticks agree. Check the returned tick, view and dimensions alongside each image. Only the developer views return a world-space camera pose.

The server serializes calls through a bounded queue. The SDK accepts request lines up to 64 KiB. Normal results are capped at 32 KiB. A capture can also include a PNG up to 3 MiB, scaled to fit 1280 × 768. A timeout can leave the outcome of an accepted action uncertain. Check status or retry the identical operation before continuing. After a takeover or disconnect, read the interrupted action's progress locally in the inspector. A new controller starts idle and needs fresh approval.

## Recorded local runs

Tested on Apple Silicon with Rust 1.100.1 and `rmcp` 3.14.0. The [MCP Inspector](https://github.com/modelcontextprotocol/inspector) 2.19.0 connection client (`mcpdo`, Node 24.24.0) negotiated MCP 2026-07-28. The [process tests](../../tests/mcp_server.rs) also exercised initialization with MCP 2025-11-25. The transcripts below contain tool arguments and structured replies. The duplicated text representation and protocol framing are omitted. Instance and episode IDs have been replaced with placeholders.

- [Inspector session](inspector-session.jsonl) shows the first decision at tick 12 with reward 0.00044489 and nearest valid beam 10.12355 m. Two reads 61.85 seconds apart returned identical observations with LiDAR age 11, IMU age 0 and `next_op=3`. Retrying operation 2 returned the same transition. Operation 3 continued to tick 24. The `wall_s` values mark elapsed wall time at response recording.
- [Independent agent session](agent-session.jsonl) records a separate agent using Inspector to make 21 decisions. After steering right it used the goal bearing and gyro to steer back, reducing the absolute bearing error from a peak of 9.79° to 0.089° at tick 252. It stopped there with the episode still active.

The release server also completed both full routes using the Rust example client. Exact solver results may vary across platforms.

| Pilot run | Decisions | Last action | Final tick | Simulated time | Return | Outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Heading feedback, 52 steering corrections | 161 | 1 tick | 1,921 | 16.01 s | 1.968970 | Goal |
| Straight reference | 158 | 8 ticks | 1,892 | 15.77 s | 1.969066 | Goal |

## Verify a change

```sh
cargo test --locked --no-default-features --features mcp
cargo test --locked --features agent-viewer
cargo test --locked --no-default-features --features mcp-client --example forest_agent
cargo test --locked --no-default-features
cargo test --locked
cargo clippy --locked --no-default-features --features mcp --all-targets -- -D warnings
cargo clippy --locked --no-default-features --features mcp-client --all-targets -- -D warnings
cargo fmt --all -- --check
```

The [episode tests](../../tests/agent_episode.rs) compare decisions to an independent single-tick simulation and check goal and time-limit behavior. The [process tests](../../tests/mcp_server.rs) check discovery, concurrent retries, invalid arguments, stale handles, process isolation, image blocks and shutdown on EOF.

The [viewer tests](../../src/viewer/agent/tests.rs) exercise the local connection, approval, takeover and a full drive through the forest. [Capture tests](../../src/viewer/capture.rs) supply pixels in place of GPU readback. For a desktop check, run the example with `--capture`, inspect both ford views at the same tick, then run it again and take back control mid-drive. Confirm the tick stops and the next controller needs approval.
