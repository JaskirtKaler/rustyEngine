# Drive the forest over MCP

Each client launches one local `rusty-engine-mcp` process over standard I/O. The process starts idle, owns one headless forest at a time and exits when the client closes stdin. No GPU, port, API key or desktop session is needed for the simulation. The desktop viewer remains independent. Viewer attachment and screenshots are later milestones in the [design guide](../../MCP_AGENT_GUIDE.md).

## Run the example

Run these commands at the repository root. The first builds the server. Each subsequent command starts a new server, drives one episode and reports the outcome.

```sh
cargo build --locked --release --no-default-features --features mcp --bin rusty-engine-mcp
cargo run --locked --no-default-features --features mcp-client --example forest_agent
cargo run --locked --no-default-features --features mcp-client --example forest_agent -- --straight
```

The [example](../../examples/forest_agent.rs) uses the Rust MCP SDK as a client. It holds full throttle, deliberately turns right for the first three actions, then uses the goal cue and measured gyroscope Y to correct its heading. The straight run removes the initial turn and all steering feedback. Both use fixed rules and seed `12345`. Neither trains a model or demonstrates general obstacle avoidance.

## Connect a coding agent

Choose a standard I/O server in your MCP client. Set its command to the absolute path of the compiled executable, keeping the path as one value even if it contains spaces. The arguments are optional. For [Codex](https://developers.openai.com/codex/mcp/), the corresponding configuration is

```toml
[mcp_servers.rusty_engine]
command = "/absolute/path/to/rustyEngine/target/release/rusty-engine-mcp"
args = ["--mode", "local"]
```

On Windows use the path to `rusty-engine-mcp.exe`. Restart the connection and check for the four tools below. Do not launch a new process between calls. Reconnecting discards the previous episode.

Try this prompt in a connected client.

> Check rover_status. If a session has an episode, report its state and stop. Otherwise reset reach_north_v1 with seed "12345", step once at throttle 1 and turn 0, then observe twice. Report each tick, the nearest valid LiDAR reading, its age, the reward from the step and the next operation number.

### Environment API v1

| Tool | Inputs | Behavior |
| --- | --- | --- |
| `rover_status` | `{}` | Returns the current instance, operation counter, active episode or null, state, tick and capabilities. |
| `rover_reset` | `instance_id`, `op`, `expected_episode_id`, `expected_tick`, `task`, `seed` | Replaces the episode after checking the previous state. Use the task from status and a canonical unsigned 64-bit decimal seed string. |
| `rover_step` | `instance_id`, `op`, `episode_id`, `expected_tick`, `throttle`, `turn` | Applies controls in [−1, 1] for at most 12 ticks at 120 Hz. Positive turn points the nose right. Returns actual ticks advanced, reward, observation and ending flags. |
| `rover_observe` | `episode_id` | Reads the last snapshot, including the final state. No reward or time advancement. |

1. Copy the latest `next_op` into `op` and `tick` into `expected_tick`. On reset, supply the current `episode_id` as `expected_episode_id`, including an explicit null when idle. Reset issues a new handle. The counter continues across resets.
2. Use the returned `observation` as the policy input. The 16 LiDAR beams span left to right. Use `lidar_valid` to distinguish missing values from hits. Sensor age is −1 until the first sample. The two-element goal cue gives right and forward displacement in metres in the chassis frame. IMU readings use X right, Y up and Z backward.
3. Stop on `terminated` (within 2 m of the north waypoint) or `truncated` (3,600 completed ticks). Progress reward is the decrease in horizontal distance divided by 64. Reaching the goal pays one additional point on the first successful tick.
4. If a reply is lost, retry the **identical** last mutation or query status. Only the last mutation is cached. A duplicate reply repeats its reward, so count it once. A wrong instance, stale handle, skipped operation or conflicting request cannot advance the world. An application error sets `isError`. Read the error code and recovery message. A simulation fault requires reset.

Calls are serialized by an owner thread with eight queue slots. The SDK accepts request lines up to 64 KiB. Tool results are capped at 32 KiB. A 30-second wait timeout does not cancel an accepted action. An episode can remain paused between requests indefinitely.

## Recorded local runs

Tested on Apple Silicon with Rust 1.100.1 and `rmcp` 3.14.0. The [MCP Inspector](https://github.com/modelcontextprotocol/inspector) 2.19.0 connection client (`mcpdo`, Node 24.24.0) negotiated MCP 2026-07-28. The [process tests](../../tests/mcp_server.rs) also exercised initialization with MCP 2025-11-25. The transcripts below contain tool arguments and structured replies. The duplicated text representation and protocol framing are omitted. Handles apply only to the original runs.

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
cargo test --locked --no-default-features
cargo test --locked
cargo clippy --locked --no-default-features --features mcp --all-targets -- -D warnings
cargo clippy --locked --no-default-features --features mcp-client --all-targets -- -D warnings
cargo fmt --all -- --check
```

The [episode tests](../../tests/agent_episode.rs) compare decisions to an independent single-tick simulation and check goal and time-limit behavior. The process tests check discovery, concurrent retries, invalid arguments, stale handles, process isolation, stdout hygiene and shutdown on EOF.
