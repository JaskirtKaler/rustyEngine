//! Black-box MCP tests. Each client keeps one real stdio process alive.
#![cfg(feature = "mcp")]

use serde_json::{Value, json};
use std::{
    io::{self, BufRead, BufReader, Write},
    process::{Child, Command, Stdio},
    sync::mpsc::{self, Receiver, RecvTimeoutError},
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(10);

struct Client {
    child: Child,
    lines: Receiver<io::Result<String>>,
    id: u64,
}

impl Client {
    fn connect(args: &[&str]) -> Self {
        let mut child = Command::new(env!("CARGO_BIN_EXE_rusty-engine-mcp"))
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap();
        let stdout = child.stdout.take().unwrap();
        let (tx, lines) = mpsc::channel();
        thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        let mut client = Self {
            child,
            lines,
            id: 0,
        };
        let hello = client.rpc(
            "initialize",
            json!({
                "protocolVersion": "2025-11-25", "capabilities": {},
                "clientInfo": {"name": "forest-test", "version": "1"}
            }),
        );
        assert_eq!(hello["result"]["protocolVersion"], "2025-11-25", "{hello}");
        assert!(hello["result"]["capabilities"]["tools"].is_object());
        client.send(json!({"jsonrpc": "2.0", "method": "notifications/initialized"}));
        client
    }

    fn send(&mut self, message: Value) {
        writeln!(self.child.stdin.as_mut().unwrap(), "{message}").unwrap();
    }

    fn request(&mut self, method: &str, params: Value) -> u64 {
        self.id += 1;
        self.send(json!({"jsonrpc":"2.0", "id":self.id, "method":method, "params":params}));
        self.id
    }

    fn receive(&self) -> Value {
        let line = self
            .lines
            .recv_timeout(TIMEOUT)
            .expect("MCP reply before deadline")
            .expect("valid UTF-8 on stdout");
        let reply: Value = serde_json::from_str(&line)
            .unwrap_or_else(|error| panic!("invalid stdout line {line:?}: {error}"));
        assert_eq!(reply["jsonrpc"], "2.0", "{reply}");
        assert_ne!(reply.get("result").is_some(), reply.get("error").is_some());
        reply
    }

    fn rpc(&mut self, method: &str, params: Value) -> Value {
        let id = self.request(method, params);
        let msg = self.receive();
        assert_eq!(msg["id"], id, "{msg}");
        msg
    }

    fn call(&mut self, name: &str, arguments: Value) -> Value {
        success(self.rpc("tools/call", json!({ "name":name, "arguments":arguments })))
    }

    fn fail(&mut self, name: &str, arguments: Value, code: &str) {
        let reply = self.rpc("tools/call", json!({ "name":name, "arguments":arguments }));
        let result = &reply["result"];
        assert_eq!(result["isError"], true, "{reply}");
        let error: Value =
            serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(error["code"], code, "{error}");
        assert!(error["message"].is_string() && error["status"]["tick"].is_u64());
    }

    fn close(mut self) {
        drop(self.child.stdin.take());
        let deadline = Instant::now() + TIMEOUT;
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                assert!(status.success(), "{status}");
                break;
            }
            assert!(
                Instant::now() < deadline,
                "server did not exit on stdin EOF"
            );
            thread::sleep(Duration::from_millis(10));
        }
        // Every stdout line must have been consumed as a JSON-RPC response.
        assert!(
            matches!(
                self.lines.recv_timeout(TIMEOUT),
                Err(RecvTimeoutError::Disconnected)
            ),
            "unexpected stdout after the final reply"
        );
    }
}

// Reap the process even if a test panics while awaiting a reply.
impl Drop for Client {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn success(reply: Value) -> Value {
    let result = &reply["result"];
    assert!(
        result["structuredContent"].is_object() && result["isError"] != true,
        "{reply}"
    );
    let text = result["content"][0]["text"].as_str().unwrap();
    let value: Value = serde_json::from_str(text).unwrap();
    assert_eq!(value, result["structuredContent"]);
    value
}

fn reset(state: &Value) -> Value {
    json!({
        "instance_id":state["instance_id"], "op":state["next_op"],
        "expected_episode_id":state["episode_id"], "expected_tick":state["tick"],
        "task":"reach_north_v1", "seed":"12345"
    })
}

fn step(state: &Value) -> Value {
    json!({
        "instance_id":state["instance_id"], "op":state["next_op"],
        "episode_id":state["episode_id"], "expected_tick":state["tick"],
        "throttle":1.0, "turn":0.0
    })
}

#[test]
fn discover_drive_observe_and_finish_the_forest_task() {
    let mut client = Client::connect(&[]);
    let list = client.rpc("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 4);
    for (name, read_only) in [
        ("rover_status", true),
        ("rover_reset", false),
        ("rover_observe", true),
        ("rover_step", false),
    ] {
        let tool = tools.iter().find(|tool| tool["name"] == name).unwrap();
        assert_eq!(tool["annotations"]["readOnlyHint"], read_only);
        for schema in [&tool["inputSchema"], &tool["outputSchema"]] {
            assert_eq!(schema["type"], "object");
            assert_eq!(schema["additionalProperties"], false);
            if let Some(properties) = schema["properties"].as_object() {
                for key in properties.keys() {
                    assert!(
                        schema["required"].as_array().unwrap().contains(&json!(key)),
                        "{name} requires {key}"
                    );
                }
            }
        }
        if name == "rover_step" {
            let fields = &tool["inputSchema"]["properties"];
            for action in ["turn", "throttle"] {
                assert_eq!(fields[action]["minimum"].as_f64(), Some(-1.));
                assert_eq!(fields[action]["maximum"].as_f64(), Some(1.));
            }
        }
    }
    let idle = client.call("rover_status", json!({}));
    assert_eq!(idle["mode"], "local");
    assert_eq!(idle["capture_supported"], false);
    assert_eq!(idle["tick_hz"], 120);
    assert_eq!(idle["action_ticks"], 12);
    assert_eq!(idle["next_op"], 1);
    assert_eq!(idle.get("episode_id"), Some(&Value::Null));

    let start = client.call("rover_reset", reset(&idle));
    assert_eq!(start["tick"], 0);
    assert_eq!(start["settings"]["seed"], "12345");
    assert_eq!(
        start["observation"]["goal_right_forward_m"],
        json!([0., 64.])
    );
    assert_eq!(start["observation"]["lidar_age_ticks"], -1);
    let mut state = client.call("rover_step", step(&start));
    assert_eq!(state["from_tick"], 0);
    assert_eq!(state["tick"], 12);
    assert!((state["reward"].as_f64().unwrap() - 0.000445).abs() < 0.0001);
    let obs = &state["observation"];
    // Keep ground-truth position, tire load and debug fields out of policy input.
    assert_eq!(obs.as_object().unwrap().len(), 7);
    assert_eq!(obs["imu_accel_mps2"].as_array().unwrap().len(), 3);
    assert_eq!(obs["imu_gyro_rad_s"].as_array().unwrap().len(), 3);
    assert_eq!(obs["lidar_m"].as_array().unwrap().len(), 16);
    assert_eq!(obs["lidar_age_ticks"], 11);
    assert_eq!(obs["imu_age_ticks"], 0);
    assert_eq!(obs["lidar_valid"], json!(vec![true; 16]));
    assert!((obs["lidar_m"][12].as_f64().unwrap() - 10.124).abs() < 0.05);
    let handle = json!({"episode_id":start["episode_id"]});
    let read = client.call("rover_observe", handle.clone());
    thread::sleep(Duration::from_millis(60));
    assert_eq!(client.call("rover_observe", handle.clone()), read);
    assert_eq!(read["tick"], 12);
    assert_eq!(read["observation"], *obs);
    assert_eq!(read["next_op"], 3);
    assert!(read.get("reward").is_none());

    // Keep one process and the same episode handle across the entire crossing.
    for _ in 1..300 {
        let previous = state["tick"].as_u64().unwrap();
        state = client.call("rover_step", step(&state));
        assert_eq!(state["from_tick"], previous);
        let advanced = state["ticks_advanced"].as_u64().unwrap();
        assert_eq!(state["tick"], previous + advanced);
        assert_eq!(state["episode_id"], start["episode_id"]);
        assert_eq!(state["truncated"], false);
        if state["terminated"] == true {
            assert!((1..=12).contains(&advanced));
            break;
        }
        assert_eq!(advanced, 12);
    }
    assert_eq!(state["terminated"], true);
    assert_eq!(state["reason"], "goal");
    assert!(state["reward"].as_f64().unwrap() >= 1.);
    client.fail("rover_step", step(&state), "episode_finished");
    let final_read = client.call("rover_observe", handle);
    assert_eq!(final_read["tick"], state["tick"]);
    assert_eq!(final_read["observation"], state["observation"]);
    assert!(final_read.get("reward").is_none());
    client.close();
}

#[test]
fn competing_calls_retries_stale_handles_and_process_isolation() {
    let mut first = Client::connect(&["--mode", "local"]);
    let mut second = Client::connect(&[]);
    let idle = first.call("rover_status", json!({}));
    let other = second.call("rover_status", json!({}));
    assert_ne!(idle["instance_id"], other["instance_id"]);
    second.fail("rover_reset", reset(&idle), "stale_instance");
    let start = first.call("rover_reset", reset(&idle));
    assert_eq!(first.call("rover_reset", reset(&idle)), start);

    // Pipeline two calls before reading either response. Order is unspecified.
    let args = json!({"name":"rover_step","arguments":step(&start)});
    let ids = [
        first.request("tools/call", args.clone()),
        first.request("tools/call", args),
    ];
    let (a, b) = (first.receive(), first.receive());
    let mut received = [a["id"].as_u64().unwrap(), b["id"].as_u64().unwrap()];
    received.sort();
    assert_eq!(received, ids);
    let moved = success(a);
    assert_eq!(success(b), moved);
    assert_eq!(moved["tick"], 12);
    let mut conflict = step(&start);
    conflict["turn"] = json!(0.5);
    first.fail("rover_step", conflict, "operation_conflict");
    first.fail("rover_reset", reset(&idle), "operation_conflict");
    let live = first.call("rover_status", json!({}));
    assert_eq!(live["tick"], 12);
    assert_eq!(live["next_op"], 3);
    assert_eq!(first.call("rover_step", step(&start)), moved);
    assert_eq!(second.call("rover_status", json!({})), other);

    let fresh = first.call("rover_reset", reset(&live));
    assert_ne!(fresh["episode_id"], start["episode_id"]);
    assert_eq!(first.call("rover_reset", reset(&live)), fresh);
    let mut stale_reset = reset(&fresh);
    stale_reset["expected_episode_id"] = start["episode_id"].clone();
    first.fail("rover_reset", stale_reset, "stale_episode");
    let mut stale = step(&fresh);
    stale["episode_id"] = start["episode_id"].clone();
    first.fail("rover_step", stale, "stale_episode");
    first.fail(
        "rover_observe",
        json!({"episode_id":start["episode_id"]}),
        "stale_episode",
    );
    first.fail("rover_step", step(&start), "operation_conflict");
    let status = first.call("rover_status", json!({}));
    assert_eq!(status["tick"], 0);
    assert_eq!(status["next_op"], 4);
    first.close();
    second.close();
}

#[test]
fn malformed_and_invalid_actions_do_not_consume_ticks_or_operations() {
    let mut client = Client::connect(&[]);
    let idle = client.call("rover_status", json!({}));
    let mut missing = reset(&idle);
    missing
        .as_object_mut()
        .unwrap()
        .remove("expected_episode_id");
    for (name, args) in [
        ("rover_reset", missing),
        ("rover_status", json!({"extra":true})),
    ] {
        let msg = client.rpc("tools/call", json!({"name":name, "arguments":args}));
        assert_eq!(msg["error"]["code"], -32602, "{msg}");
    }
    for seed in ["012345", "18446744073709551616"] {
        let mut invalid = reset(&idle);
        invalid["seed"] = json!(seed);
        client.fail("rover_reset", invalid, "invalid_seed");
    }
    assert_eq!(client.call("rover_status", json!({})), idle);
    let mut maximum = reset(&idle);
    maximum["seed"] = json!(u64::MAX.to_string());
    let start = client.call("rover_reset", maximum);
    assert_eq!(start["settings"]["seed"], u64::MAX.to_string());
    for (field, value, code) in [
        ("throttle", json!(1.000000001), "invalid_action"),
        ("turn", json!(-1.01), "invalid_action"),
        ("expected_tick", json!(1), "tick_conflict"),
        ("op", json!(3), "operation_conflict"),
    ] {
        let mut invalid = step(&start);
        invalid[field] = value;
        client.fail("rover_step", invalid, code);
    }
    let mut wrong_tick = reset(&start);
    wrong_tick["expected_tick"] = json!(1);
    client.fail("rover_reset", wrong_tick, "tick_conflict");
    let moved = client.call("rover_step", step(&start));
    assert_eq!(moved["from_tick"], 0);
    assert_eq!(moved["next_op"], 3);
    client.close();
}
