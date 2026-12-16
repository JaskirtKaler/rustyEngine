//! Black-box MCP tests. Each client keeps one real stdio process alive.
#![cfg(feature = "mcp")]

use rusty_engine::agent::{
    link::{Event, Host},
    session::{Profile, SENSOR_RESET_SEED},
};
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

#[test]
fn attach_requires_a_running_viewer() {
    let name = format!("missing-{:016x}", rand::random::<u64>());
    let run = Command::new(env!("CARGO_BIN_EXE_rusty-engine-mcp"))
        .args(["--mode", "attach", "--endpoint", &name])
        .stdin(Stdio::null())
        .output()
        .unwrap();
    assert!(!run.status.success());
    assert!(run.stdout.is_empty());
    assert!(String::from_utf8_lossy(&run.stderr).contains("Cannot attach"));
}

fn next_event(host: &Host) -> Event {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(event) = host.poll() {
            return event;
        }
        assert!(Instant::now() < deadline, "viewer event overdue");
        thread::sleep(Duration::from_millis(1));
    }
}

fn attach(sensors_only: bool) -> (Host, u64, Client, Value) {
    attach_with_limit(sensors_only, false)
}

fn attach_with_limit(sensors_only: bool, restricted: bool) -> (Host, u64, Client, Value) {
    let name = format!("stdio-{:016x}", rand::random::<u64>());
    let host = Host::bind(&name).unwrap();
    host.restrict_to_sensors(restricted);
    let mut args = vec!["--mode", "attach", "--endpoint", &name];
    if sensors_only {
        args.push("--sensors-only");
    }
    let mut client = Client::connect(&args);
    let Event::Connected(id, profile) = next_event(&host) else {
        panic!("expected attach")
    };
    assert_eq!(profile == Profile::SensorsOnly, sensors_only || restricted);
    let list = client.rpc("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 5);
    for tool in tools {
        for schema in [&tool["inputSchema"], &tool["outputSchema"]] {
            assert_eq!(schema["additionalProperties"], false);
            let mut required = &schema["required"];
            if tool["name"] == "rover_status" && schema.get("oneOf").is_some() {
                assert_eq!(*required, json!(["mode", "controller"]));
                assert_eq!(schema["oneOf"][0]["maxProperties"], 2);
                required = &schema["oneOf"][1]["required"];
            }
            for key in schema["properties"].as_object().unwrap().keys() {
                assert!(
                    required.as_array().unwrap().contains(&json!(key)),
                    "{key} missing in {schema}"
                );
            }
        }
    }
    (host, id, client, list["result"]["tools"].clone())
}

// Exercise the real relay with a CPU-only simulation owner. The test can
// inspect the owner's damage log while the client sees only v1 observations.
#[test]
fn mk1_mount_failure_is_committed_once_across_stdio_retries() {
    use rusty_engine::{
        WorldConfig,
        agent::{
            ACTION_TICKS, Frame,
            session::{Session, Work},
        },
        damage::{DamageConfig, DamageState, Part},
        headless_app_with_robot,
        materials::MaterialRegistry,
        plugins::robot::DriveInput,
        robotics::{MK1, Robot},
        sim_state::SimControl,
    };
    let (host, id, mut client, _) = attach(true);
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let mut app = headless_app_with_robot(WorldConfig::forest(12345), Default::default(), robot);
    app.insert_resource(DamageConfig::from_json(include_str!("fixtures/d03_tick3.json")).unwrap());
    app.world_mut().resource_mut::<SimControl>().paused = true;
    let mut session = Session::new(true);
    let request = |client: &mut Client, name: &str, arguments: Value| {
        client.request("tools/call", json!({"name": name, "arguments":arguments}));
        let Event::Request(lease, value) = next_event(&host) else {
            panic!("missing {name} request")
        };
        assert_eq!(lease, id);
        serde_json::from_value(value).unwrap()
    };
    let mut args = reset(&json!(session.status()));
    args["seed"] = json!(SENSOR_RESET_SEED);
    let command = request(&mut client, "rover_reset", args);
    assert!(matches!(session.prepare(&command), Ok(Work::Reset(0))));
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    let before = Frame::read(app.world_mut(), 0).unwrap();
    host.reply(id, Ok(session.commit_reset(command, before.snapshot)));
    let args = step(&success(client.receive()));
    let mut original = None;
    for retry in [false, true] {
        let command = request(&mut client, "rover_step", args.clone());
        let reply = match session.prepare(&command).unwrap() {
            Work::Step(action) if !retry => {
                app.insert_resource(DriveInput {
                    throttle: action.throttle as f32,
                    turn: action.turn as f32,
                });
                for _ in 0..ACTION_TICKS {
                    app.world_mut().resource_mut::<SimControl>().step_requested = true;
                    app.update();
                }
                app.insert_resource(DriveInput::default());
                let after = Frame::read(app.world_mut(), ACTION_TICKS).unwrap();
                session.commit_step(command, after.transition_from(before))
            }
            Work::Reply(cached) if retry => cached,
            _ => panic!("only the first request should schedule physics"),
        };
        host.reply(id, Ok(reply));
        let state = success(client.receive());
        assert_eq!(state["tick"], 12);
        assert_eq!(state["observation"].as_object().unwrap().len(), 3);
        assert!(state.get("reward").is_none());
        if let Some(previous) = original.replace(state.clone()) {
            assert_eq!(state, previous);
        }
        let damage = app.world().resource::<DamageState>();
        assert_eq!(app.world().resource::<SimControl>().tick, 12);
        assert_eq!(damage.events().len(), 1);
        assert_eq!(damage.transitions().len(), 1);
        assert_eq!(damage.detached_count(), 1);
        assert_eq!(damage.pending_count(), 0);
        let failed = damage.transitions().front().unwrap();
        assert_eq!(failed.part, Part::WheelFl);
        assert_eq!((failed.impact_tick, failed.effective_tick), (3, 4));
    }
    client.close();
}

#[test]
fn attached_relay_forwards_capture_as_image_and_revokes_on_eof() {
    let (host, id, mut client, tools) = attach(false);
    let capture = tools
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "rover_capture")
        .unwrap();
    assert_eq!(
        capture["inputSchema"]["properties"]["view"]["enum"],
        json!(["follow", "ford_side", "overview", "first_person"])
    );
    let event = || next_event(&host);
    let args = json!({"episode_id":null,"expected_tick":37,"view":"ford_side"});
    let request = client.request(
        "tools/call",
        json!({"name":"rover_capture","arguments":args}),
    );
    let Event::Request(lease, cmd) = event() else {
        panic!("expected capture")
    };
    assert_eq!(lease, id);
    assert_eq!(cmd, json!({"Capture":args}));
    // Substitute the GPU byte stream. The viewer tests exercise PNG encoding.
    let png = "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jRZkAAAAASUVORK5CYII=";
    host.reply(id,Ok(json!({"_png":png,"episode_id":null,"tick":37,"view":"ford_side","width":1,"height":1,
        "inspector_visible":true,"capture_status":"settled","camera_position_m":[9.,5.,-40.5],"camera_xyzw":[0.,0.,0.,1.]})));
    let reply = client.receive();
    assert_eq!(reply["id"], request);
    let blocks = &reply["result"]["content"];
    assert_eq!(
        blocks[1],
        json!({"type":"image","mimeType":"image/png","data":png})
    );
    let metadata = success(reply);
    assert!(metadata.get("_png").is_none());
    assert_eq!(metadata["tick"], 37);
    assert_eq!(metadata["camera_position_m"], json!([9., 5., -40.5]));
    client.request("tools/call", json!({"name":"rover_status","arguments":{}}));
    assert!(matches!(event(), Event::Request(lease,cmd) if lease==id && cmd=="Status"));
    // Closing stdin must interrupt even a pending viewer request.
    let start = Instant::now();
    drop(client.child.stdin.take());
    assert!(matches!(event(),Event::Disconnected(lease) if lease==id));
    assert!(
        start.elapsed() < Duration::from_secs(2),
        "cancel before the SDK drains calls"
    );
    assert!(client.child.wait().unwrap().success());
}

#[test]
fn viewer_limit_restricts_developer_relay_discovery_status_and_reset() {
    let (host, id, mut client, tools) = attach_with_limit(false, true);
    let tool = |name: &str| {
        tools
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["name"] == name)
            .unwrap()
    };
    let schema = &tool("rover_status")["outputSchema"]["properties"];
    assert_eq!(schema["profile"]["const"], "sensors_only");
    assert!(schema.get("viewer_seed").is_none() && schema.get("viewer_tick").is_none());
    assert_eq!(
        tool("rover_reset")["inputSchema"]["properties"]["seed"]["enum"],
        json!(["0"])
    );
    assert_eq!(
        tool("rover_capture")["inputSchema"]["properties"]["view"]["enum"],
        json!(["first_person"])
    );
    for controller in ["pending", "approved"] {
        client.request("tools/call", json!({"name":"rover_status","arguments":{}}));
        assert!(matches!(next_event(&host),Event::Request(_, cmd) if cmd=="Status"));
        host.reply(
            id,
            Ok(json!({
                "controller":controller,"mode":"attach","profile":"sensors_only",
                "viewer_seed":"12345","viewer_tick":37,"tick":0,
                "adapter":"gpu","interrupted_ticks":3,"last_stop_tick":37
            })),
        );
        let state = success(client.receive());
        assert_eq!(
            state,
            if controller == "approved" {
                json!({"mode":"attach","controller":"approved","profile":"sensors_only","tick":0})
            } else {
                json!({"mode":"attach","controller":"pending"})
            }
        );
    }
    let rejected = client.rpc(
        "tools/call",
        json!({"name":"rover_reset","arguments":{"seed":"12345"}}),
    );
    assert_eq!(rejected["error"]["code"], -32602);
    assert!(host.poll().is_none());
    client.close();
}

#[test]
fn sensors_only_limits_both_discovery_and_actual_tool_results() {
    use rusty_engine::agent::session::Local;
    let (host, id, mut client, tools) = attach(true);
    let tool = |name: &str| {
        tools
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["name"] == name)
            .unwrap()
    };
    let capture = tool("rover_capture");
    for schema in [&capture["inputSchema"], &capture["outputSchema"]] {
        assert_eq!(
            schema["properties"]["view"]["enum"],
            json!(["first_person"])
        );
    }
    for field in ["camera_position_m", "camera_xyzw"] {
        assert_eq!(capture["outputSchema"]["properties"][field]["type"], "null");
    }
    for view in ["overview", "ford_side", "follow", "unknown"] {
        let reply = client.rpc(
            "tools/call",
            json!({"name":"rover_capture","arguments":{
                "episode_id":null,"expected_tick":0,"view":view
            }}),
        );
        assert_eq!(reply["error"]["code"], -32602);
        assert!(!reply.to_string().contains("ford_side"));
    }
    assert!(host.poll().is_none(), "forbidden views reached the viewer");
    client.request("tools/call", json!({"name":"rover_status","arguments":{}}));
    assert!(matches!(next_event(&host),Event::Request(_, cmd) if cmd=="Status"));
    host.reply(
        id,
        Err(json!({
            "code":"busy","message":"Retry later.","reward":7,
            "status":{"tick":17,"world_pose":[1,2,3],"detached_count":1}
        })),
    );
    let error = client.receive();
    assert_eq!(error["result"]["isError"], true);
    let body: Value =
        serde_json::from_str(error["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(
        body,
        json!({"code":"busy","message":"Retry later.","status":{"tick":17}})
    );

    // Stand in for the viewer with a full, unrestricted session. Both the
    // JSON text and structuredContent must contain only the advertised keys.
    let mut local = Local::default();
    let mut state = local
        .handle(rusty_engine::agent::session::Command::Status)
        .unwrap();
    for name in ["rover_reset", "rover_observe", "rover_step"] {
        let args = match name {
            "rover_reset" => {
                let mut args = reset(&state);
                args["seed"] = json!(SENSOR_RESET_SEED);
                args
            }
            "rover_observe" => json!({"episode_id":state["episode_id"]}),
            _ => step(&state),
        };
        client.request("tools/call", json!({"name":name, "arguments":args}));
        let Event::Request(lease, command) = next_event(&host) else {
            panic!("missing request")
        };
        assert_eq!(lease, id);
        let mut full = local
            .handle(serde_json::from_value(command).unwrap())
            .unwrap();
        assert!(full["observation"]["goal_right_forward_m"].is_array());
        full["observation"]["mount_impulse_ns"] = json!(42.);
        full["damage"] = json!({"part":"wheel_fl","impact_tick":3});
        host.reply(id, Ok(full.clone()));
        state = success(client.receive());
        let schema = &tool(name)["outputSchema"];
        let lidar = &schema["$defs"]["Observation"];
        assert_eq!(
            lidar["required"],
            json!(["lidar_m", "lidar_valid", "lidar_age_ticks"])
        );
        assert_eq!(lidar["properties"].as_object().unwrap().len(), 3);
        assert!(schema["$defs"].get("Settings").is_none());
        assert_eq!(state["observation"].as_object().unwrap().len(), 3);
        let ranges = |v: &Value| {
            serde_json::from_value::<Vec<f32>>(v["observation"]["lidar_m"].clone()).unwrap()
        };
        assert_eq!(ranges(&state), ranges(&full));
        for key in ["lidar_valid", "lidar_age_ticks"] {
            assert_eq!(state["observation"][key], full["observation"][key]);
        }
        for key in ["settings", "reward", "damage"] {
            assert!(schema["properties"].get(key).is_none());
            full.as_object_mut().unwrap().remove(key);
        }
        full["observation"] = state["observation"].clone();
        assert_eq!(state, full);
    }
    let args = json!({"episode_id":state["episode_id"],"expected_tick":state["tick"],"view":"first_person"});
    for (view, inspector) in [
        ("follow", false),
        ("first_person", true),
        ("first_person", false),
    ] {
        client.request(
            "tools/call",
            json!({"name":"rover_capture","arguments":args}),
        );
        assert!(
            matches!(next_event(&host), Event::Request(lease,cmd) if lease == id && cmd == json!({"Capture":args}))
        );
        host.reply(id, Ok(json!({
            "_png":"YWJj","episode_id":state["episode_id"],"tick":state["tick"],
            "width":1,"height":1,"view":view,"inspector_visible":inspector,"capture_status":"settled",
            "camera_position_m":[9.,5.,-40.5],"camera_xyzw":[0.,0.,0.,1.],"extra_pose":[1.,2.,3.]
        })));
        let reply = client.receive();
        if view != "first_person" || inspector {
            assert!(reply["error"].is_object() && !reply.to_string().contains("YWJj"));
        } else {
            assert_eq!(reply["result"]["content"][1]["data"], "YWJj");
            let metadata = success(reply);
            assert_eq!(metadata["inspector_visible"], false);
            assert_eq!(metadata.get("camera_position_m"), Some(&Value::Null));
            assert_eq!(metadata.get("camera_xyzw"), Some(&Value::Null));
            assert!(metadata.get("extra_pose").is_none());
        }
    }
    client.close();
}
