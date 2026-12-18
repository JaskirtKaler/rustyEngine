//! Run against a separate, persistent rusty-engine-mcp process. The policy
//! sees only tool results. Use --straight to reproduce the reference drive,
//! or --endpoint NAME to watch the same decisions in an approved viewer.
//! With --endpoint NAME --first-person, check camera and LiDAR for one action.
//! With --endpoint NAME --adaptive MODEL.json, run a sensors-only policy.
#[path = "forest_agent/adaptive.rs"]
mod adaptive;

use base64::{Engine as _, engine::general_purpose::STANDARD};
use rmcp::{
    Peer, RoleClient, ServiceExt,
    model::{CallToolRequestParams, CallToolResult},
    transport::TokioChildProcess,
};
use rusty_engine::{
    adaptive::Policy,
    mission::{Choice, DECISION_TICK},
};
use serde_json::{Value, json};
use std::{env, error::Error, fs, path::Path, time::Duration};
use tokio::process::Command;

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const USAGE: &str = "Usage: forest_agent [--straight] [--endpoint NAME [--capture]]
       forest_agent --endpoint NAME --first-person
       forest_agent --endpoint NAME --adaptive MODEL.json [--capture]
       forest_agent --endpoint NAME --recovery continue|reroute|stop [--capture]";

#[derive(Default)]
struct Options {
    straight: bool,
    recovery: Option<Choice>,
    adaptive: Option<String>,
    endpoint: Option<String>,
    capture: bool,
    first_person: bool,
}

impl Options {
    fn sensors_only(&self) -> bool {
        self.first_person || self.adaptive.is_some()
    }

    fn parse(mut args: impl Iterator<Item = String>) -> Result<Self> {
        let mut options = Self::default();
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--straight" if !options.straight => options.straight = true,
                "--endpoint" if options.endpoint.is_none() => {
                    options.endpoint = Some(
                        args.next()
                            .filter(|s| !s.is_empty() && !s.starts_with("--"))
                            .ok_or(USAGE)?,
                    );
                }
                "--recovery" if options.recovery.is_none() => {
                    options.recovery = Some(args.next().ok_or(USAGE)?.parse()?);
                }
                "--adaptive" if options.adaptive.is_none() => {
                    options.adaptive = Some(
                        args.next()
                            .filter(|s| !s.is_empty() && !s.starts_with("--"))
                            .ok_or(USAGE)?,
                    );
                }
                "--capture" if !options.capture => options.capture = true,
                "--first-person" if !options.first_person => options.first_person = true,
                _ => return Err(USAGE.into()),
            }
        }
        if options.capture && options.endpoint.is_none() {
            return Err("--capture requires a running viewer and --endpoint NAME".into());
        }
        let controllers = [
            options.straight,
            options.recovery.is_some(),
            options.first_person,
            options.adaptive.is_some(),
        ];
        if controllers.into_iter().filter(|&selected| selected).count() > 1
            || ((options.sensors_only() || options.recovery.is_some())
                && options.endpoint.is_none())
            || (options.first_person && options.capture)
        {
            return Err(USAGE.into());
        }
        Ok(options)
    }
}

async fn request(
    client: &Peer<RoleClient>,
    name: &'static str,
    args: Value,
) -> Result<CallToolResult> {
    let Value::Object(args) = args else {
        unreachable!()
    };
    let reply = client
        .call_tool(CallToolRequestParams::new(name).with_arguments(args))
        .await?;
    if reply.is_error == Some(true) {
        // The full status can include live session IDs. Keep it out of diagnostics.
        let error = reply.structured_content.unwrap_or_default();
        let message = error["message"].as_str().unwrap_or("tool error");
        return Err(format!("{name} failed: {message}").into());
    }
    Ok(reply)
}

async fn call(client: &Peer<RoleClient>, name: &'static str, args: Value) -> Result<Value> {
    request(client, name, args)
        .await?
        .structured_content
        .ok_or_else(|| "missing structured result".into())
}

struct Frame<'a> {
    episode: &'a str,
    name: String,
    png: Vec<u8>,
}

impl Frame<'_> {
    fn save(&self) -> Result<()> {
        // New files only. Never prune someone else's captures to make space.
        save_capture(
            Path::new("target/agent-captures"),
            self.episode,
            &self.name,
            &self.png,
            256 * 1024 * 1024,
        )
    }
}

async fn read_frame<'a>(
    client: &Peer<RoleClient>,
    state: &'a Value,
    view: &str,
) -> Result<Frame<'a>> {
    let episode = state["episode_id"]
        .as_str()
        .filter(|id| id.len() == 32 && id.bytes().all(|b| b.is_ascii_hexdigit()))
        .ok_or("invalid episode ID")?;
    let tick = state["tick"].as_u64().ok_or("missing capture tick")?;
    let reply = request(
        client,
        "rover_capture",
        json!({
            "episode_id": episode, "expected_tick": tick, "view": view
        }),
    )
    .await?;
    if view == "first_person"
        && reply.structured_content.as_ref().is_none_or(|meta| {
            meta["width"] != adaptive::SIZE.0
                || meta["height"] != adaptive::SIZE.1
                || meta["capture_status"] != "settled"
        })
    {
        return Err("expected a settled 960 × 540 onboard capture".into());
    }
    let png = decode_capture(reply, episode, tick, view)?;
    Ok(Frame {
        episode,
        name: format!("{tick:04}-{view}.png"),
        png,
    })
}

async fn capture(client: &Peer<RoleClient>, state: &Value, view: &str) -> Result<()> {
    let frame = read_frame(client, state, view).await?;
    frame.save()?;
    println!("Saved {}/{}", frame.episode, frame.name);
    Ok(())
}

fn save_capture(root: &Path, episode: &str, name: &str, png: &[u8], budget: u64) -> Result<()> {
    // Only the example's root and one level of episode directories are supported.
    // The operator owns the working directory and runs one recorder at a time.
    fs::create_dir_all(root)?;
    let mut left = budget;
    let mut dirs = vec![root.to_owned()];
    while let Some(dir) = dirs.pop() {
        if !fs::symlink_metadata(&dir)?.is_dir() {
            return Err("expected a capture directory without links".into());
        }
        for entry in fs::read_dir(&dir)? {
            let entry = entry?;
            let meta = entry.metadata()?;
            if meta.is_file() {
                left = left.saturating_sub(meta.len());
            } else if meta.is_dir() && dir == root {
                dirs.push(entry.path());
            } else {
                return Err("unexpected directory or link in capture storage".into());
            }
        }
    }
    if png.len() as u64 > left {
        return Err("capture storage full, archive older episodes before recording".into());
    }
    let destination = root.join(episode);
    fs::create_dir_all(&destination)?;
    rusty_engine::files::write(&destination.join(name), png, false)?;
    Ok(())
}

fn decode_capture(reply: CallToolResult, episode: &str, tick: u64, view: &str) -> Result<Vec<u8>> {
    let metadata = reply.structured_content.ok_or("missing capture metadata")?;
    if metadata["episode_id"] != episode || metadata["tick"] != tick || metadata["view"] != view {
        return Err("capture does not match the requested episode, tick and view".into());
    }
    if view == "first_person"
        && (metadata["inspector_visible"] != false
            || !metadata["camera_position_m"].is_null()
            || !metadata["camera_xyzw"].is_null())
    {
        return Err("first-person capture must hide the inspector and absolute camera pose".into());
    }
    let image = reply
        .content
        .iter()
        .find_map(|c| c.as_image())
        .filter(|image| image.mime_type == "image/png")
        .ok_or("missing PNG image block")?;
    let png = STANDARD.decode(&image.data)?;
    if !png.starts_with(b"\x89PNG\r\n\x1a\n") {
        return Err("invalid PNG signature".into());
    }
    Ok(png)
}

async fn await_approval(client: &Peer<RoleClient>, endpoint: &str) -> Result<Value> {
    eprintln!(
        "Waiting for Allow control in viewer {endpoint}. This demo resets the forest and drives the rover."
    );
    loop {
        let status = call(client, "rover_status", json!({})).await?;
        if status["mode"] != "attach" {
            return Err("Expected an attached viewer. Rebuild rusty-engine-mcp.".into());
        }
        match status["controller"].as_str() {
            Some("approved") => return Ok(status),
            Some("pending") => tokio::time::sleep(Duration::from_millis(250)).await,
            _ => return Err("Viewer control was not granted.".into()),
        }
    }
}

fn steer(observation: &Value) -> Result<f64> {
    let goal = &observation["goal_right_forward_m"];
    let right = goal[0].as_f64().ok_or("missing right cue")?;
    let forward = goal[1].as_f64().ok_or("missing forward cue")?;
    let bearing = right.atan2(forward);
    // A right turn is negative around chassis Y. Dampen the correction
    // with the measured yaw velocity and leave small errors alone.
    let gyro_y = observation["imu_gyro_rad_s"][1]
        .as_f64()
        .ok_or("missing gyro")?;
    Ok(if bearing.abs() < 0.008 {
        0.
    } else {
        (2.5 * bearing + 0.18 * gyro_y).clamp(-0.4, 0.4)
    })
}

async fn step(client: &Peer<RoleClient>, state: &Value, throttle: f64, turn: f64) -> Result<Value> {
    let before = state["tick"].as_u64().ok_or("missing tick")?;
    let next = call(
        client,
        "rover_step",
        json!({
            "instance_id": state["instance_id"], "episode_id": state["episode_id"],
            "op": state["next_op"], "expected_tick": before, "throttle": throttle, "turn": turn,
        }),
    )
    .await?;
    let elapsed = next["ticks_advanced"]
        .as_u64()
        .ok_or("missing elapsed ticks")?;
    if next["from_tick"] != before
        || next["episode_id"] != state["episode_id"]
        || !(1..=12).contains(&elapsed)
        || next["tick"] != before + elapsed
    {
        return Err("inconsistent step result".into());
    }
    Ok(next)
}

fn check_lidar(state: &Value, tick: u64) -> Result<()> {
    let scan = &state["observation"];
    let fields = scan.as_object().ok_or("missing observation")?;
    if state["tick"] != tick
        || !state["reward"].is_null()
        || fields.iter().any(|(key, value)| {
            !matches!(key.as_str(), "lidar_m" | "lidar_valid" | "lidar_age_ticks")
                && !value.is_null()
        })
    {
        return Err("expected only LiDAR at the requested tick, without reward".into());
    }
    let ranges: [f32; 16] = serde_json::from_value(scan["lidar_m"].clone())?;
    let valid: [bool; 16] = serde_json::from_value(scan["lidar_valid"].clone())?;
    let age = scan["lidar_age_ticks"]
        .as_i64()
        .ok_or("missing LiDAR age")?;
    let nearest = ranges
        .into_iter()
        .zip(valid)
        .filter_map(|(m, hit)| hit.then_some(m))
        .reduce(f32::min);
    // Reset precedes the first scan. A sampled scan may still contain dropouts.
    if (tick == 0 && (age != -1 || nearest.is_some()))
        || (tick > 0 && !(0..tick as i64).contains(&age))
    {
        return Err("unexpected LiDAR age or validity".into());
    }
    println!("tick={tick} lidar_age_ticks={age} nearest_valid_m={nearest:?}");
    Ok(())
}

async fn drive(client: &Peer<RoleClient>, options: &Options, policy: Option<Policy>) -> Result<()> {
    let status = match &options.endpoint {
        Some(endpoint) => {
            let seconds = if policy.is_some() { 600 } else { 90 };
            tokio::time::timeout(
                Duration::from_secs(seconds),
                await_approval(client, endpoint),
            )
            .await
            .map_err(|_| format!("No viewer approval within {seconds} seconds."))??
        }
        None => call(client, "rover_status", json!({})).await?,
    };
    if status["state"] != "idle" || status["api_version"] != 1 || status["task"] != "reach_north_v1"
    {
        return Err("Expected an idle v1 forest server.".into());
    }
    if (options.capture || options.sensors_only()) && status["capture_supported"] != true {
        return Err("The attached viewer does not support capture.".into());
    }
    let seed = if options.sensors_only() {
        if status["profile"] != "sensors_only" {
            return Err("The viewer did not confirm sensors-only access.".into());
        }
        rusty_engine::agent::session::SENSOR_RESET_SEED
    } else if options.endpoint.is_some() {
        if status["profile"] == "sensors_only" {
            return Err(
                "Viewer limits this connection to sensors. Use --first-person or --adaptive."
                    .into(),
            );
        }
        status["viewer_seed"]
            .as_str()
            .ok_or("missing viewer seed")?
    } else {
        "12345"
    };
    if options.recovery.is_some() && seed != "12345" {
        return Err("Use forest seed 12345 with the recovery rollover preset".into());
    }
    let mut state = call(
        client,
        "rover_reset",
        json!({
            "instance_id": status["instance_id"], "op": status["next_op"],
            "expected_episode_id": status["episode_id"], "expected_tick": status["tick"],
            "task": status["task"], "seed": seed
        }),
    )
    .await?;
    if let Some(policy) = policy {
        return adaptive::run(client, state, policy, options.capture).await;
    }
    if options.first_person {
        check_lidar(&state, 0)?;
        capture(client, &state, "first_person").await?;
        let after = step(client, &state, 0.25, 0.).await?;
        check_lidar(&after, 12)?;
        return capture(client, &after, "first_person").await;
    }
    if options.capture {
        capture(client, &state, "follow").await?;
    }
    let mut total = 0.;
    let mut corrections = 0;
    let mut ford_captured = false;
    for decision in 1..=300 {
        let tick = state["tick"].as_u64().ok_or("missing tick")?;
        let (throttle, turn) = if let Some(choice) = options.recovery {
            if tick == DECISION_TICK && choice == Choice::Stop {
                println!("Stopped after the rollover at tick {tick}.");
                return Ok(());
            }
            let input = choice.input(tick + 1);
            (f64::from(input.throttle), f64::from(input.turn))
        } else if options.straight {
            (1., 0.)
        } else if decision <= 3 {
            // Deliberately leave the straight course for 0.3 s to test steering.
            (1., 0.28)
        } else {
            let turn = steer(&state["observation"])?;
            corrections += usize::from(turn != 0.);
            (1., turn)
        };
        state = step(client, &state, throttle, turn).await?;
        if options.capture && options.recovery.is_some() && state["tick"] == 84 {
            capture(client, &state, "follow").await?;
        }
        let elapsed = &state["ticks_advanced"];
        total += state["reward"].as_f64().ok_or("missing reward")?;
        let done = state["terminated"] == true || state["truncated"] == true;
        // The ford is about 16 m short of the goal. Use the navigation cue
        // so a steering correction doesn't throw off a fixed capture tick.
        if options.capture
            && !ford_captured
            && (options.recovery.is_none()
                || tick >= DECISION_TICK + 11 * rusty_engine::agent::ACTION_TICKS)
            && state["observation"]["goal_right_forward_m"][1]
                .as_f64()
                .is_some_and(|forward| forward <= 16.)
        {
            // Compare two camera presets without advancing the simulation.
            capture(client, &state, "follow").await?;
            capture(client, &state, "ford_side").await?;
            ford_captured = true;
        }
        if decision <= 5 || decision % 25 == 0 || done {
            println!(
                "decision={decision} tick={} elapsed={elapsed} turn={turn:+.3} goal_right_forward_m={}",
                state["tick"], state["observation"]["goal_right_forward_m"]
            );
        }
        if done {
            if options.capture {
                capture(client, &state, "overview").await?;
            }
            let end = call(
                client,
                "rover_observe",
                json!({"episode_id": state["episode_id"]}),
            )
            .await?;
            if end["tick"] != state["tick"] || end["observation"] != state["observation"] {
                return Err("final snapshot changed".into());
            }
            println!(
                "reason={} return={total:.6} corrections={corrections}",
                end["reason"]
            );
            return if end["reason"] == "goal" {
                Ok(())
            } else {
                Err("goal not reached".into())
            };
        }
    }
    Err("decision limit reached without an ending".into())
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<()> {
    let options = Options::parse(env::args().skip(1))?;
    // Verify the model before reserving a connection or resetting the viewer.
    let policy = options.adaptive.as_deref().map(Policy::load).transpose()?;
    // Cargo puts examples in <target>/<profile>/examples. Published binaries
    // can also be placed beside one another in a single directory.
    let exe = env::current_exe()?;
    let dir = exe.parent().ok_or("missing executable directory")?;
    let server = format!("rusty-engine-mcp{}", env::consts::EXE_SUFFIX);
    let binary = if dir.ends_with("examples") {
        dir.join("../../release").join(server)
    } else {
        dir.join(server)
    };
    let mut child = Command::new(binary);
    if let Some(endpoint) = &options.endpoint {
        child.args(["--mode", "attach", "--endpoint", endpoint]);
        if options.sensors_only() {
            child.arg("--sensors-only");
        }
    } else {
        child.args(["--mode", "local"]);
    }
    let mut client = ().serve(TokioChildProcess::new(child)?).await?;
    let result = drive(&client, &options, policy).await;
    client.close().await?;
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use rmcp::model::ContentBlock;

    #[test]
    fn storage_limit_preserves_existing_episodes() {
        let root = env::temp_dir().join(format!("rusty-captures-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        save_capture(&root, "old", "first.png", b"abc", 5).unwrap();
        assert!(save_capture(&root, "old", "first.png", b"x", 5).is_err());
        assert!(save_capture(&root, "next", "first.png", b"new", 5).is_err());
        assert!(!root.join("next").exists());
        save_capture(&root, "next", "first.png", b"ok", 5).unwrap();
        assert_eq!(fs::read(root.join("old/first.png")).unwrap(), b"abc");
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn captures_require_an_explicit_attach_target() {
        let parse = |args: &str| Options::parse(args.split_whitespace().map(str::to_owned));
        assert!(parse("").unwrap().endpoint.is_none());
        assert!(parse("--straight").unwrap().straight);
        for invalid in [
            "--capture",
            "--endpoint",
            "--endpoint --straight",
            "--endpoint a --endpoint b",
            "--first-person",
            "--endpoint a --first-person --capture",
            "--endpoint a --first-person --straight",
            "--recovery stop",
            "--adaptive model.json",
            "--endpoint a --adaptive",
            "--endpoint a --adaptive --capture",
            "--endpoint a --adaptive m.json --adaptive n.json",
            "--endpoint a --adaptive m.json --first-person",
            "--endpoint a --adaptive m.json --straight",
            "--endpoint a --adaptive m.json --recovery continue",
            "--endpoint a --recovery east",
            "--endpoint a --recovery stop --straight",
            "--endpoint a --recovery continue --first-person",
            "--endpoint a --recovery continue --recovery reroute",
        ] {
            assert!(parse(invalid).is_err(), "{invalid}");
        }
        assert_eq!(
            parse("--endpoint forest-demo --recovery reroute --capture")
                .unwrap()
                .recovery,
            Some(Choice::Reroute)
        );
        let opts = parse("--endpoint forest-demo --straight --capture").unwrap();
        assert_eq!(opts.endpoint.as_deref(), Some("forest-demo"));
        assert!(opts.capture && opts.straight && !opts.sensors_only());
        let opts = parse("--endpoint a --adaptive model.json --capture").unwrap();
        assert!(opts.capture && opts.sensors_only());
        assert_eq!(opts.adaptive.as_deref(), Some("model.json"));
        assert!(
            parse("--endpoint forest-demo --first-person")
                .unwrap()
                .first_person
        );
    }

    #[test]
    fn capture_matches_the_requested_state_before_saving() {
        let mut reply = CallToolResult::structured(json!({
            "episode_id": "abc", "tick": 12, "view": "follow"
        }));
        assert!(decode_capture(reply.clone(), "abc", 12, "follow").is_err());
        let png_header = b"\x89PNG\r\n\x1a\n";
        reply.content.push(ContentBlock::image(
            STANDARD.encode(png_header),
            "image/png",
        ));
        assert!(decode_capture(reply.clone(), "abc", 24, "follow").is_err());
        assert!(decode_capture(reply.clone(), "def", 12, "follow").is_err());
        assert!(decode_capture(reply.clone(), "abc", 12, "overview").is_err());
        assert_eq!(
            decode_capture(reply, "abc", 12, "follow").unwrap(),
            png_header
        );
    }

    #[test]
    fn first_person_checks_the_scan_before_moving() {
        let mut state = json!({
            "tick": 0, "observation": {
                "lidar_m": vec![0.; 16], "lidar_valid": vec![false; 16], "lidar_age_ticks": -1,
            }
        });
        check_lidar(&state, 0).unwrap();
        state["tick"] = json!(12);
        assert!(check_lidar(&state, 12).is_err());
        state["observation"]["lidar_age_ticks"] = json!(11);
        state["observation"]["lidar_valid"][1] = json!(true);
        state["observation"]["lidar_m"][1] = json!(9.);
        check_lidar(&state, 12).unwrap();
        assert!(check_lidar(&state, 0).is_err());
        for key in ["goal_right_forward_m", "imu_gyro_rad_s", "imu_accel_mps2"] {
            state["observation"][key] = json!([0., 0.]);
            assert!(check_lidar(&state, 12).is_err());
            state["observation"][key] = Value::Null;
        }
        check_lidar(&state, 12).unwrap();
        state["reward"] = json!(0.);
        assert!(check_lidar(&state, 12).is_err());
    }

    #[test]
    fn first_person_hides_pose_and_inspector() {
        let mut metadata = json!({
            "episode_id": "abc", "tick": 12, "view": "first_person", "inspector_visible": false,
        });
        let decode = |data| {
            let mut reply = CallToolResult::structured(data);
            reply.content.push(ContentBlock::image(
                STANDARD.encode(b"\x89PNG\r\n\x1a\n"),
                "image/png",
            ));
            decode_capture(reply, "abc", 12, "first_person")
        };
        decode(metadata.clone()).unwrap();
        for key in ["camera_position_m", "camera_xyzw"] {
            metadata[key] = json!([1., 2., 3.]);
            assert!(decode(metadata.clone()).is_err());
            metadata[key] = Value::Null;
        }
        decode(metadata.clone()).unwrap();
        metadata["inspector_visible"] = json!(true);
        assert!(decode(metadata).is_err());
    }
}
