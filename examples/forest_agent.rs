//! Run against a separate, persistent rusty-engine-mcp process. The policy
//! sees only tool results. Use --straight to reproduce the reference drive.
use rmcp::{
    Peer, RoleClient, ServiceExt, model::CallToolRequestParams, transport::TokioChildProcess,
};
use serde_json::{Value, json};
use std::{env, error::Error, path::PathBuf};
use tokio::process::Command;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

async fn call(client: &Peer<RoleClient>, name: &'static str, args: Value) -> Result<Value> {
    let Value::Object(args) = args else {
        unreachable!()
    };
    let reply = client
        .call_tool(CallToolRequestParams::new(name).with_arguments(args))
        .await?;
    if reply.is_error == Some(true) {
        return Err(format!("{name} failed: {:?}", reply.content).into());
    }
    reply
        .structured_content
        .ok_or_else(|| "missing structured result".into())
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

async fn drive(client: &Peer<RoleClient>, straight: bool) -> Result<()> {
    let status = call(client, "rover_status", json!({})).await?;
    if status["state"] != "idle" || status["api_version"] != 1 || status["task"] != "reach_north_v1"
    {
        return Err(format!("Expected an idle v1 forest server, received {status}").into());
    }
    let mut state = call(
        client,
        "rover_reset",
        json!({
            "instance_id": status["instance_id"], "op": status["next_op"],
            "expected_episode_id": status["episode_id"], "expected_tick": status["tick"],
            "task": status["task"], "seed": "12345"
        }),
    )
    .await?;
    let mut total = 0.;
    let mut corrections = 0;
    for decision in 1..=300 {
        // Deliberately leave the straight course for 0.3 s to test recovery.
        let turn = if straight {
            0.
        } else if decision <= 3 {
            0.28
        } else {
            let turn = steer(&state["observation"])?;
            corrections += usize::from(turn != 0.);
            turn
        };
        let before = state["tick"].as_u64().ok_or("missing tick")?;
        state = call(
            client,
            "rover_step",
            json!({
                "instance_id": state["instance_id"], "episode_id": state["episode_id"],
                "op": state["next_op"], "expected_tick": before, "throttle": 1., "turn": turn,
            }),
        )
        .await?;
        let elapsed = state["ticks_advanced"]
            .as_u64()
            .ok_or("missing elapsed ticks")?;
        if state["from_tick"] != before
            || !(1..=12).contains(&elapsed)
            || state["tick"] != before + elapsed
        {
            return Err("inconsistent step result".into());
        }
        total += state["reward"].as_f64().ok_or("missing reward")?;
        let done = state["terminated"] == true || state["truncated"] == true;
        if decision <= 5 || decision % 25 == 0 || done {
            println!(
                "decision={decision} tick={} elapsed={elapsed} turn={turn:+.3} goal_right_forward_m={}",
                state["tick"], state["observation"]["goal_right_forward_m"]
            );
        }
        if done {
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
    let args: Vec<_> = env::args_os().skip(1).collect();
    if !args.is_empty() && args != ["--straight"] {
        return Err("Usage: forest_agent [--straight]".into());
    }
    let binary = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/release")
        .join(format!("rusty-engine-mcp{}", env::consts::EXE_SUFFIX));
    let mut child = Command::new(binary);
    child.args(["--mode", "local"]);
    let mut client = ().serve(TokioChildProcess::new(child)?).await?;
    let result = drive(&client, !args.is_empty()).await;
    client.close().await?;
    result
}
