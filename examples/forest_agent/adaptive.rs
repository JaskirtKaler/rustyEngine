//! Sensors-only MCP runner. The policy receives pixels and a scan. The
//! request cursor, tick, completion flags and recording stay in this client.
use super::{Peer, Policy, Result, RoleClient, Value, json, read_frame, step};
pub(super) use rusty_engine::adaptive::onboard::SIZE;
use rusty_engine::{
    adaptive::{Scan, onboard::rgb8},
    agent::{ACTION_TICKS, TIME_LIMIT},
};
fn scan(state: &Value, tick: u64) -> Result<Scan> {
    if state["tick"] != tick
        || state["terminated"] != false
        || state["truncated"] != false
        || state.get("reward").is_some()
        || state.get("settings").is_some()
    {
        return Err("expected a sensors-only reply at the next action boundary".into());
    }
    // An explicit -1 age with no valid ranges can indicate a real outage.
    // The policy handles it differently from a missing or malformed scan.
    Ok(serde_json::from_value(state["observation"].clone())?)
}

pub(super) async fn run(
    client: &Peer<RoleClient>,
    mut state: Value,
    mut policy: Policy,
    record: bool,
) -> Result<()> {
    let mut last_mode = None;
    for index in 0..TIME_LIMIT.div_ceil(ACTION_TICKS) {
        let tick = index * ACTION_TICKS;
        let lidar = scan(&state, tick)?;
        // The viewer pauses and clears its inputs after each action. Any
        // failed read, decode or prediction exits before issuing another.
        let frame = read_frame(client, &state, "first_person").await?;
        let rgb = rgb8(&frame.png)?;
        let decision = policy.decide(&rgb, SIZE.0 as usize, SIZE.1 as usize, lidar)?;
        if record && (index.is_multiple_of(20) || last_mode != Some(decision.mode) || decision.stop)
        {
            frame.save()?;
        }
        last_mode = Some(decision.mode);
        println!("{}", json!({"tick":tick, "decision":decision}));
        if decision.stop {
            println!("{}", json!({"tick":tick, "outcome":"stopped"}));
            return Ok(());
        }
        state = step(
            client,
            &state,
            f64::from(decision.throttle),
            f64::from(decision.turn),
        )
        .await?;
        if state["terminated"] == true || state["truncated"] == true {
            if record {
                let final_frame = read_frame(client, &state, "first_person").await?;
                rgb8(&final_frame.png)?;
                final_frame.save()?;
            }
            println!(
                "{}",
                json!({"tick":state["tick"], "outcome":state["reason"]})
            );
            return Ok(());
        }
    }
    Err("decision limit reached without an ending".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scan_rejects_privileged_fields_missing_data_and_stale_ticks() {
        let mut state = json!({"tick":12, "terminated":false, "truncated":false, "observation":{
            "lidar_m":vec![0.;16], "lidar_valid":vec![false;16], "lidar_age_ticks":-1
        }});
        assert!(scan(&state, 12).is_ok());
        assert!(scan(&state, 24).is_err());
        for field in ["imu_gyro_rad_s", "goal_right_forward_m", "damage"] {
            let mut leaked = state.clone();
            leaked["observation"][field] = json!([1., 2.]);
            assert!(scan(&leaked, 12).is_err());
        }
        for field in ["settings", "reward"] {
            let mut leaked = state.clone();
            leaked[field] = json!(0.);
            assert!(scan(&leaked, 12).is_err());
        }
        let mut finished = state.clone();
        finished["terminated"] = json!(true);
        assert!(scan(&finished, 12).is_err());
        state["observation"]["lidar_valid"] = Value::Null;
        assert!(scan(&state, 12).is_err());
    }
}
