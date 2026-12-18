//! Matched E08 forest trials with the real waypoint scorer.
//! cargo run --locked --no-default-features --features mcp --example electrical_bench
use bevy::prelude::*;
use bevy_rapier3d::prelude::LockedAxes;
use rusty_engine::{
    WorldConfig,
    agent::{ACTION_TICKS, Frame, TASK},
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::robot::{DriveInput, DriveTelemetry, Rover, Wheel},
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde_json::{Value, json};

const SEED: u64 = 12345;
const PROTECTED: &str = include_str!("../assets/damage/e08-protected.json");
const WET: &str = include_str!("../assets/damage/e08-wet.json");
const EMPTY: &str = include_str!("../assets/damage/e08-empty.json");
const LOW: &str = include_str!("../assets/damage/e08-low.json");

fn start(doc: &str) -> App {
    let registry = MaterialRegistry::default();
    let robot = Robot::load(MK1, &registry).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(SEED),
        registry,
        robot,
        DamageConfig::from_json(doc).unwrap(),
    )
}

fn record(app: &mut App) -> Value {
    let w = app.world_mut();
    let (pose, drive) = w
        .query_filtered::<(&Transform, &DriveTelemetry), With<Rover>>()
        .single(w)
        .unwrap();
    let state = w.resource::<DamageState>();
    let p = state.power.as_ref().unwrap();
    let h = state.endurance.as_ref().unwrap();
    let heat_j: f64 = h.wheels.iter().map(|wheel| wheel.motor.heat_input_j).sum();
    let heat_error_j = heat_j - p.loss_wh * 3600.;
    assert!(h.valid() && heat_error_j.abs() < 1e-6 && p.balance_error_wh().abs() < 1e-9);
    json!({"tick":w.resource::<SimControl>().tick,
        "position_m":pose.translation.to_array(),"forward":pose.forward().to_array(),
        "speed_mps":drive.forward_speed,"grade":drive.grade,
        "initial_wh":p.initial_wh,"used_wh":p.used_wh,"remaining_wh":p.remaining_wh,
        "aux_wh":p.idle_wh+p.sensors_wh.iter().sum::<f64>(),"shutdown_wh":p.shutdown_wh,
        "shaft_wh":p.shaft_wh,"loss_wh":p.loss_wh,"brake_wh":p.brake_wh,
        "balance_error_wh":p.balance_error_wh(),"heat_error_j":heat_error_j,
        "motor_c":h.wheels.each_ref().map(|w|w.motor.temperature_c),
        "draw_w":p.battery_w,"peak_w":p.peak_w,"supply_limited_ticks":p.limited_ticks,
        "requested_nm":p.motors.map(|m|m.requested_nm),"delivered_nm":p.motors.map(|m|m.delivered_nm),
        "depleted_tick":p.depleted_tick,"protection":p.protection})
}

fn run(app: &mut App, ticks: u32, throttle: f32) -> Value {
    app.world_mut().resource_mut::<DriveInput>().throttle = throttle;
    for _ in 0..ticks {
        app.update();
    }
    record(app)
}

// Inspect every completed tick for outages and endings. Score at the same
// decision boundaries as MCP, including the final, potentially short action.
fn mission(doc: &str) -> Value {
    let mut app = start(doc);
    app.world_mut().resource_mut::<SimControl>().paused = true;
    let mut before = Frame::read(app.world_mut(), 0).unwrap();
    let mut total = 0.;
    let mut missing = 0u64;
    let mut first_missing = None;
    let mut first_fresh = None;
    let mut imu_missing = 0u64;
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for tick in 1..=rusty_engine::agent::TIME_LIMIT {
        app.world_mut().resource_mut::<SimControl>().step_requested = true;
        app.update();
        let after = Frame::read(app.world_mut(), tick).unwrap();
        let obs = after.snapshot.observation;
        if obs.lidar_age_ticks < 0 {
            assert!(obs.lidar_valid.iter().all(|v| !*v));
            first_missing.get_or_insert(tick);
            missing += 1;
        } else if first_missing.is_some() {
            first_fresh.get_or_insert(tick);
        }
        imu_missing += u64::from(obs.imu_age_ticks < 0);
        if tick % ACTION_TICKS == 0 || after.snapshot.reason.is_some() {
            let t = after.transition_from(before);
            total += t.reward;
            if t.snapshot.reason.is_some() {
                return json!({"result":t.snapshot.reason, "reward":total, "last_action_ticks":t.ticks_advanced,
                    "lidar_missing_ticks":missing,"lidar_first_missing":first_missing,
                    "lidar_first_fresh":first_fresh, "imu_missing_ticks":imu_missing, "end":record(&mut app)});
            }
            before = after;
        }
    }
    unreachable!("waypoint task must end by its time limit")
}

fn main() {
    let mut stall = start(PROTECTED);
    let w = stall.world_mut();
    let bodies: Vec<_> = w
        .query_filtered::<Entity, Or<(With<Rover>, With<Wheel>)>>()
        .iter(w)
        .collect();
    for body in bodies {
        w.entity_mut(body).insert(LockedAxes::ROTATION_LOCKED);
    }
    let mut coast = start(PROTECTED);
    let launch = run(&mut coast, HZ, 1.);
    let result = json!({
        "seed":SEED,"robot":"rover_mk1","world":"forest","task":TASK,"tick_hz":HZ,
        "idle_60s":run(&mut start(PROTECTED),60*HZ,0.),
        "locked_1s":run(&mut stall,HZ,1.),
        "launch_1s":launch, "after_coast_1s":run(&mut coast,HZ,0.),
        "both_180":run(&mut start(PROTECTED),180,1.),
        "left_open_180":run(&mut start(include_str!("../assets/damage/e08-left.json")),180,1.),
        "wet":mission(WET),"low":mission(LOW),"empty":mission(EMPTY)
    });
    println!("{}", serde_json::to_string_pretty(&result).unwrap());
}

#[test]
fn task_scores_only_progress_and_goal_even_on_power_loss() {
    for doc in [LOW, EMPTY, WET] {
        let m = mission(doc);
        let end = &m["end"];
        if doc == WET {
            assert_eq!(m["result"], "goal");
            assert!(m["last_action_ticks"].as_u64().unwrap() < ACTION_TICKS);
            assert!(m["lidar_first_fresh"].is_number());
            assert_eq!(m["imu_missing_ticks"], 0);
        } else {
            assert_eq!(m["result"], "time_limit");
            assert_eq!(end["tick"], rusty_engine::agent::TIME_LIMIT);
            assert_eq!(end["remaining_wh"], 0.);
            assert!(m["imu_missing_ticks"].as_u64().unwrap() > 3500);
            assert_eq!(m["imu_missing_ticks"], m["lidar_missing_ticks"]);
        }
        let p = &end["position_m"];
        let distance = Vec2::new(
            p[0].as_f64().unwrap() as f32,
            -58. - p[2].as_f64().unwrap() as f32,
        )
        .length();
        let expected = (64. - f64::from(distance)) / 64. + f64::from(doc == WET);
        assert!((m["reward"].as_f64().unwrap() - expected).abs() < 1e-7);
    }
}
