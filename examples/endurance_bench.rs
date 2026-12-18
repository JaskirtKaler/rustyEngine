//! Matched F07 forest trials. Run with --no-default-features --example endurance_bench.
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    endurance::Snapshot,
    headless_app_with_damage,
    materials::{MaterialId, MaterialRegistry},
    plugins::robot::{DriveInput, DriveTelemetry, Rover},
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde_json::{Value, json};

const CLIMB: &str = include_str!("../assets/damage/f07-endurance.json");
const LOOP: &str = include_str!("../assets/damage/f07-loop.json");
const FOREST: u64 = 12345;

fn start(doc: &str) -> App {
    let m = MaterialRegistry::default();
    let robot = Robot::load(MK1, &m).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(FOREST),
        m,
        robot,
        DamageConfig::from_json(doc).unwrap(),
    )
}

fn run(app: &mut App, ticks: u32, throttle: f32) {
    app.world_mut().resource_mut::<DriveInput>().throttle = throttle;
    for _ in 0..ticks {
        app.update();
    }
}

fn record(app: &mut App) -> Value {
    let world = app.world_mut();
    let (pose, drive) = world
        .query_filtered::<(&Transform, &DriveTelemetry), With<Rover>>()
        .single(world)
        .unwrap();
    let s = world.resource::<DamageState>().endurance.as_ref().unwrap();
    assert!(s.valid());
    let sections: Vec<_> = s
        .wheels
        .iter()
        .map(|w| (&w.joint, MaterialId::Steel))
        .chain(s.rails.iter().map(|f| (f, MaterialId::Aluminum6061T6)))
        .map(|(f, material)| {
            json!({
                "peak_mpa": f.peak_pa / 1e6, "damage": f.damage,
                "damage_if_ended": f.damage_if_ended(material).unwrap(),
                "cycles": f.cycles, "open_legs": f.open_legs()
            })
        })
        .collect();
    let wheels: Vec<_> = s
        .wheels
        .iter()
        .enumerate()
        .map(|(i, w)| {
            json!({
                "motor_c":w.motor.temperature_c, "next_limit_nm":s.drive_fraction(i)*95.,
                "tread_loss_mm":w.wear.tread_loss_mm,"bearing_wear":w.wear.bearing_wear,
                "friction_work_j":w.wear.friction_work_j
            })
        })
        .collect();
    json!({"mission_tick":world.resource::<SimControl>().tick,"elapsed_ticks":s.elapsed_ticks,
        "rest_ticks":s.rest_ticks,"position_m":pose.translation.to_array(),"grade":drive.grade,
        "loaded_wheels":drive.loaded_wheels, "forward_mps":drive.forward_speed,
        "sections":sections, "wheels":wheels, "failures":s.failures})
}

fn repeat(doc: &str, ticks: u32, rest: u64) -> Value {
    let mut a = start(doc);
    run(&mut a, ticks, 1.);
    let first = record(&mut a);
    let checkpoint = serde_json::to_vec(&Snapshot::capture(a.world()).unwrap()).unwrap();
    let mut second = start(doc);
    serde_json::from_slice::<Snapshot>(&checkpoint)
        .unwrap()
        .restore(second.world_mut(), rest)
        .unwrap();
    let restart = record(&mut second);
    run(&mut second, ticks, 1.);
    json!({"first":first,"restart":restart,"second":record(&mut second)})
}

// Hold total drop height and gravitational potential input constant.
// Rebuild the course between drops while preserving component history.
fn landing(height_m: f64, count: usize) -> Value {
    let mut doc: Value = serde_json::from_str(CLIMB).unwrap();
    doc["drop"] = json!({"height_m":height_m,"shape":"plate","material":"granite"});
    let mut app = start(&doc.to_string());
    for i in 0..count {
        if i > 0 {
            let s = Snapshot::capture(app.world()).unwrap();
            app.world_mut().resource_mut::<SimControl>().reset_requested = true;
            app.update();
            s.restore(app.world_mut(), 0).unwrap();
        }
        run(&mut app, 240, 0.);
    }
    json!({"drop":doc["drop"],"count":count,"ticks_each":240,"throttle":0,"end":record(&mut app)})
}

fn main() {
    let mut control: Value = serde_json::from_str(CLIMB).unwrap();
    control["endurance"]["heater_w"] = json!(0.);
    let mut a = start(&control.to_string());
    run(&mut a, 1920, 1.);
    let mut live = start(CLIMB);
    run(&mut live, 960, 1.);
    let hot = record(&mut live);
    run(&mut live, 780, 0.);
    let cooled = record(&mut live);
    let mut goal = None;
    for _ in 0..(3600 - 1740) {
        run(&mut live, 1, 1.);
        let w = live.world_mut();
        let p = w
            .query_filtered::<&Transform, With<Rover>>()
            .single(w)
            .unwrap()
            .translation;
        if p.xz().distance(Vec2::new(0., -58.)) <= 2. {
            goal = Some(record(&mut live));
            break;
        }
    }
    assert!(goal.is_some());
    let report = json!({
        "world":"forest", "seed":FOREST, "world_version":WorldConfig::forest(FOREST).version,
        "tick_hz":HZ, "controls":{"throttle":1,"turn":0}, "robot":"rover_mk1",
        "wheel_order":["FL","FR","RL","RR"],
        "section_order":["joint_fl","joint_fr","joint_rl","joint_rr","frame_left","frame_right"],
        "climb":repeat(CLIMB,1920,1200), "heater_off":record(&mut a),
        "loop_no_rest":repeat(LOOP,600,0), "loop_10s_rest":repeat(LOOP,600,1200),
        "hard":landing(0.8,1), "small":landing(0.1,8),
        "live_replay":{"full_throttle":hot,"neutral_780_ticks":cooled,"full_throttle_to_goal":goal}
    });
    println!("{}", serde_json::to_string_pretty(&report).unwrap());
}
