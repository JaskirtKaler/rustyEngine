//! The same MK1, forest and input stream end to end, including Rapier's
//! actual hinge limits, mission boundaries and JSON round trips.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::RapierContextJoints;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    endurance::{EnduranceState, Snapshot},
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::robot::{DriveInput, DriveTelemetry},
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use serde_json::{Value, json};

const CLIMB: &str = include_str!("../assets/damage/f07-endurance.json");
const LOOP: &str = include_str!("../assets/damage/f07-loop.json");

fn setup(raw: &str) -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        DamageConfig::from_json(raw).unwrap(),
    )
}

fn history(app: &App) -> &EnduranceState {
    app.world()
        .resource::<DamageState>()
        .endurance
        .as_deref()
        .unwrap()
}

fn drive(app: &mut App, ticks: u32, group: u32) {
    assert_eq!(ticks % group, 0);
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(group));
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..ticks / group {
        app.update();
    }
    assert!(history(app).valid());
}

fn reset(app: &mut App) {
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    assert_eq!(app.world().resource::<SimControl>().tick, 0);
    assert_eq!(history(app), &EnduranceState::default());
    assert_eq!(app.world().resource::<DriveInput>().throttle, 0.);
}

fn limits(app: &mut App) -> [f32; 4] {
    let mut out = [f32::NAN; 4];
    let world = app.world_mut();
    let joints = world.query::<&RapierContextJoints>().single(world).unwrap();
    for (_, joint) in joints.impulse_joints.iter() {
        let anchor = joint.data.local_anchor1();
        let slot = 2 * usize::from(anchor.z > 0.) + usize::from(anchor.x > 0.);
        out[slot] = joint.data.as_revolute().unwrap().motor().unwrap().max_force;
    }
    out
}

#[test]
fn loaded_climb_rest_reclimb_and_reset() {
    let mut app = setup(CLIMB);
    drive(&mut app, 1920, 4);
    let world = app.world_mut();
    let drive_data = world.query::<&DriveTelemetry>().single(world).unwrap();
    assert!(drive_data.grade > 0.1 && drive_data.loaded_wheels == 4);
    assert_eq!(limits(&mut app), [42.75; 4]);
    let hot = history(&app).clone();
    assert!(hot.wheels.iter().all(|w| w.motor.temperature_c > 85.
        && w.wear.tread_loss_mm > 0.
        && w.wear.bearing_wear > 0.));
    app.world_mut().resource_mut::<SimControl>().paused = true;
    for _ in 0..6 {
        app.update();
    }
    assert_eq!(history(&app), &hot);
    let snapshot = Snapshot::capture(app.world()).unwrap();
    reset(&mut app);
    snapshot.restore(app.world_mut(), 1200).unwrap();
    let cold = history(&app);
    assert_eq!(cold.elapsed_ticks, 3120);
    assert_eq!(cold.rest_ticks, 1200);
    assert_eq!(cold.rails, hot.rails);
    for (i, w) in cold.wheels.iter().enumerate() {
        assert_eq!(w.joint, hot.wheels[i].joint);
        assert_eq!(w.wear, hot.wheels[i].wear);
        assert_eq!(w.motor.heat_w, 0.);
        assert_eq!(w.motor.torque_fraction(), 1.);
    }
    app.world_mut().resource_mut::<SimControl>().paused = false;
    drive(&mut app, 1, 1);
    assert_eq!(limits(&mut app), [95.; 4]);
    drive(&mut app, 1919, 1);
    assert_eq!(limits(&mut app), [42.75; 4]);
    for (i, w) in history(&app).wheels.iter().enumerate() {
        assert!(w.wear.tread_loss_mm > hot.wheels[i].wear.tread_loss_mm);
        assert!(w.wear.bearing_wear > hot.wheels[i].wear.bearing_wear);
    }
    reset(&mut app);
}

#[test]
fn obstacle_passes_carry_identical_histories_through_saves_and_frame_grouping() {
    // Keep the history in memory while resetting only the course and
    // launch pose at the mission boundary. Compare with a fresh process's
    // equivalent startup and snapshot load, including unresolved ranges.
    let mut continuous = setup(LOOP);
    drive(&mut continuous, 600, 1);
    let first = history(&continuous).clone();
    assert!(first.failures.is_empty() && first.rails.iter().all(|s| s.open_legs() > 0));
    assert_eq!(
        continuous
            .world()
            .resource::<DamageState>()
            .edits
            .changes()
            .len(),
        2
    );
    reset(&mut continuous);
    continuous
        .world_mut()
        .resource_mut::<DamageState>()
        .endurance = Some(Box::new(first.clone()));
    drive(&mut continuous, 600, 1);
    let end = history(&continuous).clone();
    assert_eq!(end.elapsed_ticks, 1200);
    assert!(end.failures.len() >= 2, "{:?}", end.failures);
    assert!(end.failures[0].tick > 600);
    assert_eq!(limits(&mut continuous), [0.; 4]);
    for group in [2, 4, 12] {
        let mut saved = setup(LOOP);
        drive(&mut saved, 600, group);
        assert_eq!(history(&saved), &first);
        let json = serde_json::to_vec(&Snapshot::capture(saved.world()).unwrap()).unwrap();
        let mut loaded = setup(LOOP);
        serde_json::from_slice::<Snapshot>(&json)
            .unwrap()
            .restore(loaded.world_mut(), 0)
            .unwrap();
        assert_eq!(history(&loaded), &first);
        drive(&mut loaded, 600, group);
        assert_eq!(history(&loaded).failures, end.failures);
        assert_eq!(history(&loaded), &end);
        let failed = Snapshot::capture(loaded.world()).unwrap();
        reset(&mut loaded);
        failed.restore(loaded.world_mut(), 1200).unwrap();
        drive(&mut loaded, 1, 1);
        assert_eq!(limits(&mut loaded), [0.; 4]);
        assert_eq!(history(&loaded).failures, end.failures);
        reset(&mut loaded);
        drive(&mut loaded, 1, 1);
        assert_eq!(limits(&mut loaded), [95.; 4]);
    }
}

#[test]
fn isolation_starts_only_on_the_tick_after_crossing_a_limit() {
    let mut a = setup(LOOP);
    let mut b = setup(LOOP);
    drive(&mut a, 600, 1);
    let s = Snapshot::capture(a.world()).unwrap();
    s.restore(b.world_mut(), 0).unwrap();
    for _ in 0..600 {
        let before = history(&b).failures.len();
        let caps = std::array::from_fn(|i| history(&b).drive_fraction(i) as f32 * 95.);
        drive(&mut b, 1, 1);
        assert_eq!(limits(&mut b), caps);
        if history(&b).failures.len() > before {
            let tick = history(&b).elapsed_ticks;
            assert_eq!(history(&b).failures[0].effective_tick, tick + 1);
            let mut batch = setup(LOOP);
            Snapshot::capture(a.world())
                .unwrap()
                .restore(batch.world_mut(), 0)
                .unwrap();
            let offset = (tick - 600) as u32 - 3;
            drive(&mut batch, offset, 1);
            drive(&mut batch, 12, 12);
            drive(&mut b, 9, 1);
            assert_eq!(history(&batch), history(&b));
            assert!(limits(&mut b).contains(&0.));
            return;
        }
    }
    panic!("accelerated fixture missed its service limit");
}

#[test]
fn invalid_models_and_incompatible_or_corrupt_histories_fail_without_mutation() {
    let preset: Value = serde_json::from_str(CLIMB).unwrap();
    for (key, value) in [
        ("version", json!(2)),
        ("capacity_j_per_k", json!(0.)),
        ("cooling_w_per_k", json!(-1.)),
        ("heater_w", json!(-1.)),
        ("ambient_c", json!(98.)),
        ("fatigue_limit", json!(0.)),
    ] {
        let mut d = preset.clone();
        d["endurance"][key] = value;
        assert!(DamageConfig::from_json(&d.to_string()).is_err());
    }
    for other in [
        include_str!("../assets/damage/c06-seawater.json"),
        include_str!("../assets/damage/b05-roll.json"),
        include_str!("../assets/damage/d03-corner.json"),
    ] {
        let mut d: Value = serde_json::from_str(other).unwrap();
        d["endurance"] = preset["endurance"].clone();
        assert!(DamageConfig::from_json(&d.to_string()).is_err());
    }
    let mut source = setup(CLIMB);
    drive(&mut source, 120, 12);
    let snap = Snapshot::capture(source.world()).unwrap();
    assert!(snap.clone().restore(source.world_mut(), 0).is_err());
    let mut dest = setup(CLIMB);
    assert!(snap.clone().restore(dest.world_mut(), u64::MAX).is_err());
    let doc = serde_json::to_value(snap).unwrap();
    for (path, bad) in [
        ("/identity/robot_schema", json!(22)),
        ("/identity/definition_sha256", json!("other")),
        ("/identity/rig_sha256", json!("other")),
        ("/identity/material_schema", json!(0)),
        ("/identity/materials_sha256", json!("changed")),
        ("/identity/wheel_ids/1", json!("rear")),
        ("/identity/units/stress", json!("MPa")),
        ("/identity/endurance/heater_w", json!(10.)),
        ("/version", json!(3)),
        ("/elapsed_s", json!(9.5)),
        ("/history/rails/0/samples", json!(2)),
        ("/history/wheels/0/motor/temperature_c", json!(-999.)),
        ("/history/wheels/1/wear/tread_loss_mm", json!(-1.)),
        ("/history/wheels/2/joint/turns_pa", json!([4., 4.])),
        (
            "/history/failures",
            json!([{"part_id":"joint_fl","tick":1,"effective_tick":2,"substep":1}]),
        ),
    ] {
        let mut data = doc.clone();
        *data.pointer_mut(path).unwrap() = bad;
        assert!(
            serde_json::from_value::<Snapshot>(data)
                .unwrap()
                .restore(dest.world_mut(), 0)
                .is_err(),
            "{path}"
        );
        assert_eq!(history(&dest), &EnduranceState::default());
    }
}

#[test]
fn cli_requires_opt_in_and_never_overwrites_an_endurance_file() {
    use std::{fs, process::Command};
    let dir = std::env::temp_dir().join(format!("f07-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_rusty-engine"))
            .args([
                "--headless",
                "--world",
                "forest",
                "--robot",
                "rover_mk1",
                "--seed",
                "12345",
                "--steps",
                "12",
                "--throttle",
                "1",
                "--damage",
                "assets/damage/f07-endurance.json",
            ])
            .args(args)
            .output()
            .unwrap()
    };
    let a = dir.join("first.json");
    let b = dir.join("second.json");
    let first = a.to_str().unwrap();
    let second = b.to_str().unwrap();
    assert!(!run(&["--rest-ticks", "10"]).status.success());
    assert!(run(&["--save-endurance", first]).status.success());
    let bytes = fs::read(&a).unwrap();
    assert!(!run(&["--save-endurance", first]).status.success());
    assert_eq!(bytes, fs::read(&a).unwrap());
    // An alternative spelling of an input or output snapshot cannot
    // turn an authorized report replacement into a snapshot overwrite.
    let alias = dir.join(".").join("first.json");
    assert!(
        !run(&[
            "--load-endurance",
            first,
            "--damage-log",
            alias.to_str().unwrap(),
            "--overwrite-damage-log"
        ])
        .status
        .success()
    );
    assert_eq!(bytes, fs::read(&a).unwrap());
    let alias = dir.join(".").join("second.json");
    assert!(
        !run(&[
            "--save-endurance",
            second,
            "--damage-log",
            alias.to_str().unwrap(),
            "--overwrite-damage-log"
        ])
        .status
        .success()
    );
    if b.exists() {
        assert_eq!(bytes, fs::read(&b).unwrap());
        fs::remove_file(&b).unwrap();
    }
    let result = run(&[
        "--load-endurance",
        first,
        "--rest-ticks",
        "1200",
        "--save-endurance",
        second,
    ]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let doc: Value = serde_json::from_slice(&fs::read(&b).unwrap()).unwrap();
    assert_eq!(doc["history"]["elapsed_ticks"], 1224);
    assert_eq!(doc["history"]["rails"][0]["samples"], 48);
    assert!(!doc.to_string().contains(first));
    fs::remove_file(a).unwrap();
    fs::remove_file(b).unwrap();
    fs::remove_dir(dir).unwrap();
}
