//! E08 end-to-end checks on the imported forest rover.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::{LockedAxes, RapierContextJoints};
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    electrical::PowerState,
    endurance::Snapshot,
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::{
        robot::{DriveInput, DriveTelemetry, Rover, Wheel},
        sensors::{ImuReading, LidarScan},
    },
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde_json::{Value, json};

const WET: &str = include_str!("../assets/damage/e08-wet.json");
const PROTECTED: &str = include_str!("../assets/damage/e08-protected.json");
const LEAK: &str = include_str!("../assets/damage/e08-leak.json");
const LOW: &str = include_str!("../assets/damage/e08-low.json");
const EMPTY: &str = include_str!("../assets/damage/e08-empty.json");
const LEFT: &str = include_str!("../assets/damage/e08-left.json");

fn setup(raw: &str) -> App {
    let registry = MaterialRegistry::default();
    let robot = Robot::load(MK1, &registry).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(12345),
        registry,
        robot,
        DamageConfig::from_json(raw).unwrap(),
    )
}
fn drive(app: &mut App, throttle: f32, n: u32) {
    app.world_mut().resource_mut::<DriveInput>().throttle = throttle;
    for _ in 0..n {
        app.update();
    }
}
fn power(a: &App) -> &PowerState {
    a.world()
        .resource::<DamageState>()
        .power
        .as_deref()
        .unwrap()
}
fn reset(a: &mut App) {
    a.world_mut().resource_mut::<SimControl>().reset_requested = true;
    a.update();
    assert_eq!(a.world().resource::<SimControl>().tick, 0);
    assert_eq!(power(a).used_wh, 0.);
}
fn balanced(a: &App) {
    let p = power(a);
    assert!(p.balance_error_wh().abs() < 1e-9);
    assert!((p.initial_wh - p.used_wh - p.remaining_wh).abs() < 1e-9);
    let h = a
        .world()
        .resource::<DamageState>()
        .endurance
        .as_ref()
        .unwrap();
    let heat_j: f64 = h.wheels.iter().map(|w| w.motor.heat_input_j).sum();
    assert!((p.loss_wh * 3600. - heat_j).abs() < 1e-6);
    for (m, w) in p.motors.iter().zip(&h.wheels) {
        assert_eq!(w.motor.heat_w, m.loss_w);
        assert!(m.delivered_nm.abs() <= m.limit_nm + 1e-9);
    }
}

#[test]
fn one_wh_at_idle_pause_and_coast() {
    let mut a = setup(PROTECTED);
    a.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    drive(&mut a, 0., 600);
    let p = power(&a);
    assert_eq!(a.world().resource::<SimControl>().tick, 60 * u64::from(HZ));
    assert_eq!(p.battery_w, 60.);
    assert!((p.used_wh - 1.).abs() < 1e-10);
    assert_eq!((p.shaft_wh, p.loss_wh), (0., 0.));
    balanced(&a);
    let paused = p.clone();
    a.world_mut().resource_mut::<SimControl>().paused = true;
    drive(&mut a, 1., 8);
    assert_eq!(power(&a), &paused);
    reset(&mut a);
    a.world_mut().resource_mut::<SimControl>().paused = false;
    drive(&mut a, 1., 10);
    let launched = power(&a).clone();
    assert!(launched.shaft_wh > 0. && launched.loss_wh > 0. && launched.limited_ticks > 0);
    drive(&mut a, 0., 10);
    let p = power(&a);
    assert_eq!(
        (p.shaft_wh, p.loss_wh),
        (launched.shaft_wh, launched.loss_wh)
    );
    assert!((p.used_wh - launched.used_wh - 1. / 60.).abs() < 1e-10);
    balanced(&a);
    drive(&mut a, -1., 1);
    assert!(power(&a).brake_wh > 0. && power(&a).used_wh > launched.used_wh);
    balanced(&a);
}

#[test]
fn locked_axles_heat_without_shaft_work_and_controller_limits_output() {
    let mut d: Value = serde_json::from_str(PROTECTED).unwrap();
    d["electrical"]["controller_fraction"] = json!(0.8);
    d["endurance"]["capacity_j_per_k"] = json!(2.);
    d["endurance"]["cooling_w_per_k"] = json!(0.5);
    let mut a = setup(&d.to_string());
    let world = a.world_mut();
    let bodies: Vec<_> = world
        .query_filtered::<Entity, Or<(With<Rover>, With<Wheel>)>>()
        .iter(world)
        .collect();
    for id in bodies {
        world.entity_mut(id).insert(LockedAxes::ROTATION_LOCKED);
    }
    drive(&mut a, 1., 1);
    let p = power(&a);
    assert_eq!(p.shaft_wh, 0.);
    assert!(
        p.motors
            .iter()
            .all(|m| m.requested_nm > 94. && m.delivered_nm == 76.)
    );
    assert!((p.battery_w - (60. + 4. * 240. * 0.8_f64.powi(2))).abs() < 1e-8);
    drive(&mut a, 1., 180);
    let p = power(&a);
    assert!(p.loss_wh > 0. && p.shaft_wh.abs() < 1e-10);
    assert!(
        p.motors
            .iter()
            .all(|m| m.delivered_nm < 76. && m.loss_w > 0.)
    );
    balanced(&a);
    drive(&mut a, 0., 600);
    drive(&mut a, 1., 1);
    assert_eq!(power(&a).motors[0].delivered_nm, 76.);
    balanced(&a);
}

fn pose(app: &mut App) -> Transform {
    let world = app.world_mut();
    *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap()
}

#[test]
fn switch_opens_only_the_left_pair_and_changes_heading() {
    let mut reference = setup(PROTECTED);
    let mut left = setup(LEFT);
    drive(&mut reference, 1., 180);
    drive(&mut left, 1., 180);
    let p = power(&left);
    assert_eq!(p.drive_online, [false, true]);
    for (i, m) in p.motors.iter().enumerate() {
        assert!(m.requested_nm > 1.);
        assert_eq!(m.delivered_nm > 0., i % 2 == 1);
        if i % 2 == 0 {
            assert_eq!((m.limit_nm, m.loss_w, m.electrical_w), (0., 0., 0.));
        }
    }
    assert!(p.sensors.lidar && p.sensors.imu && p.sensors.camera);
    assert_eq!(left.world().resource::<ImuReading>().sample_tick, Some(180));
    assert_eq!(left.world().resource::<LidarScan>().sample_tick, Some(169));
    let l = pose(&mut left);
    let r = pose(&mut reference);
    assert!(l.translation.x < r.translation.x - 0.1);
    assert!(l.forward().x < r.forward().x - 0.02);
    let w = left.world_mut();
    let joints = w.query::<&RapierContextJoints>().single(w).unwrap();
    assert_eq!(joints.impulse_joints.len(), 4);
    for (_, joint) in joints.impulse_joints.iter() {
        let motor = joint.data.as_revolute().unwrap().motor().unwrap();
        assert_eq!((motor.max_force, motor.impulse), (0., 0.));
    }
    balanced(&left);
}

#[test]
fn ford_drops_stale_scans_recovers_after_drying_and_spares_the_dry_branch() {
    let mut wet = setup(WET);
    let initial = power(&wet).clone();
    let mut first_loss = None;
    let mut restored = None;
    let mut fresh = None;
    for tick in 1..=1920 {
        drive(&mut wet, 1., 1);
        let p = power(&wet);
        assert!(p.sensors.camera && p.sensors.imu && p.drive_online == [true; 2]);
        assert_eq!(wet.world().resource::<ImuReading>().sample_tick, Some(tick));
        let scan = wet.world().resource::<LidarScan>();
        if !p.sensors.lidar {
            first_loss.get_or_insert(tick);
            assert!(scan.sample_tick.is_none() && scan.min_max().is_none());
        } else if first_loss.is_some() {
            restored.get_or_insert(tick);
            if let Some(t) = scan.sample_tick {
                if fresh.is_none() {
                    assert_eq!(t, tick);
                }
                fresh.get_or_insert(t);
            } else {
                assert!(scan.min_max().is_none());
            }
        }
    }
    let (off, on, scan) = (first_loss.unwrap(), restored.unwrap(), fresh.unwrap());
    assert!(off > 1200 && off < 1300 && (450..520).contains(&(on - off)));
    assert!(scan >= on && scan < on + 12 && scan % 12 == 1);
    let p = power(&wet);
    assert_eq!(p.protection.lidar_gap_ticks, on - off);
    assert_eq!(p.protection.lidar_trips, 1);
    assert_eq!(p.protection.events[0].source_tick, off - 1);
    assert_eq!(p.protection.events[1].effective_tick, on);
    assert!(p.peak_w <= 1800. + 1e-9 && p.limited_ticks > 0 && p.shaft_wh > 1.);
    let reference = p.clone();
    let w = wet.world_mut();
    assert!(w.query::<&DriveTelemetry>().single(w).unwrap().grade > 0.1);
    balanced(&wet);
    reset(&mut wet);
    assert_eq!(power(&wet), &initial);
    assert_eq!(wet.world().resource::<DriveInput>().throttle, 0.);
    wet.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    drive(&mut wet, 1., 160);
    assert_eq!(power(&wet), &reference);

    let mut protected = setup(PROTECTED);
    drive(&mut protected, 1., 1920);
    let p = power(&protected);
    assert!(p.protection.events.is_empty() && p.sensors.lidar);
    assert!(
        (p.sensors_wh[0] - reference.sensors_wh[0] - (on - off) as f64 * 15. / (3600. * HZ as f64))
            .abs()
            < 1e-10
    );
    balanced(&protected);

    let mut leak = setup(LEAK);
    drive(&mut leak, 1., 1920);
    let p = power(&leak);
    assert!(p.protection.left_latched && p.protection.left_latch_tick.unwrap() > off);
    assert_eq!(p.drive_online, [false, true]);
    assert!(p.sensors.lidar && p.sensors.imu && p.sensors.camera);
    assert_eq!(p.protection.lidar_gap_ticks, 0);
    assert_eq!(
        (p.motors[0].delivered_nm, p.motors[2].delivered_nm),
        (0., 0.)
    );
    assert!(p.motors[1].delivered_nm.abs() > 0. && p.motors[3].delivered_nm.abs() > 0.);
    balanced(&leak);
    reset(&mut leak);
    assert!(power(&leak).protection.events.is_empty());
    assert_eq!(power(&leak).drive_online, [true; 2]);
}

#[test]
fn exhaustion_mid_decision_agrees_with_single_steps_and_reset() {
    for raw in [LOW, EMPTY] {
        let mut a = setup(raw);
        let start = power(&a).clone();
        drive(&mut a, 1., 36);
        let done = power(&a).clone();
        assert_eq!(done.depleted_tick, Some(if raw == LOW { 33 } else { 0 }));
        assert_eq!(
            (done.remaining_wh, done.battery_w, done.voltage_v),
            (0., 0., 0.)
        );
        assert_eq!(done.used_wh, done.initial_wh);
        assert_eq!(done.sensors, default());
        assert_eq!(done.drive_online, [false; 2]);
        assert!(done.motors.iter().all(|m| m.delivered_nm == 0.));
        assert_eq!(a.world().resource::<ImuReading>().sample_tick, None);
        assert_eq!(a.world().resource::<LidarScan>().sample_tick, None);
        balanced(&a);
        let end = pose(&mut a);
        reset(&mut a);
        assert_eq!(power(&a), &start);
        a.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
        drive(&mut a, 1., 3);
        assert_eq!(power(&a), &done);
        assert_eq!(pose(&mut a), end);
    }
}

#[test]
fn invalid_supplies_and_partial_checkpoints_are_rejected() {
    let doc: Value = serde_json::from_str(WET).unwrap();
    for (field, value) in [
        ("version", json!(2)),
        ("initial_soc", json!(1.1)),
        ("capacity_wh", json!(-1.)),
        ("full_v", json!(39.)),
        ("max_a", json!(1.)),
        ("max_w", json!(59.)),
        ("efficiency", json!(0.)),
        ("controller_fraction", json!(-0.1)),
        ("lidar_w", json!(-1.)),
        ("drive_enabled", json!([true])),
        ("regen", json!(true)),
    ] {
        let mut d = doc.clone();
        d["electrical"][field] = value;
        assert!(DamageConfig::from_json(&d.to_string()).is_err(), "{field}");
    }
    let mut d = doc;
    d["endurance"]["heater_w"] = json!(1.);
    assert!(DamageConfig::from_json(&d.to_string()).is_err());
    d.as_object_mut().unwrap().remove("endurance");
    assert!(DamageConfig::from_json(&d.to_string()).is_err());
    let mut a = setup(WET);
    assert!(Snapshot::capture(a.world()).is_err());
    let plain = setup(include_str!("../assets/damage/f07-endurance.json"));
    assert!(
        Snapshot::capture(plain.world())
            .unwrap()
            .restore(a.world_mut(), 0)
            .is_err()
    );
}

#[test]
fn a_decimal_idle_load_at_the_bus_limit_keeps_the_sensors_online() {
    let mut d: Value = serde_json::from_str(PROTECTED).unwrap();
    d["electrical"]["lidar_w"] = json!(15.3);
    d["electrical"]["imu_w"] = json!(3.1);
    d["electrical"]["max_w"] = json!(60.4);
    let mut a = setup(&d.to_string());
    drive(&mut a, 1., 12);
    let p = power(&a);
    assert_eq!(p.battery_w, 60.4);
    assert!(p.sensors.camera && p.sensors.lidar && p.sensors.imu);
    assert!(p.motors.iter().all(|m| m.delivered_nm == 0.));
    assert!((p.used_wh - 60.4 / 36000.).abs() < 1e-12);
    balanced(&a);
}
