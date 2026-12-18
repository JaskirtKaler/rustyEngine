//! B05. Compare the solved MK1 bodies and sensors with the report, including
//! the exact tick on which the collider and constraints change.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{ApplyDamage, DamageConfig, DamageState, Detached, Part},
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::{
        robot::{DriveInput, Rover, Wheel},
        sensors::{ImuReading, LidarScan},
    },
    robotics::{MK1, Robot},
    sim_state::{SimConfig, SimControl, SimSet},
};
use serde_json::{Value, json};

const ROLL: &str = include_str!("../assets/damage/b05-roll.json");
const DETACH: &str = include_str!("../assets/damage/b05-separation.json");

fn forest(raw: &str) -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset = DamageConfig::from_json(raw).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset);
    let mut cfg = app.world_mut().resource_mut::<SimConfig>();
    cfg.lidar_period = 1;
    cfg.lidar_noise = 0.;
    app
}
fn variant(field: &str, value: Value) -> String {
    let mut cfg: Value = serde_json::from_str(ROLL).unwrap();
    cfg["frame"][field] = value;
    cfg.to_string()
}
fn advance(app: &mut App, n: usize) {
    for _ in 0..n {
        app.update();
    }
}
fn report(app: &App) -> Value {
    let w = app.world();
    w.resource::<DamageState>().report(
        w.resource(),
        w.resource(),
        w.resource(),
        w.resource(),
        w.resource::<SimControl>().tick,
    )
}
fn pose(app: &mut App) -> Transform {
    let w = app.world_mut();
    *w.query_filtered::<&Transform, With<Rover>>()
        .single(w)
        .unwrap()
}
fn reset(app: &mut App) {
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    let w = app.world();
    assert_eq!(w.resource::<SimControl>().tick, 0);
    assert_eq!(w.resource::<LidarScan>().sample_tick, None);
    assert_eq!(w.resource::<ImuReading>().sample_tick, None);
    assert_eq!(w.resource::<DriveInput>().throttle, 0.);
    let f = w.resource::<DamageState>().frame.as_ref().unwrap();
    assert!(f.first_yield.is_none() && !f.pending() && f.valid());
}

#[test]
fn actual_roll_updates_rapier_constraints_shell_and_optics_only_on_next_tick() {
    let mut app = forest(ROLL);
    advance(&mut app, 36);
    assert!(pose(&mut app).up().y < -0.75);
    advance(&mut app, 40);
    let w = app.world_mut();
    let state = w.resource::<DamageState>();
    let f = state.frame.as_ref().unwrap();
    let load = f.first_yield.unwrap();
    assert_eq!(
        (load.side, load.part, load.tick, load.effective_tick),
        (0, Part::WheelFl, 76, 77)
    );
    assert_eq!(load.at_m, 0.16);
    assert!(load.point_local_m[0] < -0.6 && load.point_local_m[2] < -0.6);
    assert!(load.stress_pa > load.yield_pa && load.deflection_m > load.residual_m);
    assert!(f.pending() && f.applied_tick.is_none());
    assert_eq!(f.offset_m(0, -0.54), 0.);
    let nominal = w.resource::<Robot>().clone();
    assert_eq!(state.lidar(&nominal), nominal.lidar);
    assert_eq!(state.camera(&nominal), nominal.camera);
    assert!(
        w.query_filtered::<&Collider, With<Rover>>()
            .single(w)
            .unwrap()
            .as_cuboid()
            .is_some()
    );
    app.update();
    let w = app.world_mut();
    let h = w
        .query_filtered::<&RapierColliderHandle, With<Rover>>()
        .single(w)
        .unwrap()
        .0;
    let colliders = w.query::<&RapierContextColliders>().single(w).unwrap();
    assert_eq!(
        colliders.colliders[h]
            .shape()
            .as_compound()
            .unwrap()
            .shapes()
            .len(),
        12
    );
    let mut wheels = w.query::<(&Wheel, &RapierImpulseJointHandle)>();
    let backend = w.query::<&RapierContextJoints>().single(w).unwrap();
    let state = w.resource::<DamageState>();
    let f = state.frame.as_ref().unwrap();
    assert_eq!(f.applied_tick, Some(77));
    assert_eq!(state.detached_count(), 0);
    assert!((f.offset_m(0, -0.54) as f64 - load.residual_m).abs() < 1e-6);
    for (wheel, handle) in wheels.iter(w) {
        let joint = &backend.impulse_joints.get(handle.0).unwrap().data;
        let mount = f.anchor(&nominal, wheel.slot());
        assert!(joint.local_anchor1().abs_diff_eq(mount.translation, 1e-6));
        // In Rapier 0.36 the local_axis1 accessor multiplies a point by
        // the whole pose. A direction needs only the frame rotation.
        let axis = joint.local_frame1.rotation * Vec3::X;
        assert!(axis.abs_diff_eq(mount.rotation * Vec3::X, 1e-6));
        assert!(!axis.abs_diff_eq(Vec3::X, 1e-5));
    }
    assert_ne!(state.camera(&nominal), nominal.camera);
    assert_ne!(state.lidar(&nominal), nominal.lidar);
    assert_ne!(state.imu(&nominal), nominal.imu);
    assert_eq!(w.resource::<LidarScan>().sample_tick, Some(77));
    assert_eq!(w.resource::<ImuReading>().sample_tick, Some(77));
}

#[test]
fn twelve_tick_actions_match_replay_and_pending_reset() {
    let mut app = forest(ROLL);
    let mut batched = forest(ROLL);
    batched.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    advance(&mut app, 84);
    advance(&mut batched, 7);
    let expected = report(&app);
    assert_eq!(expected, report(&batched));
    app.world_mut().resource_mut::<SimControl>().paused = true;
    advance(&mut app, 3);
    assert_eq!(report(&app), expected);
    reset(&mut app);
    app.world_mut().resource_mut::<SimControl>().paused = false;
    advance(&mut app, 76);
    assert!(
        app.world()
            .resource::<DamageState>()
            .frame
            .as_ref()
            .unwrap()
            .pending()
    );
    reset(&mut app);
    advance(&mut app, 84);
    assert_eq!(report(&app), expected);
}

#[test]
fn paired_control_changes_only_permanent_feedback() {
    let mut test = forest(ROLL);
    let mut control = forest(&variant("rigid_control", json!(true)));
    let mut thick = forest(&variant("wall_mm", json!(5)));
    for a in [&mut test, &mut control, &mut thick] {
        advance(a, 76);
    }
    assert_eq!(pose(&mut test), pose(&mut control));
    assert_eq!(report(&test)["events"], report(&control)["events"]);
    assert!(thick.world().resource::<Robot>().mass() > 113.9);
    for a in [&mut test, &mut control, &mut thick] {
        advance(a, 284);
        assert!(pose(a).up().y > 0.9);
        let start = pose(a);
        a.world_mut().resource_mut::<DriveInput>().throttle = 0.65;
        advance(a, 480);
        let travel = pose(a).translation - start.translation;
        assert!(travel.dot(*start.forward()) > 4.);
        let f = a.world().resource::<DamageState>().frame.as_ref().unwrap();
        assert!(f.valid());
    }
    assert!(report(&thick)["frame"]["first_yield"].is_null());
    assert!(report(&control)["frame"]["first_yield"].is_null());
    assert!(
        pose(&mut test)
            .translation
            .distance(pose(&mut control).translation)
            > 0.01
    );
    assert_ne!(
        test.world().resource::<LidarScan>().distances,
        control.world().resource::<LidarScan>().distances
    );
}

#[derive(Resource, Default)]
struct Boundary(Vec<(Entity, Transform, Velocity)>);

// The constraint removal itself must not teleport or kick any body.
// Freeze both sides of ApplyDamage, without advancing the solver in between.
fn before(mut snapshot: ResMut<Boundary>, bodies: Query<(Entity, &Transform, &Velocity)>) {
    snapshot.0.clear();
    snapshot
        .0
        .extend(bodies.iter().map(|(e, t, v)| (e, *t, *v)));
}
fn after(
    snapshot: Res<Boundary>,
    bodies: Query<(&Transform, &Velocity)>,
    debris: Query<&Wheel, With<Detached>>,
    clock: Res<SimControl>,
) {
    if clock.tick != 76 {
        return;
    }
    assert_eq!(snapshot.0.len(), 5);
    assert_eq!(debris.single().unwrap().slot(), 0);
    for &(entity, pose, velocity) in &snapshot.0 {
        let (t, v) = bodies.get(entity).unwrap();
        assert_eq!((*t, *v), (pose, velocity));
    }
}

#[test]
fn separation_has_an_independent_limit_and_keeps_all_five_masses_and_momenta() {
    let mut app = forest(DETACH);
    app.init_resource::<Boundary>().add_systems(
        FixedUpdate,
        (
            before.before(ApplyDamage),
            after.after(ApplyDamage).before(SimSet::Loads),
        ),
    );
    advance(&mut app, 77);
    let w = app.world_mut();
    assert_eq!(
        w.query::<&RapierContextJoints>()
            .single(w)
            .unwrap()
            .impulse_joints
            .len(),
        3
    );
    let bodies = &w.query::<&RapierRigidBodySet>().single(w).unwrap().bodies;
    assert_eq!(bodies.len(), 5);
    assert!((bodies.iter().map(|(_, b)| b.mass()).sum::<f32>() - 112.).abs() < 1e-4);
    let report = report(&app);
    assert_eq!(report["attached_mass_kg"], 106.);
    let frame = &report["frame"];
    assert_eq!(frame["valid"], true);
    let sep = &frame["separations"][0];
    assert_eq!(sep["part"], "wheel_fl");
    assert_eq!(sep["effective_tick"], 77);
    let r = &frame["records"][0];
    for member in ["bracket_response", "cross_response"] {
        let response = &r[member];
        let sum = response["first_reaction_n"].as_f64().unwrap()
            + response["second_reaction_n"].as_f64().unwrap();
        assert!((sum - r["vertical_n"].as_f64().unwrap()).abs() < 1e-6);
        assert_eq!(response["yielded"], false);
    }
    let impact = &frame["records"][0]["balance"];
    let separation = &sep["balance"];
    for balance in [impact, separation] {
        assert_eq!(balance["status"], "complete");
        assert_eq!(balance["before"]["mass_kg"], balance["after"]["mass_kg"]);
        for i in 0..3 {
            let delta = balance["after"]["momentum_ns"][i].as_f64().unwrap()
                - balance["before"]["momentum_ns"][i].as_f64().unwrap();
            let total = [
                "gravity_impulse_ns",
                "user_impulse_ns",
                "normal_impulse_ns",
                "inferred_shear_and_solver_ns",
            ]
            .iter()
            .map(|field| balance[field][i].as_f64().unwrap())
            .sum::<f64>();
            assert!((delta - total).abs() < 1e-6);
        }
    }
    assert!(impact["normal_impulse_ns"][1].as_f64().unwrap() > 100.);
    assert!(frame["plastic_work_j"].as_f64().unwrap() > 0.);
    assert!(frame["plastic_work_j"].as_f64().unwrap() < impact["net_loss_j"].as_f64().unwrap());
    reset(&mut app);
    let w = app.world_mut();
    assert_eq!(w.query::<&Detached>().iter(w).count(), 0);
    assert_eq!(w.query::<&ImpulseJoint>().iter(w).count(), 4);
}

#[test]
fn rejecting_unsupported_inputs_and_out_of_range_impact_preserves_geometry() {
    for (field, bad) in [
        ("version", json!(2)),
        ("material", json!("pine")),
        ("wall_mm", json!(0)),
        ("wall_mm", json!(4)),
        ("pulse_ms", json!(0)),
        ("joint", json!("unverified_weld")),
    ] {
        assert!(DamageConfig::from_json(&variant(field, bad)).is_err());
    }
    let mut app = forest(&variant("pulse_ms", json!(1)));
    advance(&mut app, 76);
    let r = report(&app);
    assert_eq!(r["frame"]["valid"], false);
    assert!(r["frame"]["records"][0]["rejection"].is_string());
    assert_eq!(r["frame"]["pending_tick"], Value::Null);
    assert_eq!(r["frame"]["first_yield"], Value::Null);
    assert_eq!(r["frame"]["plastic_work_j"], 0.);
}
