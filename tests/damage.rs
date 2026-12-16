//! D03 — actual MK1 impacts, constraint changes and matched forest drives.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, Detached, DriveDisconnected, Effect, Object, Part},
    headless_app_with_damage,
    materials::{MaterialId, MaterialRegistry},
    plugins::{
        robot::{DriveInput, DriveTelemetry, Rover, Wheel},
        sensors::{ImuReading, LidarScan},
    },
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use serde_json::{Value, json};

const CORNER: &str = include_str!("../assets/damage/d03-corner.json");
const LEVEL: &str = include_str!("../assets/damage/d03-level.json");
const DRIVE: &str = include_str!("../assets/damage/d03-drive.json");
const QUICK: &str = include_str!("fixtures/d03_tick3.json");

fn forest(json: &str) -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        DamageConfig::from_json(json).unwrap(),
    )
}

fn advance(app: &mut App, ticks: usize) {
    for _ in 0..ticks {
        app.update();
    }
}

fn pose(app: &mut App) -> Transform {
    let w = app.world_mut();
    *w.query_filtered::<&Transform, With<Rover>>()
        .single(w)
        .unwrap()
}

fn heading(t: Transform) -> f32 {
    t.forward().x.atan2(-t.forward().z).to_degrees()
}

fn check_bodies(app: &mut App, detached: usize) {
    let w = app.world_mut();
    let state = w.resource::<DamageState>();
    assert_eq!(state.detached_count(), detached);
    assert_eq!(
        state.attached_mass(w.resource::<Robot>()),
        112. - 6. * detached as f32
    );
    assert_eq!(w.query::<&ImpulseJoint>().iter(w).count(), 4 - detached);
    assert_eq!(w.query::<&Detached>().iter(w).count(), detached);
    let (bodies, joints) = w
        .query::<(&RapierRigidBodySet, &RapierContextJoints)>()
        .single(w)
        .unwrap();
    assert_eq!(joints.impulse_joints.len(), 4 - detached);
    assert_eq!(bodies.bodies.len(), 5);
    assert!((bodies.bodies.iter().map(|(_, b)| b.mass()).sum::<f32>() - 112.).abs() < 1e-4);
    for (&entity, &handle) in bodies.entity2body() {
        if w.get::<Detached>(entity).is_some() {
            assert_eq!(w.get::<Wheel>(entity).unwrap().slot(), 0);
            assert!(w.get::<ImpulseJoint>(entity).is_none());
            assert!(w.get::<RapierImpulseJointHandle>(entity).is_none());
            assert!(
                joints
                    .impulse_joints
                    .iter()
                    .all(|(_, joint)| joint.body2() != handle)
            );
        }
    }
    assert!(
        w.query::<&DriveTelemetry>()
            .single(w)
            .unwrap()
            .loaded_wheels
            <= 4 - detached
    );
}

#[test]
fn level_and_corner_from_two_metres_then_replay_the_same_drive() {
    let mut level = forest(LEVEL);
    advance(&mut level, 180);
    check_bodies(&mut level, 0);
    let state = level.world().resource::<DamageState>();
    assert!(state.transitions().is_empty());
    let contacts: Vec<_> = state.events().iter().take_while(|e| e.tick == 77).collect();
    assert_eq!(contacts.len(), 4);
    for event in contacts {
        assert!(event.mount_impulse_ns.unwrap() < 190.);
        assert_eq!(event.other, Object::Fixture);
        println!(
            "level {:?} {:.3} / {:.3} N·s",
            event.part,
            event.normal_impulse_ns,
            event.mount_impulse_ns.unwrap()
        );
    }
    let mut corner = forest(CORNER);
    let mut control: Value = serde_json::from_str(CORNER).unwrap();
    control["mount_limit_ns"] = Value::Null;
    let mut intact = forest(&control.to_string());
    advance(&mut corner, 77);
    advance(&mut intact, 77);
    assert!(
        pose(&mut corner)
            .translation
            .distance(pose(&mut intact).translation)
            < 0.001
    );
    check_bodies(&mut corner, 0);
    let state = corner.world().resource::<DamageState>();
    let hit = &state.events()[0];
    assert_eq!(
        (hit.tick, hit.substep, hit.part, hit.other, hit.material),
        (77, 2, Part::WheelFl, Object::Fixture, MaterialId::Granite)
    );
    assert!((hit.closing_mps - 6.24).abs() < 0.05);
    assert!(hit.normal_impulse_ns > hit.mount_impulse_ns.unwrap());
    assert!(hit.mount_impulse_ns.unwrap() >= 190.);
    assert_eq!(state.pending_count(), 2);
    let first = hit.clone();
    println!("corner {hit:?}");
    let old_scan = corner.world().resource::<LidarScan>().sample_tick;
    corner.update();
    check_bodies(&mut corner, 1);
    let state = corner.world().resource::<DamageState>();
    assert_eq!(state.pending_count(), 0);
    assert_eq!(state.transitions()[0].effect, Effect::Detach);
    assert_eq!(state.transitions()[0].effective_tick, 78);
    assert_eq!(state.transitions()[1].part, Part::SensorBracket);
    assert_eq!(corner.world().resource::<LidarScan>().sample_tick, old_scan);
    let w = corner.world_mut();
    let loose = w
        .query_filtered::<&Velocity, With<Detached>>()
        .single(w)
        .unwrap();
    assert!(loose.linear.length() > 0.01);
    advance(&mut corner, 102);
    advance(&mut intact, 103);
    for app in [&mut corner, &mut intact] {
        let start = pose(app);
        app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        advance(app, 108);
        let t = pose(app);
        let d = app.world().resource::<DamageState>();
        println!(
            "{} detached, position {:?} yaw {:.3}° to {:?} yaw {:.3}°, events {} log {} B",
            d.detached_count(),
            start.translation,
            heading(start),
            t.translation,
            heading(t),
            d.events().len(),
            d.log_bytes()
        );
        for e in d.events().iter().skip(1) {
            println!(
                "#{} {:?} {:?} {:.3} / {:.3} N·s",
                e.tick,
                e.part,
                e.other,
                e.normal_impulse_ns,
                e.mount_impulse_ns.unwrap_or_default()
            );
        }
    }
    check_bodies(&mut corner, 1);
    check_bodies(&mut intact, 0);
    assert!(
        pose(&mut corner)
            .translation
            .distance(pose(&mut intact).translation)
            > 0.1
    );
    assert!((heading(pose(&mut corner)) - heading(pose(&mut intact))).abs() > 1.);
    for _ in 0..2 {
        corner
            .world_mut()
            .resource_mut::<SimControl>()
            .reset_requested = true;
        corner.update();
        let w = corner.world_mut();
        let d = w.resource::<DamageState>();
        assert!(d.transitions().is_empty() && d.events().is_empty() && d.pending_count() == 0);
        assert_eq!(d.lidar(w.resource::<Robot>()), w.resource::<Robot>().lidar);
        assert_eq!(
            d.camera(w.resource::<Robot>()),
            w.resource::<Robot>().camera
        );
        assert_eq!(w.resource::<SimControl>().tick, 0);
        assert_eq!(w.resource::<LidarScan>().sample_tick, None);
        assert_eq!(w.resource::<ImuReading>().sample_tick, None);
        assert_eq!(w.resource::<DriveInput>().throttle, 0.);
        assert_eq!(w.query::<&Detached>().iter(w).count(), 0);
        assert_eq!(w.query::<&ImpulseJoint>().iter(w).count(), 4);
        corner.update();
        check_bodies(&mut corner, 0);
        advance(&mut corner, 77);
        check_bodies(&mut corner, 1);
        let replay = &corner.world().resource::<DamageState>().events()[0];
        assert_eq!((replay.tick, replay.part), (first.tick, first.part));
        assert!((replay.normal_impulse_ns - first.normal_impulse_ns).abs() < 0.001);
    }
}

#[test]
fn synthetic_limit_is_inclusive_and_failure_is_once_per_attachment() {
    let mut reference = forest(QUICK);
    advance(&mut reference, 3);
    let measured = reference.world().resource::<DamageState>().events()[0]
        .mount_impulse_ns
        .unwrap();
    assert!(measured > 0.);
    for (limit, expected) in [(measured + 0.01, 0), (measured, 1), (measured - 0.01, 1)] {
        let mut raw: Value = serde_json::from_str(QUICK).unwrap();
        raw["mount_limit_ns"] = json!(limit);
        let mut app = forest(&raw.to_string());
        advance(&mut app, 3);
        let d = app.world().resource::<DamageState>();
        assert_eq!(d.pending_count(), expected);
        assert_eq!(d.events()[0].mount_impulse_ns, Some(measured));
        check_bodies(&mut app, 0);
        app.update();
        check_bodies(&mut app, expected);
        advance(&mut app, 8);
        let d = app.world().resource::<DamageState>();
        assert_eq!(d.transitions().len(), expected);
        assert_eq!(d.events().len(), 1);
        check_bodies(&mut app, expected);
    }
}

#[test]
fn coupling_failure_freewheels_with_an_intact_hinge_and_offline_lidar_waits_for_its_poll() {
    let mut input: Value = serde_json::from_str(QUICK).unwrap();
    input["coupling_limit_ns"] = input["mount_limit_ns"].take();
    input["bracket"] = json!({"limit_ns":1.,"lidar_failed":true});
    let mut app = forest(&input.to_string());
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    app.update();
    let scan = app.world().resource::<LidarScan>().distances;
    assert!(scan.iter().any(Option::is_some));
    advance(&mut app, 11);
    check_bodies(&mut app, 0);
    let w = app.world_mut();
    let off = w
        .query_filtered::<Entity, With<DriveDisconnected>>()
        .single(w)
        .unwrap();
    let joints = w.query::<&RapierContextJoints>().single(w).unwrap();
    let handle = joints.entity2impulse_joint()[&off];
    let motor = joints
        .impulse_joints
        .get(handle)
        .unwrap()
        .data
        .as_revolute()
        .unwrap()
        .motor()
        .unwrap();
    assert_eq!(
        (motor.max_force, motor.target_vel, motor.impulse),
        (0., 0., 0.)
    );
    assert!(w.resource::<DamageState>().lidar_failed());
    assert_eq!(w.resource::<LidarScan>().sample_tick, Some(1));
    assert_eq!(w.resource::<LidarScan>().distances, scan);
    app.update();
    let scan = app.world().resource::<LidarScan>();
    assert_eq!(scan.sample_tick, Some(13));
    assert!(scan.distances.iter().all(Option::is_none));
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    assert!(!app.world().resource::<DamageState>().lidar_failed());
    let w = app.world_mut();
    assert_eq!(w.query::<&DriveDisconnected>().iter(w).count(), 0);
}

#[test]
fn paused_impact_reset_and_twelve_tick_batch_match_single_steps() {
    let mut singles = forest(QUICK);
    advance(&mut singles, 3);
    singles.world_mut().resource_mut::<SimControl>().paused = true;
    advance(&mut singles, 10);
    assert_eq!(singles.world().resource::<SimControl>().tick, 3);
    assert_eq!(singles.world().resource::<DamageState>().pending_count(), 1);
    check_bodies(&mut singles, 0);
    singles
        .world_mut()
        .resource_mut::<SimControl>()
        .reset_requested = true;
    singles.update();
    singles.world_mut().resource_mut::<SimControl>().paused = false;
    singles.update();
    assert_eq!(singles.world().resource::<DamageState>().pending_count(), 0);
    assert!(
        singles
            .world()
            .resource::<ImuReading>()
            .acceleration
            .length()
            < 0.1
    );
    check_bodies(&mut singles, 0);
    advance(&mut singles, 11);
    let mut batched = forest(QUICK);
    batched.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    batched.update();
    for app in [&mut singles, &mut batched] {
        assert_eq!(app.world().resource::<SimControl>().tick, 12);
        check_bodies(app, 1);
    }
    assert!(
        pose(&mut singles)
            .translation
            .distance(pose(&mut batched).translation)
            < 0.001
    );
    let records = |a: &App| {
        let w = a.world();
        w.resource::<DamageState>().report(
            w.resource::<DamageConfig>(),
            w.resource::<WorldConfig>(),
            w.resource::<Robot>(),
            w.resource::<MaterialRegistry>(),
            12,
        )
    };
    let report = records(&singles);
    assert_eq!(report, records(&batched));
    assert_eq!(report["transitions"][0]["effective_tick"], 4);
    assert_eq!(report["events"][0]["part"], "wheel_fl");
    assert_eq!(report["events"][0]["tick"], 3);
    assert_eq!(report["initial"]["velocity_mps"], json!([0., -2.5, 0.]));
}

#[test]
fn resting_ford_tile_boundaries_and_braking_do_not_break_the_mk1() {
    let mut app = forest(DRIVE);
    advance(&mut app, 120);
    check_bodies(&mut app, 0);
    assert!(app.world().resource::<DamageState>().events().is_empty());
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    advance(&mut app, 1308);
    let w = app.world_mut();
    let water = w.query::<&DriveTelemetry>().single(w).unwrap().water_depth;
    assert!(water > 0.1);
    advance(&mut app, 492);
    assert!(pose(&mut app).translation.z < -50.);
    app.world_mut().resource_mut::<DriveInput>().throttle = 0.;
    advance(&mut app, 120);
    check_bodies(&mut app, 0);
    let w = app.world_mut();
    assert!(
        w.query::<&DriveTelemetry>()
            .single(w)
            .unwrap()
            .forward_speed
            .abs()
            < 0.01
    );
    let d = w.resource::<DamageState>();
    assert!(d.events().is_empty() && d.transitions().is_empty());
}

#[test]
fn reject_bad_presets_before_spawning() {
    for raw in [
        r#"{"version":2}"#,
        r#"{"version":1,"drop":{"height_m":-1}}"#,
        r#"{"version":1,"drop":{"height_m":2,"shape":"plate"}}"#,
        r#"{"version":1,"drop":{"height_m":2,"shape":"rock","material":"freshwater"}}"#,
        r#"{"version":1,"mount_limit_ns":0}"#,
        r#"{"version":1,"coupling_limit_ns":1e99}"#,
        r#"{"version":1,"mount_limit_n":12}"#,
        r#"{"version":1,"bracket":{"limit_ns":2,"lidar_yaw_deg":181}}"#,
        r#"{"version":1,"bracket":{"limit_ns":2}}"#,
    ] {
        assert!(DamageConfig::from_json(raw).is_err(), "{raw}");
    }
}

#[test]
fn corner_on_the_same_plate_isolates_the_attitude_change() {
    let mut data: Value = serde_json::from_str(CORNER).unwrap();
    data["drop"]["shape"] = json!("plate");
    let mut app = forest(&data.to_string());
    advance(&mut app, 180);
    check_bodies(&mut app, 1);
    let first = &app.world().resource::<DamageState>().events()[0];
    assert_eq!(
        (first.part, first.tick, first.other),
        (Part::WheelFl, 77, Object::Fixture)
    );
    println!("corner on plate {first:?}");
}

#[test]
fn debris_keeps_its_ground_when_the_rover_leaves_the_spawn_region() {
    use rusty_engine::{plugins::streaming::PhysicsChunks, world::ChunkCoord};
    let mut app = forest(CORNER);
    advance(&mut app, 180);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    advance(&mut app, 2220);
    check_bodies(&mut app, 1);
    let center = pose(&mut app).translation;
    let w = app.world_mut();
    let wheel = w
        .query_filtered::<&Transform, With<Detached>>()
        .single(w)
        .unwrap()
        .translation;
    assert!(center.distance(wheel) > 50., "{center:?} {wheel:?}");
    assert!(
        w.resource::<PhysicsChunks>()
            .contains(ChunkCoord::at(wheel.xz()))
    );
    assert!(wheel.y > w.resource::<WorldConfig>().sample(wheel.x, wheel.z).height);
    println!("D03 free drive {center:.4?}, wheel {wheel:.4?}");
}

#[test]
fn physics_messages_are_delivered_and_retire_across_damaged_episodes() {
    let mut app = forest(QUICK);
    let mut masses = app
        .world()
        .resource::<Messages<MassModifiedMessage>>()
        .get_cursor();
    for _ in 0..32 {
        let mut delivered = 0;
        for _ in 0..12 {
            app.update();
            delivered += masses.read(app.world().resource()).count();
        }
        assert!(
            delivered > 0,
            "the physics reader still needs fresh mass updates"
        );
        check_bodies(&mut app, 1);
        let queue = app.world().resource::<Messages<MassModifiedMessage>>();
        assert!(queue.is_empty(), "{} stale mass messages", queue.len());
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        assert_eq!(app.world().resource::<SimControl>().tick, 0);
    }
}

#[test]
fn optional_contact_notifications_expire_after_their_producers_stop() {
    let mut app = forest(QUICK);
    let w = app.world_mut();
    let wheels: Vec<_> = w.query_filtered::<Entity, With<Wheel>>().iter(w).collect();
    for &wheel in &wheels {
        w.entity_mut(wheel).insert((
            ActiveEvents::COLLISION_EVENTS | ActiveEvents::CONTACT_FORCE_EVENTS,
            ContactForceEventThreshold(0.),
        ));
    }
    let mut collision = false;
    let mut force = false;
    for _ in 0..20 {
        app.update();
        collision |= !app
            .world()
            .resource::<Messages<CollisionEvent>>()
            .is_empty();
        force |= !app
            .world()
            .resource::<Messages<ContactForceEvent>>()
            .is_empty();
    }
    assert!(collision && force, "both event producers must be exercised");
    for wheel in wheels {
        app.world_mut()
            .entity_mut(wheel)
            .insert(ActiveEvents::empty());
    }
    advance(&mut app, 6);
    assert!(
        app.world()
            .resource::<Messages<CollisionEvent>>()
            .is_empty()
    );
    assert!(
        app.world()
            .resource::<Messages<ContactForceEvent>>()
            .is_empty()
    );
}
