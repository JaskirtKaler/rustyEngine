//! Seeded trail driving, hill starts and the limits of wheel-only propulsion.
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig, headless_app_with,
    plugins::robot::{DriveInput, DriveTelemetry, Rover, Wheel},
    sim_state::{HZ, SurfaceType},
    world::SPAWN,
};

fn chassis(app: &mut App) -> Transform {
    let world = app.world_mut();
    *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap()
}

fn telemetry(app: &mut App) -> &DriveTelemetry {
    let world = app.world_mut();
    world.query::<&DriveTelemetry>().single(world).unwrap()
}

fn heading_degrees(pose: Transform) -> f32 {
    let forward = pose.forward();
    forward.x.atan2(-forward.z).to_degrees()
}

fn drive(app: &mut App, throttle: f32, turn: f32, ticks: u32) {
    app.insert_resource(DriveInput { throttle, turn });
    for _ in 0..ticks {
        app.update();
    }
}

fn pose(app: &mut App) -> (Vec2, f32) {
    let body = chassis(app);
    (body.translation.xz(), heading_degrees(body))
}

/// Position the intact five-body assembly before the first physics tick.
fn place(app: &mut App, position: Vec3, rotation: Quat) {
    let origin = chassis(app).translation;
    let world = app.world_mut();
    for mut pose in world
        .query_filtered::<&mut Transform, Or<(With<Rover>, With<Wheel>)>>()
        .iter_mut(world)
    {
        pose.translation = position + rotation * (pose.translation - origin);
        pose.rotation = rotation;
    }
}

#[test]
fn partial_commands_produce_distinct_arcs_and_release_cleanly() {
    for (turn, expected) in [(0.25, 8.0..30.), (0.5, 30.0..60.), (1., 65.0..110.)] {
        let mut app = headless_app_with(WorldConfig::forest(12345));
        drive(&mut app, 1., turn, 3 * HZ / 2);
        let (p, heading) = pose(&mut app);
        let data = telemetry(&mut app);
        println!("Dirt, turn {turn}, 1.5 s heading {heading:.1}°, {data:?}");
        assert!(
            expected.contains(&heading),
            "turn {turn}, heading {heading}"
        );
        assert!(p.x > 0.15 && p.y < SPAWN.y - 0.65, "position {p}");
        assert!(data.forward_speed > 1. && data.yaw_rate > 0.);
        assert!(data.loaded_wheels >= 2 && data.water_depth == 0.);

        // Keep the throttle pinned. The rover should straighten on its new heading.
        drive(&mut app, 1., 0., HZ / 2);
        let (_, settled) = pose(&mut app);
        assert!(
            (settled - heading).abs() < 13.,
            "coasted from {heading} to {settled}"
        );
        assert!(telemetry(&mut app).yaw_rate.abs() < 0.1);
    }
}

#[test]
fn pivot_and_reverse_keep_the_same_steering_convention() {
    for side in [-1., 1.] {
        for throttle in [0., -1.] {
            let mut app = headless_app_with(WorldConfig::forest(12345));
            drive(&mut app, throttle, 0.5 * side, HZ);
            let (p, heading) = pose(&mut app);
            assert!(
                side * heading > 12.,
                "throttle {throttle}, heading {heading}"
            );
            if throttle == 0. {
                assert!(p.distance(SPAWN) < 0.1, "pivot drifted to {p}");
            } else {
                assert!(p.y > SPAWN.y + 0.5 && p.x * side < -0.05, "reverse arc {p}");
            }
        }
    }
}

#[test]
fn steer_through_the_shallow_ford_with_the_tires_loaded() {
    let mut app = headless_app_with(WorldConfig::forest(12345));
    drive(&mut app, 1., 0., 10 * HZ + HZ / 2);
    let (start, initial) = pose(&mut app);
    drive(&mut app, 1., 1., HZ);
    let (p, heading) = pose(&mut app);
    let data = telemetry(&mut app);
    println!("Ford, 1 s from {start} to {p}, heading {heading:.1}°, {data:?}");
    assert!(data.water_depth > 0.05 && data.loaded_wheels >= 2);
    assert!(p.y < start.y - 0.75 && heading - initial > 20.);
    assert!(data.forward_speed > 0.15 && data.yaw_rate > 0.);
}

#[test]
fn moving_turn_on_grass_keeps_forward_motion() {
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    let clearance = chassis(&mut app).translation.y - config.sample(SPAWN.x, SPAWN.y).height;
    let grass = config.sample(-5., 6.);
    assert_eq!(grass.material, SurfaceType::Grass);
    place(
        &mut app,
        Vec3::new(-5., grass.height + clearance + 0.06, 6.),
        Quat::IDENTITY,
    );
    drive(&mut app, 0., 0., HZ / 2);
    drive(&mut app, 1., 1., 3 * HZ / 2);
    let (p, heading) = pose(&mut app);
    let data = telemetry(&mut app);
    println!("Grass, full turn, 1.5 s heading {heading:.1}°, {data:?}");
    assert_eq!(config.sample(p.x, p.y).material, SurfaceType::Grass);
    assert!((35.0..110.).contains(&heading) && data.forward_speed > 0.4);
    assert!(p.x > -4.9 && p.y < 5.6, "grass arc {p}");
}

#[test]
fn full_throttle_right_turn_joins_the_east_spur() {
    const TURN_AT_Z: f32 = -8.75;
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    app.insert_resource(DriveInput {
        throttle: 1.,
        turn: 0.,
    });
    // Approach from spawn, then hold right until just short of east.
    // Momentum carries the last few degrees as the steering recentres.
    for _ in 0..6 * HZ {
        app.update();
        if chassis(&mut app).translation.z <= TURN_AT_Z {
            break;
        }
    }
    let entry = chassis(&mut app).translation;
    assert!(
        entry.z <= TURN_AT_Z,
        "failed to reach the junction approach {entry}"
    );
    app.world_mut().resource_mut::<DriveInput>().turn = 1.;
    let turn_ticks = (1..=3 * HZ)
        .find(|_| {
            app.update();
            heading_degrees(chassis(&mut app)) >= 82.
        })
        .expect("failed to turn right within 3 s");
    drive(&mut app, 1., 0., 3 * HZ);
    let pose = chassis(&mut app);
    let end = pose.translation;
    let heading = heading_degrees(pose);
    println!(
        "Turn from {entry:.2} for {turn_ticks} ticks, then 3 s straight to {end:.2}, heading {heading:.2} degrees"
    );
    assert!(end.x > 12. && (end.z + 16.).abs() < 2., "missed spur {end}");
    assert_eq!(config.sample(end.x, end.z).material, SurfaceType::Dirt);
    assert!(
        (80.0..100.0).contains(&heading) && pose.up().y > 0.9,
        "pose {pose:?}"
    );
}

/// Face uphill on the dirt trail just north of the ford. The grade starts at
/// 16% and rises to 20%. Allow 3 cm for the changing slope under the axles.
fn hill_start() -> App {
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    let clearance = chassis(&mut app).translation.y - config.sample(SPAWN.x, SPAWN.y).height;
    let bed = config.sample(0., -52.);
    assert_eq!(bed.material, SurfaceType::Dirt);
    assert!((0.15..0.17).contains(&(bed.normal.z / bed.normal.y)));
    place(
        &mut app,
        Vec3::new(0., bed.height + clearance + 0.03, -52.),
        Quat::from_rotation_arc(Vec3::Y, bed.normal),
    );
    app
}

#[test]
fn idle_braking_limits_rollback_on_the_dirt_climb() {
    let mut app = hill_start();
    let start = chassis(&mut app).translation;
    let mut drift = 0_f32;
    for _ in 0..2 * HZ {
        app.update();
        drift = drift.max(start.xz().distance(chassis(&mut app).translation.xz()));
    }
    println!("Maximum horizontal drift in 2 s on a 16% grade: {drift:.3} m");
    assert!(drift < 0.08, "brakes allowed {drift} m of drift");
    let data = telemetry(&mut app);
    assert!(
        data.loaded_wheels >= 2 && (0.14..0.21).contains(&data.grade),
        "{data:?}"
    );
}

#[test]
fn releasing_throttle_on_the_far_bank_stops_without_rolling_back() {
    let mut app = headless_app_with(WorldConfig::forest(12345));
    drive(&mut app, 1., 0., 15 * HZ);
    let entry = chassis(&mut app).translation;
    let data = telemetry(&mut app);
    assert!(data.forward_speed > 3. && data.grade > 0.15, "{data:?}");
    drive(&mut app, 0., 0., HZ);
    let stopped = chassis(&mut app).translation;
    let distance = entry.xz().distance(stopped.xz());
    assert!(distance < 1.5 && telemetry(&mut app).forward_speed.abs() < 0.05);
    drive(&mut app, 0., 0., 2 * HZ);
    let drift = chassis(&mut app).translation.xz().distance(stopped.xz());
    println!("Far bank braking distance {distance:.2} m, next 2 s drift {drift:.3} m");
    assert!(drift < 0.08, "drift after braking {drift}");
}

#[test]
fn steering_correction_keeps_climbing() {
    let mut app = hill_start();
    let start = chassis(&mut app).translation;
    // A quarter-second right correction while accelerating from rest.
    drive(&mut app, 1., 0., HZ / 2);
    drive(&mut app, 1., 0.5, HZ / 4);
    drive(&mut app, 1., 0., 5 * HZ / 4);
    let pose = chassis(&mut app);
    let travel = pose.translation - start;
    let heading = heading_degrees(pose);
    println!("2 s climb displacement {travel:.3} m, heading {heading:.2} degrees right");
    assert!(
        travel.z < -3. && travel.y > 0.5,
        "insufficient climb {travel}"
    );
    assert!((2.0..35.0).contains(&heading), "heading {heading}");
    assert!(travel.x > 0.1 && pose.up().y > 0.9, "pose {pose:?}");
}

#[test]
fn floating_rover_cannot_steer_or_drive_without_ground_contact() {
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    let bed = config.sample(48., -42.);
    let level = bed.water.unwrap();
    assert!(level - bed.height > 2.);
    let start = Vec3::new(48., level + 0.10, -42.);
    place(&mut app, start, Quat::IDENTITY);
    app.insert_resource(DriveInput {
        throttle: 1.,
        turn: 1.,
    });
    for _ in 0..2 * HZ {
        app.update();
        let pose = chassis(&mut app);
        assert!((pose.translation.y - level).abs() < 0.25);
        assert!(pose.translation.xz().distance(start.xz()) < 0.05);
        assert!(pose.forward().xz().normalize().dot(Vec2::NEG_Y) > 0.999);
        let data = telemetry(&mut app);
        assert!(data.water_depth > 2. && data.loaded_wheels == 0, "{data:?}");
    }
}
