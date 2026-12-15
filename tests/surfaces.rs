//! Same rover and motor command on three forest surfaces. Run with
//! `cargo test --locked --no-default-features --test surfaces -- --nocapture`.
use bevy::prelude::*;
use bevy_rapier3d::prelude::{Friction, Velocity};
use rusty_engine::{
    headless_app_with,
    plugins::robot::{DriveInput, Rover, Wheel},
    sim_state::{HZ, SimConfig, SurfaceType},
    world::{SPAWN, WorldConfig},
};

/// Let the rover settle for half a second, then measure forward travel and
/// final speed after one second of full throttle. The dry runs follow the
/// trail and grassy shoulder. In the ford, drive along the channel to keep
/// depth steady and avoid the ramp. Disabling drag leaves mud grip, soil
/// damping, rolling resistance and buoyancy unchanged for the control run.
fn launch(material: SurfaceType, drag: bool) -> (f32, f32) {
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    let world = app.world_mut();
    let (start, rotation) = match material {
        SurfaceType::Dirt => (SPAWN, Quat::IDENTITY),
        SurfaceType::Grass => (Vec2::new(-5., 6.), Quat::IDENTITY),
        SurfaceType::Mud => (
            Vec2::new(-2., -42.),
            Quat::from_rotation_y(-std::f32::consts::FRAC_PI_2),
        ),
        _ => unreachable!(),
    };
    if !drag {
        world.resource_mut::<SimConfig>().water_drag = 0.;
    }
    let forward = rotation * Vec3::NEG_Z;
    let mut chassis = world.query_filtered::<(&Transform, &Velocity), With<Rover>>();
    let origin = chassis.single(world).unwrap().0.translation;
    let clearance = origin.y - config.sample(SPAWN.x, SPAWN.y).height;
    // Start at the highest tire patch. The center of the ford is a little
    // lower than either wheel track.
    let mut wheels = world.query_filtered::<(&Transform, &Friction), With<Wheel>>();
    assert_eq!(wheels.iter(world).count(), 4);
    let height = wheels
        .iter(world)
        .map(|(pose, _)| {
            let p = start + (rotation * (pose.translation - origin)).xz();
            config.sample(p.x, p.y).height
        })
        .reduce(f32::max)
        .unwrap();
    let target = Vec3::new(start.x, height + clearance, start.y);
    for mut pose in world
        .query_filtered::<&mut Transform, Or<(With<Rover>, With<Wheel>)>>()
        .iter_mut(world)
    {
        pose.translation = target + rotation * (pose.translation - origin);
        pose.rotation = rotation;
    }
    for _ in 0..HZ / 2 {
        app.update();
    }
    let (pose, velocity) = chassis.single(app.world()).unwrap();
    assert!(velocity.linear.length() < 0.01);
    let launch_point = pose.translation;
    let mut lowest = f32::INFINITY;
    let mut highest = 0.0_f32;
    let mut depth_sum = 0.;
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..HZ {
        app.update();
        for (pose, grip) in wheels.iter(app.world()) {
            let p = pose.translation;
            let patch = config.sample(p.x, p.z);
            assert_eq!(patch.material, material);
            assert_eq!(patch.water.is_some(), material == SurfaceType::Mud);
            assert!(patch.normal.dot(forward).abs() < 1e-5);
            lowest = lowest.min(grip.coefficient);
            highest = highest.max(grip.coefficient);
            depth_sum += patch.water.unwrap_or(patch.height) - patch.height;
        }
    }
    let (pose, velocity) = chassis.single(app.world()).unwrap();
    let distance = (pose.translation - launch_point).dot(forward);
    let speed = velocity.linear.dot(forward);
    let depth = depth_sum / (4 * HZ) as f32;
    if material == SurfaceType::Mud {
        assert!((0.11..0.12).contains(&depth));
    }
    println!(
        "{material:?}, drag enabled={drag}, mean depth {depth:.3} m, mu {lowest:.3}..{highest:.3}, 1 s distance {distance:.3} m, speed {speed:.3} m/s"
    );
    let surface = app.world().resource::<SimConfig>().surface(material);
    assert!((highest - surface.static_friction).abs() < 0.01);
    assert!((lowest - surface.kinetic_friction).abs() < 0.01);
    (distance, speed)
}

#[test]
fn forest_launch_and_water_drag() {
    let dirt = launch(SurfaceType::Dirt, true);
    let grass = launch(SurfaceType::Grass, true);
    let ford = launch(SurfaceType::Mud, true);
    let no_drag = launch(SurfaceType::Mud, false);
    for (faster, slower) in [(dirt, grass), (grass, ford), (no_drag, ford)] {
        assert!(
            faster.0 > slower.0 && faster.1 > slower.1,
            "{faster:?} vs {slower:?}"
        );
    }
}
