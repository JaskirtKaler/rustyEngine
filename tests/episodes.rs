//! End-to-end tests exercise the real Rapier schedule without windowing.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    headless_app,
    plugins::{
        robot::{DriveInput, Rover, Wheel},
        sensors::{ImuReading, LidarScan},
    },
    sim_state::{HZ, SimConfig, SimControl},
};

fn state(app: &mut App) -> (Transform, Velocity) {
    let world = app.world_mut();
    let (pose, velocity) = world
        .query_filtered::<(&Transform, &Velocity), With<Rover>>()
        .single(world)
        .unwrap();
    (*pose, *velocity)
}

fn ticks(app: &App) -> u64 {
    app.world().resource::<SimControl>().tick
}

fn advance(app: &mut App, frames: u32) {
    for _ in 0..frames {
        app.update();
    }
}

#[test]
fn pause_and_step_move_exactly_one_tick_even_at_top_speed() {
    let mut app = headless_app();
    assert_eq!(ticks(&app), 0);
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(4));
    app.world_mut().resource_mut::<SimControl>().time_scale = 10.0;
    app.update();
    assert_eq!(ticks(&app), 40);
    app.world_mut().resource_mut::<SimControl>().paused = true;
    let (pose, _) = state(&mut app);
    advance(&mut app, 3);
    assert_eq!(state(&mut app).0, pose);
    assert_eq!(ticks(&app), 40);
    app.world_mut().resource_mut::<SimControl>().step_requested = true;
    advance(&mut app, 2);
    assert_eq!(ticks(&app), 41);
    assert!(app.world().resource::<SimControl>().paused);
}

#[test]
fn reset_rebuilds_the_assembly_and_clears_episode_state() {
    let mut app = headless_app();
    let start = state(&mut app).0;
    app.world_mut().resource_mut::<SimConfig>().gravity = 8.0;
    for _ in 0..3 {
        app.world_mut().resource_mut::<DriveInput>().throttle = 1.0;
        advance(&mut app, 80);
        assert!(state(&mut app).0.translation.z < start.translation.z - 0.5);
        assert!(app.world().resource::<LidarScan>().min_max().is_some());
        let mut control = app.world_mut().resource_mut::<SimControl>();
        control.paused = true;
        control.reset_requested = true;
        app.update();
        assert_eq!(ticks(&app), 0);
        let (pose, velocity) = state(&mut app);
        assert_eq!(pose, start);
        assert_eq!(velocity.linear, Vec3::ZERO);
        let world = app.world_mut();
        assert_eq!(world.resource::<DriveInput>().throttle, 0.0);
        assert_eq!(world.resource::<LidarScan>().min_max(), None);
        assert_eq!(world.resource::<ImuReading>().acceleration, Vec3::ZERO);
        assert_eq!(world.resource::<SimConfig>().gravity, 8.0);
        assert_eq!(
            world
                .query_filtered::<&ImpulseJoint, With<Wheel>>()
                .iter(world)
                .count(),
            4
        );
        world.resource_mut::<SimControl>().paused = false;
    }
}

#[test]
fn same_actions_at_different_frame_rates_give_matching_motion_and_ranges() {
    // Group four 120 Hz fixed ticks into each 30 Hz display frame.
    let rollout = |batch| {
        let mut app = headless_app();
        app.insert_resource(TimeUpdateStrategy::FixedTimesteps(batch));
        app.insert_resource(DriveInput {
            throttle: 1.0,
            turn: 0.75,
        });
        advance(&mut app, HZ / batch);
        assert_eq!(ticks(&app), HZ as u64);
        let pose = state(&mut app).0;
        let ranges = app.world().resource::<LidarScan>().distances;
        assert!(pose.translation.x > 0.05 && pose.translation.z < 5.5);
        assert!((pose.rotation * Vec3::NEG_Z).x > 0.05);
        (pose, ranges)
    };
    let (a, scan_a) = rollout(1);
    let (b, scan_b) = rollout(4);
    assert!(a.translation.distance(b.translation) < 0.001);
    assert!(a.rotation.angle_between(b.rotation) < 0.002);
    for (a, b) in scan_a.into_iter().zip(scan_b) {
        assert!((a.unwrap() - b.unwrap()).abs() < 0.005);
    }
}

#[test]
fn rover_enters_basin_and_floats_above_bed() {
    let mut app = headless_app();
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.0;
    advance(&mut app, HZ * 6);
    let (pose, velocity) = state(&mut app);
    assert!(pose.translation.z < -7.0);
    assert!((-0.05..0.23).contains(&pose.translation.y));
    assert!(velocity.linear.is_finite());
}
