//! R02 — the exported MK1 and the procedural reference share one drive model.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::{RapierContextJoints, RapierRigidBodySet};
use rusty_engine::{
    WorldConfig, headless_app_with, headless_app_with_robot,
    materials::MaterialRegistry,
    plugins::{
        robot::{DriveInput, DriveTelemetry},
        sensors::{ImuReading, LidarScan, RAY_COUNT},
    },
    robotics::{MK1, Robot},
    sim_state::{HZ, SimConfig, SimControl},
    world::{ChunkCoord, ObstacleKind, SPAWN},
};

const SEED: u64 = 12345;

fn imported() -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    assert!(robot.imported());
    assert_eq!((robot.radius, robot.width), (0.32, 0.24));
    headless_app_with_robot(WorldConfig::forest(SEED), materials, robot)
}

fn reset(app: &mut App) {
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    let world = app.world();
    assert_eq!(world.resource::<Robot>().id(), "rover_mk1");
    assert_eq!(world.resource::<SimControl>().tick, 0);
    assert_eq!(world.resource::<LidarScan>().sample_tick, None);
    assert_eq!(world.resource::<ImuReading>().sample_tick, None);
    let input = world.resource::<DriveInput>();
    assert_eq!((input.throttle, input.turn), (0., 0.));
}

/// Read the actual solver bodies and motors, including after episode resets.
fn check_assembly(world: &mut World, target: f32) -> f32 {
    let (bodies, joints) = world
        .query::<(&RapierRigidBodySet, &RapierContextJoints)>()
        .single(world)
        .unwrap();
    assert_eq!(bodies.bodies.len(), 5);
    let total: f32 = bodies.bodies.iter().map(|(_, b)| b.mass()).sum();
    assert!((total - 112.).abs() < 1e-4, "{total} kg");
    assert_eq!(joints.impulse_joints.len(), 4);
    let mut anchors = Robot::default().anchors.to_vec();
    let mut wheels = std::collections::HashSet::new();
    for (_, joint) in joints.impulse_joints.iter() {
        assert!(wheels.insert(joint.body2()), "duplicate wheel motor");
        assert!((bodies.bodies[joint.body1()].mass() - 88.).abs() < 1e-4);
        assert!((bodies.bodies[joint.body2()].mass() - 6.).abs() < 1e-4);
        // Rapier 0.36's local_axis1() transforms the X point including
        // translation. Only the rotated direction describes the joint axis.
        for frame in [joint.data.local_frame1, joint.data.local_frame2] {
            assert!((frame.rotation * Vec3::X).abs_diff_eq(Vec3::X, 1e-6));
        }
        assert_eq!(joint.data.local_anchor2(), Vec3::ZERO);
        let index = anchors
            .iter()
            .position(|a| a.abs_diff_eq(joint.data.local_anchor1(), 1e-6))
            .expect("one hinge per reference wheel centre");
        anchors.swap_remove(index);
        let motor = joint.data.as_revolute().unwrap().motor().unwrap();
        assert_eq!((motor.max_force, motor.target_vel), (95., target));
    }
    total
}

#[test]
fn imported_assembly_preserves_loads_lidar_and_steering_direction() {
    let mut app = imported();
    app.world_mut().resource_mut::<SimConfig>().lidar_noise = 0.;
    let owner = ChunkCoord { x: 0, z: -1 };
    let tile = app.world().resource::<WorldConfig>().chunk(owner).unwrap();
    let fir = tile
        .obstacles
        .iter()
        .find(|o| o.kind == ObstacleKind::Fir && o.height == 13.)
        .unwrap();
    let expected = SPAWN.distance(owner.origin() + fir.base.xz()) - fir.radius;
    app.update();
    let range = app.world().resource::<LidarScan>().distances[12].unwrap();
    assert!((range - expected).abs() < 0.01);
    for _ in 1..HZ / 2 {
        app.update();
    }
    let world = app.world_mut();
    let mass = check_assembly(world, 0.);
    let rest = world.query::<&DriveTelemetry>().single(world).unwrap();
    assert_eq!(rest.loaded_wheels, 4);
    assert!(rest.forward_speed.abs() < 0.01);
    println!(
        "R02 {mass:.3} kg, 4 loaded tires, 4 +X hinges, ray 12 fir {range:.4} m (expected {expected:.4} m)"
    );

    for throttle in [0., -1.] {
        reset(&mut app);
        app.insert_resource(DriveInput {
            throttle,
            turn: 0.5,
        });
        for _ in 0..HZ {
            app.update();
        }
        let world = app.world_mut();
        let (pose, drive) = world
            .query::<(&Transform, &DriveTelemetry)>()
            .single(world)
            .unwrap();
        let delta = pose.translation.xz() - SPAWN;
        let heading = pose.forward().x.atan2(-pose.forward().z).to_degrees();
        assert!(heading > 12.);
        if throttle == 0. {
            assert!(delta.length() < 0.1);
        } else {
            assert!(drive.forward_speed < 0. && delta.y > 0.5 && delta.x < -0.05);
        }
        println!(
            "R02 1 s throttle {throttle}, turn +0.5, right heading {heading:.2}°, delta XZ {delta:.3} m"
        );
    }
}

#[derive(PartialEq)]
struct Sample {
    pose: Transform,
    ranges: [Option<f32>; RAY_COUNT],
    acceleration: Vec3,
    gyro: Vec3,
}

/// Drive through the ford, then brake for one second on the far bank.
fn route(app: &mut App, batch: u32) -> Vec<Sample> {
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(batch));
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    let mut samples = Vec::new();
    let mut chassis = app.world_mut().query::<(&Transform, &DriveTelemetry)>();
    let mut brake = Vec2::ZERO;
    for tick in (12..=16 * HZ).step_by(12) {
        for _ in 0..12 / batch {
            app.update();
        }
        let world = app.world_mut();
        if tick == 12 {
            check_assembly(world, -15.);
        }
        let (pose, drive) = chassis.single(world).unwrap();
        let lidar = world.resource::<LidarScan>();
        let imu = world.resource::<ImuReading>();
        assert_eq!(world.resource::<SimControl>().tick, u64::from(tick));
        assert_eq!(lidar.sample_tick, Some(u64::from(tick - 11)));
        assert_eq!(imu.sample_tick, Some(u64::from(tick)));
        samples.push(Sample {
            pose: *pose,
            ranges: lidar.distances,
            acceleration: imu.acceleration,
            gyro: imu.angular_velocity,
        });
        if tick == 1308 {
            assert!(drive.water_depth > 0.1 && drive.loaded_wheels == 4);
        }
        if tick == 15 * HZ {
            brake = pose.translation.xz();
            assert!(brake.x.abs() < 0.5 && brake.y < -50. && drive.forward_speed > 3.);
            world.resource_mut::<DriveInput>().throttle = 0.;
        } else if tick == 16 * HZ {
            let stop = pose.translation.xz().distance(brake);
            assert!(stop < 1.5 && drive.forward_speed.abs() < 0.05);
            println!(
                "R02 {} batch {batch}, brake XZ {brake:.4} m, stopped in {stop:.3} m, LiDAR/IMU ticks {}/{}",
                world.resource::<Robot>().id(),
                lidar.sample_tick.unwrap(),
                imu.sample_tick.unwrap()
            );
        }
    }
    samples
}

#[test]
fn imported_ford_drive_and_batched_replay_match_the_procedural_rover() {
    let reference = route(&mut headless_app_with(WorldConfig::forest(SEED)), 1);
    let mut app = imported();
    let first = route(&mut app, 1);
    reset(&mut app);
    let replay = route(&mut app, 12);
    for (phase, run) in [("import", first), ("replay", replay)] {
        assert_eq!(run.len(), reference.len());
        let exact = reference.iter().zip(&run).filter(|(a, b)| a == b).count();
        println!(
            "R02 {phase}, {exact}/{} identical pose and sensor samples",
            run.len()
        );
        for (a, b) in reference.iter().zip(run) {
            assert!(a.pose.translation.distance(b.pose.translation) < 0.001);
            assert!(a.pose.rotation.angle_between(b.pose.rotation) < 0.002);
            assert!(a.acceleration.distance(b.acceleration) < 0.01);
            assert!(a.gyro.distance(b.gyro) < 0.005);
            for (a, b) in a.ranges.into_iter().zip(b.ranges) {
                assert!((a.unwrap() - b.unwrap()).abs() < 0.005);
            }
        }
    }
}

#[test]
fn reports_require_explicit_replacement_and_diagnostics_record_inputs() {
    use std::{fs, process::Command};

    let dir = std::env::temp_dir().join(format!("rusty-logs-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let path = dir.join("result.json");
    let run = |replace| {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_rusty-engine"));
        cmd.args([
            "--headless",
            "--robot",
            "rover_mk1",
            "--world",
            "forest",
            "--damage",
            "tests/fixtures/d03_tick3.json",
            "--steps",
            "4",
            "--diagnostics",
            "--damage-log",
        ])
        .arg(&path);
        if replace {
            cmd.arg("--overwrite-damage-log");
        }
        cmd.output().unwrap()
    };
    let first = run(false);
    assert!(
        first.status.success(),
        "{}",
        String::from_utf8_lossy(&first.stderr)
    );
    let diagnostics = String::from_utf8(first.stdout).unwrap();
    for key in [
        "definition_sha256=",
        "model_sha256=",
        "materials_sha256=",
        "rig_sha256=",
    ] {
        assert!(diagnostics.contains(key));
    }
    fs::write(&path, "preserve").unwrap();
    let refused = run(false);
    assert!(!refused.status.success());
    let error = String::from_utf8(refused.stderr).unwrap();
    assert!(error.contains("--overwrite-damage-log"));
    assert!(!error.contains(dir.to_str().unwrap()));
    assert_eq!(fs::read(&path).unwrap(), b"preserve");
    assert!(run(true).status.success());
    let report: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    assert_eq!(report["tick"], 4);
    assert_eq!(fs::read_dir(&dir).unwrap().count(), 1);
    fs::File::create(&path)
        .unwrap()
        .set_len(256 * 1024 + 1)
        .unwrap();
    for flag in ["--damage", "--materials"] {
        let rejected = Command::new(env!("CARGO_BIN_EXE_rusty-engine"))
            .args(["--headless", flag])
            .arg(&path)
            .output()
            .unwrap();
        assert!(!rejected.status.success());
        assert!(String::from_utf8_lossy(&rejected.stderr).contains("byte limit"));
    }
    fs::remove_dir_all(dir).unwrap();
}
