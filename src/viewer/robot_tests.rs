//! CPU viewer integration including real imported meshes, transform propagation,
//! the mounted camera and simulated late availability of renderer resources.
use super::*;
use bevy_rapier3d::prelude::{ImpulseJoint, RigidBody};
use rusty_engine::{
    damage::{DamageConfig, DamageState, Detached},
    plugins::{robot::Wheel, sensors::ImuReading},
    robotics::view::{ModelVisual, RobotMeshes},
};
use std::collections::HashSet;

fn check_visuals(world: &mut World) -> HashSet<AssetId<Mesh>> {
    assert_eq!(
        world
            .query_filtered::<Entity, With<Wheel>>()
            .iter(world)
            .count(),
        4
    );
    assert_eq!(
        world.query::<&ImpulseJoint>().iter(world).count(),
        4 - world.resource::<DamageState>().detached_count()
    );
    assert_eq!(
        world
            .query::<&RigidBody>()
            .iter(world)
            .filter(|b| **b == RigidBody::Dynamic)
            .count(),
        5
    );
    let mut visuals = world.query::<(&ModelVisual, &Transform, &Children)>();
    let mut owners = HashSet::new();
    let mut meshes = HashSet::new();
    let mut count = 0;
    for (proxy, pose, children) in visuals.iter(world) {
        assert!(owners.insert(proxy.0));
        assert_eq!(Some(pose), world.get::<Transform>(proxy.0));
        assert!(world.get::<Children>(proxy.0).is_none());
        for child in children.iter() {
            let mesh = world.get::<Mesh3d>(child).unwrap();
            assert!(world.resource::<Assets<Mesh>>().get(mesh.id()).is_some());
            meshes.insert(mesh.id());
            count += 1;
        }
    }
    assert_eq!((owners.len(), meshes.len(), count), (5, 36, 49));
    meshes
}

#[test]
fn mk1_delayed_visuals_and_resets_preserve_the_forest_drive() {
    let config = WorldConfig::forest(12345);
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let mut viewer = test_viewer_with_robot(config, robot);
    let initial = check_visuals(viewer.world_mut());
    let mut visuals = viewer.world_mut().remove_resource::<RobotMeshes>();
    viewer
        .world_mut()
        .resource_mut::<SimControl>()
        .reset_requested = true;
    viewer.update();
    let mut reference = headless_app_with(config);
    viewer
        .world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::KeyW);
    reference.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    let pose = |w: &mut World| {
        *w.query_filtered::<&Transform, With<Rover>>()
            .single(w)
            .unwrap()
    };
    let mut samples = 0;
    for tick in (4..=1920).step_by(4) {
        if tick == 1804 {
            viewer
                .world_mut()
                .resource_mut::<ButtonInput<KeyCode>>()
                .release(KeyCode::KeyW);
            reference.world_mut().resource_mut::<DriveInput>().throttle = 0.;
        }
        viewer.update();
        for _ in 0..4 {
            reference.update();
        }
        let world = viewer.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, tick);
        if tick % 12 == 0 {
            let a = pose(world);
            let b = pose(reference.world_mut());
            assert!(
                a.translation.distance(b.translation) < 0.001,
                "{tick}: {a:?}, {b:?}"
            );
            assert!(a.rotation.angle_between(b.rotation) < 0.002);
            let (a, b) = (
                world.resource::<LidarScan>(),
                reference.world().resource::<LidarScan>(),
            );
            assert_eq!(a.sample_tick, b.sample_tick);
            for (a, b) in a.distances.into_iter().zip(b.distances) {
                assert!((a.unwrap() - b.unwrap()).abs() < 0.005);
            }
            let (a, b) = (
                world.resource::<ImuReading>(),
                reference.world().resource::<ImuReading>(),
            );
            assert_eq!(a.sample_tick, b.sample_tick);
            assert!(a.angular_velocity.distance(b.angular_velocity) < 0.005);
            assert!(a.acceleration.distance(b.acceleration) < 0.01);
            samples += 1;
        }
        if tick == 120 {
            assert_eq!(world.query::<&ModelVisual>().iter(world).count(), 0);
            world.insert_resource(visuals.take().unwrap());
        }
        if matches!(tick, 124 | 1308 | 1920) {
            assert_eq!(check_visuals(world), initial);
        }
    }
    assert_eq!(samples, 160);
    for _ in 0..4 {
        viewer
            .world_mut()
            .resource_mut::<SimControl>()
            .reset_requested = true;
        viewer.update();
        let world = viewer.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, 0);
        assert!(world.resource::<LidarScan>().sample_tick.is_none());
        assert!(world.resource::<ImuReading>().sample_tick.is_none());
        assert_eq!(check_visuals(world), initial);
    }
}

#[test]
fn mk1_onboard_camera_looks_forward_and_down_in_the_chassis_frame() {
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let mut app = test_viewer_with_robot(WorldConfig::forest(12345), robot);
    app.world_mut().resource_mut::<ViewSettings>().first_person = true;
    app.world_mut().resource_mut::<SimControl>().debug = true;
    app.world_mut()
        .resource_mut::<bevy_rapier3d::prelude::DebugRenderContext>()
        .enabled = true;
    app.update();
    let w = app.world_mut();
    let body = *w
        .query_filtered::<&Transform, With<Rover>>()
        .single(w)
        .unwrap();
    let camera = w
        .query_filtered::<&Transform, With<Orbit>>()
        .single(w)
        .unwrap();
    assert!(
        camera
            .translation
            .abs_diff_eq(body.transform_point(Vec3::new(0., 0.44, -0.65)), 1e-5)
    );
    let forward = body.rotation.inverse() * *camera.forward();
    let pitch = 9_f32.to_radians();
    assert!(forward.abs_diff_eq(Vec3::new(0., -pitch.sin(), -pitch.cos()), 1e-5));
}

#[test]
fn mk1_impact_rotates_sensor_meshes_scan_and_camera_on_the_effective_tick() {
    use bevy_rapier3d::prelude::Collider;
    use rusty_engine::sim_state::SimConfig;

    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let mut app = test_viewer_with_robot(WorldConfig::forest(12345), robot.clone());
    let world = app.world_mut();
    let fixture = r#"{
        "version": 1,
        "drop": {"height_m": 0.05, "pitch_deg": -12, "roll_deg": 14, "velocity_mps": [0,-2.5,0]},
        "bracket": {"limit_ns": 1, "lidar_yaw_deg": 24, "camera_yaw_deg": -13}
    }"#;
    world.insert_resource(DamageConfig::from_json(fixture).unwrap());
    world.resource_mut::<SimControl>().paused = true;
    world.resource_mut::<SimControl>().reset_requested = true;
    world.resource_mut::<ViewSettings>().first_person = true;
    world.resource_mut::<SimConfig>().lidar_noise = 0.;
    world.resource_mut::<SimConfig>().lidar_period = 3;
    app.update();

    let world = app.world_mut();
    let yaw = |degrees: f32| Quat::from_rotation_y(-degrees.to_radians());
    let scanner = *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap()
        * robot.lidar;
    // A 15 cm radius sphere initially lies on beam 10 (+30°) two metres
    // from the LiDAR. After a +24° yaw only beam 8 (+6°) can hit it.
    let target = scanner.transform_point(yaw(30.) * Vec3::NEG_Z * 2.);
    world.spawn((Transform::from_translation(target), Collider::ball(0.15)));

    for tick in 1..=4 {
        app.world_mut().resource_mut::<SimControl>().step_requested = true;
        app.update();
        let world = app.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, tick);
        let changed = tick == 4;
        let state = world.resource::<DamageState>();
        assert_eq!(state.transitions().len(), usize::from(tick >= 3));
        assert_eq!(state.pending_count(), usize::from(tick == 3));
        let scan = world.resource::<LidarScan>();
        assert_eq!(scan.sample_tick, Some(if changed { 4 } else { 1 }));
        let (hit, clear) = if changed { (8, 10) } else { (10, 8) };
        assert!((scan.distances[hit].unwrap() - 1.85).abs() < 0.1);
        assert!(scan.distances[clear].unwrap() > 2.2);

        let (scanner, camera) = if changed { (24., -13.) } else { (0., 0.) };
        check_heads(world, scanner, camera);
    }
}

/// Check every rendered primitive in both heads after hierarchy propagation,
/// including the camera's baked downward pitch.
fn check_heads(world: &mut World, scanner_yaw: f32, camera_yaw: f32) {
    let hull = *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap();
    let camera = *world
        .query_filtered::<&Transform, With<Orbit>>()
        .single(world)
        .unwrap();
    let robot = world.resource::<Robot>();
    let mut optics = robot.camera;
    optics.rotation = Quat::from_rotation_y(-camera_yaw.to_radians()) * optics.rotation;
    let mut scanner = robot.lidar;
    scanner.rotation = Quat::from_rotation_y(-scanner_yaw.to_radians()) * scanner.rotation;
    assert_eq!(camera, hull * optics);
    for (mount, count) in [(scanner, 6), (optics, 5)] {
        let expected = hull * mount;
        let mut seen = 0;
        for (local, global) in world
            .query_filtered::<(&Transform, &GlobalTransform), With<Mesh3d>>()
            .iter(world)
        {
            if local.translation.abs_diff_eq(mount.translation, 1e-5) {
                assert!(global.translation().abs_diff_eq(expected.translation, 1e-5));
                assert!(global.forward().abs_diff_eq(*expected.forward(), 1e-5));
                seen += 1;
            }
        }
        assert_eq!(seen, count);
    }
}

fn mk1_corner_drop() -> App {
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let mut app = test_viewer_with_robot(WorldConfig::forest(12345), robot);
    let world = app.world_mut();
    let preset = include_str!("../../assets/damage/d03-corner.json");
    world.insert_resource(DamageConfig::from_json(preset).unwrap());
    world.resource_mut::<SimControl>().reset_requested = true;
    world.resource_mut::<ViewSettings>().first_person = true;
    world.resource_mut::<ViewSettings>().distance = 58.;
    app.update();
    app
}

#[test]
fn mk1_loose_wheel_keeps_its_mesh_and_reset_restores_the_assembly() {
    let mut app = mk1_corner_drop();
    let initial = check_visuals(app.world_mut());
    for _ in 0..45 {
        app.update();
    }
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::KeyW);
    for _ in 0..27 {
        app.update();
    }
    let world = app.world_mut();
    assert_eq!(world.resource::<SimControl>().tick, 288);
    let (loose, wheel, pose) = world
        .query_filtered::<(Entity, &Wheel, &Transform), With<Detached>>()
        .single(world)
        .unwrap();
    let wheel_center = pose.translation;
    assert_eq!(wheel.slot(), 0);
    assert!(world.get::<ImpulseJoint>(loose).is_none());
    let hull = world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap();
    let anchor = hull.transform_point(world.resource::<Robot>().anchors[0]);
    assert!(wheel_center.distance(anchor) > 0.5);
    let (_, tire) = world
        .query::<(&ModelVisual, &Children)>()
        .iter(world)
        .find(|(model, _)| model.0 == loose)
        .unwrap();
    assert_eq!(tire.len(), 6);
    for child in tire.iter() {
        let mesh = world.get::<GlobalTransform>(child).unwrap();
        assert!(mesh.translation().abs_diff_eq(wheel_center, 1e-5));
    }
    assert_eq!(check_visuals(world), initial);
    check_heads(world, 12., 12.);
    world.resource_mut::<SimControl>().reset_requested = true;
    app.update();
    let world = app.world_mut();
    assert_eq!(world.resource::<SimControl>().tick, 0);
    assert!(world.get_entity(loose).is_err());
    assert_eq!(world.resource::<DamageState>().detached_count(), 0);
    assert_eq!(check_visuals(world), initial);
    check_heads(world, 0., 0.);
}

#[test]
fn stationary_mk1_resets_reuse_static_meshes_but_reseed_rebuilds_tiles() {
    use rusty_engine::plugins::forest_view::{UPLOAD_BUDGET, VisualChunks};
    let mut app = mk1_corner_drop();
    app.world_mut().resource_mut::<SimControl>().paused = true;
    // Select the spawn LOD from a cold pose before measuring.
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    for _ in 0..80 {
        app.update();
        if app.world().resource::<VisualChunks>().settled() {
            break;
        }
    }
    let assets = |world: &mut World| {
        world
            .query::<(&Mesh3d, &MeshMaterial3d<StandardMaterial>)>()
            .iter(world)
            .map(|(mesh, paint)| (mesh.0.id(), paint.0.id()))
            .collect::<HashSet<_>>()
    };
    let original = assets(app.world_mut());
    let tiles = app.world().resource::<VisualChunks>();
    assert!(tiles.settled());
    println!(
        "stationary forest: {} tiles, {} meshes",
        tiles.levels.iter().sum::<usize>(),
        tiles.mesh_count()
    );
    for _ in 0..16 {
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        let world = app.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, 0);
        let tiles = world.resource::<VisualChunks>();
        assert_eq!((tiles.uploaded, tiles.pending), (0, 0));
        assert!(tiles.settled());
        assert_eq!(assets(world), original);
    }
    app.world_mut().resource_mut::<WorldConfig>().seed += 1;
    app.update();
    let world = app.world_mut();
    let tiles = world.resource::<VisualChunks>();
    assert_eq!(tiles.uploaded, UPLOAD_BUDGET);
    assert!(tiles.pending > 0);
    let replaced = tiles.mesh_count();
    assert_eq!(assets(world).difference(&original).count(), replaced);
}
