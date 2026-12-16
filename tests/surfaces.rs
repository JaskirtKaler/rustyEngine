//! Same rover and motor command on three forest surfaces. Run with
//! `cargo test --locked --no-default-features --test surfaces -- --nocapture`.
use bevy::prelude::*;
use bevy_rapier3d::prelude::{ActiveHooks, Collider, Friction, ImpulseJoint, RigidBody, Velocity};
use rusty_engine::{
    headless_app_with,
    materials::{Condition, MaterialId, MaterialRegistry},
    plugins::{
        contacts::{ColliderMaterial, TireContacts},
        robot::{DriveInput, Rover, Wheel},
    },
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
    let mut wheels = world.query_filtered::<(&Transform, &Friction, &TireContacts), With<Wheel>>();
    assert_eq!(wheels.iter(world).count(), 4);
    let height = wheels
        .iter(world)
        .map(|(pose, ..)| {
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
    let condition = if material == SurfaceType::Mud {
        Condition::Wet
    } else {
        Condition::Dry
    };
    // Independent rounded measurements at 0048bd5, including the drag-off control.
    let (depth_m, mu_min, mu_max, distance_m, speed_mps) = match (material, drag) {
        (SurfaceType::Dirt, true) => (0., 0.63, 0.80, 2.298, 3.861),
        (SurfaceType::Grass, true) => (0., 0.45, 0.65, 2.073, 3.570),
        (SurfaceType::Mud, true) => (0.115, 0.30, 0.50, 0.820, 1.347),
        (SurfaceType::Mud, false) => (0.115, 0.30, 0.50, 0.912, 1.631),
        _ => unreachable!(),
    };
    let mut solver_min = f32::INFINITY;
    let mut solver_max = f32::NEG_INFINITY;
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..HZ {
        app.update();
        for (pose, grip, contacts) in wheels.iter(app.world()) {
            let p = pose.translation;
            let patch = config.sample(p.x, p.z);
            assert_eq!(patch.material, material);
            assert_eq!(patch.bed, MaterialId::bed(material));
            assert_eq!(
                patch.fluid.map(|layer| layer.material),
                (material == SurfaceType::Mud).then_some(MaterialId::Freshwater)
            );
            assert!(patch.normal.dot(forward).abs() < 1e-5);
            for contact in &contacts.pairs {
                assert!(contact.terrain);
                assert_eq!((contact.solid, contact.condition), (patch.bed, condition));
                // Rapier can recycle a manifold briefly. Check the solved
                // coefficient independently of the current requested grip.
                assert!((mu_min - 1e-6..=mu_max + 1e-6).contains(&contact.grip));
                solver_min = solver_min.min(contact.grip);
                solver_max = solver_max.max(contact.grip);
            }
            lowest = lowest.min(grip.coefficient);
            highest = highest.max(grip.coefficient);
            depth_sum += patch.fluid_depth();
        }
    }
    let (pose, velocity) = chassis.single(app.world()).unwrap();
    let distance = (pose.translation - launch_point).dot(forward);
    let speed = velocity.linear.dot(forward);
    let depth = depth_sum / (4 * HZ) as f32;
    println!(
        "M01 {material:?}, drag enabled={drag}, mean depth {depth:.6} m, mu {lowest:.6}..{highest:.6}, solver {solver_min:.6}..{solver_max:.6}, 1 s distance {distance:.6} m, speed {speed:.6} m/s"
    );
    assert!((depth - depth_m).abs() < 0.001);
    assert!((lowest - mu_min).abs() < 0.001);
    assert!((highest - mu_max).abs() < 0.001);
    assert!((distance - distance_m).abs() < 0.001);
    assert!((speed - speed_mps).abs() < 0.005);
    assert!((solver_min - mu_min).abs() < 0.001);
    assert!((solver_max - mu_max).abs() < 0.001);
    let surface = app.world().resource::<MaterialRegistry>().tire(
        MaterialId::bed(material),
        condition,
        app.world().resource::<SimConfig>(),
    );
    assert!((highest - surface.static_friction).abs() < 0.01);
    assert!((lowest - surface.kinetic_friction).abs() < 0.01);
    (distance, speed)
}

#[test]
fn track_basin_keeps_its_own_bed_under_freshwater() {
    let track = WorldConfig::default();
    let basin = track.sample(0., -10.);
    assert_eq!(basin.bed, MaterialId::BasinBed);
    let water = basin.fluid.unwrap();
    assert_eq!(water.material, MaterialId::Freshwater);
    assert_eq!(water.level - basin.height, 0.70);
    assert!(track.sample(0., -5.).fluid.is_none());

    // Grip changes on mud must leave the original submerged track bed intact.
    let config = SimConfig {
        mud_grip: 0.5,
        ..default()
    };
    let materials = MaterialRegistry::reference();
    let bed = materials.tire(basin.bed, Condition::Wet, &config);
    assert_eq!((bed.static_friction, bed.kinetic_friction), (0.55, 0.35));
    assert_eq!((bed.rolling_resistance, bed.viscosity), (0.025, 0.0));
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

/// A free reference wheel straddles two level test pads in the forest ford.
/// Reverse collider and subshape enumeration with the physical arrangement left unchanged.
fn split_tread(reverse: bool, speed: f32) -> Vec<(MaterialId, f32)> {
    let config = WorldConfig::forest(12345);
    let mut app = headless_app_with(config);
    let world = app.world_mut();
    let (id, pose) = world
        .query_filtered::<(Entity, &Transform), With<Wheel>>()
        .iter(world)
        .next()
        .unwrap();
    let radius = pose.translation.y - config.sample(SPAWN.x, SPAWN.y).height;
    let pad_top = Vec3::new(-2., -0.03, -42.);
    world.entity_mut(id).remove::<ImpulseJoint>().insert((
        Transform::from_translation(pad_top + Vec3::Y * radius),
        Velocity::linear(Vec3::Z * speed),
    ));

    // Keep the terrain and obstacle in separate colliders, as on a streamed
    // tile. The distant fir catches a lookup that always picks subshape zero.
    let pad = Collider::cuboid(0.05, 0.02, 0.5);
    let mut shapes = vec![
        (
            Vec3::new(1., 0., 0.),
            Quat::IDENTITY,
            Collider::cylinder(0.5, 0.1),
        ),
        (Vec3::ZERO, Quat::IDENTITY, pad.clone()),
    ];
    let mut ids = [MaterialId::Fir, MaterialId::Granite];
    if reverse {
        ids.reverse();
        shapes.reverse();
    }
    let mut halves = [
        (-0.1, pad, ColliderMaterial::Terrain),
        (
            0.1,
            Collider::compound(shapes),
            ColliderMaterial::Compound(Box::new(ids)),
        ),
    ];
    if reverse {
        halves.reverse();
    }
    for (offset, shape, material) in halves {
        world.spawn((
            RigidBody::Fixed,
            Transform::from_translation(pad_top + Vec3::new(offset, -0.02, 0.)),
            shape,
            material,
            ActiveHooks::MODIFY_SOLVER_CONTACTS,
            // A second combination would visibly scale down either grip.
            Friction::new(0.2),
        ));
    }
    app.update();
    let contacts = app.world().get::<TireContacts>(id).unwrap();
    contacts
        .pairs
        .iter()
        .map(|pair| {
            assert_eq!(pair.condition, Condition::Wet);
            assert!(pair.support > 0.);
            (pair.solid, pair.grip)
        })
        .collect()
}

#[test]
fn a_single_tire_on_mud_and_granite_resolves_each_grip_once() {
    for (speed, mud, granite) in [(0., 0.50, 0.74), (1., 0.30, 0.56)] {
        let pairs = split_tread(false, speed);
        assert_eq!(pairs, split_tread(true, speed));
        println!("Wet split tread at {speed} m/s, both orders gave {pairs:?}");
        assert_eq!(
            pairs,
            [(MaterialId::Mud, mud), (MaterialId::Granite, granite)]
        );
    }
}
