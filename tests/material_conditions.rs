//! Probe one MK1 tire at a time to keep drive torque and suspension loads
//! out of the W04 material comparison.
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::DamageConfig,
    headless_app_with_damage,
    materials::{Condition, MaterialId, MaterialRegistry},
    plugins::{
        contacts::{ColliderMaterial, TireContacts},
        robot::Wheel,
    },
    robotics::{MK1, Robot},
};

fn forest() -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset = DamageConfig::from_json(include_str!("../assets/damage/w04-demo.json")).unwrap();
    headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset)
}

fn probe(app: &mut App, top: Vec3, speed: f32) -> (&TireContacts, ActiveHooks) {
    let world = app.world_mut();
    let radius = world.resource::<Robot>().radius;
    let tire = world
        .query_filtered::<Entity, With<Wheel>>()
        .iter(world)
        .next()
        .unwrap();
    world.entity_mut(tire).remove::<ImpulseJoint>().insert((
        Transform::from_translation(top + Vec3::Y * radius),
        Velocity::linear(Vec3::Z * speed),
    ));
    app.update();
    let result = app.world().get::<TireContacts>(tire).unwrap();
    assert!(
        result.pairs.iter().any(|p| p.support > 0.),
        "{top:?} {:?}",
        result.pairs
    );
    (result, *app.world().get::<ActiveHooks>(tire).unwrap())
}

fn assert_strip(z: f32, id: MaterialId, condition: Condition, grips: [f32; 2]) {
    for (speed, grip) in [0., 1.].into_iter().zip(grips) {
        let mut app = forest();
        let bed = app.world().resource::<WorldConfig>().sample(5.5, z);
        assert!(bed.fluid.is_none());
        let (contacts, hooks) = probe(&mut app, Vec3::new(5.5, bed.height, z), speed);
        assert!(hooks.is_empty());
        for pair in &contacts.pairs {
            assert!(pair.terrain);
            assert_eq!(
                (pair.solid, pair.condition, pair.grip),
                (id, condition, grip)
            );
        }
    }
}

#[test]
fn mk1_static_and_sliding_grip_on_wet_grass() {
    assert_strip(4., MaterialId::Grass, Condition::Wet, [0.42, 0.27]);
}

#[test]
fn mk1_static_and_sliding_grip_on_loose_gravel() {
    assert_strip(0., MaterialId::Gravel, Condition::Dry, [0.55, 0.38]);
}

#[test]
fn mk1_static_and_sliding_grip_on_mud_without_river_drag() {
    assert_strip(-4., MaterialId::Mud, Condition::Wet, [0.50, 0.30]);
}

#[test]
fn straddling_the_edge_of_wet_grass_switches_to_per_manifold_lookup() {
    let mut app = forest();
    let bed = app.world().resource::<WorldConfig>().sample(4.01, 4.);
    let (contacts, hooks) = probe(&mut app, Vec3::new(4.01, bed.height, 4.), 0.);
    assert!(hooks.contains(ActiveHooks::MODIFY_SOLVER_CONTACTS));
    for pair in &contacts.pairs {
        assert_eq!(pair.solid, MaterialId::Grass);
        assert_eq!(
            pair.grip,
            if pair.condition == Condition::Wet {
                0.42
            } else {
                0.65
            }
        );
    }
}

#[test]
fn dynamic_sandstone_support_uses_world_space_above_and_below_the_ford_waterline() {
    for (height, condition, grip) in [(0.11, Condition::Wet, 0.60), (0.28, Condition::Dry, 0.82)] {
        let mut app = forest();
        let top = Vec3::new(-2., height, -42.);
        // The pad's local anchor is near (0, 0, 0), where there is no
        // water. Only its world-space height in the ford determines wetness.
        app.world_mut().spawn((
            Transform::from_translation(top - Vec3::Y * 0.02),
            RigidBody::Dynamic,
            GravityScale(0.),
            Collider::cuboid(0.3, 0.02, 0.5),
            ColliderMassProperties::Mass(80.),
            ColliderMaterial::Solid(MaterialId::Sandstone),
            ActiveHooks::MODIFY_SOLVER_CONTACTS,
        ));
        let (contacts, _) = probe(&mut app, top, 0.);
        for pair in &contacts.pairs {
            assert!(!pair.terrain);
            assert_eq!(pair.solid, MaterialId::Sandstone);
            assert_eq!((pair.condition, pair.grip), (condition, grip));
        }
    }
}
