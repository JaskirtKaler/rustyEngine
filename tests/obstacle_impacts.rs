//! W04 — drive the imported MK1 into known specimens with the real contact solver.
use bevy::prelude::*;
use bevy_rapier3d::prelude::{Collider, RapierColliderHandle, RigidBody};
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, Impact, Object, Part},
    headless_app_with_damage,
    materials::{MaterialId, MaterialRegistry},
    obstacles::{
        ChangedProp, Fixture, MAPPING_VERSION, ObstacleKey, Response, SAPLING_ID, STONE_ID, Support,
    },
    plugins::{robot::DriveInput, streaming::ObstacleBatch},
    robotics::{MK1, Robot},
    sim_state::SimControl,
    world::ChunkCoord,
};

const DEMO: &str = include_str!("../assets/damage/w04-demo.json");
const PINE: ObstacleKey = ObstacleKey {
    home: ChunkCoord { x: 0, z: 0 },
    id: SAPLING_ID,
};
const ROCK: ObstacleKey = ObstacleKey {
    home: PINE.home,
    id: STONE_ID,
};
const NORTH: ObstacleKey = ObstacleKey {
    home: ChunkCoord { x: 0, z: -1 },
    id: STONE_ID,
};

fn forest(trial: Fixture) -> App {
    let mut preset: serde_json::Value = serde_json::from_str(DEMO).unwrap();
    if trial != Fixture::Demo {
        preset["forest"]["fixture"] = serde_json::json!(trial);
    }
    let config = DamageConfig::from_json(&preset.to_string()).unwrap();
    assert_eq!(config.forest().unwrap().fixture, Some(trial));
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, config);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    app
}

/// Match the static subshape to its generator entry and return its collider entity.
fn compound(app: &mut App, key: ObstacleKey) -> Option<Entity> {
    let w = app.world_mut();
    let mut query = w.query::<(Entity, &ObstacleBatch, &Collider)>();
    let mut batches = query.iter(w).filter(|(_, batch, _)| batch.0 == key.home);
    let (entity, batch, collider) = batches.next()?;
    assert!(batches.next().is_none(), "duplicate obstacle batch");
    let shape = collider.as_compound().unwrap();
    assert_eq!(shape.shapes().len(), batch.1.len());
    let (index, obstacle) = batch.1.iter().enumerate().find(|(_, o)| o.id == key.id)?;
    let center = obstacle.base + Vec3::Y * (0.5 * obstacle.height);
    let (at, _, _) = shape.shapes().nth(index).unwrap();
    assert!(center.distance(at) < 1e-5);
    Some(entity)
}

/// Stop at the contact tick, before any replacement is allowed to exist.
fn strike(app: &mut App, key: ObstacleKey, expected: Response) -> Impact {
    let original = compound(app, key).unwrap();
    let target = Object::Obstacle {
        tile_x: key.home.x,
        tile_z: key.home.z,
        id: key.id,
    };
    let hit = (0..480)
        .find_map(|_| {
            app.update();
            app.world()
                .resource::<DamageState>()
                .events()
                .iter()
                .find(|e| e.other == target)
                .cloned()
        })
        .unwrap_or_else(|| {
            panic!(
                "missed {key:?}: {:?}",
                app.world().resource::<DamageState>().events()
            )
        });
    let decision = hit.obstacle.unwrap();
    println!(
        "{key:?} tick {} {:?} {:.3} N·s {:?}",
        hit.tick, hit.part, hit.normal_impulse_ns, decision.response
    );
    assert_eq!(decision.response, expected, "{hit:?}");
    assert_eq!(decision.profile.material, hit.material);
    assert_eq!(compound(app, key), Some(original));
    let edits = &app.world().resource::<DamageState>().edits;
    assert!(edits.get(key).is_none());
    let release = expected == Response::Released;
    assert_eq!(edits.pending(), usize::from(release));
    assert_eq!(decision.effective_tick, release.then_some(hit.tick + 1));
    app.update();
    let edits = &app.world().resource::<DamageState>().edits;
    assert_eq!(edits.pending(), 0);
    if release {
        assert!(hit.normal_impulse_ns >= decision.profile.limit_ns.unwrap());
        let change = edits.get(key).unwrap();
        assert_eq!(change.event_id, hit.id);
        assert_eq!(change.effective_tick, hit.tick + 1);
        assert_eq!(change.profile, decision.profile);
        assert!(change.is_moving() && change.is_loaded());
        assert_eq!(compound(app, key), None);
    } else {
        assert_eq!(decision.profile.limit_ns, None);
        assert!(edits.get(key).is_none());
        assert_eq!(compound(app, key), Some(original));
    }
    let w = app.world_mut();
    let mut query = w.query::<(
        &ChangedProp,
        Option<&RigidBody>,
        Option<&RapierColliderHandle>,
    )>();
    let mut props = query.iter(w).filter(|(c, _, _)| c.0 == key);
    if release {
        let (_, body, handle) = props.next().unwrap();
        assert_eq!(body, Some(&RigidBody::Dynamic));
        assert!(handle.is_some());
    }
    assert!(props.next().is_none(), "unexpected replacement collider");
    hit
}

#[test]
fn one_compound_two_stable_ids_even_when_the_camera_faces_away() {
    let run = |backward| {
        let mut app = forest(Fixture::Demo);
        if backward {
            app.world_mut()
                .resource_mut::<Robot>()
                .camera
                .rotate_y(std::f32::consts::PI);
        }
        assert_eq!(compound(&mut app, PINE), compound(&mut app, ROCK));
        let pine = strike(&mut app, PINE, Response::Released);
        let rock = strike(&mut app, ROCK, Response::Released);
        assert_eq!((pine.part, rock.part), (Part::Chassis, Part::WheelFr));
        assert_eq!(
            (pine.material, rock.material),
            (MaterialId::Pine, MaterialId::Granite)
        );
        assert!(pine.tick < rock.tick && pine.id < rock.id);
        let w = app.world();
        let state = w.resource::<DamageState>();
        assert_eq!(state.edits.revision(PINE.home), 2);
        assert_eq!(state.edits.loaded(), 2);
        let mut report = state.report(
            w.resource::<DamageConfig>(),
            w.resource::<WorldConfig>(),
            w.resource::<Robot>(),
            w.resource::<MaterialRegistry>(),
            w.resource::<SimControl>().tick,
        );
        assert_eq!(
            report["settings"]["forest"]["mapping_version"],
            MAPPING_VERSION
        );
        let events = report["events"].take();
        let changes = report["forest"]["changes"].take();
        for (hit, key) in [(pine, PINE), (rock, ROCK)] {
            let event = events
                .as_array()
                .unwrap()
                .iter()
                .find(|e| e["id"] == hit.id)
                .unwrap();
            assert_eq!(event["other"]["obstacle"]["id"], key.id);
            assert_eq!(event["obstacle"]["response"], "released");
            assert!(
                changes
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|c| c["event_id"] == hit.id && c["key"] == serde_json::json!(key))
            );
        }
        (events, changes)
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn obstacle_across_the_seam_uses_its_signed_home_tile() {
    let mut app = forest(Fixture::AcrossBoundary);
    assert_ne!(compound(&mut app, PINE), compound(&mut app, NORTH));
    let pine = strike(&mut app, PINE, Response::Released);
    let hit = strike(&mut app, NORTH, Response::Released);
    assert!(pine.point_m[2] > 0. && hit.point_m[2] < 0.);
    let edits = &app.world().resource::<DamageState>().edits;
    assert_eq!(edits.revision(PINE.home), 1);
    assert_eq!(edits.revision(NORTH.home), 1);
}

fn trial(fixture: Fixture, key: ObstacleKey, expected: Response) -> Impact {
    let mut app = forest(fixture);
    let impact = strike(&mut app, key, expected);
    for _ in 0..60 {
        app.update();
    }
    if expected == Response::Released {
        let change = app
            .world()
            .resource::<DamageState>()
            .edits
            .get(key)
            .unwrap();
        let origin = key.home.origin() + change.obstacle.base.xz();
        assert!(change.pose.translation.xz().distance(origin) > 0.02);
    } else {
        assert_eq!(
            app.world().resource::<DamageState>().edits.changes().len(),
            0
        );
        assert!(compound(&mut app, key).is_some());
    }
    impact
}

fn same_approach(reference: &Impact, hit: &Impact) {
    assert_eq!(
        (reference.tick, reference.part, reference.other),
        (hit.tick, hit.part, hit.other)
    );
    assert!((reference.closing_mps - hit.closing_mps).abs() < 0.001);
    assert!(Vec3::from_array(reference.point_m).distance(Vec3::from_array(hit.point_m)) < 0.001);
}

#[test]
fn same_trunk_and_speed_different_moisture_or_restraint() {
    let dry = trial(Fixture::DrySapling, PINE, Response::Released);
    let wet = trial(Fixture::WetSapling, PINE, Response::Released);
    let rooted = trial(Fixture::Rooted, PINE, Response::Restrained);
    same_approach(&dry, &wet);
    same_approach(&dry, &rooted);
    let dry = dry.obstacle.unwrap().profile;
    let wet = wet.obstacle.unwrap().profile;
    assert_eq!(dry.mass_kg, wet.mass_kg);
    assert!(dry.limit_ns.unwrap() > wet.limit_ns.unwrap());
    assert_eq!(rooted.obstacle.unwrap().profile.support, Support::Rooted);
}

#[test]
fn same_stone_and_speed_different_material_or_anchoring() {
    let loose = trial(Fixture::Loose, ROCK, Response::Released);
    let anchored = trial(Fixture::Anchored, ROCK, Response::Restrained);
    let sandstone = trial(Fixture::Sandstone, ROCK, Response::Released);
    same_approach(&loose, &anchored);
    same_approach(&loose, &sandstone);
    assert_eq!(loose.material, MaterialId::Granite);
    assert_eq!(anchored.material, MaterialId::Granite);
    assert_eq!(
        anchored.obstacle.unwrap().profile.support,
        Support::Anchored
    );
    assert_eq!(sandstone.material, MaterialId::Sandstone);
    assert!(sandstone.obstacle.unwrap().profile.mass_kg < loose.obstacle.unwrap().profile.mass_kg);
}
