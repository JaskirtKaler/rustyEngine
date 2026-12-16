//! Exercise the physical stream and the real Rapier query pipeline without a viewer.
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    headless_app_with,
    materials::{Condition, MaterialId, MaterialRegistry},
    plugins::{
        contacts::TireContacts,
        robot::{DriveInput, Rover, Wheel},
        sensors::{LidarScan, MAX_RANGE},
        streaming::{GroundChunk, ObstacleBatch, PhysicsChunks},
    },
    sim_state::{HZ, SimConfig, SimControl},
    world::{ChunkCoord, ChunkData, ObstacleKind, SPAWN, WorldConfig},
};
use std::{
    collections::HashSet,
    time::{Duration, Instant},
};

const SEED: u64 = 12345;
const FORD: Vec2 = Vec2::new(0., -42.);

fn position(world: &mut World) -> Vec3 {
    world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap()
        .translation
}

fn resident(world: &mut World, addr: ChunkCoord) -> ChunkData {
    world
        .query::<&GroundChunk>()
        .iter(world)
        .find(|tile| tile.0.coord == addr)
        .unwrap()
        .0
        .clone()
}

/// Translate all five bodies together. These jumps stress residency independently
/// of the time required to physically drive the same distance.
fn jump(app: &mut App, point: Vec2, altitude: f32) {
    let world = app.world_mut();
    let delta = Vec3::new(point.x, altitude, point.y) - position(world);
    for (mut pose, mut velocity) in world
        .query_filtered::<(&mut Transform, &mut Velocity), Or<(With<Rover>, With<Wheel>)>>()
        .iter_mut(world)
    {
        pose.translation += delta;
        *velocity = Velocity::zero();
    }
    app.update();
}

/// Cross-check the index against the actual ECS entities and Rapier handles.
/// Collider counts alone could hide a stale tile replacing a required one.
fn check_residency(world: &mut World) {
    let mut coords = HashSet::new();
    let mut owners = HashSet::new();
    let mut ids = HashSet::new();
    for GroundChunk(data) in world.query::<&GroundChunk>().iter(world) {
        assert!(coords.insert(data.coord));
        if !data.obstacles.is_empty() {
            owners.insert(data.coord);
        }
        for object in &data.obstacles {
            assert!(ids.insert(object.id));
        }
    }
    for batch in world.query::<&ObstacleBatch>().iter(world) {
        assert!(owners.remove(&batch.0));
    }
    assert!(owners.is_empty());
    let center = position(world).xz();
    let chunks = world.resource::<PhysicsChunks>();
    assert_eq!(chunks.len(), coords.len());
    assert!(coords.iter().all(|c| chunks.contains(*c)));
    assert!(chunks.len() <= 16 && chunks.colliders() <= 32);
    // Include the radius of targets whose centers lie outside the scan.
    let reach = Vec2::splat(MAX_RANGE + 1.5);
    let lo = ChunkCoord::at(center - reach);
    let hi = ChunkCoord::at(center + reach);
    for x in lo.x..=hi.x {
        for z in lo.z..=hi.z {
            assert!(
                coords.contains(&ChunkCoord { x, z }),
                "missing ({x}, {z}) at {center}"
            );
        }
    }
    let expected = chunks.colliders() + 5;
    let entities = world
        .query_filtered::<Entity, With<Collider>>()
        .iter(world)
        .collect::<HashSet<_>>();
    assert_eq!(entities.len(), expected);
    let rapier = world
        .query::<&RapierContextColliders>()
        .single(world)
        .unwrap();
    assert_eq!(rapier.colliders.len(), expected);
    assert_eq!(rapier.entity2collider().len(), expected);
    for (handle, _) in rapier.colliders.iter() {
        assert!(entities.contains(&rapier.collider_entity(handle).unwrap()));
    }
}

#[test]
fn first_scan_and_newly_loaded_diagonal_hit_the_border_fir() {
    let mut app = headless_app_with(WorldConfig::forest(SEED));
    let mut settings = app.world_mut().resource_mut::<SimConfig>();
    settings.lidar_noise = 0.;
    settings.dropout = 0.;
    settings.lidar_period = 1;
    settings.gravity = 0.;
    let owner = ChunkCoord { x: 0, z: -1 };
    let tile = resident(app.world_mut(), owner);
    let fir = tile
        .obstacles
        .iter()
        .find(|o| o.kind == ObstacleKind::Fir && o.height == 13.)
        .unwrap();
    let target = owner.origin() + fir.base.xz();
    assert!(target.y < 0. && target.y + fir.radius > 0.);
    let range = |app: &App| app.world().resource::<LidarScan>().distances[12].unwrap();
    app.update();
    assert!((range(&app) - (SPAWN.distance(target) - fir.radius)).abs() < 0.01);

    jump(&mut app, Vec2::splat(256.), 100.);
    assert!(!app.world().resource::<PhysicsChunks>().contains(owner));
    // Ray 12 looks 54° to the right. The trunk center is beyond the scanner's
    // nominal range and across both chunk boundaries. Aim above intervening trees.
    let (sin, cos) = 54_f32.to_radians().sin_cos();
    let point = target - Vec2::new(sin, -cos) * (MAX_RANGE + 0.25);
    assert_eq!(ChunkCoord::at(point), ChunkCoord { x: -1, z: 0 });
    jump(&mut app, point, 14.7);
    assert!(
        (range(&app) - (MAX_RANGE + 0.25 - fir.radius)).abs() < 0.01,
        "range {}",
        range(&app)
    );
    check_residency(app.world_mut());
}

#[test]
fn ford_reappears_after_eviction_and_independent_generation() {
    assert!(revisit_ford(SEED) != revisit_ford(SEED + 1));
}

fn revisit_ford(seed: u64) -> ChunkData {
    let config = WorldConfig::forest(seed);
    let mut app = headless_app_with(config);
    let addr = ChunkCoord::at(FORD);
    jump(&mut app, FORD, 100.);
    let original = resident(app.world_mut(), addr);
    assert!(original.vertices.iter().any(|v| v.water > v.height));
    assert!(!original.obstacles.is_empty());
    jump(&mut app, Vec2::new(-320., 320.), 100.);
    assert!(!app.world().resource::<PhysicsChunks>().contains(addr));
    check_residency(app.world_mut());
    jump(&mut app, FORD, 100.);
    assert!(original == resident(app.world_mut(), addr));
    let mut fresh = headless_app_with(config);
    jump(&mut fresh, FORD, 100.);
    assert!(original == resident(fresh.world_mut(), addr));

    let addresses = [
        addr,
        ChunkCoord::at(SPAWN),
        ChunkCoord { x: -7, z: 2 },
        ChunkCoord { x: 1, z: -2 },
    ];
    let reference = addresses.map(|c| config.chunk(c).unwrap());
    for index in [2, 0, 3, 1] {
        assert!(config.chunk(addresses[index]).unwrap() == reference[index]);
    }
    original
}

#[test]
fn long_travel_reversals_oscillation_and_paused_reset_stay_bounded() {
    let mut app = headless_app_with(WorldConfig::forest(SEED));
    let spawn = position(app.world_mut());
    let mut longest = Duration::ZERO;
    // Each leg consists of 25 jumps of 40 m. Repeat to catch retained entities.
    for _ in 0..2 {
        for i in (1..=25).chain((0..25).rev()) {
            let p = SPAWN + Vec2::new(24., -32.) * i as f32;
            let start = Instant::now();
            jump(&mut app, p, 100.);
            longest = longest.max(start.elapsed());
            check_residency(app.world_mut());
        }
    }
    let corner = Vec2::new(-512., 512.);
    jump(&mut app, corner, 100.);
    let before = app.world().resource::<PhysicsChunks>().generated;
    for _ in 0..10 {
        for sign in [-1., 1.] {
            jump(&mut app, corner + Vec2::splat(sign * 0.1), 100.);
            check_residency(app.world_mut());
        }
    }
    let chunks = app.world().resource::<PhysicsChunks>();
    assert_eq!(chunks.generated, before);
    assert!(chunks.peak_chunks <= 16 && chunks.peak_colliders <= 32);
    println!(
        "4 km of scripted jumps, peak tiles {}, static colliders {}, slowest tile {:?}, slowest stream pass {:?}, longest full jump tick {:?}",
        chunks.peak_chunks,
        chunks.peak_colliders,
        chunks.max_generation,
        chunks.max_update,
        longest
    );
    let mut ctrl = app.world_mut().resource_mut::<SimControl>();
    ctrl.paused = true;
    ctrl.reset_requested = true;
    app.update();
    assert_eq!(position(app.world_mut()), spawn);
    assert_eq!(app.world().resource::<SimControl>().tick, 0);
    assert!(
        !app.world()
            .resource::<PhysicsChunks>()
            .contains(ChunkCoord::at(corner))
    );
    let at_spawn = app.world().resource::<PhysicsChunks>().generated;
    for _ in 0..10 {
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        assert_eq!(app.world().resource::<PhysicsChunks>().generated, at_spawn);
    }
    app.world_mut().resource_mut::<SimControl>().step_requested = true;
    app.update();
    check_residency(app.world_mut());
}

#[test]
fn all_four_wheels_drive_through_a_seam_and_the_ford() {
    let config = WorldConfig::forest(SEED);
    let mut app = headless_app_with(config);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    let mut wheels = app
        .world_mut()
        .query_filtered::<(Entity, &Transform), With<Wheel>>();
    let mut seam = HashSet::new();
    let mut wet = HashSet::new();
    let mut longest = Duration::ZERO;
    for _ in 0..20 * HZ {
        let start = Instant::now();
        app.update();
        longest = longest.max(start.elapsed());
        for (entity, pose) in wheels.iter(app.world()) {
            let p = pose.translation;
            let bed = config.sample(p.x, p.z);
            if (p.z + 32.).abs() < 0.1 {
                assert!(
                    (0.2..0.5).contains(&(p.y - bed.height)),
                    "wheel at seam {p}"
                );
                seam.insert(entity);
            }
            if bed.water.is_some() {
                wet.insert(entity);
            }
        }
    }
    let finish = position(app.world_mut());
    println!("20 s drive ends at {finish}, longest full tick {longest:?}");
    assert_eq!(seam.len(), 4);
    assert_eq!(wet.len(), 4);
    assert!(finish.z < FORD.y - 4.);
    assert_eq!(
        app.world().resource::<SimControl>().tick,
        u64::from(20 * HZ)
    );
    check_residency(app.world_mut());

    // Keep driving until the tall fir's tile falls outside the retention
    // margin. Reverse along the trail without a reset or pose edit.
    let landmark = ChunkCoord { x: 0, z: -1 };
    for _ in 0..9 * HZ {
        app.update();
    }
    let turnaround = position(app.world_mut());
    assert!(!app.world().resource::<PhysicsChunks>().contains(landmark));
    app.world_mut().resource_mut::<DriveInput>().throttle = -1.;
    for _ in 0..40 * HZ {
        app.update();
        if position(app.world_mut()).z >= SPAWN.y {
            break;
        }
    }
    let returned = position(app.world_mut());
    println!("Powered return from {turnaround} to {returned}");
    assert!(returned.xz().distance(SPAWN) < 3., "{returned}");
    assert_eq!(
        resident(app.world_mut(), landmark),
        config.chunk(landmark).unwrap()
    );
    check_residency(app.world_mut());
}

#[test]
fn powered_ford_replay_matches_after_episode_reset() {
    let mut app = headless_app_with(WorldConfig::forest(SEED));
    let drive = |app: &mut App| {
        app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        let mut samples = Vec::new();
        for tick in 1..=20 * HZ {
            app.update();
            if tick == 12 {
                let range = app.world().resource::<LidarScan>().min_max().unwrap().0;
                assert!((range - 10.124).abs() < 0.005);
            }
            if tick == 1308 {
                let world = app.world_mut();
                let mut tires = world.query::<&TireContacts>();
                assert_eq!(tires.iter(world).count(), 4);
                for tire in tires.iter(world) {
                    assert!(tire.pairs.iter().any(|contact| {
                        contact.solid == MaterialId::Mud
                            && contact.condition == Condition::Wet
                            && (0.30..=0.50).contains(&contact.grip)
                    }));
                }
            }
            if tick % HZ == 0 {
                let world = app.world_mut();
                let pose = *world
                    .query_filtered::<&Transform, With<Rover>>()
                    .single(world)
                    .unwrap();
                samples.push((pose, world.resource::<LidarScan>().distances));
            }
        }
        samples
    };
    let first = drive(&mut app);
    assert!(first.last().unwrap().0.translation.z < -58.);
    // Rounded reference on the machine used for M01 at 0048bd5.
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    assert!(
        first
            .last()
            .unwrap()
            .0
            .translation
            .distance(Vec3::new(-0.0731, 3.7429, -73.6222))
            < 0.001
    );
    let preset = app
        .world()
        .resource::<MaterialRegistry>()
        .preset()
        .to_owned();
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    let world = app.world_mut();
    assert_eq!(world.resource::<MaterialRegistry>().preset(), preset);
    assert!(
        world
            .query::<&TireContacts>()
            .iter(world)
            .all(|t| t.pairs.is_empty())
    );
    assert_eq!(app.world().resource::<SimControl>().tick, 0);
    assert!(app.world().resource::<LidarScan>().min_max().is_none());
    for ((a, scan), (b, replay)) in first.into_iter().zip(drive(&mut app)) {
        assert!(
            a.translation.distance(b.translation) < 0.001,
            "{a:?} vs {b:?}"
        );
        assert!(a.rotation.angle_between(b.rotation) < 0.002);
        for (a, b) in scan.into_iter().zip(replay) {
            assert!((a.unwrap() - b.unwrap()).abs() < 0.005);
        }
    }
    check_residency(app.world_mut());
}
