//! Compare the same seeded forest drive on either side of a physics change.
//! cargo run --locked --no-default-features --example material_bench
use bevy_rapier3d::prelude::{RapierContextColliders, RapierRigidBodySet};
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    mission::Choice,
    plugins::robot::DriveInput,
    robotics::Robot,
    sim_state::{HZ, SimControl},
};
use std::time::{Duration, Instant};

fn main() -> Result<(), String> {
    const RUNS: usize = 3;
    const TICKS: usize = 2_400;
    const SEED: u64 = 12345;
    let materials = MaterialRegistry::default();
    let robot = match std::env::args().nth(1) {
        Some(path) => Robot::load(path, &materials)?,
        None => Robot::default(),
    };
    let preset = match std::env::args().nth(2) {
        Some(path) => DamageConfig::from_json(&rusty_engine::files::read_config(path)?)?,
        None => DamageConfig::default(),
    };
    println!(
        "robot={} mass_kg={:.3} damage={}",
        robot.id(),
        robot.mass(),
        preset.enabled()
    );
    let neutral_ticks = if preset.frame().is_some() && preset.has_drop() {
        360
    } else if preset.has_drop() {
        180
    } else {
        0
    };
    let recovery = preset.mission().is_some() && preset.has_drop();
    let mut peak_bytes = 0;
    let mut peak_detached = 0;
    let mut peak_edits = 0;
    let mut peak_moving = 0;
    let mut peak_loaded = 0;
    let mut peak_edit_bytes = 0;
    let mut peak_saturation = 0;
    let mut peak_tiles = 0;
    let mut peak_static = 0;
    let budget = Duration::from_secs_f64(1. / f64::from(HZ));
    let mut samples = Vec::with_capacity(RUNS * TICKS);
    let mut peak_awake = 0;
    let mut peak_bodies = 0;
    let mut peak_colliders = 0;
    for _ in 0..RUNS {
        let mut app = headless_app_with_damage(
            WorldConfig::forest(SEED),
            materials.clone(),
            robot.clone(),
            preset.clone(),
        );
        let mut context = app
            .world_mut()
            .query::<(&RapierRigidBodySet, &RapierContextColliders)>();
        for tick in 1..=TICKS {
            if recovery {
                *app.world_mut().resource_mut::<DriveInput>() = Choice::Continue.input(tick as u64);
            } else if tick == neutral_ticks + 1 {
                app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
            }
            // One whole headless tick, including streaming and both Rapier
            // substeps. Exclude startup and the benchmark's own observations.
            let start = Instant::now();
            app.update();
            samples.push(start.elapsed());
            let world = app.world();
            assert_eq!(world.resource::<SimControl>().tick, tick as u64);
            let state = world.resource::<DamageState>();
            peak_bytes = peak_bytes.max(state.log_bytes());
            peak_detached = peak_detached.max(state.detached_count());
            let chunks = world.resource::<rusty_engine::plugins::streaming::PhysicsChunks>();
            peak_tiles = peak_tiles.max(chunks.peak_chunks);
            peak_static = peak_static.max(chunks.peak_colliders);
            if preset.forest().is_some() {
                peak_edits = peak_edits.max(state.edits.changes().len());
                peak_moving = peak_moving.max(state.edits.peak_moving);
                peak_loaded = peak_loaded.max(state.edits.peak_loaded);
                peak_edit_bytes = peak_edit_bytes.max(state.edits.bytes());
                peak_saturation = peak_saturation.max(state.edits.saturated);
            }
            let (bodies, colliders) = context.single(world).unwrap();
            let awake = bodies
                .bodies
                .iter()
                .filter(|(_, body)| body.is_dynamic() && !body.is_sleeping())
                .count();
            peak_awake = peak_awake.max(awake);
            peak_bodies = peak_bodies.max(bodies.bodies.len());
            peak_colliders = peak_colliders.max(colliders.colliders.len());
        }
    }
    samples.sort_unstable();
    let elapsed: Duration = samples.iter().sum();
    let percentile = |pct: usize| {
        let rank = (samples.len() * pct).div_ceil(100);
        samples[rank - 1].as_secs_f64() * 1e6
    };
    println!(
        "forest seed={SEED} runs={RUNS} ticks_per_run={TICKS} hz={HZ} neutral_ticks={neutral_ticks} {}",
        if recovery {
            "policy=continue"
        } else {
            "throttle=1 turn=0"
        }
    );
    println!(
        "p50_us={:.3} p95_us={:.3} max_us={:.3} overruns={} ticks_per_second={:.1}",
        percentile(50),
        percentile(95),
        percentile(100),
        samples.iter().filter(|&&dt| dt > budget).count(),
        samples.len() as f64 / elapsed.as_secs_f64(),
    );
    println!(
        "peak_awake_dynamic={peak_awake} peak_bodies={peak_bodies} peak_colliders={peak_colliders} peak_log_bytes={peak_bytes} peak_detached={peak_detached}"
    );
    println!(
        "peak_tiles={peak_tiles} peak_static_tile_colliders={peak_static} peak_edited={peak_edits} peak_moving_props={peak_moving} peak_loaded_props={peak_loaded} peak_edit_bytes={peak_edit_bytes} peak_saturation_count={peak_saturation}"
    );
    Ok(())
}
