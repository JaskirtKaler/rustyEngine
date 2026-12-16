//! One persistent MK1 world. Run with -- 2000 (fast) or -- 500 corner.
//! Counters are sampled after detachment, before the reset frame.
use bevy::{ecs::message::MessageId, prelude::*};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, Detached},
    headless_app_with_damage,
    materials::MaterialRegistry,
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use std::time::Instant;

#[derive(Default)]
struct Usage {
    rss: u64,
    live: usize,
    cycles: u64,
    instructions: u64,
    fds: usize,
}

#[cfg(target_os = "macos")]
fn usage() -> Usage {
    let mut data = std::mem::MaybeUninit::<libc::rusage_info_v4>::uninit();
    // SAFETY: the selected ABI writes one rusage_info_v4 for this process.
    // A null zone asks malloc for aggregate stats across the process.
    // F_GETFD takes no third argument and leaves the descriptor unchanged.
    unsafe {
        if libc::proc_pid_rusage(
            libc::getpid(),
            libc::RUSAGE_INFO_V4,
            data.as_mut_ptr().cast(),
        ) != 0
        {
            return Usage::default();
        }
        let info = data.assume_init();
        let mut stats = std::mem::MaybeUninit::<libc::malloc_statistics_t>::uninit();
        libc::malloc_zone_statistics(std::ptr::null_mut(), stats.as_mut_ptr());
        Usage {
            live: stats.assume_init().size_in_use,
            rss: info.ri_resident_size,
            cycles: info.ri_cycles,
            instructions: info.ri_instructions,
            fds: (0..1024)
                .filter(|&fd| libc::fcntl(fd, libc::F_GETFD) >= 0)
                .count(),
        }
    }
}

#[cfg(not(target_os = "macos"))]
fn usage() -> Usage {
    let mut sample = Usage::default();
    if let Ok(status) = std::fs::read_to_string("/proc/self/status") {
        sample.rss = status
            .lines()
            .find_map(|line| {
                line.strip_prefix("VmRSS:")?
                    .split_whitespace()
                    .next()?
                    .parse::<u64>()
                    .ok()
            })
            .unwrap_or(0)
            * 1024;
        if let Ok(fds) = std::fs::read_dir("/proc/self/fd") {
            sample.fds = fds.count().saturating_sub(1);
        }
    }
    sample
}

fn main() {
    let mut args = std::env::args().skip(1);
    let count: usize = args.next().map_or(2000, |s| s.parse().unwrap());
    let (ticks, json) = match args.next().as_deref() {
        None => (4, include_str!("../tests/fixtures/d03_tick3.json")),
        Some("corner") => (100, include_str!("../assets/damage/d03-corner.json")),
        _ => panic!("usage: reset_soak [count [corner]]"),
    };
    assert!(count > 0 && args.next().is_none());
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let mut app = headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        DamageConfig::from_json(json).unwrap(),
    );
    let mut physics = app.world_mut().query::<(
        &RapierRigidBodySet,
        &RapierContextColliders,
        &RapierContextJoints,
    )>();
    let mut entities = app.world_mut().query::<Entity>();
    let mut loose = app.world_mut().query::<&Detached>();
    let mut baseline = None;
    let mut max_stale = 0;
    // Estimate occupied bytes only. Bevy stores a MessageId alongside each message.
    let bytes = size_of::<(MessageId<MassModifiedMessage>, MassModifiedMessage)>();
    println!(
        "episode,ticks,entities,colliders,bodies,joints,impacts,transitions,mass,collisions,forces,occupied_bytes,rss_bytes,live_bytes,fds,cycles,instructions,elapsed_ms"
    );
    let initial = usage();
    let start = Instant::now();
    for cycle in 1..=count {
        for _ in 0..ticks {
            app.update();
        }
        let world = app.world();
        let damage = world.resource::<DamageState>();
        assert_eq!(damage.detached_count(), 1);
        let (b, c, j) = physics.single(world).unwrap();
        let counts = (
            entities.iter(world).len(),
            c.colliders.len(),
            b.bodies.len(),
            j.impulse_joints.len(),
            damage.events().len(),
            damage.transitions().len(),
        );
        assert_eq!(counts, *baseline.get_or_insert(counts));
        assert_eq!((counts.2, counts.3, loose.iter(world).len()), (5, 3, 1));
        let mass = world.resource::<Messages<MassModifiedMessage>>().len();
        let collisions = world.resource::<Messages<CollisionEvent>>().len();
        let forces = world.resource::<Messages<ContactForceEvent>>().len();
        max_stale = max_stale.max(mass + collisions + forces);
        if cycle == 1 || cycle == count || cycle % (count / 10).max(1) == 0 {
            let u = usage();
            let (e, c, b, j, i, t) = counts;
            println!(
                "{cycle},{ticks},{e},{c},{b},{j},{i},{t},{mass},{collisions},{forces},{},{},{},{},{},{},{}",
                mass * bytes,
                u.rss,
                u.live,
                u.fds,
                u.cycles.saturating_sub(initial.cycles),
                u.instructions.saturating_sub(initial.instructions),
                start.elapsed().as_millis()
            );
        }
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        let world = app.world();
        assert_eq!(world.resource::<SimControl>().tick, 0);
        let damage = world.resource::<DamageState>();
        assert!(damage.events().is_empty() && damage.transitions().is_empty());
        assert_eq!(loose.iter(world).len(), 0);
    }
    assert_eq!(max_stale, 0, "unretired physics messages");
}
