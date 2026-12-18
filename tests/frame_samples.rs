//! V09 reads existing B05 impulses without sampling the renderer or advancing time.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, FrameSample, Part, frame_samples},
    headless_app_with_damage,
    materials::MaterialRegistry,
    robotics::{MK1, Robot},
    sim_state::SimControl,
};

const ROLL: &str = include_str!("../assets/damage/b05-roll.json");

fn forest(raw: &str) -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        DamageConfig::from_json(raw).unwrap(),
    )
}

#[derive(Resource, Default)]
struct Trace(Vec<FrameSample>);

fn record(world: &mut World) {
    let pair = frame_samples(world).unwrap();
    world.resource_mut::<Trace>().0.extend(pair);
}

#[test]
fn rollover_keeps_the_two_passes_separate_across_pause_reset_and_batching() {
    let mut app = forest(ROLL);
    assert!(frame_samples(app.world()).is_none());
    let mut expected = Vec::new();
    for tick in 1..=84 {
        app.update();
        let pair = frame_samples(app.world()).unwrap();
        assert_eq!(pair.map(|s| (s.tick, s.substep)), [(tick, 1), (tick, 2)]);
        expected.extend(pair);
    }
    let state = app.world().resource::<DamageState>();
    let event = state.events().front().unwrap();
    assert_eq!(
        (event.tick, event.substep, event.part),
        (76, 2, Part::WheelFl)
    );
    let [first, hit] = [expected[150], expected[151]];
    assert_eq!(first.contact_ns, [0.; 5]);
    assert!((hit.contact_ns[1] - event.normal_impulse_ns).abs() < 1e-3);
    assert_eq!(hit.wheel_normal_ns[0], event.mount_impulse_ns.unwrap());
    assert!(hit.contact_vector_ns[1][1] > 400. && hit.wheel_vertical_ns[0] > 300.);

    app.world_mut().resource_mut::<SimControl>().paused = true;
    app.update();
    assert_eq!(frame_samples(app.world()).unwrap(), expected[166..]);
    app.world_mut().resource_mut::<SimControl>().reset_requested = true;
    app.update();
    assert!(frame_samples(app.world()).is_none());
    app.world_mut().resource_mut::<SimControl>().paused = false;
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(12))
        .init_resource::<Trace>()
        .add_systems(FixedPostUpdate, record);
    for _ in 0..7 {
        app.update();
    }
    assert_eq!(app.world().resource::<Trace>().0, expected);
}

#[test]
fn detached_and_rejected_assemblies_cannot_publish_intact_loads() {
    let mut detached = forest(include_str!("../assets/damage/b05-separation.json"));
    let mut invalid = forest(&ROLL.replace("25.0", "1.0"));
    for _ in 0..76 {
        detached.update();
        invalid.update();
    }
    assert!(frame_samples(invalid.world()).is_none());
    assert!(frame_samples(detached.world()).is_some());
    detached.update();
    assert!(frame_samples(detached.world()).is_none());
}
