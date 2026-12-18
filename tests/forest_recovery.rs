//! The evaluator sees the entire run. Policies see only the v1 observation.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use rusty_engine::{
    WorldConfig,
    agent::ACTION_TICKS,
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    mission::{Choice, DECISION_TICK, Mission, Trial},
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use serde_json::{Value, json};

#[test]
fn recovery_is_an_explicit_versioned_opt_in() {
    let preset: Value =
        serde_json::from_str(include_str!("../assets/damage/recovery-roll.json")).unwrap();
    for (path, bad) in [
        ("/mission/version", json!(2)),
        ("/mission/age_s", json!(86401)),
        ("/mission/age_s", json!(-1)),
        ("/mission", Value::Null),
        ("/frame", Value::Null),
        ("/electrical", Value::Null),
        ("/water", Value::Null),
        ("/water/seal_breached", json!(true)),
        ("/endurance", Value::Null),
    ] {
        let mut input = preset.clone();
        *input.pointer_mut(path).unwrap() = bad;
        assert!(
            DamageConfig::from_json(&input.to_string()).is_err(),
            "{path}"
        );
    }
    for raw in [
        include_str!("../assets/damage/b05-roll.json"),
        include_str!("../assets/damage/e08-wet.json"),
    ] {
        assert!(DamageConfig::from_json(raw).unwrap().mission().is_none());
    }
}

fn state(app: &App) -> &Mission {
    app.world()
        .resource::<DamageState>()
        .mission
        .as_deref()
        .unwrap()
}

#[test]
fn a_park_inside_a_batch_and_a_partial_final_action_replay_exactly() {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let mut a = headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        Trial::AgedFresh.config().unwrap(),
    );
    let initial = state(&a).clone();
    let mut replay = Vec::new();
    for batch in [1, ACTION_TICKS] {
        a.insert_resource(TimeUpdateStrategy::FixedTimesteps(batch as u32));
        a.world_mut().resource_mut::<SimControl>().paused = false;
        let mut tick = 0;
        while !state(&a).finished() {
            a.insert_resource(Choice::Continue.input(tick + 1));
            a.update();
            tick += batch;
            assert_eq!(a.world().resource::<SimControl>().tick, tick);
            if tick.is_multiple_of(ACTION_TICKS) {
                if batch == 1 {
                    replay.push(state(&a).clone());
                } else if !state(&a).finished() {
                    assert_eq!(state(&a), &replay[(tick / ACTION_TICKS - 1) as usize]);
                }
            }
        }
        let end = state(&a).clone();
        assert!(end.reached && end.timeline.complete());
        assert_eq!(end.aged_s, 3600);
        assert!(!end.tick.is_multiple_of(ACTION_TICKS));
        assert_eq!(
            end.before_hold.as_ref().unwrap().energy_wh,
            end.after_hold.as_ref().unwrap().energy_wh
        );
        assert_eq!(end.after_hold.as_ref().unwrap().retained_l, 0.);
        assert!(end.before_hold.as_ref().unwrap().retained_l > 0.);
        if batch == 1 {
            replay.push(end.clone());
        } else {
            assert_eq!(&end, replay.last().unwrap());
        }
        a.update();
        assert_eq!(state(&a), &end);
        {
            let mut c = a.world_mut().resource_mut::<SimControl>();
            c.paused = true;
            c.reset_requested = true;
        }
        a.update();
        a.update();
        assert_eq!(state(&a), &initial);
    }
}

#[test]
fn the_policy_can_end_the_run_on_the_decision_tick() {
    let report = Trial::Fresh
        .run(|obs| {
            assert!(obs.lidar_age_ticks >= 0 && obs.imu_age_ticks >= 0);
            assert!(obs.goal_right_forward_m[0] > 0.);
            Choice::Stop
        })
        .unwrap();
    let run = &report["mission"];
    assert_eq!(run["outcome"], "stopped");
    assert_eq!(run["state"]["tick"], DECISION_TICK);
    assert!(run["state"]["ford_entry"].is_null());
    assert_eq!(run["state"]["controls"].as_array().unwrap().len(), 1);
    assert_eq!(run["score"]["additional_damage"], 0);
    assert_eq!(run["score"]["destination_reached"], false);
    assert_ne!(run["state"]["initial"], run["state"]["alignment"]);
    assert_eq!(run["state"]["decision"]["sealed"], false);
}

#[test]
fn rail_fatigue_reads_the_fitted_section_on_both_substeps() {
    use rusty_engine::{damage::frame_samples, frame::beam::Beam, materials::MaterialId};
    let mut preset: Value =
        serde_json::from_str(include_str!("../assets/damage/recovery-roll.json")).unwrap();
    preset["frame"]["material"] = json!("steel_a36");
    preset["frame"]["wall_mm"] = json!(5);
    let config = DamageConfig::from_json(&preset.to_string()).unwrap();
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let mut a = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, config);
    let steel = Beam::rail(MaterialId::Steel, 0.005).unwrap();
    let mut expected = 0.;
    for _ in 0..100 {
        a.update();
        for sample in frame_samples(a.world()).unwrap() {
            let f = sample.wheel_vertical_ns.map(|v| f64::from(v) * 240.);
            let stress = (f[0] + f[2]) * 0.08 / steel.section_modulus_m3;
            expected += (stress - expected) * 0.2;
        }
        let reading = &a
            .world()
            .resource::<DamageState>()
            .endurance
            .as_ref()
            .unwrap()
            .rails[0];
        assert!((reading.last_pa - expected).abs() < 1e-5);
    }
    assert!(expected.abs() > 1.);
}
