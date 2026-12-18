//! C06. Keep the drive clock, declared histories and chemistry independent.
use bevy::{prelude::*, time::TimeUpdateStrategy};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    degradation::WaterState,
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::robot::{DriveInput, Rover},
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use serde_json::{Value, json};
const SEA: &str = include_str!("../assets/damage/c06-seawater.json");
const SHOCK: &str = include_str!("../assets/damage/c06-impact.json");
fn setup(doc: Value) -> App {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    headless_app_with_damage(
        WorldConfig::forest(12345),
        materials,
        robot,
        DamageConfig::from_json(&doc.to_string()).unwrap(),
    )
}
fn preset() -> Value {
    serde_json::from_str(SEA).unwrap()
}
fn water(a: &App) -> &WaterState {
    a.world()
        .resource::<DamageState>()
        .water
        .as_deref()
        .unwrap()
}
fn step(a: &mut App, n: usize) {
    for _ in 0..n {
        a.update();
    }
}
fn go(a: &mut App, n: usize) {
    a.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    step(a, n);
}
fn reset(a: &mut App) {
    a.world_mut().resource_mut::<SimControl>().reset_requested = true;
    a.update();
    assert_eq!(a.world().resource::<SimControl>().tick, 0);
    assert_eq!(a.world().resource::<DriveInput>().throttle, 0.);
}

#[test]
fn ford_samples_drive_physics_and_reset_without_aging_while_paused() {
    let mut app = setup(preset());
    let pristine = water(&app).report();
    go(&mut app, 1344);
    let w = water(&app);
    assert!(w.valid && w.fault_input && w.ports[0].wet && w.ports[2].wet);
    assert_eq!(w.ports[1].wet_s, 0.);
    assert!(w.water_l > 0.1 && w.water_l < 1.);
    assert!(w.lift_n > 0. && w.drag_n > 0. && w.wheel_support_n > 0.);
    assert!(w.free_flood_l > 0. && (w.displaced_l - 3. * w.free_flood_l).abs() < 0.001);
    let wet = w.report();
    let applied = w.applied_water_kg;
    let world = app.world_mut();
    let collider = world
        .query_filtered::<&ReadMassProperties, With<Rover>>()
        .single(world)
        .unwrap();
    assert!((collider.mass - 88. - applied).abs() < 1e-4);
    world.resource_mut::<SimControl>().paused = true;
    for _ in 0..20 {
        app.update();
        assert_eq!(water(&app).report(), wet);
    }
    reset(&mut app);
    assert_eq!(water(&app).report(), pristine);
    assert_eq!(app.world().resource::<Robot>().mass(), 112.);
    app.world_mut().resource_mut::<SimControl>().paused = false;
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    go(&mut app, 112);
    assert_eq!(water(&app).report(), wet);
    go(&mut app, 48);
    let w = water(&app);
    assert!(!w.ports[0].wet && w.interior.wet && w.ports[0].residue_g > 0.);
    assert!(w.drained_l > 0. && w.water_l < w.peak_water_l && w.water_l > 0.);
    assert!((w.ingress_l - w.evaporated_l - w.drained_l - w.water_l).abs() < 1e-10);
    assert_eq!(app.world().resource::<DamageState>().detached_count(), 0);
}

#[test]
fn chemistry_changes_leave_bed_motion_support_and_retention_identical() {
    let mut control = preset();
    control["water"]["fluid"] = json!("freshwater");
    control["water"]["density_kg_m3"] = json!(1025.);
    let mut fresh = setup(control);
    let mut sea = setup(preset());
    for app in [&mut fresh, &mut sea] {
        go(app, 1400);
    }
    let f = water(&fresh);
    let s = water(&sea);
    assert_eq!(
        (
            f.water_l,
            f.water_kg,
            f.peak_lift_n,
            f.peak_drag_n,
            f.wheel_support_n
        ),
        (
            s.water_l,
            s.water_kg,
            s.peak_lift_n,
            s.peak_drag_n,
            s.wheel_support_n
        )
    );
    assert!(s.water_l > 0. && s.interior.exposure_index > 0. && s.fault_input_s > 0.);
    assert_eq!(
        (
            f.ports[0].residue_g,
            f.interior.exposure_index,
            f.fault_input_s
        ),
        (0., 0., 0.)
    );
    let snapshot = |a: &mut App| {
        let w = a.world_mut();
        let pose = *w
            .query_filtered::<&Transform, With<Rover>>()
            .single(w)
            .unwrap();
        (pose, w.resource::<WorldConfig>().sample(0., -42.))
    };
    assert_eq!(snapshot(&mut fresh), snapshot(&mut sea));
}

#[test]
fn an_impact_opens_a_path_on_the_next_tick_and_reset_cancels_it() {
    let mut app = setup(serde_json::from_str(SHOCK).unwrap());
    go(&mut app, 3);
    assert!(!water(&app).seal_breached);
    assert_eq!(water(&app).breach_tick, Some(4));
    assert_eq!(water(&app).breach_event, Some(1));
    reset(&mut app);
    assert_eq!(water(&app).breach_tick, None);
    go(&mut app, 4);
    assert!(water(&app).seal_breached);
    assert_eq!(water(&app).ingress_l, 0.);
    go(&mut app, 1916);
    assert!(water(&app).ingress_l > 0.);
    assert_eq!(app.world().resource::<DamageState>().detached_count(), 0);
}

fn history(overrides: Value) -> App {
    let mut d = preset();
    d["water"]["history"] = json!([{"seconds":2,"seam_depth_m":0.05}]);
    for (key, val) in overrides.as_object().unwrap() {
        d["water"][key] = val.clone();
    }
    setup(d)
}

#[test]
fn matched_history_is_separate_from_physics_and_resets_to_its_declared_origin() {
    for kind in ["freshwater", "seawater"] {
        for breach in [false, true] {
            let mut app = history(json!({"fluid":kind,"seal_breached":breach}));
            let w = water(&app);
            let initial = w.report();
            assert_eq!((w.drive_ticks, w.history_s, w.ports[0].wet_s), (0, 2, 2.));
            assert_eq!(w.ports[0].residue_g > 0., kind == "seawater");
            assert_eq!(w.ports[0].exposure_index > 0., kind == "seawater");
            assert_eq!(w.interior.wet, breach);
            let expected = if breach { 4. * 0.05_f64.sqrt() } else { 0. };
            assert!((w.water_l - expected).abs() < 1e-6);
            assert!((app.world().resource::<Robot>().mass() - 112. - w.water_kg).abs() < 1e-5);
            step(&mut app, 12);
            reset(&mut app);
            assert_eq!(water(&app).report(), initial);
        }
    }
}

#[test]
fn dry_protection_coating_temperature_power_and_long_exposure_controls() {
    let wet = json!({"seconds":2,"seam_depth_m":0.05});
    let dry = json!({"seconds":600,"seam_depth_m":null});
    let a = history(json!({"history":[dry]}));
    assert_eq!(water(&a).ports[0].exposure_index, 0.);
    let a = history(json!({"connector_protected":true}));
    let pin = &water(&a).ports[2];
    assert!(pin.depth_m > 0. && !pin.wet && pin.residue_g == 0. && !water(&a).fault_input);
    let a = history(json!({"powered":false}));
    assert!(water(&a).ports[2].wet && !water(&a).fault_input);
    let a = history(json!({"history":[wet,dry,wet,dry]}));
    let w = water(&a);
    assert_eq!(w.history_s, 1204);
    assert_eq!(w.fault_input_s, 28.);
    assert_eq!(w.ports[0].wettings, 2);
    assert_eq!(w.ports[0].film_s, 0.);
    assert!(!w.interior.wet && w.water_l == 0. && w.ports[0].residue_g > 0.005);
    let soak = json!([{"seconds":3600,"seam_depth_m":0.14}]);
    let a = history(json!({"history":soak,"coating":"bare"}));
    let w = water(&a);
    assert_eq!(w.water_l, 6.);
    assert!((w.ports[0].exposure_index - 1.).abs() < 1e-10);
    let a = history(json!({"history":soak,"coating":"intact","temperature_c":30.}));
    assert!((water(&a).ports[0].exposure_index - 0.04).abs() < 1e-10);
}

#[test]
fn invalid_profiles_and_unbounded_histories_are_rejected() {
    for (k, v) in [
        ("version", json!(2)),
        ("fluid", json!("acid")),
        ("temperature_c", json!(60)),
        ("coating", json!("unknown")),
        ("density_kg_m3", json!(0.)),
        ("breach_limit_ns", json!(-1.)),
        ("history", json!([{"seconds":86401}])),
        ("history", json!([{"seconds":1,"seam_depth_m":-1.}])),
    ] {
        let mut p = preset();
        p["water"][k] = v;
        assert!(DamageConfig::from_json(&p.to_string()).is_err());
    }
}

#[test]
fn library_flags_unsupported_assemblies_without_loading_the_pod() {
    let materials = MaterialRegistry::default();
    for (world, robot) in [
        (WorldConfig::forest(12345), Robot::default()),
        (
            WorldConfig::default(),
            Robot::load(MK1, &materials).unwrap(),
        ),
    ] {
        let mut cfg = preset();
        cfg["water"]["history"] = json!([{"seconds":30,"seam_depth_m":0.2}]);
        let mut app = headless_app_with_damage(
            world,
            materials.clone(),
            robot,
            DamageConfig::from_json(&cfg.to_string()).unwrap(),
        );
        app.update();
        assert!(!water(&app).valid);
        assert_eq!((water(&app).water_l, water(&app).history_s), (0., 0));
    }
}

#[test]
fn crossing_with_frame_enabled_never_treats_water_as_a_fracture() {
    let mut cfg = preset();
    let bend: Value = serde_json::from_str(include_str!("../assets/damage/b05-roll.json")).unwrap();
    cfg["frame"] = bend["frame"].clone();
    let mut app = setup(cfg);
    let dry = app.world().resource::<Robot>().hull_inertia.unwrap();
    go(&mut app, 1920);
    let damage = app.world().resource::<DamageState>();
    let frame = damage.frame.as_ref().unwrap();
    assert!(water(&app).peak_water_l > 0.);
    assert!(frame.valid() && frame.first_yield.is_none() && !frame.pending());
    assert!(damage.transitions().is_empty());
    reset(&mut app);
    let restored = app.world().resource::<Robot>().hull_inertia.unwrap();
    assert_eq!(dry, restored);
}
