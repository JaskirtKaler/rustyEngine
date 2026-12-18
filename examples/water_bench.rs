//! C06. Write fixed exposure histories and matched, fully simulated MK1
//! forest crossings to stdout. Run with --no-default-features.
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    degradation::{Stage, WaterState, fluid::WaterKind},
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::robot::{DriveInput, DriveTelemetry, Rover},
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::fmt::Write;

const SEED: u64 = 12345;
const TICKS: u64 = 1920;
const PRESET: &str = include_str!("../assets/damage/c06-seawater.json");

fn setup(materials: &MaterialRegistry, robot: &Robot, settings: &Value) -> Result<App, String> {
    let config = DamageConfig::from_json(&settings.to_string())?;
    let app = headless_app_with_damage(
        WorldConfig::forest(SEED),
        materials.clone(),
        robot.clone(),
        config,
    );
    if app.world().resource::<SimControl>().tick != 0 {
        return Err("history advanced the driving clock".into());
    }
    Ok(app)
}

fn sample(world: &World) -> Result<&WaterState, String> {
    world
        .resource::<DamageState>()
        .water
        .as_deref()
        .ok_or_else(|| "missing C06 state".into())
}

// Use a common set of readings for both experiments. The static history
// has no solved contacts or wheel loads, so only drives report those.
fn readings(w: &WaterState) -> Value {
    json!({
        "valid": w.valid, "fluid": w.fluid,
        "wettings": w.ports.each_ref().map(|p| p.wettings),
        "wet_s": w.ports.each_ref().map(|p| p.wet_s),
        "residue_g": w.ports.each_ref().map(|p| p.residue_g),
        "exposure_index": w.ports.each_ref().map(|p| p.exposure_index),
        "interior_wet_s": w.interior.wet_s, "interior_residue_g": w.interior.residue_g,
        "interior_exposure_index": w.interior.exposure_index,
        "ingress_l": w.ingress_l, "peak_water_l": w.peak_water_l,
        "drained_l": w.drained_l, "evaporated_l": w.evaporated_l,
        "water_l": w.water_l, "water_kg": w.water_kg,
        "fault_input": w.fault_input, "fault_input_s": w.fault_input_s
    })
}

fn drive(materials: &MaterialRegistry, robot: &Robot, settings: &Value) -> Result<Value, String> {
    let mut app = setup(materials, robot, settings)?;
    let mut chassis = app
        .world_mut()
        .query_filtered::<(&Transform, &DriveTelemetry), With<Rover>>();
    let start = chassis
        .single(app.world())
        .map_err(|e| e.to_string())?
        .0
        .translation;
    *app.world_mut().resource_mut::<DriveInput>() = DriveInput {
        throttle: 1.,
        turn: 0.,
    };

    let mut entry = None;
    let mut exit = None;
    let mut wet_ticks = 0_u64;
    let mut sum_support = 0_f64;
    let mut peak_support = 0_f32;
    let mut peak_depth = 0_f32;
    let mut peak_lift = 0_f32;
    let mut peak_drag = 0_f32;
    let mut peak_displaced = 0_f32;
    let mut peak_free_flood = 0_f32;
    let mut first_fault = None;
    for tick in 1..=TICKS {
        app.update();
        let world = app.world();
        let (pose, telemetry) = chassis.single(world).map_err(|e| e.to_string())?;
        let w = sample(world)?;
        if world.resource::<SimControl>().tick != tick
            || w.drive_ticks != tick
            || !pose.translation.is_finite()
            || !pose.rotation.is_finite()
            || !telemetry.forward_speed.is_finite()
            || !w.wheel_support_n.is_finite()
            || !w.lift_n.is_finite()
            || !w.drag_n.is_finite()
            || !w.displaced_l.is_finite()
        {
            return Err(format!("invalid crossing at tick {tick}"));
        }
        if w.fault_input {
            first_fault.get_or_insert(tick);
        }
        peak_lift = peak_lift.max(w.lift_n);
        peak_drag = peak_drag.max(w.drag_n);
        peak_displaced = peak_displaced.max(w.displaced_l);
        peak_free_flood = peak_free_flood.max(w.free_flood_l);
        let seam = &w.ports[0];
        if seam.wet {
            entry.get_or_insert(tick);
            exit = None;
            wet_ticks += 1;
            sum_support += f64::from(w.wheel_support_n);
            peak_support = peak_support.max(w.wheel_support_n);
            peak_depth = peak_depth.max(seam.depth_m);
        } else if entry.is_some() && exit.is_none() {
            // First dry sample after the final wet interval.
            exit = Some(
                json!({"tick": tick, "position_m": pose.translation.to_array(),
                "water_l": w.water_l, "speed_mps": telemetry.forward_speed}),
            );
        }
    }
    let world = app.world();
    let (pose, telemetry) = chassis.single(world).map_err(|e| e.to_string())?;
    let mean_support = (wet_ticks > 0).then(|| sum_support / wet_ticks as f64);
    Ok(json!({
        "settings": settings["water"], "result": readings(sample(world)?),
        "entry_tick": entry, "exit": exit, "first_fault_tick": first_fault,
        "immersion_ticks": wet_ticks, "peak_seam_depth_m": peak_depth,
        "mean_wet_support_n": mean_support, "peak_wet_support_n": (wet_ticks > 0).then_some(peak_support),
        "peak_lift_n": peak_lift, "peak_drag_n": peak_drag, "peak_displaced_l": peak_displaced,
        "peak_free_flood_l": peak_free_flood,
        "start_position_m": start.to_array(), "end_position_m": pose.translation.to_array(),
        "displacement_m": (pose.translation - start).to_array(), "end_speed_mps": telemetry.forward_speed
    }))
}

fn main() -> Result<(), String> {
    use WaterKind::{Brackish, Freshwater, Seawater};
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials)?;
    let base: Value = serde_json::from_str(PRESET).map_err(|e| e.to_string())?;
    let mut runs = Vec::new();
    let mut fixtures = Vec::new();
    let wet = Stage {
        seconds: 2,
        seam_depth_m: Some(0.05),
    };
    let dry = Stage {
        seconds: 20,
        seam_depth_m: None,
    };
    let mut fixture = |name: &str, settings: &Value, history: &[Stage]| -> Result<(), String> {
        let mut input = settings.clone();
        input["water"]["history"] = json!(history);
        let app = setup(&materials, &robot, &input)?;
        let w = sample(app.world())?;
        if w.history_s != history.iter().map(|s| s.seconds).sum::<u32>() || w.drive_ticks != 0 {
            return Err(format!("history duration mismatch for {name}"));
        }
        fixtures.push(json!({
            "case": name, "settings": input["water"],
            "duration_s": w.history_s, "result": readings(w)
        }));
        Ok(())
    };

    // Cross the two density levels with both chemistries on the breached
    // assembly. Keep the power, connector protection and coating fixed.
    for (fluid, breached, density) in [
        (Freshwater, false, None),
        (Freshwater, true, None),
        (Seawater, false, None),
        (Seawater, true, None),
        (Brackish, false, None),
        (Brackish, true, None),
        (Seawater, true, Some(1000.)),
        (Freshwater, true, Some(1025.)),
    ] {
        let mut settings = base.clone();
        let water = settings["water"]
            .as_object_mut()
            .ok_or("missing water preset")?;
        water.remove("breach_limit_ns");
        water.remove("history");
        water.remove("density_kg_m3");
        if let Some(kg_m3) = density {
            water.insert("density_kg_m3".into(), json!(kg_m3));
        }
        water.insert("fluid".into(), json!(fluid));
        water.insert("seal_breached".into(), json!(breached));
        water.insert("connector_protected".into(), json!(false));
        water.insert("powered".into(), json!(true));
        runs.push(drive(&materials, &robot, &settings)?);
        fixture("fixed_depth", &settings, &[wet])?;
        if fluid == Seawater && breached && density.is_none() {
            fixture("dry_control", &settings, &[Stage { seconds: 2, ..dry }])?;
            fixture("brief_dip", &settings, &[Stage { seconds: 1, ..wet }, dry])?;
            fixture("wet_dry_cycles", &settings, &[wet, dry, wet, dry, wet, dry])?;
            fixture(
                "prolonged_soak",
                &settings,
                &[Stage {
                    seconds: 3600,
                    ..wet
                }],
            )?;
            settings["water"]["connector_protected"] = true.into();
            fixture("protected", &settings, &[wet])?;
            settings["water"]["connector_protected"] = false.into();
            settings["water"]["powered"] = false.into();
            fixture("unpowered", &settings, &[wet])?;
        }
    }

    let (definition, model) = robot.source_hashes().ok_or("missing MK1 hashes")?;
    let mut preset_hash = String::with_capacity(64);
    for byte in Sha256::digest(PRESET.as_bytes()) {
        write!(preset_hash, "{byte:02x}").unwrap();
    }
    let output = json!({
        "version": 1, "experiment": "C06 synthetic water exposure, uncalibrated",
        "world": "forest", "seed": SEED, "world_version": WorldConfig::forest(SEED).version,
        "robot": robot.id(), "dry_mass_kg": robot.mass(), "definition_sha256": definition,
        "glb_sha256": model, "rig_sha256": robot.rig_sha256(), "materials_sha256": materials.sha256(),
        "base_preset": base, "base_preset_sha256": preset_hash,
        "port_order": ["seam", "membrane_vent", "connector"],
        "drive_protocol": {"tick_hz": HZ, "ticks": TICKS, "throttle": 1, "turn": 0,
            "support": "Sum over attached wheels on ticks with immersed seam, final substep",
            "exit": "First dry tick after the final seam immersion"},
        "fixture_protocol": "Declared upright history at tick zero, 1 s samples, fixed pose, null depth denotes dry",
        "runs": runs, "fixtures": fixtures
    });
    println!(
        "{}",
        serde_json::to_string_pretty(&output).map_err(|e| e.to_string())?
    );
    Ok(())
}
