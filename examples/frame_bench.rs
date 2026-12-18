//! B05 equal-load bench and paired MK1 forest runs. Write JSON to stdout.
//! cargo run --locked --no-default-features --example frame_bench > target/b05.json
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, Object},
    frame::beam::{Beam, Bend},
    headless_app_with_damage,
    materials::{MaterialId, MaterialRegistry},
    plugins::robot::{DriveInput, DriveTelemetry, Rover},
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde_json::{Value, json};

const SEED: u64 = 12345;
const ROLLOVER: &str = include_str!("../assets/damage/b05-roll.json");

// Predeclared B05 route criterion. Keep the chassis within acos(0.8) of
// upright throughout the powered segment, gain 4 m along the heading at
// throttle onset, and still travel forwards at 0.5 m/s or more at the end.
const NEUTRAL: u64 = 360;
const POWERED: u64 = 480;
const THROTTLE: f32 = 0.65;
const MIN_UP: f32 = 0.80;
const MIN_PROGRESS: f32 = 4.;
const MIN_SPEED: f32 = 0.50;

fn bench(beam: &Beam, density: f32) -> Result<Value, String> {
    let center = beam.span_m * 0.5;
    let mut loads = Vec::new();
    for force in [2000., 4400.] {
        // Each load starts with a fresh tube, then unloads fully.
        let mut bend = Bend::default();
        let loaded = beam
            .load(&mut bend, center, force)
            .map_err(|e| e.to_string())?;
        let unloaded = beam
            .load(&mut bend, center, 0.)
            .map_err(|e| e.to_string())?;
        loads.push(
            json!({"force_n":force,"response":loaded,"after_unload_m":unloaded.deflection_m}),
        );
    }
    let exact = beam.elastic_m(center, 2000., center);
    let mut refinement = Vec::new();
    for divisions in [8, 16, 32, 64, 128] {
        let numerical = beam
            .numerical_m(center, 2000., center, divisions)
            .map_err(|e| e.to_string())?;
        refinement.push(json!({"cells":divisions,"deflection_m":numerical,"relative_error":(numerical/exact-1.).abs()}));
    }
    Ok(json!({
        "beam":beam,"density_kg_m3":density,"single_rail_kg":f64::from(density)*beam.area_m2*beam.span_m,
        "midspan":loads,"refinement_at_2000_n":refinement,
    }))
}

fn heading(pose: &Transform) -> Vec2 {
    pose.forward().xz().normalize_or_zero()
}

fn trial(
    preset: &Value,
    materials: &MaterialRegistry,
    robot: &Robot,
    beam: &Beam,
    wall_mm: u8,
    rigid: bool,
) -> Result<Value, String> {
    let mut settings = preset.clone();
    settings["frame"]["wall_mm"] = wall_mm.into();
    settings["frame"]["material"] = json!(beam.material);
    settings["frame"]["rigid_control"] = rigid.into();
    let damage = DamageConfig::from_json(&settings.to_string())?;
    let mut app = headless_app_with_damage(
        WorldConfig::forest(SEED),
        materials.clone(),
        robot.clone(),
        damage,
    );
    let mut chassis = app
        .world_mut()
        .query_filtered::<(&Transform, &DriveTelemetry), With<Rover>>();
    let mut min_up = 1_f32;
    let mut landing_up = 1_f32;
    let mut start = Transform::IDENTITY;
    let mut halfway = Transform::IDENTITY;
    for tick in 1..=NEUTRAL + POWERED {
        if tick == NEUTRAL + 1 {
            app.world_mut().resource_mut::<DriveInput>().throttle = THROTTLE;
        }
        app.update();
        let w = app.world();
        if w.resource::<SimControl>().tick != tick {
            return Err(format!("tick mismatch at {tick}"));
        }
        let (pose, telemetry) = chassis.single(w).map_err(|e| e.to_string())?;
        if !pose.translation.is_finite()
            || !pose.rotation.is_finite()
            || !telemetry.forward_speed.is_finite()
        {
            return Err(format!("unstable assembly at tick {tick}"));
        }
        if tick <= NEUTRAL {
            landing_up = landing_up.min(pose.up().y);
            if tick == NEUTRAL {
                start = *pose;
            }
        } else {
            min_up = min_up.min(pose.up().y);
            if tick == NEUTRAL + POWERED / 2 {
                halfway = *pose;
            }
        }
    }

    let w = app.world();
    let (pose, telemetry) = chassis.single(w).map_err(|e| e.to_string())?;
    let forward = heading(&start);
    let right = Vec2::new(-forward.y, forward.x);
    let displacement = (pose.translation - start.translation).xz();
    let progress = displacement.dot(forward);
    let drift_deg = |p: &Transform| {
        let dir = heading(p);
        dir.dot(right).atan2(dir.dot(forward)).to_degrees()
    };
    // The midpoint is an extra diagnostic to distinguish steering drift
    // from the effect of any later collisions. It never scores the trial.
    let midway = (halfway.translation - start.translation).xz();

    // Read the actual recomputed assembly mass properties.
    let selected = w.resource::<Robot>();
    let inertia = selected
        .hull_inertia
        .ok_or("expected computed hull inertia")?;
    let state = w.resource::<DamageState>();
    let frame = state.frame.as_ref().ok_or("frame not enabled")?;
    let report = frame.report(selected);
    let rejected: Vec<_> = report["records"]
        .as_array()
        .ok_or("missing frame history")?
        .iter()
        .filter(|r| !r["rejection"].is_null())
        .map(|r| json!({"tick":r["tick"],"part":r["part"],"reason":r["rejection"]}))
        .collect();
    let complete = report["records_evicted"] == 0 && !frame.pending();
    let valid = frame.valid() && complete;
    let drivable = valid.then_some(
        min_up >= MIN_UP && progress >= MIN_PROGRESS && telemetry.forward_speed >= MIN_SPEED,
    );
    let obstacle=state.events().iter().find(|e|e.tick>NEUTRAL && matches!(e.other,Object::Obstacle{..}))
        .map(|e|json!({"tick":e.tick,"material":e.material,"other":e.other,"part":e.part,"contact_ns":e.normal_impulse_ns}));
    let peak_contact = state
        .events()
        .iter()
        .max_by(|a, b| a.normal_impulse_ns.total_cmp(&b.normal_impulse_ns));
    let axle_offsets = [-0.54, 0.54].map(|z| [frame.offset_m(0, z), frame.offset_m(1, z)]);
    let peak = frame.peak.map(|load| {
        let hit = state.events().iter().find(|e| e.id == load.event_id);
        json!({"part":load.part,"side":load.side,"tick":load.tick,"force_n":load.force_n,
            "transferred_ns":load.impulse_ns,"contact_ns":hit.map(|e|e.normal_impulse_ns),
            "stress_pa":load.stress_pa,"deflection_m":load.deflection_m})
    });
    Ok(json!({
        "material":beam.material,"wall_mm":wall_mm,"rigid_control":rigid,
        "valid":valid,"rejected":rejected,"history_complete":complete,
        "assembly_kg":selected.mass(),"hull_com_m":inertia.local_center_of_mass.to_array(),
        "hull_principal_inertia_kg_m2":inertia.principal_inertia.to_array(),
        "hull_inertia_rotation_xyzw":inertia.principal_inertia_local_frame.to_array(),
        "peak_contact_ns":peak_contact.map(|e|e.normal_impulse_ns),
        "peak_rail_demand":peak,"first_yield":frame.first_yield,"plastic_work_j":frame.plastic_work_j,
        "residual_angle_rad":[frame.residual_angle_rad(0),frame.residual_angle_rad(1)],
        "axle_offsets_m":axle_offsets,
        "landing_min_up_y":landing_up,
        "drive":{
            "start_position_m":start.translation.to_array(),"end_position_m":pose.translation.to_array(),
            "start_heading_deg":forward.x.atan2(-forward.y).to_degrees(),
            "halfway":{"tick":NEUTRAL+POWERED/2,"heading_change_deg":drift_deg(&halfway),
                "progress_m":midway.dot(forward),"right_drift_m":midway.dot(right)},
            "first_obstacle":obstacle,
            "heading_change_deg":drift_deg(pose),"right_drift_m":displacement.dot(right),
            "progress_m":progress,"min_up_y":min_up,"end_speed_mps":telemetry.forward_speed,
            "drivable":drivable,
        }
    }))
}

fn main() -> Result<(), String> {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials)?;
    let preset: Value = serde_json::from_str(ROLLOVER).map_err(|e| e.to_string())?;
    let mut benches = Vec::new();
    let mut runs = Vec::new();
    for material in [MaterialId::Aluminum6061T6, MaterialId::Steel] {
        let density = materials
            .solid_density(material)
            .ok_or("rail density missing")?;
        for wall in [3, 5] {
            let beam = Beam::rail(material, f64::from(wall) * 0.001).map_err(|e| e.to_string())?;
            benches.push(bench(&beam, density)?);
            for rigid in [false, true] {
                runs.push(trial(&preset, &materials, &robot, &beam, wall, rigid)?);
            }
        }
    }
    let (definition, model) = robot.source_hashes().ok_or("missing MK1 hashes")?;
    let output = json!({
        "version":1,"experiment":"B05 synthetic limits, uncalibrated",
        "seed":SEED,"world":"forest","world_version":WorldConfig::forest(SEED).version,
        "robot":robot.id(),"definition_sha256":definition,"glb_sha256":model,"rig_sha256":robot.rig_sha256(),
        "materials_sha256":materials.sha256(),"base_preset":preset,
        "drive_protocol":{"tick_hz":HZ,"neutral_ticks":NEUTRAL,"powered_ticks":POWERED,
            "throttle":THROTTLE,"turn":0,"positive":"right of heading at throttle onset",
            "min_up_y":MIN_UP,"min_progress_m":MIN_PROGRESS,"min_end_speed_mps":MIN_SPEED},
        "rail_order":["Frame_Left","Frame_Right"],"axle_order":["front","rear"],
        "bench":benches,"runs":runs
    });
    println!(
        "{}",
        serde_json::to_string_pretty(&output).map_err(|e| e.to_string())?
    );
    Ok(())
}
