//! Versioned V09 replay. The two impulse samples are observations of the
//! completed fixed step. They are never used as prescribed static forces.
use super::analysis;
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState, FrameSample, frame_samples},
    frame::beam::Beam,
    headless_app_with_damage,
    materials::{self, MaterialId, MaterialRegistry},
    plugins::robot::{DriveInput, Rover},
    robotics::{self, MK1, Robot},
    sim_state::{HZ, SimControl},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const PRESET: &str = include_str!("../../assets/damage/b05-roll.json");
const SEED: u64 = 12345;
pub const REST: u64 = 360;
pub const END: u64 = 840;
const THROTTLE: f32 = 0.65;
const ALLOY: MaterialId = MaterialId::Aluminum6061T6;

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Package {
    pub sha256: String,
    pub payload: Payload,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Payload {
    pub manifest: Value,
    pub b05: Value,
    pub poses: Vec<Pose>,
    pub history: Vec<FrameSample>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    pub tick: u64,
    pub position_m: [f32; 3],
    pub rotation_xyzw: [f32; 4],
}

impl Package {
    pub fn bytes(&self) -> Result<Vec<u8>, String> {
        let mut bytes = serde_json::to_vec(self).map_err(|e| e.to_string())?;
        bytes.push(b'\n');
        Ok(bytes)
    }
}

impl Payload {
    pub fn digest(&self) -> Result<String, String> {
        let bytes = serde_json::to_vec(self).map_err(|e| e.to_string())?;
        Ok(rusty_engine::files::sha256(&bytes))
    }
}

pub fn rail() -> Beam {
    Beam::rail(ALLOY, 0.003).expect("B05 benchmark section")
}

fn manifest(registry: &MaterialRegistry, robot: &Robot) -> Result<Value, String> {
    let (definition, glb) = robot.source_hashes().ok_or("missing MK1 source hashes")?;
    let [center, _] = robot.frame_centers().ok_or("missing verified MK1 rails")?;
    let geometry = rail();
    let pin = center - Vec3::Z * (geometry.span_m * 0.5) as f32;
    let frame = json!({
        "member":"Frame_Left","center_in_chassis_m":center.to_array(),
        "station_zero_in_chassis_m":pin.to_array(),
        "axis":"+Z rearward from front pin","positive_transverse":"+Y chassis up",
        "world":"right handed, Y up, initial heading -Z before the drop rotation",
        "pose":"chassis origin in world and active quaternion XYZW after each completed tick",
        "supports":[{"s_m":0.0,"type":"pin"},{"s_m":geometry.span_m,"type":"roller"}],
        "conditions":"both transverse displacements fixed, both rotations free, axial motion excluded",
        "section":"constant hollow square, sharp corners","beam":geometry,
        "law":"small displacement, linear elastic bending. Reject onset of yield",
        "source":"src/frame/beam.rs B05 synthetic room temperature constants",
        "density_kg_m3":registry.solid_density(ALLOY).ok_or("missing reference density")?,
        "density_source":materials::REFERENCE_FILE,
    });
    let replay = json!({
        "world":"forest","world_version":WorldConfig::forest(SEED).version,"seed":SEED,
        "robot":robot.id(),"robot_schema":robotics::SCHEMA_VERSION,
        "definition_sha256":definition,"glb_sha256":glb,"rig_sha256":robot.rig_sha256(),
        "material_schema":materials::SCHEMA_VERSION,"materials_sha256":registry.sha256(),
        "preset":serde_json::from_str::<Value>(PRESET).map_err(|e|e.to_string())?,
        "controls":[{"first_tick":1,"last_tick":REST,"throttle":0.0,"turn":0.0},
            {"first_tick":REST+1,"last_tick":END,"throttle":THROTTLE,"turn":0.0}],
        "tick_hz":HZ,"substeps_per_tick":2,"sample_interval_s":0.5/f64::from(HZ),
        "time":"sample end = (2*(tick-1)+substep)*sample_interval_s, ticks and passes start at 1",
        "wheel_order":["FL","FR","RL","RR"],"contact_order":["chassis","FL","FR","RL","RR"],
        "impulses":"world XYZ. wheel_vertical_ns estimates signed Y at the chassis, wheel_normal_ns is a magnitude. contact_ns sums normal magnitudes and contact_vector_ns sums their vectors",
        "identifiers":"b05.events.id joins b05.frame.records.event_id. tick and substep locate the onset in history",
        "limitations":"hinge estimate includes unresolved shear. No time history inside a solve. B05 pulse_ms is assumed",
    });
    Ok(
        json!({"format":"V09-case-v1","evidence":"model comparison only","solver":analysis::settings(),
        "units":{"length":"m","force":"N","moment":"N m","impulse":"N s","time":"s","stress":"Pa","energy":"J","strain":"1","angle":"rad unless marked deg"},
        "frame":frame,"replay":replay}),
    )
}

pub fn export() -> Result<Package, String> {
    let registry = MaterialRegistry::default();
    let robot = Robot::load(MK1, &registry)?;
    let manifest = manifest(&registry, &robot)?;
    let mut app = headless_app_with_damage(
        WorldConfig::forest(SEED),
        registry,
        robot,
        DamageConfig::from_json(PRESET)?,
    );
    let mut chassis = app.world_mut().query_filtered::<&Transform, With<Rover>>();
    let mut history = Vec::with_capacity(2 * END as usize);
    let mut poses = Vec::with_capacity(END as usize);
    for tick in 1..=END {
        if tick == REST + 1 {
            app.world_mut().resource_mut::<DriveInput>().throttle = THROTTLE;
        }
        app.update();
        let w = app.world();
        let pose = chassis.single(w).map_err(|e| e.to_string())?;
        if w.resource::<SimControl>().tick != tick
            || !pose.translation.is_finite()
            || !pose.rotation.is_normalized()
        {
            return Err(format!("invalid frame or clock at tick {tick}"));
        }
        poses.push(Pose {
            tick,
            position_m: pose.translation.to_array(),
            rotation_xyzw: pose.rotation.to_array(),
        });
        history.extend(
            frame_samples(w).ok_or_else(|| format!("incomplete B05 load path at tick {tick}"))?,
        );
    }
    let w = app.world();
    let b05 = w.resource::<DamageState>().report(
        w.resource(),
        w.resource(),
        w.resource(),
        w.resource(),
        END,
    );
    let payload = Payload {
        manifest,
        history,
        b05,
        poses,
    };
    payload.check()?;
    Ok(Package {
        sha256: payload.digest()?,
        payload,
    })
}

impl Payload {
    fn check(&self) -> Result<(), String> {
        let b = &self.b05;
        let r = &self.manifest["replay"];
        if self.history.len() != END as usize * 2
            || self.poses.len() != END as usize
            || b["tick"] != END
            || b["tick_hz"] != HZ
            || b["substeps"] != 2
            || b["events_evicted"] != 0
            || b["frame"]["records_evicted"] != 0
            || b["frame"]["valid"] != true
            || b["frame"]["rail"] != self.manifest["frame"]["beam"]
            || b["robot_source"]["definition_sha256"] != r["definition_sha256"]
            || b["robot_source"]["glb_sha256"] != r["glb_sha256"]
            || [
                "seed",
                "world",
                "world_version",
                "robot",
                "materials_sha256",
            ]
            .iter()
            .any(|k| b[*k] != r[*k])
            || b["settings"]["frame"] != json!(DamageConfig::from_json(PRESET)?.frame())
        {
            return Err("incomplete or incompatible B05 replay".into());
        }
        for (i, pose) in self.poses.iter().enumerate() {
            if pose.tick != i as u64 + 1
                || !Vec3::from_array(pose.position_m).is_finite()
                || !Quat::from_array(pose.rotation_xyzw).is_normalized()
            {
                return Err("invalid chassis pose sequence".into());
            }
            for (j, s) in self.history[2 * i..2 * i + 2].iter().enumerate() {
                if !s
                    .wheel_vertical_ns
                    .iter()
                    .chain(s.contact_vector_ns.iter().flatten())
                    .all(|v| v.is_finite())
                    || s.tick != pose.tick
                    || s.substep != j as u8 + 1
                    || s.contact_ns
                        .iter()
                        .chain(&s.wheel_normal_ns)
                        .any(|v| !v.is_finite() || *v < 0.)
                {
                    return Err("invalid impulse history".into());
                }
            }
        }
        Ok(())
    }
}

// Validate the model using the local reference assets. Solving an existing
// package does not step the world. A fresh replay is reserved for verify.
pub fn decode(data: &[u8]) -> Result<Package, String> {
    let case: Package = serde_json::from_slice(data).map_err(|e| e.to_string())?;
    if case.sha256 != case.payload.digest()? {
        return Err("V09 case digest mismatch".into());
    }
    let registry = MaterialRegistry::default();
    if case.payload.manifest != manifest(&registry, &Robot::load(MK1, &registry)?)? {
        return Err("incompatible V09 case schema, inputs or solver settings".into());
    }
    case.payload.check()?;
    Ok(case)
}
