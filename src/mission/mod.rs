//! Opt-in evaluator for the combined MK1 rollover and ford crossing.
mod aging;
pub mod log;
mod run;

use crate::{
    agent::TIME_LIMIT,
    damage::{DamageConfig, DamageState},
    plugins::{
        robot::{DriveInput, Rover, Wheel},
        sensors::{ImuReading, LidarScan},
    },
    robotics::Robot,
    sim_state::SimControl,
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::Velocity;
pub use run::{Choice, Trial};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

pub const ID: &str = "forest_recovery_v1";
pub const GOAL_XZ: Vec2 = crate::agent::GOAL_XZ;
pub const RADIUS_M: f32 = crate::agent::RADIUS_M;
pub const DECISION_TICK: u64 = 360;
const TARGET_M: f32 = 10.;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub version: u32,
    /// Ignition-off seconds at the dry north bank, independent of playback.
    pub age_s: u32,
}

// A fixture in the nominal device frame removes chassis motion from the
// alignment check. Intersect the actual boresight with its calibration plane.
fn target(nominal: Transform, actual: Transform) -> [f32; 2] {
    if nominal == actual {
        return [0.; 2];
    }
    let relative = nominal.rotation.inverse();
    let eye = relative * (actual.translation - nominal.translation);
    let dir = relative * *actual.forward();
    let hit = eye + dir * ((-TARGET_M - eye.z) / dir.z);
    [hit.x * 1000., hit.y * 1000.]
}
#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct Alignment {
    pub camera_xy_mm: [f32; 2],
    pub lidar_xy_mm: [f32; 2],
    pub left_front_shift_mm: [f32; 3],
}
impl Alignment {
    fn read(d: &DamageState, r: &Robot) -> Self {
        let mount = d.frame.as_ref().unwrap().anchor(r, 0);
        Self {
            camera_xy_mm: target(r.camera, d.camera(r)),
            lidar_xy_mm: target(r.lidar, d.lidar(r)),
            left_front_shift_mm: ((mount.translation - r.anchors[0]) * 1000.).to_array(),
        }
    }
}

#[derive(Debug, Clone, Serialize, PartialEq)]
struct CommandsAt {
    first_tick: u64,
    last_tick: u64,
    throttle: f32,
    turn: f32,
}
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct Condition {
    pub tick: u64,
    pub retained_l: f64,
    pub seam_wet_s: f64,
    pub housing_exposure: f64,
    pub connector_exposure: f64,
    pub seam_exposure: f64,
    pub film_s: f64,
    pub sealed: bool,
    pub energy_wh: f64,
    pub drive_online: [bool; 2],
    pub temperatures_c: [f64; 4],
}
impl Condition {
    fn read(tick: u64, d: &DamageState) -> Self {
        let w = d.water.as_ref().unwrap();
        let p = d.power.as_ref().unwrap();
        Self {
            tick,
            retained_l: w.water_l,
            seam_wet_s: w.ports[0].wet_s,
            housing_exposure: w.interior.exposure_index,
            connector_exposure: w.ports[2].exposure_index,
            seam_exposure: w.ports[0].exposure_index,
            film_s: w.ports[2].film_s,
            sealed: !w.seal_breached,
            energy_wh: p.used_wh,
            drive_online: p.drive_online,
            temperatures_c: d
                .endurance
                .as_ref()
                .unwrap()
                .wheels
                .each_ref()
                .map(|w| w.motor.temperature_c),
        }
    }
}

/// This evaluator owns one bounded episode, independent of the MCP task.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct Mission {
    pub tick: u64,
    pub goal_m: f32,
    pub distance_m: f32,
    pub closest_m: f32,
    pub ford_entry: Option<u64>,
    pub ford_exit: Option<u64>,
    pub reached: bool,
    pub aged_s: u32,
    pub extra_damage: u32,
    pub energy_wh: f64,
    pub initial: Alignment,
    pub alignment: Alignment,
    pub decision: Option<Condition>,
    pub before_hold: Option<Condition>,
    pub after_hold: Option<Condition>,
    pub latest: Option<Condition>,
    pub approach_tick: Option<u64>,
    pub approach_sha256: Option<String>,
    pub drift_deg: Option<f32>,
    pub cross_track_m: Option<f32>,
    pub xz_m: [f32; 2],
    pub timeline: log::Timeline,
    controls: Vec<CommandsAt>,
    #[serde(skip)]
    approach: Option<(Vec2, Vec2)>,
}
impl Mission {
    pub(crate) fn start(d: &DamageState, r: &Robot, pose: &Transform) -> Self {
        let initial = Alignment::read(d, r);
        let xz = pose.translation.xz();
        let goal_m = GOAL_XZ.distance(xz);
        Self {
            tick: 0,
            goal_m,
            distance_m: 0.,
            closest_m: goal_m,
            ford_entry: None,
            ford_exit: None,
            reached: false,
            aged_s: 0,
            extra_damage: 0,
            energy_wh: 0.,
            initial,
            alignment: initial,
            decision: None,
            before_hold: None,
            after_hold: None,
            latest: None,
            approach: None,
            approach_tick: None,
            approach_sha256: None,
            drift_deg: None,
            cross_track_m: None,
            xz_m: xz.to_array(),
            timeline: default(),
            controls: Vec::new(),
        }
    }
    pub fn finished(&self) -> bool {
        self.reached || self.tick == TIME_LIMIT
    }
    pub fn score(&self) -> Value {
        json!({
            "destination_reached": self.reached,
            "additional_damage": self.extra_damage,
            "energy_wh": self.energy_wh,
        })
    }
    pub fn report(&self) -> Value {
        json!({
            "id": ID,
            "goal_xz_m": GOAL_XZ.to_array(),
            "radius_m": RADIUS_M,
            "time_limit": TIME_LIMIT,
            "target": {
                "distance_m": TARGET_M,
                "frame": "Nominal device, X right Y up. Boresight offset on plane perpendicular to -Z."
            },
            "decision_tick": DECISION_TICK,
            "state": self,
            "score": self.score(),
            "complete_history": self.timeline.complete()
        })
    }
    pub(crate) fn bytes(&self) -> usize {
        size_of::<Self>()
            + self.controls.capacity() * size_of::<CommandsAt>()
            + self.timeline.bytes()
            + self.approach_sha256.as_ref().map_or(0, String::capacity)
    }
    fn command(&mut self, input: &DriveInput) {
        if let Some(last) = self.controls.last_mut()
            && (last.throttle, last.turn) == (input.throttle, input.turn)
        {
            last.last_tick = self.tick;
        } else {
            self.controls.push(CommandsAt {
                first_tick: self.tick,
                last_tick: self.tick,
                throttle: input.throttle,
                turn: input.turn,
            });
        }
    }
}

fn body(pose: &Transform, v: &Velocity) -> Value {
    json!([
        pose.translation.to_array(),
        pose.rotation.to_array(),
        v.linear.to_array(),
        v.angular.to_array()
    ])
}

/// Compare the physical approach across fluid profiles, excluding the liquid
/// identity itself. Stable wheel slots keep entity allocation out of the digest.
fn fingerprint(
    d: &DamageState,
    r: &Robot,
    hull: (&Transform, &Velocity),
    wheels: &Query<(&Wheel, &Transform, &Velocity)>,
    condition: &Condition,
) -> String {
    let mut bodies = [const { Value::Null }; 4];
    for (w, t, v) in wheels {
        bodies[w.slot()] = body(t, v);
    }
    let key = json!({
        "wheels": bodies,
        "hull": body(hull.0, hull.1),
        "frame": d.frame.as_ref().unwrap().report(r),
        "condition": condition,
        "power": d.power,
        "endurance": d.endurance,
        "events": d.events(),
    });
    crate::files::sha256(&serde_json::to_vec(&key).unwrap())
}

pub(crate) fn evaluate(
    clock: Res<SimControl>,
    cfg: Res<DamageConfig>,
    robot: Res<Robot>,
    mut damage: ResMut<DamageState>,
    hull: Single<(&Transform, &Velocity), With<Rover>>,
    wheels: Query<(&Wheel, &Transform, &Velocity)>,
    readings: (Res<DriveInput>, Res<LidarScan>, Res<ImuReading>),
) {
    let Some(mut m) = damage.mission.take() else {
        return;
    };
    if m.finished() || m.tick == clock.tick {
        damage.mission = Some(m);
        return;
    }
    let (input, scan, imu) = readings;
    let t = clock.tick;
    let pose = hull.0;
    let xz = pose.translation.xz();
    m.tick = t;
    m.command(&input);
    m.timeline.record(t, &damage, &scan, &imu);
    m.extra_damage = m.timeline.extra_damage();
    m.goal_m = xz.distance(GOAL_XZ);
    m.closest_m = m.closest_m.min(m.goal_m);
    m.reached = m.goal_m <= RADIUS_M;
    if !cfg.has_drop() || t > DECISION_TICK {
        m.distance_m += xz.distance(Vec2::from_array(m.xz_m));
    }
    m.xz_m = xz.to_array();
    m.alignment = Alignment::read(&damage, &robot);
    let mut sample = Condition::read(t, &damage);
    if t == DECISION_TICK {
        m.decision = Some(sample.clone());
    }
    let water = damage.water.as_ref().unwrap();
    if water.ports[0].wet {
        m.ford_entry.get_or_insert(t);
    }
    if let Some(dir) = pose.forward().xz().try_normalize() {
        // Establish a straight-line reference four metres before the bank.
        if m.approach.is_none() && xz.y <= -35. && m.ford_entry.is_none() {
            m.approach = Some((xz, dir));
            m.approach_tick = Some(t);
            m.approach_sha256 = Some(fingerprint(&damage, &robot, *hull, &wheels, &sample));
        }
        if let Some((origin, initial)) = m.approach {
            let right = Vec2::new(-initial.y, initial.x);
            m.drift_deg = Some(dir.dot(right).atan2(dir.dot(initial)).to_degrees());
            m.cross_track_m = Some((xz - origin).dot(right));
        }
    }
    // Only the north bank qualifies. Backing out through the near bank
    // cannot trigger a hold. Power protection observes drying next tick.
    if m.ford_entry.is_some()
        && m.ford_exit.is_none()
        && xz.y <= -46.
        && water.valid
        && water.ports.iter().all(|p| !p.wet)
    {
        m.ford_exit = Some(t);
        m.before_hold = Some(sample.clone());
        let age = cfg.mission().unwrap().age_s;
        if age > 0 {
            aging::park(&mut damage, &cfg, age);
            sample = Condition::read(t, &damage);
            m.aged_s = age;
            m.timeline.park(t, age);
        }
        m.after_hold = Some(sample.clone());
    }
    m.energy_wh = sample.energy_wh;
    m.latest = Some(sample);
    damage.mission = Some(m);
}
