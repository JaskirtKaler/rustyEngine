//! F07. Accumulate component history only from completed physics ticks.
//! A new mission can carry that history explicitly, never a Rapier handle.
pub mod fatigue;
mod snapshot;
mod thermal;
pub mod wear;

use crate::{
    WorldConfig,
    damage::{DamageConfig, DamageState, substeps::Samples},
    frame::beam::Beam,
    materials::MaterialId,
    plugins::robot::{DriveInput, Rover, Wheel},
    robotics::Robot,
    sim_state::HZ,
    world::Environment,
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::Velocity;
use fatigue::Fatigue;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
pub use snapshot::Snapshot;
pub use thermal::Motor;
use wear::Wear;

const DT: f64 = 1. / HZ as f64;
const PASS_S: f64 = DT / 2.;
const WHEELS: [&str; 4] = ["Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"];
const PARTS: [&str; 6] = [
    "joint_fl",
    "joint_fr",
    "joint_rl",
    "joint_rr",
    "frame_left",
    "frame_right",
];

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnduranceConfig {
    pub version: u32,
    pub ambient_c: f64,
    pub heater_w: f64,
    pub capacity_j_per_k: f64,
    pub cooling_w_per_k: f64,
    /// A synthetic service limit. Values below one accelerate isolation
    /// tests without scaling or otherwise changing the recorded Miner sum.
    pub fatigue_limit: f64,
}

impl Default for EnduranceConfig {
    fn default() -> Self {
        Self {
            version: 1,
            ambient_c: 20.,
            heater_w: 620.,
            capacity_j_per_k: 60.,
            cooling_w_per_k: 8.,
            fatigue_limit: 1.,
        }
    }
}

impl EnduranceConfig {
    pub fn supports(&self, world: &WorldConfig, robot: &Robot) -> bool {
        world.environment == Environment::Forest && robot.frame_centers().is_some()
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("expected endurance.version 1".into());
        }
        if !(-40.0..=50.).contains(&self.ambient_c)
            || !(0.0..=5000.).contains(&self.heater_w)
            || !(1.0..=1e6).contains(&self.capacity_j_per_k)
            || !(0.1..=1000.).contains(&self.cooling_w_per_k)
            || self.heater_w / self.cooling_w_per_k > 200.
            || !(1e-20..=1.).contains(&self.fatigue_limit)
        {
            return Err(
                "invalid F07 ambient, heater, heat capacity, cooling or service limit".into(),
            );
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WheelHistory {
    pub motor: Motor,
    pub wear: Wear,
    pub joint: Fatigue,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Failure {
    pub part_id: String,
    pub tick: u64,
    pub substep: u8,
    pub effective_tick: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnduranceState {
    pub elapsed_ticks: u64,
    pub rest_ticks: u64,
    pub wheels: [WheelHistory; 4],
    pub rails: [Fatigue; 2],
    pub failures: Vec<Failure>,
}

impl Default for EnduranceState {
    fn default() -> Self {
        Self::new(&EnduranceConfig::default())
    }
}

impl EnduranceState {
    pub(crate) fn new(c: &EnduranceConfig) -> Self {
        Self {
            elapsed_ticks: 0,
            rest_ticks: 0,
            wheels: std::array::from_fn(|_| WheelHistory {
                motor: Motor::cold(c.ambient_c),
                ..default()
            }),
            rails: default(),
            failures: Vec::new(),
        }
    }

    /// Advance passive cooling without contact, fatigue, wear or new drive ticks.
    pub(crate) fn cool_parked(&mut self, c: &EnduranceConfig, seconds: u32) {
        for wheel in &mut self.wheels {
            wheel.motor.advance(c, 0., f64::from(seconds));
        }
        let ticks = u64::from(seconds) * u64::from(HZ);
        self.elapsed_ticks += ticks;
        self.rest_ticks += ticks;
    }

    fn sections(&self) -> impl Iterator<Item = &Fatigue> {
        self.wheels
            .iter()
            .map(|w| &w.joint)
            .chain(self.rails.iter())
    }

    pub fn valid(&self) -> bool {
        self.sections().all(|f| f.validate().is_ok())
            && self.wheels.iter().all(|w| w.wear.validate().is_ok())
    }

    pub(crate) fn bytes(&self) -> usize {
        size_of::<Self>()
            + self.sections().map(Fatigue::heap_bytes).sum::<usize>()
            + self.failures.capacity() * size_of::<Failure>()
            + self
                .failures
                .iter()
                .map(|f| f.part_id.capacity())
                .sum::<usize>()
    }

    /// Isolate one motor at a joint service limit, both motors on a side
    /// at its rail limit. All four bodies stay attached and can freewheel.
    pub fn drive_fraction(&self, slot: usize) -> f64 {
        if self
            .failures
            .iter()
            .any(|f| f.part_id == PARTS[slot] || f.part_id == PARTS[4 + slot % 2])
        {
            0.
        } else {
            self.wheels[slot].motor.torque_fraction()
        }
    }

    fn record_limits(&mut self, limit: f64, substep: u8) {
        // Stable ties within a solve follow the declared assembly order.
        for (i, part) in PARTS.iter().enumerate() {
            let section = if i < 4 {
                &self.wheels[i].joint
            } else {
                &self.rails[i - 4]
            };
            if section.damage >= limit && !self.failures.iter().any(|f| f.part_id == *part) {
                self.failures.push(Failure {
                    part_id: (*part).into(),
                    tick: self.elapsed_ticks,
                    substep,
                    effective_tick: self.elapsed_ticks + 1,
                });
            }
        }
    }

    pub fn report(&self, robot: &Robot) -> Value {
        self.component_report(robot, false)
    }

    pub(crate) fn component_report(&self, robot: &Robot, electrical: bool) -> Value {
        let limit = if electrical {
            "thermal_and_fatigue_limit_nm"
        } else {
            "next_limit_nm"
        };
        let capability: [_; 4] = std::array::from_fn(|i| {
            let wheel = &self.wheels[i];
            json!({
                "wheel": WHEELS[i],
                "thermal_fraction": wheel.motor.torque_fraction(),
                (limit): self.drive_fraction(i) * f64::from(robot.torque),
                "effective_radius_m": wheel.wear.effective_radius_m(f64::from(robot.radius)),
            })
        });
        json!({
            "history": self, "elapsed_s": self.elapsed_ticks as f64 * DT,
            "wheel_ids": WHEELS, "section_ids": PARTS, "capability": capability,
            "valid": self.valid(), "corrosion_coupling": false, "grip_feedback": false,
            "section_hz": 2 * HZ, "model": "F07-v1"
        })
    }
}

/// Signed elastic demand in the B05 reference sections. A central lug
/// on a 0.40 m steel clevis gives M = F L/4. The selected MK1 rail spans
/// 1.40 m with the two axle loads 0.16 m in from its pins. At midspan
/// M = 0.08 (Ffront + Frear). Positive is upward wheel load on the hull.
/// Use a 1/60 s first-order gauge response to attenuate solver chatter.
/// last_pa doubles as the saved filter state, including after a restart.
fn gauge(f: &mut Fatigue, force_n: f64, arm_m: f64, beam: &Beam) {
    let demand = force_n * arm_m / beam.section_modulus_m3;
    let filtered = f.last_pa + (demand - f.last_pa) * (PASS_S / (1. / 60. + PASS_S));
    f.sample(filtered, beam.material);
}

pub(crate) fn sample(
    config: Res<DamageConfig>,
    input: Res<DriveInput>,
    mut state: ResMut<DamageState>,
    samples: Res<Samples>,
    hull: Single<(&Transform, &Velocity), With<Rover>>,
    wheels: Query<(Entity, &Wheel, &Velocity)>,
) {
    let losses = state.power.as_ref().map(|p| p.motors.map(|m| m.loss_w));
    let rail = state.frame.as_ref().map(|f| f.rail());
    let Some(s) = state.endurance.as_deref_mut() else {
        return;
    };
    let c = config.endurance().unwrap();
    let (pose, hull_v) = *hull;
    let mut loads = [[wear::Load::default(); 4]; 2];
    let mut speed = [0.; 4];
    for (entity, wheel, velocity) in &wheels {
        let i = wheel.slot();
        speed[i] = f64::from((velocity.angular - hull_v.angular).dot(*pose.right()));
        loads[0][i] = samples.endurance(entity, 1);
        loads[1][i] = samples.endurance(entity, 2);
    }
    s.elapsed_ticks += 1;
    // E08 supplies mean losses from both solves, even when airborne.
    // Standalone F07 gates the fixture heater on load and motor state.
    let request = f64::from(input.throttle.abs().max(input.turn.abs()).min(1.));
    for i in 0..4 {
        let loaded = loads[0][i].normal_ns + loads[1][i].normal_ns > 0.;
        let power = if let Some(watts) = &losses {
            watts[i]
        } else if loaded && s.drive_fraction(i) > 0. {
            c.heater_w * request
        } else {
            0.
        };
        s.wheels[i].motor.advance(c, power, DT);
    }
    let clevis = Beam::square(MaterialId::Steel, 0.40, 0.04, 0.005).unwrap();
    let rail = rail.unwrap_or_else(|| Beam::rail(MaterialId::Aluminum6061T6, 0.003).unwrap());
    for (pass, row) in loads.into_iter().enumerate() {
        let force = row.map(|l| f64::from(l.vertical_ns) / PASS_S);
        for (i, w) in s.wheels.iter_mut().enumerate() {
            gauge(&mut w.joint, force[i], 0.10, &clevis);
            w.wear.sample(row[i], speed[i], PASS_S);
        }
        for (i, f) in s.rails.iter_mut().enumerate() {
            gauge(f, force[i] + force[i + 2], 0.08, &rail);
        }
        s.record_limits(c.fatigue_limit, pass as u8 + 1);
    }
}
