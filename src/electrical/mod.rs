//! E08. The four commanded motors share a fixed-step supply. Each pair of
//! solves publishes one tick's mean powers, consumed once by F07 and the UI.
mod motor;
pub mod protection;
use crate::{
    damage::{DamageConfig, DamageState},
    degradation::WaterState,
    plugins::robot::{Rover, Wheel},
    robotics::Robot,
    sim_state::{HZ, SimControl},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
pub use motor::MotorReading;
use motor::{Axles, Command};
use protection::Protection;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const PASS_S: f64 = 0.5 / HZ as f64;
const PASS_H: f64 = PASS_S / 3600.;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ElectricalConfig {
    pub version: u32,
    pub capacity_wh: f64,
    pub initial_soc: f64,
    pub empty_v: f64,
    pub full_v: f64,
    pub max_w: f64,
    pub max_a: f64,
    pub controller_fraction: f64,
    pub efficiency: f64,
    pub stall_loss_w: f64,
    pub idle_w: f64,
    pub lidar_w: f64,
    pub imu_w: f64,
    pub camera_w: f64,
    /// FL + RL, FR + RR. The separate sensor feeds bypass these switches.
    pub drive_enabled: [bool; 2],
}

impl ElectricalConfig {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("expected electrical.version 1".into());
        }
        if !(0.001..=1e6).contains(&self.capacity_wh)
            || !(0.0..=1.).contains(&self.initial_soc)
            || !(1.0..=1000.).contains(&self.empty_v)
            || !(self.empty_v..=1000.).contains(&self.full_v)
            || !(1.0..=1e6).contains(&self.max_w)
            || !(0.01..=1e5).contains(&self.max_a)
        {
            return Err(
                "invalid E08 capacity, initial SOC, voltage, power or current limit".into(),
            );
        }
        if !(0.0..=1.).contains(&self.controller_fraction)
            || !(0.01..=1.).contains(&self.efficiency)
            || !(0.01..=10000.).contains(&self.stall_loss_w)
        {
            return Err("invalid E08 controller, efficiency or stall loss".into());
        }
        if !(0.01..=1e4).contains(&self.idle_w)
            || ![self.lidar_w, self.imu_w, self.camera_w]
                .into_iter()
                .all(|w| (0.0..=1e4).contains(&w))
            || self.aux_w([self.lidar_w, self.imu_w, self.camera_w])
                > self.max_w.min(self.max_a * self.empty_v)
        {
            return Err("E08 auxiliary loads must fit the minimum bus rating".into());
        }
        Ok(())
    }

    // Use identical addition order at validation and delivery, including
    // decimal loads that just fit the declared power ceiling.
    fn aux_w(&self, loads: [f64; 3]) -> f64 {
        loads.into_iter().fold(self.idle_w, |sum, w| sum + w)
    }

    fn voltage(&self, remaining_wh: f64) -> f64 {
        if remaining_wh <= 0. {
            0.
        } else {
            self.empty_v + (self.full_v - self.empty_v) * remaining_wh / self.capacity_wh
        }
    }
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct SensorPower {
    pub lidar: bool,
    pub imu: bool,
    pub camera: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PowerState {
    pub capacity_wh: f64,
    pub initial_wh: f64,
    pub remaining_wh: f64,
    pub used_wh: f64,
    pub voltage_v: f64,
    pub battery_w: f64,
    pub current_a: f64,
    pub peak_w: f64,
    pub idle_wh: f64,
    /// LiDAR, IMU, mounted camera. Electronics draw even between polls.
    pub sensors_wh: [f64; 3],
    pub shaft_wh: f64,
    pub loss_wh: f64,
    pub brake_wh: f64,
    pub shutdown_wh: f64,
    pub limited_ticks: u64,
    pub depleted_tick: Option<u64>,
    pub sensors: SensorPower,
    pub drive_online: [bool; 2],
    pub protection: Protection,
    pub motors: [MotorReading; 4],
    #[serde(skip)]
    commands: [Command; 4],
    #[serde(skip)]
    limited: bool,
}

impl PowerState {
    pub(crate) fn new(c: &ElectricalConfig) -> Self {
        let initial_wh = c.capacity_wh * c.initial_soc;
        let mut state = Self {
            capacity_wh: c.capacity_wh,
            initial_wh,
            remaining_wh: initial_wh,
            used_wh: 0.,
            voltage_v: c.voltage(initial_wh),
            battery_w: 0.,
            current_a: 0.,
            peak_w: 0.,
            idle_wh: 0.,
            sensors_wh: [0.; 3],
            shaft_wh: 0.,
            loss_wh: 0.,
            brake_wh: 0.,
            shutdown_wh: 0.,
            limited_ticks: 0,
            depleted_tick: (initial_wh == 0.).then_some(0),
            sensors: default(),
            drive_online: [false; 2],
            protection: default(),
            motors: default(),
            commands: default(),
            limited: false,
        };
        state.route(c);
        state
    }

    fn route(&mut self, c: &ElectricalConfig) {
        let on = self.remaining_wh > 0.;
        self.drive_online = [
            on && c.drive_enabled[0] && !self.protection.left_latched,
            on && c.drive_enabled[1],
        ];
        self.sensors = SensorPower {
            lidar: on && !self.protection.lidar_trip,
            imu: on,
            camera: on,
        };
    }

    pub(crate) fn command(&mut self, i: usize, target_rad_s: f32, gain: f32) {
        self.commands[i] = Command {
            target_rad_s: f64::from(target_rad_s),
            gain: f64::from(gain),
        };
    }

    pub fn balance_error_wh(&self) -> f64 {
        self.used_wh
            - (self.idle_wh
                + self.sensors_wh.iter().sum::<f64>()
                + self.shutdown_wh
                + self.shaft_wh
                + self.loss_wh)
    }

    pub(crate) fn bytes(&self) -> usize {
        size_of::<Self>() + self.protection.heap_bytes()
    }

    pub fn report(&self) -> Value {
        json!({"model":"E08-v1","state":self,"energy_balance_error_wh":self.balance_error_wh(),
            "sensor_order":["lidar","imu","camera"],"motor_order":["FL","FR","RL","RR"],
            "drive_branches":[["FL","RL"],["FR","RR"]],"regeneration":false,
            "sampling":"Positive torque drives forward. Mean of two 240 Hz deliveries. Branches and sensor power at tick end."})
    }

    fn begin(&mut self, c: &ElectricalConfig, water: Option<&WaterState>, tick: u64) {
        self.battery_w = 0.;
        self.current_a = 0.;
        self.limited = false;
        self.motors = default();
        self.protection
            .update(water, self.remaining_wh > 0., c.drive_enabled[0], tick);
        self.route(c);
    }

    fn pass(
        &mut self,
        c: &ElectricalConfig,
        tick: u64,
        axles: Axles,
        thermal: [f64; 4],
        rated: f64,
    ) -> [f64; 4] {
        let v = self.voltage_v;
        let budget = c.max_w.min(v * c.max_a).min(self.remaining_wh / PASS_H);
        let sensors = [
            if self.sensors.lidar { c.lidar_w } else { 0. },
            c.imu_w,
            c.camera_w,
        ];
        let aux = c.aux_w(sensors);
        let powered = budget >= aux;
        let limits = std::array::from_fn(|i| {
            if powered && self.drive_online[i % 2] {
                rated * thermal[i].min(c.controller_fraction).min(v / c.full_v)
            } else {
                0.
            }
        });
        let (motors, limited) = axles.deliver(c, self.commands, limits, rated, budget - aux);
        self.limited |= limited;
        let mut power = 0.;
        if powered {
            self.idle_wh += c.idle_w * PASS_H;
            for (total, w) in self.sensors_wh.iter_mut().zip(sensors) {
                *total += w * PASS_H;
            }
            power = aux;
        } else if budget > 0. {
            // Less than one auxiliary interval remains. A final controller
            // shutdown consumes only that tail, with no new sensor sample.
            self.shutdown_wh += budget * PASS_H;
            power = budget;
        }
        for (total, m) in self.motors.iter_mut().zip(motors) {
            total.accumulate(m);
            self.shaft_wh += m.shaft_w * PASS_H;
            self.loss_wh += m.loss_w * PASS_H;
            self.brake_wh += (-m.shaft_w).max(0.) * PASS_H;
            power += m.electrical_w;
        }
        self.battery_w += power * 0.5;
        if v > 0. {
            self.current_a += power / v * 0.5;
        }
        self.peak_w = self.peak_w.max(power);
        self.used_wh = (self.used_wh + power * PASS_H).min(self.initial_wh);
        self.remaining_wh = (self.initial_wh - self.used_wh).max(0.);
        if self.remaining_wh <= 1e-12 {
            self.used_wh = self.initial_wh;
            self.remaining_wh = 0.;
            self.depleted_tick.get_or_insert(tick);
            self.route(c);
        }
        self.voltage_v = c.voltage(self.remaining_wh);
        motors.map(|m| m.delivered_nm)
    }
}

/// E08 disables the velocity servo. Apply exactly the metered impulses
/// directly to the five Rapier bodies and leave constraint forces to Rapier.
pub(crate) fn drive<const N: u8>(
    clock: Res<SimControl>,
    config: Res<DamageConfig>,
    mut damage: ResMut<DamageState>,
    robot: Res<Robot>,
    hull: Single<&RapierRigidBodyHandle, With<Rover>>,
    wheels: Query<(&Wheel, &RapierRigidBodyHandle)>,
    context: Single<(&mut RapierRigidBodySet, &RapierContextColliders), With<DefaultRapierContext>>,
) {
    let DamageState {
        power,
        endurance,
        water,
        ..
    } = &mut *damage;
    let (Some(power), Some(endurance)) = (power, endurance) else {
        return;
    };
    let c = config.electrical().unwrap();
    let tick = clock.tick + 1;
    if N == 1 {
        power.begin(c, water.as_deref(), tick);
    }
    let (mut set, colliders) = context.into_inner();
    let body = hull.into_inner().0;
    let mut ids = [body; 4];
    for (wheel, handle) in &wheels {
        ids[wheel.slot()] = handle.0;
    }
    assert!(
        !ids.contains(&body),
        "E08 requires four registered wheel bodies"
    );
    if N == 1 && tick == 1 {
        // New bodies normally get their tensors in the first solver call.
        for id in ids.into_iter().chain([body]) {
            set.bodies[id].recompute_mass_properties_from_colliders(&colliders.colliders);
        }
    }
    let axis = *set.bodies[body].rotation() * Vec3::NEG_X;
    let inv = |id: bevy_rapier3d::rapier::prelude::RigidBodyHandle| {
        let tensor = set.bodies[id].mass_properties().effective_world_inv_inertia;
        f64::from(axis.dot(tensor * axis))
    };
    let axles = Axles {
        speed: ids
            .map(|id| f64::from((set.bodies[id].angvel() - set.bodies[body].angvel()).dot(axis))),
        wheel_inv: ids.map(inv),
        hull_inv: inv(body),
    };
    let thermal = std::array::from_fn(|i| endurance.drive_fraction(i));
    let torque = power.pass(c, tick, axles, thermal, f64::from(robot.torque));
    let mut reaction = Vec3::ZERO;
    for (id, nm) in ids.into_iter().zip(torque) {
        let impulse = axis * (nm * PASS_S) as f32;
        set.bodies[id].apply_torque_impulse(impulse, true);
        reaction -= impulse;
    }
    set.bodies[body].apply_torque_impulse(reaction, true);
    if N == 2 && power.limited {
        power.limited_ticks += 1;
    }
}
