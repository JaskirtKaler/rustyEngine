//! SI parameters shared by the viewer and by headless rollouts.
use bevy::prelude::*;

pub const HZ: u32 = 120;
pub const DT: f32 = 1.0 / HZ as f32;

/// Sensor sampling follows Rapier writeback and precedes the episode counter.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub enum SimSet {
    Loads,
    Sense,
}

/// Commands are consumed before Bevy accumulates time for the next frame.
#[derive(Resource, Debug)]
pub struct SimControl {
    pub tick: u64,
    pub paused: bool,
    pub step_requested: bool,
    pub reset_requested: bool,
    pub time_scale: f32,
    pub debug: bool,
}

impl Default for SimControl {
    fn default() -> Self {
        Self {
            tick: 0,
            paused: false,
            step_requested: false,
            reset_requested: false,
            time_scale: 1.0,
            debug: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceType {
    Asphalt,
    Grass,
    Dirt,
    Mud,
    Ice,
    Water,
}

/// Friction and rolling resistance are dimensionless. Viscosity here is the
/// lumped linear damping per wheel (N·s/m). Water height belongs to the world.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceParams {
    pub static_friction: f32,
    pub kinetic_friction: f32,
    pub rolling_resistance: f32,
    pub viscosity: f32,
}

/// Tunable environment and sensor settings. Periods count physics ticks.
#[derive(Resource, Debug)]
pub struct SimConfig {
    pub gravity: f32,
    pub wind: Vec3,
    pub asphalt_grip: f32,
    pub mud_grip: f32,
    pub ice_grip: f32,
    pub water_density: f32,
    pub water_drag: f32,
    pub lidar_noise: f32,
    pub dropout: f32,
    pub lidar_period: u32,
    pub imu_period: u32,
    pub imu_noise: f32,
    pub imu_drift: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            gravity: 9.81,
            wind: Vec3::ZERO,
            asphalt_grip: 1.0,
            mud_grip: 1.0,
            ice_grip: 1.0,
            water_density: 1000.0,
            water_drag: 0.9,
            lidar_noise: 0.015,
            dropout: 0.0,
            lidar_period: HZ / 10,
            imu_period: 1,
            imu_noise: 0.0,
            imu_drift: 0.0,
        }
    }
}

impl SimConfig {
    /// Nominal coefficients are starting estimates. Scale static and sliding
    /// friction together so the transition to slip keeps the same ratio.
    pub fn surface(&self, kind: SurfaceType) -> SurfaceParams {
        use SurfaceType::*;
        let (mu_s, mu_k, scale, rolling_resistance, viscosity) = match kind {
            Asphalt => (0.95, 0.80, self.asphalt_grip, 0.018, 0.0),
            Dirt => (0.80, 0.63, 1.0, 0.025, 0.0),
            Grass => (0.65, 0.45, 1.0, 0.045, 2.0),
            Mud => (0.50, 0.30, self.mud_grip, 0.08, 18.0),
            Ice => (0.10, 0.04, self.ice_grip, 0.01, 0.0),
            Water => (0.55, 0.35, 1.0, 0.025, 0.0),
        };
        SurfaceParams {
            static_friction: mu_s * scale,
            kinetic_friction: mu_k * scale,
            rolling_resistance,
            viscosity,
        }
    }
}
