//! SI parameters shared by the viewer and by headless rollouts.
use crate::materials::{Condition, MaterialId, MaterialRegistry};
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
        let reference = MaterialRegistry::reference();
        Self {
            gravity: 9.81,
            wind: Vec3::ZERO,
            asphalt_grip: 1.0,
            mud_grip: 1.0,
            ice_grip: 1.0,
            water_density: reference.fluid_density(MaterialId::Freshwater),
            water_drag: reference.fluid_drag(MaterialId::Freshwater),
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
    /// Legacy surface query for the reference preset. Actual contact resolution
    /// uses the installed registry and the fluid at each contact.
    pub fn surface(&self, kind: SurfaceType) -> SurfaceParams {
        let condition = match kind {
            SurfaceType::Water => Condition::Wet,
            _ => Condition::Dry,
        };
        MaterialRegistry::reference().tire(MaterialId::bed(kind), condition, self)
    }
}
