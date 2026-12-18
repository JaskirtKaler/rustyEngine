//! C06. A synthetic underbody instrument pod on the reference MK1. Water
//! chemistry can change exposure but never directly changes frame strength.
pub mod fluid;
mod hydro;
pub(crate) use hydro::loads;
mod exposure;
pub(crate) mod mass;
use self::fluid::{Fluid, WaterKind};
use crate::{
    WorldConfig,
    damage::{DamageConfig, DamageState, Detached, substeps::Samples},
    materials::MaterialRegistry,
    plugins::robot::{Rover, Wheel},
    robotics::Robot,
    sim_state::{HZ, SimControl},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
pub use exposure::{CAPACITY_L, PortState, WaterState};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stage {
    pub seconds: u32,
    /// Fixed level above the upright pod seam. Null means out of the water.
    pub seam_depth_m: Option<f32>,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Coating {
    #[default]
    Intact,
    Scratched,
    Bare,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaterConfig {
    pub version: u32,
    pub fluid: WaterKind,
    pub seal_breached: bool,
    pub connector_protected: bool,
    pub powered: bool,
    #[serde(default)]
    pub coating: Coating,
    pub breach_limit_ns: Option<f32>,
    pub density_kg_m3: Option<f32>,
    pub temperature_c: Option<f32>,
    #[serde(default)]
    pub history: Vec<Stage>,
}

impl WaterConfig {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("expected water.version 1".into());
        }
        if self
            .breach_limit_ns
            .is_some_and(|v| !v.is_finite() || v <= 0.)
        {
            return Err("water.breach_limit_ns must be positive and finite".into());
        }
        if self
            .density_kg_m3
            .is_some_and(|v| !(950.0..=1100.).contains(&v))
        {
            return Err("water.density_kg_m3 must be 950..=1100".into());
        }
        if self
            .temperature_c
            .is_some_and(|v| !(1.0..=40.).contains(&v))
        {
            return Err("water.temperature_c must be 1..=40".into());
        }
        if self.history.len() > 128
            || self
                .history
                .iter()
                .any(|s| s.seconds == 0 || s.seam_depth_m.is_some_and(|d| !(0.0..=2.).contains(&d)))
            || self
                .history
                .iter()
                .map(|s| u64::from(s.seconds))
                .sum::<u64>()
                > 86400
        {
            return Err(
                "water.history supports up to 128 stages, 1..=86400 s total, depth 0..=2 m or null"
                    .into(),
            );
        }
        Ok(())
    }

    /// The pod and openings are fixture coordinates on the verified MK1.
    pub fn supports(&self, world: &WorldConfig, robot: &Robot) -> bool {
        world.environment == crate::world::Environment::Forest && robot.frame_centers().is_some()
    }

    pub fn resolve(&self, registry: &MaterialRegistry) -> Fluid {
        let mut f = Fluid::resolve(self.fluid, registry);
        if let Some(density) = self.density_kg_m3 {
            f.density_kg_m3 = density;
        }
        if let Some(temp) = self.temperature_c {
            f.temperature_c = temp;
        }
        f
    }
}

/// Build the declared initial condition independently of the driving clock.
/// An ordinary reset has no history. An explicit test history replays from dry.
pub(crate) fn prepare(
    world: Res<WorldConfig>,
    preset: Res<DamageConfig>,
    registry: Res<MaterialRegistry>,
    mut robot: ResMut<Robot>,
    mut damage: ResMut<DamageState>,
    mut hull: Single<(&mut ColliderMassProperties, &mut Velocity, &Transform), With<Rover>>,
) {
    let Some(config) = preset.water() else { return };
    let water = WaterState::new(
        config,
        &registry,
        robot.clone(),
        config.supports(&world, &robot),
    );
    if water.water_kg > 0. {
        let (mass, velocity, pose) = &mut *hull;
        let old_com = robot
            .hull_inertia
            .map_or(Vec3::ZERO, |m| m.local_center_of_mass);
        mass::apply_water_mass(&mut robot, mass, water.water_kg, &water.dry);
        let new_com = robot.hull_inertia.unwrap().local_center_of_mass;
        let angular = velocity.angular;
        velocity.linear += angular.cross(pose.rotation * (new_com - old_com));
    }
    damage.water = Some(Box::new(water));
}

pub(crate) fn apply(
    mut damage: ResMut<DamageState>,
    clock: Res<SimControl>,
    mut robot: ResMut<Robot>,
    mut hull: Single<(&mut ColliderMassProperties, &Transform, &mut Velocity), With<Rover>>,
) {
    let Some(w) = damage.water.as_mut() else {
        return;
    };
    if w.breach_tick == Some(clock.tick + 1) {
        w.seal_breached = true;
        if matches!(w.coating, Coating::Intact) {
            w.coating = Coating::Scratched;
        }
    }
    if w.water_kg != w.applied_water_kg {
        let (mass, pose, vel) = &mut *hull;
        mass::exchange_water(&mut robot, mass, w.water_kg, &w.dry, pose, vel);
        w.applied_water_kg = w.water_kg;
    }
}

/// Sample at the completed pose, after both solves. A new leak or water
/// exchange changes mechanics at the next tick boundary.
pub(crate) fn sample(
    world: Res<WorldConfig>,
    clock: Res<SimControl>,
    preset: Res<DamageConfig>,
    mut damage: ResMut<DamageState>,
    rover: Single<&Transform, With<Rover>>,
    samples: Res<Samples>,
    wheels: Query<(Entity, &Wheel), Without<Detached>>,
) {
    let tick = clock.tick + 1;
    let config = preset.water().unwrap();
    let impact = config.breach_limit_ns.and_then(|limit| {
        damage
            .events()
            .iter()
            .rev()
            .take_while(|e| e.tick == tick)
            .find(|e| e.normal_impulse_ns >= limit)
            .map(|e| (e.id, e.normal_impulse_ns))
    });
    let mounts = exposure::MOUNTS.map(|(position, normal)| {
        let local = Transform::from_translation(position);
        let t = **rover * damage.frame.as_ref().map_or(local, |f| f.mount(local));
        let p = t.translation;
        let level = world.sample(p.x, p.z).fluid;
        (
            level.map_or(0., |l| (l.level - p.y).max(0.)),
            (t.rotation * normal).y,
        )
    });
    // A preset installed on an already running app takes effect on reset.
    let Some(w) = damage.water.as_mut() else {
        return;
    };
    if !w.valid {
        return;
    }
    if !w.seal_breached
        && let Some((id, impulse)) = impact
    {
        w.breach_tick = Some(tick + 1);
        w.breach_event = Some(id);
        w.breach_impulse_ns = Some(impulse);
    }
    let mut support = [0.; 4];
    for (entity, wheel) in &wheels {
        support[wheel.slot()] = samples.wheel_support_n(entity);
    }
    w.wheel_support_n = support.iter().sum();
    w.advance(mounts, 1. / f64::from(HZ), Some(tick));
}
