//! Environmental loads in SI units. Rapier resolves motor torques and the
//! contact friction cone, so we never add a second propulsive force.

use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

use super::robot::{HULL_MASS, HULL_SIZE, RADIUS, Rover, WHEEL_MASS, WIDTH, Wheel};
use crate::{
    sim_state::{DT, SimConfig, SimSet},
    world::WorldConfig,
};

pub struct RoboticsPhysicsPlugin;

impl Plugin for RoboticsPhysicsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(FixedUpdate, (wheel_loads, hull_loads).in_set(SimSet::Loads));
    }
}

/// Quadratic fluid drag F = −½ρ Cd A |v| v, with v relative to the fluid.
fn drag(density: f32, coefficient: f32, area: f32, v: Vec3) -> Vec3 {
    -0.5 * density * coefficient * area * v.length() * v
}

/// Fraction of a vertical column below the local water surface.
fn submerged(y: f32, height: f32, water_level: Option<f32>) -> f32 {
    water_level.map_or(0.0, |level| ((level - y) / height + 0.5).clamp(0.0, 1.0))
}

/// Blend from static grip to sliding friction over 0.5 m/s of tread slip.
/// A rolling tire has zero tangent velocity at its ground contact.
fn slip_fraction(velocity: &Velocity, normal: Vec3) -> f32 {
    let tread = velocity.linear + velocity.angular.cross(-RADIUS * normal);
    (tread.reject_from_normalized(normal).length() / 0.5).min(1.0)
}

type TireContact<'a> = (
    &'a Transform,
    &'a Velocity,
    &'a mut Friction,
    &'a mut ExternalForce,
    &'a mut ExternalImpulse,
);

/// Set each contact's coefficient and rebuild persistent drag each tick.
/// Soft soil contributes linear resistance F = −c v along the ground.
/// Running gear can flood, so only the sealed hull displaces water.
fn wheel_loads(
    world: Res<WorldConfig>,
    config: Res<SimConfig>,
    mut wheels: Query<TireContact<'_>, With<Wheel>>,
) {
    for (pose, velocity, mut friction, mut load, mut impulse) in &mut wheels {
        let p = pose.translation;
        let patch = world.sample(p.x, p.z);
        let surface = config.surface(patch.material);
        let (height, normal) = (patch.height, patch.normal);
        let slip = slip_fraction(velocity, normal);
        friction.coefficient =
            surface.static_friction + slip * (surface.kinetic_friction - surface.static_friction);

        let wet = submerged(p.y, 2.0 * RADIUS, patch.water);
        load.force = drag(
            config.water_density,
            config.water_drag,
            wet * WIDTH * 2.0 * RADIUS,
            velocity.linear,
        );

        // Project the vertical gap onto the bed normal. Allow 1 cm for
        // solver tolerance. An airborne wheel has no soil or rolling load.
        if (p.y - height) * normal.y <= RADIUS + 0.01 {
            let tangent = velocity.linear.reject_from_normalized(normal);
            load.force -= surface.viscosity * tangent;

            // Rolling loss J = Crr N Δt with an equal-load estimate for N.
            // Clamp to the tire's momentum to avoid reversing at rest.
            let normal_load = (HULL_MASS / 4.0 + WHEEL_MASS) * config.gravity * normal.y;
            let loss = surface.rolling_resistance * normal_load * DT;
            impulse.impulse -=
                tangent.normalize_or_zero() * loss.min(WHEEL_MASS * tangent.length());
        }
    }
}

/// Apply wind and integrate water loads at four quarter-hull centers. A
/// partially submerged bow or rolling hull therefore develops a moment.
fn hull_loads(
    world: Res<WorldConfig>,
    config: Res<SimConfig>,
    mut hulls: Query<(&Transform, &Velocity, &mut ExternalForce), With<Rover>>,
) {
    for (pose, velocity, mut load) in &mut hulls {
        *load = hull_force(&world, &config, pose, velocity);
    }
}

/// Each probe represents one quarter of an upright rectangular displacement
/// volume. This approximation is intended for small roll and pitch angles.
fn hull_force(
    world: &WorldConfig,
    config: &SimConfig,
    pose: &Transform,
    velocity: &Velocity,
) -> ExternalForce {
    let frontal_area = HULL_SIZE.x * HULL_SIZE.y;
    let mut total = ExternalForce {
        force: drag(1.225, 1.0, frontal_area, velocity.linear - config.wind),
        ..default()
    };
    let volume = HULL_SIZE.element_product();
    for x in [-0.25, 0.25] {
        for z in [-0.25, 0.25] {
            let point = pose.transform_point(Vec3::new(x, 0.0, z) * HULL_SIZE);
            let patch = world.sample(point.x, point.z);
            let wet = submerged(point.y, HULL_SIZE.y, patch.water);
            if wet == 0.0 {
                continue;
            }
            // Archimedes' law F_b = ρ g V_sub along world up.
            let lift = config.water_density * config.gravity * volume * wet / 4.0;
            let v = velocity.linear_velocity_at_point(point, pose.translation);
            let water_drag = drag(
                config.water_density,
                config.water_drag,
                frontal_area * wet / 4.0,
                v,
            );
            total += ExternalForce::at_point(Vec3::Y * lift + water_drag, point, pose.translation);
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plugins::terrain::WATER_LEVEL;

    #[test]
    fn a_half_submerged_hull_displaces_half_its_volume() {
        let config = SimConfig::default();
        let pose = Transform::from_xyz(0.0, WATER_LEVEL, -10.0);
        let load = hull_force(&WorldConfig::default(), &config, &pose, &Velocity::zero());
        let expected = config.water_density * config.gravity * HULL_SIZE.element_product() / 2.0;
        assert!((load.force.y - expected).abs() < 0.001);
        assert!(load.torque.length() < 0.001);
        let dry = Transform::from_xyz(0.0, WATER_LEVEL, 6.0);
        assert_eq!(
            hull_force(&WorldConfig::default(), &config, &dry, &Velocity::zero()).force,
            Vec3::ZERO
        );
    }

    #[test]
    fn water_drag_opposes_motion_and_scales_with_speed_squared() {
        let at_speed = |v| drag(1000.0, 0.9, 0.5, v * Vec3::NEG_Z);
        assert!(at_speed(1.0).z > 0.0);
        assert_eq!(at_speed(2.0), 4.0 * at_speed(1.0));
    }

    #[test]
    fn rolling_and_skidding_have_different_grip() {
        let mut velocity = Velocity::linear(Vec3::NEG_Z * RADIUS * 4.0);
        assert_eq!(slip_fraction(&velocity, Vec3::Y), 1.0);
        velocity.angular = Vec3::NEG_X * 4.0;
        assert_eq!(slip_fraction(&velocity, Vec3::Y), 0.0);
    }

    #[test]
    fn wheel_resistance_tracks_the_patch_and_clears_when_airborne() {
        let mut app = App::new();
        app.init_resource::<WorldConfig>()
            .init_resource::<SimConfig>()
            .add_systems(FixedUpdate, wheel_loads);
        let world = app.world_mut();
        let [ice, asphalt, mud, airborne] =
            [(-5.0, RADIUS), (0.0, RADIUS), (5.0, RADIUS), (5.0, 1.0)].map(|(x, y)| {
                world
                    .spawn((
                        Wheel {
                            side: 1.0,
                            axle_z: 0.54,
                        },
                        Transform::from_xyz(x, y, 0.0),
                        Velocity::linear(Vec3::Z),
                        Friction::default(),
                        ExternalForce::default(),
                        ExternalImpulse::default(),
                    ))
                    .id()
            });
        world.run_schedule(FixedUpdate);
        let grip = |id| world.get::<Friction>(id).unwrap().coefficient;
        let load = |id| world.get::<ExternalForce>(id).unwrap().force.z;
        assert!(grip(ice) < grip(mud) && grip(mud) < grip(asphalt));
        assert!(load(mud) < 0.0);
        assert_eq!(load(airborne), 0.0);
        assert_eq!(
            world.get::<ExternalImpulse>(airborne).unwrap().impulse,
            Vec3::ZERO
        );
    }
}
