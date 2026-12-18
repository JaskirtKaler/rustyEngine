//! Environmental loads in SI units. Rapier resolves motor torques and the
//! contact friction cone, so we never add a second propulsive force.

use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

use super::{
    contacts::{TireContacts, grip, read_contacts},
    robot::{Rover, Wheel, center_of_mass},
};
use crate::{
    damage::{DamageConfig, DamageState},
    materials::{MaterialId, MaterialRegistry},
    robotics::Robot,
    sim_state::{DT, SimConfig, SimSet, SurfaceParams},
    world::{FluidLayer, WorldConfig},
};

pub struct RoboticsPhysicsPlugin;

impl Plugin for RoboticsPhysicsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(FixedUpdate, (wheel_loads, hull_loads).in_set(SimSet::Loads))
            .add_systems(FixedUpdate, read_contacts.in_set(SimSet::Sense));
    }
}

/// Quadratic fluid drag F = −½ρ Cd A |v| v, with v relative to the fluid.
fn drag(density: f32, coefficient: f32, area: f32, v: Vec3) -> Vec3 {
    -0.5 * density * coefficient * area * v.length() * v
}

/// Fraction of a vertical column below the local water surface.
fn submerged(y: f32, height: f32, fluid: FluidLayer) -> f32 {
    ((fluid.level - y) / height + 0.5).clamp(0.0, 1.0)
}

/// Keep the original SI controls. At their reference settings the active
/// profile supplies the value. A changed control overrides just that input.
pub(super) fn fluid_parameters(
    registry: &MaterialRegistry,
    config: &SimConfig,
    fluid: MaterialId,
) -> (f32, f32) {
    let reference = MaterialRegistry::reference();
    let fresh = MaterialId::Freshwater;
    (
        if config.water_density == reference.fluid_density(fresh) {
            registry.fluid_density(fluid)
        } else {
            config.water_density
        },
        if config.water_drag == reference.fluid_drag(fresh) {
            registry.fluid_drag(fluid)
        } else {
            config.water_drag
        },
    )
}

/// Blend from static grip to sliding friction over 0.5 m/s of tread slip.
/// A rolling tire has zero tangent velocity at its ground contact.
fn slip_fraction(velocity: &Velocity, normal: Vec3, radius: f32) -> f32 {
    let tread = velocity.linear + velocity.angular.cross(-radius * normal);
    (tread.reject_from_normalized(normal).length() / 0.5).min(1.0)
}

/// Split one rolling and damping budget equally between distinct supporting
/// materials from the previous solve. Manifold counts and the order in which
/// the iterative solver distributes impulse must not change this estimate.
/// Use the reference bed estimate on initial contact or a single ground patch.
fn resistance(
    tire: &TireContacts,
    registry: &MaterialRegistry,
    config: &SimConfig,
    bed: SurfaceParams,
    on_bed: bool,
) -> Option<(f32, f32)> {
    let reference = on_bed.then_some((bed.rolling_resistance, bed.viscosity));
    if tire.pairs.iter().all(|p| p.terrain)
        && tire
            .pairs
            .windows(2)
            .all(|w| (w[0].solid, w[0].condition) == (w[1].solid, w[1].condition))
    {
        return reference;
    }
    let supported: std::collections::BTreeSet<_> = tire
        .pairs
        .iter()
        .filter(|c| c.support > 0.)
        .map(|c| (c.solid, c.condition))
        .collect();
    if supported.is_empty() {
        return reference;
    }
    let count = supported.len() as f32;
    let (mut rolling, mut damping) = (0., 0.);
    for (id, condition) in supported {
        let surface = registry.tire(id, condition, config);
        rolling += surface.rolling_resistance;
        damping += surface.viscosity;
    }
    Some((rolling / count, damping / count))
}

type TireLoad<'a> = (
    Has<crate::damage::Detached>,
    &'a Transform,
    &'a Velocity,
    &'a mut TireContacts,
    &'a mut ActiveHooks,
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
    registry: Res<MaterialRegistry>,
    robot: Res<Robot>,
    state: Res<DamageState>,
    preset: Res<DamageConfig>,
    mut wheels: Query<TireLoad<'_>, With<Wheel>>,
) {
    for (detached, pose, velocity, mut tire, mut hooks, mut friction, mut load, mut impulse) in
        &mut wheels
    {
        let p = pose.translation;
        let patch = world.sample(p.x, p.z);
        let (bed, condition) = crate::obstacles::surface(&preset, patch, p.with_y(patch.height));
        let surface = registry.tire(bed, condition, &config);
        let (height, normal) = (patch.height, patch.normal);
        tire.slip = slip_fraction(velocity, normal, robot.radius);
        // Rapier disables contact recycling for hooked pairs. Keep the
        // reference path (mu × 1) on uniform terrain. A split tread needs
        // the actual anchor of each manifold. Obstacles always have hooks.
        let edge = pose.right() * (robot.width * 0.5);
        let split = [p - edge, p + edge].into_iter().any(|at| {
            let side = world.sample(at.x, at.z);
            crate::obstacles::surface(&preset, side, at.with_y(side.height)) != (bed, condition)
        }) || tire.pairs.iter().any(|contact| !contact.terrain)
            || registry.tire_restitution(bed, condition) != 0.;
        hooks.set_if_neq(if split {
            ActiveHooks::MODIFY_SOLVER_CONTACTS
        } else {
            ActiveHooks::empty()
        });
        tire.bed_pair = (!split).then_some((bed, condition));
        friction.coefficient = grip(surface, tire.slip);
        load.force = patch.fluid.map_or(Vec3::ZERO, |fluid| {
            let wet = submerged(p.y, 2.0 * robot.radius, fluid);
            let (density, cd) = state.water.as_ref().filter(|w| w.valid).map_or_else(
                || fluid_parameters(&registry, &config, fluid.material),
                |w| (w.fluid.density_kg_m3, w.fluid.drag),
            );
            drag(
                density,
                cd,
                wet * robot.width * 2.0 * robot.radius,
                velocity.linear,
            )
        });

        // Project the vertical gap onto the bed normal. Allow 1 cm for
        // solver tolerance. An airborne wheel has no soil or rolling load.
        let on_bed = (p.y - height) * normal.y <= robot.radius + 0.01;
        if let Some((rolling, viscosity)) = resistance(&tire, &registry, &config, surface, on_bed) {
            let tangent = velocity.linear.reject_from_normalized(normal);
            load.force -= viscosity * tangent;

            // Rolling loss J = Crr N Δt with an equal-load estimate for N.
            // Clamp to the tire's momentum to avoid reversing at rest.
            let share = if detached {
                0.
            } else {
                robot.hull_mass / (4 - state.detached_count()) as f32
            };
            let normal_load = (share + robot.wheel_mass) * config.gravity * normal.y;
            let loss = rolling * normal_load * DT;
            impulse.impulse -=
                tangent.normalize_or_zero() * loss.min(robot.wheel_mass * tangent.length());
        }
    }
}

/// Apply wind and integrate water loads at four quarter-hull centers. A
/// partially submerged bow or rolling hull therefore develops a moment.
fn hull_loads(
    world: Res<WorldConfig>,
    config: Res<SimConfig>,
    registry: Res<MaterialRegistry>,
    robot: Res<Robot>,
    mut damage: ResMut<DamageState>,
    mut hulls: Query<(&Transform, &Velocity, &mut ExternalForce), With<Rover>>,
) {
    for (pose, velocity, mut load) in &mut hulls {
        *load = if let Some(w) = damage.water.as_mut().filter(|w| w.valid) {
            wind(&config, &robot, pose, velocity)
                + crate::degradation::loads(&world, &robot, pose, velocity, config.gravity, w)
        } else {
            hull_force(&world, &config, &registry, &robot, pose, velocity)
        };
    }
}

fn wind(config: &SimConfig, robot: &Robot, pose: &Transform, velocity: &Velocity) -> ExternalForce {
    let center = center_of_mass(robot, pose);
    let speed = velocity.linear_velocity_at_point(pose.translation, center);
    ExternalForce::at_point(
        drag(
            1.225,
            1.,
            robot.hull_size.x * robot.hull_size.y,
            speed - config.wind,
        ),
        pose.translation,
        center,
    )
}

/// Each probe represents one quarter of an upright rectangular displacement
/// volume. This approximation is intended for small roll and pitch angles.
fn hull_force(
    world: &WorldConfig,
    config: &SimConfig,
    registry: &MaterialRegistry,
    robot: &Robot,
    pose: &Transform,
    velocity: &Velocity,
) -> ExternalForce {
    let center = center_of_mass(robot, pose);
    let frontal_area = robot.hull_size.x * robot.hull_size.y;
    let mut total = wind(config, robot, pose, velocity);
    let volume = robot.hull_size.element_product();
    for x in [-0.25, 0.25] {
        for z in [-0.25, 0.25] {
            let point = pose.transform_point(Vec3::new(x, 0.0, z) * robot.hull_size);
            let patch = world.sample(point.x, point.z);
            let Some(fluid) = patch.fluid else { continue };
            let wet = submerged(point.y, robot.hull_size.y, fluid);
            if wet == 0.0 {
                continue;
            }
            // Archimedes' law F_b = ρ g V_sub along world up.
            let (density, cd) = fluid_parameters(registry, config, fluid.material);
            let lift = density * config.gravity * volume * wet / 4.0;
            let v = velocity.linear_velocity_at_point(point, center);
            let water_drag = drag(density, cd, frontal_area * wet / 4.0, v);
            total += ExternalForce::at_point(Vec3::Y * lift + water_drag, point, center);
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
        let robot = Robot::default();
        let pose = Transform::from_xyz(0.0, WATER_LEVEL, -10.0);
        let registry = MaterialRegistry::reference();
        let load = hull_force(
            &WorldConfig::default(),
            &config,
            registry,
            &robot,
            &pose,
            &Velocity::zero(),
        );
        let expected =
            config.water_density * config.gravity * robot.hull_size.element_product() / 2.0;
        assert!((load.force.y - expected).abs() < 0.001);
        assert!(load.torque.length() < 0.001);
        let dry = Transform::from_xyz(0.0, WATER_LEVEL, 6.0);
        assert_eq!(
            hull_force(
                &WorldConfig::default(),
                &config,
                registry,
                &robot,
                &dry,
                &Velocity::zero()
            )
            .force,
            Vec3::ZERO
        );
    }

    #[test]
    fn longer_hull_changes_displacement_and_offset_mass_changes_moment() {
        let config = SimConfig::default();
        let mut robot = Robot::default();
        robot.hull_size.z *= 1.5;
        robot.hull_inertia = Some(MassProperties {
            local_center_of_mass: Vec3::X * 0.1,
            mass: robot.hull_mass,
            ..default()
        });
        let load = hull_force(
            &WorldConfig::default(),
            &config,
            MaterialRegistry::reference(),
            &robot,
            &Transform::from_xyz(0., WATER_LEVEL, -10.),
            &Velocity::zero(),
        );
        let expected =
            config.water_density * config.gravity * robot.hull_size.element_product() / 2.;
        assert!((load.force.y - expected).abs() < 0.001);
        assert!((load.torque.z + 0.1 * expected).abs() < 0.001);
    }

    #[test]
    fn water_drag_opposes_motion_and_scales_with_speed_squared() {
        let at_speed = |v| drag(1000.0, 0.9, 0.5, v * Vec3::NEG_Z);
        assert!(at_speed(1.0).z > 0.0);
        assert_eq!(at_speed(2.0), 4.0 * at_speed(1.0));
    }

    #[test]
    fn fluid_profile_changes_buoyancy_and_drag_without_changing_the_bed() {
        let registry = MaterialRegistry::reference();
        let config = SimConfig::default();
        let freshwater = fluid_parameters(registry, &config, MaterialId::Freshwater);
        let saltwater = fluid_parameters(registry, &config, MaterialId::Saltwater);
        assert_eq!(freshwater, (1000., 0.9));
        assert_eq!(saltwater, (1025., 0.9));
        let pose = Transform::from_xyz(0., WATER_LEVEL, -10.);
        let velocity = Velocity::linear(Vec3::Z);
        let track = WorldConfig::default();
        let robot = Robot::default();
        let fresh = hull_force(&track, &config, registry, &robot, &pose, &velocity);
        let mut catalog: serde_json::Value =
            serde_json::from_str(crate::materials::REFERENCE_JSON).unwrap();
        catalog["fluids"][0]["density"]["value"] = 1025.into();
        let denser = MaterialRegistry::from_json("dense-water.json", &catalog.to_string()).unwrap();
        let other = hull_force(&track, &config, &denser, &robot, &pose, &velocity);
        assert!((other.force.y / fresh.force.y - 1.025).abs() < 1e-5);
        assert!(other.force.z < fresh.force.z);
        assert_eq!(track.sample(0., -10.).bed, MaterialId::BasinBed);
    }

    #[test]
    fn mixed_support_shares_one_rolling_and_viscous_load() {
        use crate::{materials::Condition::Wet, plugins::contacts::TireContact};
        let registry = MaterialRegistry::reference();
        let config = SimConfig::default();
        let mud = registry.tire(MaterialId::Mud, Wet, &config);
        let contact = |solid, support| TireContact {
            solid,
            support,
            terrain: solid == MaterialId::Mud,
            condition: Wet,
            grip: registry.tire(solid, Wet, &config).static_friction,
        };
        let mut tire = TireContacts {
            pairs: vec![
                contact(MaterialId::Mud, 0.1),
                contact(MaterialId::Granite, 0.2),
                contact(MaterialId::Mud, 0.1),
                contact(MaterialId::Pine, 0.),
            ],
            ..default()
        };
        for _ in 0..2 {
            let (rolling, damping) = resistance(&tire, registry, &config, mud, true).unwrap();
            assert!((rolling - 0.05).abs() < 1e-6);
            assert_eq!(damping, 9.);
            tire.pairs.reverse();
        }
        tire.pairs.clear();
        assert!(resistance(&tire, registry, &config, mud, false).is_none());
    }

    #[test]
    fn rolling_and_skidding_have_different_grip() {
        let radius = Robot::default().radius;
        let mut velocity = Velocity::linear(Vec3::NEG_Z * radius * 4.0);
        assert_eq!(slip_fraction(&velocity, Vec3::Y, radius), 1.0);
        velocity.angular = Vec3::NEG_X * 4.0;
        assert_eq!(slip_fraction(&velocity, Vec3::Y, radius), 0.0);
        assert_eq!(slip_fraction(&velocity, Vec3::Y, radius * 0.5), 1.0);
    }

    #[test]
    fn wheel_resistance_tracks_the_patch_and_clears_when_airborne() {
        let mut app = App::new();
        app.init_resource::<WorldConfig>()
            .init_resource::<Robot>()
            .init_resource::<SimConfig>()
            .init_resource::<MaterialRegistry>()
            .init_resource::<DamageConfig>()
            .init_resource::<DamageState>()
            .add_systems(FixedUpdate, wheel_loads);
        let world = app.world_mut();
        let radius = world.resource::<Robot>().radius;
        let [ice, asphalt, mud, airborne] =
            [(-5.0, radius), (0.0, radius), (5.0, radius), (5.0, 1.0)].map(|(x, y)| {
                world
                    .spawn((
                        Wheel {
                            side: 1.0,
                            axle_z: 0.54,
                        },
                        Transform::from_xyz(x, y, 0.0),
                        Velocity::linear(Vec3::Z),
                        Friction::default(),
                        ActiveHooks::empty(),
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
