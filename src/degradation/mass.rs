//! C06 treats retained water as a baffled mass distributed across the
//! instrument housing. Water free to flow through it travels independently.
use crate::{plugins::robot::Rover, robotics::Robot};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

pub(crate) const HOUSING_CENTER: Vec3 = Vec3::new(0., -0.39, 0.);
pub(crate) const HOUSING_SIZE: Vec3 = Vec3::new(0.4, 0.1, 0.2);

fn uniform_box(center: Vec3, size: Vec3, mass: f32) -> MassProperties {
    let q = size * size * (mass / 12.);
    MassProperties {
        local_center_of_mass: center,
        mass,
        principal_inertia: Vec3::new(q.y + q.z, q.x + q.z, q.x + q.y),
        principal_inertia_local_frame: Quat::IDENTITY,
    }
}

fn hull(robot: &Robot) -> MassProperties {
    // The reference MK1 uses a uniform box override. A frame trial supplies
    // a full fixed-part tensor, including the dry equipment package.
    robot
        .hull_inertia
        .unwrap_or_else(|| uniform_box(Vec3::ZERO, robot.hull_size, robot.hull_mass))
}

/// Rebuild from the dry assembly on every change. This also preserves the
/// original mass override and its collider mode exactly on the last drain.
pub(crate) fn apply_water_mass(
    robot: &mut Robot,
    collider_mass: &mut ColliderMassProperties,
    water_kg: f32,
    dry: &Robot,
) {
    debug_assert!(water_kg.is_finite() && water_kg >= 0.);
    robot.hull_mass = dry.hull_mass + water_kg;
    robot.hull_inertia = if water_kg > 0. {
        let water = uniform_box(HOUSING_CENTER, HOUSING_SIZE, water_kg);
        let combined = hull(dry).into_rapier() + water.into_rapier();
        Some(MassProperties {
            mass: robot.hull_mass,
            ..MassProperties::from_rapier(combined)
        })
    } else {
        dry.hull_inertia
    };
    *collider_mass = robot.hull_inertia.map_or(
        ColliderMassProperties::Mass(robot.hull_mass),
        ColliderMassProperties::MassProperties,
    );
}

/// Apply the net exchange before environmental forces and Rapier sync.
/// Capturing stationary water conserves momentum and dissipates energy.
/// Drained water leaves at the housing's local rigid-body velocity.
pub(crate) fn exchange_water(
    robot: &mut Robot,
    collider_mass: &mut ColliderMassProperties,
    water_kg: f32,
    dry: &Robot,
    pose: &Transform,
    velocity: &mut Velocity,
) {
    let old = hull(robot);
    apply_water_mass(robot, collider_mass, water_kg, dry);
    let new = hull(robot);
    let shift = new.local_center_of_mass - old.local_center_of_mass;
    let rotation = pose.rotation;
    if new.mass > old.mass {
        // Angular momentum about the new center, in chassis coordinates.
        let p = velocity.linear * old.mass;
        let spin = old.into_rapier().reconstruct_inertia_matrix()
            * (rotation.inverse() * velocity.angular);
        let angular = spin - shift.cross(rotation.inverse() * p);
        velocity.linear = p / new.mass;
        velocity.angular =
            rotation * (new.into_rapier().reconstruct_inverse_inertia_matrix() * angular);
    } else {
        // Preserve the velocity of every remaining material point. Rapier
        // records linear velocity at the moving mass center.
        velocity.linear += velocity.angular.cross(rotation * shift);
    }
}

/// SyncBackend updates the collider. Rapier normally defers rebuilding its
/// parent's inertia until the first solve. The B05 audit needs it immediately
/// so both snapshots include the same mass throughout that tick's two solves.
pub(crate) fn sync_water_mass(
    changed: Query<&RapierRigidBodyHandle, (With<Rover>, Changed<ColliderMassProperties>)>,
    context: Single<(&mut RapierRigidBodySet, &RapierContextColliders), With<DefaultRapierContext>>,
) {
    let (mut set, colliders) = context.into_inner();
    for handle in &changed {
        set.bodies[handle.0].recompute_mass_properties_from_colliders(&colliders.colliders);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{materials::MaterialRegistry, robotics::MK1};

    #[test]
    fn rapier_sees_fill_and_drain_before_the_first_solve() {
        let materials = MaterialRegistry::default();
        let dry = Robot::load(MK1, &materials).unwrap();
        // Feed controlled mass changes directly, independent of the ford.
        let mut app = crate::headless_app_with_robot(
            crate::WorldConfig::forest(12345),
            materials,
            dry.clone(),
        );
        let check =
            |robot: Res<Robot>,
             chassis: Single<&RapierRigidBodyHandle, With<Rover>>,
             set: Single<&RapierRigidBodySet, With<DefaultRapierContext>>| {
                let body = &set.bodies[chassis.0];
                let expected = hull(&robot);
                assert!((body.mass() - expected.mass).abs() < 1e-4);
                assert!(
                    body.local_center_of_mass()
                        .abs_diff_eq(expected.local_center_of_mass, 1e-6)
                );
                let tensor = body
                    .mass_properties()
                    .local_mprops
                    .reconstruct_inertia_matrix();
                assert!(
                    tensor.abs_diff_eq(expected.into_rapier().reconstruct_inertia_matrix(), 1e-4)
                );
            };
        app.add_systems(
            FixedUpdate,
            (sync_water_mass, check)
                .chain()
                .after(PhysicsSet::SyncBackend)
                .before(PhysicsSet::StepSimulation),
        );
        let mut hulls = app
            .world_mut()
            .query_filtered::<&mut ColliderMassProperties, With<Rover>>();
        for kg in [0., 6., 2., 0.] {
            app.world_mut()
                .resource_scope(|world, mut robot: Mut<Robot>| {
                    let mut collider = hulls.single_mut(world).unwrap();
                    apply_water_mass(&mut robot, &mut collider, kg, &dry);
                });
            app.update();
            let world = app.world_mut();
            let read = world
                .query_filtered::<&ReadMassProperties, With<Rover>>()
                .single(world)
                .unwrap();
            assert!((read.mass - dry.hull_mass - kg).abs() < 1e-4);
        }
    }

    #[test]
    fn housing_changes_inertia_without_accumulating_mass() {
        let materials = MaterialRegistry::reference();
        let base = Robot::load(MK1, materials).unwrap();
        let frame = base.with_frame(base.hull_material, 5, materials).unwrap();
        for dry in [base, frame] {
            let mut robot = dry.clone();
            let mut collider = ColliderMassProperties::default();
            let initial = hull(&dry);
            for kg in [1., 6., 6., 0.5, 6.] {
                apply_water_mass(&mut robot, &mut collider, kg, &dry);
                let wet = hull(&robot);
                assert_eq!(robot.hull_mass, dry.hull_mass + kg);
                assert_eq!(collider, ColliderMassProperties::MassProperties(wet));
                let center =
                    (initial.local_center_of_mass * initial.mass + HOUSING_CENTER * kg) / wet.mass;
                assert!(wet.local_center_of_mass.abs_diff_eq(center, 1e-6));
                let y = initial.local_center_of_mass.y - HOUSING_CENTER.y;
                let shift = kg * initial.mass / wet.mass * y * y;
                let expected = initial.into_rapier().reconstruct_inertia_matrix()
                    + Mat3::from_diagonal(Vec3::new(
                        kg * 0.05 / 12. + shift,
                        kg * 0.20 / 12.,
                        kg * 0.17 / 12. + shift,
                    ));
                assert!(
                    wet.into_rapier()
                        .reconstruct_inertia_matrix()
                        .abs_diff_eq(expected, 1e-4)
                );
            }
            apply_water_mass(&mut robot, &mut collider, 0., &dry);
            assert_eq!(robot.hull_mass, dry.hull_mass);
            assert_eq!(robot.hull_inertia, dry.hull_inertia);
            assert_eq!(
                collider,
                dry.hull_inertia.map_or(
                    ColliderMassProperties::Mass(dry.hull_mass),
                    ColliderMassProperties::MassProperties
                )
            );
        }
    }

    #[test]
    fn uptake_conserves_momentum_and_drainage_preserves_point_velocities() {
        let dry = Robot::default();
        let mut robot = dry.clone();
        let mut collider = ColliderMassProperties::Mass(robot.hull_mass);
        let rotation = Quat::from_rotation_z(0.7) * Quat::from_rotation_x(-0.1);
        let pose = Transform::from_rotation(rotation);
        let mut motion = Velocity {
            linear: Vec3::new(3., 1., -4.),
            angular: Vec3::new(1., -2., 3.),
        };
        let totals = |m: MassProperties, v: Velocity| {
            let p = m.mass * v.linear;
            let spin = rotation
                * (m.into_rapier().reconstruct_inertia_matrix() * (rotation.inverse() * v.angular));
            let angular = spin + (rotation * m.local_center_of_mass).cross(p);
            let kinetic = (p.dot(v.linear) + spin.dot(v.angular)) * 0.5;
            (p, angular, kinetic)
        };
        let (p, angular, energy) = totals(hull(&robot), motion);
        exchange_water(&mut robot, &mut collider, 6., &dry, &pose, &mut motion);
        let (new_p, new_angular, new_energy) = totals(hull(&robot), motion);
        assert!(new_p.abs_diff_eq(p, 1e-4));
        assert!(new_angular.abs_diff_eq(angular, 1e-4));
        assert!(new_energy < energy);
        let center = rotation * hull(&robot).local_center_of_mass;
        let at_origin = motion.linear_velocity_at_point(Vec3::ZERO, center);
        let before_spin = motion.angular;
        exchange_water(&mut robot, &mut collider, 0., &dry, &pose, &mut motion);
        assert!(motion.linear.abs_diff_eq(at_origin, 1e-5));
        assert_eq!(motion.angular, before_spin);
    }
}
