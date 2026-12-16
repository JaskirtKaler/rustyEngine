//! The normal Rapier integration exposes only the last narrow phase of a tick.
//! With D03 enabled, run the same two fixed solves separately, sampling the
//! backend between them. ECS loads, sync, writeback and sensors still run once.
use super::{DamageConfig, Detached};
use crate::{
    plugins::{
        contacts::MaterialHooks,
        robot::{Rover, Wheel},
    },
    sim_state::DT,
};
use bevy::{ecs::entity::EntityHashMap, prelude::*};
use bevy_rapier3d::{plugin::systems::step_simulation, prelude::*};

const SUBSTEP_DT: f32 = DT * 0.5;
pub(crate) struct SubstepPlugin;

impl Plugin for SubstepPlugin {
    fn build(&self, app: &mut App) {
        // Rapier 0.37 inserts these buffers directly. Register them first so
        // Bevy retires old messages while preserving the normal reader window.
        app.add_message::<MassModifiedMessage>()
            .add_message::<CollisionEvent>()
            .add_message::<ContactForceEvent>()
            .add_plugins(RapierPhysicsPlugin::<MaterialHooks>::default().in_fixed_schedule())
            .init_resource::<Samples>()
            .add_systems(
                FixedUpdate,
                (
                    (
                        begin,
                        snapshot,
                        step_simulation::<MaterialHooks>,
                        collect::<1>,
                        snapshot,
                    )
                        .chain()
                        .after(PhysicsSet::SyncBackend)
                        .before(PhysicsSet::StepSimulation),
                    // Rapier's regular StepSimulation executes the second half.
                    (collect::<2>, finish)
                        .chain()
                        .after(PhysicsSet::StepSimulation)
                        .before(PhysicsSet::Writeback),
                )
                    .run_if(|config: Res<DamageConfig>| config.enabled()),
            );
    }
}

/// Only the current tick, including both solver passes. Entity IDs never
/// leave this buffer. The reducer resolves them to stable IDs after writeback.
#[derive(Resource, Default)]
pub(crate) struct Samples {
    pub(super) contacts: Vec<Contact>,
    before: EntityHashMap<Motion>,
    reactions: Vec<Reaction>,
}

#[derive(Debug, Copy, Clone)]
pub(super) struct Contact {
    pub part: Entity,
    pub other: Entity,
    pub subshape: u32,
    pub substep: u8,
    pub point: Vec3,
    /// World normal pointing from the opposing surface toward the rover.
    pub normal: Vec3,
    pub closing_mps: f32,
    pub impulse_ns: f32,
}

struct Reaction {
    part: Entity,
    substep: u8,
    normal_ns: f32,
    last_iteration_ns: f32,
}

impl Samples {
    fn reaction(&self, part: Entity, substep: u8) -> Option<&Reaction> {
        self.reactions
            .iter()
            .find(|r| r.part == part && r.substep == substep)
    }

    pub fn reaction_ns(&self, part: Entity, substep: u8) -> f32 {
        self.reaction(part, substep).map_or(0., |r| r.normal_ns)
    }

    pub fn last_iteration_ns(&self, part: Entity, substep: u8) -> f32 {
        self.reaction(part, substep)
            .map_or(0., |r| r.last_iteration_ns)
    }
}

fn begin(mut samples: ResMut<Samples>, mut step: ResMut<TimestepMode>) {
    samples.contacts.clear();
    samples.reactions.clear();
    *step = TimestepMode::Fixed {
        dt: SUBSTEP_DT,
        substeps: 1,
    };
}

fn finish(
    mut step: ResMut<TimestepMode>,
    mut context: Single<&mut RapierContextSimulation, With<DefaultRapierContext>>,
) {
    *step = TimestepMode::Fixed {
        dt: DT,
        substeps: 2,
    };
    context.integration_parameters.dt = DT;
}

#[derive(Clone, Copy, Default)]
struct Motion {
    center: Vec3,
    rotation: Quat,
    linear: Vec3,
    angular: Vec3,
}

impl Motion {
    fn velocity(self, point: Vec3) -> Vec3 {
        self.linear + self.angular.cross(point - self.center)
    }
    fn anchor(self, local: Vec3) -> Vec3 {
        self.center + self.rotation * local
    }
}

/// Snapshot backend velocities *after* pending impulses have been applied.
/// A detached wheel can itself be a moving opposing collider.
fn snapshot(context: ReadRapierContext, mut samples: ResMut<Samples>) -> Result {
    let set = context.single()?.rigidbody_set;
    samples.before.clear();
    for (&entity, &handle) in set.entity2body() {
        let body = &set.bodies[handle];
        if !body.is_fixed() {
            samples.before.insert(
                entity,
                Motion {
                    center: body.position() * body.local_center_of_mass(),
                    rotation: *body.rotation(),
                    linear: body.linvel(),
                    angular: body.angvel(),
                },
            );
        }
    }
    Ok(())
}

type Attached = (Or<(With<Rover>, With<Wheel>)>, Without<Detached>);

fn collect<const N: u8>(
    context: ReadRapierContext,
    config: Single<&RapierConfiguration, With<DefaultRapierContext>>,
    parts: Query<Entity, Attached>,
    mut samples: ResMut<Samples>,
) -> Result {
    let context = context.single()?;
    if !config.physics_pipeline_active || config.simulation_mode != SimulationMode::Full {
        return Ok(());
    }
    for part in &parts {
        let Some(&before) = samples.before.get(&part) else {
            continue;
        };
        let mut external = Vec3::ZERO;
        for pair in context.contact_pairs_with(part) {
            let first = pair.collider1() == Some(part);
            let Some(other) = (if first {
                pair.collider2()
            } else {
                pair.collider1()
            }) else {
                continue;
            };
            if parts.contains(other) {
                continue;
            }
            // Static support anchors are already world points, so their
            // transform and velocity are the identity and zero respectively.
            let support = samples.before.get(&other).copied().unwrap_or_default();
            for manifold in pair.raw.solver_manifolds() {
                let (normal, subshape) = if first {
                    (-manifold.data.normal, manifold.subshape2)
                } else {
                    (manifold.data.normal, manifold.subshape1)
                };
                // Only indices selected for this solve. A cached manifold
                // can also contain inactive points with old impulses.
                for contact in &manifold.data.solver_contacts {
                    let index = contact.contact_indices()[0] as usize;
                    let impulse_ns = manifold.points[index].data.impulse;
                    if impulse_ns <= 0. {
                        continue;
                    }
                    let (a, b) = if first {
                        (contact.anchor1, contact.anchor2)
                    } else {
                        (contact.anchor2, contact.anchor1)
                    };
                    let point = (before.anchor(a) + support.anchor(b)) * 0.5;
                    let closing_mps = (support.velocity(point) - before.velocity(point))
                        .dot(normal)
                        .max(0.);
                    external += normal * impulse_ns;
                    samples.contacts.push(Contact {
                        part,
                        other,
                        subshape,
                        substep: N,
                        point,
                        normal,
                        closing_mps,
                        impulse_ns,
                    });
                }
            }
        }
        let Some(joint) = context.joints.impulse_joint_impulses(part) else {
            continue;
        };
        let set = context.rigidbody_set;
        let wheel = &set.bodies[set.entity2body()[&part]];
        // Rapier 0.36 writes the last internal iteration's joint multiplier
        // back, whereas a contact's normal impulse covers *all* iterations.
        // Recover the normal hinge impulse from wheel momentum. Gravity and
        // user forces are continuous. The wheel has no velocity damping.
        // Projection removes tangential friction for one contact plane. For
        // nonparallel planes the resultant normal is an approximation since
        // Rapier's simplified friction model doesn't report total shear.
        let continuous = wheel.user_force() + config.gravity * wheel.gravity_scale() * wheel.mass();
        let remainder =
            (wheel.linvel() - before.linear) * wheel.mass() - continuous * SUBSTEP_DT - external;
        let normal_ns = match external.try_normalize() {
            Some(axis) => remainder.dot(axis).abs(),
            None => remainder.length(),
        };
        samples.reactions.push(Reaction {
            part,
            substep: N,
            normal_ns,
            last_iteration_ns: joint.linear.length(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{WorldConfig, materials::MaterialRegistry, sim_state::SimConfig};

    fn bench() -> App {
        let mut app = App::new();
        app.init_resource::<WorldConfig>()
            .init_resource::<SimConfig>()
            .init_resource::<MaterialRegistry>()
            .insert_resource(DamageConfig::from_json(r#"{"version":1}"#).unwrap())
            .insert_resource(TimestepMode::Fixed {
                dt: DT,
                substeps: 2,
            })
            .add_plugins((MinimalPlugins, TransformPlugin, SubstepPlugin));
        app.finish();
        app.cleanup();
        app.update();
        app
    }

    #[test]
    fn bouncing_contact_gone_by_second_substep_appears_once() {
        use crate::{
            damage::{DamageState, Part, events},
            materials::MaterialId,
            plugins::contacts::ColliderMaterial,
            sim_state::SimControl,
        };

        let mut app = bench();
        app.init_resource::<SimControl>()
            .init_resource::<DamageState>()
            .add_systems(
                FixedUpdate,
                (events::reduce, crate::advance_tick)
                    .chain()
                    .after(PhysicsSet::Writeback),
            );
        let world = app.world_mut();
        // Cross the lip of a frictionless plate in the first solve. A
        // purely vertical bounce can retain a resting manifold until tick 2
        // because the restitution pass follows position integration.
        let floor = world
            .spawn((
                Collider::cuboid(2., 0.5, 2.),
                ColliderMaterial::Solid(MaterialId::Steel),
                Transform::from_xyz(-1.99, -0.5, 0.),
                Friction::new(0.),
                Restitution::new(1.),
            ))
            .id();
        let ball = world
            .spawn((
                Rover,
                RigidBody::Dynamic,
                Collider::ball(0.05),
                ColliderMassProperties::Mass(2.),
                Transform::from_xyz(0., 0.05, 0.),
                Friction::new(0.),
                Velocity::linear(Vec3::new(16., -8., 0.)),
                GravityScale(0.),
                Restitution::new(1.),
            ))
            .id();
        world.run_schedule(FixedUpdate);
        let samples = world.resource::<Samples>();
        assert_eq!(samples.contacts.len(), 1);
        let hit = samples.contacts[0];
        assert_eq!((hit.part, hit.other, hit.substep), (ball, floor, 1));
        assert!(hit.point.length() < 1e-5);
        assert_eq!(hit.normal, Vec3::Y);
        assert!((hit.closing_mps - 8.).abs() < 1e-5);
        let rebound = world.get::<Velocity>(ball).unwrap().linear.y;
        assert!(rebound > 1.);
        assert!((hit.impulse_ns - 2. * (rebound + 8.)).abs() < 0.001);
        let events = world.resource::<DamageState>().events();
        assert_eq!(events.len(), 1);
        let event = &events[0];
        assert_eq!(
            (event.tick, event.substep, event.part),
            (1, 1, Part::Chassis)
        );
        assert_eq!(event.material, MaterialId::Steel);
        assert_eq!(event.interval_s, SUBSTEP_DT);
        assert_eq!(event.normal_impulse_ns, hit.impulse_ns);
        let sim = world
            .query::<&RapierContextSimulation>()
            .single(world)
            .unwrap();
        assert!(
            !sim.narrow_phase
                .contact_pairs()
                .any(|p| p.has_any_active_contact())
        );
        world.run_schedule(FixedUpdate);
        assert!(world.resource::<Samples>().contacts.is_empty());
        assert_eq!(world.resource::<DamageState>().events().len(), 1);
    }

    #[test]
    fn moving_debris_is_an_opponent_only_and_uses_relative_speed() {
        let mut app = bench();
        let world = app.world_mut();
        let sphere = |x, vx| {
            (
                RigidBody::Dynamic,
                Collider::ball(0.5),
                Transform::from_xyz(x, 0., 0.),
                Velocity::linear(Vec3::X * vx),
            )
        };
        let hull = world.spawn((Rover, sphere(0.5, -4.))).id();
        let loose = world
            .spawn((
                Wheel {
                    side: -1.,
                    axle_z: -0.5,
                },
                Detached,
                sphere(-0.5, 2.),
            ))
            .id();
        world.run_schedule(FixedUpdate);
        let samples = world.resource::<Samples>();
        let hit = samples.contacts[0];
        assert_eq!(hit.substep, 1);
        assert!(hit.point.length() < 1e-5);
        assert_eq!(hit.normal, Vec3::X);
        assert!((hit.closing_mps - 6.).abs() < 1e-5);
        assert!(
            samples
                .contacts
                .iter()
                .all(|c| (c.part, c.other) == (hull, loose))
        );
        assert!(samples.reactions.is_empty());
    }

    #[test]
    fn wheel_reaction_agrees_with_independent_chassis_momentum() {
        let mut app = bench();
        let world = app.world_mut();
        world.spawn((
            Collider::cuboid(2., 0.5, 2.),
            Transform::from_xyz(0., -0.5, 0.),
        ));
        let falling = Velocity::linear(Vec3::NEG_Y * 4.);
        let hull = world
            .spawn((
                Rover,
                RigidBody::Dynamic,
                Collider::ball(0.2),
                ColliderMassProperties::Mass(10.),
                Transform::from_xyz(0., 1.5, 0.),
                falling,
                AdditionalSolverIterations(4),
            ))
            .id();
        let hinge = RevoluteJointBuilder::new(Vec3::X).local_anchor1(Vec3::NEG_Y);
        let wheel = world
            .spawn((
                Wheel {
                    side: -1.,
                    axle_z: -0.5,
                },
                RigidBody::Dynamic,
                Collider::ball(0.5),
                ColliderMassProperties::Mass(2.),
                Transform::from_xyz(0., 0.5, 0.),
                falling,
                ImpulseJoint::new(hull, hinge),
                ExternalForce {
                    force: Vec3::NEG_Y * 120.,
                    ..default()
                },
            ))
            .id();
        world.run_schedule(FixedUpdate);
        let samples = world.resource::<Samples>();
        let reaction = samples.reaction_ns(wheel, 1) + samples.reaction_ns(wheel, 2);
        let raw = samples.last_iteration_ns(wheel, 1) + samples.last_iteration_ns(wheel, 2);
        let v = world.get::<Velocity>(hull).unwrap().linear.y;
        // The hinge can change direction between solves. Compare each
        // magnitude with the independent momentum change at the hull.
        let middle = samples.before[&hull].linear.y;
        let expected1 = 10. * (middle - falling.linear.y + 9.81 * SUBSTEP_DT).abs();
        let expected2 = 10. * (v - middle + 9.81 * SUBSTEP_DT).abs();
        println!(
            "D03 hinge impulse {reaction:.6} N·s, hull {:.6} N·s, last iterations {raw:.6} N·s",
            expected1 + expected2
        );
        assert!(expected1 > 30.);
        assert!((samples.reaction_ns(wheel, 1) - expected1).abs() < 0.001);
        assert!((samples.reaction_ns(wheel, 2) - expected2).abs() < 0.001);
        assert!(raw < reaction);
    }
}
