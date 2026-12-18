//! The normal Rapier integration exposes only the last narrow phase of a tick.
//! With D03 enabled, run the same two fixed solves separately, sampling the
//! backend between them. ECS loads, sync, writeback and sensors still run once.
use super::{
    DamageConfig, Detached,
    balance::{Balance, Status},
};
use crate::{
    endurance::wear::Load,
    plugins::{
        contacts::MaterialHooks,
        robot::{Rover, Wheel},
    },
    sim_state::{DT, SimControl},
};
use bevy::{ecs::entity::EntityHashMap, prelude::*};
use bevy_rapier3d::{plugin::systems::step_simulation, prelude::*};

pub(crate) const SUBSTEP_DT: f32 = DT * 0.5;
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
                        crate::degradation::mass::sync_water_mass
                            .run_if(|p: Res<DamageConfig>| p.water().is_some()),
                        begin,
                        crate::electrical::drive::<1>
                            .run_if(|p: Res<DamageConfig>| p.electrical().is_some()),
                        snapshot,
                        step_simulation::<MaterialHooks>,
                        collect::<1>,
                        crate::electrical::drive::<2>
                            .run_if(|p: Res<DamageConfig>| p.electrical().is_some()),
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
    track_wear: bool,
    members: Option<[Entity; 5]>,
    frame_tick: u64,
    pub balance: Balance,
}

/// One solved B05 interval. Impulses are in N·s. Wheel arrays use FL, FR,
/// RL, RR order. Contact arrays put the chassis before those four wheels.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameSample {
    pub tick: u64,
    pub substep: u8,
    /// Estimated hinge impulse on the chassis along world +Y. Unresolved
    /// shear can bias this estimate, especially on slopes.
    pub wheel_vertical_ns: [f32; 4],
    /// Absolute hinge impulse projected onto the resultant contact normal.
    /// Without a resultant this is the magnitude of the hinge impulse.
    pub wheel_normal_ns: [f32; 4],
    /// Sum of the magnitudes of individual contact normal impulses.
    pub contact_ns: [f32; 5],
    /// Vector sum of those impulses in world XYZ, directed toward the rover.
    pub contact_vector_ns: [[f32; 3]; 5],
}

/// Read both intervals of the last completed tick for an intact B05 assembly.
/// Call from FixedPostUpdate for every tick of a batched replay. No history is
/// allocated here. Missing or invalid samples cannot be mistaken for zero load.
pub fn frame_samples(world: &World) -> Option<[FrameSample; 2]> {
    let clock = world.get_resource::<SimControl>()?;
    let state = world.get_resource::<super::DamageState>()?;
    let samples = world.get_resource::<Samples>()?;
    let members = samples.members?;
    if clock.tick == 0
        || clock.reset_requested
        || clock.tick != samples.frame_tick
        || !samples.balance.valid()
        || !state.frame.as_ref()?.valid()
        || state.detached_count() != 0
    {
        return None;
    }
    world.get::<Rover>(members[0])?;
    let mut passes = [1, 2].map(|substep| FrameSample {
        tick: clock.tick,
        substep,
        wheel_vertical_ns: [0.; 4],
        wheel_normal_ns: [0.; 4],
        contact_ns: [0.; 5],
        contact_vector_ns: [[0.; 3]; 5],
    });
    for (slot, &wheel) in members[1..].iter().enumerate() {
        if world.get::<Wheel>(wheel)?.slot() != slot || world.get::<Detached>(wheel).is_some() {
            return None;
        }
        for pass in &mut passes {
            let r = samples.reaction(wheel, pass.substep)?;
            if !r.load.vertical_ns.is_finite() || !r.normal_ns.is_finite() {
                return None;
            }
            pass.wheel_vertical_ns[slot] = r.load.vertical_ns;
            pass.wheel_normal_ns[slot] = r.normal_ns;
        }
    }
    for c in &samples.contacts {
        let slot = members.iter().position(|&id| id == c.part)?;
        let pass = passes.get_mut(usize::from(c.substep.checked_sub(1)?))?;
        pass.contact_ns[slot] += c.impulse_ns;
        let vector = Vec3::from_array(pass.contact_vector_ns[slot]) + c.normal * c.impulse_ns;
        if !pass.contact_ns[slot].is_finite() || !vector.is_finite() {
            return None;
        }
        pass.contact_vector_ns[slot] = vector.to_array();
    }
    Some(passes)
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
    load: Load,
}

impl Samples {
    /// Current vertical support on this wheel, using only contacts selected
    /// in the final solve. Cached manifold points may retain old impulses.
    pub(crate) fn wheel_support_n(&self, part: Entity) -> f32 {
        self.contacts
            .iter()
            .filter(|c| c.part == part && c.substep == 2)
            .map(|c| c.normal.y.max(0.) * c.impulse_ns)
            .sum::<f32>()
            / SUBSTEP_DT
    }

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

    pub(crate) fn endurance(&self, part: Entity, substep: u8) -> Load {
        self.reaction(part, substep)
            .map_or_else(Load::default, |r| r.load)
    }
}

type Members<'w, 's> =
    Query<'w, 's, (Entity, Option<&'static Wheel>), Or<(With<Rover>, With<Wheel>)>>;

fn begin(
    mut samples: ResMut<Samples>,
    mut step: ResMut<TimestepMode>,
    preset: Res<DamageConfig>,
    context: ReadRapierContext,
    bodies: Members,
    clock: Option<Res<SimControl>>,
) -> Result {
    if preset.frame().is_some() {
        // Label the buffer before clearing it. Until advance_tick runs,
        // consumers cannot read the new solve under the preceding tick.
        samples.frame_tick = clock.map_or(0, |c| c.tick + 1);
        samples.balance = Balance::default();
        samples.members = None;
        let mut members = [Entity::PLACEHOLDER; 5];
        let mut count = 0;
        for (entity, wheel) in &bodies {
            members[wheel.map_or(0, |w| w.slot() + 1)] = entity;
            count += 1;
        }
        if count == members.len() && !members.contains(&Entity::PLACEHOLDER) {
            samples
                .balance
                .start(&members, context.single()?.rigidbody_set);
            samples.members = Some(members);
        } else {
            samples.balance.status = Status::MissingBody;
        }
    } else if samples.members.take().is_some() {
        samples.balance = Balance::default();
    }
    samples.contacts.clear();
    samples.reactions.clear();
    samples.track_wear = preset.endurance().is_some();
    *step = TimestepMode::Fixed {
        dt: SUBSTEP_DT,
        substeps: 1,
    };
    Ok(())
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
pub(super) struct Motion {
    pub(super) center: Vec3,
    rotation: Quat,
    pub(super) linear: Vec3,
    pub(super) angular: Vec3,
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
        if samples.members.is_some() {
            samples.balance.status = Status::UnsupportedDynamics;
        }
        return Ok(());
    }
    if let Some(members) = samples.members {
        for part in members {
            collect_part::<N>(part, &parts, &context, config.gravity, &mut samples);
        }
        let samples = &mut *samples;
        samples.balance.solved(
            &members,
            context.rigidbody_set,
            &samples.before,
            config.gravity,
            N == 2,
        );
    } else {
        for part in &parts {
            collect_part::<N>(part, &parts, &context, config.gravity, &mut samples);
        }
    }
    Ok(())
}

fn collect_part<const N: u8>(
    part: Entity,
    parts: &Query<Entity, Attached>,
    context: &RapierContext,
    gravity: Vec3,
    samples: &mut Samples,
) {
    let detached = samples.members.is_some() && !parts.contains(part);
    let Some(&before) = samples.before.get(&part) else {
        return;
    };
    let mut external = Vec3::ZERO;
    let mut load = Load::default();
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
                // External momentum crosses the five-body boundary. A
                // detached wheel still participates in the audit but
                // cannot be the source of another damage event.
                if samples
                    .members
                    .as_ref()
                    .is_some_and(|set| !set.contains(&other))
                {
                    samples.balance.normal(point, normal * impulse_ns);
                }
                if detached {
                    continue;
                }
                let relative = support.velocity(point) - before.velocity(point);
                let closing_mps = relative.dot(normal).max(0.);
                if samples.track_wear {
                    // Pre-solve speed at the contact, including wheel spin
                    // and movement of any loose rock or log underneath.
                    let slip_mps = relative.reject_from_normalized(normal).length();
                    load.contact(impulse_ns, manifold.data.friction, slip_mps);
                }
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
        return;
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
    let continuous = wheel.user_force() + gravity * wheel.gravity_scale() * wheel.mass();
    let remainder =
        (wheel.linvel() - before.linear) * wheel.mass() - continuous * SUBSTEP_DT - external;
    let normal_ns = match external.try_normalize() {
        Some(axis) => remainder.dot(axis).abs(),
        None => remainder.length(),
    };
    // Signed load on the chassis, opposite the wheel's hinge impulse.
    // This vertical estimate includes unresolved shear on inclined planes.
    load.vertical_ns = -remainder.y;
    samples.reactions.push(Reaction {
        part,
        substep: N,
        normal_ns,
        last_iteration_ns: joint.linear.length(),
        load,
    });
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
        assert_eq!(samples.wheel_support_n(ball), 0.);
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
    fn balance_keeps_detached_bodies_and_excludes_internal_impulses() {
        let mut app = bench();
        app.insert_resource(
            DamageConfig::from_json(include_str!("../../assets/damage/b05-roll.json")).unwrap(),
        );
        let w = app.world_mut();
        let sphere = |x, y, v| {
            (
                RigidBody::Dynamic,
                Collider::ball(0.2),
                ColliderMassProperties::Mass(1.),
                Transform::from_xyz(x, y, 0.),
                Friction::new(0.),
                GravityScale(0.),
                Velocity::linear(v),
            )
        };
        let wheel = |side, axle_z| Wheel { side, axle_z };
        // Internal collision between the chassis and the loose left wheel.
        let chassis = w.spawn((Rover, sphere(0.2, 1., -2. * Vec3::X))).id();
        let loose = w
            .spawn((Detached, wheel(-1., -1.), sphere(-0.2, 1., 2. * Vec3::X)))
            .id();
        // The right wheel is also loose and is the only floor contact.
        w.spawn((
            Collider::cuboid(8., 0.5, 1.),
            Transform::from_xyz(0., -0.5, 0.),
            Friction::new(0.),
        ));
        w.spawn((Detached, wheel(1., -1.), sphere(2., 0.2, -4. * Vec3::Y)));
        w.spawn((wheel(1., 1.), sphere(4., 1., Vec3::ZERO)));
        w.spawn((
            wheel(-1., 1.),
            sphere(6., 1., Vec3::ZERO),
            ExternalForce {
                force: 120. * Vec3::X,
                ..default()
            },
        ));
        w.run_schedule(FixedUpdate);
        let samples = w.resource::<Samples>();
        let audit = samples.balance;
        assert!(audit.valid(), "{audit:?}");
        assert_eq!(audit.before.mass_kg, 5.);
        assert_eq!(audit.after.mass_kg, 5.);
        assert!(!samples.contacts.is_empty());
        assert!(
            samples
                .contacts
                .iter()
                .all(|c| c.part == chassis && c.other == loose)
        );
        assert!(audit.normal_impulse_ns[1] > 3.9);
        assert!(audit.normal_impulse_ns[0].abs() < 1e-5);
        assert!((audit.user_impulse_ns[0] - 1.).abs() < 1e-5);
        assert!((audit.user_work_j - 0.5).abs() < 1e-5);
        assert!(
            audit
                .inferred_shear_and_solver_ns
                .iter()
                .all(|x| x.abs() < 1e-4)
        );
        assert!(audit.angular_residual_nms.iter().all(|x| x.abs() < 1e-4));
        assert!((audit.loss_j() - 12.).abs() < 0.01);
    }

    #[test]
    fn suspended_mk1_only_loses_tread_after_touchdown() {
        use crate::{
            damage::DamageState,
            headless_app_with_damage,
            plugins::robot::DriveInput,
            robotics::{MK1, Robot},
        };

        let mut preset: serde_json::Value =
            serde_json::from_str(include_str!("../../assets/damage/f07-endurance.json")).unwrap();
        preset["drop"] = serde_json::json!({"height_m": 1.});
        let registry = MaterialRegistry::default();
        let robot = Robot::load(MK1, &registry).unwrap();
        let mut app = headless_app_with_damage(
            WorldConfig::forest(12345),
            registry,
            robot,
            DamageConfig::from_json(&preset.to_string()).unwrap(),
        );
        app.world_mut().resource_mut::<SimConfig>().gravity = 0.;
        for _ in 0..120 {
            app.update();
        }
        let damage = app.world().resource::<DamageState>();
        let state = damage.endurance.as_ref().unwrap();
        for history in state.wheels.iter().map(|w| &w.joint).chain(&state.rails) {
            assert_eq!((history.cycles, history.damage), (0., 0.), "{history:?}");
        }

        app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        for _ in 0..120 {
            app.update();
        }
        let world = app.world_mut();
        let mut wheels = world.query_filtered::<&Velocity, With<Wheel>>();
        assert_eq!(
            wheels
                .iter(world)
                .filter(|v| v.angular.x.abs() > 10.)
                .count(),
            4
        );
        let state = world.resource::<DamageState>().endurance.as_ref().unwrap();
        for w in &state.wheels {
            assert_eq!(w.wear.friction_work_j, 0.);
            assert_eq!(w.wear.tread_loss_mm, 0.);
            assert_eq!(w.motor.heat_input_j, 0.);
        }

        world.resource_mut::<SimConfig>().gravity = 9.81;
        for _ in 0..180 {
            app.update();
        }
        let state = app
            .world()
            .resource::<DamageState>()
            .endurance
            .as_ref()
            .unwrap();
        for w in &state.wheels {
            assert!(w.wear.tread_loss_mm > 0.);
            assert!(w.wear.bearing_wear > 0.);
            assert!(w.motor.heat_input_j > 0.);
        }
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
        let signed1 = 10. * (middle - falling.linear.y + 9.81 * SUBSTEP_DT);
        let signed2 = 10. * (v - middle + 9.81 * SUBSTEP_DT);
        assert!((samples.endurance(wheel, 1).vertical_ns - signed1).abs() < 0.001);
        assert!((samples.endurance(wheel, 2).vertical_ns - signed2).abs() < 0.001);
        let (expected1, expected2) = (signed1.abs(), signed2.abs());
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
