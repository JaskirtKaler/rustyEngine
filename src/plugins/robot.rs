//! Differential drive rover. The chassis and wheels are five independent rigid
//! bodies. Only cosmetic parts are parented in Bevy's transform hierarchy.

use crate::{
    materials::MaterialId,
    plugins::contacts::{ColliderMaterial, TireContacts},
    robotics::Robot,
    sim_state::{DT, SimSet},
    world::{SPAWN, WorldConfig},
};
use std::f32::consts::FRAC_PI_2;

use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

// Retain the reference mount constants at their original public paths.
pub use crate::robotics::LIDAR_MOUNT;
#[cfg(feature = "viewer")]
pub use crate::robotics::{CAMERA_MOUNT, CAMERA_PITCH};

// Torque per rad/s of wheel speed error. All three modes have the same
// torque ceiling. A stiff zero-speed servo resists rollback on slopes.
const TURN_GAIN: f32 = 25.0;
const BRAKE_GAIN: f32 = 600.0;

/// Normalized actuator inputs. Positive throttle drives toward local −Z.
/// Positive turn rotates the nose right, including in reverse.
#[derive(Resource, Default, Clone, Copy)]
pub struct DriveInput {
    pub throttle: f32,
    pub turn: f32,
}

#[derive(Component)]
pub struct Rover;

/// Ground truth at the last physics step. Both rates use the chassis frame.
#[derive(Component, Default, Debug)]
pub struct DriveTelemetry {
    pub forward_speed: f32, // m/s
    pub yaw_rate: f32,      // rad/s, positive right
    /// Rise over horizontal run in the heading direction, positive uphill.
    pub grade: f32,
    /// Water surface to bed under the chassis centre, in metres.
    pub water_depth: f32,
    /// Number of tires carrying a vertical contact impulse.
    pub loaded_wheels: usize,
}

#[derive(Component)]
#[require(TireContacts)]
pub struct Wheel {
    /// −1 on the left, +1 on the right.
    pub side: f32,
    /// Local axle coordinate in metres, negative at the front.
    pub axle_z: f32,
}

impl Wheel {
    /// Stable assembly slot, independent of spawn and contact order.
    pub fn slot(&self) -> usize {
        usize::from(self.axle_z > 0.) * 2 + usize::from(self.side > 0.)
    }
}

/// Rapier reports velocity at the mass center. The chassis frame, sensor
/// frames and buoyancy probes are located relative to the geometry center.
pub(super) fn center_of_mass(robot: &Robot, pose: &Transform) -> Vec3 {
    robot.hull_inertia.map_or(pose.translation, |mass| {
        pose.transform_point(mass.local_center_of_mass)
    })
}

/// Stored on the chassis so a new episode starts with centred steering.
#[derive(Component, Default)]
struct Steering {
    turn: f32,
}

/// Common and differential axle speeds in rad/s.
struct MotorTargets {
    common: f32,
    differential: f32,
    gain: f32,
}

impl MotorTargets {
    fn target_speed(&self, wheel: &Wheel, free_speed: f32) -> f32 {
        // A wheel spinning about local −X drives forward.
        (wheel.side * self.differential - self.common).clamp(-free_speed, free_speed)
    }
}

impl Steering {
    fn targets(
        &mut self,
        input: DriveInput,
        forward: f32,
        yaw: f32,
        robot: &Robot,
    ) -> MotorTargets {
        const MAX_DIFF: f32 = 3.0; // m/s per side
        const YAW_GAIN: f32 = 2.0; // m/s per rad/s of yaw error
        const SCRUB_SPEED: f32 = 0.85; // m/s
        let throttle = input.throttle.clamp(-1., 1.);
        let turn = input.turn.clamp(-1., 1.);
        // Full lock in 0.14 s, release in 0.06 s, independent of frame rate.
        let step = if turn == 0. { 16. } else { 7. } * DT;
        self.turn += (turn - self.turn).clamp(-step, step);
        if self.turn == 0. {
            return MotorTargets {
                common: robot.free_speed * throttle,
                differential: 0.,
                gain: if throttle == 0. {
                    BRAKE_GAIN
                } else {
                    robot.torque / robot.free_speed
                },
            };
        }

        // Request a faster pivot than a moving turn. Reduce yaw at speed.
        // A fixed-axle rover must skid sideways to turn. Add a smooth bias
        // for tire scrub and correct the remaining error from measured yaw.
        let max_rate = (1.85 - 0.45 * throttle.abs() - 0.09 * forward.abs()).max(0.7);
        let desired = self.turn * max_rate;
        let scrub = SCRUB_SPEED * (8. * desired).tanh();
        let half_track = (robot.anchors[1].x - robot.anchors[0].x) * 0.5;
        let differential = half_track * desired + YAW_GAIN * (desired - yaw) + scrub;

        // Back off the common demand during acceleration so both motors
        // don't saturate at equal torque. At full throttle allow only a
        // small reversal of the inside wheel. With no throttle, pivot freely.
        let top_speed = robot.free_speed * robot.radius;
        let drive = throttle * (top_speed - 2.3 * self.turn.abs()).max(0.);
        let common = forward + 0.32 * (drive - forward);
        let moving_limit = (common.abs() + 0.55 * self.turn.abs()).min(MAX_DIFF);
        let budget = MAX_DIFF.lerp(moving_limit, throttle.abs()).min(top_speed);
        let differential = differential.clamp(-budget, budget);
        // Reserve the same headroom on both sides before mixing.
        let limit = top_speed - differential.abs();
        MotorTargets {
            common: common.clamp(-limit, limit) / robot.radius,
            differential: differential / robot.radius,
            gain: TURN_GAIN,
        }
    }
}

pub struct RobotPlugin;

impl Plugin for RobotPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DriveInput>()
            .add_systems(PostStartup, spawn_robot)
            .add_systems(FixedUpdate, drive_motors.in_set(SimSet::Loads))
            .add_systems(FixedUpdate, measure_drive.in_set(SimSet::Sense));
    }
}

/// Create the entire joint assembly at rest on the launch pad.
pub fn spawn_robot(mut commands: Commands, world: Res<WorldConfig>, robot: Res<Robot>) {
    // A wider assembly can extend beyond the flat launch pad.
    let height = robot
        .anchors
        .iter()
        .map(|a| world.sample(SPAWN.x + a.x, SPAWN.y + a.z).height + robot.radius - a.y)
        .reduce(f32::max)
        .unwrap();
    let origin = Vec3::new(SPAWN.x, height, SPAWN.y);
    let half = robot.hull_size * 0.5;
    let hull_mass = robot.hull_inertia.map_or(
        ColliderMassProperties::Mass(robot.hull_mass),
        ColliderMassProperties::MassProperties,
    );
    let hull = commands
        .spawn((
            Rover,
            ColliderMaterial::Solid(robot.hull_material),
            Steering::default(),
            DriveTelemetry::default(),
            Transform::from_translation(origin),
            RigidBody::Dynamic,
            Collider::cuboid(half.x, half.y, half.z),
            hull_mass,
            Velocity::zero(),
            ExternalForce::default(),
            AdditionalSolverIterations(4),
            Sleeping::disabled(),
        ))
        .id();

    // Rapier cylinders point up by default. Rotate just the shape into
    // the axle frame so both bodies use the same local X hinge axis.
    let tire = Collider::compound(vec![(
        Vec3::ZERO,
        Quat::from_rotation_z(FRAC_PI_2),
        Collider::round_cylinder(robot.width * 0.5 - 0.02, robot.radius - 0.02, 0.02),
    )]);
    for anchor in robot.anchors {
        let wheel = Wheel {
            side: anchor.x.signum(),
            axle_z: anchor.z,
        };
        let hinge = RevoluteJointBuilder::new(Vec3::X)
            .local_anchor1(anchor)
            .contacts_enabled(false)
            .motor_model(MotorModel::ForceBased)
            .motor_velocity(0.0, BRAKE_GAIN)
            .motor_max_force(robot.torque);
        commands.spawn((
            wheel,
            Transform::from_translation(origin + anchor),
            RigidBody::Dynamic,
            tire.clone(),
            ColliderMaterial::Solid(MaterialId::TireRubber),
            ActiveHooks::empty(),
            ColliderMassProperties::Mass(robot.wheel_mass),
            Friction {
                coefficient: 1.0,
                combine_rule: CoefficientCombineRule::Multiply,
            },
            Velocity::zero(),
            ImpulseJoint::new(hull, hinge),
            ExternalForce::default(),
            ExternalImpulse::default(),
            Sleeping::disabled(),
        ));
    }
}

fn body_rates(pose: &Transform, velocity: &Velocity, robot: &Robot) -> (f32, f32) {
    let linear = velocity.linear_velocity_at_point(pose.translation, center_of_mass(robot, pose));
    (
        linear.dot(*pose.forward()),
        -velocity.angular.dot(*pose.up()),
    )
}

/// Route commands to the E08 power supply or to Rapier's velocity motors.
/// In both cases Rapier resolves traction and airborne wheel motion.
fn drive_motors(
    input: Res<DriveInput>,
    mut damage: ResMut<crate::damage::DamageState>,
    robot: Res<Robot>,
    rover: Single<(&Transform, &Velocity, &mut Steering), With<Rover>>,
    mut wheels: Query<(&Wheel, &mut ImpulseJoint), Without<crate::damage::DriveDisconnected>>,
) {
    let (pose, velocity, mut steering) = rover.into_inner();
    let (forward, yaw) = body_rates(pose, velocity, &robot);
    let targets = steering.targets(*input, forward, yaw, &robot);
    for (wheel, mut joint) in &mut wheels {
        if let TypedJoint::RevoluteJoint(hinge) = &mut joint.data {
            if let Some(bus) = &mut damage.power {
                // E08 coasts at neutral. The metered actuator supplies the
                // entire torque, including the equal chassis reaction.
                let gain = if input.throttle == 0. && input.turn == 0. {
                    0.
                } else {
                    targets.gain
                };
                bus.command(
                    wheel.slot(),
                    -targets.target_speed(wheel, robot.free_speed),
                    gain,
                );
                hinge.set_motor_velocity(0., 0.).set_motor_max_force(0.);
                continue;
            }
            if let Some(history) = &damage.endurance {
                hinge.set_motor_max_force(
                    robot.torque * history.drive_fraction(wheel.slot()) as f32,
                );
            }
            hinge.set_motor_velocity(targets.target_speed(wheel, robot.free_speed), targets.gain);
        }
    }
}

/// A surface under a tire can be several metres away in deep water.
/// Count actual solver loads once per wheel, including at tile seams.
fn measure_drive(
    context: ReadRapierContext,
    world: Res<WorldConfig>,
    robot: Res<Robot>,
    rover: Single<(&Transform, &Velocity, &mut DriveTelemetry), With<Rover>>,
    wheels: Query<Entity, (With<Wheel>, Without<crate::damage::Detached>)>,
) -> Result {
    let (pose, velocity, mut data) = rover.into_inner();
    let p = pose.translation;
    let patch = world.sample(p.x, p.z);
    let heading = pose.forward().xz().normalize_or_zero();
    (data.forward_speed, data.yaw_rate) = body_rates(pose, velocity, &robot);
    data.grade = -heading.dot(patch.normal.xz()) / patch.normal.y;
    data.water_depth = patch.fluid_depth();
    let context = context.single()?;
    data.loaded_wheels = wheels
        .iter()
        .filter(|&wheel| {
            context
                .contact_pairs_with(wheel)
                .any(|pair| pair.total_impulse().y.abs() > 1e-4)
        })
        .count();
    Ok(())
}

#[cfg(feature = "viewer")]
pub use view::RobotViewPlugin;

#[cfg(feature = "viewer")]
mod view {
    use super::*;
    use crate::robotics::view::SensorVisual;
    use bevy::input::InputSystems;
    use bevy_egui::input::EguiWantsInput;

    pub struct RobotViewPlugin;

    impl Plugin for RobotViewPlugin {
        fn build(&self, app: &mut App) {
            app.add_systems(PreUpdate, read_keyboard.after(InputSystems))
                .add_systems(Update, (attach_visuals, sync_visuals).chain());
        }
    }

    /// Sample once before the frame's fixed ticks. Editing an inspector
    /// value releases the controls even if a drive key was already held.
    fn read_keyboard(
        keys: Res<ButtonInput<KeyCode>>,
        ui: Option<Res<EguiWantsInput>>,
        mut input: ResMut<DriveInput>,
        mut removed_rovers: RemovedComponents<Rover>,
        mut held_at_reset: Local<Vec<KeyCode>>,
        #[cfg(feature = "agent-viewer")] panel: Option<
            Res<crate::plugins::ui::agent_panel::AgentPanel>,
        >,
    ) {
        #[cfg(feature = "agent-viewer")]
        if let Some(panel) = panel
            && (panel.approved || panel.just_released)
        {
            *held_at_reset = keys.get_pressed().copied().collect();
            return;
        }
        // Do not reapply the previous episode's commands. Each key becomes
        // available independently when released, including during a pause.
        if removed_rovers.read().next().is_some() {
            *held_at_reset = keys.get_pressed().copied().collect();
        }
        held_at_reset.retain(|&k| keys.pressed(k) && !keys.just_released(k));
        if ui.is_some_and(|ui| ui.wants_any_keyboard_input()) {
            *input = DriveInput::default();
            return;
        }
        let key = |code| f32::from(keys.pressed(code) && !held_at_reset.contains(&code));
        input.throttle = key(KeyCode::KeyW) - key(KeyCode::KeyS);
        let fine = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        input.turn = (key(KeyCode::KeyD) - key(KeyCode::KeyA)) * if fine { 0.5 } else { 1. };
    }

    #[derive(Component)]
    struct BodyVisual(Entity);

    /// Keep render hierarchies off rigid bodies. Adding children directly
    /// changes ECS storage order and can change Rapier's contact solve order.
    fn sync_visuals(
        mut commands: Commands,
        bodies: Query<&Transform, Without<BodyVisual>>,
        mut visuals: Query<(Entity, &BodyVisual, &mut Transform)>,
    ) {
        for (entity, source, mut pose) in &mut visuals {
            if let Ok(body) = bodies.get(source.0) {
                *pose = *body;
            } else {
                commands.entity(entity).despawn();
            }
        }
    }

    /// Draw a sealed equipment deck, lights, LiDAR, hubs and treads.
    /// Share two unit meshes across the whole assembly on each spawn.
    fn attach_visuals(
        mut commands: Commands,
        robot: Res<Robot>,
        mut meshes: ResMut<Assets<Mesh>>,
        mut materials: ResMut<Assets<StandardMaterial>>,
        bodies: Query<Entity, Added<Rover>>,
        wheels: Query<(Entity, &Wheel), Added<Wheel>>,
    ) {
        if robot.imported() || (bodies.is_empty() && wheels.is_empty()) {
            return;
        }
        let block = meshes.add(Cuboid::default());
        let drum = meshes.add(Cylinder::new(1.0, 1.0).mesh().resolution(24));
        let mut paint = |r, g, b| materials.add(StandardMaterial::from(Color::srgb_u8(r, g, b)));
        let amber = paint(255, 154, 25);
        let frame = paint(39, 48, 59);
        let rubber = paint(20, 24, 30);
        let alloy = paint(187, 202, 208);
        let lens = paint(35, 238, 241);
        let headlamp = paint(245, 253, 255);
        let tail = paint(243, 54, 34);

        for body in &bodies {
            let entity = commands
                .spawn((BodyVisual(body), Transform::IDENTITY, Visibility::default()))
                .id();
            let mut part = |mesh: &Handle<Mesh>, color: &Handle<StandardMaterial>, size, at| {
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(mesh.clone()),
                    MeshMaterial3d(color.clone()),
                    Transform::from_translation(at).with_scale(size),
                ));
            };
            part(&block, &frame, robot.hull_size, Vec3::ZERO);
            part(&block, &amber, Vec3::new(1.05, 0.22, 1.44), Vec3::Y * 0.10);
            part(&block, &frame, Vec3::new(0.69, 0.08, 0.80), Vec3::Y * 0.25);
            for side in [-1.0, 1.0] {
                part(
                    &block,
                    &alloy,
                    Vec3::new(0.045, 0.04, 1.30),
                    Vec3::new(side * 0.43, 0.23, 0.0),
                );
                for (end, color) in [(-1.0, &headlamp), (1.0, &tail)] {
                    part(
                        &block,
                        color,
                        Vec3::new(0.22, 0.065, 0.035),
                        Vec3::new(side * 0.32, 0.085, end * 0.78),
                    );
                }
            }
            part(&drum, &alloy, Vec3::new(0.072, 0.14, 0.072), Vec3::Y * 0.35);
            // Place the optics on the forward deck, ahead of the scanner.
            // Only visual proxies have children so the physics order stays stable.
            part(
                &block,
                &frame,
                Vec3::new(0.09, 0.22, 0.10),
                Vec3::new(0., 0.32, -0.55),
            );
            for (mesh, color, size, at) in [
                (&drum, &frame, Vec3::new(0.158, 0.16, 0.158), Vec3::ZERO),
                (&drum, &lens, Vec3::new(0.16, 0.055, 0.16), Vec3::ZERO),
                (
                    &block,
                    &amber,
                    Vec3::new(0.022, 0.006, 0.062),
                    Vec3::new(0., 0.082, -0.103),
                ),
            ] {
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(mesh.clone()),
                    MeshMaterial3d(color.clone()),
                    SensorVisual::lidar(Transform::from_translation(at).with_scale(size)),
                ));
            }
            for (material, size, offset) in [
                (&frame, Vec3::new(0.24, 0.145, 0.14), 0.102),
                (&alloy, Vec3::new(0.13, 0.105, 0.024), 0.027),
                (&lens, Vec3::new(0.092, 0.076, 0.014), 0.008),
            ] {
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(block.clone()),
                    MeshMaterial3d(material.clone()),
                    SensorVisual::camera(
                        Transform::from_translation(Vec3::Z * offset).with_scale(size),
                    ),
                ));
            }
        }
        for (body, wheel) in &wheels {
            let entity = commands
                .spawn((BodyVisual(body), Transform::IDENTITY, Visibility::default()))
                .id();
            for (radius, width, color) in [
                (robot.radius - 0.014, robot.width, &rubber),
                (0.18, robot.width + 0.01, &alloy),
                (0.13, robot.width + 0.02, &frame),
                (0.075, robot.width + 0.03, &amber),
            ] {
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(drum.clone()),
                    MeshMaterial3d(color.clone()),
                    Transform::from_rotation(Quat::from_rotation_z(FRAC_PI_2))
                        .with_scale(Vec3::new(radius, width, radius)),
                ));
            }
            for tooth in 0..16 {
                let rotation = Quat::from_rotation_x(std::f32::consts::TAU * tooth as f32 / 16.0);
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(block.clone()),
                    MeshMaterial3d(frame.clone()),
                    Transform::from_translation(rotation * Vec3::Y * (robot.radius - 0.014))
                        .with_rotation(rotation * Quat::from_rotation_y(wheel.side * 0.16))
                        .with_scale(Vec3::new(robot.width, 0.028, 0.065)),
                ));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changed_assembly_reaches_the_colliders_and_motors_once() {
        let mut robot = Robot::default();
        robot.radius = 0.4;
        robot.anchors.iter_mut().for_each(|a| a.y = -0.25);
        robot.wheel_mass = 4.;
        robot.hull_mass = 60.;
        robot.hull_inertia = Some(MassProperties {
            mass: 60.,
            local_center_of_mass: Vec3::X * 0.05,
            principal_inertia: Vec3::new(13., 16., 8.),
            ..default()
        });
        robot.torque = 40.;
        robot.free_speed = 8.;
        let mut app = crate::headless_app_with_robot(WorldConfig::default(), default(), robot);
        let world = app.world_mut();
        let pose = world
            .query_filtered::<&Transform, With<Rover>>()
            .single(world)
            .unwrap();
        assert!((pose.translation.y - 0.65).abs() < 1e-6);
        world.resource_mut::<DriveInput>().throttle = 1.;
        app.update();
        let world = app.world_mut();
        let hull = world
            .query_filtered::<&ReadMassProperties, With<Rover>>()
            .single(world)
            .unwrap();
        assert!((hull.mass - 60.).abs() < 1e-4);
        assert!(hull.local_center_of_mass.abs_diff_eq(Vec3::X * 0.05, 1e-5));
        assert!(
            hull.principal_inertia
                .abs_diff_eq(Vec3::new(13., 16., 8.), 1e-4)
        );
        let mut wheels =
            world.query_filtered::<(&ReadMassProperties, &ImpulseJoint), With<Wheel>>();
        assert_eq!(wheels.iter(world).count(), 4);
        for (mass, joint) in wheels.iter(world) {
            assert!((mass.mass - 4.).abs() < 1e-4);
            let TypedJoint::RevoluteJoint(hinge) = &joint.data else {
                panic!("expected a wheel hinge")
            };
            assert_eq!(hinge.local_anchor1().y, -0.25);
            let motor = hinge.motor().unwrap();
            assert_eq!((motor.max_force, motor.target_vel), (40., -8.));
        }
    }

    #[test]
    fn drive_and_pivot_respect_axle_directions() {
        let left = Wheel {
            side: -1.0,
            axle_z: -0.54,
        };
        let right = Wheel {
            side: 1.0,
            axle_z: -0.54,
        };
        let forward = DriveInput {
            throttle: 1.0,
            turn: 0.0,
        };
        let pivot = DriveInput {
            throttle: 0.0,
            turn: 1.0,
        };
        let mut robot = Robot::default();
        // A slower motor must also respect its speed limit during a pivot.
        for speed in [15.0, 1.0] {
            robot.free_speed = speed;
            let mut steering = Steering::default();
            let straight = steering.targets(forward, 0., 0., &robot);
            let turn = steering.targets(pivot, 0., 0., &robot);
            let idle = steering.targets(DriveInput::default(), 0., 0., &robot);
            assert_eq!(straight.target_speed(&left, speed), -speed);
            assert_eq!(straight.target_speed(&right, speed), -speed);
            assert!(turn.target_speed(&left, speed) < 0.0);
            assert_eq!(
                turn.target_speed(&right, speed),
                -turn.target_speed(&left, speed)
            );
            assert_eq!(idle.target_speed(&left, speed), 0.0);
        }
    }
}
