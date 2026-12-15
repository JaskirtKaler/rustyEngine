//! Differential drive rover. The chassis and wheels are five independent rigid
//! bodies. Only cosmetic parts are parented in Bevy's transform hierarchy.

use crate::{
    sim_state::{DT, SimSet},
    world::{SPAWN, WorldConfig},
};
use std::f32::consts::FRAC_PI_2;

use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

pub const LIDAR_MOUNT: Vec3 = Vec3::new(0.0, 0.48, 0.0);
/// Optical center in the chassis frame. Local -Z is forward, +Y is up.
#[cfg(feature = "viewer")]
pub const CAMERA_MOUNT: Vec3 = Vec3::new(0., 0.44, -0.65);
#[cfg(feature = "viewer")]
pub const CAMERA_PITCH: f32 = -9_f32.to_radians();
pub(super) const HULL_SIZE: Vec3 = Vec3::new(1.04, 0.32, 1.56);
pub(super) const HULL_MASS: f32 = 88.0;
pub(super) const WHEEL_MASS: f32 = 6.0;
pub(super) const RADIUS: f32 = 0.32;
pub(super) const WIDTH: f32 = 0.24;
const HALF_TRACK: f32 = 0.68;
const STALL_TORQUE: f32 = 95.0; // N m per geared motor
const FREE_SPEED: f32 = 15.0; // rad/s
const TOP_SPEED: f32 = FREE_SPEED * RADIUS; // m/s at the tread
// Torque per rad/s of wheel speed error. All three modes have the same
// torque ceiling. A stiff zero-speed servo resists rollback on slopes.
const DRIVE_GAIN: f32 = STALL_TORQUE / FREE_SPEED;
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
pub struct Wheel {
    /// −1 on the left, +1 on the right.
    pub side: f32,
    /// Local axle coordinate in metres, negative at the front.
    pub axle_z: f32,
}

impl Wheel {
    fn anchor(&self) -> Vec3 {
        Vec3::new(HALF_TRACK * self.side, -0.20, self.axle_z)
    }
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
    fn target_speed(&self, wheel: &Wheel) -> f32 {
        // A wheel spinning about local −X drives forward.
        (wheel.side * self.differential - self.common).clamp(-FREE_SPEED, FREE_SPEED)
    }
}

impl Steering {
    fn targets(&mut self, input: DriveInput, forward: f32, yaw: f32) -> MotorTargets {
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
                common: FREE_SPEED * throttle,
                differential: 0.,
                gain: if throttle == 0. {
                    BRAKE_GAIN
                } else {
                    DRIVE_GAIN
                },
            };
        }

        // Request a faster pivot than a moving turn. Reduce yaw at speed.
        // A fixed-axle rover must skid sideways to turn. Add a smooth bias
        // for tire scrub and correct the remaining error from measured yaw.
        let max_rate = (1.85 - 0.45 * throttle.abs() - 0.09 * forward.abs()).max(0.7);
        let desired = self.turn * max_rate;
        let scrub = SCRUB_SPEED * (8. * desired).tanh();
        let differential = HALF_TRACK * desired + YAW_GAIN * (desired - yaw) + scrub;

        // Back off the common demand during acceleration so both motors
        // don't saturate at equal torque. At full throttle allow only a
        // small reversal of the inside wheel. With no throttle, pivot freely.
        let drive = throttle * (TOP_SPEED - 2.3 * self.turn.abs());
        let common = forward + 0.32 * (drive - forward);
        let moving_limit = (common.abs() + 0.55 * self.turn.abs()).min(MAX_DIFF);
        let budget = MAX_DIFF.lerp(moving_limit, throttle.abs());
        let differential = differential.clamp(-budget, budget);
        // Reserve the same headroom on both sides before mixing.
        let limit = TOP_SPEED - differential.abs();
        MotorTargets {
            common: common.clamp(-limit, limit) / RADIUS,
            differential: differential / RADIUS,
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
pub fn spawn_robot(mut commands: Commands, world: Res<WorldConfig>) {
    let height = world.sample(SPAWN.x, SPAWN.y).height;
    let origin = Vec3::new(SPAWN.x, height + RADIUS + 0.20, SPAWN.y);
    let hull = commands
        .spawn((
            Rover,
            Steering::default(),
            DriveTelemetry::default(),
            Transform::from_translation(origin),
            RigidBody::Dynamic,
            Collider::cuboid(HULL_SIZE.x * 0.5, HULL_SIZE.y * 0.5, HULL_SIZE.z * 0.5),
            ColliderMassProperties::Mass(HULL_MASS),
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
        Collider::round_cylinder(WIDTH * 0.5 - 0.02, RADIUS - 0.02, 0.02),
    )]);
    for axle_z in [-0.54, 0.54] {
        for side in [-1.0, 1.0] {
            let wheel = Wheel { side, axle_z };
            let anchor = wheel.anchor();
            let hinge = RevoluteJointBuilder::new(Vec3::X)
                .local_anchor1(anchor)
                .contacts_enabled(false)
                .motor_model(MotorModel::ForceBased)
                .motor_velocity(0.0, BRAKE_GAIN)
                .motor_max_force(STALL_TORQUE);
            commands.spawn((
                wheel,
                Transform::from_translation(origin + anchor),
                RigidBody::Dynamic,
                tire.clone(),
                ColliderMassProperties::Mass(WHEEL_MASS),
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
}

fn body_rates(pose: &Transform, velocity: &Velocity) -> (f32, f32) {
    (
        velocity.linear.dot(*pose.forward()),
        -velocity.angular.dot(*pose.up()),
    )
}

/// Only the wheel motors apply drive torque. Rapier enforces the torque
/// limits and resolves traction, including when the tires leave the ground.
fn drive_motors(
    input: Res<DriveInput>,
    rover: Single<(&Transform, &Velocity, &mut Steering), With<Rover>>,
    mut wheels: Query<(&Wheel, &mut ImpulseJoint)>,
) {
    let (pose, velocity, mut steering) = rover.into_inner();
    let (forward, yaw) = body_rates(pose, velocity);
    let targets = steering.targets(*input, forward, yaw);
    for (wheel, mut joint) in &mut wheels {
        if let TypedJoint::RevoluteJoint(hinge) = &mut joint.data {
            hinge.set_motor_velocity(targets.target_speed(wheel), targets.gain);
        }
    }
}

/// A surface under a tire can be several metres away in deep water.
/// Count actual solver loads once per wheel, including at tile seams.
fn measure_drive(
    context: ReadRapierContext,
    world: Res<WorldConfig>,
    rover: Single<(&Transform, &Velocity, &mut DriveTelemetry), With<Rover>>,
    wheels: Query<Entity, With<Wheel>>,
) -> Result {
    let (pose, velocity, mut data) = rover.into_inner();
    let p = pose.translation;
    let patch = world.sample(p.x, p.z);
    let heading = pose.forward().xz().normalize_or_zero();
    (data.forward_speed, data.yaw_rate) = body_rates(pose, velocity);
    data.grade = -heading.dot(patch.normal.xz()) / patch.normal.y;
    data.water_depth = patch
        .water
        .map_or(0., |level| (level - patch.height).max(0.));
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
        mut meshes: ResMut<Assets<Mesh>>,
        mut materials: ResMut<Assets<StandardMaterial>>,
        bodies: Query<Entity, Added<Rover>>,
        wheels: Query<(Entity, &Wheel), Added<Wheel>>,
    ) {
        if bodies.is_empty() && wheels.is_empty() {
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
            part(&block, &frame, HULL_SIZE, Vec3::ZERO);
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
            part(&drum, &frame, Vec3::new(0.158, 0.16, 0.158), LIDAR_MOUNT);
            part(&drum, &lens, Vec3::new(0.16, 0.055, 0.16), LIDAR_MOUNT);
            // Place the optics on the forward deck, ahead of the scanner.
            // Only visual proxies have children so the physics order stays stable.
            let tilt = Quat::from_rotation_x(CAMERA_PITCH);
            part(
                &block,
                &frame,
                Vec3::new(0.09, 0.22, 0.10),
                Vec3::new(0., 0.32, -0.55),
            );
            for (material, size, offset) in [
                (&frame, Vec3::new(0.24, 0.145, 0.14), 0.102),
                (&alloy, Vec3::new(0.13, 0.105, 0.024), 0.027),
                (&lens, Vec3::new(0.092, 0.076, 0.014), 0.008),
            ] {
                commands.spawn((
                    ChildOf(entity),
                    Mesh3d(block.clone()),
                    MeshMaterial3d(material.clone()),
                    Transform::from_translation(CAMERA_MOUNT + tilt * Vec3::Z * offset)
                        .with_rotation(tilt)
                        .with_scale(size),
                ));
            }
        }
        for (body, wheel) in &wheels {
            let entity = commands
                .spawn((BodyVisual(body), Transform::IDENTITY, Visibility::default()))
                .id();
            for (radius, width, color) in [
                (RADIUS - 0.014, WIDTH, &rubber),
                (0.18, WIDTH + 0.01, &alloy),
                (0.13, WIDTH + 0.02, &frame),
                (0.075, WIDTH + 0.03, &amber),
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
                    Transform::from_translation(rotation * Vec3::Y * (RADIUS - 0.014))
                        .with_rotation(rotation * Quat::from_rotation_y(wheel.side * 0.16))
                        .with_scale(Vec3::new(WIDTH, 0.028, 0.065)),
                ));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let mut steering = Steering::default();
        let forward = steering.targets(forward, 0., 0.);
        let pivot = steering.targets(pivot, 0., 0.);
        let idle = steering.targets(DriveInput::default(), 0., 0.);
        assert_eq!(forward.target_speed(&left), -FREE_SPEED);
        assert_eq!(forward.target_speed(&right), -FREE_SPEED);
        assert!(pivot.target_speed(&left) < 0.0);
        assert_eq!(pivot.target_speed(&right), -pivot.target_speed(&left));
        assert_eq!(idle.target_speed(&left), 0.0);
    }
}
