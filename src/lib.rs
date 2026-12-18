//! Fixed-step simulation shared by both runners. One world unit is one metre.
pub mod adaptive;
pub mod agent;
pub mod damage;
pub mod degradation;
pub mod electrical;
pub mod endurance;
pub mod files;
pub mod frame;
pub mod materials;
pub mod mission;
pub mod obstacles;
pub mod plugins;
pub mod robotics;
pub mod sim_state;
pub mod training_camera;
pub mod world;

pub use world::WorldConfig;

use bevy::prelude::*;
use bevy::time::{TimeSystems, TimeUpdateStrategy};
use bevy_rapier3d::prelude::*;
use plugins::{
    contacts::MaterialHooks,
    physics_modules::RoboticsPhysicsPlugin,
    robot::{DriveInput, RobotPlugin, Rover, Wheel, spawn_robot},
    sensors::{ImuReading, LidarScan, SensorsPlugin},
    terrain::TerrainPlugin,
};
use sim_state::{DT, HZ, SimConfig, SimControl, SimSet};

pub struct CoreSimPlugin;

/// Input from an approved viewer connection must precede both reset and the clock.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct SimulationControl;

impl Plugin for CoreSimPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<materials::MaterialRegistry>()
            .init_resource::<robotics::Robot>()
            .init_resource::<SimConfig>()
            .init_resource::<SimControl>()
            .insert_resource(Time::<Fixed>::from_hz(HZ as f64))
            .insert_resource(TimestepMode::Fixed {
                dt: DT,
                substeps: 2,
            })
            .add_plugins((
                damage::DamagePlugin,
                TerrainPlugin,
                RobotPlugin,
                RoboticsPhysicsPlugin,
                SensorsPlugin,
            ))
            .add_systems(PreStartup, frame::assemble)
            // Register the static course before adding the rover. Otherwise
            // viewer-only archetypes can reorder floor and tire contacts.
            .add_systems(
                PostStartup,
                RapierPhysicsPlugin::<MaterialHooks>::get_systems(PhysicsSet::SyncBackend)
                    .before(spawn_robot),
            )
            .add_systems(
                First,
                (
                    plugins::streaming::check_source.after(SimulationControl),
                    (
                        reset_physics_backend,
                        reset_episode,
                        plugins::streaming::prepare_spawn,
                        RapierPhysicsPlugin::<MaterialHooks>::get_systems(PhysicsSet::SyncBackend),
                        spawn_robot,
                        damage::fixture::prepare,
                        degradation::prepare
                            .run_if(|preset: Res<damage::DamageConfig>| preset.water().is_some()),
                    )
                        .chain()
                        .run_if(|control: Res<SimControl>| control.reset_requested),
                    update_clock,
                )
                    .chain()
                    .before(TimeSystems),
            )
            .configure_sets(FixedUpdate, SimSet::Loads.before(PhysicsSet::SyncBackend))
            .configure_sets(FixedUpdate, SimSet::Sense.after(PhysicsSet::Writeback))
            .add_systems(
                FixedUpdate,
                (
                    update_gravity.in_set(SimSet::Loads),
                    advance_tick.after(SimSet::Sense),
                ),
            );
    }
}

/// Return a ready-to-step app at tick zero. Each subsequent update advances
/// one tick at default speed, independent of elapsed wall time.
pub fn headless_app() -> App {
    headless_app_with(WorldConfig::default())
}

/// Choose the world before any startup, registration or sensor sampling.
pub fn headless_app_with(config: WorldConfig) -> App {
    headless_app_with_materials(config, materials::MaterialRegistry::default())
}

/// Install a validated physical preset before constructing any colliders.
pub fn headless_app_with_materials(
    config: WorldConfig,
    materials: materials::MaterialRegistry,
) -> App {
    headless_app_with_robot(config, materials, robotics::Robot::default())
}

/// Install the selected assembly before streaming, collider creation and sensor setup.
pub fn headless_app_with_robot(
    config: WorldConfig,
    materials: materials::MaterialRegistry,
    robot: robotics::Robot,
) -> App {
    headless_app_with_damage(config, materials, robot, damage::DamageConfig::default())
}

/// Install the D03 preset before the first spawn, including its initial pose.
pub fn headless_app_with_damage(
    config: WorldConfig,
    materials: materials::MaterialRegistry,
    robot: robotics::Robot,
    damage: damage::DamageConfig,
) -> App {
    let mut app = App::new();
    app.insert_resource(damage);
    app.insert_resource(config)
        .insert_resource(materials)
        .insert_resource(robot);
    app.add_plugins((MinimalPlugins, TransformPlugin, CoreSimPlugin))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.finish();
    app.cleanup();
    // Establish the clock origin and run Startup before accepting actions.
    app.update();
    app
}

/// Scale the number of fixed ticks, never the step size. A paused frame adds
/// zero elapsed time. A step deposits exactly one tick in the accumulator.
fn update_clock(
    mut control: ResMut<SimControl>,
    mut clock: ResMut<Time<Virtual>>,
    mut fixed: ResMut<Time<Fixed>>,
) {
    if control.step_requested {
        control.step_requested = false;
        control.paused = true;
        let dt = fixed.timestep();
        fixed.accumulate_overstep(dt);
    }
    // Bevy clamps the scaled delta. Keep a 250 ms wall-time budget so that
    // 10× playback at 30 FPS can run all 40 requested ticks.
    clock.set_max_delta(std::time::Duration::from_millis(250).mul_f32(control.time_scale));
    clock.set_relative_speed(control.time_scale);
    if control.paused || control.reset_requested {
        // Ignore time spent rendering the previous episode's final frame.
        control.reset_requested = false;
        clock.pause();
    } else {
        clock.unpause();
    }
}

type EpisodeBody = Or<(
    With<Rover>,
    With<Wheel>,
    With<damage::fixture::Target>,
    With<obstacles::ChangedProp>,
)>;

/// Despawning the rover alone leaves Rapier's contact history and handle
/// allocation order in the next episode. Rebuild the default backend in
/// place so retained static geometry is registered before the new rover.
fn reset_physics_backend(
    mut commands: Commands,
    context: Single<(Entity, &RapierContextSimulation), With<DefaultRapierContext>>,
    objects: Query<(Entity, &RapierContextEntityLink)>,
) {
    let (id, previous) = context.into_inner();
    let mut simulation = RapierContextSimulation::default();
    simulation.integration_parameters = previous.integration_parameters;
    commands.entity(id).insert((
        simulation,
        RapierContextColliders::default(),
        RapierRigidBodySet::default(),
        RapierContextJoints::default(),
        SimulationToRenderTime::default(),
    ));
    for (entity, link) in &objects {
        if link.0 == id {
            commands.entity(entity).remove::<(
                RapierRigidBodyHandle,
                RapierColliderHandle,
                RapierImpulseJointHandle,
                RapierMultibodyJointHandle,
            )>();
        }
    }
}

/// Start with fresh joints, wheel speeds, sensor history and drive commands.
/// Keep the tuned environment, playback speed and pause state.
fn reset_episode(
    mut commands: Commands,
    bodies: Query<Entity, EpisodeBody>,
    damage: Res<damage::DamageState>,
    mut control: ResMut<SimControl>,
    mut fixed: ResMut<Time<Fixed>>,
) {
    for entity in &bodies {
        commands.entity(entity).despawn();
    }
    if let Some(w) = damage.water.as_ref() {
        commands.insert_resource(w.dry.clone());
    }
    commands.insert_resource(damage::DamageState::default());
    commands.insert_resource(damage::substeps::Samples::default());
    commands.insert_resource(DriveInput::default());
    commands.insert_resource(LidarScan::default());
    commands.insert_resource(ImuReading::default());
    control.tick = 0;
    control.step_requested = false;
    *fixed = Time::<Fixed>::from_hz(HZ as f64);
}

/// The same positive gravity magnitude drives Rapier and the buoyancy model.
fn update_gravity(config: Res<SimConfig>, mut contexts: Query<&mut RapierConfiguration>) {
    for mut context in &mut contexts {
        context.gravity = -Vec3::Y * config.gravity;
    }
}

/// Count completed physics updates, including the sensor sampling stage.
fn advance_tick(mut control: ResMut<SimControl>) {
    control.tick += 1;
}
