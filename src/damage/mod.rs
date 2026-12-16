//! D03 impact recording and replaceable attachments. Only completed fixed
//! ticks change condition. Rendering, capture and observation are read-only.
mod config;
mod events;
pub(crate) mod fixture;
pub(crate) mod substeps;

use crate::{
    WorldConfig,
    materials::MaterialRegistry,
    plugins::robot::{Wheel, spawn_robot},
    robotics::Robot,
    sim_state::{HZ, SimControl, SimSet},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
pub use config::{DamageConfig, VERSION};
pub use events::{Impact, Object, Part};
use serde::Serialize;
use std::collections::{BTreeMap, VecDeque};

#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct ApplyDamage;

/// This remains a Wheel for environmental loads, rendering and episode cleanup.
#[derive(Component)]
pub struct Detached;

#[derive(Component)]
pub struct DriveDisconnected;

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Effect {
    Detach,
    Disconnect,
    Bracket {
        lidar_yaw_deg: f32,
        camera_yaw_deg: f32,
        lidar_failed: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Transition {
    pub event_id: u64,
    pub part: Part,
    pub impact_tick: u64,
    pub effective_tick: u64,
    pub measured_ns: f32,
    pub limit_ns: f32,
    pub effect: Effect,
}

#[derive(Resource, Default)]
pub struct DamageState {
    initial: Option<fixture::InitialState>,
    events: VecDeque<Impact>,
    total: u64,
    // Last loaded substep, indexed independently of ECS/Rapier handles.
    active: BTreeMap<(Part, Object), u64>,
    // At most one coupling and mount per wheel, and one bracket per rover.
    transitions: VecDeque<Transition>,
    applied: usize,
    detached: [bool; 4],
    lidar_yaw_deg: f32,
    camera_yaw_deg: f32,
    lidar_failed: bool,
}

impl DamageState {
    pub fn events(&self) -> &VecDeque<Impact> {
        &self.events
    }
    pub fn transitions(&self) -> &VecDeque<Transition> {
        &self.transitions
    }
    pub fn pending_count(&self) -> usize {
        self.transitions.len() - self.applied
    }
    pub fn detached_count(&self) -> usize {
        self.detached.iter().filter(|&&v| v).count()
    }
    pub fn is_detached(&self, slot: usize) -> bool {
        self.detached[slot]
    }
    pub fn attached_mass(&self, robot: &Robot) -> f32 {
        robot.mass() - robot.wheel_mass * self.detached_count() as f32
    }
    pub fn lidar_failed(&self) -> bool {
        self.lidar_failed
    }

    /// Known offsets for isolated target/optics checks, in chassis axes.
    pub fn with_brackets(lidar_yaw_deg: f32, camera_yaw_deg: f32, lidar_failed: bool) -> Self {
        Self {
            lidar_yaw_deg,
            camera_yaw_deg,
            lidar_failed,
            ..default()
        }
    }

    pub fn lidar(&self, robot: &Robot) -> Transform {
        yaw(robot.lidar, self.lidar_yaw_deg)
    }
    pub fn camera(&self, robot: &Robot) -> Transform {
        yaw(robot.camera, self.camera_yaw_deg)
    }

    /// Allocated history buffers only, excluding ECS and scratch storage.
    pub fn log_bytes(&self) -> usize {
        self.events.capacity() * size_of::<Impact>()
            + self.transitions.capacity() * size_of::<Transition>()
    }

    pub fn report(
        &self,
        config: &DamageConfig,
        world: &WorldConfig,
        robot: &Robot,
        registry: &MaterialRegistry,
        tick: u64,
    ) -> serde_json::Value {
        serde_json::json!({
            "version": VERSION,
            "source": "D03 synthetic test limits, uncalibrated",
            "settings": config.0,
            "world": format!("{:?}",world.environment).to_lowercase(),
            "world_version": world.version, "seed": world.seed,
            "robot": robot.id(),
            "robot_source": robot.source_hashes().map(|(definition,glb)| serde_json::json!({
                "definition_sha256": definition, "glb_sha256": glb
            })),
            "material_preset": registry.preset(),
            "initial": self.initial, "tick_hz": HZ, "substeps": 2, "tick": tick,
            "attached_mass_kg": self.attached_mass(robot),
            "events_evicted": self.total - self.events.len() as u64,
            "events": self.events, "transitions": self.transitions, "pending": self.pending_count()
        })
    }
}

fn yaw(mut mount: Transform, degrees: f32) -> Transform {
    if degrees != 0. {
        mount.rotation = Quat::from_rotation_y(-degrees.to_radians()) * mount.rotation;
    }
    mount
}

pub(crate) struct DamagePlugin;
impl Plugin for DamagePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DamageConfig>()
            .init_resource::<DamageState>()
            .add_plugins(substeps::SubstepPlugin)
            .add_systems(PostStartup, fixture::prepare.after(spawn_robot))
            .configure_sets(FixedUpdate, ApplyDamage.before(SimSet::Loads))
            .add_systems(
                FixedUpdate,
                (
                    apply.in_set(ApplyDamage),
                    events::reduce
                        .after(PhysicsSet::Writeback)
                        .before(SimSet::Sense),
                )
                    .run_if(|settings: Res<DamageConfig>| settings.enabled()),
            );
    }
}

fn apply(
    mut commands: Commands,
    mut state: ResMut<DamageState>,
    clock: Res<SimControl>,
    mut wheels: Query<(Entity, &Wheel, &mut ImpulseJoint)>,
) {
    while let Some(change) = state.transitions.get(state.applied).copied() {
        assert_eq!(change.effective_tick, clock.tick + 1);
        match change.effect {
            Effect::Bracket {
                lidar_yaw_deg,
                camera_yaw_deg,
                lidar_failed,
            } => {
                state.lidar_yaw_deg = lidar_yaw_deg;
                state.camera_yaw_deg = camera_yaw_deg;
                state.lidar_failed = lidar_failed;
            }
            effect => {
                let (entity, wheel, mut joint) = wheels
                    .iter_mut()
                    .find(|(_, w, _)| Part::wheel(w) == change.part)
                    .expect("an attached wheel until the effective tick");
                if effect == Effect::Detach {
                    // Rapier sync_removals runs before the next solve. Keep
                    // this body's mass, collider and both velocity components.
                    commands
                        .entity(entity)
                        .remove::<ImpulseJoint>()
                        .insert(Detached);
                    state.detached[wheel.slot()] = true;
                } else if let TypedJoint::RevoluteJoint(hinge) = &mut joint.data {
                    hinge.set_motor_velocity(0., 0.).set_motor_max_force(0.);
                    commands.entity(entity).insert(DriveDisconnected);
                }
            }
        }
        state.applied += 1;
    }
}
