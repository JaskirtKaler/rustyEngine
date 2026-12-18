//! Simulation owner. Only RGB and a fresh copy of the public scan cross into
//! the policy. Motor state and poses stay here for labels and evaluation.
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    adaptive::Scan,
    agent::{ACTION_TICKS, TIME_LIMIT},
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    mission::{Choice, GOAL_XZ, RADIUS_M, Trial},
    plugins::{
        robot::{DriveInput, Rover},
        sensors::LidarScan,
    },
    robotics::{MK1, Robot},
    sim_state::SimControl,
    training_camera::Camera,
};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Case {
    Protected,
    Wet,
    Leak,
    Flood,
    Left,
    Right,
    RecoveryFresh,
    RecoverySea,
}
impl Case {
    fn config(self) -> Result<DamageConfig, String> {
        DamageConfig::from_json(match self {
            Self::Protected => include_str!("../../assets/damage/e08-protected.json"),
            Self::Wet => include_str!("../../assets/damage/e08-wet.json"),
            Self::Leak => include_str!("../../assets/damage/e08-leak.json"),
            Self::Flood => include_str!("../../assets/damage/e08-flood.json"),
            Self::Left => include_str!("../../assets/damage/e08-left.json"),
            Self::Right => {
                let mut preset: serde_json::Value =
                    serde_json::from_str(include_str!("../../assets/damage/e08-left.json"))
                        .map_err(|e| e.to_string())?;
                preset["electrical"]["drive_enabled"] = serde_json::json!([true, false]);
                return DamageConfig::from_json(&preset.to_string());
            }
            Self::RecoveryFresh => return Trial::Fresh.config(),
            Self::RecoverySea => return Trial::Sea.config(),
        })
    }
}

pub struct Sim {
    app: App,
    camera: Camera,
    rover: Entity,
}

#[derive(Serialize, Clone, Copy, Debug)]
pub struct Truth {
    pub tick: u64,
    pub drive: [bool; 2],
    pub lidar: bool,
    pub x: f32,
    pub z: f32,
    pub energy_wh: f64,
    pub goal_m: f32,
    pub yaw: f32,
    pub latch: Option<u64>,
}
impl Truth {
    pub fn end(self) -> bool {
        self.goal_m <= RADIUS_M || self.tick >= TIME_LIMIT
    }
}

impl Sim {
    pub fn new(seed: u64, case: Case) -> Result<Self, String> {
        let cfg = case.config()?;
        let materials = MaterialRegistry::default();
        let robot = Robot::load(MK1, &materials)?;
        let forest = WorldConfig::forest(seed);
        let mut app = headless_app_with_damage(forest, materials, robot, cfg);
        let w = app.world_mut();
        let rover = w
            .query_filtered::<Entity, With<Rover>>()
            .single(w)
            .map_err(|e| e.to_string())?;
        let mut sim = Self {
            app,
            camera: Camera::new(&forest),
            rover,
        };
        // The two rollover tests start the adaptive driver on the same handoff
        // as the fixed driver. The mission fixture owns the landing and pivot.
        if matches!(case, Case::RecoverySea | Case::RecoveryFresh) {
            for action in 0..43 {
                sim.step(Choice::Continue.input(action * ACTION_TICKS + 1));
            }
        }
        Ok(sim)
    }
    pub fn truth(&self) -> Truth {
        let w = self.app.world();
        let t = w.resource::<SimControl>().tick;
        let d = w.resource::<DamageState>();
        let p = d.power.as_deref().unwrap();
        let pose = w.get::<Transform>(self.rover).unwrap();
        Truth {
            tick: t,
            drive: p.drive_online,
            lidar: p.sensors.lidar,
            x: pose.translation.x,
            z: pose.translation.z,
            energy_wh: p.used_wh,
            goal_m: GOAL_XZ.distance(pose.translation.xz()),
            yaw: pose.forward().x.atan2(-pose.forward().z).to_degrees(),
            latch: p.protection.left_latch_tick,
        }
    }
    pub fn sensors(&mut self) -> Result<(Vec<u8>, Scan), String> {
        let w = self.app.world_mut();
        let rgb = self.camera.capture(w).ok_or("Camera unavailable")?;
        let s = w.resource::<LidarScan>();
        let scan = Scan {
            lidar_m: s.distances.map(Option::unwrap_or_default),
            lidar_valid: s.distances.map(|d| d.is_some()),
            lidar_age_ticks: s
                .sample_tick
                .map_or(-1, |t| (w.resource::<SimControl>().tick - t) as i64),
        };
        Ok((rgb, scan))
    }
    pub fn step(&mut self, input: DriveInput) -> Truth {
        *self.app.world_mut().resource_mut::<DriveInput>() = input;
        for _ in 0..ACTION_TICKS {
            self.app.update();
            if self.truth().end() {
                break;
            }
        }
        self.truth()
    }
}
