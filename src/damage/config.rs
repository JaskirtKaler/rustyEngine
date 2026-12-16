//! Explicit synthetic limits. Omitting a limit disables that failure mode.
use crate::materials::{Condition, MaterialId, MaterialRegistry};
use bevy::prelude::Resource;
use serde::{Deserialize, Serialize};

pub const VERSION: u32 = 1;

#[derive(Clone, Default, Resource)]
pub struct DamageConfig(pub(super) Option<Settings>);

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Settings {
    pub version: u32,
    pub drop: Option<DropFixture>,
    pub mount_limit_ns: Option<f32>,
    pub coupling_limit_ns: Option<f32>,
    pub bracket: Option<Bracket>,
}

/// One common replaceable sensor bracket. The impact at the body or tire is
/// a shock trigger. No strength or internal bracket stress is inferred.
#[derive(Clone, Copy, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Bracket {
    pub limit_ns: f32,
    #[serde(default)]
    pub lidar_yaw_deg: f32,
    #[serde(default)]
    pub camera_yaw_deg: f32,
    #[serde(default)]
    pub lidar_failed: bool,
}

#[derive(Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Shape {
    #[default]
    Terrain,
    Plate,
    Rock,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct DropFixture {
    pub height_m: f32,
    #[serde(default)]
    pub pitch_deg: f32,
    #[serde(default)]
    pub roll_deg: f32,
    #[serde(default)]
    pub velocity_mps: [f32; 3],
    #[serde(default)]
    pub angular_rad_s: [f32; 3],
    #[serde(default)]
    pub shape: Shape,
    pub material: Option<MaterialId>,
}

impl DamageConfig {
    pub fn enabled(&self) -> bool {
        self.0.is_some()
    }

    pub fn has_drop(&self) -> bool {
        self.0.as_ref().is_some_and(|s| s.drop.is_some())
    }

    #[cfg(feature = "viewer")]
    pub(crate) fn drop_label(&self) -> Option<String> {
        let d = self.0.as_ref()?.drop.as_ref()?;
        let target = match (d.shape, d.material) {
            (Shape::Rock, Some(m)) => format!("{} rock", m.id()),
            (Shape::Plate, Some(m)) => format!("{} plate", m.id()),
            _ => "terrain".to_owned(),
        };
        Some(format!("{:.2} m drop onto {target}", d.height_m))
    }

    pub fn from_json(json: &str) -> Result<Self, String> {
        let settings: Settings = serde_json::from_str(json).map_err(|e| e.to_string())?;
        if settings.version != VERSION {
            return Err(format!("expected damage version {VERSION}"));
        }
        for (name, limit) in [
            ("mount_limit_ns", settings.mount_limit_ns),
            ("coupling_limit_ns", settings.coupling_limit_ns),
            ("bracket.limit_ns", settings.bracket.map(|b| b.limit_ns)),
        ] {
            if limit.is_some_and(|v| !v.is_finite() || v <= 0.) {
                return Err(format!("{name} must be positive and finite in N·s"));
            }
        }
        if let Some(b) = settings.bracket {
            if !(b.lidar_yaw_deg.abs() <= 180. && b.camera_yaw_deg.abs() <= 180.) {
                return Err("bracket yaw must be within ±180 degrees".into());
            }
            if b.lidar_yaw_deg == 0. && b.camera_yaw_deg == 0. && !b.lidar_failed {
                return Err("bracket needs a yaw offset or lidar_failed".into());
            }
        }
        if let Some(d) = &settings.drop {
            if !(0.0..=10.).contains(&d.height_m) {
                return Err("drop.height_m must be in 0..=10".into());
            }
            if !(d.pitch_deg.abs() <= 180. && d.roll_deg.abs() <= 180.) {
                return Err("drop pitch and roll must be within ±180 degrees".into());
            }
            if d.velocity_mps
                .into_iter()
                .any(|v| !(-20.0..=20.).contains(&v))
                || d.angular_rad_s
                    .into_iter()
                    .any(|v| !(-10.0..=10.).contains(&v))
            {
                return Err("drop velocity components exceed ±20 m/s or ±10 rad/s".into());
            }
            match (d.shape, d.material) {
                (Shape::Terrain, None) => {}
                (Shape::Terrain, Some(_)) => return Err("terrain uses the world's material".into()),
                (_, Some(m))
                    if MaterialRegistry::reference()
                        .tire_properties(m, Condition::Dry)
                        .is_some() => {}
                _ => {
                    return Err(
                        "drop.material must be a registered tire support for plate or rock".into(),
                    );
                }
            }
        }
        Ok(Self(Some(settings)))
    }
}
