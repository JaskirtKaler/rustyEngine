//! The simulation consumes one validated engineering assembly per run.
//! The four wheel slots are always front left, front right, rear left, rear right.
use crate::materials::MaterialId;
use bevy::prelude::*;
use bevy_rapier3d::prelude::MassProperties;
use std::sync::Arc;

pub const SCHEMA_VERSION: u32 = 1;
pub const MK1: &str = "assets/robots/rover_mk1/robot.toml";

/// Reference mounts for the procedural assembly. Read the active Robot
/// resource for the mounts of an imported assembly.
pub const LIDAR_MOUNT: Vec3 = Vec3::new(0., 0.48, 0.);
pub const CAMERA_MOUNT: Vec3 = Vec3::new(0., 0.44, -0.65);
pub const CAMERA_PITCH: f32 = -9_f32.to_radians();

#[derive(Clone, Resource, Debug)]
pub struct Robot {
    pub hull_size: Vec3,
    pub hull_mass: f32,
    pub hull_inertia: Option<MassProperties>,
    pub hull_material: MaterialId,
    pub wheel_mass: f32,
    pub radius: f32,
    pub width: f32,
    pub anchors: [Vec3; 4],
    pub torque: f32,
    pub free_speed: f32,
    pub lidar: Transform,
    pub camera: Transform,
    pub imu: Transform,
    source: Option<Arc<Source>>,
}

impl Default for Robot {
    fn default() -> Self {
        Self {
            hull_size: Vec3::new(1.04, 0.32, 1.56),
            hull_mass: 88.,
            hull_inertia: None,
            hull_material: MaterialId::Aluminum6061T6,
            wheel_mass: 6.,
            radius: 0.32,
            width: 0.24,
            anchors: [
                Vec3::new(-0.68, -0.20, -0.54),
                Vec3::new(0.68, -0.20, -0.54),
                Vec3::new(-0.68, -0.20, 0.54),
                Vec3::new(0.68, -0.20, 0.54),
            ],
            torque: 95.,
            free_speed: 15.,
            lidar: Transform::from_translation(LIDAR_MOUNT),
            camera: Transform::from_translation(CAMERA_MOUNT)
                .with_rotation(Quat::from_rotation_x(CAMERA_PITCH)),
            imu: Transform::IDENTITY,
            source: None,
        }
    }
}

#[derive(Debug)]
struct Source {
    id: String,
    rig: Rig,
    rig_sha256: String,
    // Preserve the verified parts so a frame trial can replace the mass
    // override without a second filesystem read or a duplicate equipment list.
    mk1_parts: Option<Vec<mass::Part>>,
    #[cfg(feature = "viewer")]
    model: Vec<u8>,
}

impl Robot {
    pub fn imported(&self) -> bool {
        self.source.is_some()
    }

    pub fn id(&self) -> &str {
        self.source.as_ref().map_or("procedural", |s| &s.id)
    }

    pub fn mass(&self) -> f32 {
        self.hull_mass + 4. * self.wheel_mass
    }
}

mod definition;
mod geometry;
mod mass;
mod rig;
#[cfg(feature = "viewer")]
pub mod view;

use crate::{
    files::{self, label, sha256},
    materials::MaterialRegistry,
};
use definition::Definition;
use rig::Rig;

use std::{
    fs,
    path::{Path, PathBuf},
};

struct Inputs {
    definition: Definition,
    path: PathBuf,
    model: Vec<u8>,
    definition_sha256: String,
    model_sha256: String,
}

const GLB_BYTES: usize = 16 * 1024 * 1024;
const RIG_BYTES: usize = 1024 * 1024;
const REFERENCE: &str = include_str!("reference.sha256");

fn name_ok(name: &str) -> bool {
    name.len() <= 128 && !name.chars().any(char::is_control)
}

impl Inputs {
    fn read(path: &Path) -> Result<Self, String> {
        if path.extension().is_none_or(|ext| ext != "toml") || label(path).contains(':') {
            return Err("expected a .toml definition".into());
        }
        // Only the operator selects a directory. Resolve it once, then access
        // three regular sibling files. No package-provided subpaths or links.
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        let dir = fs::canonicalize(parent).map_err(|e| e.to_string())?;
        let path = dir.join(path.file_name().ok_or("missing definition filename")?);
        let raw = files::read_config(&path)?;
        let definition: Definition = toml::from_str(&raw).map_err(|e| {
            format!(
                "invalid robot TOML: {}",
                e.message().chars().take(160).collect::<String>()
            )
        })?;
        definition.validate()?;
        let model_name = Path::new(&definition.model);
        if model_name.file_name() != Some(model_name.as_os_str())
            || !name_ok(&definition.model)
            || definition.model.contains([':', '\\', '/'])
            || model_name.extension().is_none_or(|ext| ext != "glb")
        {
            return Err("model must name a sibling .glb file".into());
        }
        let model = files::read(&dir.join(model_name), GLB_BYTES)
            .map_err(|e| format!("{}: {e}", definition.model))?;
        Ok(Self {
            definition,
            path: path.with_extension("resolved.json"),
            definition_sha256: sha256(raw.as_bytes()),
            model_sha256: sha256(&model),
            model,
        })
    }

    fn bake(&self, materials: &MaterialRegistry) -> Result<Vec<u8>, String> {
        let glb =
            geometry::parse(&self.model).map_err(|e| format!("{}: {e}", self.definition.model))?;
        let rig = Rig::resolve(
            &self.definition,
            &glb,
            self.definition_sha256.clone(),
            self.model_sha256.clone(),
        )?;
        self.definition.assemble(&rig, materials)?;
        geometry::read(&glb)?;
        let mut output = serde_json::to_vec_pretty(&rig).map_err(|e| e.to_string())?;
        output.push(b'\n');
        if output.len() > RIG_BYTES {
            return Err("resolved rig exceeds 1 MiB".into());
        }
        Ok(output)
    }
}

impl Robot {
    /// Generate the physical frames and mesh bindings. The rig never caches
    /// material-dependent masses. Publish only a fully validated conversion.
    pub fn compile(
        path: impl AsRef<Path>,
        materials: &MaterialRegistry,
    ) -> Result<PathBuf, String> {
        let path = path.as_ref();
        let bake = || -> Result<PathBuf, String> {
            let inputs = Inputs::read(path)?;
            let output = inputs.bake(materials)?;
            files::write(&inputs.path, &output, true)
                .map_err(|e| format!("{}: {e}", label(&inputs.path)))?;
            Ok(path.with_extension("resolved.json"))
        };
        bake().map_err(|e| format!("{}: {e}", label(path)))
    }

    /// A bundled rig has an independent build-time fingerprint verified at
    /// release. For any other rig require a reproducible conversion before
    /// trusting its frames, even if both embedded source hashes look valid.
    pub fn load(path: impl AsRef<Path>, materials: &MaterialRegistry) -> Result<Self, String> {
        let path = path.as_ref();
        let load = || -> Result<Self, String> {
            let inputs = Inputs::read(path)?;
            let name = label(&inputs.path);
            let cache = files::read(&inputs.path, RIG_BYTES)
                .map_err(|e| format!("{name}: {e}, run the import_robot example"))?;
            let rig_sha256 = sha256(&cache);
            let rig: Rig = serde_json::from_slice(&cache).map_err(|e| format!("{name}: {e}"))?;
            if rig.definition_sha256 != inputs.definition_sha256
                || rig.model_sha256 != inputs.model_sha256
            {
                let changed = if rig.definition_sha256 != inputs.definition_sha256 {
                    "definition"
                } else {
                    "GLB"
                };
                return Err(format!(
                    "stale {name} ({changed} SHA-256 changed), rerun import_robot"
                ));
            }
            let bundled = REFERENCE
                .lines()
                .filter_map(|line| line.split_once("  "))
                .find_map(|(digest, file)| {
                    (file.ends_with(".resolved.json") && digest == rig_sha256).then_some(file)
                });
            if bundled.is_none() && cache != inputs.bake(materials)? {
                return Err(format!(
                    "{name}: resolved rig differs from source, rerun import_robot"
                ));
            }
            rig.validate()?;
            let mut robot = inputs.definition.assemble(&rig, materials)?;
            robot.source = Some(Arc::new(Source {
                id: inputs.definition.id,
                rig,
                rig_sha256,
                mk1_parts: (bundled == Some("assets/robots/rover_mk1/robot.resolved.json"))
                    .then_some(inputs.definition.parts),
                #[cfg(feature = "viewer")]
                model: inputs.model,
            }));
            Ok(robot)
        };
        load().map_err(|e| format!("{}: {e}", label(path)))
    }

    pub fn rig_sha256(&self) -> Option<&str> {
        self.source.as_ref().map(|s| s.rig_sha256.as_str())
    }

    pub fn source_hashes(&self) -> Option<(&str, &str)> {
        self.source.as_ref().map(|s| {
            (
                s.rig.definition_sha256.as_str(),
                s.rig.model_sha256.as_str(),
            )
        })
    }
}

#[cfg(test)]
mod tests;
