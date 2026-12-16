//! Blender's Y-up glTF exporter already maps (x,y,z) to (x,z,-y).
//! Bake parent transforms here once, never rotate again in either runner.
use super::{SCHEMA_VERSION, definition::Definition};
use crate::materials::MaterialId;
use bevy::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Rig {
    pub schema_version: u32,
    pub definition_sha256: String,
    pub model_sha256: String,
    pub nodes: BTreeMap<String, Frame>,
}

/// Visuals below either Empty follow the corresponding bracket. Their mass
/// and collision geometry still belong to the chassis.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum SensorHead {
    Lidar,
    Camera,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Frame {
    /// None for calibration markers, 0 for chassis, 1..=4 for wheel slots.
    pub body: Option<usize>,
    position_m: [f32; 3],
    rotation_xyzw: [f32; 4],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<SensorHead>,
    #[serde(skip_serializing_if = "Option::is_none")]
    material_id: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    part_id: Option<String>,
}

impl Frame {
    pub fn pose(&self) -> Transform {
        Transform::from_translation(self.position_m.into())
            .with_rotation(Quat::from_array(self.rotation_xyzw))
    }
    pub fn check_assignment(
        &self,
        node: &str,
        material: MaterialId,
        part: Option<&str>,
    ) -> Result<(), String> {
        if let Some(id) = &self.material_id
            && id != material.id()
        {
            return Err(format!(
                "{node}.extras.material_id {id} conflicts with {}",
                material.id()
            ));
        }
        if let Some(id) = &self.part_id
            && let Some(expected) = part
            && id != expected
        {
            return Err(format!(
                "{node}.extras.part_id {id} conflicts with {expected}"
            ));
        }
        Ok(())
    }
}

impl Rig {
    pub fn frame(&self, name: &str, body: Option<usize>) -> Result<&Frame, String> {
        let node = self
            .nodes
            .get(name)
            .ok_or_else(|| format!("missing node {name}"))?;
        if node.body != body {
            return Err(format!("node {name} belongs to the wrong body"));
        }
        Ok(node)
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != SCHEMA_VERSION {
            return Err("unsupported rig schema, reimport the robot".into());
        }
        let mut meshes = [false; 5];
        for (name, frame) in &self.nodes {
            let pose = frame.pose();
            if !pose.translation.is_finite() || !pose.rotation.is_normalized() {
                return Err(format!("{name} invalid rigid frame"));
            }
            if frame.sensor.is_some() && frame.body != Some(0) {
                return Err(format!("{name} sensor geometry must belong to the chassis"));
            }
            if let Some(slot) = frame.body {
                let present = meshes
                    .get_mut(slot)
                    .ok_or_else(|| format!("{name} invalid body index"))?;
                *present |= frame.mesh.is_some();
            } else if frame.mesh.is_some() {
                return Err(format!("{name} mesh is outside the assembly"));
            }
        }
        if let Some(missing) = meshes.iter().position(|v| !v) {
            return Err(format!("no visual mesh for body slot {missing}"));
        }
        for (name, expected) in [
            ("Axis_Right", Vec3::X * 0.7),
            ("Axis_Forward", Vec3::NEG_Z * 1.1),
            ("Axis_Up", Vec3::Y * 0.8),
        ] {
            if !self
                .frame(name, None)?
                .pose()
                .translation
                .abs_diff_eq(expected, 1e-5)
            {
                return Err(format!(
                    "{name} expected {expected:?} m, apply scale and export Y-up exactly once"
                ));
            }
        }
        Ok(())
    }

    pub fn resolve(
        def: &Definition,
        glb: &gltf::Gltf,
        definition_sha256: String,
        model_sha256: String,
    ) -> Result<Self, String> {
        let scene = glb.default_scene().ok_or("GLB needs a default scene")?;
        let mut roots = scene.nodes();
        let root = roots.next().ok_or("empty GLB scene")?;
        if root.name() != Some(def.root.as_str()) || roots.next().is_some() {
            return Err(format!("expected a single root {}", def.root));
        }
        let mut nodes = BTreeMap::new();
        let mut visited = BTreeSet::new();
        let mut stack = vec![(root, Transform::IDENTITY, None, None, 1)];
        while let Some((node, parent, owner, parent_sensor, depth)) = stack.pop() {
            if depth > 32 {
                return Err("GLB node hierarchy exceeds 32 levels".into());
            }
            let name = node
                .name()
                .filter(|n| !n.trim().is_empty())
                .ok_or_else(|| format!("unnamed GLB node {}", node.index()))?;
            if !super::name_ok(name) || node.extras().as_ref().is_some_and(|x| x.get().len() > 4096)
            {
                return Err(format!(
                    "nodes[{}] invalid name or extras over 4096 bytes",
                    node.index()
                ));
            }
            if !visited.insert(node.index()) || nodes.contains_key(name) {
                return Err(format!("duplicate or cyclic GLB node {name}"));
            }
            let matrix = Mat4::from_cols_array_2d(&node.transform().matrix());
            // Never decompose a mirrored or sheared matrix into a plausible axle.
            let basis = Mat3::from_mat4(matrix);
            if !matrix.is_finite()
                || (basis.determinant() - 1.).abs() > 1e-5
                || !(basis.transpose() * basis).abs_diff_eq(Mat3::IDENTITY, 1e-5)
                || !matrix.row(3).abs_diff_eq(Vec4::W, 1e-5)
            {
                return Err(format!(
                    "{name} mirrored or non-unit transform, apply scale before export"
                ));
            }
            let local = Transform::from_translation(matrix.w_axis.truncate())
                .with_rotation(Quat::from_mat3(&basis).normalize());
            let pose = parent * local;
            let body = def.bodies().position(|id| id == name);
            if body.is_some() && owner.is_some() {
                return Err(format!("{name} cannot be parented to another rigid body"));
            }
            let body = body.or(owner);
            let sensor = def.sensor_head(name).or(parent_sensor);
            let extras = node
                .extras()
                .as_ref()
                .map(|x| serde_json::from_str::<serde_json::Value>(x.get()))
                .transpose()
                .map_err(|e| format!("{name}.extras {e}"))?;
            let extra = |key: &str| {
                extras
                    .as_ref()
                    .and_then(|v| v.get(key))
                    .map(|v| {
                        v.as_str()
                            .filter(|s| super::name_ok(s))
                            .map(str::to_owned)
                            .ok_or_else(|| {
                                format!(
                                    "{name}.extras.{key} must be a single line of at most 128 bytes"
                                )
                            })
                    })
                    .transpose()
            };
            nodes.insert(
                name.to_owned(),
                Frame {
                    body,
                    position_m: pose.translation.to_array(),
                    rotation_xyzw: pose.rotation.normalize().to_array(),
                    mesh: node.mesh().map(|m| m.index()),
                    sensor: sensor.filter(|_| node.mesh().is_some()),
                    material_id: extra("material_id")?,
                    part_id: extra("part_id")?,
                },
            );
            stack.extend(
                node.children()
                    .map(|child| (child, pose, body, sensor, depth + 1)),
            );
        }
        if visited.len() != glb.nodes().len() {
            return Err("all GLB nodes must belong to the default scene".into());
        }
        let rig = Self {
            schema_version: SCHEMA_VERSION,
            definition_sha256,
            model_sha256,
            nodes,
        };
        rig.validate()?;
        Ok(rig)
    }
}
