//! Engineering inputs. A mesh name or a shader does not assign mass or friction.
use super::{
    Robot, SCHEMA_VERSION, mass,
    rig::{Rig, SensorHead},
};
use crate::materials::{MaterialId, MaterialRegistry};
use bevy::prelude::*;
use serde::Deserialize;
use std::collections::BTreeSet;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Definition {
    schema_version: u32,
    pub id: String,
    pub model: String,
    pub root: String,
    drive: String,
    hull: Hull,
    wheel: Wheels,
    motor: Motor,
    mounts: Mounts,
    pub(super) parts: Vec<mass::Part>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Hull {
    node: String,
    material: MaterialId,
    size_m: [f32; 3],
    mass_override_kg: Option<f32>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Wheels {
    nodes: [String; 4],
    material: MaterialId,
    axis: [f32; 3],
    radius_m: f32,
    width_m: f32,
    mass_kg: f32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Motor {
    torque_nm: f32,
    free_speed_rad_s: f32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Mounts {
    lidar: String,
    camera: String,
    imu: String,
}

impl Definition {
    pub fn sensor_head(&self, name: &str) -> Option<SensorHead> {
        if name == self.mounts.lidar {
            Some(SensorHead::Lidar)
        } else if name == self.mounts.camera {
            Some(SensorHead::Camera)
        } else {
            None
        }
    }

    pub fn bodies(&self) -> impl Iterator<Item = &String> {
        std::iter::once(&self.hull.node).chain(&self.wheel.nodes)
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != SCHEMA_VERSION {
            return Err(format!("schema_version must be {SCHEMA_VERSION}"));
        }
        if self.id.trim().is_empty() || !super::name_ok(&self.id) || self.drive != "skid_steer" {
            return Err("expected a nonempty id and drive = skid_steer".into());
        }
        if self.hull.material == MaterialId::Freshwater
            || self.hull.material == MaterialId::Saltwater
        {
            return Err("hull.material must be a solid".into());
        }
        if self.wheel.material != MaterialId::TireRubber {
            return Err("wheel.material must be tire_rubber for the reference tire model".into());
        }
        if self.wheel.axis != [1., 0., 0.] {
            return Err("wheel.axis requires the positive X hinge axis".into());
        }
        for (field, value, min) in [
            ("wheel.radius_m", self.wheel.radius_m, 0.02),
            ("wheel.width_m", self.wheel.width_m, 0.04),
            ("wheel.mass_kg", self.wheel.mass_kg, 0.),
            ("motor.torque_nm", self.motor.torque_nm, 0.),
            ("motor.free_speed_rad_s", self.motor.free_speed_rad_s, 0.),
            (
                "hull.mass_override_kg",
                self.hull.mass_override_kg.unwrap_or(1.),
                0.,
            ),
        ] {
            if !value.is_finite() || value <= min {
                return Err(format!("{field} must be finite and greater than {min}"));
            }
        }
        if self.hull.size_m.iter().any(|d| !d.is_finite() || *d <= 0.) {
            return Err("hull.size_m must contain three positive finite dimensions".into());
        }
        let mut assigned = BTreeSet::new();
        for name in self.bodies().chain([
            &self.root,
            &self.mounts.lidar,
            &self.mounts.camera,
            &self.mounts.imu,
        ]) {
            if !super::name_ok(name) {
                return Err("body or mount name must be a single line of at most 128 bytes".into());
            }
            if name.trim().is_empty() || !assigned.insert(name) {
                return Err(format!("empty or duplicate body or mount node {name:?}"));
            }
        }
        let mut ids = BTreeSet::new();
        for (i, p) in self.parts.iter().enumerate() {
            if !super::name_ok(&p.id) || !super::name_ok(&p.node) {
                return Err(format!(
                    "parts[{i}] id and node must be single lines of at most 128 bytes"
                ));
            }
            if p.id.trim().is_empty() || !ids.insert(&p.id) || !assigned.insert(&p.node) {
                return Err(format!(
                    "parts[{i}] empty or duplicate id or conflicting node {}",
                    p.node
                ));
            }
        }
        Ok(())
    }

    pub fn assemble(&self, rig: &Rig, materials: &MaterialRegistry) -> Result<Robot, String> {
        let hull = rig.frame(&self.hull.node, Some(0))?;
        hull.check_assignment(&self.hull.node, self.hull.material, None)?;
        if !hull.pose().translation.abs_diff_eq(Vec3::ZERO, 1e-5)
            || !hull.pose().rotation.is_near_identity()
        {
            return Err(format!(
                "{} must be centered at the origin with rotation applied",
                self.hull.node
            ));
        }
        let mut anchors = [Vec3::ZERO; 4];
        for (i, name) in self.wheel.nodes.iter().enumerate() {
            let frame = rig.frame(name, Some(i + 1))?;
            frame.check_assignment(name, self.wheel.material, None)?;
            let pose = frame.pose();
            if !pose.right().abs_diff_eq(Vec3::X, 1e-5) {
                return Err(format!(
                    "{name} has a mirrored or misaligned axle, expected +X"
                ));
            }
            anchors[i] = pose.translation;
        }
        let [fl, fr, rl, rr] = anchors;
        if fl.x >= 0.
            || fl.z >= 0.
            || rl.z <= 0.
            || !fr.abs_diff_eq(Vec3::new(-fl.x, fl.y, fl.z), 1e-5)
            || !rl.abs_diff_eq(Vec3::new(fl.x, fl.y, rl.z), 1e-5)
            || !rr.abs_diff_eq(Vec3::new(-fl.x, fl.y, rl.z), 1e-5)
        {
            return Err("wheel.nodes must be FL, FR, RL, RR with equal track, level axles, +X right and -Z forward".into());
        }
        let mount = |name: &str| rig.frame(name, Some(0)).map(|n| n.pose());
        let lidar = mount(&self.mounts.lidar)?;
        let camera = mount(&self.mounts.camera)?;
        let imu = mount(&self.mounts.imu)?;
        if !imu.translation.abs_diff_eq(Vec3::ZERO, 1e-5) || !imu.rotation.is_near_identity() {
            return Err(
                "mounts.imu must be centered and aligned with the chassis in schema 1".into(),
            );
        }
        let mut poses = Vec::new();
        for (i, part) in self.parts.iter().enumerate() {
            let frame = rig
                .frame(&part.node, Some(0))
                .map_err(|e| format!("parts[{i}].node {e}"))?;
            frame.check_assignment(&part.node, part.material, Some(&part.id))?;
            poses.push(frame.pose());
        }
        // Validate all parts even when the reference box overrides their sum.
        let total = mass::aggregate(&self.parts, &poses, materials)?;
        let hull_mass = self.hull.mass_override_kg.unwrap_or(total.mass);
        let hull_inertia = self.hull.mass_override_kg.is_none().then_some(total);
        let robot = Robot {
            hull_size: self.hull.size_m.into(),
            hull_mass,
            hull_inertia,
            hull_material: self.hull.material,
            wheel_mass: self.wheel.mass_kg,
            radius: self.wheel.radius_m,
            width: self.wheel.width_m,
            anchors,
            torque: self.motor.torque_nm,
            free_speed: self.motor.free_speed_rad_s,
            lidar,
            camera,
            imu,
            source: None,
        };
        if !robot.mass().is_finite() || !(robot.radius * robot.free_speed).is_finite() {
            return Err("assembled mass or motor speed exceeds the simulation range".into());
        }
        // Keep the assembly and scanner inside the local streaming budget.
        let extent = robot
            .anchors
            .iter()
            .map(|p| p.length() + robot.radius + robot.width / 2.)
            .fold(robot.hull_size.length() / 2., f32::max)
            .max(lidar.translation.length())
            .max(camera.translation.length());
        if extent > crate::world::SIZE as f32 {
            return Err(
                "robot or mount extends beyond the one-tile radius supported by physical streaming"
                    .into(),
            );
        }
        Ok(robot)
    }
}
