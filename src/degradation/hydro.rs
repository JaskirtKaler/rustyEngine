//! C06 hydrostatic columns. Integrate along the most vertical body axis so
//! side-on and inverted boxes keep displacing their own immersed volume.
use super::{
    WaterState,
    fluid::Fluid,
    mass::{HOUSING_CENTER, HOUSING_SIZE},
};
use crate::{WorldConfig, robotics::Robot};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

#[derive(Default)]
struct Loads {
    force: ExternalForce,
    displaced: f32,
    flooded: f32,
    drag: Vec3,
}

struct Bath<'a> {
    world: &'a WorldConfig,
    fluid: Fluid,
    gravity: f32,
    pose: &'a Transform,
    center: Vec3,
    velocity: &'a Velocity,
}

impl Bath<'_> {
    fn add_box(&self, loads: &mut Loads, offset: Vec3, size: Vec3, open_fraction: f32) {
        let up = self.pose.rotation.inverse() * Vec3::Y;
        let axis = up.abs().max_position();
        let i = (axis + 1) % 3;
        let j = (axis + 2) % 3;
        // Four quarter centers at modest tilt. Refine the footprint for
        // large tilt, when the horizontal waterline can cross several faces.
        let n = if up.y > 0.94 { 2 } else { 6 };
        let weight = 1. / (n * n) as f32;
        let height = size[axis] * up[axis].abs();
        for a in 0..n {
            for b in 0..n {
                let mut p = offset;
                p[i] += size[i] * ((a as f32 + 0.5) / n as f32 - 0.5);
                p[j] += size[j] * ((b as f32 + 0.5) / n as f32 - 0.5);
                let at = self.pose.transform_point(p);
                let Some(layer) = self.world.sample(at.x, at.z).fluid else {
                    continue;
                };
                let wet = ((layer.level - at.y) / height + 0.5).clamp(0., 1.);
                if wet == 0. {
                    continue;
                }
                // Center of the submerged segment, including negative axes.
                p[axis] -= 0.5 * size[axis] * up[axis].signum() * (1. - wet);
                let point = self.pose.transform_point(p);
                let gross = size.element_product() * wet * weight;
                let displacement = gross * (1. - open_fraction);
                let lift = self.fluid.density_kg_m3 * self.gravity * displacement;
                let v = self.velocity.linear_velocity_at_point(point, self.center);
                // Projected box area normal to the relative velocity.
                let normal = (self.pose.rotation.inverse() * v.normalize_or_zero()).abs();
                let area = normal.dot(Vec3::new(size.y * size.z, size.x * size.z, size.x * size.y));
                let drag = -0.5
                    * self.fluid.density_kg_m3
                    * self.fluid.drag
                    * area
                    * wet
                    * weight
                    * v.length()
                    * v;
                loads.force += ExternalForce::at_point(Vec3::Y * lift + drag, point, self.center);
                loads.displaced += displacement;
                loads.flooded += gross * open_fraction;
                loads.drag += drag;
            }
        }
    }
}

pub(crate) fn loads(
    world: &WorldConfig,
    robot: &Robot,
    pose: &Transform,
    velocity: &Velocity,
    gravity: f32,
    water: &mut WaterState,
) -> ExternalForce {
    let center = robot.hull_inertia.map_or(pose.translation, |m| {
        pose.transform_point(m.local_center_of_mass)
    });
    let bath = Bath {
        world,
        fluid: water.fluid,
        gravity,
        pose,
        center,
        velocity,
    };
    let mut out = Loads::default();
    bath.add_box(&mut out, Vec3::ZERO, robot.hull_size, 0.);
    // Separate volumes. Two litres exchange freely after a breach. The
    // other six retain water as cargo inside the displaced envelope.
    bath.add_box(
        &mut out,
        HOUSING_CENTER,
        HOUSING_SIZE,
        if water.seal_breached { 0.25 } else { 0. },
    );
    water.displaced_l = out.displaced * 1000.;
    water.free_flood_l = out.flooded * 1000.;
    water.lift_n = out.displaced * water.fluid.density_kg_m3 * gravity;
    water.drag_n = out.drag.length();
    water.peak_lift_n = water.peak_lift_n.max(water.lift_n);
    water.peak_drag_n = water.peak_drag_n.max(water.drag_n);
    out.force
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        degradation::fluid::WaterKind, materials::MaterialRegistry, plugins::terrain::WATER_LEVEL,
    };
    fn probe(rotation: Quat, y: f32, open: f32, density: f32) -> Loads {
        let mut fluid = Fluid::resolve(WaterKind::Freshwater, MaterialRegistry::reference());
        fluid.density_kg_m3 = density;
        let pose = Transform::from_xyz(0., WATER_LEVEL + y, -10.).with_rotation(rotation);
        let bath = Bath {
            world: &WorldConfig::default(),
            fluid,
            gravity: 9.81,
            pose: &pose,
            center: pose.translation,
            velocity: &Velocity::linear(Vec3::NEG_Z * 2.),
        };
        let mut out = Loads::default();
        bath.add_box(&mut out, Vec3::ZERO, HOUSING_SIZE, open);
        out
    }
    #[test]
    fn half_submersion_in_every_orientation_and_separate_free_void() {
        for roll in [
            0.,
            0.2,
            0.8,
            std::f32::consts::FRAC_PI_2,
            std::f32::consts::PI,
        ] {
            let q = Quat::from_rotation_z(roll);
            let sealed = probe(q, 0., 0., 1000.);
            let breached = probe(q, 0., 0.25, 1000.);
            assert!((sealed.displaced - 0.004).abs() < 1e-7);
            assert!((breached.displaced - 0.003).abs() < 1e-7);
            assert!((breached.flooded - 0.001).abs() < 1e-7);
            assert_eq!(probe(q, 0.4, 0., 1000.).displaced, 0.);
            let full = probe(q, -0.4, 0.25, 1000.);
            assert!((full.displaced - 0.006).abs() < 1e-7 && (full.flooded - 0.002).abs() < 1e-7);
        }
    }
    #[test]
    fn density_only_scales_lift_and_quadratic_drag() {
        let a = probe(Quat::IDENTITY, 0., 0., 1000.);
        let b = probe(Quat::IDENTITY, 0., 0., 1025.);
        assert!((a.force.force.y - 39.24).abs() < 1e-4);
        assert!((a.drag.z - 36.).abs() < 1e-4);
        assert!(b.force.force.abs_diff_eq(a.force.force * 1.025, 1e-4));
    }
}
