//! Fixed parts contribute to one chassis rigid body. Wheel masses belong to
//! their own bodies and the visual meshes never contribute to either.
use super::Robot;
use crate::materials::{MaterialId, MaterialRegistry};
use bevy::{math::DVec3, prelude::*};
use bevy_rapier3d::{prelude::MassProperties, rapier::dynamics::MassProperties as RapierMass};
use serde::Deserialize;

#[derive(Clone, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Shape {
    Box,
    RectangularTube,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
enum MassSource {
    Measured,
    Geometry,
}

/// Dimensions in the part's local frame, with the tube bore along Z.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Part {
    pub id: String,
    pub node: String,
    pub material: MaterialId,
    shape: Shape,
    width_m: f64,
    height_m: f64,
    length_m: f64,
    wall_m: Option<f64>,
    mass_source: MassSource,
    mass_kg: Option<f64>,
}

impl Robot {
    /// Chassis-local centers of the MK1 rails, left then right. Gate the
    /// experiment on the verified rig, since user robots can share its ID.
    pub fn frame_centers(&self) -> Option<[Vec3; 2]> {
        let source = self.source.as_ref()?;
        source.mk1_parts.as_ref()?;
        let center = |name| Some(source.rig.frame(name, Some(0)).ok()?.pose().translation);
        Some([center("Frame_Left")?, center("Frame_Right")?])
    }

    /// Build a B05 variant from the original part list. Both rails replace
    /// their originals. The measured equipment and all four wheels stay put.
    pub fn with_frame(
        &self,
        material: MaterialId,
        wall_mm: u8,
        registry: &MaterialRegistry,
    ) -> Result<Self, String> {
        if !matches!(material, MaterialId::Aluminum6061T6 | MaterialId::Steel) {
            return Err("frame material must be aluminum_6061_t6 or steel_a36".into());
        }
        if !matches!(wall_mm, 3 | 5) {
            return Err("frame wall_mm must be 3 or 5".into());
        }
        let required = "frame experiment requires the reference rover_mk1";
        let source = self.source.as_ref().ok_or(required)?;
        let mut parts = source.mk1_parts.clone().ok_or(required)?;
        for name in ["Frame_Left", "Frame_Right"] {
            let rail = parts.iter_mut().find(|p| p.node == name).ok_or(required)?;
            if !matches!(rail.shape, Shape::RectangularTube)
                || !matches!(rail.mass_source, MassSource::Geometry)
                || [rail.width_m, rail.height_m, rail.length_m] != [0.040, 0.040, 1.40]
            {
                return Err(format!(
                    "{name} requires a 40 × 40 mm tube of length 1.40 m"
                ));
            }
            rail.material = material;
            rail.wall_m = Some(f64::from(wall_mm) / 1000.);
        }
        let poses = parts
            .iter()
            .map(|p| source.rig.frame(&p.node, Some(0)).map(|f| f.pose()))
            .collect::<Result<Vec<_>, _>>()?;
        let hull = aggregate(&parts, &poses, registry)?;
        Ok(Self {
            hull_mass: hull.mass,
            hull_inertia: Some(hull),
            ..self.clone()
        })
    }
}

impl Part {
    fn properties(
        &self,
        pose: &Transform,
        materials: &MaterialRegistry,
    ) -> Result<RapierMass, String> {
        for (field, value) in [
            ("width_m", self.width_m),
            ("height_m", self.height_m),
            ("length_m", self.length_m),
        ] {
            if !value.is_finite() || value <= 0. {
                return Err(format!("{field} must be finite and positive"));
            }
        }
        if !pose.translation.is_finite()
            || !pose.rotation.is_normalized()
            || !pose.scale.abs_diff_eq(Vec3::ONE, 1e-5)
        {
            return Err("node requires a finite rigid transform with applied scale".into());
        }
        if materials.fluid_properties(self.material).is_some() {
            return Err("material must be a solid".into());
        }
        let outer = DVec3::new(self.width_m, self.height_m, self.length_m);
        let inner = match (&self.shape, self.wall_m) {
            (Shape::Box, None) => DVec3::ZERO,
            (Shape::Box, Some(_)) => return Err("wall_m is invalid for a box".into()),
            (Shape::RectangularTube, None) => return Err("wall_m is required for a tube".into()),
            (Shape::RectangularTube, Some(t)) => {
                if !t.is_finite() || t <= 0. || 2. * t >= outer.x.min(outer.y) {
                    return Err("wall_m must be positive and leave an open bore".into());
                }
                outer - DVec3::new(2. * t, 2. * t, 0.)
            }
        };
        // Subtract the concentric void in f64 to retain thin-wall accuracy.
        let full = outer.element_product();
        let void = inner.element_product();
        let volume = full - void;
        if !volume.is_finite() || volume <= 0. {
            return Err("shape has invalid solid volume".into());
        }
        let mass = match (&self.mass_source, self.mass_kg) {
            (MassSource::Measured, Some(m)) => m,
            (MassSource::Measured, None) => {
                return Err("mass_kg is required for measured mass".into());
            }
            (MassSource::Geometry, Some(_)) => {
                return Err("mass_kg conflicts with mass_source = geometry".into());
            }
            (MassSource::Geometry, None) => {
                let density = materials.solid_density(self.material).ok_or_else(|| {
                    format!(
                        "material {} has no density for geometry mass",
                        self.material.id()
                    )
                })?;
                volume * f64::from(density)
            }
        };
        // Integrate x², y² and z² over the solid, assuming uniform density
        // even when its total mass was supplied by measurement.
        let q = (outer * outer * full - inner * inner * void) * (mass / (12. * volume));
        let inertia = DVec3::new(q.y + q.z, q.x + q.z, q.x + q.y).as_vec3();
        let mass = mass as f32;
        if !mass.is_finite() || mass <= 0. || !mass.recip().is_finite() {
            return Err("mass_kg must be finite and positive".into());
        }
        if !inertia.is_finite() || inertia.min_element() <= 0. || !inertia.recip().is_finite() {
            return Err("shape produces invalid principal inertia".into());
        }
        Ok(RapierMass::with_principal_inertia_frame(
            pose.translation,
            mass,
            inertia,
            pose.rotation,
        ))
    }
}

/// Poses are relative to the chassis origin. Rapier sums the first moments,
/// rotates each tensor and shifts it to the combined centre of mass.
pub(super) fn aggregate(
    parts: &[Part],
    poses: &[Transform],
    materials: &MaterialRegistry,
) -> Result<MassProperties, String> {
    if parts.is_empty() || parts.len() != poses.len() {
        return Err("parts must contain at least one fixed part and one pose per part".into());
    }
    let sum = parts
        .iter()
        .zip(poses)
        .enumerate()
        .map(|(i, (part, pose))| {
            part.properties(pose, materials)
                .map_err(|error| format!("parts[{i}].{error}"))
        })
        .sum::<Result<RapierMass, String>>()?;
    let hull = MassProperties::from_rapier(sum);
    if !hull.mass.is_finite()
        || hull.mass <= 0.
        || !hull.local_center_of_mass.is_finite()
        || !hull.principal_inertia.is_finite()
        || hull.principal_inertia.min_element() <= 0.
        || !hull.principal_inertia_local_frame.is_normalized()
    {
        return Err("parts produce invalid combined chassis mass properties".into());
    }
    Ok(hull)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block() -> Part {
        Part {
            id: "pack".into(),
            node: "Battery_Box".into(),
            material: MaterialId::Aluminum6061T6,
            shape: Shape::Box,
            width_m: 2.,
            height_m: 1.,
            length_m: 3.,
            wall_m: None,
            mass_source: MassSource::Measured,
            mass_kg: Some(12.),
        }
    }

    #[test]
    fn fixed_parts_include_both_rotation_and_parallel_axis_terms() {
        let mut heavy = block();
        heavy.mass_kg = Some(24.);
        let poses = [
            Transform::from_xyz(-1., 0., 0.),
            Transform::from_xyz(2., 0., 0.)
                .with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_4)),
        ];
        let hull = aggregate(&[block(), heavy], &poses, MaterialRegistry::reference()).unwrap();
        assert!((hull.mass - 36.).abs() < 1e-5);
        assert!(hull.local_center_of_mass.abs_diff_eq(Vec3::X, 1e-5));
        // Rotating the heavier box 45° gives Ixy = (20 − 26)/2.
        // The two offsets add 12×2² + 24×1² = 72 kg·m² about Y and Z.
        let tensor = hull.into_rapier().reconstruct_inertia_matrix();
        let expected = Mat3::from_cols(
            Vec3::new(33., -3., 0.),
            Vec3::new(-3., 108., 0.),
            Vec3::Z * 87.,
        );
        assert!(tensor.abs_diff_eq(expected, 1e-4), "{tensor:?}");
    }

    #[test]
    fn tube_excludes_the_bore_from_both_mass_and_inertia() {
        let rail = Part {
            shape: Shape::RectangularTube,
            width_m: 0.040,
            height_m: 0.040,
            length_m: 1.4,
            wall_m: Some(0.003),
            mass_source: MassSource::Geometry,
            mass_kg: None,
            ..block()
        };
        let registry = MaterialRegistry::reference();
        let density = registry.solid_density(rail.material).unwrap();
        let hull = aggregate(&[rail], &[Transform::IDENTITY], registry).unwrap();
        let mass = 0.0006216 * density;
        assert!((hull.mass - mass).abs() < 1e-5);
        let tensor = hull.into_rapier().reconstruct_inertia_matrix();
        let polar = mass * (0.040_f32.powi(2) + 0.034_f32.powi(2)) / 6.;
        assert!((tensor.z_axis.z - polar).abs() < 1e-6, "{tensor:?}");
    }

    #[test]
    fn reject_invalid_geometry_and_conflicting_mass_inputs() {
        let check = |part: Part, field: &str| {
            let err = aggregate(
                &[part],
                &[Transform::IDENTITY],
                MaterialRegistry::reference(),
            )
            .unwrap_err();
            assert!(err.contains(&format!("parts[0].{field}")), "{err}");
        };
        check(
            Part {
                width_m: f64::INFINITY,
                ..block()
            },
            "width_m",
        );
        check(
            Part {
                mass_kg: Some(0.),
                ..block()
            },
            "mass_kg",
        );
        check(
            Part {
                mass_source: MassSource::Geometry,
                ..block()
            },
            "mass_kg",
        );
        check(
            Part {
                mass_source: MassSource::Geometry,
                material: MaterialId::Grass,
                mass_kg: None,
                ..block()
            },
            "material",
        );
        check(
            Part {
                shape: Shape::RectangularTube,
                wall_m: Some(0.5),
                ..block()
            },
            "wall_m",
        );
    }
}
