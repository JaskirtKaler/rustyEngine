//! C06 water profiles. A run selects the liquid independently of the
//! generated water surface, bed material and tire contact conditions.
use crate::materials::{MaterialId, MaterialRegistry};
use serde::{Deserialize, Serialize};
use std::fmt;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum WaterKind {
    #[default]
    Freshwater,
    Brackish,
    Seawater,
}

impl WaterKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Freshwater => "freshwater",
            Self::Brackish => "brackish",
            Self::Seawater => "seawater",
        }
    }
}

impl fmt::Display for WaterKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Effective properties saved with the run. The accompanying material
/// catalog hash identifies the source of density, drag and salinity.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Fluid {
    pub version: u32,
    pub kind: WaterKind,
    pub density_kg_m3: f32,
    /// Dimensionless coefficient used in the quadratic drag law.
    pub drag: f32,
    /// Total dissolved salt per kilogram of solution.
    pub salinity_g_kg: f32,
    /// Chloride is included in the salinity.
    pub chloride_g_kg: f32,
    /// Electrical conductivity in siemens per metre.
    pub conductivity_s_m: f32,
    pub temperature_c: f32,
    pub source: &'static str,
}

impl Fluid {
    /// C06 v1 brackets the comparison with the two validated catalog
    /// records. Brackish water uses their midpoint for each catalog field.
    /// Conductivity is a separate synthetic input at 20 °C. The chloride
    /// mass fraction assumes the same synthetic salt mixture at all levels.
    pub fn resolve(kind: WaterKind, materials: &MaterialRegistry) -> Self {
        let fresh = materials
            .fluid_properties(MaterialId::Freshwater)
            .expect("validated freshwater profile");
        let sea = materials
            .fluid_properties(MaterialId::Saltwater)
            .expect("validated saltwater profile");
        let select = |a: f32, b: f32| match kind {
            WaterKind::Freshwater => a,
            WaterKind::Brackish => a.midpoint(b),
            WaterKind::Seawater => b,
        };
        let salinity_g_kg = select(fresh.salinity.value, sea.salinity.value);
        Self {
            version: 1,
            kind,
            density_kg_m3: select(fresh.density.value, sea.density.value),
            drag: select(fresh.drag.value, sea.drag.value),
            salinity_g_kg,
            chloride_g_kg: salinity_g_kg * 19. / 35.,
            conductivity_s_m: match kind {
                WaterKind::Freshwater => 0.05,
                WaterKind::Brackish => 2.5,
                WaterKind::Seawater => 5.,
            },
            temperature_c: 20.,
            source: "Catalog freshwater and saltwater, midpoint for brackish. C06 synthetic temperature, conductivity and chloride fraction (19/35), low confidence.",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::materials::REFERENCE_JSON;

    #[test]
    fn reference_profiles_preserve_units_and_stable_names() {
        for (kind, density, salt, chloride, conductivity) in [
            (WaterKind::Freshwater, 1000., 0., 0., 0.05),
            (WaterKind::Brackish, 1012.5, 17.5, 9.5, 2.5),
            (WaterKind::Seawater, 1025., 35., 19., 5.),
        ] {
            let fluid = Fluid::resolve(kind, MaterialRegistry::reference());
            assert_eq!(fluid.density_kg_m3, density);
            assert_eq!(fluid.salinity_g_kg, salt);
            assert_eq!(fluid.chloride_g_kg, chloride);
            assert_eq!(fluid.conductivity_s_m, conductivity);
            assert_eq!((fluid.drag, fluid.temperature_c), (0.9, 20.));
            let report = serde_json::to_value(fluid).unwrap();
            assert_eq!(report["kind"], kind.as_str());
            assert_eq!(report["version"], 1);
            assert_eq!(
                serde_json::from_value::<WaterKind>(report["kind"].clone()).unwrap(),
                kind
            );
        }
        assert!(serde_json::from_str::<WaterKind>(r#""unknown""#).is_err());
    }

    #[test]
    fn density_changes_leave_chemistry_alone() {
        let mut doc: serde_json::Value = serde_json::from_str(REFERENCE_JSON).unwrap();
        doc["fluids"][1]["density"]["value"] = 1040.into();
        let catalog = MaterialRegistry::from_json("dense.json", &doc.to_string()).unwrap();
        for (kind, density_kg_m3) in [
            (WaterKind::Freshwater, 1000.),
            (WaterKind::Brackish, 1020.),
            (WaterKind::Seawater, 1040.),
        ] {
            let control = Fluid::resolve(kind, MaterialRegistry::reference());
            assert_eq!(
                Fluid::resolve(kind, &catalog),
                Fluid {
                    density_kg_m3,
                    ..control
                }
            );
        }
    }

    #[test]
    fn salinity_changes_leave_hydrodynamics_and_conductivity_alone() {
        let mut doc: serde_json::Value = serde_json::from_str(REFERENCE_JSON).unwrap();
        doc["fluids"][1]["salinity"]["value"] = 21.into();
        let catalog = MaterialRegistry::from_json("dilute.json", &doc.to_string()).unwrap();
        let control = Fluid::resolve(WaterKind::Brackish, MaterialRegistry::reference());
        assert_eq!(
            Fluid::resolve(WaterKind::Brackish, &catalog),
            Fluid {
                salinity_g_kg: 10.5,
                chloride_g_kg: 5.7,
                ..control
            }
        );
    }
}
