//! Physical materials used by the reference rover. A registry is validated
//! before use. Shader assets, part geometry and episode state live elsewhere.

use crate::sim_state::{SimConfig, SurfaceParams, SurfaceType};
use bevy::prelude::Resource;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{Arc, OnceLock},
};

pub const SCHEMA_VERSION: u32 = 1;
pub const PRESET_NAME: &str = "reference_v1";
pub const REFERENCE_FILE: &str = "src/materials/reference.json";
pub const REFERENCE_JSON: &str = include_str!("reference.json");

/// Persist the string ID, never the enum discriminant.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialId {
    Asphalt,
    Grass,
    Dirt,
    Mud,
    Ice,
    BasinBed,
    TireRubber,
    #[serde(rename = "aluminum_6061_t6")]
    Aluminum6061T6,
    #[serde(rename = "steel_a36")]
    Steel,
    Pine,
    Fir,
    Granite,
    Sandstone,
    Gravel,
    Freshwater,
    Saltwater,
}

impl MaterialId {
    pub const fn id(self) -> &'static str {
        match self {
            Self::Asphalt => "asphalt",
            Self::Grass => "grass",
            Self::Dirt => "dirt",
            Self::Mud => "mud",
            Self::Ice => "ice",
            Self::BasinBed => "basin_bed",
            Self::TireRubber => "tire_rubber",
            Self::Aluminum6061T6 => "aluminum_6061_t6",
            Self::Steel => "steel_a36",
            Self::Pine => "pine",
            Self::Fir => "fir",
            Self::Granite => "granite",
            Self::Sandstone => "sandstone",
            Self::Gravel => "gravel",
            Self::Freshwater => "freshwater",
            Self::Saltwater => "saltwater",
        }
    }

    pub const fn bed(surface: SurfaceType) -> Self {
        match surface {
            SurfaceType::Asphalt => Self::Asphalt,
            SurfaceType::Grass => Self::Grass,
            SurfaceType::Dirt => Self::Dirt,
            SurfaceType::Mud => Self::Mud,
            SurfaceType::Ice => Self::Ice,
            SurfaceType::Water => Self::BasinBed,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Condition {
    Dry,
    Wet,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Provenance {
    Measured,
    Published,
    Fitted,
    Synthetic,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Confidence {
    Low,
    Medium,
    High,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub id: String,
    pub citation: String,
    pub provenance: Provenance,
    pub applicability: String,
    pub confidence: Confidence,
}

/// Each value names its own evidence record. No implicit units, zeroes
/// or default source. Version 1 enables contacts, fluids and solid density.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Property {
    pub value: f32,
    pub unit: String,
    pub source: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TireProperties {
    solid: MaterialId,
    conditions: Vec<Condition>,
    pub static_friction: Property,
    pub kinetic_friction: Property,
    pub rolling_resistance: Property,
    pub viscosity: Property,
    pub restitution: Property,
    #[serde(skip)]
    citation: String,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FluidProperties {
    id: MaterialId,
    pub density: Property,
    pub drag: Property,
    pub salinity: Property,
    #[serde(skip)]
    citation: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Solid {
    id: MaterialId,
    density: Property,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Document {
    schema_version: u32,
    preset: String,
    materials: Vec<MaterialId>,
    sources: Vec<Source>,
    #[serde(default)]
    solids: Vec<Solid>,
    tire: MaterialId,
    contacts: Vec<TireProperties>,
    fluids: Vec<FluidProperties>,
}

#[derive(Debug)]
struct Catalog {
    preset: String,
    sha256: String,
    sources: BTreeMap<String, Source>,
    densities: BTreeMap<MaterialId, Property>,
    contacts: BTreeMap<(MaterialId, Condition), TireProperties>,
    fluids: BTreeMap<MaterialId, FluidProperties>,
}

#[derive(Resource, Clone, Debug)]
pub struct MaterialRegistry(Arc<Catalog>);

impl Default for MaterialRegistry {
    fn default() -> Self {
        Self::reference().clone()
    }
}

impl MaterialRegistry {
    pub fn reference() -> &'static Self {
        static REFERENCE: OnceLock<MaterialRegistry> = OnceLock::new();
        REFERENCE.get_or_init(|| {
            // A missing reference pair is an error. Only external catalogs
            // can inherit pairs from this registry.
            Self::parse(REFERENCE_FILE, REFERENCE_JSON, false)
                .unwrap_or_else(|error| panic!("{error}"))
        })
    }

    /// Parse and check all entries before inserting the resource into an app.
    /// Pre-W04 inputs inherit the reference gravel and sandstone pairs.
    pub fn from_json(file: &str, json: &str) -> Result<Self, String> {
        Self::parse(file, json, true)
    }

    fn parse(file: &str, json: &str, allow_legacy: bool) -> Result<Self, String> {
        let mut de = serde_json::Deserializer::from_str(json);
        let doc: Document = serde_path_to_error::deserialize(&mut de)
            .map_err(|error| format!("{file}: {error}"))?;
        de.end().map_err(|error| format!("{file}: {error}"))?;
        doc.validate(crate::files::sha256(json.as_bytes()), allow_legacy)
            .map_err(|error| format!("{file}: {error}"))
    }

    /// Fingerprint the exact catalog file supplied for this run.
    pub fn sha256(&self) -> &str {
        &self.0.sha256
    }

    pub fn preset(&self) -> &str {
        &self.0.preset
    }

    pub fn source(&self, id: &str) -> Option<&Source> {
        self.0.sources.get(id)
    }

    pub fn solid_density(&self, id: MaterialId) -> Option<f32> {
        self.0.densities.get(&id).map(|p| p.value)
    }

    pub fn tire_properties(
        &self,
        solid: MaterialId,
        condition: Condition,
    ) -> Option<&TireProperties> {
        self.0.contacts.get(&(solid, condition))
    }

    /// Resolve a supported bed, track barrier or forest obstacle. The tire
    /// model scales both coefficients before the slip blend.
    pub fn tire(
        &self,
        solid: MaterialId,
        condition: Condition,
        config: &SimConfig,
    ) -> SurfaceParams {
        let pair = &self.0.contacts[&(solid, condition)];
        let scale = match solid {
            MaterialId::Asphalt => config.asphalt_grip,
            MaterialId::Mud => config.mud_grip,
            MaterialId::Ice => config.ice_grip,
            _ => 1.0,
        };
        SurfaceParams {
            static_friction: pair.static_friction.value * scale,
            kinetic_friction: pair.kinetic_friction.value * scale,
            rolling_resistance: pair.rolling_resistance.value,
            viscosity: pair.viscosity.value,
        }
    }

    pub fn tire_restitution(&self, solid: MaterialId, condition: Condition) -> f32 {
        self.0.contacts[&(solid, condition)].restitution.value
    }

    pub fn tire_source(&self, solid: MaterialId, condition: Condition) -> &str {
        &self.0.contacts[&(solid, condition)].citation
    }

    pub fn fluid_properties(&self, fluid: MaterialId) -> Option<&FluidProperties> {
        self.0.fluids.get(&fluid)
    }

    pub fn fluid_density(&self, fluid: MaterialId) -> f32 {
        self.0.fluids[&fluid].density.value
    }

    pub fn fluid_drag(&self, fluid: MaterialId) -> f32 {
        self.0.fluids[&fluid].drag.value
    }

    pub fn fluid_source(&self, fluid: MaterialId) -> &str {
        &self.0.fluids[&fluid].citation
    }
}

mod validation;

#[cfg(test)]
mod tests;
