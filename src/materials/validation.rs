use super::*;
use MaterialId::*;

const CONTACT_SOLIDS: [MaterialId; 12] = [
    Asphalt, Grass, Dirt, Mud, Ice, BasinBed, Steel, Pine, Fir, Granite, Sandstone, Gravel,
];
const FLUIDS: [MaterialId; 2] = [Freshwater, Saltwater];

fn nonempty(path: &str, value: &str) -> Result<(), String> {
    if value.len() > 1024 || value.chars().any(char::is_control) {
        return Err(format!(
            "{path} must be a single line of at most 1024 bytes"
        ));
    }
    if value.trim().is_empty() {
        return Err(format!("{path} must not be blank"));
    }
    Ok(())
}

/// Check the units expected by the enabled model and collect unique
/// citations for the inspector without formatting in the physics loop.
fn properties(
    sources: &BTreeMap<String, Source>,
    path: &str,
    fields: &[(&str, &Property, &str)],
) -> Result<String, String> {
    let mut seen = BTreeSet::new();
    let mut citations = Vec::new();
    for &(key, property, unit) in fields {
        if property.unit != unit {
            return Err(format!("{path}.{key}.unit expected {unit}"));
        }
        if !property.value.is_finite() || property.value < 0.0 {
            return Err(format!("{path}.{key}.value must be finite and nonnegative"));
        }
        let source = sources
            .get(&property.source)
            .ok_or_else(|| format!("{path}.{key}.source unknown ID {:?}", property.source))?;
        if seen.insert(&source.id) {
            citations.push(format!(
                "{} · {:?} · {:?} confidence",
                source.citation, source.provenance, source.confidence
            ));
        }
    }
    Ok(citations.join(", "))
}

impl Document {
    pub(super) fn validate(
        self,
        sha256: String,
        allow_legacy: bool,
    ) -> Result<MaterialRegistry, String> {
        if self.schema_version != SCHEMA_VERSION {
            return Err(format!("schema_version expected {SCHEMA_VERSION}"));
        }
        nonempty("preset", &self.preset)?;
        let mut ids = BTreeSet::new();
        for (i, id) in self.materials.into_iter().enumerate() {
            if !ids.insert(id) {
                return Err(format!("materials[{i}] duplicate ID {}", id.id()));
            }
        }
        let mut sources = BTreeMap::new();
        for (i, source) in self.sources.into_iter().enumerate() {
            nonempty(&format!("sources[{i}].id"), &source.id)?;
            nonempty(&format!("sources[{i}].citation"), &source.citation)?;
            nonempty(
                &format!("sources[{i}].applicability"),
                &source.applicability,
            )?;
            if sources.insert(source.id.clone(), source).is_some() {
                return Err(format!("sources[{i}].id duplicate source ID"));
            }
        }
        if self.tire != TireRubber || !ids.contains(&self.tire) {
            return Err(format!("tire expected registered {}", TireRubber.id()));
        }
        let mut densities = BTreeMap::new();
        for (i, solid) in self.solids.into_iter().enumerate() {
            let path = format!("solids[{i}]");
            if !ids.contains(&solid.id) || FLUIDS.contains(&solid.id) {
                return Err(format!("{path}.id expected a registered solid"));
            }
            properties(&sources, &path, &[("density", &solid.density, "kg/m3")])?;
            if solid.density.value == 0. {
                return Err(format!("{path}.density.value must be positive"));
            }
            if densities.insert(solid.id, solid.density).is_some() {
                return Err(format!("{path}.id duplicate solid ID"));
            }
        }
        let mut contacts = BTreeMap::new();
        for (i, mut p) in self.contacts.into_iter().enumerate() {
            let path = format!("contacts[{i}]");
            if !ids.contains(&p.solid) || !CONTACT_SOLIDS.contains(&p.solid) {
                return Err(format!("{path}.solid invalid contact ID {}", p.solid.id()));
            }
            p.citation = properties(
                &sources,
                &path,
                &[
                    ("static_friction", &p.static_friction, "1"),
                    ("kinetic_friction", &p.kinetic_friction, "1"),
                    ("rolling_resistance", &p.rolling_resistance, "1"),
                    ("viscosity", &p.viscosity, "N*s/m"),
                    ("restitution", &p.restitution, "1"),
                ],
            )?;
            if p.kinetic_friction.value > p.static_friction.value {
                return Err(format!(
                    "{path}.kinetic_friction.value exceeds static friction"
                ));
            }
            if p.restitution.value > 1.0 {
                return Err(format!("{path}.restitution.value exceeds 1"));
            }
            if p.conditions.is_empty() {
                return Err(format!("{path}.conditions must not be empty"));
            }
            for &condition in &p.conditions {
                if contacts.insert((p.solid, condition), p.clone()).is_some() {
                    return Err(format!(
                        "{path}.conditions duplicate {:?} {}",
                        condition,
                        p.solid.id()
                    ));
                }
            }
        }
        let mut fluids = BTreeMap::new();
        for (i, mut fluid) in self.fluids.into_iter().enumerate() {
            let path = format!("fluids[{i}]");
            if !ids.contains(&fluid.id) || !FLUIDS.contains(&fluid.id) {
                return Err(format!("{path}.id invalid fluid ID {}", fluid.id.id()));
            }
            fluid.citation = properties(
                &sources,
                &path,
                &[
                    ("density", &fluid.density, "kg/m3"),
                    ("drag", &fluid.drag, "1"),
                    ("salinity", &fluid.salinity, "g/kg"),
                ],
            )?;
            if fluid.density.value == 0.0 {
                return Err(format!("{path}.density.value must be positive"));
            }
            if fluid.salinity.value > 1000.0 {
                return Err(format!("{path}.salinity.value exceeds 1000 g/kg"));
            }
            if fluids.insert(fluid.id, fluid).is_some() {
                return Err(format!("{path}.id duplicate fluid ID"));
            }
        }
        for fluid in FLUIDS {
            if !fluids.contains_key(&fluid) {
                return Err(format!("fluids missing {}", fluid.id()));
            }
        }
        // Structural material identity is available before a strength law exists.
        if !ids.contains(&Aluminum6061T6) {
            return Err(format!("materials missing {}", Aluminum6061T6.id()));
        }
        // Pre-W04 catalogs knew neither of these solids. Supplement only
        // those two contacts, after validating every user-supplied reference.
        // Declaring either material opts into full dry/wet validation.
        if allow_legacy && !ids.contains(&Sandstone) && !ids.contains(&Gravel) {
            let reference = MaterialRegistry::reference();
            let source = &reference.0.sources["w04"];
            if sources
                .get("w04")
                .is_some_and(|existing| existing != source)
            {
                return Err("sources: conflicting W04 reference source".into());
            }
            sources.insert(source.id.clone(), source.clone());
            for solid in [Sandstone, Gravel] {
                for condition in [Condition::Dry, Condition::Wet] {
                    let key = (solid, condition);
                    contacts.insert(key, reference.0.contacts[&key].clone());
                }
            }
        }
        for solid in CONTACT_SOLIDS {
            for condition in [Condition::Dry, Condition::Wet] {
                if !contacts.contains_key(&(solid, condition)) {
                    return Err(format!("contacts missing {:?} {}", condition, solid.id()));
                }
            }
        }
        Ok(MaterialRegistry(Arc::new(Catalog {
            sha256,
            preset: self.preset,
            sources,
            densities,
            contacts,
            fluids,
        })))
    }
}
