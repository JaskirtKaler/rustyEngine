use super::*;
use Condition::{Dry, Wet};
use MaterialId::*;
use serde_json::{Value, json};

#[test]
fn reference_preserves_grip_and_keeps_fluid_and_bed_separate() {
    let registry = MaterialRegistry::reference();
    assert_eq!(registry.preset(), PRESET_NAME);
    let config = SimConfig {
        mud_grip: 0.5,
        ..Default::default()
    };
    let mud = registry.tire(Mud, Wet, &config);
    assert_eq!((mud.static_friction, mud.kinetic_friction), (0.25, 0.15));
    assert_eq!((mud.viscosity, mud.rolling_resistance), (18., 0.08));
    assert_eq!(MaterialId::bed(SurfaceType::Water), BasinBed);
    assert_eq!(registry.tire(BasinBed, Wet, &config).static_friction, 0.55);
    assert_eq!(registry.fluid_density(Freshwater), 1000.);
    assert_eq!(registry.fluid_density(Saltwater), 1025.);
    assert!(registry.tire_properties(Freshwater, Wet).is_none());
    assert!(registry.fluid_properties(BasinBed).is_none());
    assert_ne!(
        registry.tire(Granite, Wet, &config).static_friction,
        registry.tire(Granite, Dry, &config).static_friction,
    );
    let rolling = &registry
        .tire_properties(Granite, Dry)
        .unwrap()
        .rolling_resistance;
    assert_eq!(
        registry.source(&rolling.source).unwrap().provenance,
        Provenance::Synthetic
    );
}

#[test]
fn forest_specimens_have_distinct_synthetic_properties() {
    let registry = MaterialRegistry::reference();
    let config = SimConfig {
        mud_grip: 0.5,
        ..Default::default()
    };
    for (id, kg_m3) in [
        (Pine, 500.),
        (Fir, 450.),
        (Granite, 2600.),
        (Sandstone, 2200.),
    ] {
        assert_eq!(registry.solid_density(id), Some(kg_m3));
        assert_eq!(registry.0.densities[&id].source, "w04");
    }
    assert_eq!(
        registry.source("w04").unwrap().provenance,
        Provenance::Synthetic
    );
    for (id, dry, wet) in [
        (Grass, 0.65, 0.42),
        (Gravel, 0.55, 0.48),
        (Sandstone, 0.82, 0.60),
    ] {
        assert_eq!(registry.tire(id, Dry, &config).static_friction, dry);
        assert_eq!(registry.tire(id, Wet, &config).static_friction, wet);
        assert_eq!(
            registry
                .tire_properties(id, Wet)
                .unwrap()
                .static_friction
                .source,
            "w04"
        );
    }
}

#[test]
fn pre_w04_catalogs_keep_their_own_contacts_and_gain_only_the_new_pairs() {
    let mut doc: Value = serde_json::from_str(REFERENCE_JSON).unwrap();
    doc["materials"]
        .as_array_mut()
        .unwrap()
        .retain(|id| id != "gravel" && id != "sandstone");
    doc["sources"]
        .as_array_mut()
        .unwrap()
        .retain(|s| s["id"] != "w04");
    doc["solids"]
        .as_array_mut()
        .unwrap()
        .retain(|s| s["density"]["source"] != "w04");
    let contacts = doc["contacts"].as_array_mut().unwrap();
    contacts.retain(|p| p["static_friction"]["source"] != "w04");
    let grass = contacts.iter_mut().find(|p| p["solid"] == "grass").unwrap();
    grass["conditions"] = json!(["dry", "wet"]);
    grass["static_friction"]["value"] = json!(0.61);
    let raw = doc.to_string();
    let registry = MaterialRegistry::from_json("legacy.json", &raw).unwrap();
    assert_eq!(registry.sha256(), crate::files::sha256(raw.as_bytes()));
    assert_eq!(
        registry
            .tire(Grass, Wet, &SimConfig::default())
            .static_friction,
        0.61
    );
    assert_eq!(registry.solid_density(Pine), None);
    for id in [Gravel, Sandstone] {
        for condition in [Dry, Wet] {
            let pair = registry.tire_properties(id, condition).unwrap();
            assert_eq!(
                registry
                    .source(&pair.static_friction.source)
                    .unwrap()
                    .provenance,
                Provenance::Synthetic
            );
        }
    }
}

#[test]
fn custom_preset_resolves_by_id_and_preserves_independent_provenance() {
    let mut doc: Value = serde_json::from_str(REFERENCE_JSON).unwrap();
    doc["preset"] = json!("wet_granite_test");
    let pair = doc["contacts"]
        .as_array_mut()
        .unwrap()
        .iter_mut()
        .find(|p| p["solid"] == "granite" && p["conditions"][0] == "wet")
        .unwrap();
    pair["static_friction"] = json!({"value": 0.61, "unit": "1", "source": "test"});
    doc["sources"].as_array_mut().unwrap().push(json!({
        "id": "test", "citation": "test fixture", "provenance": "synthetic",
        "confidence": "low", "applicability": "Wet granite, static friction only"
    }));
    for key in ["contacts", "fluids", "sources", "materials"] {
        doc[key].as_array_mut().unwrap().reverse();
    }
    let registry = MaterialRegistry::from_json("custom.json", &doc.to_string()).unwrap();
    assert_ne!(registry.sha256(), MaterialRegistry::reference().sha256());
    assert_eq!(registry.preset(), "wet_granite_test");
    let pair = registry.tire_properties(Granite, Wet).unwrap();
    assert_eq!(pair.static_friction.value, 0.61);
    assert_eq!(pair.kinetic_friction.value, 0.56);
    assert_eq!(pair.kinetic_friction.source, "fixture");
    assert!(registry.tire_source(Granite, Wet).contains("test fixture"));
    assert_eq!(registry.fluid_density(Freshwater), 1000.);
}

fn reject(field: &str, mutate: impl FnOnce(&mut Value)) {
    let mut doc: Value = serde_json::from_str(REFERENCE_JSON).unwrap();
    mutate(&mut doc);
    let message = MaterialRegistry::from_json("broken.json", &doc.to_string()).unwrap_err();
    assert!(
        message.contains("broken.json") && message.contains(field),
        "{message}"
    );
}

#[test]
fn invalid_catalogs_report_the_file_and_field_before_startup() {
    reject("schema_version", |d| d["schema_version"] = json!(99));
    reject("preset", |d| d["preset"] = json!("first\nsecond"));
    reject("sources[0].citation", |d| {
        d["sources"][0]["citation"] = json!("x".repeat(1025))
    });
    reject("materials[1]", |d| d["materials"][1] = json!("asphalt"));
    reject("sources[1].id", |d| d["sources"][1]["id"] = json!("course"));
    reject("contacts[0].solid", |d| {
        d["materials"]
            .as_array_mut()
            .unwrap()
            .retain(|id| id != "asphalt");
    });
    reject("contacts[0].conditions", |d| {
        d["contacts"][0]["conditions"] = json!(["wet", "wet"])
    });
    reject("contacts missing", |d| {
        d["contacts"][0]["conditions"] = json!(["wet"])
    });
    reject("contacts missing Wet sandstone", |d| {
        d["contacts"]
            .as_array_mut()
            .unwrap()
            .retain(|p| p["solid"] != "sandstone" || p["conditions"][0] != "wet");
    });
    reject("contacts[0].static_friction.source", |d| {
        d["contacts"][0]["static_friction"]["source"] = json!("missing");
    });
    reject("contacts[0].viscosity.unit", |d| {
        d["contacts"][0]["viscosity"]["unit"] = json!("Pa")
    });
    reject("fluids[0].density.value", |d| {
        d["fluids"][0]["density"]["value"] = json!(1.0e60)
    });
    reject("fluids[1].drag", |d| d["fluids"][1]["drag"] = Value::Null);
    reject("fluids[0].salinity.value", |d| {
        d["fluids"][0]["salinity"]["value"] = json!(-1)
    });
    reject("contacts[0].restitution.value", |d| {
        d["contacts"][0]["restitution"]["value"] = json!(2)
    });
}
