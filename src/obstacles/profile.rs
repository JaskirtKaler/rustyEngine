//! W04 v1 synthetic forest specimens. All release laws are regression fixtures,
//! uncalibrated for real trees or rocks. Geometry remains owned by the generator.
use crate::{
    WorldConfig,
    materials::{MaterialId, MaterialRegistry},
    world::{ChunkCoord, ChunkData, Obstacle, ObstacleKind, mix},
};
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

pub const MAPPING_VERSION: u32 = 1;
pub const SAPLING_ID: u64 = u64::from_be_bytes(*b"\0\0W4pine");
pub const STONE_ID: u64 = u64::from_be_bytes(*b"\0\0W4rock");

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ForestConfig {
    pub mapping_version: u32,
    pub fixture: Option<Fixture>,
}

impl ForestConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.mapping_version != MAPPING_VERSION {
            return Err(format!("expected forest.mapping_version {MAPPING_VERSION}"));
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Fixture {
    Demo,
    DrySapling,
    WetSapling,
    Rooted,
    Loose,
    Anchored,
    Sandstone,
    AcrossBoundary,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Support {
    BreakableBase,
    Rooted,
    Loose,
    Anchored,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum Geometry {
    Trunk {
        grain_local: [f32; 3],
        moisture_fraction: f32,
        decay_fraction: f32,
    },
    Sphere,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Profile {
    /// The tree species or stone type, independent of its support.
    pub material: MaterialId,
    pub density_kg_m3: f32,
    pub diameter_m: f32,
    pub height_m: f32,
    #[serde(flatten)]
    pub geometry: Geometry,
    pub support: Support,
    pub mass_kg: f32,
    /// None denotes a fixed support even under an arbitrarily large shock.
    pub limit_ns: Option<f32>,
}

/// Both demo specimens share the same compound. The separate crossing control
/// puts the stone just north of Z = 0, owned by the signed tile (0, -1).
pub fn add_fixtures(config: &ForestConfig, world: &WorldConfig, data: &mut ChunkData) {
    let Some(trial) = config.fixture else { return };
    let mut add = |id, kind, x, z, radius, height| {
        let at = Vec2::new(x, z);
        if ChunkCoord::at(at) != data.coord || data.obstacles.iter().any(|o| o.id == id) {
            return;
        }
        let local = at - data.coord.origin();
        data.obstacles.push(Obstacle {
            id,
            kind,
            base: Vec3::new(local.x, world.sample(x, z).height, local.y),
            radius,
            height,
        });
    };
    if matches!(
        trial,
        Fixture::Demo
            | Fixture::DrySapling
            | Fixture::WetSapling
            | Fixture::Rooted
            | Fixture::AcrossBoundary
    ) {
        add(SAPLING_ID, ObstacleKind::Pine, 0.08, 2.50, 0.06, 2.30);
    }
    if matches!(
        trial,
        Fixture::Demo
            | Fixture::Loose
            | Fixture::Anchored
            | Fixture::Sandstone
            | Fixture::AcrossBoundary
    ) {
        let z = if trial == Fixture::AcrossBoundary {
            -0.30
        } else {
            0.30
        };
        add(STONE_ID, ObstacleKind::Boulder, 0.60, z, 0.20, 0.40);
    }
}

pub fn profile(config: &ForestConfig, world: &WorldConfig, obstacle: &Obstacle) -> Profile {
    profile_with_materials(config, world, obstacle, MaterialRegistry::reference())
}

pub(crate) fn profile_with_materials(
    config: &ForestConfig,
    world: &WorldConfig,
    obstacle: &Obstacle,
    materials: &MaterialRegistry,
) -> Profile {
    // Isolate the mapping stream from geometry. The low bits of the unmodified
    // generator ID already select species, so mix before drawing properties.
    let stream = mix(world.key() ^ 0x5730_3400_0000_0000 ^ u64::from(config.mapping_version));
    let bits = mix(stream ^ obstacle.id);
    let trial = config
        .fixture
        .filter(|_| matches!(obstacle.id, SAPLING_ID | STONE_ID));
    let diameter = 2. * obstacle.radius;
    let area = std::f32::consts::PI * obstacle.radius * obstacle.radius;
    let (material, support, geometry, volume) = match obstacle.kind {
        ObstacleKind::Boulder => {
            let sandstone = trial.map_or(bits & 1 != 0, |f| f == Fixture::Sandstone);
            let anchored = trial.map_or(bits & 2 != 0, |f| f == Fixture::Anchored);
            (
                if sandstone {
                    MaterialId::Sandstone
                } else {
                    MaterialId::Granite
                },
                if anchored {
                    Support::Anchored
                } else {
                    Support::Loose
                },
                Geometry::Sphere,
                4. / 3. * area * obstacle.radius,
            )
        }
        ObstacleKind::Pine | ObstacleKind::Fir => {
            let wet = trial.map_or(bits & 1 != 0, |f| f == Fixture::WetSapling);
            let rooted = trial.map_or(bits & 6 != 0, |f| f == Fixture::Rooted);
            let decay = if trial.is_some() {
                0.
            } else {
                ((bits >> 8) & 255) as f32 / 1020.
            };
            (
                obstacle.kind.material(),
                if rooted {
                    Support::Rooted
                } else {
                    Support::BreakableBase
                },
                Geometry::Trunk {
                    grain_local: Vec3::Y.to_array(),
                    moisture_fraction: if wet { 0.30 } else { 0.12 },
                    decay_fraction: decay,
                },
                area * obstacle.height,
            )
        }
    };
    // Custom M01 catalogs can predate W04 and omit obstacle densities.
    let density = materials
        .solid_density(material)
        .or_else(|| MaterialRegistry::reference().solid_density(material))
        .expect("reference density for each forest prop");
    let mass_kg = volume * density;
    let limit_ns = match (support, geometry) {
        (Support::Loose, _) => Some(mass_kg * 0.01), // Equivalent to 1 cm/s.
        (
            Support::BreakableBase,
            Geometry::Trunk {
                moisture_fraction,
                decay_fraction,
                ..
            },
        ) => {
            // Synthetic dry 120 mm stem reference impulse, scaled by base area.
            // Wet specimens retain 75% of the dry limit at the same bulk density.
            let dry = if material == MaterialId::Pine {
                10.
            } else {
                9.
            };
            let moisture = if moisture_fraction > 0.2 { 0.75 } else { 1. };
            Some(dry * (diameter / 0.12).powi(2) * moisture * (1. - decay_fraction))
        }
        _ => None,
    };
    Profile {
        material,
        density_kg_m3: density,
        diameter_m: diameter,
        height_m: obstacle.height,
        geometry,
        support,
        mass_kg,
        limit_ns,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config(fixture: Option<Fixture>) -> ForestConfig {
        ForestConfig {
            mapping_version: MAPPING_VERSION,
            fixture,
        }
    }

    #[test]
    fn mapping_is_versioned_independently_of_geometry() {
        let world = WorldConfig::forest(12345);
        let coord = ChunkCoord { x: -1, z: -1 };
        let mut tile = world.chunk(coord).unwrap();
        let settings = config(None);
        add_fixtures(&settings, &world, &mut tile);
        assert_eq!(tile, world.chunk(coord).unwrap());
        assert!(!tile.obstacles.is_empty());
        for o in &tile.obstacles {
            let specimen = profile(&settings, &world, o);
            assert_eq!(specimen, profile(&config(Some(Fixture::Demo)), &world, o));
            assert!(specimen.mass_kg.is_finite() && specimen.mass_kg > 0.);
        }
        assert!(
            ForestConfig {
                mapping_version: MAPPING_VERSION + 1,
                ..settings
            }
            .validate()
            .is_err()
        );
    }

    fn specimen(fixture: Fixture, id: u64) -> (Obstacle, Profile) {
        let world = WorldConfig::forest(12345);
        let z = if fixture == Fixture::AcrossBoundary {
            -1
        } else {
            0
        };
        let mut data = world.chunk(ChunkCoord { x: 0, z }).unwrap();
        let source = data.obstacles.clone();
        let settings = config(Some(fixture));
        add_fixtures(&settings, &world, &mut data);
        add_fixtures(&settings, &world, &mut data);
        assert!(data.obstacles.starts_with(&source));
        let count = if fixture == Fixture::Demo { 2 } else { 1 };
        assert_eq!(data.obstacles.len(), source.len() + count);
        let o = data.obstacles.iter().find(|o| o.id == id).unwrap();
        let p = data.coord.origin() + o.base.xz();
        assert_eq!(data.coord, ChunkCoord::at(p));
        assert_eq!(world.sample(p.x, p.y).height, o.base.y);
        (*o, profile(&settings, &world, o))
    }

    #[test]
    fn sapling_trials_isolate_moisture_and_restraint() {
        let (pine, dry) = specimen(Fixture::DrySapling, SAPLING_ID);
        assert_eq!((pine, dry), specimen(Fixture::Demo, SAPLING_ID));
        let (same, wet) = specimen(Fixture::WetSapling, SAPLING_ID);
        assert_eq!(pine, same);
        assert_eq!(dry.material, MaterialId::Pine);
        assert_eq!((dry.diameter_m, dry.height_m), (0.12, 2.3));
        assert_eq!((dry.limit_ns, wet.limit_ns), (Some(10.), Some(7.5)));
        assert_eq!(dry.mass_kg, wet.mass_kg);
        let Geometry::Trunk {
            grain_local,
            moisture_fraction,
            decay_fraction,
        } = wet.geometry
        else {
            panic!()
        };
        assert_eq!(
            (grain_local, moisture_fraction, decay_fraction),
            ([0., 1., 0.], 0.30, 0.)
        );
        assert_eq!(
            specimen(Fixture::Rooted, SAPLING_ID),
            (
                pine,
                Profile {
                    support: Support::Rooted,
                    limit_ns: None,
                    ..dry
                }
            )
        );
    }

    #[test]
    fn stone_trials_isolate_rock_type_and_anchoring() {
        let (stone, loose) = specimen(Fixture::Loose, STONE_ID);
        assert_eq!((stone, loose), specimen(Fixture::Demo, STONE_ID));
        let (same, sandstone) = specimen(Fixture::Sandstone, STONE_ID);
        assert_eq!(stone, same);
        assert_eq!(loose.material, MaterialId::Granite);
        assert_eq!(sandstone.material, MaterialId::Sandstone);
        assert_eq!(loose.support, sandstone.support);
        assert!(loose.mass_kg > sandstone.mass_kg);
        assert_eq!(loose.limit_ns, Some(loose.mass_kg * 0.01));
        assert_eq!(
            specimen(Fixture::Anchored, STONE_ID),
            (
                stone,
                Profile {
                    support: Support::Anchored,
                    limit_ns: None,
                    ..loose
                }
            )
        );
        let (other, profile) = specimen(Fixture::AcrossBoundary, STONE_ID);
        assert_eq!(profile, loose);
        assert!((other.base.z - crate::world::SIZE as f32 + stone.base.z).abs() < 1e-5);
    }

    #[test]
    fn doubling_radius_scales_trunk_area_and_stone_volume() {
        let world = WorldConfig::forest(12345);
        let settings = config(Some(Fixture::Demo));
        for (id, expected_mass, factor) in [(SAPLING_ID, 13.006, 4.), (STONE_ID, 87.127, 8.)] {
            let (mut model, original) = specimen(Fixture::Demo, id);
            assert!((original.mass_kg - expected_mass).abs() < 0.001);
            model.radius *= 2.;
            if model.kind == ObstacleKind::Boulder {
                model.height *= 2.;
            }
            let larger = profile(&settings, &world, &model);
            assert_eq!(larger.material, original.material);
            assert_eq!(larger.support, original.support);
            assert_eq!(larger.mass_kg, original.mass_kg * factor);
            assert_eq!(larger.limit_ns, original.limit_ns.map(|n| n * factor));
        }
    }
}
