//! Tire pairs are resolved in Rapier's contact hook, after its own material
//! combine rules and before solving. No render assets or entity ordering enter
//! the lookup. The snapshot after writeback belongs to the wheel's lifetime.
use crate::{
    damage::DamageConfig,
    materials::{Condition, MaterialId, MaterialRegistry},
    sim_state::{SimConfig, SurfaceParams},
    world::WorldConfig,
};
use bevy::{ecs::system::SystemParam, prelude::*};
use bevy_rapier3d::prelude::*;

/// Compound entries follow the collider's subshape order, including across
/// chunk eviction and regeneration. Terrain is sampled in world space.
#[derive(Component)]
pub enum ColliderMaterial {
    Terrain,
    Solid(MaterialId),
    Compound(Box<[MaterialId]>),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TireContact {
    pub solid: MaterialId,
    pub condition: Condition,
    pub terrain: bool,
    /// Effective coefficient read back from the solver manifold.
    pub grip: f32,
    /// Upward support over the last substep, in N·s.
    pub support: f32,
}

#[derive(Component, Default)]
pub struct TireContacts {
    pub(crate) slip: f32,
    /// The homogeneous terrain pair used for the most recent solve. None
    /// means this wheel used per-manifold lookup for the bed as well.
    pub(crate) bed_pair: Option<(MaterialId, Condition)>,
    pub pairs: Vec<TireContact>,
}

pub(super) fn grip(surface: SurfaceParams, slip: f32) -> f32 {
    surface.static_friction + slip * (surface.kinetic_friction - surface.static_friction)
}

impl ColliderMaterial {
    fn at(
        &self,
        world: &WorldConfig,
        preset: &DamageConfig,
        subshape: u32,
        point: Vec3,
    ) -> (MaterialId, Condition) {
        let patch = world.sample(point.x, point.z);
        let solid = match self {
            Self::Terrain => return crate::obstacles::surface(preset, patch, point),
            Self::Solid(id) => *id,
            Self::Compound(parts) => parts[subshape as usize],
        };
        (solid, patch.condition_at(point.y))
    }
}

/// Rapier 0.36 solves one friction cone per manifold. Use its deepest
/// world-space anchor on the support, breaking equal depths geometrically.
/// A boulder and the bed always have independent manifolds.
fn anchor(points: impl Iterator<Item = (f32, Vec3)>) -> Option<Vec3> {
    points
        .min_by(|(d, a), (e, b)| {
            d.total_cmp(e)
                .then_with(|| a.x.total_cmp(&b.x))
                .then_with(|| a.z.total_cmp(&b.z))
                .then_with(|| a.y.total_cmp(&b.y))
        })
        .map(|(_, p)| p)
}

type Supports<'w, 's> = Query<
    'w,
    's,
    &'static ColliderMaterial,
    (Without<super::robot::Rover>, Without<super::robot::Wheel>),
>;

#[derive(SystemParam)]
pub(crate) struct MaterialHooks<'w, 's> {
    world: Res<'w, WorldConfig>,
    preset: Res<'w, DamageConfig>,
    registry: Res<'w, MaterialRegistry>,
    config: Res<'w, SimConfig>,
    tires: Query<'w, 's, &'static TireContacts>,
    supports: Supports<'w, 's>,
}

impl BevyPhysicsHooks for MaterialHooks<'_, '_> {
    fn modify_solver_contacts(&self, mut ctx: ContactModificationContextView) {
        let (first, second) = (ctx.collider1(), ctx.collider2());
        let (wheel, support, on_first) = if let Ok(tire) = self.tires.get(first) {
            (tire, second, false)
        } else if let Ok(tire) = self.tires.get(second) {
            (tire, first, true)
        } else {
            return;
        };
        let (Ok(material), Some(manifold), Some(points)) = (
            self.supports.get(support),
            ctx.manifold(),
            ctx.solver_contacts(),
        ) else {
            return;
        };
        // Rapier only converts these world points to body-local anchors
        // after its contact modification hook has returned.
        let Some(point) = anchor(
            points
                .iter()
                .map(|p| (p.dist, if on_first { p.anchor1 } else { p.anchor2 })),
        ) else {
            return;
        };
        let index = if on_first {
            manifold.subshape1
        } else {
            manifold.subshape2
        };
        let (solid, condition) = material.at(&self.world, &self.preset, index, point);
        let pair = self.registry.tire(solid, condition, &self.config);
        // Replace the combined coefficient. Multiplying it a second time
        // would compound wheel grip and the other collider's defaults.
        ctx.set_friction(grip(pair, wheel.slip));
        ctx.set_restitution(self.registry.tire_restitution(solid, condition));
    }
}

/// Keep a bounded current snapshot, never an accumulating contact log.
pub(super) fn read_contacts(
    context: ReadRapierContext,
    world: Res<WorldConfig>,
    preset: Res<DamageConfig>,
    supports: Supports,
    mut tires: Query<(Entity, &mut TireContacts)>,
) -> Result {
    let context = context.single()?;
    for (wheel, mut tire) in &mut tires {
        tire.pairs.clear();
        for pair in context.contact_pairs_with(wheel) {
            let first = pair.collider2() == Some(wheel);
            let other = if first {
                pair.collider1()
            } else {
                pair.collider2()
            };
            let Some(material) = other.and_then(|e| supports.get(e).ok()) else {
                continue;
            };
            // The per-triangle query manifolds can be empty after contact
            // clustering. Only the solver manifolds carry the final grip.
            for manifold in pair.raw.solver_manifolds() {
                let points = &manifold.data.solver_contacts;
                let (solid, condition) = match (material, tire.bed_pair) {
                    (ColliderMaterial::Terrain, Some(bed)) if !points.is_empty() => bed,
                    _ => {
                        // Released rocks and trunks have body-local anchors
                        // after writeback. Resolve those before checking water.
                        let Some(point) = anchor(points.iter().map(|p| {
                            let (a, b) = manifold
                                .data
                                .solver_contact_world_points(p, &context.rigidbody_set.bodies);
                            (p.dist, if first { a } else { b })
                        })) else {
                            continue;
                        };
                        let index = if first {
                            manifold.subshape1
                        } else {
                            manifold.subshape2
                        };
                        material.at(&world, &preset, index, point)
                    }
                };
                let up = if first {
                    manifold.data.normal.y
                } else {
                    -manifold.data.normal.y
                };
                let support =
                    up.max(0.) * manifold.points.iter().map(|p| p.data.impulse).sum::<f32>();
                tire.pairs.push(TireContact {
                    solid,
                    condition,
                    terrain: matches!(material, ColliderMaterial::Terrain),
                    grip: manifold.data.friction,
                    support,
                });
            }
        }
        tire.pairs.sort_unstable_by(|a, b| {
            (a.solid, a.condition, a.terrain)
                .cmp(&(b.solid, b.condition, b.terrain))
                .then_with(|| a.grip.total_cmp(&b.grip))
                .then_with(|| a.support.total_cmp(&b.support))
        });
    }
    Ok(())
}
