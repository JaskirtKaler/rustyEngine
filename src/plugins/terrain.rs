//! Meter-grid test track. The renderer and Rapier sample the same ground profile.

use crate::{
    materials::MaterialId,
    plugins::contacts::ColliderMaterial,
    sim_state::SurfaceType,
    world::{Environment, WorldConfig},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;

const HALF_WIDTH: i32 = 12;
const HALF_LENGTH: i32 = 15;
const SHORE_Z: f32 = -5.0;
const RAMP_LENGTH: f32 = 4.0;
const DEPTH: f32 = 0.70;
/// The basin is filled to the elevation of the asphalt at its lip.
pub const WATER_LEVEL: f32 = 0.0;

/// Classify a wheel or hull sample in world space. The outer verge is grass.
pub fn surface_at(x: f32, z: f32) -> SurfaceType {
    if z < SHORE_Z {
        SurfaceType::Water
    } else if x.abs() >= 10.0 || z >= 12.0 {
        SurfaceType::Grass
    } else if (-4.0..10.0).contains(&z) && x.abs() >= 3.0 {
        if x < 0.0 {
            SurfaceType::Ice
        } else {
            SurfaceType::Mud
        }
    } else {
        SurfaceType::Asphalt
    }
}

/// Ground elevation in meters and upward unit normal, including the submerged bed.
/// A plane y = f(z) has normal (0, 1, −f′(z)). At either crease use the flat side.
pub fn ground_at(_x: f32, z: f32) -> (f32, Vec3) {
    let distance = SHORE_Z - z;
    if distance <= 0.0 {
        (WATER_LEVEL, Vec3::Y)
    } else if distance >= RAMP_LENGTH {
        (WATER_LEVEL - DEPTH, Vec3::Y)
    } else {
        let grade = DEPTH / RAMP_LENGTH;
        (
            WATER_LEVEL - grade * distance,
            Vec3::new(0.0, 1.0, -grade).normalize(),
        )
    }
}

pub struct TerrainPlugin;

fn is_track(world: Res<WorldConfig>) -> bool {
    world.environment == Environment::Track
}

/// Optional visual attached to a fixed box, cylinder or capsule collider.
/// Paths are relative to Bevy's assets directory. The simulation never reads
/// the file or builds a collision mesh from the model.
#[derive(Component)]
pub struct PropVisual(pub &'static str);

impl Plugin for TerrainPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<WorldConfig>()
            .add_systems(Startup, spawn_course.run_if(is_track));
        super::streaming::install(app);
    }
}

/// Rapier stores one Z column at a time, including both endpoints of each axis.
/// Fixing internal edges prevents small impulses as tires cross coplanar triangles.
fn heightfield() -> Collider {
    let width = 2 * HALF_WIDTH;
    let length = 2 * HALF_LENGTH;
    let heights = (-HALF_WIDTH..=HALF_WIDTH)
        .flat_map(|x| (-HALF_LENGTH..=HALF_LENGTH).map(move |z| ground_at(x as f32, z as f32).0))
        .collect();
    Collider::heightfield_with_flags(
        heights,
        length as usize + 1,
        width as usize + 1,
        Vec3::new(width as f32, 1.0, length as f32),
        HeightFieldFlags::FIX_INTERNAL_EDGES,
    )
}

/// Centers and full extents of the perimeter rails and four LiDAR landmarks.
fn barriers() -> impl Iterator<Item = (Vec3, Vec3)> {
    let x = HALF_WIDTH as f32;
    let z = HALF_LENGTH as f32;
    [-1.0, 1.0].into_iter().flat_map(move |side| {
        [
            (
                Vec3::new(side * x, 0.25, 0.0),
                Vec3::new(0.30, 2.2, 2.0 * z),
            ),
            (
                Vec3::new(0.0, 0.25, side * z),
                Vec3::new(2.0 * x, 2.2, 0.30),
            ),
            (Vec3::new(side * 2.7, 0.75, -4.45), Vec3::new(0.3, 1.5, 0.3)),
            (Vec3::new(side * 2.7, 0.75, 10.45), Vec3::new(0.3, 1.5, 0.3)),
        ]
    })
}

/// Build solid geometry only. Water is a volume sampled by the force systems.
fn spawn_course(mut commands: Commands) {
    commands.spawn((
        RigidBody::Fixed,
        heightfield(),
        ColliderMaterial::Terrain,
        Friction::new(1.0),
        Transform::IDENTITY,
    ));
    for (center, size) in barriers() {
        let half = size * 0.5;
        commands.spawn((
            RigidBody::Fixed,
            Collider::cuboid(half.x, half.y, half.z),
            ActiveHooks::MODIFY_SOLVER_CONTACTS,
            ColliderMaterial::Solid(MaterialId::Steel),
            Transform::from_translation(center),
        ));
    }
}

#[cfg(feature = "viewer")]
pub use view::TerrainViewPlugin;

#[cfg(feature = "viewer")]
mod view {
    use super::*;
    use bevy::{asset::RenderAssetUsages, render::render_resource::PrimitiveTopology};

    pub struct TerrainViewPlugin;

    impl Plugin for TerrainViewPlugin {
        fn build(&self, app: &mut App) {
            super::super::forest_view::install(app);
            app.add_systems(Startup, draw_course.run_if(is_track))
                .add_systems(Update, attach_props);
        }
    }

    type NewProp = (Added<PropVisual>, With<Collider>);

    /// Load scene zero only for props that have an explicit physical shape.
    fn attach_props(
        mut commands: Commands,
        assets: Res<AssetServer>,
        props: Query<(Entity, &PropVisual), NewProp>,
    ) {
        for (entity, visual) in &props {
            let scene = GltfAssetLabel::Scene(0).from_asset(visual.0);
            commands
                .entity(entity)
                .insert(WorldAssetRoot(assets.load(scene)));
        }
    }

    /// A single opaque mesh with independent triangles for crisp material boundaries.
    fn course_mesh() -> Mesh {
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut colors = Vec::new();
        for col in -HALF_WIDTH..HALF_WIDTH {
            for row in -HALF_LENGTH..HALF_LENGTH {
                let (x, z) = (col as f32, row as f32);
                let (mid_x, mid_z) = (x + 0.5, z + 0.5);
                let normal = ground_at(mid_x, mid_z).1;
                let (tint, variation) = match surface_at(mid_x, mid_z) {
                    SurfaceType::Asphalt => (Color::srgb_u8(63, 72, 84), 0.035),
                    SurfaceType::Ice => (Color::srgb_u8(165, 218, 237), 0.12),
                    SurfaceType::Mud | SurfaceType::Dirt => (Color::srgb_u8(155, 95, 63), 0.18),
                    SurfaceType::Grass => (Color::srgb_u8(103, 143, 95), 0.12),
                    SurfaceType::Water => (Color::srgb_u8(36, 114, 139), 0.10),
                };
                let c = tint.to_linear();
                // Vary only the paint, keeping the wheels on the exact physical plane.
                for (k, face) in [
                    [(x, z), (x, z + 1.), (x + 1., z)],
                    [(x + 1., z), (x, z + 1.), (x + 1., z + 1.)],
                ]
                .into_iter()
                .enumerate()
                {
                    let shade = 1.0 + variation * (x * 7.3 + z * 4.2 + k as f32 * 2.4).sin();
                    for (px, pz) in face {
                        positions.push([px, ground_at(px, pz).0, pz]);
                        normals.push(normal.to_array());
                        colors.push([c.red * shade, c.green * shade, c.blue * shade, 1.0]);
                    }
                }
            }
        }
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    }

    /// Render the basin, raised rails, reflective bands and one-meter lane ticks.
    fn draw_course(
        mut commands: Commands,
        mut meshes: ResMut<Assets<Mesh>>,
        mut materials: ResMut<Assets<StandardMaterial>>,
    ) {
        commands.spawn((
            Mesh3d(meshes.add(course_mesh())),
            MeshMaterial3d(materials.add(StandardMaterial {
                perceptual_roughness: 0.88,
                ..default()
            })),
        ));
        let length = HALF_LENGTH as f32 + SHORE_Z;
        commands.spawn((
            Mesh3d(
                meshes.add(
                    Plane3d::default()
                        .mesh()
                        .size(2.0 * HALF_WIDTH as f32, length),
                ),
            ),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgba(0.06, 0.67, 0.82, 0.55),
                alpha_mode: AlphaMode::Blend,
                perceptual_roughness: 0.19,
                ..default()
            })),
            Transform::from_xyz(0.0, WATER_LEVEL, SHORE_Z - length * 0.5),
        ));

        let cube = meshes.add(Cuboid::from_length(1.0));
        let rail = materials.add(Color::srgb_u8(42, 53, 67));
        let white = materials.add(Color::srgb_u8(225, 236, 237));
        let amber = materials.add(Color::srgb_u8(255, 172, 48));
        let mut block = |at: Vec3, size: Vec3, material: &Handle<StandardMaterial>| {
            commands.spawn((
                Mesh3d(cube.clone()),
                MeshMaterial3d(material.clone()),
                Transform::from_translation(at).with_scale(size),
            ));
        };
        for (center, size) in barriers() {
            block(center, size, &rail);
            let top = center + Vec3::Y * (size.y * 0.5 - 0.10);
            let band = Vec3::new(size.x + 0.01, 0.13, size.z + 0.01);
            block(top, band, &white);
            if size.x < 1.0 && size.z < 1.0 {
                block(top - Vec3::Y * 0.21, band, &amber);
                block(top - Vec3::Y * 0.42, band, &amber);
            }
        }
        for sign in [-1.0, 1.0] {
            block(
                Vec3::new(sign * 2.95, 0.002, 3.0),
                Vec3::new(0.10, 0.004, 14.0),
                &white,
            );
            for z in -4..=10 {
                let width = if z % 5 == 0 { 0.60 } else { 0.23 };
                block(
                    Vec3::new(sign * (2.9 - width * 0.5), 0.002, z as f32),
                    Vec3::new(width, 0.004, 0.07),
                    &white,
                );
            }
        }
        for i in -6..=6 {
            block(
                Vec3::new(i as f32 * 0.4, 0.002, -4.72),
                Vec3::new(0.25, 0.004, 0.18),
                &amber,
            );
        }
        for i in 0..8 {
            block(
                Vec3::new(0.0, 0.002, -3.5 + i as f32 * 2.0),
                Vec3::new(0.09, 0.004, 0.95),
                &white,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pad_and_shore_boundaries_are_unambiguous() {
        assert_eq!(surface_at(0.0, 6.0), SurfaceType::Asphalt);
        assert_eq!(surface_at(-3.0, 6.0), SurfaceType::Ice);
        assert_eq!(surface_at(3.0, 6.0), SurfaceType::Mud);
        assert_eq!(surface_at(10.0, 6.0), SurfaceType::Grass);
        assert_eq!(surface_at(4.0, SHORE_Z), SurfaceType::Asphalt);
        assert_eq!(surface_at(4.0, SHORE_Z - 0.01), SurfaceType::Water);
    }

    #[test]
    fn rapier_height_and_normal_match_dry_land_ramp_and_bed() {
        let floor = heightfield();
        for z in [6.4, -5.2, -7.7, -8.9, -10.2] {
            let x = -1.35;
            let (height, normal) = ground_at(x, z);
            let hit = floor
                .cast_ray_and_get_normal(
                    Vec3::ZERO,
                    Quat::IDENTITY,
                    Vec3::new(x, 3.0, z),
                    Vec3::NEG_Y,
                    5.0,
                    true,
                )
                .unwrap();
            assert!((hit.point.y - height).abs() < 1e-5);
            assert!(hit.normal.dot(normal) > 0.9999);
        }
    }
}
