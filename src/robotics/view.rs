//! A separate transform proxy for each Rapier body. Render resources can
//! arrive after spawn and survive a reset without touching body archetypes.
use super::{Robot, geometry, rig::SensorHead};
use crate::{
    damage::DamageState,
    plugins::robot::{Rover, Wheel},
    sim_state::SimControl,
};
use bevy::{
    asset::RenderAssetUsages, mesh::Indices, prelude::*, render::render_resource::PrimitiveTopology,
};

pub struct RobotModelPlugin;

impl Plugin for RobotModelPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, load_meshes)
            .add_systems(
                Update,
                (sync_model, draw_frames.run_if(|c: Res<SimControl>| c.debug)),
            )
            .add_systems(
                PostUpdate,
                (sync_heads, sync_rails).before(TransformSystems::Propagate),
            );
    }
}

struct Instance {
    local: Transform,
    head: Option<SensorVisual>,
    rail: Option<usize>,
    mesh: Handle<Mesh>,
    material: Handle<StandardMaterial>,
}

/// The MK1 rail mesh has vertices at the two ends only. Reuse that same
/// primitive between sample stations, including both crossmember joints.
pub(crate) const RAIL_STATIONS: [f32; 9] = [-0.70, -0.54, -0.36, -0.18, 0., 0.18, 0.36, 0.54, 0.70];

#[derive(Component)]
struct RailSegment {
    side: usize,
    center: Vec3,
    start: f32,
    end: f32,
}

fn sync_rails(damage: Res<DamageState>, mut sections: Query<(&RailSegment, &mut Transform)>) {
    let Some(frame) = &damage.frame else { return };
    for (section, mut pose) in &mut sections {
        let at = |z| section.center + Vec3::new(0., frame.offset_m(section.side, z), z);
        let (a, b) = (at(section.start), at(section.end));
        let span = b - a;
        pose.set_if_neq(Transform {
            translation: (a + b) * 0.5,
            rotation: Quat::from_rotation_x(-span.y.atan2(span.z)),
            scale: Vec3::new(1., 1., span.length() / 1.40),
        });
    }
}

/// Both the procedural and imported meshes remain children of the visual
/// chassis. Store the original mounting offset so repeated updates never
/// accumulate rotation, even when the head is loaded after an impact.
#[derive(Component, Clone, Copy)]
pub(crate) struct SensorVisual {
    head: SensorHead,
    offset: Transform,
}

impl SensorVisual {
    pub(crate) fn camera(offset: Transform) -> Self {
        Self {
            head: SensorHead::Camera,
            offset,
        }
    }

    pub(crate) fn lidar(offset: Transform) -> Self {
        Self {
            head: SensorHead::Lidar,
            offset,
        }
    }

    fn from_rig(head: SensorHead, robot: &Robot, local: Transform) -> Self {
        let mount = match head {
            SensorHead::Camera => robot.camera,
            SensorHead::Lidar => robot.lidar,
        };
        let inverse = mount.rotation.inverse();
        let offset = Transform::from_translation(inverse * (local.translation - mount.translation))
            .with_rotation(inverse * local.rotation);
        Self { head, offset }
    }
}

fn sync_heads(
    robot: Res<Robot>,
    damage: Res<DamageState>,
    mut heads: Query<(&SensorVisual, &mut Transform)>,
) {
    for (visual, mut pose) in &mut heads {
        let mount = match visual.head {
            SensorHead::Camera => damage.camera(&robot),
            SensorHead::Lidar => damage.lidar(&robot),
        };
        pose.set_if_neq(mount * visual.offset);
    }
}

/// Reuse the same mesh handles across repeated wheel nodes and episode resets.
#[derive(Resource, Default)]
pub struct RobotMeshes([Vec<Instance>; 5]);

#[derive(Component)]
pub struct ModelVisual(pub Entity);

fn load_meshes(
    robot: Res<Robot>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) -> Result {
    let Some(source) = &robot.source else {
        return Ok(());
    };
    let glb = geometry::parse(&source.model)?;
    let mut library = Vec::new();
    for primitives in geometry::read(&glb)? {
        let mut handles = Vec::new();
        for p in primitives {
            let mesh = Mesh::new(
                PrimitiveTopology::TriangleList,
                RenderAssetUsages::default(),
            )
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, p.positions)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, p.normals)
            .with_inserted_indices(Indices::U32(p.indices));
            let [r, g, b, a] = p.color;
            let material = StandardMaterial {
                base_color: Color::linear_rgba(r, g, b, a),
                metallic: p.metallic,
                perceptual_roughness: p.roughness,
                ..default()
            };
            handles.push((meshes.add(mesh), materials.add(material)));
        }
        library.push(handles);
    }
    let mut cache = RobotMeshes::default();
    for (name, frame) in &source.rig.nodes {
        let (Some(index), Some(slot)) = (frame.mesh, frame.body) else {
            continue;
        };
        // Wheel rigid bodies use the unrotated chassis basis. Preserve any
        // initial tread rotation about X as part of the local mesh pose.
        let mut local = frame.pose();
        if slot != 0 {
            local.translation -= robot.anchors[slot - 1];
        }
        let handles = library
            .get(index)
            .ok_or_else(|| format!("unknown mesh {index} for {name}"))?;
        for (mesh, material) in handles {
            cache.0[slot].push(Instance {
                local,
                head: frame
                    .sensor
                    .map(|head| SensorVisual::from_rig(head, &robot, local)),
                rail: match name.as_str() {
                    "Frame_Left" => Some(0),
                    "Frame_Right" => Some(1),
                    _ => None,
                },
                mesh: mesh.clone(),
                material: material.clone(),
            });
        }
    }
    commands.insert_resource(cache);
    Ok(())
}

type PhysicsBodies<'w, 's> = Query<
    'w,
    's,
    (Entity, &'static Transform, Option<&'static Wheel>),
    (Or<(With<Rover>, With<Wheel>)>, Without<ModelVisual>),
>;

fn sync_model(
    mut commands: Commands,
    damage: Res<DamageState>,
    cache: Option<Res<RobotMeshes>>,
    bodies: PhysicsBodies,
    mut visuals: Query<(Entity, &ModelVisual, &mut Transform)>,
) {
    let mut attached = [false; 5];
    let slot = |wheel: Option<&Wheel>| wheel.map_or(0, |w| 1 + w.slot());
    for (root, target, mut visual) in &mut visuals {
        if let Ok((_, pose, wheel)) = bodies.get(target.0) {
            *visual = *pose;
            attached[slot(wheel)] = true;
        } else {
            commands.entity(root).despawn();
        }
    }
    let Some(cache) = cache else { return };
    for (entity, pose, wheel) in &bodies {
        let i = slot(wheel);
        if attached[i] {
            continue;
        }
        let root = commands
            .spawn((ModelVisual(entity), *pose, Visibility::default()))
            .id();
        for item in &cache.0[i] {
            if let Some(side) = item.rail
                && damage.frame.is_some()
            {
                for pair in RAIL_STATIONS.windows(2) {
                    commands.spawn((
                        ChildOf(root),
                        Mesh3d(item.mesh.clone()),
                        MeshMaterial3d(item.material.clone()),
                        Transform::IDENTITY,
                        RailSegment {
                            side,
                            center: item.local.translation,
                            start: pair[0],
                            end: pair[1],
                        },
                    ));
                }
                continue;
            }
            let mut child = commands.spawn((
                ChildOf(root),
                Mesh3d(item.mesh.clone()),
                MeshMaterial3d(item.material.clone()),
                item.local,
            ));
            if let Some(head) = item.head {
                child.insert(head);
            }
        }
    }
}

// These gizmos use the existing operator-only layer, including during captures.
fn draw_frames(
    mut gizmos: Gizmos,
    robot: Res<Robot>,
    damage: Res<DamageState>,
    hull: Single<&Transform, With<Rover>>,
) {
    let x = Color::srgb(1., 0.23, 0.16);
    let y = Color::srgb(0.24, 1., 0.35);
    let forward = Color::srgb(0.12, 0.65, 1.);
    for (slot, anchor) in robot.anchors.into_iter().enumerate() {
        if damage.is_detached(slot) {
            continue;
        }
        let hinge = damage.frame.as_ref().map_or_else(
            || Transform::from_translation(anchor),
            |frame| frame.anchor(&robot, slot),
        );
        let center = hull.transform_point(hinge.translation);
        let arm = hull.rotation * hinge.rotation * Vec3::X * (robot.width * 0.5 + 0.22);
        gizmos.arrow(center - arm, center + arm, x);
    }
    for mount in [
        damage.lidar(&robot),
        damage.camera(&robot),
        damage.imu(&robot),
    ] {
        let frame = **hull * mount;
        let start = frame.translation;
        for (axis, color) in [
            (*frame.right(), x),
            (*frame.up(), y),
            (*frame.forward(), forward),
        ] {
            gizmos.arrow(start, start + axis * 0.38, color);
        }
    }
}
