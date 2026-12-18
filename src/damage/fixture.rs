//! Spawn the whole assembly in one rigid pose. The optional contact target
//! is a real static collider, with the same material hook as forest obstacles.
use super::{DamageConfig, DamageState, config::Shape};
use crate::{
    WorldConfig,
    plugins::{
        contacts::ColliderMaterial,
        robot::{Rover, Wheel},
    },
    robotics::Robot,
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use serde::Serialize;

#[derive(Component)]
pub(crate) struct Target {
    #[cfg(feature = "viewer")]
    shape: Shape,
    #[cfg(feature = "viewer")]
    size: f32,
}

#[derive(Serialize)]
pub(super) struct InitialState {
    position_m: [f32; 3],
    rotation_xyzw: [f32; 4],
    velocity_mps: [f32; 3],
    angular_rad_s: [f32; 3],
}

type Assembly<'w, 's> = Query<
    'w,
    's,
    (
        &'static mut Transform,
        &'static mut Velocity,
        Option<&'static Wheel>,
    ),
    Or<(With<Rover>, With<Wheel>)>,
>;

pub(crate) fn prepare(
    mut commands: Commands,
    config: Res<DamageConfig>,
    robot: Res<Robot>,
    world: Res<WorldConfig>,
    mut bodies: Assembly,
    mut imu: ResMut<crate::plugins::sensors::ImuReading>,
    mut state: ResMut<DamageState>,
) {
    let Some(settings) = &config.0 else { return };
    if let Some(c) = config.endurance() {
        assert!(c.supports(&world, &robot), "F07 requires the forest MK1");
        state.endurance = Some(Box::new(crate::endurance::EnduranceState::new(c)));
    }
    state.power = config
        .electrical()
        .map(|c| Box::new(crate::electrical::PowerState::new(c)));
    state.frame = config
        .frame()
        .map(|f| Box::new(crate::frame::FrameState::new(f, &robot)));
    let start = config.spawn();
    let mut pose = *bodies.iter().find(|(_, _, w)| w.is_none()).unwrap().0;
    let mut motion = Velocity::zero();
    if let Some(d) = &settings.drop {
        let rotation = Quat::from_rotation_z(d.roll_deg.to_radians())
            * Quat::from_rotation_x(d.pitch_deg.to_radians());
        // Support of a rounded X cylinder along world down, in local axes.
        let down = rotation.inverse() * Vec3::NEG_Y;
        let edge = Vec3::X * down.x.signum() * (robot.width * 0.5 - 0.02)
            + Vec3::new(0., down.y, down.z).normalize_or_zero() * (robot.radius - 0.02)
            + down * 0.02;
        let lowest = robot
            .anchors
            .iter()
            .map(|a| rotation * (*a + edge))
            .chain([rotation * (down.signum() * robot.hull_size * 0.5)])
            .min_by(|a, b| a.y.total_cmp(&b.y))
            .unwrap();
        let ground = world.sample(start.x, start.y).height;
        let mut top = ground;
        if let Some(material) = d.material {
            top += 0.18;
            let (at, _size, collider) = match d.shape {
                Shape::Rock => {
                    let radius = 0.30;
                    (
                        Vec3::new(start.x + lowest.x, top - radius, start.y + lowest.z),
                        radius,
                        Collider::ball(radius),
                    )
                }
                Shape::Plate => {
                    let half = 1.5;
                    (
                        Vec3::new(start.x, top - 0.09, start.y),
                        half,
                        Collider::cuboid(half, 0.09, half),
                    )
                }
                Shape::Terrain => unreachable!("validated fixture"),
            };
            commands.spawn((
                Target {
                    #[cfg(feature = "viewer")]
                    shape: d.shape,
                    #[cfg(feature = "viewer")]
                    size: _size,
                },
                Transform::from_translation(at),
                ColliderMaterial::Solid(material),
                ActiveHooks::MODIFY_SOLVER_CONTACTS,
                collider,
            ));
        }
        pose.translation.x = start.x;
        pose.translation.z = start.y;
        pose.rotation = rotation;
        pose.translation.y = top + d.height_m - lowest.y;
        motion.linear = Vec3::from_array(d.velocity_mps);
        motion.angular = Vec3::from_array(d.angular_rad_s);
        imu.last_velocity = motion.linear;
        for (mut transform, mut velocity, wheel) in &mut bodies {
            let local = wheel.map_or(Vec3::ZERO, |w| robot.anchors[w.slot()]);
            *transform = pose * Transform::from_translation(local);
            let com = if wheel.is_some() {
                local
            } else {
                robot
                    .hull_inertia
                    .map_or(Vec3::ZERO, |m| m.local_center_of_mass)
            };
            velocity.linear = motion.linear + motion.angular.cross(rotation * com);
            velocity.angular = motion.angular;
        }
    }
    if config.mission().is_some() {
        state.mission = Some(Box::new(crate::mission::Mission::start(
            &state, &robot, &pose,
        )));
    }
    state.initial = Some(InitialState {
        position_m: pose.translation.to_array(),
        rotation_xyzw: pose.rotation.to_array(),
        velocity_mps: motion.linear.to_array(),
        angular_rad_s: motion.angular.to_array(),
    });
}

#[cfg(feature = "viewer")]
pub(crate) struct TargetVisual {
    shape: Shape,
    size: f32,
    mesh: Handle<Mesh>,
    paint: Handle<StandardMaterial>,
}

#[cfg(feature = "viewer")]
pub fn draw_target(
    mut commands: Commands,
    targets: Query<(Entity, &Target), Added<Target>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut paints: ResMut<Assets<StandardMaterial>>,
    mut visual: Local<Option<TargetVisual>>,
) {
    for (entity, target) in &targets {
        // Keep at most one fixture, even if the operator changes the preset.
        if visual
            .as_ref()
            .is_some_and(|v| v.shape != target.shape || v.size != target.size)
        {
            *visual = None;
        }
        let asset = visual.get_or_insert_with(|| TargetVisual {
            shape: target.shape,
            size: target.size,
            mesh: match target.shape {
                Shape::Rock => meshes.add(Sphere::new(target.size).mesh().ico(2).unwrap()),
                Shape::Plate => meshes.add(Cuboid::new(target.size * 2., 0.18, target.size * 2.)),
                Shape::Terrain => unreachable!(),
            },
            paint: paints.add(StandardMaterial::from(Color::srgb_u8(113, 108, 103))),
        });
        commands.entity(entity).insert((
            Mesh3d(asset.mesh.clone()),
            MeshMaterial3d(asset.paint.clone()),
        ));
    }
}
