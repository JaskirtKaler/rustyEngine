//! Sensors sample the pose written back by Rapier. Rendering only reads the last scan.

use super::robot::{Rover, Wheel, center_of_mass};
use crate::{
    damage::{DamageState, Detached},
    robotics::Robot,
    sim_state::{DT, SimConfig, SimControl, SimSet},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use rand::{RngExt, SeedableRng, rngs::Xoshiro256PlusPlus};
use rand_distr::StandardNormal;

pub const RAY_COUNT: usize = 16;
pub const MAX_RANGE: f32 = 30.0;

/// The sensor pose is captured with the scan so dropped frames cannot move old hits.
#[derive(Resource, Default)]
pub struct LidarScan {
    /// Left to right, in metres. A miss returns MAX_RANGE, a dropped sample returns None.
    pub distances: [Option<f32>; RAY_COUNT],
    /// Completed tick of the last scan, cleared immediately on power loss.
    /// A fully dropped scan still has a timestamp if the scanner ran.
    pub sample_tick: Option<u64>,
    /// Distinguish a known interruption from an invalid missing timestamp.
    pub(crate) power_gap: bool,
    origin: Vec3,
    rotation: Quat,
}

impl LidarScan {
    /// Ignore dropped rays. A complete dropout has no range statistics.
    pub fn min_max(&self) -> Option<(f32, f32)> {
        let mut valid = self.distances.iter().flatten().copied();
        let first = valid.next()?;
        Some(valid.fold((first, first), |(lo, hi), d| (lo.min(d), hi.max(d))))
    }

    /// The fan spans 180 degrees in the scanner's local XZ plane, centred on -Z.
    fn direction(&self, index: usize) -> Vec3 {
        let yaw = (0.5 - index as f32 / (RAY_COUNT - 1) as f32) * std::f32::consts::PI;
        self.rotation * Quat::from_rotation_y(yaw) * Vec3::NEG_Z
    }

    /// World-space rays at the original sample pose, omitting dropped readings.
    #[cfg(feature = "viewer")]
    pub(super) fn beams(&self) -> impl Iterator<Item = (Vec3, Vec3, bool)> + '_ {
        self.distances.iter().enumerate().filter_map(|(index, &d)| {
            let d = d?;
            Some((
                self.origin,
                self.origin + self.direction(index) * d,
                d < MAX_RANGE,
            ))
        })
    }
}

/// Body-frame IMU at the chassis centre. Drop fixtures initialize the starting speed.
#[derive(Resource, Default)]
pub struct ImuReading {
    /// Specific force (m/s²), approximately +9.81 on Y when stationary and level.
    pub acceleration: Vec3,
    /// Angular rate (rad/s), including configured gyro bias and noise.
    pub angular_velocity: Vec3,
    /// None until the first powered sample after startup or a power gap.
    pub sample_tick: Option<u64>,
    pub(crate) last_velocity: Vec3,
    pub(crate) last_unpowered_tick: Option<u64>,
}

pub struct SensorsPlugin;

impl Plugin for SensorsPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<LidarScan>()
            .init_resource::<ImuReading>()
            .init_resource::<DamageState>()
            .add_systems(
                FixedUpdate,
                (sample_lidar, sample_imu)
                    .after(PhysicsSet::Writeback)
                    .in_set(SimSet::Sense),
            );
    }
}

/// Use one spatial query pipeline for the whole scan. Each tick has its own RNG
/// stream, so resetting the tick replays the same noise without storing RNG state.
fn sample_lidar(
    context: ReadRapierContext,
    rover: Single<(Entity, &Transform), With<Rover>>,
    attached: Query<(), (With<Wheel>, Without<Detached>)>,
    (robot, damage): (Res<Robot>, Res<DamageState>),
    config: Res<SimConfig>,
    control: Res<SimControl>,
    mut scan: ResMut<LidarScan>,
) -> Result {
    // Electrical loss invalidates the old ranges between polling ticks.
    // Restoration waits for a scheduled poll before publishing new data.
    if damage.power.as_ref().is_some_and(|p| !p.sensors.lidar) {
        *scan = LidarScan {
            power_gap: true,
            ..default()
        };
        return Ok(());
    }
    if !control
        .tick
        .is_multiple_of(u64::from(config.lidar_period.max(1)))
    {
        return Ok(());
    }
    let (entity, pose) = rover.into_inner();
    let mount = damage.lidar(&robot);
    scan.origin = pose.transform_point(mount.translation);
    scan.rotation = pose.rotation * mount.rotation;
    // Poll a failed instrument on the same schedule. An unavailable beam
    // has no range, unlike a valid miss. Keep the last scan until this poll.
    scan.power_gap = false;
    scan.sample_tick = Some(control.tick + 1);
    if damage.lidar_failed() {
        scan.distances = [None; RAY_COUNT];
        return Ok(());
    }
    let mut rng = Xoshiro256PlusPlus::seed_from_u64(control.tick << 1);
    context.single()?.with_query_pipeline(
        QueryFilter::default()
            .exclude_rigid_body(entity)
            .exclude_sensors()
            .predicate(&|other, _| !attached.contains(other)),
        |pipeline| {
            scan.distances = std::array::from_fn(|index| {
                if rng.random::<f32>() < config.dropout {
                    return None;
                }
                let hit = pipeline.cast_ray(scan.origin, scan.direction(index), MAX_RANGE, true);
                let noise = rng.sample::<f32, _>(StandardNormal) * config.lidar_noise;
                Some(hit.map_or(MAX_RANGE, |(_, d)| (d + noise).clamp(0.0, MAX_RANGE)))
            });
        },
    );
    Ok(())
}

/// Specific force is R⁻¹(Δv/Δt − g). Use the actual elapsed ticks even when
/// the sampling period changes. The local Y gyro acquires a linear bias over time.
fn sample_imu(
    rover: Single<(&Transform, &Velocity), With<Rover>>,
    (robot, damage): (Res<Robot>, Res<DamageState>),
    config: Res<SimConfig>,
    control: Res<SimControl>,
    mut imu: ResMut<ImuReading>,
) {
    let powered = damage.power.as_ref().is_none_or(|p| p.sensors.imu);
    if powered
        && !control
            .tick
            .is_multiple_of(u64::from(config.imu_period.max(1)))
    {
        return;
    }
    let (pose, velocity) = rover.into_inner();
    let step = control.tick + 1;
    // Rapier reports the mass center's velocity. The fixed parts can shift
    // that center away from the chassis origin where the IMU is mounted.
    let mount = damage.imu(&robot);
    let point = pose.transform_point(mount.translation);
    let speed = velocity.linear_velocity_at_point(point, center_of_mass(&robot, pose));
    if !powered {
        // Only retain a kinematic baseline for the next powered interval.
        // Do not report motion from the outage as a new acceleration.
        *imu = ImuReading {
            last_velocity: speed,
            last_unpowered_tick: Some(step),
            ..default()
        };
        return;
    }
    let baseline = imu.sample_tick.or(imu.last_unpowered_tick).unwrap_or(0);
    let elapsed = (step - baseline) as f32 * DT;
    let world_acceleration = (speed - imu.last_velocity) / elapsed;
    let to_local = (pose.rotation * mount.rotation).inverse();
    let mut rng = Xoshiro256PlusPlus::seed_from_u64((control.tick << 1) | 1);
    let mut noise =
        || Vec3::from_array(std::array::from_fn(|_| rng.sample(StandardNormal))) * config.imu_noise;
    imu.acceleration = to_local * (world_acceleration + Vec3::Y * config.gravity) + noise();
    let gyro_bias = Vec3::Y * (config.imu_drift * step as f32 * DT);
    imu.angular_velocity = to_local * velocity.angular + gyro_bias + noise();
    imu.last_velocity = speed;
    imu.last_unpowered_tick = None;
    imu.sample_tick = Some(step);
}

#[cfg(feature = "viewer")]
pub struct SensorViewPlugin;

#[cfg(feature = "viewer")]
impl Plugin for SensorViewPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            Update,
            draw_sensors.run_if(|control: Res<SimControl>| control.debug),
        );
    }
}

/// Draw cyan returns, green contact normals and orange external forces (1 m per 100 N).
#[cfg(feature = "viewer")]
fn draw_sensors(
    mut gizmos: Gizmos,
    scan: Res<LidarScan>,
    context: ReadRapierContext,
    wheels: Query<Entity, With<Wheel>>,
    forces: Query<(&Transform, &ExternalForce)>,
) -> Result {
    for (start, end, _) in scan.beams() {
        gizmos.line(start, end, Color::srgb(0.06, 0.95, 1.0));
    }
    let context = context.single()?;
    for wheel in &wheels {
        for pair in context.contact_pairs_with(wheel) {
            for manifold in pair.manifolds() {
                let sign = if manifold.rigid_body1() == Some(wheel) {
                    -1.0
                } else {
                    1.0
                };
                let normal = manifold.normal() * sign;
                if let Some(contact) = manifold.solver_contact(0) {
                    let p = contact.point();
                    gizmos.arrow(p, p + normal * 0.9, Color::srgb(0.34, 1.0, 0.3));
                }
            }
        }
    }
    for (pose, force) in &forces {
        if force.force.length_squared() > 0.01 {
            let start = pose.translation;
            gizmos.arrow(
                start,
                start + force.force * 0.01,
                Color::srgb(1.0, 0.42, 0.05),
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scanner_fixture() -> App {
        let mut app = App::new();
        app.insert_resource(SimConfig {
            lidar_noise: 0.0,
            lidar_period: 3,
            dropout: 0.0,
            ..default()
        })
        .init_resource::<SimControl>()
        .init_resource::<Robot>()
        .insert_resource(TimestepMode::Fixed {
            dt: DT,
            substeps: 1,
        })
        .add_plugins((
            TransformPlugin,
            bevy::time::TimePlugin,
            RapierPhysicsPlugin::<NoUserData>::default().in_fixed_schedule(),
            SensorsPlugin,
        ));
        let world = app.world_mut();
        world.spawn((
            Rover,
            Transform::IDENTITY,
            RigidBody::Fixed,
            Collider::ball(1.0),
            Velocity::zero(),
        ));
        world.spawn((
            Wheel {
                side: -1.0,
                axle_z: 0.0,
            },
            Transform::from_xyz(-2.0, 0.0, 0.0),
            RigidBody::Fixed,
            Collider::ball(0.8),
        ));
        world.spawn((
            Transform::from_xyz(-5.0, 0.0, 0.0),
            RigidBody::Fixed,
            Collider::cuboid(0.5, 2.0, 0.2),
        ));
        app.finish();
        app.update();
        app
    }

    #[test]
    fn scanner_filters_own_body_and_samples_at_fixed_intervals() {
        let mut app = scanner_fixture();
        let world = app.world_mut();
        world.run_schedule(FixedUpdate);
        let scan = world.resource::<LidarScan>();
        let first = scan.distances[0].unwrap();
        assert_eq!(scan.sample_tick, Some(1));
        assert!((first - 4.5).abs() < 1e-5);
        assert_eq!(scan.min_max(), Some((first, MAX_RANGE)));

        world.resource_mut::<SimConfig>().dropout = 1.0;
        world.resource_mut::<SimControl>().tick = 1;
        world.run_schedule(FixedUpdate);
        assert_eq!(world.resource::<LidarScan>().distances[0], Some(first));
        assert_eq!(world.resource::<LidarScan>().sample_tick, Some(1));
        world.resource_mut::<SimControl>().tick = 3;
        world.run_schedule(FixedUpdate);
        assert_eq!(world.resource::<LidarScan>().min_max(), None);
        assert_eq!(world.resource::<LidarScan>().sample_tick, Some(4));

        world.resource_mut::<SimConfig>().dropout = 0.0;
        world.resource_mut::<SimConfig>().lidar_noise = 0.1;
        let mut first_noisy_scan = || {
            *world.resource_mut::<ImuReading>() = ImuReading::default();
            world.resource_mut::<SimControl>().tick = 0;
            world.run_schedule(FixedUpdate);
            world.resource::<LidarScan>().distances
        };
        let noisy = first_noisy_scan();
        assert_ne!(noisy[0], Some(first));
        assert_eq!(noisy, first_noisy_scan());

        // Reverse the mount and move it a metre farther from the target.
        // The same wall now appears at the opposite end of the scan.
        world.resource_mut::<SimConfig>().lidar_noise = 0.;
        world.resource_mut::<Robot>().lidar = Transform::from_xyz(1., 0.48, 0.)
            .with_rotation(Quat::from_rotation_y(std::f32::consts::PI));
        world.run_schedule(FixedUpdate);
        let mounted = world.resource::<LidarScan>();
        assert_eq!(mounted.distances[0], Some(MAX_RANGE));
        assert!((mounted.distances[RAY_COUNT - 1].unwrap() - 5.5).abs() < 1e-5);
    }

    #[test]
    fn bracket_and_debris_affect_only_due_samples() {
        let mut app = scanner_fixture();
        let world = app.world_mut();
        let wheel = world
            .query_filtered::<Entity, With<Wheel>>()
            .single(world)
            .unwrap();
        let step = |w: &mut World, tick: u64| {
            w.resource_mut::<SimControl>().tick = tick - 1;
            w.run_schedule(FixedUpdate);
            let scan = w.resource::<LidarScan>();
            (scan.sample_tick, scan.distances)
        };
        let first = step(world, 1);
        assert!((first.1[0].unwrap() - 4.5).abs() < 1e-5);
        // A 24° left offset moves the wall two beams to the right.
        world.insert_resource(DamageState::with_brackets(-24., 0., false));
        assert_eq!(step(world, 2), first);
        let (stamp, tilted) = step(world, 4);
        assert_eq!(stamp, Some(4));
        assert_eq!(tilted[0], Some(MAX_RANGE));
        assert!((tilted[2].unwrap() - 4.5).abs() < 1e-5);

        // The same sphere, at the same pose, now blocks the wall. Its
        // horizontal half-chord is sqrt(0.8² − 0.48²) = 0.64 m.
        world.entity_mut(wheel).insert(Detached);
        let debris = step(world, 7);
        assert!((debris.1[2].unwrap() - 1.36).abs() < 1e-5);
        world.insert_resource(DamageState::with_brackets(-24., 0., true));
        assert_eq!(step(world, 8), debris);
        assert_eq!(step(world, 10), (Some(10), [None; RAY_COUNT]));
    }

    #[test]
    fn power_gap_discards_old_samples_immediately_and_waits_for_the_next_poll() {
        use crate::{damage::DamageConfig, electrical::PowerState};
        // Use the real unpowered state in the isolated 3-tick fixture.
        let preset =
            DamageConfig::from_json(include_str!("../../assets/damage/e08-empty.json")).unwrap();
        let mut app = scanner_fixture();
        let world = app.world_mut();
        world.resource_mut::<SimConfig>().imu_period = 3;
        world.run_schedule(FixedUpdate);
        assert!(world.resource::<LidarScan>().min_max().is_some());
        assert_eq!(world.resource::<ImuReading>().sample_tick, Some(1));

        world.resource_mut::<DamageState>().power =
            Some(Box::new(PowerState::new(preset.electrical().unwrap())));
        for tick in [1, 2] {
            if tick == 2 {
                world.resource_mut::<DamageState>().power = None;
            }
            world.resource_mut::<SimControl>().tick = tick;
            world.run_schedule(FixedUpdate);
            let scan = world.resource::<LidarScan>();
            assert!(scan.power_gap && scan.sample_tick.is_none());
            assert_eq!(scan.distances, [None; RAY_COUNT]);
            let imu = world.resource::<ImuReading>();
            assert_eq!(imu.sample_tick, None);
            assert_eq!(imu.last_unpowered_tick, Some(2));
            assert_eq!(imu.acceleration, Vec3::ZERO);
        }
        world.resource_mut::<SimControl>().tick = 3;
        world.run_schedule(FixedUpdate);
        let scan = world.resource::<LidarScan>();
        assert!(!scan.power_gap && scan.min_max().is_some());
        assert_eq!(scan.sample_tick, Some(4));
        let imu = world.resource::<ImuReading>();
        assert_eq!(imu.last_unpowered_tick, None);
        assert_eq!(imu.sample_tick, Some(4));
        assert_eq!(imu.acceleration, Vec3::Y * 9.81);
    }

    #[test]
    fn imu_measures_gravity_at_rest_and_zero_in_free_fall() {
        let mut app = App::new();
        app.insert_resource(SimConfig {
            imu_noise: 0.0,
            imu_drift: 0.0,
            imu_period: 2,
            gravity: 9.81,
            ..default()
        })
        .init_resource::<SimControl>()
        .init_resource::<Robot>()
        .init_resource::<DamageState>()
        .init_resource::<ImuReading>()
        .add_systems(FixedUpdate, sample_imu);
        let world = app.world_mut();
        let rover = world
            .spawn((Rover, Transform::IDENTITY, Velocity::zero()))
            .id();
        world.run_schedule(FixedUpdate);
        assert_eq!(world.resource::<ImuReading>().acceleration, Vec3::Y * 9.81);
        assert_eq!(world.resource::<ImuReading>().sample_tick, Some(1));
        world.resource_mut::<SimControl>().tick = 1;
        world.run_schedule(FixedUpdate);
        assert_eq!(world.resource::<ImuReading>().sample_tick, Some(1));
        world.get_mut::<Velocity>(rover).unwrap().linear.y = -9.81 * 2.0 * DT;
        world.resource_mut::<SimControl>().tick = 2;
        world.run_schedule(FixedUpdate);
        assert!(world.resource::<ImuReading>().acceleration.length() < 1e-5);
        assert_eq!(world.resource::<ImuReading>().sample_tick, Some(3));
    }
}
