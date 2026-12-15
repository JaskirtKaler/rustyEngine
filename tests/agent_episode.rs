//! Exercise the episode contract without transport, a display or wall-clock stepping.
use bevy::prelude::*;
use rusty_engine::{
    WorldConfig,
    agent::{ACTION_TICKS, Action, EndReason, Episode, EpisodeError, TIME_LIMIT},
    headless_app_with,
    plugins::{
        robot::{DriveInput, Rover},
        sensors::{ImuReading, LidarScan},
    },
    sim_state::SimControl,
};

const SEED: u64 = 12345;
const FORWARD: Action = Action {
    throttle: 1.,
    turn: 0.,
};

#[test]
fn reset_is_unsampled_and_repeated_reads_do_not_advance() {
    let mut episode = Episode::new(SEED).unwrap();
    let initial = episode.observe().unwrap();
    assert_eq!(initial.tick, 0);
    let obs = initial.observation;
    assert_eq!(obs.goal_right_forward_m, [0., 64.]);
    assert_eq!((obs.lidar_age_ticks, obs.imu_age_ticks), (-1, -1));
    assert_eq!(obs.lidar_valid, [false; 16]);
    assert_eq!(obs.lidar_m, [0.; 16]);
    assert_eq!(obs.imu_accel_mps2, [0.; 3]);
    assert_eq!(obs.imu_gyro_rad_s, [0.; 3]);

    let action = episode.step(FORWARD).unwrap();
    assert_eq!(
        (
            action.from_tick,
            action.ticks_advanced,
            action.snapshot.tick
        ),
        (0, 12, 12)
    );
    assert!((action.reward - 0.000_444_89).abs() < 0.000_02);
    let obs = action.snapshot.observation;
    assert_eq!((obs.lidar_age_ticks, obs.imu_age_ticks), (11, 0));
    assert_eq!(obs.lidar_valid, [true; 16]);
    let nearest = obs.lidar_m.into_iter().reduce(f32::min).unwrap();
    assert!((nearest - 10.124).abs() < 0.01);
    let first = episode.observe().unwrap();
    std::thread::sleep(std::time::Duration::from_millis(30));
    assert_eq!(first, action.snapshot);
    assert_eq!(episode.observe().unwrap(), first);
    assert_eq!(episode.tick(), 12);

    episode
        .step(Action {
            turn: -1.,
            ..FORWARD
        })
        .unwrap();
    assert_eq!(episode.reset(SEED).unwrap(), initial);
    let replay = episode.step(FORWARD).unwrap();
    assert!((replay.reward - action.reward).abs() < 0.000_02);
    assert!(
        Vec2::from(replay.snapshot.observation.goal_right_forward_m)
            .distance(obs.goal_right_forward_m.into())
            < 0.005
    );
}

#[test]
fn reject_non_finite_or_out_of_range_controls_before_f32_conversion() {
    let mut episode = Episode::new(SEED).unwrap();
    let state = episode.step(FORWARD).unwrap().snapshot;
    for invalid in [
        f64::NAN,
        f64::NEG_INFINITY,
        f64::INFINITY,
        -1.1,
        1. + f64::EPSILON,
    ] {
        for action in [
            Action {
                throttle: invalid,
                turn: 0.,
            },
            Action {
                turn: invalid,
                ..FORWARD
            },
        ] {
            assert_eq!(episode.step(action), Err(EpisodeError::InvalidAction));
            assert_eq!(episode.observe().unwrap(), state);
        }
    }
}

fn chassis(app: &mut App) -> Transform {
    let world = app.world_mut();
    *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .unwrap()
}

#[test]
fn new_world_and_steering_match_an_independent_tick_runner() {
    let mut episode = Episode::new(SEED).unwrap();
    episode.step(FORWARD).unwrap();
    episode.reset(u64::MAX).unwrap();
    let mut runner = headless_app_with(WorldConfig::forest(u64::MAX));
    for (throttle, turn) in [(1., 0.), (1., 1.), (0., -0.5), (-1., 0.), (0., 0.)] {
        let result = episode.step(Action { throttle, turn }).unwrap();
        runner.insert_resource(DriveInput {
            throttle: throttle as f32,
            turn: turn as f32,
        });
        for _ in 0..ACTION_TICKS {
            runner.update();
        }
        let obs = result.snapshot.observation;
        let pose = chassis(&mut runner);
        let goal = Vec3::new(0., pose.translation.y, -58.) - pose.translation;
        assert!((obs.goal_right_forward_m[0] - goal.dot(*pose.right())).abs() < 0.005);
        assert!((obs.goal_right_forward_m[1] - goal.dot(*pose.forward())).abs() < 0.005);
        let world = runner.world();
        let tick = world.resource::<SimControl>().tick;
        assert_eq!(result.snapshot.tick, tick);
        let lidar = world.resource::<LidarScan>();
        assert_eq!(lidar.sample_tick, Some(tick - 11));
        for (i, sample) in lidar.distances.iter().enumerate() {
            assert_eq!(sample.is_some(), obs.lidar_valid[i]);
            assert!((sample.unwrap_or_default() - obs.lidar_m[i]).abs() < 0.005);
        }
        let imu = world.resource::<ImuReading>();
        assert_eq!(imu.sample_tick, Some(tick));
        assert!(imu.acceleration.distance(obs.imu_accel_mps2.into()) < 0.01);
        assert!(imu.angular_velocity.distance(obs.imu_gyro_rad_s.into()) < 0.005);
    }
}

#[test]
fn stop_at_the_first_goal_tick_and_pay_success_once() {
    let mut runner = headless_app_with(WorldConfig::forest(SEED));
    runner.insert_resource(DriveInput {
        throttle: 1.,
        turn: 0.,
    });
    let mut episode = Episode::new(SEED).unwrap();
    let mut total = 0.;
    let mut distance = 64.;
    for _ in 0..TIME_LIMIT / ACTION_TICKS {
        let before = distance;
        let tick = episode.tick();
        let step = episode.step(FORWARD).unwrap();
        for _ in 0..ACTION_TICKS {
            runner.update();
            distance = chassis(&mut runner)
                .translation
                .xz()
                .distance(Vec2::new(0., -58.));
            if distance <= 2. {
                break;
            }
        }
        assert_eq!(step.from_tick, tick);
        assert_eq!(
            step.snapshot.tick,
            runner.world().resource::<SimControl>().tick
        );
        assert_eq!(step.ticks_advanced, step.snapshot.tick - tick);
        total += step.reward;
        let expected = f64::from(before - distance) / 64. + f64::from(distance <= 2.);
        assert!((step.reward - expected).abs() < 0.0001);
        if distance <= 2. {
            println!(
                "Goal at tick {} after {} final ticks, total reward {total:.6}",
                episode.tick(),
                step.ticks_advanced
            );
            assert!(step.snapshot.terminated && !step.snapshot.truncated);
            assert_eq!(step.snapshot.reason, Some(EndReason::Goal));
            assert!((total - (2. - f64::from(distance) / 64.)).abs() < 0.0001);
            assert_eq!(episode.step(FORWARD), Err(EpisodeError::Finished));
            assert_eq!(episode.observe().unwrap(), step.snapshot);
            return;
        }
        assert_eq!(step.snapshot.reason, None);
    }
    panic!("straight drive failed to reach the waypoint");
}

#[test]
fn idle_times_out_and_can_reset() {
    let mut episode = Episode::new(SEED).unwrap();
    let initial = episode.observe().unwrap();
    for decision in 1..=300 {
        let step = episode.step(Action::default()).unwrap();
        assert_eq!(step.snapshot.tick, decision * 12);
        assert!(!step.snapshot.terminated);
        assert_eq!(step.snapshot.truncated, decision == 300);
    }
    let last = episode.observe().unwrap();
    assert_eq!(last.tick, 3600);
    assert_eq!(last.reason, Some(EndReason::TimeLimit));
    assert_eq!(episode.step(FORWARD), Err(EpisodeError::Finished));
    assert_eq!(episode.observe().unwrap(), last);
    assert_eq!(episode.reset(SEED).unwrap(), initial);
}
