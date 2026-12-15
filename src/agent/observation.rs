use super::{EndReason, Observation, Snapshot, reach_north};
use crate::{
    plugins::{
        robot::Rover,
        sensors::{ImuReading, LidarScan},
    },
    sim_state::SimControl,
};
use bevy::prelude::*;

/// Keep privileged task state private. Only Snapshot leaves the owner.
#[derive(Clone, Copy)]
pub struct Frame {
    pub snapshot: Snapshot,
    distance: f32,
}

fn age(tick: u64, stamp: Option<u64>) -> Option<i64> {
    match stamp {
        None if tick == 0 => Some(-1),
        Some(t) if (1..=tick).contains(&t) => Some((tick - t) as i64),
        _ => None,
    }
}

impl Frame {
    pub fn transition_from(&self, before: Self) -> super::Transition {
        let snapshot = self.snapshot;
        super::Transition {
            from_tick: before.snapshot.tick,
            ticks_advanced: snapshot.tick - before.snapshot.tick,
            reward: reach_north::reward(before.distance, self.distance, snapshot.terminated),
            snapshot,
        }
    }

    /// Read after the entire update, including sensor sampling and tick increment.
    /// A broken clock or an invalid reading cannot become a scored observation.
    pub fn read(world: &mut World, tick: u64) -> Option<Self> {
        let control = world.resource::<SimControl>();
        if control.tick != tick
            || !control.paused
            || control.step_requested
            || control.reset_requested
        {
            return None;
        }
        let pose = world
            .query_filtered::<&Transform, With<Rover>>()
            .single(world)
            .ok()?;
        if !pose.translation.is_finite() || !pose.rotation.is_normalized() {
            return None;
        }
        let (distance, goal_right_forward_m) = reach_north::target(pose);
        let scan = world.resource::<LidarScan>();
        let imu = world.resource::<ImuReading>();
        if !distance.is_finite()
            || !imu.acceleration.is_finite()
            || !imu.angular_velocity.is_finite()
            || scan.distances.iter().flatten().any(|d| !d.is_finite())
        {
            return None;
        }
        let observation = Observation {
            lidar_m: scan.distances.map(Option::unwrap_or_default),
            lidar_valid: scan.distances.map(|d| d.is_some()),
            lidar_age_ticks: age(tick, scan.sample_tick)?,
            imu_accel_mps2: imu.acceleration.to_array(),
            imu_gyro_rad_s: imu.angular_velocity.to_array(),
            imu_age_ticks: age(tick, imu.sample_tick)?,
            goal_right_forward_m,
        };
        let reason = reach_north::ending(distance, tick);
        Some(Self {
            distance,
            snapshot: Snapshot {
                tick,
                observation,
                reason,
                terminated: reason == Some(EndReason::Goal),
                truncated: reason == Some(EndReason::TimeLimit),
            },
        })
    }
}
