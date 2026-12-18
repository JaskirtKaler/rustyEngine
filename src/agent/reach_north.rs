//! Versioned objective. Use the full horizontal distance for the reward,
//! even when the current pitch shortens the forward navigation cue.
use super::EndReason;
use bevy::prelude::*;

pub const TASK: &str = "reach_north_v1";
pub const ACTION_TICKS: u64 = 12;
pub const TIME_LIMIT: u64 = 3600;
pub(crate) const GOAL_XZ: Vec2 = Vec2::new(0., -58.);
pub(crate) const RADIUS_M: f32 = 2.;
const START_DISTANCE_M: f64 = 64.;

pub(super) fn target(pose: &Transform) -> (f32, [f32; 2]) {
    let delta = GOAL_XZ - pose.translation.xz();
    let local = pose.rotation.inverse() * Vec3::new(delta.x, 0., delta.y);
    (delta.length(), [local.x, -local.z])
}

pub(super) fn ending(distance: f32, tick: u64) -> Option<EndReason> {
    if distance <= RADIUS_M {
        Some(EndReason::Goal)
    } else if tick >= TIME_LIMIT {
        Some(EndReason::TimeLimit)
    } else {
        None
    }
}

pub(super) fn reward(before: f32, after: f32, success: bool) -> f64 {
    (f64::from(before) - f64::from(after)) / START_DISTANCE_M + f64::from(success)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reaching_the_boundary_wins_on_the_last_tick() {
        assert_eq!(ending(2., TIME_LIMIT), Some(EndReason::Goal));
        assert_eq!(ending(2.001, TIME_LIMIT), Some(EndReason::TimeLimit));
        assert_eq!(ending(2.001, TIME_LIMIT - 1), None);
    }

    #[test]
    fn pitching_up_changes_the_cue_but_not_the_objective() {
        let pose = Transform::from_xyz(0., 5., 6.)
            .with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_3));
        let (distance, [right, forward]) = target(&pose);
        assert_eq!(distance, START_DISTANCE_M as f32);
        assert_eq!(right, 0.);
        assert!((forward - 32.).abs() < 0.001);
    }
}
