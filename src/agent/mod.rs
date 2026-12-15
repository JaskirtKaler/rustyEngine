//! Local, decision-driven forest simulation. Keep the episode on one thread.
//! Reading a snapshot or waiting between calls consumes no physics ticks.
mod observation;
mod reach_north;
mod types;

pub use reach_north::{ACTION_TICKS, TASK, TIME_LIMIT};
pub use types::{Action, EndReason, EpisodeError, Observation, Snapshot, Transition};

use crate::{WorldConfig, headless_app_with, plugins::robot::DriveInput, sim_state::SimControl};
use bevy::prelude::App;
use observation::Frame;

/// Single owner of the paused Bevy app and its last confirmed physics state.
pub struct Episode {
    app: App,
    frame: Frame,
    faulted: bool,
}

impl Episode {
    /// Create a forest with fixed v1 settings and no initial sensor samples.
    pub fn new(seed: u64) -> Result<Self, EpisodeError> {
        let mut app = headless_app_with(WorldConfig::forest(seed));
        let mut control = app.world_mut().resource_mut::<SimControl>();
        control.paused = true;
        control.time_scale = 1.;
        let frame = initial_frame(&mut app).ok_or(EpisodeError::Faulted {
            last_confirmed_tick: 0,
        })?;
        Ok(Self {
            app,
            frame,
            faulted: false,
        })
    }

    pub fn tick(&self) -> u64 {
        self.frame.snapshot.tick
    }

    pub fn is_faulted(&self) -> bool {
        self.faulted
    }

    pub fn observe(&self) -> Result<Snapshot, EpisodeError> {
        if self.faulted {
            Err(EpisodeError::Faulted {
                last_confirmed_tick: self.tick(),
            })
        } else {
            Ok(self.frame.snapshot)
        }
    }

    /// Reuse the in-place reset only for the same world and healthy clock.
    /// That reset respawns the chassis, including its steering controller.
    pub fn reset(&mut self, seed: u64) -> Result<Snapshot, EpisodeError> {
        if self.faulted || *self.app.world().resource::<WorldConfig>() != WorldConfig::forest(seed)
        {
            *self = Self::new(seed)?;
        } else {
            let mut control = self.app.world_mut().resource_mut::<SimControl>();
            control.paused = true;
            control.time_scale = 1.;
            control.step_requested = false;
            control.reset_requested = true;
            self.app.update();
            self.frame = initial_frame(&mut self.app).ok_or_else(|| self.fault())?;
        }
        self.observe()
    }

    /// Hold one validated command until its budget or the first ending tick.
    pub fn step(&mut self, action: Action) -> Result<Transition, EpisodeError> {
        if self.observe()?.reason.is_some() {
            return Err(EpisodeError::Finished);
        }
        action.validate()?;
        let before = self.frame;
        self.app.insert_resource(DriveInput {
            throttle: action.throttle as f32,
            turn: action.turn as f32,
        });
        for _ in 0..ACTION_TICKS {
            let next = self.tick() + 1;
            let mut control = self.app.world_mut().resource_mut::<SimControl>();
            control.paused = true;
            control.step_requested = true;
            self.app.update();
            self.frame = Frame::read(self.app.world_mut(), next).ok_or_else(|| self.fault())?;
            if self.frame.snapshot.reason.is_some() {
                break;
            }
        }
        self.app.insert_resource(DriveInput::default());
        let snapshot = self.frame.snapshot;
        Ok(Transition {
            from_tick: before.snapshot.tick,
            ticks_advanced: snapshot.tick - before.snapshot.tick,
            reward: reach_north::reward(before.distance, self.frame.distance, snapshot.terminated),
            snapshot,
        })
    }

    fn fault(&mut self) -> EpisodeError {
        self.faulted = true;
        self.app.insert_resource(DriveInput::default());
        let mut control = self.app.world_mut().resource_mut::<SimControl>();
        control.paused = true;
        control.step_requested = false;
        EpisodeError::Faulted {
            last_confirmed_tick: self.tick(),
        }
    }
}

fn initial_frame(app: &mut App) -> Option<Frame> {
    let drive = app.world().resource::<DriveInput>();
    if drive.throttle != 0. || drive.turn != 0. {
        return None;
    }
    Frame::read(app.world_mut(), 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim_state::SimConfig;
    use bevy::prelude::*;

    #[test]
    fn dropped_scans_still_have_a_timestamp() {
        let mut episode = Episode::new(12345).unwrap();
        episode.app.world_mut().resource_mut::<SimConfig>().dropout = 1.;
        let obs = episode
            .step(Action::default())
            .unwrap()
            .snapshot
            .observation;
        assert_eq!(obs.lidar_age_ticks, 11);
        assert_eq!(obs.lidar_valid, [false; 16]);
        assert_eq!(obs.lidar_m, [0.; 16]);
    }

    #[test]
    fn clock_failure_neutralizes_input_and_requires_reset() {
        let mut episode = Episode::new(12345).unwrap();
        episode
            .app
            .add_systems(Last, |mut clock: ResMut<SimControl>| {
                if clock.tick == 5 {
                    clock.tick += 1;
                }
            });
        let drive = Action {
            throttle: 1.,
            turn: 0.5,
        };
        let fault = EpisodeError::Faulted {
            last_confirmed_tick: 4,
        };
        assert_eq!(episode.step(drive), Err(fault));
        assert_eq!(episode.tick(), 4);
        assert!(episode.is_faulted());
        assert!(episode.app.world().resource::<SimControl>().paused);
        let input = episode.app.world().resource::<DriveInput>();
        assert_eq!((input.throttle, input.turn), (0., 0.));
        assert_eq!(episode.observe(), Err(fault));
        assert_eq!(episode.step(drive), Err(fault));
        assert_eq!(episode.reset(12345).unwrap().tick, 0);
        assert_eq!(episode.step(drive).unwrap().ticks_advanced, ACTION_TICKS);
    }
}
