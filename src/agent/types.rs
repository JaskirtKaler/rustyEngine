#[cfg(feature = "mcp")]
use super::{ACTION_TICKS, TIME_LIMIT};
#[cfg(feature = "mcp")]
use crate::plugins::sensors::MAX_RANGE;
use crate::plugins::sensors::RAY_COUNT;
use std::fmt;

/// Normalized wheel commands. Right steering rotates the nose right in either gear.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "mcp", derive(serde::Serialize, schemars::JsonSchema))]
#[cfg_attr(feature = "mcp", serde(deny_unknown_fields))]
pub struct Action {
    #[cfg_attr(feature = "mcp", schemars(range(min = -1, max = 1)))]
    pub throttle: f64,
    #[cfg_attr(feature = "mcp", schemars(range(min = -1, max = 1)))]
    pub turn: f64,
}

impl Action {
    /// Validate before converting client values to the simulator's f32 controls.
    pub fn validate(self) -> Result<(), EpisodeError> {
        if (-1.0..=1.0).contains(&self.throttle) && (-1.0..=1.0).contains(&self.turn) {
            Ok(())
        } else {
            Err(EpisodeError::InvalidAction)
        }
    }
}

/// The policy sees these readings and the task's navigation cue only.
/// An age of −1 marks unavailable data at startup or after a power gap.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "mcp", derive(serde::Serialize, schemars::JsonSchema))]
#[cfg_attr(feature = "mcp", serde(deny_unknown_fields))]
pub struct Observation {
    /// Left to right across 180 degrees. A miss is 30 m, an invalid beam is zero.
    #[cfg_attr(feature = "mcp", schemars(inner(range(min = 0, max = MAX_RANGE))))]
    pub lidar_m: [f32; RAY_COUNT],
    pub lidar_valid: [bool; RAY_COUNT],
    #[cfg_attr(feature = "mcp", schemars(range(min = -1, max = TIME_LIMIT)))]
    pub lidar_age_ticks: i64,
    /// Body axes are X right, Y up and Z backward.
    pub imu_accel_mps2: [f32; 3],
    pub imu_gyro_rad_s: [f32; 3],
    #[cfg_attr(feature = "mcp", schemars(range(min = -1, max = TIME_LIMIT)))]
    pub imu_age_ticks: i64,
    /// Horizontal world displacement expressed in the chassis frame.
    pub goal_right_forward_m: [f32; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "mcp", derive(serde::Serialize, schemars::JsonSchema))]
#[cfg_attr(feature = "mcp", serde(rename_all = "snake_case"))]
pub enum EndReason {
    Goal,
    TimeLimit,
}

/// A read-only result. Reward belongs to the transition that produced it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "mcp", derive(serde::Serialize, schemars::JsonSchema))]
#[cfg_attr(feature = "mcp", serde(deny_unknown_fields))]
pub struct Snapshot {
    #[cfg_attr(feature = "mcp", schemars(range(max = TIME_LIMIT)))]
    pub tick: u64,
    pub observation: Observation,
    pub terminated: bool,
    pub truncated: bool,
    #[cfg_attr(feature = "mcp", schemars(schema_with = "reason_schema"))]
    pub reason: Option<EndReason>,
}

// The key is always present, with JSON null while the episode is running.
#[cfg(feature = "mcp")]
fn reason_schema(generator: &mut schemars::SchemaGenerator) -> schemars::Schema {
    generator.subschema_for::<Option<EndReason>>()
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "mcp", derive(serde::Serialize, schemars::JsonSchema))]
pub struct Transition {
    #[cfg_attr(feature = "mcp", schemars(range(max = TIME_LIMIT - 1)))]
    pub from_tick: u64,
    #[cfg_attr(feature = "mcp", schemars(range(min = 1, max = ACTION_TICKS)))]
    pub ticks_advanced: u64,
    pub reward: f64,
    #[cfg_attr(feature = "mcp", serde(flatten))]
    pub snapshot: Snapshot,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EpisodeError {
    InvalidAction,
    Finished,
    Faulted { last_confirmed_tick: u64 },
}

impl fmt::Display for EpisodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidAction => f.write_str("throttle and turn must be finite and in [-1, 1]"),
            Self::Finished => f.write_str("episode finished, reset before stepping"),
            Self::Faulted {
                last_confirmed_tick,
            } => write!(
                f,
                "simulation fault, last confirmed tick {last_confirmed_tick}, reset required"
            ),
        }
    }
}

impl std::error::Error for EpisodeError {}

#[cfg(all(test, feature = "mcp"))]
#[test]
fn policy_schema_bounds_match_the_sensor_and_task() {
    let schema = schemars::schema_for!(Observation).to_value();
    let lidar = &schema["properties"]["lidar_m"];
    assert_eq!(lidar["minItems"], RAY_COUNT);
    assert_eq!(lidar["maxItems"], RAY_COUNT);
    assert_eq!(lidar["items"]["minimum"], 0);
    assert_eq!(
        lidar["items"]["maximum"].as_f64(),
        Some(f64::from(MAX_RANGE))
    );
    let transition = schemars::schema_for!(Transition).to_value();
    assert_eq!(
        transition["properties"]["ticks_advanced"]["maximum"],
        ACTION_TICKS
    );
    assert_eq!(transition["properties"]["tick"]["maximum"], TIME_LIMIT);
}
