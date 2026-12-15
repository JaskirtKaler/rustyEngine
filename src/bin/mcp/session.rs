//! One local stdio connection owns one session. The simulation thread handles
//! commands serially, including the retry check and the corresponding commit.
use rusty_engine::{
    agent::{ACTION_TICKS, Action, Episode, EpisodeError, Snapshot, TASK, TIME_LIMIT, Transition},
    sim_state::{HZ, SimConfig},
    world::VERSION,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const API_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
#[schemars(inline)]
struct Id(#[schemars(length(equal = 32), regex(pattern = "^[0-9a-f]{32}$"))] String);

impl Id {
    fn fresh() -> Self {
        Self(format!("{:032x}", rand::random::<u128>()))
    }
}

// Keep the key required on the wire even when the value must be null.
#[derive(Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
#[schemars(inline)]
struct NullableId(Option<Id>);

#[derive(Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Reset {
    instance_id: Id,
    #[schemars(range(min = 1))]
    op: u64,
    #[schemars(extend("enum" = [TASK]))]
    task: String,
    /// Canonical unsigned 64-bit decimal, as a string to avoid precision loss.
    #[schemars(length(min = 1, max = 20), regex(pattern = "^(0|[1-9][0-9]{0,19})$"))]
    seed: String,
    /// Copy the current episode ID from status. Use null only when idle.
    expected_episode_id: NullableId,
    #[schemars(range(max = TIME_LIMIT))]
    expected_tick: u64,
}

#[derive(Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Observe {
    episode_id: Id,
}

#[derive(Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Step {
    instance_id: Id,
    #[schemars(range(min = 1))]
    op: u64,
    episode_id: Id,
    #[schemars(range(max = TIME_LIMIT))]
    expected_tick: u64,
    /// Positive for forward, negative for reverse. Zero both controls to brake.
    #[schemars(range(min = -1, max = 1))]
    throttle: f64,
    /// Positive for a right turn, including in reverse.
    #[schemars(range(min = -1, max = 1))]
    turn: f64,
}

#[derive(Debug, PartialEq)]
pub enum Command {
    Status,
    Reset(Reset),
    Observe(Observe),
    Step(Step),
}

#[derive(Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
enum State {
    Idle,
    Active,
    Terminated,
    Truncated,
    Faulted,
}

#[derive(Serialize, JsonSchema)]
struct Cursor {
    api_version: u32,
    instance_id: Id,
    #[schemars(range(min = 1))]
    next_op: u64,
}

#[derive(Serialize, JsonSchema)]
struct TaskInfo {
    task: &'static str,
    task_version: u32,
    tick_hz: u32,
    action_ticks: u64,
    time_limit_ticks: u64,
}

const TASK_INFO: TaskInfo = TaskInfo {
    task: TASK,
    task_version: 1,
    tick_hz: HZ,
    action_ticks: ACTION_TICKS,
    time_limit_ticks: TIME_LIMIT,
};

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StatusResult {
    #[serde(flatten)]
    cursor: Cursor,
    #[serde(flatten)]
    task: TaskInfo,
    mode: &'static str,
    capture_supported: bool,
    episode_id: NullableId,
    #[schemars(range(max = TIME_LIMIT))]
    tick: u64,
    state: State,
}

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Settings {
    #[serde(flatten)]
    task: TaskInfo,
    world: &'static str,
    seed: String,
    generator_version: u32,
    engine_version: &'static str,
    lidar_period_ticks: u32,
    imu_period_ticks: u32,
}

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ObserveResult {
    #[serde(flatten)]
    cursor: Cursor,
    episode_id: Id,
    #[serde(flatten)]
    snapshot: Snapshot,
}

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ResetResult {
    #[serde(flatten)]
    initial: ObserveResult,
    settings: Settings,
}

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StepResult {
    #[serde(flatten)]
    cursor: Cursor,
    episode_id: Id,
    #[serde(flatten)]
    transition: Transition,
}

struct Run {
    id: Id,
    episode: Episode,
}

pub struct Session {
    instance_id: Id,
    next_op: u64,
    run: Option<Run>,
    last: Option<(Command, Value)>,
}

impl Session {
    pub fn new() -> Self {
        Self {
            instance_id: Id::fresh(),
            next_op: 1,
            run: None,
            last: None,
        }
    }

    fn cursor(&self, next_op: u64) -> Cursor {
        Cursor {
            api_version: API_VERSION,
            instance_id: self.instance_id.clone(),
            next_op,
        }
    }

    fn tick(&self) -> u64 {
        self.run.as_ref().map_or(0, |run| run.episode.tick())
    }

    fn status(&self) -> StatusResult {
        let state = match &self.run {
            None => State::Idle,
            Some(run) => match run.episode.observe() {
                Err(_) => State::Faulted,
                Ok(s) if s.terminated => State::Terminated,
                Ok(s) if s.truncated => State::Truncated,
                Ok(_) => State::Active,
            },
        };
        StatusResult {
            cursor: self.cursor(self.next_op),
            task: TASK_INFO,
            mode: "local",
            capture_supported: false,
            episode_id: NullableId(self.run.as_ref().map(|run| run.id.clone())),
            tick: self.tick(),
            state,
        }
    }

    fn error(&self, code: &str, message: &str) -> Value {
        json!({"code": code, "message": message, "status": self.status()})
    }

    fn stale_episode(&self) -> Value {
        self.error(
            "stale_episode",
            "Check rover_status and use the current episode ID.",
        )
    }

    fn episode_error(&self, error: EpisodeError) -> Value {
        match error {
            EpisodeError::InvalidAction => self.error(
                "invalid_action",
                "Supply finite throttle and turn in [-1, 1].",
            ),
            EpisodeError::Finished => self.error(
                "episode_finished",
                "Observe the final state or reset before driving.",
            ),
            EpisodeError::Faulted { .. } => self.error(
                "simulation_fault",
                "The tick in status is the last confirmed tick. Reset before driving.",
            ),
        }
    }

    pub fn handle(&mut self, command: Command) -> Result<Value, Value> {
        let (instance, op, expected_id, expected_tick) = match &command {
            Command::Status => return Ok(json!(self.status())),
            Command::Observe(request) => {
                let run = self
                    .run
                    .as_ref()
                    .filter(|r| r.id == request.episode_id)
                    .ok_or_else(|| self.stale_episode())?;
                let snapshot = run.episode.observe().map_err(|e| self.episode_error(e))?;
                return Ok(json!(ObserveResult {
                    cursor: self.cursor(self.next_op),
                    episode_id: run.id.clone(),
                    snapshot,
                }));
            }
            Command::Reset(r) => (
                &r.instance_id,
                r.op,
                r.expected_episode_id.0.as_ref(),
                r.expected_tick,
            ),
            Command::Step(r) => (&r.instance_id, r.op, Some(&r.episode_id), r.expected_tick),
        };
        // Exact equality with generated IDs also enforces the ID format and length.
        if instance != &self.instance_id {
            return Err(self.error(
                "stale_instance",
                "The server instance changed. Read rover_status before continuing.",
            ));
        }
        // A committed mutation has already changed the tick or episode.
        // Compare normalized, typed arguments before checking live state.
        if op != self.next_op {
            if let Some((previous, reply)) = &self.last
                && previous == &command
            {
                return Ok(reply.clone());
            }
            return Err(self.error(
                "operation_conflict",
                "Retry only the exact last mutation or use next_op from status.",
            ));
        }
        if expected_id != self.run.as_ref().map(|r| &r.id) {
            return Err(self.stale_episode());
        }
        if expected_tick != self.tick() {
            return Err(self.error(
                "tick_conflict",
                "Observe the current tick and choose an action for that state.",
            ));
        }
        let next = op
            .checked_add(1)
            .ok_or_else(|| self.error("operation_limit", "Restart the local server."))?;
        let cursor = self.cursor(next);
        let result = match &command {
            Command::Reset(r) => self.reset(r, cursor)?,
            Command::Step(r) => {
                let run = self.run.as_mut().expect("active episode ID checked above");
                let action = Action {
                    throttle: r.throttle,
                    turn: r.turn,
                };
                let transition = run
                    .episode
                    .step(action)
                    .map_err(|e| self.episode_error(e))?;
                json!(StepResult {
                    cursor,
                    episode_id: r.episode_id.clone(),
                    transition
                })
            }
            _ => unreachable!("reads return before mutation checks"),
        };
        self.next_op = next;
        self.last = Some((command, result.clone()));
        Ok(result)
    }

    fn reset(&mut self, request: &Reset, cursor: Cursor) -> Result<Value, Value> {
        if request.task != TASK {
            return Err(self.error("invalid_task", "Use the task from rover_status."));
        }
        let seed = request
            .seed
            .parse::<u64>()
            .ok()
            .filter(|seed| seed.to_string() == request.seed)
            .ok_or_else(|| {
                self.error(
                    "invalid_seed",
                    "Use a decimal u64 string with no sign or leading zeros.",
                )
            })?;
        let id = Id::fresh();
        let snapshot = if let Some(run) = &mut self.run {
            let result = run.episode.reset(seed);
            if result.is_ok() {
                run.id = id.clone();
            }
            result.map_err(|e| self.episode_error(e))?
        } else {
            let episode = Episode::new(seed).map_err(|e| self.episode_error(e))?;
            let snapshot = episode.observe().map_err(|e| self.episode_error(e))?;
            self.run = Some(Run {
                id: id.clone(),
                episode,
            });
            snapshot
        };
        let config = SimConfig::default();
        Ok(json!(ResetResult {
            initial: ObserveResult {
                cursor,
                episode_id: id,
                snapshot
            },
            settings: Settings {
                task: TASK_INFO,
                world: "forest",
                seed: request.seed.clone(),
                generator_version: VERSION,
                engine_version: env!("CARGO_PKG_VERSION"),
                lidar_period_ticks: config.lidar_period,
                imu_period_ticks: config.imu_period,
            },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_tool_fields_are_required_even_when_nullable() {
        for schema in [
            schemars::schema_for!(Reset),
            schemars::schema_for!(Observe),
            schemars::schema_for!(Step),
            schemars::schema_for!(StatusResult),
            schemars::schema_for!(ResetResult),
            schemars::schema_for!(ObserveResult),
            schemars::schema_for!(StepResult),
        ] {
            let schema = schema.to_value();
            assert_eq!(schema["additionalProperties"], false, "{schema:?}");
            let required = schema["required"].as_array().unwrap();
            for name in schema["properties"].as_object().unwrap().keys() {
                assert!(required.contains(&json!(name)), "{name} in {schema:?}");
            }
        }
        let mut request = json!({
            "instance_id": Id::fresh(), "op": 1, "expected_tick": 0,
            "expected_episode_id": null, "task": TASK, "seed": "0",
        });
        assert!(serde_json::from_value::<Reset>(request.clone()).is_ok());
        request
            .as_object_mut()
            .unwrap()
            .remove("expected_episode_id");
        assert!(serde_json::from_value::<Reset>(request).is_err());
    }

    #[test]
    fn maximum_seed_round_trips_and_invalid_replacement_preserves_the_run() {
        let mut session = Session::new();
        let idle = session.handle(Command::Status).unwrap();
        let reset = |state: &Value, task: &str, seed: &str| {
            Command::Reset(
                serde_json::from_value(json!({
                    "instance_id": state["instance_id"], "op": state["next_op"],
                    "expected_tick": state["tick"], "expected_episode_id": state["episode_id"],
                    "task": task, "seed": seed,
                }))
                .unwrap(),
            )
        };
        let seed = u64::MAX.to_string();
        let initial = session.handle(reset(&idle, TASK, &seed)).unwrap();
        assert_eq!(initial["settings"]["seed"], seed);
        let active = session.handle(Command::Status).unwrap();
        for (task, seed, code) in [
            ("unknown", "0", "invalid_task"),
            (TASK, "+42", "invalid_seed"),
            (TASK, " 42", "invalid_seed"),
        ] {
            let error = session.handle(reset(&active, task, seed)).unwrap_err();
            assert_eq!(error["code"], code);
            assert_eq!(error["status"], active);
        }
        // The failed requests must also leave the previous retry reply intact.
        assert_eq!(session.handle(reset(&idle, TASK, &seed)).unwrap(), initial);
        let updated = session.handle(reset(&active, TASK, "0")).unwrap();
        assert_eq!(updated["settings"]["seed"], "0");
        assert_ne!(updated["episode_id"], initial["episode_id"]);
    }
}
