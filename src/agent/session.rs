//! Shared MCP contract. Validate once, then commit only after physics finishes.
//! The on-screen driver can span several display frames between the two.
use crate::{
    agent::{ACTION_TICKS, Action, Episode, EpisodeError, Snapshot, TASK, TIME_LIMIT, Transition},
    sim_state::{HZ, SimConfig},
    world::VERSION,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const API_VERSION: u32 = 1;

/// In the sensors-only profile reset always reuses the viewer's private seed.
pub const SENSOR_RESET_SEED: &str = "0";

#[derive(Copy, Clone, Debug, Eq, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
#[schemars(inline)]
pub enum Profile {
    Developer,
    SensorsOnly,
}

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

#[derive(Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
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
    #[serde(deserialize_with = "NullableId::deserialize")]
    expected_episode_id: NullableId,
    #[schemars(range(max = TIME_LIMIT))]
    expected_tick: u64,
}

#[derive(Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Observe {
    episode_id: Id,
}

#[derive(Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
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

#[derive(Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
#[schemars(inline)]
pub enum View {
    Follow,
    FordSide,
    Overview,
    FirstPerson,
}

impl View {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Follow => "follow",
            Self::FordSide => "ford_side",
            Self::Overview => "overview",
            Self::FirstPerson => "first_person",
        }
    }
}

#[derive(Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Capture {
    /// Null for a paused manual run. Copy viewer_tick as expected_tick.
    #[serde(deserialize_with = "NullableId::deserialize")]
    episode_id: NullableId,
    pub expected_tick: u64,
    pub view: View,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub enum Command {
    Status,
    Reset(Reset),
    Observe(Observe),
    Step(Step),
    Capture(Capture),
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

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ViewerStatus {
    #[serde(flatten)]
    pub session: StatusResult,
    pub controller: &'static str,
    pub profile: Profile,
    pub viewer_seed: String,
    pub viewer_tick: u64,
}

// Pose keys remain required for strict clients, including the first-person
// view where neither absolute position nor orientation is disclosed.
#[derive(Serialize, JsonSchema)]
#[schemars(inline)]
struct NullablePose<const N: usize>(Option<[f32; N]>)
where
    [f32; N]: Serialize + JsonSchema;

#[derive(Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CaptureResult {
    episode_id: NullableId,
    tick: u64,
    view: View,
    width: u32,
    height: u32,
    camera_position_m: NullablePose<3>,
    camera_xyzw: NullablePose<4>,
    inspector_visible: bool,
    capture_status: String,
}

pub enum Work {
    Reply(Value),
    Reset(u64),
    Step(Action),
    Capture,
}

struct Run {
    id: Id,
    snapshot: Snapshot,
}

pub struct Session {
    instance_id: Id,
    next_op: u64,
    run: Option<Run>,
    fault: Option<u64>,
    attached: bool,
    profile: Profile,
    last: Option<(Command, Value)>,
}

impl Session {
    pub fn new(attached: bool) -> Self {
        Self {
            instance_id: Id::fresh(),
            next_op: 1,
            run: None,
            fault: None,
            attached,
            profile: Profile::Developer,
            last: None,
        }
    }

    pub fn for_viewer(profile: Profile) -> Self {
        Self {
            profile,
            ..Self::new(true)
        }
    }

    pub fn profile(&self) -> Profile {
        self.profile
    }

    pub fn viewer_status(&self, seed: u64, tick: u64) -> Value {
        if self.profile == Profile::SensorsOnly {
            let mut status = json!(self.status());
            status["profile"] = json!(self.profile);
            status["controller"] = json!("approved");
            return status;
        }
        json!(ViewerStatus {
            session: self.status(),
            controller: "approved",
            profile: self.profile,
            viewer_seed: seed.to_string(),
            viewer_tick: tick,
        })
    }

    // Build restricted responses directly. The retry cache and the local
    // transport only ever receive the materialized sensor projection.
    fn sensor_observation(&self, run: &Run) -> Value {
        let snapshot = run.snapshot;
        let scan = snapshot.observation;
        json!({
            "api_version": API_VERSION,
            "instance_id": self.instance_id,
            "next_op": self.next_op,
            "episode_id": run.id,
            "tick": snapshot.tick,
            "observation": {
                "lidar_m": scan.lidar_m,
                "lidar_valid": scan.lidar_valid,
                "lidar_age_ticks": scan.lidar_age_ticks,
            },
            "terminated": snapshot.terminated,
            "truncated": snapshot.truncated,
            "reason": snapshot.reason,
        })
    }

    fn cursor(&self, next_op: u64) -> Cursor {
        Cursor {
            api_version: API_VERSION,
            instance_id: self.instance_id.clone(),
            next_op,
        }
    }

    pub fn tick(&self) -> u64 {
        self.fault
            .unwrap_or_else(|| self.run.as_ref().map_or(0, |run| run.snapshot.tick))
    }

    pub fn status(&self) -> StatusResult {
        let state = match &self.run {
            _ if self.fault.is_some() => State::Faulted,
            None => State::Idle,
            Some(run) if run.snapshot.terminated => State::Terminated,
            Some(run) if run.snapshot.truncated => State::Truncated,
            Some(_) => State::Active,
        };
        StatusResult {
            cursor: self.cursor(self.next_op),
            task: TASK_INFO,
            mode: if self.attached { "attach" } else { "local" },
            capture_supported: self.attached,
            episode_id: NullableId(self.run.as_ref().map(|run| run.id.clone())),
            tick: self.tick(),
            state,
        }
    }

    pub fn error(&self, code: &str, message: &str) -> Value {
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

    pub fn fault(&mut self, last_confirmed_tick: u64) -> Value {
        self.fault = Some(last_confirmed_tick);
        self.last = None;
        self.episode_error(EpisodeError::Faulted {
            last_confirmed_tick,
        })
    }

    pub fn episode_id(&self) -> Value {
        json!(self.run.as_ref().map(|r| &r.id))
    }

    pub fn snapshot(&self) -> Option<&Snapshot> {
        self.run.as_ref().map(|run| &run.snapshot)
    }

    pub fn prepare(&self, command: &Command) -> Result<Work, Value> {
        let (instance, op, expected_id, expected_tick) = match command {
            Command::Status => return Ok(Work::Reply(json!(self.status()))),
            Command::Capture(request) => {
                if !self.attached {
                    return Err(self.error(
                        "capture_unavailable",
                        "Attach to a viewer to capture a frame.",
                    ));
                }
                if self.profile == Profile::SensorsOnly {
                    if request.view != View::FirstPerson {
                        return Err(self.error("view_forbidden", "Only first_person is available."));
                    }
                    if self.run.is_none() {
                        return Err(self.error("reset_required", "Reset before capturing a frame."));
                    }
                }
                if request.episode_id.0.as_ref() != self.run.as_ref().map(|r| &r.id) {
                    return Err(self.stale_episode());
                }
                return Ok(Work::Capture);
            }
            Command::Observe(request) => {
                let run = self
                    .run
                    .as_ref()
                    .filter(|r| r.id == request.episode_id)
                    .ok_or_else(|| self.stale_episode())?;
                if let Some(last_confirmed_tick) = self.fault {
                    return Err(self.episode_error(EpisodeError::Faulted {
                        last_confirmed_tick,
                    }));
                }
                if self.profile == Profile::SensorsOnly {
                    return Ok(Work::Reply(self.sensor_observation(run)));
                }
                return Ok(Work::Reply(json!(ObserveResult {
                    cursor: self.cursor(self.next_op),
                    episode_id: run.id.clone(),
                    snapshot: run.snapshot,
                })));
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
                && previous == command
            {
                return Ok(Work::Reply(reply.clone()));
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
        op.checked_add(1)
            .ok_or_else(|| self.error("operation_limit", "Restart the session."))?;
        match command {
            Command::Reset(request) => {
                if request.task != TASK {
                    return Err(self.error("invalid_task", "Use the task from rover_status."));
                }
                if self.profile == Profile::SensorsOnly && request.seed != SENSOR_RESET_SEED {
                    return Err(
                        self.error("invalid_seed", "Use the fixed reset placeholder \"0\".")
                    );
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
                Ok(Work::Reset(seed))
            }
            Command::Step(request) => {
                if let Some(last_confirmed_tick) = self.fault {
                    return Err(self.episode_error(EpisodeError::Faulted {
                        last_confirmed_tick,
                    }));
                }
                if self.run.as_ref().unwrap().snapshot.reason.is_some() {
                    return Err(self.episode_error(EpisodeError::Finished));
                }
                let action = Action {
                    throttle: request.throttle,
                    turn: request.turn,
                };
                action.validate().map_err(|e| self.episode_error(e))?;
                Ok(Work::Step(action))
            }
            _ => unreachable!("read-only commands return before mutation checks"),
        }
    }

    pub fn commit_reset(&mut self, command: Command, snapshot: Snapshot) -> Value {
        let Command::Reset(request) = &command else {
            unreachable!()
        };
        let config = SimConfig::default();
        let id = Id::fresh();
        self.fault = None;
        self.run = Some(Run {
            id: id.clone(),
            snapshot,
        });
        self.next_op += 1;
        let value = if self.profile == Profile::SensorsOnly {
            self.sensor_observation(self.run.as_ref().unwrap())
        } else {
            json!(ResetResult {
                initial: ObserveResult {
                    cursor: self.cursor(self.next_op),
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
            })
        };
        self.last = Some((command, value.clone()));
        value
    }

    pub fn commit_step(&mut self, command: Command, transition: Transition) -> Value {
        let run = self
            .run
            .as_mut()
            .expect("step was validated against a live episode");
        run.snapshot = transition.snapshot;
        let episode_id = run.id.clone();
        self.next_op += 1;
        let value = if self.profile == Profile::SensorsOnly {
            let mut value = self.sensor_observation(self.run.as_ref().unwrap());
            value["from_tick"] = json!(transition.from_tick);
            value["ticks_advanced"] = json!(transition.ticks_advanced);
            value
        } else {
            json!(StepResult {
                cursor: self.cursor(self.next_op),
                episode_id,
                transition
            })
        };
        self.last = Some((command, value.clone()));
        value
    }
}

pub struct Local {
    session: Session,
    episode: Option<Episode>,
}

impl Default for Local {
    fn default() -> Self {
        Self {
            session: Session::new(false),
            episode: None,
        }
    }
}

impl Local {
    pub fn handle(&mut self, command: Command) -> Result<Value, Value> {
        let s = &mut self.session;
        let result = match s.prepare(&command)? {
            Work::Reply(reply) => return Ok(reply),
            Work::Reset(seed) => {
                let snapshot = if let Some(ep) = &mut self.episode {
                    ep.reset(seed)
                } else {
                    Episode::new(seed).and_then(|ep| self.episode.insert(ep).observe())
                };
                snapshot.map(|snapshot| s.commit_reset(command, snapshot))
            }
            Work::Step(action) => self
                .episode
                .as_mut()
                .unwrap()
                .step(action)
                .map(|transition| s.commit_step(command, transition)),
            Work::Capture => unreachable!("capture is exclusive to attached viewers"),
        };
        result.map_err(|e| match e {
            EpisodeError::Faulted {
                last_confirmed_tick,
            } => s.fault(last_confirmed_tick),
            _ => s.episode_error(e),
        })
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
            schemars::schema_for!(Capture),
            schemars::schema_for!(StatusResult),
            schemars::schema_for!(ViewerStatus),
            schemars::schema_for!(CaptureResult),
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
        let mut session = Local::default();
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
