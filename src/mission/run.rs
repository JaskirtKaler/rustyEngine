//! Deterministic policy harness. Only the v1 observation crosses the decision
//! boundary. Scores, material settings and events are returned after the run.
use super::DECISION_TICK;
use crate::{
    WorldConfig,
    agent::{Frame, Observation, TIME_LIMIT},
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    plugins::robot::DriveInput,
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use serde::Serialize;
use serde_json::{Value, json};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Choice {
    Continue,
    Reroute,
    Stop,
}
impl std::str::FromStr for Choice {
    type Err = &'static str;
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "continue" => Ok(Self::Continue),
            "reroute" => Ok(Self::Reroute),
            "stop" => Ok(Self::Stop),
            _ => Err("Expected continue, reroute or stop"),
        }
    }
}
impl Choice {
    /// One-based physics tick. The two driving policies pivot in place
    /// for eleven actions, lining up on different parts of the ford.
    pub fn input(self, tick: u64) -> DriveInput {
        if tick <= DECISION_TICK || self == Self::Stop {
            DriveInput::default()
        } else if tick <= DECISION_TICK + 11 * crate::agent::ACTION_TICKS {
            DriveInput {
                throttle: 0.,
                turn: if self == Self::Continue { 0.94 } else { 0.87 },
            }
        } else {
            DriveInput {
                throttle: 1.,
                turn: 0.,
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Trial {
    Clean,
    Undamaged,
    RigidLeaking,
    Fresh,
    Sea,
    AgedFresh,
    AgedSea,
}
impl Trial {
    /// Change only the designated parameters of the two shipped fixtures.
    pub fn config(self) -> Result<DamageConfig, String> {
        if self == Self::Clean {
            return DamageConfig::from_json(include_str!(
                "../../assets/damage/recovery-clean.json"
            ));
        }
        let mut preset: Value =
            serde_json::from_str(include_str!("../../assets/damage/recovery-roll.json"))
                .map_err(|e| e.to_string())?;
        if matches!(self, Self::Undamaged | Self::RigidLeaking) {
            preset["frame"]["rigid_control"] = true.into();
        }
        if self == Self::Undamaged {
            preset["water"]["breach_limit_ns"] = Value::Null;
        }
        if matches!(self, Self::Sea | Self::AgedSea) {
            preset["water"]["fluid"] = "seawater".into();
        }
        if matches!(self, Self::AgedFresh | Self::AgedSea) {
            preset["mission"]["age_s"] = 3600.into();
        }
        DamageConfig::from_json(&preset.to_string())
    }

    /// Once the landing settles, ask the policy for one route choice. Clean
    /// is an uninterrupted straight drive and never invokes the callback.
    pub fn run(self, policy: impl FnOnce(Observation) -> Choice) -> Result<Value, String> {
        let registry = MaterialRegistry::default();
        let robot = Robot::load(MK1, &registry)?;
        let mut app =
            headless_app_with_damage(WorldConfig::forest(12345), registry, robot, self.config()?);
        app.world_mut().resource_mut::<SimControl>().paused = true;
        let mut policy = Some(policy);
        let mut choice = None;
        for tick in 1..=TIME_LIMIT {
            let control = if self == Self::Clean {
                DriveInput {
                    throttle: 1.,
                    turn: 0.,
                }
            } else {
                choice.unwrap_or(Choice::Continue).input(tick)
            };
            app.insert_resource(control);
            app.world_mut().resource_mut::<SimControl>().step_requested = true;
            app.update();
            let frame = Frame::read(app.world_mut(), tick)
                .ok_or_else(|| format!("Invalid sensor or clock at tick {tick}"))?;
            if frame.snapshot.reason.is_some() {
                break;
            }
            if tick == DECISION_TICK && self != Self::Clean {
                choice = Some(policy.take().unwrap()(frame.snapshot.observation));
                if choice == Some(Choice::Stop) {
                    break;
                }
            }
        }
        app.insert_resource(DriveInput::default());
        let w = app.world();
        let damage = w.resource::<DamageState>();
        let m = damage
            .mission
            .as_deref()
            .ok_or("Missing recovery evaluator")?;
        let tick = w.resource::<SimControl>().tick;
        if m.tick != tick
            || !m.timeline.complete()
            || !damage.frame.as_ref().unwrap().valid()
            || !damage.endurance.as_ref().unwrap().valid()
            || !damage.water.as_ref().unwrap().valid
        {
            return Err(format!(
                "Incomplete or invalid recovery trial {self:?} at tick {tick}"
            ));
        }
        let mut report =
            damage.report(w.resource(), w.resource(), w.resource(), w.resource(), tick);
        let mission = &mut report["mission"];
        mission["trial"] = json!(self);
        mission["choice"] = json!(choice);
        mission["outcome"] = if m.reached {
            "goal"
        } else if choice == Some(Choice::Stop) {
            "stopped"
        } else {
            "time_limit"
        }
        .into();
        Ok(report)
    }
}
