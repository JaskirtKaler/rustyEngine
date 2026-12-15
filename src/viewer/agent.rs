//! The desktop app owns the active ECS world and the command cursor. The relay
//! has no physics world. Each approved step spans up to twelve display frames.
use super::capture;
use bevy::{prelude::*, render::renderer::RenderAdapterInfo};
use rusty_engine::{
    SimulationControl, WorldConfig,
    agent::{
        ACTION_TICKS, Action, Frame,
        link::{Event, Host},
        session::{Command, Session, ViewerStatus, Work},
    },
    plugins::{robot::DriveInput, ui::agent_panel::AgentPanel},
    sim_state::{SimConfig, SimControl},
};
use serde_json::{Value, json};

enum Pending {
    Reset(Command),
    Step {
        command: Command,
        action: Action,
        start: Frame,
        completed: u64,
    },
    Capture,
}

#[derive(Resource)]
struct Driver {
    host: Host,
    lease: Option<u64>,
    session: Session,
    pending: Option<Pending>,
    interrupted_ticks: u64,
    last_stop_tick: u64,
}

pub fn install(app: &mut App, endpoint: String) -> std::io::Result<()> {
    let seed = app.world().resource::<WorldConfig>().seed;
    let host = Host::bind_for_seed(&endpoint, seed)?;
    app.insert_resource(Driver {
        host,
        lease: None,
        session: Session::new(true),
        pending: None,
        interrupted_ticks: 0,
        last_stop_tick: 0,
    })
    .insert_resource(AgentPanel {
        endpoint,
        ..default()
    })
    .add_systems(First, receive.in_set(SimulationControl))
    .add_systems(Last, finish);
    capture::install(app);
    Ok(())
}

fn freeze(world: &mut World) {
    *world.resource_mut::<DriveInput>() = DriveInput::default();
    let mut clock = world.resource_mut::<SimControl>();
    clock.paused = true;
    clock.step_requested = false;
    clock.reset_requested = false;
}

fn receive(world: &mut World) {
    world.resource_scope(|world, mut driver: Mut<Driver>| {
        world.resource_scope(|world, mut panel: Mut<AgentPanel>| {
            panel.just_released = false;
            let escape = world
                .resource::<ButtonInput<KeyCode>>()
                .just_pressed(KeyCode::Escape);
            if let Some(id) = driver.lease {
                match (escape, panel.decision.take()) {
                    (true, _) | (_, Some(false)) => {
                        driver.host.disconnect(id);
                        driver.release(world, &mut panel);
                    }
                    (_, Some(true)) => {
                        freeze(world);
                        panel.approved = true;
                        panel.activity = "Ready · waiting for reset";
                    }
                    _ => {}
                }
            }
            // Drain disconnects before scheduling a tick. Never apply a command
            // from the previous controller to a newly approved connection.
            let mut incoming = None;
            while let Some(event) = driver.host.poll() {
                match event {
                    Event::Connected(id) => {
                        driver.lease = Some(id);
                        panel.connected = true;
                    }
                    Event::Disconnected(id) if driver.lease == Some(id) => {
                        driver.release(world, &mut panel);
                        incoming = None;
                    }
                    Event::Request(id, value) if driver.lease == Some(id) => {
                        incoming = Some((id, value));
                    }
                    _ => {}
                }
            }
            if let Some((id, value)) = incoming {
                match driver.start(world, &mut panel, value) {
                    Ok(None) => {}
                    Ok(Some(result)) => driver.host.reply(id, Ok(result)),
                    Err(error) => driver.host.reply(id, Err(error)),
                }
            }
            if let Some(Pending::Step { action, .. }) = driver.pending.as_ref() {
                *world.resource_mut::<DriveInput>() = DriveInput {
                    throttle: action.throttle as f32,
                    turn: action.turn as f32,
                };
                world.resource_mut::<SimControl>().step_requested = true;
            }
        });
    });
}

impl Driver {
    fn release(&mut self, world: &mut World, panel: &mut AgentPanel) {
        if panel.approved {
            self.last_stop_tick = world.resource::<SimControl>().tick;
            self.interrupted_ticks = match self.pending {
                Some(Pending::Step { completed, .. }) => completed,
                _ => 0,
            };
            freeze(world);
            capture::cancel(world);
            panel.just_released = true;
        }
        panel.approved = false;
        panel.connected = false;
        panel.decision = None;
        panel.goal_m = None;
        panel.last_action = None;
        self.lease = None;
        self.pending = None;
        self.session = Session::new(true);
    }

    fn start(
        &mut self,
        world: &mut World,
        panel: &mut AgentPanel,
        value: Value,
    ) -> Result<Option<Value>, Value> {
        let cmd: Command = serde_json::from_value(value).map_err(|_| {
            self.session
                .error("invalid_request", "Invalid viewer command.")
        })?;
        let config = *world.resource::<WorldConfig>();
        let tick = world.resource::<SimControl>().tick;
        if cmd == Command::Status {
            let adapter = world.get_resource::<RenderAdapterInfo>().map_or_else(
                || "unavailable".into(),
                |gpu| format!("{} ({:?})", gpu.name, gpu.backend),
            );
            return Ok(Some(json!(ViewerStatus {
                session: self.session.status(),
                controller: if panel.approved {
                    "approved"
                } else {
                    "pending"
                },
                viewer_seed: config.seed.to_string(),
                viewer_tick: tick,
                adapter,
                engine_version: env!("CARGO_PKG_VERSION"),
                interrupted_ticks: self.interrupted_ticks,
                last_stop_tick: self.last_stop_tick,
            })));
        }
        if !panel.approved {
            return Err(self
                .session
                .error("approval_required", "Allow control in the viewer first."));
        }
        if self.pending.is_some() {
            return Err(self
                .session
                .error("busy", "Wait for the current viewer operation."));
        }
        match self.session.prepare(&cmd)? {
            Work::Reply(value) => return Ok(Some(value)),
            Work::Reset(seed) => {
                if config != WorldConfig::forest(seed) {
                    return Err(self
                        .session
                        .error("world_mismatch", "Use the viewer's active forest seed."));
                }
                freeze(world);
                *world.resource_mut::<SimConfig>() = SimConfig::default();
                let mut clock = world.resource_mut::<SimControl>();
                clock.time_scale = 1.;
                clock.reset_requested = true;
                panel.activity = "Returning to the clearing";
                panel.goal_m = None;
                panel.last_action = None;
                self.pending = Some(Pending::Reset(cmd));
            }
            Work::Step(action) => {
                let start = Frame::read(world, self.session.tick())
                    .ok_or_else(|| self.session.fault(self.session.tick()))?;
                panel.activity = "Driving";
                panel.last_action = Some(action);
                self.pending = Some(Pending::Step {
                    command: cmd,
                    action,
                    start,
                    completed: 0,
                });
            }
            Work::Capture => {
                let Command::Capture(request) = cmd else {
                    unreachable!()
                };
                if request.expected_tick != tick {
                    return Err(self.session.error(
                        "tick_conflict",
                        "Read viewer_tick before requesting an image.",
                    ));
                }
                capture::begin(world, request.view.name())
                    .map_err(|message| self.session.error("capture_unavailable", &message))?;
                panel.activity = "Capturing a frame";
                self.pending = Some(Pending::Capture);
            }
        }
        Ok(None)
    }

    fn advance(&mut self, world: &mut World) -> Option<Result<Value, Value>> {
        let pending = self.pending.take()?;
        match pending {
            Pending::Reset(cmd) => {
                let frame = Frame::read(world, 0);
                Some(match frame {
                    Some(frame) => Ok(self.session.commit_reset(cmd, frame.snapshot)),
                    None => Err(self.session.fault(0)),
                })
            }
            Pending::Step {
                command,
                action,
                start,
                completed,
            } => {
                let prev = start.snapshot.tick + completed;
                let Some(now) = Frame::read(world, prev + 1) else {
                    return Some(Err(self.session.fault(prev)));
                };
                if completed + 1 < ACTION_TICKS && now.snapshot.reason.is_none() {
                    self.pending = Some(Pending::Step {
                        command,
                        action,
                        start,
                        completed: completed + 1,
                    });
                    return None;
                }
                Some(Ok(self
                    .session
                    .commit_step(command, now.transition_from(start))))
            }
            Pending::Capture => {
                let Some(result) = capture::poll(world) else {
                    self.pending = Some(Pending::Capture);
                    return None;
                };
                Some(
                    result
                        .map(|mut image| {
                            image["tick"] = json!(world.resource::<SimControl>().tick);
                            image["episode_id"] = self.session.episode_id();
                            image
                        })
                        .map_err(|message| self.session.error("capture_unavailable", &message)),
                )
            }
        }
    }
}

fn finish(world: &mut World) {
    world.resource_scope(|world, mut driver: Mut<Driver>| {
        if let Some(id) = driver.lease
            && let Some(reply) = driver.advance(world)
        {
            freeze(world);
            let snapshot = driver.session.snapshot();
            let mut panel = world.resource_mut::<AgentPanel>();
            panel.goal_m =
                snapshot.map(|s| Vec2::from(s.observation.goal_right_forward_m).length());
            panel.activity = match snapshot {
                _ if reply.is_err() => "Command failed · paused",
                Some(s) if s.terminated => "Goal reached",
                Some(s) if s.truncated => "Episode timed out",
                Some(_) => "Waiting for agent",
                None => "Ready · waiting for reset",
            };
            driver.host.reply(id, reply);
        }
    });
}

#[cfg(test)]
mod tests;
