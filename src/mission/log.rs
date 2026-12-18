//! Evaluator-only change log. Drain the current tick from each rolling
//! history before the next step. Pauses and retries cannot duplicate events.
use crate::{
    agent::TIME_LIMIT,
    damage::{DamageState, Impact},
    degradation::WaterState,
    electrical::{
        PowerState, SensorPower,
        protection::{Change, ProtectionEvent},
    },
    endurance::Failure,
    frame::beam::Response,
    plugins::sensors::{ImuReading, LidarScan},
};
use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
struct Availability {
    drive_online: [bool; 2],
    powered: SensorPower,
    available: SensorPower,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Event {
    Park {
        tick: u64,
        seconds: u32,
    },
    Impact(Box<Impact>),
    FrameYield {
        tick: u64,
        effective_tick: u64,
        event_id: u64,
        rails: Box<[Response; 2]>,
    },
    FrameRejected {
        tick: u64,
        event_id: u64,
        reason: String,
    },
    FrameApplied {
        tick: u64,
        residual_angle_rad: [f64; 2],
    },
    SealBreach {
        tick: u64,
        effective_tick: u64,
        event_id: u64,
        impulse_ns: f32,
    },
    SealOpened {
        tick: u64,
        event_id: u64,
    },
    Port {
        tick: u64,
        port: &'static str,
        wet: bool,
        film_s: f64,
        retained_l: f64,
    },
    Protection {
        tick: u64,
        event: ProtectionEvent,
    },
    Depleted {
        tick: u64,
    },
    Sensors {
        tick: u64,
        state: Availability,
    },
    // F07's elapsed tick includes parked time. Keep driving time separate.
    ServiceLimit {
        tick: u64,
        failure: Failure,
    },
}

#[derive(Default, Debug, Clone, Serialize, PartialEq)]
pub struct Timeline {
    events: Vec<Event>,
    last_tick: u64,
    incomplete: bool,
    missing_ticks: [u64; 3],
    extra_damage: u32,
    #[serde(skip)]
    last_impact: u64,
    #[serde(skip)]
    protection_count: u64,
    #[serde(skip)]
    failures: usize,
    #[serde(skip)]
    ports: [(bool, bool); 4],
    #[serde(skip)]
    sensors: Option<Availability>,
}

impl Timeline {
    pub fn count(&self) -> usize {
        self.events.len()
    }

    pub fn complete(&self) -> bool {
        !self.incomplete
    }

    /// An ignition-off hold follows the exit sample. It has a duration
    /// but adds no driving ticks or missing sensor samples.
    pub fn park(&mut self, tick: u64, seconds: u32) {
        if seconds > 0
            && tick == self.last_tick
            && !matches!(self.events.last(), Some(Event::Park { tick: last, .. }) if *last == tick)
        {
            self.push(Event::Park { tick, seconds });
        }
    }

    /// Count ticks with no current sample (LiDAR, IMU) or no camera power.
    /// A scheduled scan with all beams dropped still has a valid timestamp.
    pub fn missing_ticks(&self) -> [u64; 3] {
        self.missing_ticks
    }

    /// Damage caused after tick 360. Count one permanent bend per impact,
    /// one seal breach, each failed service section and each latching trip.
    /// Ignore application ticks, temporary sensor loss and battery depletion.
    pub fn extra_damage(&self) -> u32 {
        self.extra_damage
    }

    fn push(&mut self, e: Event) {
        let source = match &e {
            Event::FrameYield { tick, .. }
            | Event::SealBreach { tick, .. }
            | Event::ServiceLimit { tick, .. } => *tick,
            Event::Protection { event, .. } if event.change == Change::LeftDriveLatched => {
                event.source_tick
            }
            _ => 0,
        };
        self.extra_damage += u32::from(source > super::DECISION_TICK);
        self.events.push(e);
    }

    /// Heap capacity only. The enclosing mission owns the fixed storage.
    pub fn bytes(&self) -> usize {
        self.events.capacity() * size_of::<Event>()
            + self
                .events
                .iter()
                .map(|e| match e {
                    Event::Impact(_) => size_of::<Impact>(),
                    Event::FrameYield { .. } => size_of::<[Response; 2]>(),
                    Event::FrameRejected { reason, .. } => reason.capacity(),
                    Event::ServiceLimit { failure, .. } => failure.part_id.capacity(),
                    _ => 0,
                })
                .sum::<usize>()
    }

    /// Record once after all samples for a completed tick. Every mission
    /// owns a fresh timeline. Gaps and expired source records invalidate it.
    pub fn record(&mut self, tick: u64, d: &DamageState, scan: &LidarScan, imu: &ImuReading) {
        if tick == self.last_tick {
            return;
        }
        if tick != self.last_tick + 1 || tick > TIME_LIMIT {
            self.incomplete = true;
            if tick < self.last_tick || tick > TIME_LIMIT {
                return;
            }
        }
        self.last_tick = tick;
        if let Some(f) = &d.frame
            && f.applied_tick == Some(tick)
        {
            self.push(Event::FrameApplied {
                tick,
                residual_angle_rad: [0, 1].map(|side| f.residual_angle_rad(side)),
            });
        }
        if let Some(p) = &d.power {
            self.protection(tick, p);
        }
        if d.events().back().is_some_and(|e| e.id > self.last_impact) {
            let start = d.events().partition_point(|e| e.id <= self.last_impact);
            for e in d.events().range(start..) {
                self.incomplete |= e.id != self.last_impact + 1 || e.tick != tick;
                self.last_impact = e.id;
                self.push(Event::Impact(Box::new(e.clone())));
            }
            if let Some(f) = &d.frame {
                for (event_id, rails, rejection) in f.records_at(tick) {
                    if let Some(rails) = rails
                        && rails.iter().any(|r| r.yielded)
                    {
                        self.push(Event::FrameYield {
                            tick,
                            effective_tick: tick + 1,
                            event_id,
                            rails: Box::new(*rails),
                        });
                    }
                    if let Some(reason) = rejection {
                        self.push(Event::FrameRejected {
                            tick,
                            event_id,
                            reason: reason.into(),
                        });
                    }
                }
            }
        }
        if let Some(h) = &d.endurance {
            for failure in h.failures.iter().skip(self.failures) {
                self.push(Event::ServiceLimit {
                    tick,
                    failure: failure.clone(),
                });
            }
            self.failures = h.failures.len();
        }
        if let Some(w) = &d.water {
            self.water(tick, w);
        }
        if let Some(p) = &d.power {
            let state = Availability {
                drive_online: p.drive_online,
                powered: p.sensors,
                available: SensorPower {
                    lidar: p.sensors.lidar && scan.sample_tick.is_some(),
                    imu: p.sensors.imu && imu.sample_tick.is_some(),
                    camera: p.sensors.camera,
                },
            };
            let a = state.available;
            for (n, ok) in self
                .missing_ticks
                .iter_mut()
                .zip([a.lidar, a.imu, a.camera])
            {
                *n += u64::from(!ok);
            }
            if self.sensors != Some(state) {
                self.push(Event::Sensors { tick, state });
                self.sensors = Some(state);
            }
        }
    }

    fn protection(&mut self, tick: u64, p: &PowerState) {
        let h = &p.protection;
        let skip = self.protection_count.saturating_sub(h.events_evicted);
        self.incomplete |= self.protection_count < h.events_evicted || skip > h.events.len() as u64;
        for event in h.events.iter().skip(skip as usize) {
            self.push(Event::Protection {
                tick,
                event: *event,
            });
        }
        self.protection_count = h.events_evicted + h.events.len() as u64;
        if let Some(at) = p.depleted_tick
            && (at == tick || (tick == 1 && at == 0))
        {
            self.push(Event::Depleted { tick: at });
        }
    }

    fn water(&mut self, tick: u64, w: &WaterState) {
        if let (Some(event_id), Some(effective_tick), Some(impulse_ns)) =
            (w.breach_event, w.breach_tick, w.breach_impulse_ns)
        {
            if tick + 1 == effective_tick {
                self.push(Event::SealBreach {
                    tick,
                    effective_tick,
                    event_id,
                    impulse_ns,
                });
            }
            if tick == effective_tick && w.seal_breached {
                self.push(Event::SealOpened { tick, event_id });
            }
        }
        for (i, p) in w.ports.iter().chain([&w.interior]).enumerate() {
            let next = (p.wet, p.film_s > 0.);
            if self.ports[i] != next {
                self.ports[i] = next;
                self.push(Event::Port {
                    tick,
                    port: ["seam", "membrane_vent", "connector", "interior"][i],
                    wet: p.wet,
                    film_s: p.film_s,
                    retained_l: w.water_l,
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        WorldConfig,
        damage::DamageConfig,
        headless_app_with_damage,
        materials::MaterialRegistry,
        robotics::{MK1, Robot},
    };

    #[test]
    fn landing_cause_and_application_are_distinct_and_counted_once() {
        let cfg = DamageConfig::from_json(include_str!("../../assets/damage/recovery-roll.json"))
            .unwrap();
        let materials = MaterialRegistry::default();
        let robot = Robot::load(MK1, &materials).unwrap();
        let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, cfg);
        let mut log = Timeline::default();
        for tick in 1..=180 {
            app.update();
            let w = app.world();
            log.record(tick, w.resource(), w.resource(), w.resource());
            log.record(tick, w.resource(), w.resource(), w.resource());
            let d = w.resource::<DamageState>();
            if d.frame.as_ref().unwrap().applied_tick.is_some()
                && d.water.as_ref().unwrap().seal_breached
            {
                break;
            }
        }
        let d = app.world().resource::<DamageState>();
        let bend = d.frame.as_ref().unwrap().first_yield.unwrap();
        let opened = d.water.as_ref().unwrap().breach_tick.unwrap();
        let data = serde_json::to_value(&log).unwrap();
        let entries = data["events"].as_array().unwrap();
        for (kind, tick) in [
            ("frame_yield", bend.tick),
            ("seal_breach", opened - 1),
            ("frame_applied", bend.tick + 1),
            ("seal_opened", opened),
        ] {
            let matching: Vec<_> = entries.iter().filter(|e| e["kind"] == kind).collect();
            assert_eq!(matching.len(), 1, "{kind}");
            assert_eq!(matching[0]["tick"], tick);
        }
        assert_eq!(
            entries
                .iter()
                .filter(|e| e["kind"] == "impact" && e["id"] == bend.event_id)
                .count(),
            1
        );
        assert_eq!(log.extra_damage(), 0);
        assert_eq!(log.missing_ticks(), [0; 3]);
        assert!(log.complete());
    }

    #[test]
    fn rolling_faults_survive_eviction_and_age_uses_a_separate_clock() {
        let cfg =
            DamageConfig::from_json(include_str!("../../assets/damage/e08-wet.json")).unwrap();
        let materials = MaterialRegistry::default();
        let robot = Robot::load(MK1, &materials).unwrap();
        let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, cfg);
        let mut state = app.world_mut().resource_mut::<DamageState>();
        let mut log = Timeline::default();
        let scan = LidarScan::default();
        let imu = ImuReading::default();
        for tick in 1..=362 {
            let DamageState {
                water,
                power,
                endurance,
                ..
            } = &mut *state;
            let w = water.as_mut().unwrap();
            w.fault_input = tick % 2 == 1;
            if tick == 362 {
                w.seal_breached = true;
                w.water_l = 0.1;
            }
            let p = power.as_mut().unwrap();
            p.protection.update(Some(w), true, true, tick);
            p.sensors.lidar = !p.protection.lidar_trip;
            if tick == 360 {
                endurance.as_mut().unwrap().failures.push(Failure {
                    part_id: "joint_fl".into(),
                    tick: 7560,
                    substep: 1,
                    effective_tick: 7561,
                });
            }
            log.record(tick, &state, &scan, &imu);
        }
        assert!(state.power.as_ref().unwrap().protection.events_evicted > 0);
        assert_eq!(
            log.events
                .iter()
                .filter(|e| matches!(e, Event::Protection { .. }))
                .count(),
            363
        );
        // An F07 failure at the boundary is excluded despite its later elapsed
        // time. Only the drive latch sourced from tick 361 counts.
        assert_eq!(log.extra_damage(), 1);
        assert_eq!(log.missing_ticks(), [362, 362, 0]);
        let count = log.count();
        log.park(362, 60);
        log.park(362, 60);
        assert_eq!(log.count(), count + 1);
        assert!(log.complete());
        log.record(364, &state, &scan, &imu);
        assert!(!log.complete());
    }
}
