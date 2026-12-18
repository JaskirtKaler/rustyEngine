//! E08 synthetic branch protection. The external connector supplies the
//! LiDAR. A separate switch in the housing feeds the two left motors.
//! Neither switch interrupts the right drive, IMU or camera supply.
use crate::degradation::WaterState;
use serde::Serialize;
use std::collections::VecDeque;

const HISTORY: usize = 32;
const FLOOD_L: f64 = 0.05;
const CONDUCTIVE_S_M: f32 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Change {
    LidarTrip,
    LidarRestored,
    LeftDriveLatched,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ProtectionEvent {
    pub source_tick: u64,
    pub effective_tick: u64,
    pub change: Change,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
pub struct Protection {
    pub lidar_trip: bool,
    pub left_latched: bool,
    pub left_latch_tick: Option<u64>,
    pub lidar_trips: u64,
    /// Ticks during which the connector alone interrupted a powered bus.
    pub lidar_gap_ticks: u64,
    pub events: VecDeque<ProtectionEvent>,
    pub events_evicted: u64,
    #[serde(skip)]
    last_tick: u64,
}

impl Protection {
    pub fn heap_bytes(&self) -> usize {
        self.events.capacity() * size_of::<ProtectionEvent>()
    }

    fn record(&mut self, change: Change) {
        if self.events.len() == HISTORY {
            self.events.pop_front();
            self.events_evicted += 1;
        }
        self.events.push_back(ProtectionEvent {
            source_tick: self.last_tick - 1,
            effective_tick: self.last_tick,
            change,
        });
    }

    /// Before tick n's loads, read the completed C06 sample from n−1.
    /// A declared soak supplies tick zero. An invalid or missing sample
    /// cannot open a switch or establish that a tripped pin has dried.
    pub fn update(
        &mut self,
        water: Option<&WaterState>,
        bus_powered: bool,
        left_enabled: bool,
        tick: u64,
    ) {
        if tick <= self.last_tick {
            return;
        }
        self.last_tick = tick;
        if let Some(w) = water.filter(|w| w.valid) {
            let powered = bus_powered && w.powered;
            let pin = &w.ports[2];
            if !self.lidar_trip && powered && w.fault_input {
                self.lidar_trip = true;
                self.lidar_trips += 1;
                self.record(Change::LidarTrip);
            } else if self.lidar_trip && !pin.wet && pin.film_s == 0. {
                self.lidar_trip = false;
                self.record(Change::LidarRestored);
            }

            // The connector cap does not seal the housing seam. A flooded
            // drive stays isolated through drying until an episode reset.
            if !self.left_latched
                && powered
                && left_enabled
                && w.seal_breached
                && w.fluid.conductivity_s_m >= CONDUCTIVE_S_M
                && w.water_l >= FLOOD_L
            {
                self.left_latched = true;
                self.left_latch_tick = Some(tick);
                self.record(Change::LeftDriveLatched);
            }
        }
        self.lidar_gap_ticks += u64::from(bus_powered && self.lidar_trip);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        WorldConfig,
        damage::{DamageConfig, DamageState},
        headless_app_with_damage,
        materials::MaterialRegistry,
        robotics::{MK1, Robot},
    };
    use serde_json::{Value, json};

    // Generate the pin film and ingress with the normal C06 history model.
    fn soak(breached: bool, capped: bool, dry_s: u32) -> Box<WaterState> {
        let mut doc: Value =
            serde_json::from_str(include_str!("../../assets/damage/c06-seawater.json")).unwrap();
        let w = &mut doc["water"];
        w["seal_breached"] = json!(breached);
        w["connector_protected"] = json!(capped);
        let mut history = vec![json!({"seconds": 1, "seam_depth_m": 0.05})];
        if dry_s > 0 {
            history.push(json!({"seconds": dry_s, "seam_depth_m": null}));
        }
        w["history"] = json!(history);
        let m = MaterialRegistry::default();
        let robot = Robot::load(MK1, &m).unwrap();
        let mut app = headless_app_with_damage(
            WorldConfig::forest(12345),
            m,
            robot,
            DamageConfig::from_json(&doc.to_string()).unwrap(),
        );
        app.world_mut()
            .resource_mut::<DamageState>()
            .water
            .take()
            .unwrap()
    }

    #[test]
    fn same_immersion_only_a_leaking_housing_latches_the_energized_drive() {
        let sealed = soak(false, true, 0);
        let mut leaking = soak(true, true, 0);
        assert_eq!(sealed.water_l, 0.);
        assert!(leaking.water_l > FLOOD_L);
        let mut p = Protection::default();
        p.update(Some(&sealed), true, true, 1);
        p.update(Some(&leaking), true, false, 2);
        p.update(Some(&leaking), false, true, 3);
        leaking.valid = false;
        p.update(Some(&leaking), true, true, 4);
        leaking.valid = true;
        leaking.fluid.conductivity_s_m = 0.05;
        p.update(Some(&leaking), true, true, 5);
        leaking.fluid.conductivity_s_m = CONDUCTIVE_S_M;
        leaking.water_l = 0.049;
        p.update(Some(&leaking), true, true, 6);
        assert!(p.events.is_empty());
        leaking.water_l = FLOOD_L;
        p.update(Some(&leaking), true, true, 7);
        p.update(Some(&leaking), true, true, 8);
        let dry = soak(true, true, 600);
        assert_eq!(dry.water_l, 0.);
        p.update(Some(&dry), true, true, 9);
        assert!(p.left_latched && !p.lidar_trip);
        assert_eq!(p.left_latch_tick, Some(7));
        assert_eq!(p.events.len(), 1);
        assert_eq!(p.events[0].change, Change::LeftDriveLatched);
    }

    #[test]
    fn lidar_recovers_once_after_the_film_evaporates() {
        let wet = soak(false, false, 0);
        let damp = soak(false, false, 11);
        let dry = soak(false, false, 12);
        assert!(wet.ports[2].wet && !damp.ports[2].wet && damp.fault_input);
        let mut p = Protection::default();
        p.update(Some(&wet), false, true, 1);
        assert!(!p.lidar_trip);
        p.update(Some(&wet), true, true, 2);
        p.update(Some(&wet), true, true, 2);
        p.update(Some(&damp), true, true, 3);
        assert!(p.lidar_trip && !p.left_latched);
        p.update(Some(&dry), true, true, 4);
        p.update(Some(&dry), true, true, 5);
        assert!(!p.lidar_trip);
        assert_eq!((p.lidar_trips, p.lidar_gap_ticks), (1, 2));
        assert_eq!(p.events.len(), 2);
        assert_eq!(
            p.events[0],
            ProtectionEvent {
                source_tick: 1,
                effective_tick: 2,
                change: Change::LidarTrip,
            }
        );
        assert_eq!(p.events[1].change, Change::LidarRestored);
        assert_eq!(p.events[1].effective_tick, 4);
    }

    #[test]
    fn repeated_wetting_bounds_history_without_losing_the_latch_or_counts() {
        let wet = soak(true, false, 0);
        let dry = soak(false, false, 12);
        let mut p = Protection::default();
        for i in 0..HISTORY as u64 {
            p.update(Some(&wet), true, true, 2 * i + 1);
            p.update(Some(&dry), true, true, 2 * i + 2);
        }
        assert_eq!(p.events.len(), HISTORY);
        assert_eq!(p.events_evicted, HISTORY as u64 + 1);
        assert_eq!(p.left_latch_tick, Some(1));
        assert_eq!(p.lidar_trips, HISTORY as u64);
        assert_eq!(p.lidar_gap_ticks, p.lidar_trips);
        assert!(p.left_latched && !p.lidar_trip);
    }
}
