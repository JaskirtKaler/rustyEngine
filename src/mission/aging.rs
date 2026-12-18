//! Mission-only dry hold at a completed tick. A fixture holds the rover at
//! its last orientation while the ignition is off. Only trapped liquid,
//! surface films, exposure and passive motor temperatures evolve. No
//! braking, motion, battery self-discharge, charging or repair is modeled.
//! Releasing the fixture resumes the saved kinematics. C06 exchanges any
//! drained mass on that next step and E08 rechecks the pins then. A flooded
//! drive remains latched. No exposure index is converted to strength loss.
use crate::damage::{DamageConfig, DamageState};

/// Called once by the mission after leaving the water. The operator's pause
/// and wall time never enter this calculation.
pub(crate) fn park(state: &mut DamageState, config: &DamageConfig, seconds: u32) {
    let (Some(water), Some(history), Some(thermal)) = (
        state.water.as_deref_mut(),
        state.endurance.as_deref_mut(),
        config.endurance(),
    ) else {
        return;
    };
    if !(1..=86400).contains(&seconds) || !water.valid || water.ports.iter().any(|p| p.wet) {
        return;
    }
    water.dry_hold(seconds);
    history.cool_parked(thermal, seconds);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        WorldConfig, headless_app_with_damage,
        materials::MaterialRegistry,
        plugins::robot::DriveInput,
        robotics::{MK1, Robot},
        sim_state::{HZ, SimControl},
    };
    use bevy::prelude::*;
    use serde_json::{Value, json};

    fn damp_rover() -> (App, DamageConfig) {
        let mut input: Value =
            serde_json::from_str(include_str!("../../assets/damage/e08-wet.json")).unwrap();
        input["water"]["temperature_c"] = json!(20.);
        input["water"]["seal_breached"] = json!(true);
        input["water"]["history"] = json!([
            {"seconds":1,"seam_depth_m":0.08},
            {"seconds":1,"seam_depth_m":null}
        ]);
        let cfg = DamageConfig::from_json(&input.to_string()).unwrap();
        let materials = MaterialRegistry::default();
        let robot = Robot::load(MK1, &materials).unwrap();
        let mut app =
            headless_app_with_damage(WorldConfig::forest(12345), materials, robot, cfg.clone());
        app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        app.update();
        (app, cfg)
    }

    #[test]
    fn short_hold_drains_and_cools_without_charging_or_sampling() {
        let (mut app, cfg) = damp_rover();
        let mut state = app.world_mut().resource_mut::<DamageState>();
        let before = state.water.as_ref().unwrap();
        let (litres, applied, fault_s) = (
            before.water_l,
            before.applied_water_kg,
            before.fault_input_s,
        );
        let port = &before.ports[2];
        let (film, exposure, wet_s) = (port.film_s, port.exposure_index, port.wet_s);
        assert!(litres > 0.05 && film > 1.);
        let hot = state.endurance.as_deref().unwrap().clone();
        let bus = state.power.as_deref().unwrap().clone();
        assert!(hot.wheels[1].motor.temperature_c > 20.);
        park(&mut state, &cfg, 1);
        let after = state.water.as_ref().unwrap();
        let pin = &after.ports[2];
        assert!(after.water_l < litres && after.water_l > 0.);
        assert_eq!(after.applied_water_kg, applied);
        assert_eq!((after.drive_ticks, after.history_s), (1, 2));
        assert!(after.fault_input && after.fault_input_s == fault_s);
        assert_eq!((pin.film_s, pin.wet_s), (film - 1., wet_s));
        assert!(pin.exposure_index > exposure);
        assert_eq!(state.power.as_deref().unwrap(), &bus);
        let cold = state.endurance.as_ref().unwrap();
        assert_eq!(cold.rest_ticks, u64::from(HZ));
        assert_eq!(cold.elapsed_ticks - cold.rest_ticks, 1);
        assert_eq!(cold.rails, hot.rails);
        assert!(cold.wheels[1].motor.temperature_c < hot.wheels[1].motor.temperature_c);
        for (w, prev) in cold.wheels.iter().zip(&hot.wheels) {
            assert_eq!(w.motor.heat_w, 0.);
            assert_eq!(w.motor.heat_input_j, prev.motor.heat_input_j);
            assert_eq!(w.wear, prev.wear);
            assert_eq!(w.joint, prev.joint);
        }
    }

    #[test]
    fn long_hold_keeps_the_latch_and_recovers_lidar_on_the_next_solve() {
        let (mut app, cfg) = damp_rover();
        {
            let mut state = app.world_mut().resource_mut::<DamageState>();
            let before = state.water.as_ref().unwrap();
            let residue = before.ports[2].residue_g;
            let exposure = before.interior.exposure_index;
            assert!(residue > 0.);
            park(&mut state, &cfg, 86400);
            let dry = state.water.as_ref().unwrap();
            assert!(dry.applied_water_kg > 0. && dry.seal_breached);
            assert_eq!((dry.water_l, dry.water_kg), (0., 0.));
            assert!((dry.ingress_l - dry.drained_l - dry.evaporated_l).abs() < 1e-10);
            assert_eq!(dry.ports[2].residue_g, residue);
            assert!(dry.interior.exposure_index > exposure);
            assert!(!dry.fault_input && !state.power.as_ref().unwrap().sensors.lidar);
        }
        assert_eq!(app.world().resource::<SimControl>().tick, 1);
        app.update();
        let state = app.world().resource::<DamageState>();
        let p = state.power.as_ref().unwrap();
        assert!(p.sensors.lidar && p.protection.left_latched);
        assert_eq!(p.drive_online, [false, true]);
        assert_eq!(state.water.as_ref().unwrap().applied_water_kg, 0.);
        let h = state.endurance.as_ref().unwrap();
        assert_eq!(h.rest_ticks, 86400 * u64::from(HZ));
        assert_eq!(h.elapsed_ticks - h.rest_ticks, 2);
    }
}
