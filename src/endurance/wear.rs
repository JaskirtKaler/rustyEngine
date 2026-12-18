//! F07 synthetic wear indicators. These measurements never apply a second
//! contact force, consume motor energy, or change the tire collider or grip.
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

const SLIP_FLOOR_MPS: f64 = 0.01;
const WORK_PER_MM_J: f64 = 10_000.;
const TREAD_MM: f64 = 8.;
const RATED_N: f64 = 300.;
const RATED_REVS: f64 = 100_000.;

/// One wheel, one fixed solver pass. Positive vertical impulse is an
/// upward load on the hull. Contact work already includes the time step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Load {
    pub vertical_ns: f32,
    /// Sum of compressive contact impulses, independent of orientation.
    pub normal_ns: f64,
    work_j: f64,
}

impl Load {
    /// The default twist solver provides total Jn but only warm-start
    /// shear. Estimate sliding work with the Coulomb limit μ Jn and
    /// relative tangent speed, ignoring the first 1 cm/s of solver creep.
    /// Partial sticking can make this an overestimate.
    pub(crate) fn contact(&mut self, normal_ns: f32, grip: f32, slip_mps: f32) {
        self.normal_ns += f64::from(normal_ns);
        let sliding = (f64::from(slip_mps) - SLIP_FLOOR_MPS).max(0.);
        self.work_j += f64::from(grip) * f64::from(normal_ns) * sliding;
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wear {
    pub friction_work_j: f64,
    pub tread_loss_mm: f64,
    /// Dimensionless loaded revolution index. One is the synthetic
    /// reference life. Keep accumulating even if it exceeds one.
    pub bearing_wear: f64,
}

impl Wear {
    pub fn sample(&mut self, load: Load, axle_speed_rad_s: f64, dt_s: f64) {
        self.friction_work_j += load.work_j;
        self.tread_loss_mm = (self.friction_work_j / WORK_PER_MM_J).min(TREAD_MM);

        // Use vertical hinge reaction as a radial load proxy. Pure rolling
        // can advance bearing life consumption with no tread abrasion.
        let ratio = f64::from(load.vertical_ns).abs() / (dt_s * RATED_N);
        let turns = axle_speed_rad_s.abs() * dt_s / TAU;
        self.bearing_wear += ratio.powi(3) * turns / RATED_REVS;
    }

    /// Geometric estimate assuming uniform tread removal, in metres.
    pub fn effective_radius_m(&self, nominal_m: f64) -> f64 {
        nominal_m - self.tread_loss_mm * 0.001
    }

    pub fn validate(&self) -> Result<(), String> {
        if ![self.friction_work_j, self.tread_loss_mm, self.bearing_wear]
            .iter()
            .all(|x| x.is_finite() && *x >= 0.)
            || self.tread_loss_mm != (self.friction_work_j / WORK_PER_MM_J).min(TREAD_MM)
        {
            return Err("invalid F07 tire or bearing history".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unloaded_spin_and_sticking_at_rest_leave_no_wear() {
        let mut wear = Wear::default();
        let dt = 1. / 240.;
        let mut stationary = Load {
            vertical_ns: 1.25,
            ..Default::default()
        };
        stationary.contact(1.5, 0.8, 0.005);
        let mut free = Load::default();
        free.contact(0., 0.8, 4.);
        for _ in 0..240 {
            wear.sample(free, 15., dt);
            wear.sample(stationary, 0., dt);
        }
        assert_eq!(wear, Wear::default());
    }

    #[test]
    fn sliding_work_uses_impulse_once_and_caps_loss_at_tread_depth() {
        let mut load = Load::default();
        load.contact(4., 0.5, 2.);
        load.contact(1., 0., 10.);
        load.contact(3., 0.25, 1.);
        assert_eq!(load.normal_ns, 8.);
        let mut wear = Wear::default();
        wear.sample(load, 0., 1. / 240.);
        let expected = 2. * 1.99 + 0.75 * 0.99;
        assert!((wear.friction_work_j - expected).abs() < 1e-12);
        assert_eq!(wear.bearing_wear, 0.);
        assert!((wear.tread_loss_mm - expected / WORK_PER_MM_J).abs() < 1e-12);
        load.contact(10_000., 1., 10.);
        wear.sample(load, 0., 1. / 240.);
        assert_eq!(wear.tread_loss_mm, TREAD_MM);
        assert_eq!(wear.effective_radius_m(0.32), 0.312);
        wear.validate().unwrap();
        wear.tread_loss_mm = 0.;
        assert!(wear.validate().is_err());
        wear.bearing_wear = f64::NAN;
        wear.tread_loss_mm = TREAD_MM;
        assert!(wear.validate().is_err());
    }

    #[test]
    fn loaded_rolling_uses_cubic_load_and_absolute_revolutions_only() {
        let mut wear = Wear::default();
        for (vertical_ns, speed) in [(1.25, TAU), (-2.5, -TAU)] {
            let load = Load {
                vertical_ns,
                ..Default::default()
            };
            for _ in 0..240 {
                wear.sample(load, speed, 1. / 240.);
            }
        }
        assert!((wear.bearing_wear - 9. / RATED_REVS).abs() < 1e-14);
        assert_eq!(wear.tread_loss_mm, 0.);
        wear.validate().unwrap();
    }
}
