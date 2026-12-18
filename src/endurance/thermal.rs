//! A lumped, controlled heater. There is no estimate of electrical demand
//! or mechanical loss here. The controller enforces the next solve's cap.
use super::EnduranceConfig;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motor {
    pub temperature_c: f64,
    pub heat_w: f64,
    pub heat_input_j: f64,
    pub peak_c: f64,
}

impl Motor {
    pub(super) fn cold(ambient_c: f64) -> Self {
        Self {
            temperature_c: ambient_c,
            peak_c: ambient_c,
            ..Self::default()
        }
    }

    /// Full torque through 55 °C, linear reduction to 45% at 85 °C.
    /// Passive cooling recovers on the same curve, without hysteresis.
    pub fn torque_fraction(&self) -> f64 {
        1. - 0.55 * ((self.temperature_c - 55.) / 30.).clamp(0., 1.)
    }

    /// Exact solution of C dT/dt = Q - k (T - Tamb) for constant Q.
    pub(super) fn advance(&mut self, config: &EnduranceConfig, heat_w: f64, seconds: f64) {
        self.heat_w = heat_w;
        self.heat_input_j += heat_w * seconds;
        let equilibrium = config.ambient_c + heat_w / config.cooling_w_per_k;
        let fraction = -(-config.cooling_w_per_k * seconds / config.capacity_j_per_k).exp_m1();
        self.temperature_c += (equilibrium - self.temperature_c) * fraction;
        self.peak_c = self.peak_c.max(self.temperature_c);
    }

    pub(super) fn validate(&self, c: &EnduranceConfig, seconds: f64) -> Result<(), String> {
        let ceiling = c.ambient_c + c.heater_w / c.cooling_w_per_k;
        if !(c.ambient_c..=ceiling + 1e-8).contains(&self.peak_c)
            || !(c.ambient_c - 1e-8..=self.peak_c).contains(&self.temperature_c)
            || !(0.0..=c.heater_w).contains(&self.heat_w)
            || !(0.0..=c.heater_w * seconds * (1. + 1e-8)).contains(&self.heat_input_j)
        {
            return Err("invalid motor temperature or heat input".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_time_constant_and_reversible_cap() {
        let cfg = EnduranceConfig::default();
        let mut m = Motor::cold(cfg.ambient_c);
        let tau = cfg.capacity_j_per_k / cfg.cooling_w_per_k;
        m.advance(&cfg, cfg.heater_w, tau);
        let expected = cfg.ambient_c + cfg.heater_w / cfg.cooling_w_per_k * (1. - (-1_f64).exp());
        assert!((m.temperature_c - expected).abs() < 1e-10);
        assert!((0.45..1.).contains(&m.torque_fraction()));
        m.advance(&cfg, cfg.heater_w, 10. * tau);
        assert!((m.torque_fraction() - 0.45).abs() < 1e-12);
        let input = m.heat_input_j;
        m.advance(&cfg, 0., 2. * tau);
        assert_eq!(m.torque_fraction(), 1.);
        assert_eq!(m.heat_input_j, input);
        assert!(m.peak_c > 85.);
    }
}
