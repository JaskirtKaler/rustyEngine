//! E08 v1. A torque impulse is applied between each wheel and the hull
//! before contact resolution. Its signed work is the change in kinetic
//! energy of the pair, including the reaction from the other three motors.
use super::{ElectricalConfig, PASS_S};
use serde::Serialize;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub(super) struct Command {
    pub target_rad_s: f64,
    pub gain: f64,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Serialize)]
pub struct MotorReading {
    pub requested_nm: f64,
    pub limit_nm: f64,
    pub delivered_nm: f64,
    pub speed_rad_s: f64,
    pub shaft_w: f64,
    pub electrical_w: f64,
    pub loss_w: f64,
}

impl MotorReading {
    pub(super) fn accumulate(&mut self, pass: Self) {
        self.requested_nm += pass.requested_nm * 0.5;
        self.limit_nm += pass.limit_nm * 0.5;
        self.delivered_nm += pass.delivered_nm * 0.5;
        self.speed_rad_s += pass.speed_rad_s * 0.5;
        self.shaft_w += pass.shaft_w * 0.5;
        self.electrical_w += pass.electrical_w * 0.5;
        self.loss_w += pass.loss_w * 0.5;
    }
}

/// Axle projections of the inverse inertia tensors in world coordinates.
/// Speed and torque are positive in the forward rolling direction.
#[derive(Default, Clone, Copy)]
pub(super) struct Axles {
    pub speed: [f64; 4],
    pub wheel_inv: [f64; 4],
    pub hull_inv: f64,
}

impl Axles {
    pub(super) fn deliver(
        self,
        c: &ElectricalConfig,
        command: [Command; 4],
        limits: [f64; 4],
        rated_nm: f64,
        available_w: f64,
    ) -> ([MotorReading; 4], bool) {
        let request: [f64; 4] =
            std::array::from_fn(|i| command[i].gain * (command[i].target_rad_s - self.speed[i]));
        let bounded: [f64; 4] = std::array::from_fn(|i| request[i].clamp(-limits[i], limits[i]));
        // Work = impulse times mean relative angular velocity across
        // that impulse. The opposite chassis impulse is the sum of all
        // four. Contact losses and rolling resistance stay in Rapier.
        let evaluate = |scale: f64| -> [MotorReading; 4] {
            let torque = bounded.map(|t| t * scale);
            let hull_delta = self.hull_inv * torque.iter().sum::<f64>() * PASS_S;
            std::array::from_fn(|i| {
                let t = torque[i];
                let mean = self.speed[i] + 0.5 * (self.wheel_inv[i] * t * PASS_S + hull_delta);
                let shaft = t * mean;
                let copper = c.stall_loss_w * (t / rated_nm).powi(2);
                let electrical = shaft.max(0.) / c.efficiency + copper;
                MotorReading {
                    requested_nm: request[i],
                    limit_nm: limits[i],
                    delivered_nm: t,
                    speed_rad_s: mean,
                    shaft_w: shaft,
                    electrical_w: electrical,
                    // Braking dissipates negative work locally. No regeneration.
                    loss_w: electrical - shaft,
                }
            })
        };
        let draw = |motors: &[MotorReading; 4]| motors.iter().map(|m| m.electrical_w).sum::<f64>();
        if available_w <= 0. {
            return (evaluate(0.), bounded.iter().any(|t| *t != 0.));
        }
        let full = evaluate(1.);
        if draw(&full) <= available_w {
            return (full, false);
        }
        // Keep left/right control authority proportional. Always select
        // the feasible side so even the last partial charge is respected.
        let (mut lo, mut hi) = (0., 1.);
        for _ in 0..36 {
            let mid = (lo + hi) * 0.5;
            if draw(&evaluate(mid)) <= available_w {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (evaluate(lo), true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::damage::DamageConfig;

    fn setup() -> ElectricalConfig {
        *DamageConfig::from_json(include_str!("../../assets/damage/e08-wet.json"))
            .unwrap()
            .electrical()
            .unwrap()
    }

    #[test]
    fn impulse_work_matches_all_five_rotors_and_braking_never_charges() {
        let c = setup();
        let axes = Axles {
            speed: [9., -4., 3., 0.],
            wheel_inv: [3.; 4],
            hull_inv: 0.05,
        };
        let command = [Command {
            target_rad_s: 12.,
            gain: 6.,
        }; 4];
        let (ms, limited) = axes.deliver(&c, command, [92.; 4], 95., 5000.);
        assert!(!limited);
        let sum = ms.iter().map(|m| m.delivered_nm).sum::<f64>();
        let initial_hull_speed = 1.5;
        let kinetic = |w: f64, inv: f64| 0.5 * w * w / inv;
        let mut change = kinetic(
            initial_hull_speed - axes.hull_inv * sum * PASS_S,
            axes.hull_inv,
        ) - kinetic(initial_hull_speed, axes.hull_inv);
        for (i, m) in ms.iter().enumerate() {
            let initial = axes.speed[i] + initial_hull_speed;
            let final_speed = initial + axes.wheel_inv[i] * m.delivered_nm * PASS_S;
            change += kinetic(final_speed, axes.wheel_inv[i]) - kinetic(initial, axes.wheel_inv[i]);
            assert!(m.electrical_w >= 0. && m.loss_w >= 0.);
        }
        assert!((change - ms.iter().map(|m| m.shaft_w * PASS_S).sum::<f64>()).abs() < 1e-10);
        assert!(ms[1].shaft_w < 0. && ms[1].loss_w > ms[1].electrical_w);
    }

    #[test]
    fn constrained_supply_allocates_torque_before_delivery() {
        let c = setup();
        let axes = Axles {
            speed: [7.; 4],
            wheel_inv: [3.; 4],
            hull_inv: 0.05,
        };
        let command = [Command {
            target_rad_s: 12.,
            gain: 8.,
        }; 4];
        let (ms, limited) = axes.deliver(&c, command, [95.; 4], 95., 300.);
        let draw = ms.iter().map(|m| m.electrical_w).sum::<f64>();
        assert!(limited && (299.99999..=300.).contains(&draw));
        assert!(
            ms.iter()
                .all(|m| m.delivered_nm > 0. && m.delivered_nm < m.requested_nm)
        );
        let (off, _) = axes.deliver(&c, command, [95.; 4], 95., 0.);
        assert!(
            off.iter()
                .all(|m| m.delivered_nm == 0. && m.electrical_w == 0.)
        );
    }
}
