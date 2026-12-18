//! F07 streaming three-point rainflow. Compress plateaus and monotone runs
//! into signed turning points plus a movable endpoint. When the newest
//! excursion spans the previous range, that range is known. Charge half a
//! cycle if it touches the record start, otherwise charge a full cycle and
//! remove both enclosed reversals. Repeat until open ranges strictly shrink.
//! An endpoint can keep moving after a save. Never flush the remaining legs
//! as half cycles at a mission boundary.
use crate::materials::MaterialId;
use serde::{Deserialize, Serialize};

const MAX_OPEN_LEGS: usize = 256;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fatigue {
    pub samples: u64,
    pub reversals: u64,
    /// Committed cycles only, including boundary halves.
    pub cycles: f64,
    /// Linear Miner sum for the committed ranges.
    pub damage: f64,
    pub last_pa: f64,
    /// Largest unsigned stress demand including the unresolved history.
    pub peak_pa: f64,
    /// Start of each open leg, oldest first. The last leg ends at last_pa.
    turns_pa: Vec<f64>,
    invalid: bool,
}

// Synthetic S-N curves. At the reference amplitude both materials
// last 100,000 cycles. No mean stress or environment term.
fn reference(material: MaterialId) -> Option<f64> {
    match material {
        MaterialId::Steel => Some(100e6),
        MaterialId::Aluminum6061T6 => Some(75e6),
        _ => None,
    }
}

fn range_damage(range: f64, reference_pa: f64, count: f64) -> f64 {
    count * (range * 0.5 / reference_pa).powi(3) / 100_000.
}

impl Fatigue {
    pub fn heap_bytes(&self) -> usize {
        self.turns_pa.capacity() * size_of::<f64>()
    }

    pub fn open_legs(&self) -> usize {
        self.turns_pa.len()
    }

    /// A finite-record comparison includes one half cycle per open leg.
    /// Never commit these to the running sum or use them to trip a limit.
    pub fn damage_if_ended(&self, material: MaterialId) -> Option<f64> {
        let reference_pa = reference(material)?;
        self.validate().ok()?;
        let mut total = self.damage;
        let mut end = self.last_pa;
        for &start in self.turns_pa.iter().rev() {
            total += range_damage((end - start).abs(), reference_pa, 0.5);
            end = start;
        }
        Some(total)
    }

    pub fn sample(&mut self, stress_pa: f64, material: MaterialId) {
        let Some(reference_pa) = reference(material) else {
            self.invalid = true;
            return;
        };
        if self.invalid || !stress_pa.is_finite() || self.samples == u64::MAX {
            self.invalid = true;
            return;
        }
        self.samples += 1;
        self.peak_pa = self.peak_pa.max(stress_pa.abs());
        if self.samples == 1 || self.last_pa == stress_pa {
            self.last_pa = stress_pa;
            return;
        }
        let turns = &mut self.turns_pa;
        let reversal = turns
            .last()
            .is_some_and(|&prev| (self.last_pa > prev) != (stress_pa > self.last_pa));
        if turns.is_empty() || reversal {
            if turns.len() >= MAX_OPEN_LEGS {
                // Evicting the oldest point would change the future count.
                self.invalid = true;
                return;
            }
            self.reversals += u64::from(reversal);
            turns.push(self.last_pa);
        }
        self.last_pa = stress_pa;
        while turns.len() >= 2 {
            let n = turns.len();
            let range = (turns[n - 1] - turns[n - 2]).abs();
            if (stress_pa - turns[n - 1]).abs() < range {
                break;
            }
            let count = if n == 2 {
                turns.remove(0);
                0.5
            } else {
                turns.truncate(n - 2);
                1.
            };
            self.cycles += count;
            self.damage += range_damage(range, reference_pa, count);
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        let open = self.open_legs() as u64;
        if self.invalid
            || self.open_legs() > MAX_OPEN_LEGS
            || !self.last_pa.is_finite()
            || !self.peak_pa.is_finite()
            || self.last_pa.abs() > self.peak_pa
            || !self.damage.is_finite()
            || self.damage < 0.
            || (self.cycles == 0. && self.damage != 0.)
        {
            return Err("invalid or over-capacity fatigue history".into());
        }
        if open == 0 {
            if self.reversals != 0
                || self.cycles != 0.
                || self.last_pa.abs() != self.peak_pa
                || (self.samples == 0 && self.last_pa != 0.)
            {
                return Err("inconsistent constant fatigue history".into());
            }
            return Ok(());
        }
        // Every reversal adds a leg. Each charged half cycle retires one.
        let legs = self.reversals.saturating_add(1);
        if legs >= self.samples || legs < open || self.cycles != (legs - open) as f64 * 0.5 {
            return Err("inconsistent fatigue cycle count".into());
        }
        let mut end = self.last_pa;
        let mut inner = 0_f64;
        for &start in self.turns_pa.iter().rev() {
            let delta = end - start;
            if !delta.is_finite()
                || start.abs() > self.peak_pa
                || delta.abs() <= inner.abs()
                || (inner != 0. && delta.signum() == inner.signum())
            {
                return Err("invalid open rainflow ranges".into());
            }
            inner = delta;
            end = start;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use MaterialId::{Aluminum6061T6, Steel};

    #[test]
    fn stationary_and_steady_stress_do_not_cycle() {
        for load in [0., -5e6] {
            let mut f = Fatigue::default();
            for _ in 0..10_000 {
                f.sample(load, Steel);
            }
            f.validate().unwrap();
            assert_eq!(
                (f.reversals, f.cycles, f.damage, f.heap_bytes()),
                (0, 0., 0., 0)
            );
        }
    }

    #[test]
    fn constant_amplitude_counts_boundary_halves_and_preserves_open_leg() {
        for (material, reference) in [(Steel, 100e6), (Aluminum6061T6, 75e6)] {
            let mut f = Fatigue::default();
            for value in [-1., 0., 1., 1., -1., 1., -1., 1.] {
                f.sample(value * 100e6, material);
            }
            f.validate().unwrap();
            assert_eq!((f.reversals, f.cycles, f.open_legs()), (4, 2., 1));
            let expected = 2. * (100e6_f64 / reference).powi(3) / 100_000.;
            assert!((f.damage - expected).abs() < 1e-18);
        }
    }

    #[test]
    fn nested_ranges_survive_two_saves_including_a_moving_endpoint() {
        let mut continuous = Fatigue::default();
        let mut split = Fatigue::default();
        for (i, value) in [0., 6., 2., 4., 1., -2., 2., 1., -2., 6.]
            .into_iter()
            .enumerate()
        {
            continuous.sample(value * 25e6, Steel);
            split.sample(value * 25e6, Steel);
            if i == 3 || i == 7 {
                let bytes = serde_json::to_vec(&split).unwrap();
                split = serde_json::from_slice(&bytes).unwrap();
            }
            split.validate().unwrap();
            assert_eq!(split, continuous);
        }
        // Full ranges 50 and 100 MPa, half ranges 150 and 200 MPa.
        assert_eq!((split.cycles, split.open_legs()), (3., 1));
        assert!((split.damage - 0.8515625 / 100_000.).abs() < 1e-18);
        assert_eq!(split.turns_pa, [-50e6]);
        assert!((split.damage_if_ended(Steel).unwrap() - 1.3515625e-5).abs() < 1e-18);
        assert_eq!(split, continuous);
    }

    #[test]
    fn reject_unknown_material_corrupt_stack_and_overflow() {
        let mut invalid = Fatigue::default();
        invalid.sample(0., MaterialId::Pine);
        assert!(invalid.validate().is_err());
        let mut f = Fatigue::default();
        f.sample(0., Steel);
        for n in (2..=MAX_OPEN_LEGS + 1).rev() {
            let step = if n.is_multiple_of(2) {
                n as f64
            } else {
                -(n as f64)
            };
            f.sample(f.last_pa + step, Steel);
        }
        f.validate().unwrap();
        let mut corrupt = f.clone();
        corrupt.turns_pa[0] = corrupt.turns_pa[1];
        assert!(corrupt.validate().is_err());
        f.sample(f.last_pa - 1., Steel);
        assert!(f.validate().is_err());
    }
}
