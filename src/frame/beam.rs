//! A pin and a roller support a uniform square tube. Positive transverse
//! force, displacement and sagging moment use the same sign convention.
//! Distances start at the pin. This is a quasi-static load envelope, with
//! no force or impulse applied back to Rapier.
//!
//! B05 synthetic room-temperature fixtures (uncalibrated). The nominal
//! elastic demand is M/S. Once |M − H κp| reaches My = yield × S, evolve
//! residual curvature κp by linear kinematic hardening with H = 0.4 EI.
//! Unloading recovers M/EI. H stores energy and My × |Δκp| dissipates it.
//! This model does not infer separation, joint capacity or local collapse.
use crate::materials::MaterialId;
use serde::Serialize;
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Invalid {
    UnsupportedMaterial,
    Dimensions,
    LocalBucklingRisk,
    EulerBucklingRisk,
    LoadPosition,
    LoadRange,
    LargeRotation,
    HistoryCapacity,
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "unsupported beam case ({self:?})")
    }
}
impl std::error::Error for Invalid {}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Beam {
    pub material: MaterialId,
    pub span_m: f64,
    pub outer_m: f64,
    pub wall_m: f64,
    pub area_m2: f64,
    pub second_moment_m4: f64,
    pub section_modulus_m3: f64,
    pub young_pa: f64,
    pub yield_pa: f64,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct Response {
    pub first_reaction_n: f64,
    pub second_reaction_n: f64,
    pub moment_nm: f64,
    /// Signed elastic demand, not the final fiber stress after yielding.
    pub stress_pa: f64,
    pub yield_ratio: f64,
    /// True only on an increment that changes residual curvature.
    pub yielded: bool,
    pub elastic_m: f64,
    pub deflection_m: f64,
    pub residual_m: f64,
    /// Signed change in slope between the two unloaded supports.
    pub residual_angle_rad: f64,
    pub elastic_j: f64,
    pub hardening_j: f64,
    /// Change in stored energy. Reverse yielding can release some of it.
    pub hardening_change_j: f64,
    /// Increment since the last accepted load on this beam.
    pub dissipated_j: f64,
}

impl Beam {
    pub fn rail(material: MaterialId, wall_m: f64) -> Result<Self, Invalid> {
        Self::square(material, 1.40, 0.04, wall_m)
    }

    pub fn square(
        material: MaterialId,
        span_m: f64,
        outer_m: f64,
        wall_m: f64,
    ) -> Result<Self, Invalid> {
        // Synthetic B05 parameters, shared by the bench and the MK1.
        let (young_pa, yield_pa) = match material {
            MaterialId::Aluminum6061T6 => (69e9, 240e6),
            MaterialId::Steel => (200e9, 250e6), // ASTM A36
            _ => return Err(Invalid::UnsupportedMaterial),
        };
        let inner = outer_m - 2. * wall_m;
        if !(0.01..=0.10).contains(&outer_m)
            || !(10. * outer_m..=3.).contains(&span_m)
            || !(wall_m > 0. && inner > 0.)
        {
            return Err(Invalid::Dimensions);
        }
        // Conservative fixture guard only, not a code check for tube walls.
        if inner / wall_m > 25. {
            return Err(Invalid::LocalBucklingRisk);
        }
        let second_moment_m4 = (outer_m.powi(4) - inner.powi(4)) / 12.;
        Ok(Self {
            material,
            span_m,
            outer_m,
            wall_m,
            young_pa,
            yield_pa,
            area_m2: outer_m.powi(2) - inner.powi(2),
            second_moment_m4,
            section_modulus_m3: 2. * second_moment_m4 / outer_m,
        })
    }

    fn ei(&self) -> f64 {
        self.young_pa * self.second_moment_m4
    }

    pub fn euler_limit_n(&self) -> f64 {
        (std::f64::consts::PI / self.span_m).powi(2) * self.ei()
    }

    /// Screen compression along the axis separately. The bending formula
    /// does not incorporate beam-column coupling.
    pub fn check_axial(&self, compression_n: f64) -> Result<(), Invalid> {
        if !compression_n.is_finite() {
            Err(Invalid::LoadRange)
        } else if compression_n >= self.euler_limit_n() {
            Err(Invalid::EulerBucklingRisk)
        } else {
            Ok(())
        }
    }

    fn check_load(&self, at_m: f64, force_n: f64) -> Result<(), Invalid> {
        if !(0.0..=self.span_m).contains(&at_m) {
            return Err(Invalid::LoadPosition);
        }
        let moment = force_n.abs() * self.lever(at_m, at_m);
        // Remain below 2 My. Returning to zero then needs no reverse yield.
        if !force_n.is_finite()
            || force_n.abs() > 100_000.
            || moment > 1.75 * self.yield_pa * self.section_modulus_m3
        {
            return Err(Invalid::LoadRange);
        }
        Ok(())
    }

    /// Moment at x under a unit point load at a.
    fn lever(&self, a: f64, x: f64) -> f64 {
        a.min(x) * (self.span_m - a.max(x)) / self.span_m
    }

    /// Closed-form elastic contribution at a station of a valid load case.
    pub fn elastic_m(&self, at_m: f64, force_n: f64, x_m: f64) -> f64 {
        let left = x_m.min(at_m);
        let right = self.span_m - x_m.max(at_m);
        force_n * self.lever(at_m, x_m) * (self.span_m.powi(2) - left.powi(2) - right.powi(2))
            / (6. * self.ei())
    }

    /// Independent midpoint quadrature of virtual work ∫ M(s) m(s) / EI ds.
    /// Used to measure refinement error against the closed-form solution.
    pub fn numerical_m(
        &self,
        at_m: f64,
        force_n: f64,
        x_m: f64,
        divisions: usize,
    ) -> Result<f64, Invalid> {
        self.check_load(at_m, force_n)?;
        if !(0.0..=self.span_m).contains(&x_m) {
            return Err(Invalid::LoadPosition);
        }
        if !(1..=65536).contains(&divisions) {
            return Err(Invalid::Dimensions);
        }
        let dx = self.span_m / divisions as f64;
        let sum = (0..divisions)
            .map(|i| {
                let s = (i as f64 + 0.5) * dx;
                self.lever(at_m, s) * self.lever(x_m, s)
            })
            .sum::<f64>();
        Ok(force_n * dx * sum / self.ei())
    }

    /// Evaluate one transverse load, then unload. The bending history changes
    /// only after every validity and capacity check succeeds.
    pub fn load(&self, bend: &mut Bend, at_m: f64, force_n: f64) -> Result<Response, Invalid> {
        self.check_load(at_m, force_n)?;
        let l = self.span_m;
        let moment_nm = force_n * self.lever(at_m, at_m);
        let stress_pa = moment_nm / self.section_modulus_m3;
        let elastic_m = self.elastic_m(at_m, force_n, at_m);
        let my = self.yield_pa * self.section_modulus_m3;
        let h = 0.4 * self.ei();
        let mut next = Bend::default();
        next.push(Knot::default())?;
        let mut dissipated_j = 0.;
        let mut hardening_j = 0.;
        let mut previous_j = 0.;
        let mut rotation_bound = 0.;

        // Both M and the old κp are linear between breakpoints. Split each
        // interval at the applied load and at ±My crossings. This resolves
        // narrow plastic regions without rounding load positions to a grid.
        let trial = |s: Knot| force_n * self.lever(at_m, s.x) - h * s.k;
        let returned = |s: Knot| {
            let q = trial(s);
            s.k + (q - q.clamp(-my, my)) / h
        };
        for (a, b) in bend.segments(l, at_m) {
            previous_j += h * (b.x - a.x) * (a.k * a.k + a.k * b.k + b.k * b.k) / 6.;
            let (qa, qb) = (trial(a), trial(b));
            let mut prev = a;
            let mut kp = returned(a);
            let levels = if qb > qa { [-my, my] } else { [my, -my] };
            for end in levels
                .into_iter()
                .filter(|y| *y > qa.min(qb) && *y < qa.max(qb))
                .map(|y| a.interpolate(b, (y - qa) / (qb - qa)))
                .chain([b])
            {
                let k = returned(end);
                let dx = end.x - prev.x;
                dissipated_j += my * dx * ((kp - prev.k).abs() + (k - end.k).abs()) * 0.5;
                hardening_j += h * dx * (kp * kp + kp * k + k * k) / 6.;
                rotation_bound += dx * (kp.abs() + k.abs()) * 0.5;
                next.push(Knot { x: end.x, k })?;
                prev = end;
                kp = k;
            }
        }

        // Elastic end rotation plus an upper bound on residual rotation.
        let elastic_slope = moment_nm.abs() * (l + at_m.max(l - at_m)) / (6. * self.ei());
        if elastic_slope + rotation_bound > 0.25 {
            return Err(Invalid::LargeRotation);
        }
        // Suppress roundoff at a previously loaded yield boundary.
        let yielded = dissipated_j > 1e-12;
        if yielded {
            *bend = next;
        } else {
            dissipated_j = 0.;
            hardening_j = previous_j;
        }
        let residual_m = bend.offset_m(self, at_m);
        Ok(Response {
            first_reaction_n: force_n * ((l - at_m) / l),
            second_reaction_n: force_n * (at_m / l),
            moment_nm,
            stress_pa,
            yield_ratio: stress_pa.abs() / self.yield_pa,
            yielded,
            elastic_m,
            deflection_m: elastic_m + residual_m,
            residual_m,
            residual_angle_rad: bend.slope_rad(self, 0.) - bend.slope_rad(self, l),
            elastic_j: force_n * elastic_m * 0.5,
            hardening_j,
            hardening_change_j: hardening_j - previous_j,
            dissipated_j,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, PartialEq)]
struct Knot {
    x: f64, // station (m)
    k: f64, // signed residual curvature (1/m)
}
impl Knot {
    fn interpolate(self, b: Self, t: f64) -> Self {
        Self {
            x: self.x + t * (b.x - self.x),
            k: self.k + t * (b.k - self.k),
        }
    }
}

/// Residual curvature is a continuous piecewise-linear function with zero
/// endpoint values. Retain its corners only. Reject excess history rather
/// than silently dropping any deformation from an earlier impact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bend {
    points: [Knot; 16],
    len: usize,
}

impl Serialize for Bend {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        self.points[..self.len].serialize(s)
    }
}

impl Bend {
    fn push(&mut self, p: Knot) -> Result<(), Invalid> {
        let last = self.len;
        if last >= 2 {
            let (a, b) = (self.points[last - 2], self.points[last - 1]);
            // Coalesce collinear pieces, including whole elastic regions.
            if ((b.k - a.k) * (p.x - a.x) - (p.k - a.k) * (b.x - a.x)).abs() < 1e-13 {
                self.len -= 1;
            }
        }
        if self.len == self.points.len() {
            return Err(Invalid::HistoryCapacity);
        }
        self.points[self.len] = p;
        self.len += 1;
        Ok(())
    }

    fn segments(&self, l: f64, split: f64) -> impl Iterator<Item = (Knot, Knot)> + '_ {
        let mut a = Knot::default();
        self.points[..self.len]
            .iter()
            .copied()
            .chain([Knot { x: l, k: 0. }])
            .filter(move |b| b.x <= l)
            .flat_map(move |b| {
                let start = a;
                a = b;
                let mid = if start.x < split && split < b.x {
                    start.interpolate(b, (split - start.x) / (b.x - start.x))
                } else {
                    b
                };
                [(start, mid), (mid, b)]
            })
            .filter(|(a, b)| a.x < b.x)
    }

    // Integrate the residual curvature against the unit load influence
    // function and its derivative, exactly on each linear interval.
    fn shape(&self, beam: &Beam, x: f64) -> (f64, f64) {
        if self.len == 0 {
            return (0., 0.);
        }
        let l = beam.span_m;
        let mut left = 0.;
        let mut right = 0.;
        for (a, b) in self.segments(l, x) {
            let dx = b.x - a.x;
            if (a.x + b.x) * 0.5 < x {
                left += dx * ((2. * a.x + b.x) * a.k + (a.x + 2. * b.x) * b.k) / 6.;
            } else {
                right +=
                    dx * ((3. * l - 2. * a.x - b.x) * a.k + (3. * l - a.x - 2. * b.x) * b.k) / 6.;
            }
        }
        (((l - x) * left + x * right) / l, (right - left) / l)
    }
    pub fn offset_m(&self, beam: &Beam, x: f64) -> f64 {
        self.shape(beam, x).0
    }
    pub fn slope_rad(&self, beam: &Beam, x: f64) -> f64 {
        self.shape(beam, x).1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use MaterialId::{Aluminum6061T6 as Al, Steel};

    // B05 acceptance thresholds fixed before running the bench. Relative
    // error <= 1e-4 for centred displacement at 128 cells. At each doubling
    // the expected second-order midpoint convergence reduces error by 4.
    // Off-grid load and probe kinks may miss cell boundaries (5e-4).
    const CENTER_TOL: f64 = 1e-4;
    const OFF_CENTER_TOL: f64 = 5e-4;
    const ENERGY_TOL: f64 = 1e-5; // relative, 512 force increments

    #[test]
    fn centered_tube_bench_matches_statics_and_converges() {
        let force = 2000.;
        for material in [Al, Steel] {
            let mut deflection = f64::INFINITY;
            for (t, area) in [(0.003, 444.), (0.005, 700.)] {
                let beam = Beam::rail(material, t).unwrap();
                assert!((beam.area_m2 * 1e6 - area).abs() < 1e-9);
                let l = beam.span_m;
                let mut bend = Bend::default();
                let r = beam.load(&mut bend, l / 2., force).unwrap();
                let exact = force * l.powi(3) / (48. * beam.young_pa * beam.second_moment_m4);
                assert_eq!(r.moment_nm, 700.);
                assert_eq!(r.first_reaction_n, 1000.);
                assert_eq!(r.second_reaction_n, 1000.);
                assert!((r.stress_pa - 700. / beam.section_modulus_m3).abs() < 1e-6);
                assert!((r.deflection_m / exact - 1.).abs() < 1e-12);
                assert!(r.deflection_m < deflection);
                deflection = r.deflection_m;
                let mut previous = None;
                for cells in [8, 16, 32, 64, 128] {
                    let numerical = beam.numerical_m(l / 2., force, l / 2., cells).unwrap();
                    let error = (numerical / exact - 1.).abs();
                    if let Some(old) = previous {
                        assert!((3.95..4.05).contains(&(old / error)));
                    }
                    previous = Some(error);
                }
                assert!(previous.unwrap() < CENTER_TOL);
                assert_eq!(r.dissipated_j, 0.);
                assert!(!r.yielded);
                let unloaded = beam.load(&mut bend, 0.7, 0.).unwrap();
                assert_eq!(unloaded.deflection_m, 0.);
                assert_eq!(bend, Bend::default());
            }
        }
    }

    #[test]
    fn asymmetric_reactions_balance_and_probe_obeys_reciprocity() {
        let beam = Beam::rail(Al, 0.003).unwrap();
        let (a, x, force) = (0.173, 0.58, 5500.);
        let r = beam.load(&mut Bend::default(), a, force).unwrap();
        assert!((r.first_reaction_n + r.second_reaction_n - force).abs() < 1e-10);
        assert!((r.second_reaction_n * beam.span_m - force * a).abs() < 1e-10);
        assert!((r.first_reaction_n * a - r.moment_nm).abs() < 1e-10);
        let u = beam.elastic_m(a, force, x);
        assert_eq!(u, beam.elastic_m(x, force, a));
        assert!((beam.numerical_m(a, force, x, 128).unwrap() / u - 1.).abs() < OFF_CENTER_TOL);
        let end = beam.load(&mut Bend::default(), 0., force).unwrap();
        assert_eq!(end.first_reaction_n, force);
        assert_eq!((end.moment_nm, end.deflection_m), (0., 0.));
    }

    #[test]
    fn permanent_bend_survives_unload_and_reverses_without_ratchet() {
        for material in [Al, Steel] {
            let beam = Beam::rail(material, 0.003).unwrap();
            let force = 4400.;
            let a = 0.7;
            let mut bend = Bend::default();
            let r = beam.load(&mut bend, a, force).unwrap();
            assert!(r.yielded && r.residual_m > 0. && r.dissipated_j > 0.);
            // The curvature diagram is a triangle of base L(1−1/ratio).
            let width = beam.span_m * (1. - 1. / r.yield_ratio);
            let height =
                (r.moment_nm - beam.yield_pa * beam.section_modulus_m3) / (0.4 * beam.ei());
            assert!((r.residual_angle_rad - 0.5 * width * height).abs() < 1e-12);
            assert_eq!(bend.offset_m(&beam, 0.), 0.);
            assert_eq!(bend.offset_m(&beam, beam.span_m), 0.);
            assert!(bend.slope_rad(&beam, a).abs() < 1e-12);
            let history = bend;
            for f in [0., 100., force, 0.] {
                let again = beam.load(&mut bend, a, f).unwrap();
                assert_eq!(bend, history);
                assert!(!again.yielded);
                assert_eq!(again.residual_m, r.residual_m);
                assert_eq!(again.dissipated_j, 0.);
            }
            let reversed = beam.load(&mut bend, a, -force).unwrap();
            assert!(reversed.yielded && reversed.dissipated_j > 0.);
            assert!((reversed.residual_m + r.residual_m).abs() < 1e-12);
            let control = Beam::rail(material, 0.005)
                .unwrap()
                .load(&mut Bend::default(), a, force)
                .unwrap();
            assert!(!control.yielded && control.residual_m == 0.);
        }
    }

    #[test]
    fn flex_plastic_work_and_dissipation_close_the_load_cycle() {
        let beam = Beam::rail(Al, 0.003).unwrap();
        let mut bend = Bend::default();
        let mut work = 0.;
        let mut dissipated = 0.;
        let mut stored = 0.;
        let a = 0.16;
        let mut last = beam.load(&mut bend, a, 0.).unwrap();
        let df = 11_000. / 512.;
        for i in 1..=512 {
            let r = beam.load(&mut bend, a, i as f64 * df).unwrap();
            work += (i as f64 - 0.5) * df * (r.deflection_m - last.deflection_m);
            dissipated += r.dissipated_j;
            stored += r.hardening_change_j;
            last = r;
        }
        let unloaded = beam.load(&mut bend, a, 0.).unwrap();
        assert_eq!(unloaded.deflection_m, last.residual_m);
        assert!(dissipated > 0.);
        assert!((stored - unloaded.hardening_j).abs() < 1e-10);
        let remaining = work - last.elastic_j;
        assert!(((remaining - unloaded.hardening_j - dissipated) / work).abs() < ENERGY_TOL);
    }

    #[test]
    fn unsupported_cases_leave_history_intact() {
        assert_eq!(
            Beam::rail(MaterialId::Pine, 0.003).unwrap_err(),
            Invalid::UnsupportedMaterial
        );
        for t in [0., 0.020, 0.030, f64::NAN] {
            assert_eq!(Beam::rail(Al, t).unwrap_err(), Invalid::Dimensions);
        }
        assert_eq!(
            Beam::rail(Al, 0.001).unwrap_err(),
            Invalid::LocalBucklingRisk
        );
        let beam = Beam::rail(Al, 0.003).unwrap();
        assert_eq!(
            beam.check_axial(beam.euler_limit_n()).unwrap_err(),
            Invalid::EulerBucklingRisk
        );
        let mut bend = Bend::default();
        beam.load(&mut bend, 0.7, 4300.).unwrap();
        let saved = bend;
        for (x, f) in [(0.7, f64::NAN), (0.7, 10_000.), (-0.1, 30.), (1.5, 30.)] {
            assert!(beam.load(&mut bend, x, f).is_err());
            assert_eq!(bend, saved);
        }
        assert!(beam.numerical_m(0.7, 300., 0.7, 0).is_err());
    }
}
