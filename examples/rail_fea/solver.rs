//! Static Euler–Bernoulli bending on a uniform mesh. Displacement is C¹
//! piecewise quadratic. The unknowns are the slopes at the element nodes.
//! Positive deflection follows the load axis. The outer fibre on that side
//! is in tension for positive sagging. Both end rotations are free.
use serde::Serialize;

#[derive(Debug, Serialize)]
pub struct Solution {
    pub first_reaction_n: f64,
    pub second_reaction_n: f64,
    pub energy_j: f64,
    pub deflection_m: Vec<f64>,
    pub strain: Vec<f64>,
}

// Integral of each linear slope basis function up to station u (in cells).
// This maps nodal slopes to deflection measured from the left support.
// Its transpose maps a point force to the work-equivalent nodal moments,
// including when the load is strictly inside an element.
fn weights(n: usize, h: f64, u: f64) -> Vec<f64> {
    let mut b = vec![0.; n + 1];
    for i in 0..n {
        let t = (u - i as f64).clamp(0., 1.);
        b[i] += h * t * (1. - 0.5 * t);
        b[i + 1] += h * t * (0.5 * t);
    }
    b
}

pub fn solve(
    span_m: f64,
    outer_m: f64,
    ei_nm2: f64,
    at_m: f64,
    force_n: f64,
    elements: usize,
    stations_m: &[f64],
) -> Result<Solution, String> {
    let n = elements;
    if !(2..=4096).contains(&n)
        || !span_m.is_finite()
        || !(0. < outer_m && outer_m < span_m)
        || !(ei_nm2.is_finite() && ei_nm2 > 0.)
    {
        return Err("Invalid span, section, bending stiffness or mesh size".into());
    }
    if !force_n.is_finite()
        || !(0.0..=span_m).contains(&at_m)
        || stations_m.is_empty()
        || stations_m.iter().any(|x| !(0.0..=span_m).contains(x))
    {
        return Err("Invalid force, load position or measurement station".into());
    }
    let h = span_m / n as f64;
    let k = ei_nm2 / h;
    if !k.is_finite() {
        return Err("Element stiffness overflow".into());
    }
    let b = weights(n, h, at_m / span_m * n as f64);
    let c = weights(n, h, n as f64);
    // K θ + R_right c = P b, cᵀ θ = 0. The second equation constrains the
    // roller's displacement relative to the pin. Constant θ is the free
    // rotation mode of K. Projecting onto it gives the roller multiplier.
    // Taking the roller as origin replaces b by c − b for the pin.
    let length = c.iter().sum::<f64>();
    let first_reaction_n =
        force_n * (c.iter().zip(&b).map(|(ci, bi)| ci - bi).sum::<f64>() / length);
    let second_reaction_n = force_n * (b.iter().sum::<f64>() / length);

    // Each element contributes EI/h * [[1, -1], [-1, 1]]. Adding equations
    // 0..=i cancels interior terms, leaving k (θ_i − θ_{i+1}). Solve this
    // tridiagonal system up to a constant, then impose the roller constraint.
    let mut slope = vec![0.; n + 1];
    let mut sum = 0.;
    for i in 0..n {
        sum += force_n * b[i] - second_reaction_n * c[i];
        slope[i + 1] = slope[i] - sum / k;
    }
    let shift = c.iter().zip(&slope).map(|(ci, v)| ci * v).sum::<f64>() / length;
    for v in &mut slope {
        *v -= shift;
    }

    let mut w = vec![0.; n + 1];
    let mut element_strain = Vec::with_capacity(n);
    let mut energy_j = 0.;
    for i in 0..n {
        w[i + 1] = w[i] + 0.5 * h * (slope[i] + slope[i + 1]);
        let change = slope[i + 1] - slope[i];
        element_strain.push(-0.5 * outer_m * (change / h));
        energy_j += 0.5 * k * change * change;
    }

    let mut deflection_m = Vec::with_capacity(stations_m.len());
    let mut strain = Vec::with_capacity(stations_m.len());
    for &x in stations_m {
        let u = x / span_m * n as f64;
        let i = (u as usize).min(n - 1);
        let t = u - i as f64;
        let v = slope[i] + 0.5 * t * (slope[i + 1] - slope[i]);
        deflection_m.push(w[i] + h * t * v);
        // The FE curvature is constant per element. Average the two traces
        // at an interior node. Both supports have prescribed zero moment.
        let j = u.round() as usize;
        let recovered = if (u - j as f64).abs() > 8. * f64::EPSILON * n as f64 {
            element_strain[i]
        } else if j == 0 || j == n {
            0.
        } else {
            0.5 * (element_strain[j - 1] + element_strain[j])
        };
        strain.push(recovered);
    }
    if !energy_j.is_finite()
        || !first_reaction_n.is_finite()
        || !second_reaction_n.is_finite()
        || deflection_m.iter().chain(&strain).any(|x| !x.is_finite())
    {
        return Err("Nonfinite rail solution".into());
    }
    Ok(Solution {
        first_reaction_n,
        second_reaction_n,
        energy_j,
        deflection_m,
        strain,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: f64 = 1.4;
    const D: f64 = 0.04;
    const EI: f64 = 69e9 * (0.04 * 0.04 * 0.04 * 0.04 - 0.034 * 0.034 * 0.034 * 0.034) / 12.;

    #[test]
    fn midpoint_errors_have_second_and_first_order_convergence() {
        let p = 2000.;
        let displacement = p * L.powi(3) / (48. * EI);
        let strain = p * L * D / (8. * EI);
        for n in [8, 16, 32, 64, 128, 256] {
            let s = solve(L, D, EI, L / 2., p, n, &[0., L / 2., L]).unwrap();
            assert!(s.deflection_m[0].abs() < 1e-12 && s.deflection_m[2].abs() < 1e-12);
            let du = 1. - s.deflection_m[1] / displacement;
            let de = 1. - s.strain[1] / strain;
            assert!((du * (n * n) as f64 - 1.).abs() < 1e-7);
            assert!((de * n as f64 - 1.).abs() < 1e-7);
        }
    }

    #[test]
    fn off_mesh_load_balances_force_moment_energy_and_virtual_work() {
        let (a, x, p) = (0.173, 0.58, 5500.);
        for n in [8, 19, 256] {
            let s = solve(L, D, EI, a, p, n, &[a, x]).unwrap();
            assert!((s.first_reaction_n + s.second_reaction_n - p).abs() < 1e-9);
            assert!((s.second_reaction_n * L - p * a).abs() < 1e-9);
            assert!((s.energy_j - 0.5 * p * s.deflection_m[0]).abs() < 1e-9);
            let other = solve(L, D, EI, x, p, n, &[a]).unwrap();
            assert!((other.deflection_m[0] - s.deflection_m[1]).abs() < 1e-12);
            if n == 256 {
                let moment = p * a * (L - x) / L;
                let exact = moment * (L * L - a * a - (L - x).powi(2)) / (6. * EI);
                assert!((s.deflection_m[1] / exact - 1.).abs() < 1e-4);
                assert!((s.strain[1] / (moment * D / (2. * EI)) - 1.).abs() < 1e-2);
            }
        }
    }

    #[test]
    fn load_reversal_and_stiffness_scaling() {
        let run = |ei, p| solve(L, D, ei, 0.16, p, 32, &[0.16, 0.7]).unwrap();
        let a = run(EI, 500.);
        let b = run(2. * EI, -500.);
        for i in 0..2 {
            assert_eq!(a.deflection_m[i], -2. * b.deflection_m[i]);
            assert_eq!(a.strain[i], -2. * b.strain[i]);
        }
        assert_eq!(a.energy_j, 2. * b.energy_j);
        assert_eq!(a.first_reaction_n, -b.first_reaction_n);
        assert_eq!(a.second_reaction_n, -b.second_reaction_n);
    }

    #[test]
    fn zero_force_or_force_at_either_support_produces_no_bending() {
        for (at, p) in [(0., 2000.), (L, 2000.), (0.7, 0.)] {
            let s = solve(L, D, EI, at, p, 16, &[0., 0.7, L]).unwrap();
            assert_eq!(s.deflection_m, [0.; 3]);
            assert_eq!(s.strain, [0.; 3]);
            assert_eq!(s.energy_j, 0.);
        }
    }

    #[test]
    fn reject_invalid_inputs_before_assembly() {
        for n in [0, 1, 4097, usize::MAX] {
            assert!(solve(L, D, EI, 0.7, 2000., n, &[0.7]).is_err());
        }
        for x in [f64::NAN, f64::INFINITY, -0.1, L + 0.1] {
            assert!(solve(L, D, EI, x, 2000., 8, &[0.7]).is_err());
            assert!(solve(L, D, EI, 0.7, 2000., 8, &[x]).is_err());
        }
        assert!(solve(L, D, EI, 0.7, 2000., 8, &[]).is_err());
        assert!(solve(L, D, EI, 0.7, f64::NAN, 8, &[0.7]).is_err());
        assert!(solve(L, D, 0., 0.7, 2000., 8, &[0.7]).is_err());
        assert!(solve(L, D, f64::MAX, 0.7, 2000., 8, &[0.7]).is_err());
        assert!(solve(L, f64::NAN, EI, 0.7, 2000., 8, &[0.7]).is_err());
    }
}
