//! Compare an independent finite element discretization with the analytical
//! B05 section under controlled, static point loads. No impact is a bench load.
use super::{
    case::{self, Package, Payload},
    solver,
};
use bevy::prelude::{Quat, Vec3, Vec3Swizzles};
use rusty_engine::{frame::beam::Bend, sim_state::HZ};
use serde_json::{Value, json};

const MESHES: [usize; 6] = [8, 16, 32, 64, 128, 256];
const DEFLECTION_RTOL: f64 = 1e-4;
const STRAIN_RTOL: f64 = 1e-2;
const BALANCE_RTOL: f64 = 1e-10;
const PROBE: f64 = 0.58;
const CENTER: f64 = 0.70;
const BENCH_N: f64 = 2000.;
const OVERLOAD_N: f64 = 4400.;
const HOLDOUT: [f64; 2] = [0.173, 5500.];

pub fn settings() -> Value {
    json!({
        "id":"V09-static-quadratic-v1","element":"C1 quadratic Euler-Bernoulli displacement, linear rotation",
        "mesh":"uniform, no load snapping","elements":MESHES,"precision":"f64",
        "point_load":"integrated slope basis, exact virtual work",
        "solve":"direct tridiagonal elimination, constrain roller displacement",
        "strain":"longitudinal at +Y outer face. Mean adjacent curvature at interior nodes",
        "stations":["load_point","probe_580mm","midspan"],"probe_m":PROBE,
        "reference":"B05 fresh 3 mm tube, force controlled, no self-weight or prior bend",
        "loads":{"center_m":CENTER,"elastic_n":BENCH_N,"overload_n":OVERLOAD_N,
            "held_out_m":HOLDOUT[0],"held_out_n":HOLDOUT[1],"unloaded_n":0.,
            "forest_lug":"repeat elastic_n on a fresh tube at the first yielded station"},
        "relative_limits":{"finest_displacement":DEFLECTION_RTOL,"finest_strain":STRAIN_RTOL,"equilibrium_and_work":BALANCE_RTOL},
        "exclusions":["impact peaks","plasticity","torsion","local buckling","shear deformation","joint compliance","curve import"]
    })
}

fn relative(v: f64, reference: f64) -> f64 {
    if reference == 0. {
        v.abs()
    } else {
        ((v - reference) / reference).abs()
    }
}

fn bench(id: &str, at: f64, force: f64) -> Result<Value, String> {
    let b = case::rail();
    let l = b.span_m;
    let response = b
        .load(&mut Bend::default(), at, force)
        .map_err(|e| e.to_string())?;
    if response.yield_ratio >= 1. {
        return Err(format!(
            "{id}: elastic demand reaches or exceeds the B05 yield limit"
        ));
    }
    let stations = [at, PROBE, CENTER];
    let exact = stations.map(|x| b.elastic_m(at, force, x));
    let strain = stations.map(|x| {
        let moment = if x <= at {
            response.first_reaction_n * x
        } else {
            response.second_reaction_n * (l - x)
        };
        moment / (b.young_pa * b.section_modulus_m3)
    });
    let mut rows = Vec::new();
    for n in MESHES {
        let fe = solver::solve(
            l,
            b.outer_m,
            b.young_pa * b.second_moment_m4,
            at,
            force,
            n,
            &[at, PROBE, CENTER, 0., l],
        )?;
        let residual_n = fe.first_reaction_n + fe.second_reaction_n - force;
        let residual_nm = fe.second_reaction_n * l - force * at;
        let work_j = force * fe.deflection_m[0] * 0.5;
        let support_m = fe.deflection_m[3].abs().max(fe.deflection_m[4].abs());
        let scale = force.abs().max(1.);
        if residual_n.abs() > BALANCE_RTOL * scale
            || residual_nm.abs() > BALANCE_RTOL * scale * l
            || support_m > 1e-12
            || (fe.energy_j - work_j).abs() > BALANCE_RTOL * work_j.abs().max(1.)
        {
            return Err(format!(
                "{id}: equilibrium, support or work check failed at {n} elements"
            ));
        }
        let dw = [0, 1, 2].map(|i| relative(fe.deflection_m[i], exact[i]));
        let de = [0, 1, 2].map(|i| relative(fe.strain[i], strain[i]));
        if force == 0.
            && (fe.deflection_m.iter().chain(&fe.strain).any(|v| *v != 0.) || fe.energy_j != 0.)
        {
            return Err("nonzero displacement, strain or energy at zero load".into());
        }
        if n == MESHES[MESHES.len() - 1]
            && (dw.iter().any(|v| *v > DEFLECTION_RTOL) || de.iter().any(|v| *v > STRAIN_RTOL))
        {
            return Err(format!("{id}: mesh tolerance exceeded"));
        }
        rows.push(json!({"elements":n,"first_reaction_n":fe.first_reaction_n,"second_reaction_n":fe.second_reaction_n,
            "force_residual_n":residual_n,"moment_residual_nm":residual_nm,"max_support_m":support_m,
            "energy_j":fe.energy_j,"work_residual_j":fe.energy_j-work_j,
            "deflection_m":&fe.deflection_m[..3],"strain":&fe.strain[..3],
            "deflection_relative_error":dw,"strain_relative_error":de}));
    }
    Ok(
        json!({"id":id,"at_m":at,"force_n":force,"stations_m":stations,"b05":{"response":response,
        "deflection_m":exact,"strain":strain},"refinement":rows}),
    )
}

// This fixture has one terrain surface per wheel at each onset. Match each
// B05 record to its actual substeps, without apportioning an aggregate impulse.
fn forest(p: &Payload) -> Result<Value, String> {
    let b = &p.b05;
    let events = b["events"].as_array().ok_or("missing events")?;
    let records = b["frame"]["records"]
        .as_array()
        .ok_or("missing load paths")?;
    let first = &b["frame"]["first_yield"];
    if events.is_empty()
        || records.len() != events.len()
        || first["side"] != 0
        || first["part"] != "wheel_fl"
        || first["event_id"] != 1
        || first["tick"] != events[0]["tick"]
        || first["part"] != events[0]["part"]
        || first["at_m"] != 0.16
        || first["impulse_ns"] != events[0]["mount_impulse_ns"]
        || first["force_n"].as_f64().is_none()
        || first["force_n"] != records[0]["cross_response"]["first_reaction_n"]
        || records[0]["crossmember"] != "axle_front"
        || records[0]["rails"][0]["yielded"] != true
        || first["yield_pa"] != case::rail().yield_pa
        || first["stress_pa"] != records[0]["rails"][0]["stress_pa"]
        || first["stress_pa"]
            .as_f64()
            .is_none_or(|v| v.abs() <= case::rail().yield_pa)
    {
        return Err("expected intact MK1 rollover with first left rail yield".into());
    }
    let mut onsets = Vec::new();
    for (i, (e, r)) in events.iter().zip(records).enumerate() {
        let id = (i + 1) as u64;
        let tick = e["tick"]
            .as_u64()
            .filter(|t| (1..=case::END).contains(t))
            .ok_or("invalid onset tick")?;
        let pass = e["substep"]
            .as_u64()
            .filter(|s| matches!(s, 1 | 2))
            .ok_or("invalid onset pass")?;
        let slot = ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]
            .iter()
            .position(|s| e["part"] == *s)
            .ok_or("expected wheel impact")?;
        let duration = e["interval_s"].as_f64().ok_or("missing interval")?;
        let count = duration * f64::from(2 * HZ);
        if (count - count.round()).abs() > 1e-6
            || !(1..=3 - pass).contains(&(count.round() as u64))
            || (id == 1 && count.round() != 1.)
            || e["id"] != id
            || r["event_id"] != id
            || r["tick"] != tick
            || r["part"] != e["part"]
            || e["other"] != "terrain"
            || !r["rejection"].is_null()
        {
            return Err("incompatible event, duration or load path".into());
        }
        let start = (2 * (tick - 1) + pass - 1) as usize;
        let slice = &p.history[start..start + count.round() as usize];
        let hinge = slice.iter().map(|s| s.wheel_normal_ns[slot]).sum::<f32>();
        let contact = slice.iter().map(|s| s.contact_ns[1 + slot]).sum::<f32>();
        if e["mount_impulse_ns"] != f64::from(hinge)
            || r["transferred_ns"] != f64::from(hinge)
            || (e["normal_impulse_ns"].as_f64().ok_or("missing contact")? - f64::from(contact))
                .abs()
                > 1e-4
        {
            return Err(format!("event {id} disagrees with substeps"));
        }
        onsets.push(json!({"event_id":id,"part":e["part"],"tick":tick,"substep":pass,"sample_count":slice.len(),
            "mount_impulse_ns":hinge,"contact_impulse_ns":contact,"b05_left_equivalent_n":r["cross_response"]["first_reaction_n"]}));
    }
    let start = &p.poses[case::REST as usize - 1];
    let end = &p.poses[case::END as usize - 1];
    let heading = (Quat::from_array(start.rotation_xyzw) * Vec3::NEG_Z)
        .xz()
        .try_normalize()
        .ok_or("undefined horizontal drive direction")?;
    let delta = Vec3::from_array(end.position_m) - Vec3::from_array(start.position_m);
    Ok(
        json!({"onsets":onsets,"first_yield_b05":first,"forward_progress_m":delta.xz().dot(heading),
        "status":"transient_rejected","transient_peak_force_n":null,
        "reason":"The first onset occupies one 240 Hz interval. The contact waveform, material rate law and joint dynamics are unresolved. B05 uses an assumed pulse and exceeds yield."}),
    )
}

pub fn compare(case: &Package) -> Result<Value, String> {
    let replay = forest(&case.payload)?;
    let lug = replay["first_yield_b05"]["at_m"]
        .as_f64()
        .ok_or("missing station")?;
    let overload = case::rail()
        .load(&mut Bend::default(), CENTER, OVERLOAD_N)
        .map_err(|e| e.to_string())?;
    if overload.yield_ratio <= 1. {
        return Err("overload control did not exceed yield".into());
    }
    Ok(json!({
        "format":"V09-result-v1","case_sha256":case.sha256,
        "classification":"model comparison only","physical_measurements":null,
        "physical_uncertainty":null,"reduced_curve":null,"solver":settings(),
        "static_cases":[bench("unloaded",CENTER,0.)?,bench("center",CENTER,BENCH_N)?,
            bench("held_out",HOLDOUT[0],HOLDOUT[1])?,bench("front_lug_static",lug,BENCH_N)?],
        "rejected_static":{"force_n":OVERLOAD_N,"at_m":CENTER,"yield_ratio":overload.yield_ratio,
            "reason":"elastic demand exceeds yield. Permanent bending is outside this solver."},
        "forest":replay
    }))
}
