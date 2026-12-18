//! V09 offline analysis of the B05 left frame rail. Run from the project root.
//! Only this example links the numerical solver. Nothing is installed into the
//! viewer, physics loop or agent observation profile.
#[path = "rail_fea/analysis.rs"]
mod analysis;
#[path = "rail_fea/case.rs"]
mod case;
#[path = "rail_fea/solver.rs"]
mod solver;

use rusty_engine::files;
use serde_json::Value;
use std::path::Path;

const HELP: &str =
    "rail_fea export CASE.json | solve CASE.json RESULT.json | verify CASE.json RESULT.json";

fn save(path: &Path, bytes: &[u8]) -> Result<(), String> {
    files::write(path, bytes, false).map_err(|e| format!("{}: {e}", files::label(path)))
}

// No curve import exists. Check the complete result including solver version,
// all readings, rejections and input identity before accepting a comparison.
fn verify(expected: &Value, bytes: &[u8]) -> Result<(), String> {
    let received: Value = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
    if received != *expected {
        return Err("incompatible or altered V09 result".into());
    }
    Ok(())
}

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    match args.as_slice() {
        [op, path] if op == "export" => {
            let case = case::export()?;
            save(Path::new(path), &case.bytes()?)?;
            println!(
                "Exported {} solver intervals. Case SHA-256 {}",
                case.payload.history.len(),
                case.sha256
            );
        }
        [op, input, output] if op == "solve" || op == "verify" => {
            let case = case::decode(&files::read_report(Path::new(input))?)?;
            let report = analysis::compare(&case)?;
            if op == "solve" {
                let mut data = serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?;
                data.push(b'\n');
                save(Path::new(output), &data)?;
                println!(
                    "V09 static rail comparison complete. Transient impact prediction excluded."
                );
            } else {
                verify(&report, &files::read_report(Path::new(output))?)?;
                if case::export()?.sha256 != case.sha256 {
                    return Err("case does not match a fresh MK1 replay".into());
                }
                println!("Matched the MK1 forest replay and all V09 results. No curve imported.");
            }
        }
        [help] if help == "--help" || help == "-h" => println!("{HELP}"),
        _ => return Err(HELP.into()),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn rollover_replays_exactly_and_only_static_loads_are_solved() {
        let data = case::export().unwrap().bytes().unwrap();
        assert_eq!(data, case::export().unwrap().bytes().unwrap());
        let c = case::decode(&data).unwrap();
        let result = analysis::compare(&c).unwrap();
        let onset = &result["forest"]["onsets"][0];
        assert_eq!(onset["tick"], 76);
        assert_eq!(onset["substep"], 2);
        assert_eq!(onset["sample_count"], 1);
        assert_eq!(result["forest"]["status"], "transient_rejected");
        assert!(result["forest"]["transient_peak_force_n"].is_null());
        assert!(result["physical_measurements"].is_null() && result["reduced_curve"].is_null());
        assert!(result["rejected_static"]["yield_ratio"].as_f64().unwrap() > 1.);
        let cases = result["static_cases"].as_array().unwrap();
        assert_eq!(cases.len(), 4);
        for c in cases {
            assert_eq!(c["refinement"].as_array().unwrap().len(), 6);
            assert_eq!(c["refinement"][5]["elements"], 256);
            assert_eq!(c["b05"]["response"]["yielded"], false);
        }
        verify(&result, &serde_json::to_vec_pretty(&result).unwrap()).unwrap();
        for key in [
            "/case_sha256",
            "/format",
            "/solver/id",
            "/static_cases/1/refinement/5/strain/0",
            "/reduced_curve",
            "/forest/transient_peak_force_n",
        ] {
            let mut other = result.clone();
            *other.pointer_mut(key).unwrap() = json!(123);
            assert!(
                verify(&result, &serde_json::to_vec(&other).unwrap()).is_err(),
                "{key}"
            );
        }
    }

    #[test]
    fn bad_units_load_history_and_even_rehashed_incompatible_models_fail() {
        let mut c = case::export().unwrap();
        let model = c.payload.manifest.clone();
        for key in [
            "/units/length",
            "/frame/axis",
            "/frame/beam/wall_m",
            "/replay/rig_sha256",
            "/solver/elements/0",
            "/format",
        ] {
            *c.payload.manifest.pointer_mut(key).unwrap() = json!("invalid");
            c.sha256 = c.payload.digest().unwrap();
            assert!(case::decode(&c.bytes().unwrap()).is_err(), "{key}");
            c.payload.manifest = model.clone();
        }
        c.sha256 = c.payload.digest().unwrap();
        c.payload.b05["frame"]["first_yield"]["at_m"] = json!(0.45);
        c.sha256 = c.payload.digest().unwrap();
        assert!(analysis::compare(&c).is_err());
        c.payload.b05["frame"]["first_yield"]["at_m"] = json!(0.16);
        c.sha256 = c.payload.digest().unwrap();
        c.payload.history[151].wheel_normal_ns[0] = 0.;
        assert!(case::decode(&c.bytes().unwrap()).is_err());
        assert!(analysis::compare(&c).is_err());
        c.payload.history.remove(151);
        c.sha256 = c.payload.digest().unwrap();
        assert!(case::decode(&c.bytes().unwrap()).is_err());
    }
}
