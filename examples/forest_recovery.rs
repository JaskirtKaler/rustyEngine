//! Run a single recovery choice or the complete set of controlled comparisons.
use rusty_engine::mission::{Choice, Trial};
use serde_json::{Value, json};

fn matrix() -> Result<Value, String> {
    use Trial::*;
    let mut runs = json!({});
    for (name, trial, choice) in [
        ("clean", Clean, Choice::Continue),
        ("undamaged", Undamaged, Choice::Continue),
        ("rigid_leaking", RigidLeaking, Choice::Continue),
        ("fresh", Fresh, Choice::Continue),
        ("sea", Sea, Choice::Continue),
        ("aged_fresh", AgedFresh, Choice::Continue),
        ("aged_sea", AgedSea, Choice::Continue),
        ("reroute", Fresh, Choice::Reroute),
        ("stop", Fresh, Choice::Stop),
    ] {
        runs[name] = trial.run(|_| choice)?;
    }
    // Never present different approaches as a controlled fluid comparison.
    let reference = &runs["fresh"]["mission"]["state"]["approach_sha256"];
    if !reference.is_string()
        || ["sea", "aged_fresh", "aged_sea"]
            .iter()
            .any(|name| runs[*name]["mission"]["state"]["approach_sha256"] != *reference)
    {
        return Err("Pre-crossing state differs between fluid trials".into());
    }
    for (immediate, aged) in [("fresh", "aged_fresh"), ("sea", "aged_sea")] {
        let start = &runs[immediate]["mission"]["state"]["before_hold"];
        let repeat = &runs[aged]["mission"]["state"];
        if start.is_null() || start != &repeat["before_hold"] || repeat["aged_s"] != 3600 {
            return Err(format!("Unmatched {immediate} aging trial"));
        }
    }
    Ok(runs)
}

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let name = args.next();
    if args.next().is_some() {
        return Err("usage: forest_recovery [matrix|continue|reroute|stop]".into());
    }
    let result = match name.as_deref() {
        None | Some("matrix") => matrix()?,
        Some(choice) => {
            let choice = choice.parse::<Choice>()?;
            Trial::Fresh.run(|_| choice)?
        }
    };
    println!(
        "{}",
        serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
    );
    Ok(())
}

#[test]
fn controls_match_and_saltwater_disables_only_the_left_drive() {
    let runs = matrix().unwrap();
    let state = |k: &str| &runs[k]["mission"]["state"];
    for k in [
        "clean",
        "undamaged",
        "rigid_leaking",
        "fresh",
        "aged_fresh",
        "reroute",
    ] {
        assert_eq!(state(k)["reached"], true, "{k}");
        assert_eq!(state(k)["extra_damage"], 0);
        assert_eq!(state(k)["timeline"]["missing_ticks"], json!([0, 0, 0]));
    }
    for k in ["clean", "undamaged"] {
        assert_eq!(state(k)["initial"], state(k)["alignment"]);
        assert_eq!(state(k)["latest"]["retained_l"], 0.);
    }
    assert_eq!(
        state("rigid_leaking")["initial"],
        state("rigid_leaking")["alignment"]
    );
    assert!(
        state("rigid_leaking")["latest"]["retained_l"]
            .as_f64()
            .unwrap()
            > 0.
    );
    assert_ne!(state("fresh")["alignment"], state("fresh")["initial"]);
    assert_eq!(state("stop")["alignment"], state("fresh")["alignment"]);
    assert_eq!(state("stop")["decision"], state("reroute")["decision"]);
    assert_ne!(
        state("reroute")["approach_sha256"],
        state("fresh")["approach_sha256"]
    );
    for k in ["sea", "aged_sea"] {
        assert_eq!(state(k)["reached"], false);
        assert_eq!(state(k)["tick"], rusty_engine::agent::TIME_LIMIT);
        assert_eq!(state(k)["extra_damage"], 1);
        assert_eq!(state(k)["latest"]["drive_online"], json!([false, true]));
        assert!(state(k)["timeline"]["missing_ticks"][0].as_u64().unwrap() > 0);
    }
    assert!(
        state("aged_sea")["timeline"]["missing_ticks"][0]
            .as_u64()
            .unwrap()
            < state("sea")["timeline"]["missing_ticks"][0]
                .as_u64()
                .unwrap()
    );
    assert_eq!(state("aged_sea")["after_hold"]["retained_l"], 0.);
    assert!(
        state("aged_sea")["after_hold"]["housing_exposure"]
            .as_f64()
            .unwrap()
            > state("aged_sea")["before_hold"]["housing_exposure"]
                .as_f64()
                .unwrap()
    );
}
