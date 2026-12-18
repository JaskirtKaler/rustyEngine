//! Fit a causal, mirrored steering classifier and evaluate it in paired
//! closed-loop forest runs. Neither the decision index nor the labels are
//! inputs to the deployed policy.
#[path = "train_forest/task.rs"]
mod task;
use rusty_engine::{
    adaptive::{DIM, Decision, Encoder, Features, Mode, Model, Policy},
    files,
    mission::RADIUS_M,
    plugins::robot::DriveInput,
    training_camera::{HEIGHT, WIDTH},
};
use serde::Serialize;
use serde_json::{Value, json};
use std::path::Path;
use task::{Case, Sim, Truth};

const CASES: [Case; 8] = [
    Case::Protected,
    Case::Wet,
    Case::Leak,
    Case::Flood,
    Case::Left,
    Case::Right,
    Case::RecoveryFresh,
    Case::RecoverySea,
];
const FIT: [u64; 4] = [7, 19, 53, 97];
const VALIDATE: u64 = 211;
// Three development regressions followed by three held-out forest seeds.
const TEST: [u64; 6] = [12345, 829, 6011, 49171, 8179, 50501];

#[derive(Clone, Copy)]
struct Sample {
    features: Features,
    side: i8,
}

fn collect(seed: u64, case: Case, cruise: f32) -> Result<Vec<Sample>, String> {
    let mut sim = Sim::new(seed, case)?;
    let mut encoder = Encoder::default();
    let mut data = Vec::new();
    let mut onset = None;
    let mut lost = false;
    loop {
        let t = sim.truth();
        if t.end() {
            break;
        }
        let (rgb, scan) = sim.sensors()?;
        let features = encoder.observe(&rgb, WIDTH, HEIGHT, scan)?;
        let correction = match t.drive {
            [false, true] => 1,
            [true, false] => -1,
            _ => 0,
        };
        // The offline teacher labels only a visible pull after a real drive
        // loss. Never train on the preceding indistinguishable frames.
        if correction != 0 {
            let heading = onset.get_or_insert(t.yaw);
            let drift = (*heading - t.yaw) * f32::from(correction);
            if drift > 10. || !features.visible && drift > 4. {
                break;
            }
            if drift >= 1.25 {
                data.push(Sample {
                    features,
                    side: correction,
                });
            }
        } else {
            data.push(Sample { features, side: 0 });
        }
        let unavailable = features.missing >= 0.75;
        let throttle = if unavailable && lost { 0.85 } else { cruise };
        lost = unavailable;
        sim.step(DriveInput { throttle, turn: 0. });
    }
    Ok(data)
}

// Join in seed order so that floating point reductions are reproducible.
fn parallel<T: Send>(
    jobs: &[u64],
    f: impl Fn(u64) -> Result<T, String> + Sync,
) -> Result<Vec<T>, String> {
    std::thread::scope(|s| {
        let f = &f;
        let handles: Vec<_> = jobs.iter().map(|&j| s.spawn(move || f(j))).collect();
        handles
            .into_iter()
            .map(|h| h.join().map_err(|_| "simulation worker failed")?)
            .collect()
    })
}

fn fit() -> Result<Model, String> {
    let rows: Vec<_> = parallel(&FIT, |seed| {
        let mut data = Vec::new();
        let cruise = match seed {
            7 => 0.95,
            19 => 0.98,
            _ => 1.,
        };
        for case in CASES {
            data.extend(collect(seed, case, cruise)?);
        }
        eprintln!("seed {seed} collected {} observations", data.len());
        Ok(data)
    })?
    .into_iter()
    .flatten()
    .collect();
    let n = rows.iter().filter(|s| s.side != 0).count();
    if n == 0 || n >= rows.len() {
        return Err("Need both intact and impaired training data".into());
    }
    eprintln!("{} observations, {} corrective labels", rows.len(), n);
    // Each frame produces two examples, one for each possible correction.
    // Optimize weighted binary cross entropy with an L2 penalty on slopes.
    let mut model = Model {
        version: 1,
        weights: [0.; DIM],
        threshold: 0.90,
        turn: 0.04,
        camera_throttle: 0.85,
    };
    let mut gradient = [0.; DIM];
    for _ in 0..500 {
        gradient.fill(0.);
        for s in &rows {
            for side in [-1, 1] {
                let sign = f32::from(side);
                let p = model.score(s.features, sign);
                let error = if side == s.side {
                    (p - 1.) / n as f32
                } else {
                    p * 3. / (rows.len() * 2 - n) as f32
                };
                for (g, x) in gradient.iter_mut().zip(s.features.row(sign)) {
                    *g += error * x;
                }
            }
        }
        for (i, (w, g)) in model.weights.iter_mut().zip(gradient).enumerate() {
            *w -= 0.16 * (g + if i == 0 { 0. } else { 0.004 * *w });
        }
    }
    model.validate()
}

#[derive(Serialize, Debug)]
struct Change {
    tick: u64,
    decision: Decision,
}
#[derive(Serialize, Debug)]
struct ResultRow {
    seed: u64,
    case: Case,
    fixed: bool,
    reached: bool,
    stopped: bool,
    end: Truth,
    max_abs_x_m: f32,
    first_fault: Option<u64>,
    first_correction: Option<u64>,
    correct_side: Option<bool>,
    gap_steps: usize,
    changes: Vec<Change>,
}

fn run(seed: u64, case: Case, model: Option<Model>) -> Result<ResultRow, String> {
    let mut sim = Sim::new(seed, case)?;
    let mut policy = model.map(Policy::new).transpose()?;
    let mut changes = Vec::new();
    let mut last = None;
    let mut first_correction = None;
    let mut first_fault = None;
    let mut correct_side = None;
    let mut gap_steps = 0;
    let mut max_abs_x_m = 0f32;
    let mut stopped = false;
    let mut t = sim.truth();
    while !t.end() {
        if t.drive != [true, true] {
            first_fault.get_or_insert(t.latch.unwrap_or(t.tick));
        }
        gap_steps += usize::from(!t.lidar);
        let mut input = DriveInput {
            throttle: 1.,
            turn: 0.,
        };
        if let Some(policy) = policy.as_mut() {
            let (rgb, scan) = sim.sensors()?;
            let d = policy.decide(&rgb, WIDTH, HEIGHT, scan)?;
            if last != Some((d.mode, d.scan_lost)) {
                changes.push(Change {
                    tick: t.tick,
                    decision: d,
                });
                last = Some((d.mode, d.scan_lost));
            }
            if d.turn != 0. && first_correction.is_none() {
                first_correction = Some(t.tick);
                correct_side = Some(matches!(
                    (d.mode, t.drive),
                    (Mode::PullLeft, [false, true]) | (Mode::PullRight, [true, false])
                ));
            }
            if d.stop {
                stopped = true;
                break;
            }
            input = DriveInput {
                throttle: d.throttle,
                turn: d.turn,
            };
        }
        t = sim.step(input);
        max_abs_x_m = max_abs_x_m.max(t.x.abs());
    }
    Ok(ResultRow {
        seed,
        case,
        fixed: model.is_none(),
        reached: t.goal_m <= RADIUS_M,
        stopped,
        end: t,
        max_abs_x_m,
        first_fault,
        first_correction,
        correct_side,
        gap_steps,
        changes,
    })
}

fn evaluate(model: Model, seeds: &[u64]) -> Result<Value, String> {
    let rows: Vec<_> = parallel(seeds, |seed| {
        let mut data = Vec::new();
        for case in CASES {
            for driver in [None, Some(model)] {
                let result = run(seed, case, driver)?;
                eprintln!(
                    "{seed} {case:?} fixed={} goal={} stop={} fault={:?} correction={:?} correct={:?} x={:.2} t={}",
                    result.fixed, result.reached, result.stopped, result.first_fault,
                    result.first_correction, result.correct_side, result.end.x, result.end.tick,
                );
                data.push(result);
            }
        }
        Ok(data)
    })?
    .into_iter()
    .flatten()
    .collect();
    Ok(json!({"model":model,"training_seeds":FIT,"evaluation_seeds":seeds,"runs":rows}))
}
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    match args.as_slice() {
        [command, path] if command == "train" => {
            let model = fit()?;
            let bytes = serde_json::to_vec_pretty(&model).unwrap();
            files::write(Path::new(path), &bytes, false).map_err(|e| e.to_string())?;
            println!("{}", String::from_utf8(bytes).unwrap());
        }
        [command, path] if matches!(command.as_str(), "evaluate" | "validate") => {
            let model = serde_json::from_str::<Model>(&files::read_config(path)?)
                .map_err(|e| e.to_string())?
                .validate()?;
            let seeds = if command == "evaluate" {
                &TEST[..]
            } else {
                std::slice::from_ref(&VALIDATE)
            };
            let report = evaluate(model, seeds)?;
            println!("{}", serde_json::to_string_pretty(&report).unwrap());
        }
        _ => {
            return Err(
                "Usage: train_forest train NEW.json | validate MODEL.json | evaluate MODEL.json"
                    .into(),
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> Model {
        serde_json::from_str(include_str!("../assets/agents/forest-scout-v1.json")).unwrap()
    }

    #[test]
    fn lidar_only_outage_recovers_without_a_steering_correction() {
        let result = run(VALIDATE, Case::Wet, Some(model())).unwrap();
        assert!(result.reached && result.first_correction.is_none());
        assert!(
            result
                .changes
                .iter()
                .any(|c| c.decision.mode == Mode::CameraOnly)
        );
        let last = result.changes.last().unwrap().decision;
        assert!(!last.scan_lost && last.mode == Mode::Cruise);
    }

    #[test]
    fn the_learned_pull_signal_makes_a_difference_in_the_flooded_mk1() {
        let adaptive = run(VALIDATE, Case::Flood, Some(model())).unwrap();
        assert!(adaptive.reached && !adaptive.stopped);
        assert_eq!(adaptive.correct_side, Some(true));
        assert!(adaptive.first_correction.unwrap() > adaptive.first_fault.unwrap());
        assert!(
            adaptive
                .changes
                .iter()
                .any(|c| c.decision.mode == Mode::CameraOnly)
        );
        assert!(!adaptive.changes.last().unwrap().decision.scan_lost);
        // Retain the outage rule, throttle settings and stop guards. Disable
        // only the trained classifier, then repeat the same seed and fixture.
        let disabled = Model {
            weights: [0.; DIM],
            ..model()
        };
        let without = run(VALIDATE, Case::Flood, Some(disabled)).unwrap();
        assert_eq!(without.first_fault, adaptive.first_fault);
        assert!(!without.reached && without.first_correction.is_none());
    }
}
