//! Causal, sensor-only policy for driving the MK1 along the forest trail.
//! Training labels, simulation state and task outcomes live outside this module.
#[cfg(feature = "mcp-client")]
pub mod onboard;

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scan {
    pub lidar_m: [f32; 16],
    pub lidar_valid: [bool; 16],
    pub lidar_age_ticks: i64,
}

impl Scan {
    fn validate(self) -> Result<(), String> {
        if !(-1..12).contains(&self.lidar_age_ticks)
            || self
                .lidar_valid
                .iter()
                .zip(self.lidar_m)
                .any(|(&valid, m)| {
                    if valid {
                        self.lidar_age_ticks < 0 || !(0.0..=30.).contains(&m)
                    } else {
                        m != 0.
                    }
                })
        {
            return Err("Invalid or stale LiDAR sample".into());
        }
        Ok(())
    }
}

fn median(values: &mut [f32]) -> f32 {
    values.sort_unstable_by(f32::total_cmp);
    (values[values.len() / 2] + values[(values.len() - 1) / 2]) * 0.5
}

#[derive(Clone, Copy)]
struct Trail {
    heading: f32,
    center: f32,
}

// Fit horizontal center as a function of apparent width. Its intercept is
// the trail's vanishing point. Medians of well-separated pairs suppress
// stray trunks, the east junction and partial shadows. Units are pixels on
// a 128 x 72 image, approximately one degree near the principal point.
fn trail(rgb: &[u8], width: usize, height: usize) -> Result<Option<Trail>, String> {
    if !matches!((width, height), (128, 72) | (960, 540))
        || rgb.len() != width * height * 3
        || rgb.iter().all(|&b| b == 0)
    {
        return Err("Expected a usable 16:9 onboard RGB frame".into());
    }
    let mut rows = Vec::new();
    for y in 16..56 {
        let mut start = 0;
        let mut best = (0, 0.);
        for x in 0..128 {
            let offset = (((2 * y + 1) * height / 144) * width + (2 * x + 1) * width / 256) * 3;
            let [r, g, b] = [rgb[offset], rgb[offset + 1], rgb[offset + 2]].map(u16::from);
            // Sunlit dirt (~228,204,168) and shaded dirt (~78,70,57)
            // retain a similar hue. Exclude the redder bark of trunks.
            let sunlit = r > 130 && r > g + 10 && g > b + 10;
            let shaded = (51..=130).contains(&r)
                && r * 100 > g * 105
                && r * 100 < g * 125
                && g * 100 > b * 110;
            if sunlit || shaded {
                continue;
            }
            let w = x - start;
            let center = (x + start) as f32 * 0.5 - 64.;
            if start > 0 && w > best.0 && w > 8 && w < 100 && center.abs() < 36. {
                best = (w, center);
            }
            start = x + 1;
        }
        if best.0 > 0 {
            rows.push((best.0 as f32, best.1));
        }
    }
    let mut slopes = Vec::new();
    for &(w, x) in &rows {
        for &(v, y) in &rows {
            if w - v > 13. {
                slopes.push((x - y) / (w - v));
            }
        }
    }
    if slopes.len() < 3 {
        return Ok(None);
    }
    let slope = median(&mut slopes);
    let mut offsets: Vec<_> = rows.iter().map(|(w, x)| x - slope * w).collect();
    let heading = median(&mut offsets);
    Ok(Some(Trail {
        heading,
        center: heading + 24. * slope,
    }))
}

// Share weights between left and right corrections by mirroring the signed
// camera motion. The last two features summarize LiDAR motion and loss.
pub const DIM: usize = 7;
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Features {
    pub motion: [f32; 4],
    pub scan_change: f32,
    pub missing: f32,
    pub visible: bool,
    pub off_center: bool,
}
impl Features {
    pub fn row(self, sign: f32) -> [f32; DIM] {
        let [a, b, c, d] = self.motion.map(|v| sign * v.clamp(-5., 5.));
        [1., a, b, c, d, self.scan_change, self.missing]
    }
}

#[derive(Default)]
pub struct Encoder {
    history: VecDeque<Option<Trail>>,
    previous: Option<Scan>,
}

impl Encoder {
    /// One call per completed 12-tick command. Start each episode with an
    /// empty encoder. No absolute time or steering telemetry is an input.
    pub fn observe(
        &mut self,
        rgb: &[u8],
        width: usize,
        height: usize,
        scan: Scan,
    ) -> Result<Features, String> {
        scan.validate()?;
        let current = trail(rgb, width, height)?;
        self.history.push_front(current);
        self.history.truncate(13);
        let window = |offset| {
            let valid: Vec<_> = self.history.iter().skip(offset).take(3).flatten().collect();
            if valid.len() < 2 {
                return None;
            }
            Some(Trail {
                heading: median(&mut valid.iter().map(|t| t.heading).collect::<Vec<_>>()),
                center: median(&mut valid.iter().map(|t| t.center).collect::<Vec<_>>()),
            })
        };
        let recent = window(0);
        let delta = |offset| {
            recent.zip(window(offset)).map_or([0.; 2], |(a, b)| {
                [a.heading - b.heading, a.center - b.center]
            })
        };
        let [h5, x5] = delta(5);
        let [h10, x10] = delta(10);
        let mut changes = 0.;
        let mut n = 0;
        if let Some(prev) = self.previous {
            for i in 0..16 {
                if prev.lidar_valid[i] && scan.lidar_valid[i] {
                    changes += ((prev.lidar_m[i] - scan.lidar_m[i]).abs() / 3.).min(1.);
                    n += 1;
                }
            }
        }
        let missing = scan.lidar_valid.iter().filter(|v| !**v).count() as f32 / 16.;
        self.previous = Some(scan);
        Ok(Features {
            motion: [h5, x5, h10, x10],
            scan_change: changes / n.max(1) as f32,
            missing,
            visible: current.is_some(),
            off_center: recent.is_some_and(|t| (t.center - t.heading).abs() > 8.5),
        })
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Model {
    pub version: u32,
    pub weights: [f32; DIM],
    pub threshold: f32,
    pub turn: f32,
    pub camera_throttle: f32,
}
impl Model {
    pub fn validate(self) -> Result<Self, String> {
        if self.version != 1
            || !self
                .weights
                .iter()
                .all(|w| w.is_finite() && w.abs() <= 100.)
            || !(0.5..=0.999).contains(&self.threshold)
            || !(0.001..=0.2).contains(&self.turn)
            || !(0.1..=1.).contains(&self.camera_throttle)
        {
            return Err("Unsupported sensor model or unsafe command limits".into());
        }
        Ok(self)
    }
    pub fn score(self, features: Features, sign: f32) -> f32 {
        let z = self
            .weights
            .into_iter()
            .zip(features.row(sign))
            .map(|(a, b)| a * b)
            .sum::<f32>();
        1. / (1. + (-z).exp())
    }
}

#[derive(Debug, Clone, Copy, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Cruise,
    CameraOnly,
    PullLeft,
    PullRight,
    Stop,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Decision {
    pub mode: Mode,
    pub throttle: f32,
    pub turn: f32,
    pub stop: bool,
    pub scan_lost: bool,
    pub trail_visible: bool,
    pub left_score: f32,
    pub right_score: f32,
}

pub struct Policy {
    model: Model,
    encoder: Encoder,
    missing_frames: u8,
    blind_frames: u8,
    divergent_frames: u8,
    vote: i8,
    correction: i8,
    stopped: bool,
}
impl Policy {
    pub fn new(model: Model) -> Result<Self, String> {
        Ok(Self {
            model: model.validate()?,
            encoder: Encoder::default(),
            missing_frames: 0,
            blind_frames: 0,
            divergent_frames: 0,
            vote: 0,
            correction: 0,
            stopped: false,
        })
    }
    pub fn load(path: &str) -> Result<Self, String> {
        let text = crate::files::read_config(path)?;
        Self::new(serde_json::from_str(&text).map_err(|e| e.to_string())?)
    }
    pub fn decide(
        &mut self,
        rgb: &[u8],
        width: usize,
        height: usize,
        scan: Scan,
    ) -> Result<Decision, String> {
        let startup = self.encoder.previous.is_none();
        let f = self.encoder.observe(rgb, width, height, scan)?;
        let left = self.model.score(f, 1.);
        let right = self.model.score(f, -1.);
        let missing = f.missing >= 0.75;
        self.missing_frames = if missing {
            self.missing_frames.saturating_add(1)
        } else {
            0
        };
        self.blind_frames = if !f.visible {
            self.blind_frames.saturating_add(1)
        } else {
            0
        };
        let blocked = (6..10).any(|i| scan.lidar_valid[i] && scan.lidar_m[i] < 1.6);
        // Stop if compensation fails to keep the far trail in view.
        self.divergent_frames = if self.correction != 0 && f.off_center {
            self.divergent_frames.saturating_add(1)
        } else {
            0
        };
        self.stopped |= blocked || self.blind_frames >= 10 || self.divergent_frames >= 4;
        // Require two consistent votes. The E08 isolation switch, once
        // tripped, cannot reclose until reset. Retain the inferred side.
        // A displaced rover returning towards the centre can move the
        // lane across the frame without rotating its vanishing point.
        let side: i8 = if left > right { 1 } else { -1 };
        let [recent_heading, recent_center, heading, center] =
            f.motion.map(|v| v * f32::from(side));
        let coherent = heading >= 1. && center >= 0.8 && recent_heading > 0. && recent_center > 0.;
        let vote = if f.visible && coherent && left.max(right) >= self.model.threshold {
            side
        } else {
            0
        };
        if self.correction == 0 && vote != 0 && self.vote == vote {
            self.correction = vote;
        }
        self.vote = vote;
        let (mode, throttle, turn) = match self.correction {
            _ if self.stopped => (Mode::Stop, 0., 0.),
            1 => (Mode::PullLeft, 1., self.model.turn),
            -1 => (Mode::PullRight, 1., -self.model.turn),
            _ if self.missing_frames >= 2 => (Mode::CameraOnly, self.model.camera_throttle, 0.),
            _ => (Mode::Cruise, 1., 0.),
        };
        Ok(Decision {
            mode,
            throttle,
            turn,
            stop: self.stopped,
            scan_lost: missing && !startup,
            trail_visible: f.visible,
            left_score: left,
            right_score: right,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> Model {
        serde_json::from_str(include_str!("../assets/agents/forest-scout-v1.json")).unwrap()
    }
    fn scan() -> Scan {
        Scan {
            lidar_m: [30.; 16],
            lidar_valid: [true; 16],
            lidar_age_ticks: 11,
        }
    }
    fn lost() -> Scan {
        Scan {
            lidar_m: [0.; 16],
            lidar_valid: [false; 16],
            lidar_age_ticks: -1,
        }
    }
    fn lane(shift: i32) -> Vec<u8> {
        let mut pixels = [165, 200, 120].repeat(128 * 72);
        for y in 20..55 {
            for x in 0..128 {
                if (x - 64_i32 - shift).abs() < y - 14 {
                    let p = ((y * 128 + x) * 3) as usize;
                    pixels[p..p + 3].copy_from_slice(&[230, 205, 155]);
                }
            }
        }
        pixels
    }
    #[test]
    fn a_shadow_advancing_across_one_edge_does_not_steer() {
        let mut p = Policy::new(model()).unwrap();
        for frame in 0..28 {
            let mut pixels = lane(0);
            for y in 30..55 {
                for x in (96 - frame)..128 {
                    let offset = (y * 128 + x) * 3;
                    let color = &mut pixels[offset..offset + 3];
                    color.copy_from_slice(if color[0] == 230 {
                        &[78, 70, 57]
                    } else {
                        &[49, 72, 47]
                    });
                }
            }
            let d = p.decide(&pixels, 128, 72, scan()).unwrap();
            assert!(d.trail_visible && d.mode == Mode::Cruise);
            assert!(d.left_score < 0.1 && d.right_score < 0.1);
        }
    }

    #[test]
    fn pulls_are_mirrored_and_latched_until_a_new_policy() {
        for direction in [-1, 1] {
            let mut p = Policy::new(model()).unwrap();
            let mut last = None;
            for i in 0..20 {
                let rgb = lane((i - 10).max(0) * direction);
                last = Some(p.decide(&rgb, 128, 72, scan()).unwrap());
            }
            let command = last.unwrap();
            assert_eq!(command.turn, model().turn * direction as f32);
            assert_eq!(
                p.decide(&lane(0), 128, 72, scan()).unwrap().mode,
                command.mode
            );
            assert_eq!(
                Policy::new(model())
                    .unwrap()
                    .decide(&lane(0), 128, 72, lost())
                    .unwrap()
                    .mode,
                Mode::Cruise
            );
        }
    }
    #[test]
    fn scan_loss_alone_slows_then_recovers_and_never_steers() {
        let mut p = Policy::new(model()).unwrap();
        let frame = lane(0);
        p.decide(&frame, 128, 72, scan()).unwrap();
        let first = p.decide(&frame, 128, 72, lost()).unwrap();
        assert_eq!(first.mode, Mode::Cruise);
        for _ in 0..22 {
            let d = p.decide(&frame, 128, 72, lost()).unwrap();
            assert_eq!(d.mode, Mode::CameraOnly);
            assert!(d.throttle < 1. && d.turn == 0.);
        }
        assert_eq!(
            p.decide(&frame, 128, 72, scan()).unwrap().mode,
            Mode::Cruise
        );
    }
    #[test]
    fn invalid_inputs_are_rejected_and_guard_stops_are_sticky() {
        let mut p = Policy::new(model()).unwrap();
        let rgb = lane(0);
        assert!(p.decide(&rgb, 960, 540, scan()).is_err());
        assert!(p.decide(&[0; 128 * 72 * 3], 128, 72, scan()).is_err());
        let mut invalid = scan();
        invalid.lidar_m[1] = f32::NAN;
        for bad in [
            invalid,
            Scan {
                lidar_age_ticks: 12,
                ..scan()
            },
            Scan {
                lidar_age_ticks: -1,
                ..scan()
            },
            Scan {
                lidar_valid: [false; 16],
                ..scan()
            },
        ] {
            assert!(p.decide(&rgb, 128, 72, bad).is_err());
        }
        let mut obstacle = scan();
        obstacle.lidar_m[7] = 1.;
        for s in [obstacle, scan()] {
            let d = p.decide(&rgb, 128, 72, s).unwrap();
            assert!(d.stop && d.throttle == 0. && d.turn == 0.);
        }
        let mut without_trail = Policy::new(model()).unwrap();
        for _ in 0..10 {
            without_trail
                .decide(&[180; 128 * 72 * 3], 128, 72, lost())
                .unwrap();
        }
        assert!(without_trail.decide(&rgb, 128, 72, scan()).unwrap().stop);
        for m in [
            Model {
                turn: 0.9,
                ..model()
            },
            Model {
                weights: [f32::NAN; DIM],
                ..model()
            },
            Model {
                version: 2,
                ..model()
            },
        ] {
            assert!(Policy::new(m).is_err());
        }
    }
}
