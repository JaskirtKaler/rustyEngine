//! A dimensionless chloride pitting exposure index for a synthetic 6061-T6
//! instrument housing. This is a comparison tool, with no section-loss law.
use super::{Coating, WaterConfig, fluid::Fluid};
use crate::{materials::MaterialRegistry, robotics::Robot};
use bevy::prelude::*;
use serde::Serialize;

pub const CAPACITY_L: f64 = 6.;
pub(super) const MOUNTS: [(Vec3, Vec3); 3] = [
    (Vec3::new(0., -0.44, -0.10), Vec3::NEG_Y),
    (Vec3::new(0., 0.16, 0.16), Vec3::Y),
    (Vec3::new(0.2, -0.43, 0.06), Vec3::X),
];

#[derive(Default, Debug, Serialize)]
pub struct PortState {
    pub depth_m: f32,
    pub max_depth_m: f32,
    pub normal_up: f32,
    pub wet: bool,
    pub wet_s: f64,
    pub wettings: u64,
    pub first_wet_tick: Option<u64>,
    pub last_wet_tick: Option<u64>,
    pub film_s: f64,
    pub residue_g: f64,
    pub exposure_index: f64,
}

impl PortState {
    // Exterior immersion and actual contact can differ behind a connector cap.
    fn sample(
        &mut self,
        (depth, up): (f32, f32),
        exposed: bool,
        fluid: &Fluid,
        factor: f64,
        dt: f64,
        tick: Option<u64>,
    ) {
        self.depth_m = depth;
        self.normal_up = up;
        self.max_depth_m = self.max_depth_m.max(depth);
        let wet = depth > 0. && exposed;
        let heat = 2f64.powf((f64::from(fluid.temperature_c) - 20.) / 10.);
        let active = if wet {
            if !self.wet {
                self.wettings += 1;
                // Each immersion renews a 0.25 mL surface film. Half of
                // an older deposit is washed off. Evaporation leaves ions.
                self.residue_g = 0.5 * self.residue_g
                    + 0.00025 * f64::from(fluid.density_kg_m3) / 1000.
                        * f64::from(fluid.chloride_g_kg);
            }
            self.wet_s += dt;
            self.first_wet_tick = self.first_wet_tick.or(tick);
            self.last_wet_tick = tick;
            self.film_s = 12. / heat;
            dt
        } else {
            let elapsed = self.film_s.min(dt);
            self.film_s = (self.film_s - dt).max(0.);
            elapsed
        };
        self.wet = wet;
        // Normalize dissolved chloride by 19 g/kg during immersion and
        // deposited chloride by 4.75 mg while the residual film dries.
        let chloride = if wet {
            f64::from(fluid.chloride_g_kg) / 19.
        } else {
            self.residue_g / 0.00475
        };
        self.exposure_index += active / 3600. * factor * heat * chloride;
    }
}

#[derive(Serialize)]
pub struct WaterState {
    #[serde(skip)]
    pub(crate) dry: Robot,
    pub fluid: Fluid,
    pub coating: Coating,
    pub seal_breached: bool,
    /// Effective tick, separate from the preceding impact onset.
    pub breach_tick: Option<u64>,
    pub breach_event: Option<u64>,
    pub breach_impulse_ns: Option<f32>,
    pub powered: bool,
    pub connector_protected: bool,
    pub fault_input: bool,
    pub fault_input_s: f64,
    pub ports: [PortState; 3],
    pub interior: PortState,
    pub history_s: u32,
    pub drive_ticks: u64,
    pub ingress_l: f64,
    pub drained_l: f64,
    pub evaporated_l: f64,
    pub water_l: f64,
    pub peak_water_l: f64,
    pub water_kg: f32,
    pub applied_water_kg: f32,
    pub free_flood_l: f32,
    pub displaced_l: f32,
    pub lift_n: f32,
    pub drag_n: f32,
    pub wheel_support_n: f32,
    pub peak_lift_n: f32,
    pub peak_drag_n: f32,
    pub valid: bool,
}

impl WaterState {
    pub(super) fn new(
        config: &WaterConfig,
        materials: &MaterialRegistry,
        dry: Robot,
        supported: bool,
    ) -> Self {
        let mut state = Self {
            dry,
            fluid: config.resolve(materials),
            coating: config.coating,
            seal_breached: config.seal_breached,
            breach_tick: None,
            breach_event: None,
            breach_impulse_ns: None,
            connector_protected: config.connector_protected,
            powered: config.powered,
            fault_input: false,
            fault_input_s: 0.,
            ports: Default::default(),
            interior: Default::default(),
            history_s: 0,
            drive_ticks: 0,
            ingress_l: 0.,
            drained_l: 0.,
            evaporated_l: 0.,
            water_l: 0.,
            peak_water_l: 0.,
            water_kg: 0.,
            applied_water_kg: 0.,
            free_flood_l: 0.,
            displaced_l: 0.,
            lift_n: 0.,
            drag_n: 0.,
            wheel_support_n: 0.,
            peak_lift_n: 0.,
            peak_drag_n: 0.,
            valid: supported,
        };
        if !supported {
            return state;
        }
        // A separately declared stationary experiment, no time scaling or
        // mutation of SimControl. Use one-second steps even for long soaks.
        for stage in &config.history {
            let samples = MOUNTS.map(|(p, n)| {
                (
                    stage
                        .seam_depth_m
                        .map_or(0., |d| (d - (p.y - MOUNTS[0].0.y)).max(0.)),
                    n.y,
                )
            });
            for _ in 0..stage.seconds {
                state.advance(samples, 1., None);
            }
            state.history_s += stage.seconds;
        }
        state.applied_water_kg = state.water_kg;
        state
    }

    pub(super) fn advance(&mut self, samples: [(f32, f32); 3], dt: f64, tick: Option<u64>) {
        self.advance_interval(samples, dt, tick, true);
    }

    /// Dry, ignition-off interval in the last measured orientation. The
    /// mission owns its clock, separate from pre-spawn history and drive time.
    pub(crate) fn dry_hold(&mut self, seconds: u32) {
        let samples = self.ports.each_ref().map(|p| (0., p.normal_up));
        for _ in 0..seconds {
            self.advance_interval(samples, 1., None, false);
            // After the housing and all films have dried, the C06 model
            // leaves the deposits intact without further exposure.
            if self.water_l == 0.
                && self.interior.film_s == 0.
                && self.ports.iter().all(|p| p.film_s == 0.)
            {
                break;
            }
        }
    }

    fn advance_interval(
        &mut self,
        samples: [(f32, f32); 3],
        dt: f64,
        tick: Option<u64>,
        ignition_on: bool,
    ) {
        if samples
            .iter()
            .any(|(depth, up)| !depth.is_finite() || !up.is_finite())
        {
            self.valid = false;
            return;
        }
        if let Some(t) = tick {
            self.drive_ticks = t;
        }
        let factor = match self.coating {
            Coating::Intact => 0.02,
            Coating::Scratched => 0.5,
            Coating::Bare => 1.,
        };
        let previous_film_s = self.ports[2].film_s;
        for (i, (port, sample)) in self.ports.iter_mut().zip(samples).enumerate() {
            port.sample(
                sample,
                i != 2 || !self.connector_protected,
                &self.fluid,
                factor,
                dt,
                tick,
            );
        }
        // The high vent has a liquid-blocking membrane. The low seam
        // admits water only after a breach. Orientation affects drainage.
        let seam = &self.ports[0];
        if self.seal_breached && seam.wet {
            let head = f64::from(seam.depth_m);
            let full = (head / 0.10).min(1.);
            let inflow = (2. * head.sqrt() * dt).min((CAPACITY_L * full - self.water_l).max(0.));
            self.water_l += inflow;
            self.ingress_l += inflow;
        } else if self.water_l > 0. {
            let down = f64::from((-seam.normal_up).clamp(0., 1.));
            let drain = (self.water_l - 0.05).max(0.) * (1. - (-0.25 * down * dt).exp());
            self.water_l -= drain;
            self.drained_l += drain;
            let evaporated = self.water_l.min(0.0002 * dt);
            self.water_l -= evaporated;
            self.evaporated_l += evaporated;
        }
        self.water_kg = (self.water_l * f64::from(self.fluid.density_kg_m3) / 1000.) as f32;
        self.peak_water_l = self.peak_water_l.max(self.water_l);
        let depth = (self.water_l / CAPACITY_L * 0.10) as f32;
        self.interior
            .sample((depth, 1.), true, &self.fluid, 1., dt, tick);
        // C06 records exposure. E08 reads the completed sample before
        // the next tick and controls the LiDAR supply independently.
        let pin = &self.ports[2];
        let susceptible =
            self.powered && !self.connector_protected && self.fluid.conductivity_s_m >= 0.1;
        self.fault_input = susceptible && (pin.wet || pin.film_s > 0.);
        // Preserve the condition at restart, even for a short stop with
        // a still-damp pin. Only powered intervals count as fault exposure.
        if susceptible && ignition_on {
            // Include the last partial wet interval even if the film just dried.
            self.fault_input_s += if pin.wet { dt } else { previous_film_s.min(dt) };
        }
    }

    pub fn report(&self) -> serde_json::Value {
        let mut state = serde_json::to_value(self).unwrap();
        state["model"] = serde_json::json!({
            "version":1,"alloy":"aluminum_6061_t6","mechanism":"chloride pitting exposure only, synthetic, no section loss or lifetime estimate",
            "port_order":["seam","membrane_vent","connector"],
            "mounts":MOUNTS.map(|(p,n)|serde_json::json!({"position_m":p.to_array(),"outward_normal":n.to_array()})),
            "capacity_l":CAPACITY_L,"free_flood_capacity_l":2.,
            "history":"Upright stationary pod, 1 s intervals. History precedes tick 0. Driving samples at 120 Hz.",
            "force_sample":"Hull and pod lift and drag before solve, wheel support from final substep. Water mass and impact breach apply next tick."
        });
        state
    }
}
