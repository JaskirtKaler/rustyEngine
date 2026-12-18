//! A mission boundary transfers only condition. No pose, command, terrain
//! changes, solver warm start, entity ID or agent session is persisted.
use super::*;
use crate::{materials::MaterialRegistry, sim_state::SimControl};

const MAX_TICKS: u64 = 1 << 48;
const MAX_REST: u64 = 365 * 24 * 3600 * HZ as u64;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Snapshot {
    version: u32,
    identity: Value,
    elapsed_s: f64,
    history: EnduranceState,
}

fn identity(world: &World, cfg: &EnduranceConfig) -> Result<Value, String> {
    let robot = world.resource::<Robot>();
    let materials = world.resource::<MaterialRegistry>();
    if !cfg.supports(world.resource::<WorldConfig>(), robot) {
        return Err("F07 requires the forest MK1".into());
    }
    let (definition, glb) = robot.source_hashes().ok_or("missing MK1 hashes")?;
    Ok(json!({
        "robot": robot.id(), "definition_sha256": definition, "glb_sha256": glb,
        "rig_sha256": robot.rig_sha256(), "robot_schema": crate::robotics::SCHEMA_VERSION,
        "material_schema": crate::materials::SCHEMA_VERSION, "materials_sha256": materials.sha256(),
        "model": "F07-v1", "endurance": cfg, "tick_hz": HZ, "section_hz": 2 * HZ,
        "wheel_ids": WHEELS, "section_ids": PARTS,
        "joint_material": MaterialId::Steel, "rail_material": MaterialId::Aluminum6061T6,
        "tire_material": MaterialId::TireRubber,
        "units": {"stress": "Pa", "temperature": "degC", "tread_loss": "mm",
                  "power": "W", "energy": "J", "time": "s", "damage": "1", "bearing_wear": "1"}
    }))
}

fn config(world: &World) -> Result<&EnduranceConfig, String> {
    if world.resource::<DamageConfig>().electrical().is_some() {
        return Err("F07 snapshots cannot store E08 charge, protection and water state".into());
    }
    world
        .resource::<DamageConfig>()
        .endurance()
        .ok_or_else(|| "missing F07 preset".into())
}

impl Snapshot {
    pub fn capture(world: &World) -> Result<Self, String> {
        let c = config(world)?;
        let history = world
            .resource::<DamageState>()
            .endurance
            .as_deref()
            .ok_or("missing F07 history")?;
        let data = Self {
            version: 1,
            identity: identity(world, c)?,
            elapsed_s: history.elapsed_ticks as f64 * DT,
            history: history.clone(),
        };
        data.validate(c)?;
        Ok(data)
    }

    fn validate(&self, cfg: &EnduranceConfig) -> Result<(), String> {
        let h = &self.history;
        if self.version != 1
            || h.elapsed_ticks > MAX_TICKS
            || h.rest_ticks > h.elapsed_ticks
            || self.elapsed_s != h.elapsed_ticks as f64 * DT
            || h.failures.len() > PARTS.len()
        {
            return Err("invalid endurance snapshot version, time or failure count".into());
        }
        let driving = h.elapsed_ticks - h.rest_ticks;
        for w in &h.wheels {
            w.motor.validate(cfg, driving as f64 * DT)?;
            w.wear.validate()?;
        }
        let mut failed = [false; 6];
        let mut previous = (0, 0, 0);
        for f in &h.failures {
            let i = PARTS
                .iter()
                .position(|&p| p == f.part_id)
                .ok_or("unknown F07 part")?;
            let key = (f.tick, f.substep, i);
            if failed[i]
                || f.tick == 0
                || f.tick > h.elapsed_ticks
                || key <= previous
                || !(1..=2).contains(&f.substep)
                || f.effective_tick != f.tick + 1
            {
                return Err("invalid F07 failure order".into());
            }
            failed[i] = true;
            previous = key;
        }
        for (i, f) in h.sections().enumerate() {
            f.validate()?;
            if f.samples != 2 * driving || failed[i] != (f.damage >= cfg.fatigue_limit) {
                return Err("inconsistent F07 load or failure history".into());
            }
        }
        Ok(())
    }

    /// Install at a fresh mission's tick zero. Optional bench time cools
    /// the parked motors without generating contact or stress samples.
    pub fn restore(mut self, world: &mut World, rest_ticks: u64) -> Result<(), String> {
        let c = config(world)?;
        if world.resource::<SimControl>().tick != 0
            || world
                .resource::<DamageState>()
                .endurance
                .as_ref()
                .is_none_or(|s| s.elapsed_ticks != 0)
        {
            return Err("load endurance only into a fresh F07 mission at tick zero".into());
        }
        if self.identity != identity(world, c)? {
            return Err("incompatible F07 robot, materials, part IDs, units or model".into());
        }
        self.validate(c)?;
        let h = &mut self.history;
        if rest_ticks > MAX_REST || h.elapsed_ticks + rest_ticks > MAX_TICKS {
            return Err("endurance rest or total elapsed time out of range".into());
        }
        if rest_ticks > 0 {
            for w in &mut h.wheels {
                w.motor.advance(c, 0., rest_ticks as f64 * DT);
            }
            h.elapsed_ticks += rest_ticks;
            h.rest_ticks += rest_ticks;
        }
        world.resource_mut::<DamageState>().endurance = Some(Box::new(self.history));
        Ok(())
    }
}
