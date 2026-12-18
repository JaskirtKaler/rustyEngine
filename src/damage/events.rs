use super::{
    DamageConfig, DamageState, Effect, Transition,
    config::Settings,
    fixture::Target,
    substeps::{Contact, SUBSTEP_DT, Samples},
};
use crate::{
    WorldConfig,
    materials::{MaterialId, MaterialRegistry},
    obstacles::{self, ChangedProp, Decision, ObstacleKey},
    plugins::{contacts::ColliderMaterial, robot::Wheel, streaming::ObstacleBatch},
    sim_state::SimControl,
    world::Obstacle,
};
use bevy::prelude::*;
use serde::Serialize;

const CAPACITY: usize = 128;
const MIN_CLOSING_MPS: f32 = 0.5;
const SEPARATION_STEPS: u64 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Part {
    Chassis,
    WheelFl,
    WheelFr,
    WheelRl,
    WheelRr,
    SensorBracket,
}

impl Part {
    pub fn wheel(w: &Wheel) -> Self {
        [Self::WheelFl, Self::WheelFr, Self::WheelRl, Self::WheelRr][w.slot()]
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Chassis => "Chassis",
            Self::WheelFl => "Front left",
            Self::WheelFr => "Front right",
            Self::WheelRl => "Rear left",
            Self::WheelRr => "Rear right",
            Self::SensorBracket => "Sensor bracket",
        }
    }
}

/// All bed triangles share a single identity across physical tile boundaries.
/// Obstacle IDs belong to their original tile even after a body rolls away.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Object {
    Terrain,
    Fixture,
    Obstacle { tile_x: i32, tile_z: i32, id: u64 },
    Barrier { center_mm: [i32; 3] },
    Debris(Part),
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Impact {
    pub id: u64,
    pub tick: u64,
    pub substep: u8,
    pub part: Part,
    pub other: Object,
    pub material: MaterialId,
    pub point_m: [f32; 3],
    pub normal: [f32; 3],
    pub closing_mps: f32,
    pub normal_impulse_ns: f32,
    pub interval_s: f32,
    /// Wheel-side reaction over loaded substeps in this onset tick.
    pub mount_impulse_ns: Option<f32>,
    /// Diagnostic only. Rapier's last solver iteration is not a total.
    pub last_iteration_ns: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub obstacle: Option<Decision>,
}

type Supports<'w, 's> = Query<
    'w,
    's,
    (
        &'static ColliderMaterial,
        &'static Transform,
        Option<&'static ObstacleBatch>,
        Option<&'static ChangedProp>,
        Has<Target>,
    ),
>;

/// Keep onset impulses separate from steady support. Sort by substep then
/// stable IDs, independent of Rapier contact enumeration and entity reuse.
pub(super) fn reduce(
    clock: Res<SimControl>,
    config: Res<DamageConfig>,
    (world, materials): (Res<WorldConfig>, Res<MaterialRegistry>),
    samples: Res<Samples>,
    wheels: Query<&Wheel>,
    supports: Supports,
    mut state: ResMut<DamageState>,
) {
    let mut contacts = Vec::new();
    for c in &samples.contacts {
        let Ok((surface, pose, batch, changed, target)) = supports.get(c.other) else {
            continue;
        };
        let part = wheels.get(c.part).map_or(Part::Chassis, Part::wheel);
        let object = if let Some(batch) = batch {
            let o = batch.1[c.subshape as usize];
            Some((
                ObstacleKey {
                    home: batch.0,
                    id: o.id,
                },
                o,
            ))
        } else {
            changed.and_then(|prop| state.edits.get(prop.0).map(|c| (prop.0, c.obstacle)))
        };
        let other = if let Ok(wheel) = wheels.get(c.other) {
            Object::Debris(Part::wheel(wheel))
        } else if target {
            Object::Fixture
        } else if let Some((key, _)) = object {
            Object::Obstacle {
                tile_x: key.home.x,
                tile_z: key.home.z,
                id: key.id,
            }
        } else if matches!(surface, ColliderMaterial::Terrain) {
            Object::Terrain
        } else {
            Object::Barrier {
                center_mm: (pose.translation * 1000.).round().as_ivec3().to_array(),
            }
        };
        let solid = match surface {
            ColliderMaterial::Terrain => {
                obstacles::surface(&config, world.sample(c.point.x, c.point.z), c.point).0
            }
            ColliderMaterial::Solid(id) => *id,
            ColliderMaterial::Compound(ids) => ids[c.subshape as usize],
        };
        contacts.push(((part, other), solid, c, object));
    }
    contacts.sort_unstable_by(|(k, _, a, _), (l, _, b, _)| {
        (a.substep, k)
            .cmp(&(b.substep, l))
            .then_with(|| b.impulse_ns.total_cmp(&a.impulse_ns))
            .then_with(|| a.point.x.total_cmp(&b.point.x))
            .then_with(|| a.point.y.total_cmp(&b.point.y))
            .then_with(|| a.point.z.total_cmp(&b.point.z))
    });
    let tick = clock.tick + 1;
    let mut onsets: Vec<(Impact, Option<(ObstacleKey, Obstacle)>)> = Vec::new();
    for group in contacts.chunk_by(|a, b| a.0 == b.0 && a.2.substep == b.2.substep) {
        let (key, material, hit, object) = group[0];
        let index = clock.tick * 2 + u64::from(hit.substep);
        let previous = state.active.insert(key, index);
        let closing = group
            .iter()
            .map(|(_, _, c, _)| c.closing_mps)
            .fold(0., f32::max);
        let impulse = group.iter().map(|(_, _, c, _)| c.impulse_ns).sum::<f32>();
        let (part, other) = key;
        if let Some((event, _)) = onsets.iter_mut().find(|(e, _)| (e.part, e.other) == key) {
            event.add(hit, impulse, &samples);
        } else if closing >= MIN_CLOSING_MPS
            && previous.is_none_or(|last| index - last > SEPARATION_STEPS)
        {
            state.total += 1;
            let mut event = Impact {
                id: state.total,
                tick,
                substep: hit.substep,
                part,
                other,
                material,
                point_m: hit.point.to_array(),
                normal: hit.normal.to_array(),
                closing_mps: closing,
                normal_impulse_ns: 0.,
                interval_s: 0.,
                mount_impulse_ns: None,
                last_iteration_ns: None,
                obstacle: None,
            };
            event.add(hit, impulse, &samples);
            onsets.push((event, object));
        }
    }
    state
        .active
        .retain(|_, last| tick * 2 - *last < SEPARATION_STEPS);
    for (mut event, object) in onsets {
        if let Some(forest) = config.forest()
            && let Some((key, o)) = object
        {
            let spec = state.edits.get(key).map_or_else(
                || obstacles::profile_with_materials(forest, &world, &o, &materials),
                |c| c.profile,
            );
            event.obstacle = Some(state.edits.plan(spec, key, o, &event));
        }
        state.record(event, config.0.as_ref().unwrap());
    }
}

impl Impact {
    fn add(&mut self, c: &Contact, impulse: f32, samples: &Samples) {
        self.normal_impulse_ns += impulse;
        self.interval_s += SUBSTEP_DT;
        if self.part != Part::Chassis {
            *self.mount_impulse_ns.get_or_insert(0.) += samples.reaction_ns(c.part, c.substep);
            self.last_iteration_ns = Some(samples.last_iteration_ns(c.part, c.substep));
        }
    }
}

impl DamageState {
    fn record(&mut self, event: Impact, config: &Settings) {
        let part = event.part;
        let mut schedule = |part, measured_ns, limit_ns, effect| {
            if !self
                .transitions
                .iter()
                .any(|t| t.part == part && t.effect == effect)
            {
                self.transitions.push_back(Transition {
                    event_id: event.id,
                    part,
                    impact_tick: event.tick,
                    effective_tick: event.tick + 1,
                    measured_ns,
                    limit_ns,
                    effect,
                });
            }
        };
        if let Some(load) = event.mount_impulse_ns {
            if let Some(limit) = config.mount_limit_ns
                && load >= limit
            {
                schedule(part, load, limit, Effect::Detach);
            } else if let Some(limit) = config.coupling_limit_ns
                && load >= limit
            {
                schedule(part, load, limit, Effect::Disconnect);
            }
        }
        if let Some(b) = config.bracket
            && event.normal_impulse_ns >= b.limit_ns
        {
            schedule(
                Part::SensorBracket,
                event.normal_impulse_ns,
                b.limit_ns,
                Effect::Bracket {
                    lidar_yaw_deg: b.lidar_yaw_deg,
                    camera_yaw_deg: b.camera_yaw_deg,
                    lidar_failed: b.lidar_failed,
                },
            );
        }
        if self.events.len() == CAPACITY {
            self.events.pop_front();
        }
        self.events.push_back(event);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim_state::DT;

    #[test]
    fn seams_sustained_support_separation_and_eviction() {
        let mut app = App::new();
        app.init_resource::<DamageState>()
            .init_resource::<SimControl>()
            .init_resource::<WorldConfig>()
            .init_resource::<MaterialRegistry>()
            .init_resource::<Samples>()
            .insert_resource(DamageConfig::from_json(r#"{"version":1}"#).unwrap())
            .add_systems(FixedUpdate, reduce);
        let world = app.world_mut();
        let part = world.spawn_empty().id();
        let mut tile = || {
            world
                .spawn((ColliderMaterial::Terrain, Transform::IDENTITY))
                .id()
        };
        let (a, b) = (tile(), tile());
        let contact = |other, substep, impulse_ns| Contact {
            part,
            other,
            subshape: 0,
            substep,
            point: Vec3::ZERO,
            normal: Vec3::Y,
            closing_mps: 1.,
            impulse_ns,
        };
        let mut run = |tick: u64, contacts| {
            world.resource_mut::<SimControl>().tick = tick - 1;
            world.resource_mut::<Samples>().contacts = contacts;
            world.run_schedule(FixedUpdate);
            world.resource::<DamageState>().events().len()
        };
        assert_eq!(
            run(
                1,
                vec![contact(a, 2, 2.), contact(b, 1, 3.), contact(a, 1, 1.)]
            ),
            1
        );
        assert_eq!(run(2, vec![contact(b, 1, 4.)]), 1);
        assert_eq!(run(3, vec![]), 1);
        assert_eq!(run(4, vec![contact(a, 1, 4.)]), 1);
        assert_eq!(run(5, vec![]), 1);
        assert_eq!(run(6, vec![]), 1);
        assert_eq!(
            run(
                7,
                vec![contact(a, 2, 1.), contact(a, 1, 2.), contact(b, 1, 3.)]
            ),
            2
        );
        let hits = world.resource::<DamageState>().events();
        assert_eq!(hits[0].interval_s, DT);
        assert_eq!(hits[0].normal_impulse_ns, 6.);
        assert_eq!(hits[1].normal_impulse_ns, 6.);
        for i in 1..=CAPACITY as u64 {
            world.resource_mut::<SimControl>().tick = 6 + i * 3;
            world.run_schedule(FixedUpdate);
        }
        let hits = world.resource::<DamageState>().events();
        assert_eq!(hits.len(), CAPACITY);
        assert_eq!(hits[0].id, 3);
        assert!(
            hits.iter()
                .zip(hits.iter().skip(1))
                .all(|(a, b)| a.id + 1 == b.id && a.tick < b.tick)
        );
    }
}
