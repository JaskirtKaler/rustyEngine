//! B05. Rapier alone drives the assembly. A transverse beam calculation
//! consumes an impact once and can revise the next tick's geometry.
pub mod beam;
use self::beam::{Beam, Bend, Response};
use crate::{
    damage::{
        DamageConfig, DamageState, Impact, Part,
        balance::Balance,
        substeps::{SUBSTEP_DT, Samples},
    },
    materials::{MaterialId, MaterialRegistry},
    plugins::robot::{Rover, Wheel},
    robotics::Robot,
    sim_state::SimControl,
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::VecDeque;

#[derive(Debug, Copy, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameConfig {
    pub version: u32,
    pub material: MaterialId,
    pub wall_mm: u8,
    /// Response duration of the synthetic lug, independent of solver dt.
    pub pulse_ms: f64,
    /// Paired rigid-geometry control with the same section mass and inertia.
    #[serde(default)]
    pub rigid_control: bool,
}

impl FrameConfig {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("expected frame.version 1".into());
        }
        if !matches!(self.wall_mm, 3 | 5) {
            return Err("frame.wall_mm must be 3 or 5".into());
        }
        if !(1.0..=100.0).contains(&self.pulse_ms) {
            return Err("frame.pulse_ms must be 1..=100 ms".into());
        }
        Beam::rail(self.material, f64::from(self.wall_mm) * 0.001).map_err(|e| e.to_string())?;
        Ok(())
    }
}

/// Before either stream or the first body spawns. The CLI also validates
/// the selected assembly to return a useful error before opening a window.
pub(crate) fn assemble(
    preset: Res<DamageConfig>,
    registry: Res<MaterialRegistry>,
    mut robot: ResMut<Robot>,
) -> Result {
    if let Some(c) = preset.frame() {
        *robot = robot.with_frame(c.material, c.wall_mm, &registry)?;
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Load {
    pub event_id: u64,
    pub tick: u64,
    pub effective_tick: u64,
    pub part: Part,
    pub side: usize,
    pub point_local_m: [f32; 3],
    pub lug_x_m: f64,
    pub impulse_ns: f32,
    pub force_n: f64,
    pub at_m: f64,
    pub stress_pa: f64,
    pub yield_pa: f64,
    pub deflection_m: f64,
    pub residual_angle_rad: f64,
    pub residual_m: f64,
}

#[derive(Serialize)]
struct Record {
    event_id: u64,
    tick: u64,
    part: Part,
    point_local_m: [f32; 3],
    normal_local: [f32; 3],
    contact_ns: f32,
    transferred_ns: f32,
    crossmember: &'static str,
    lug_x_m: f64,
    vertical_n: f64,
    bracket_response: Option<Response>,
    cross_response: Option<Response>,
    rails: Option<[Response; 2]>,
    balance: Balance,
    rejection: Option<String>,
}

/// A pin and roller at the ends of each rail. A transverse member at each
/// axle is supported by the rails. The nominal 60 mm box members and lugs
/// are part of the measured equipment package, so their mass is not added twice.
pub struct FrameState {
    cfg: FrameConfig,
    rail: Beam,
    cross: Beam,
    bracket: Beam,
    half_track: f32,
    active: [Bend; 2],
    pending: Option<([Bend; 2], u64)>,
    records: VecDeque<Record>,
    evicted: u64,
    pub first_yield: Option<Load>,
    pub peak: Option<Load>,
    pub rejected: u64,
    pub plastic_work_j: f64,
    pub applied_tick: Option<u64>,
    /// At most four wheel joints can detach per episode.
    separations: Vec<(u64, Part, Balance)>,
    invalid_balance: Option<(u64, crate::damage::balance::Status)>,
}

const HISTORY: usize = 128;
const FRONT: f64 = 0.16;
const REAR: f64 = 1.24;
const LUG_X: f64 = 0.36;

impl FrameState {
    pub fn new(cfg: &FrameConfig, robot: &Robot) -> Self {
        let [left, right] = robot.frame_centers().expect("validated MK1 rail nodes");
        let half_track = (right.x - left.x) * 0.5;
        Self {
            cfg: *cfg,
            rail: Beam::rail(cfg.material, f64::from(cfg.wall_mm) * 0.001).unwrap(),
            // A stub axle transmits its vertical load to the center pin of
            // a fore-aft steel clevis. Its two tabs feed a single axle lug.
            bracket: Beam::square(MaterialId::Steel, 0.40, 0.04, 0.005).unwrap(),
            cross: Beam::square(
                MaterialId::Aluminum6061T6,
                2. * f64::from(half_track),
                0.06,
                0.005,
            )
            .unwrap(),
            half_track,
            active: Default::default(),
            pending: None,
            records: VecDeque::new(),
            evicted: 0,
            first_yield: None,
            peak: None,
            rejected: 0,
            plastic_work_j: 0.,
            applied_tick: None,
            separations: Vec::new(),
            invalid_balance: None,
        }
    }

    /// F07 gauges the same section as B05 when both models are enabled.
    pub(crate) fn rail(&self) -> Beam {
        self.rail
    }

    pub fn last_rejection(&self) -> Option<&str> {
        self.records
            .iter()
            .rev()
            .find_map(|r| r.rejection.as_deref())
    }
    pub fn valid(&self) -> bool {
        self.rejected == 0 && self.invalid_balance.is_none()
    }
    pub fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Copy a tick's changes to the mission evaluator before the rolling
    /// frame log can evict them. Rigid controls never commit a trial bend.
    pub(crate) fn records_at(
        &self,
        tick: u64,
    ) -> impl Iterator<Item = (u64, Option<&[Response; 2]>, Option<&str>)> {
        self.records
            .iter()
            .filter(move |r| r.tick == tick)
            .map(|r| {
                let rails = r.rails.as_ref().filter(|_| !self.cfg.rigid_control);
                (r.event_id, rails, r.rejection.as_deref())
            })
    }
    pub fn bytes(&self) -> usize {
        size_of::<Self>()
            + self.records.capacity() * size_of::<Record>()
            + self.separations.capacity() * size_of::<(u64, Part, Balance)>()
    }
    pub fn residual_angle_rad(&self, side: usize) -> f64 {
        let bend = &self.active[side];
        bend.slope_rad(&self.rail, 0.) - bend.slope_rad(&self.rail, self.rail.span_m)
    }
    pub fn offset_m(&self, side: usize, z_m: f32) -> f32 {
        self.active[side].offset_m(&self.rail, (f64::from(z_m) + 0.70).clamp(0., 1.4)) as f32
    }
    /// Rigid local section at z, displaced by the average rail displacement.
    /// Differential heights rotate the axle. Longitudinal slope pitches it.
    fn section(&self, z: f32) -> Transform {
        let x = (f64::from(z) + 0.70).clamp(0., 1.4);
        let [l, r] = self.active.map(|b| b.offset_m(&self.rail, x) as f32);
        let [a, b] = self.active.map(|b| b.slope_rad(&self.rail, x) as f32);
        Transform::from_xyz(0., (l + r) * 0.5, z).with_rotation(
            Quat::from_rotation_z(((r - l) / (2. * self.half_track)).atan())
                * Quat::from_rotation_x(-((a + b) * 0.5).atan()),
        )
    }
    pub fn mount(&self, nominal: Transform) -> Transform {
        if self.applied_tick.is_none() {
            return nominal;
        }
        let mut local = nominal;
        local.translation.z = 0.;
        self.section(nominal.translation.z) * local
    }
    pub fn anchor(&self, robot: &Robot, slot: usize) -> Transform {
        self.mount(Transform::from_translation(robot.anchors[slot]))
    }
    /// Replace only contact geometry. The imported compound mass/inertia is
    /// explicit, independent of tessellation or an overlapping pair of slices.
    fn collider(&self, size: Vec3) -> Collider {
        let step = size.z / 12.;
        Collider::compound(
            (0..12)
                .map(|i| {
                    let plane = self.section((i as f32 + 0.5) * step - size.z * 0.5);
                    (
                        plane.translation,
                        plane.rotation,
                        Collider::cuboid(size.x * 0.5, size.y * 0.5, step * 0.5),
                    )
                })
                .collect(),
        )
    }

    fn record(&mut self, r: Record) {
        if r.rejection.is_some() {
            self.rejected += 1;
        }
        if self.records.len() == HISTORY {
            self.records.pop_front();
            self.evicted += 1;
        }
        self.records.push_back(r);
    }

    fn impact(&mut self, e: &Impact, pose: &Transform, balance: Balance, available: &mut f64) {
        let inv = pose.rotation.inverse();
        let point = inv * (Vec3::from_array(e.point_m) - pose.translation);
        let normal = inv * Vec3::from_array(e.normal);
        let (front, lug_x_m) = match e.part {
            Part::WheelFl => (true, -LUG_X),
            Part::WheelFr => (true, LUG_X),
            Part::WheelRl => (false, -LUG_X),
            Part::WheelRr => (false, LUG_X),
            Part::Chassis => (point.z < 0., f64::from(point.x).clamp(-LUG_X, LUG_X)),
            Part::SensorBracket => return,
        };
        let at_m = if front { FRONT } else { REAR };
        let transferred = e.mount_impulse_ns.unwrap_or(e.normal_impulse_ns);
        let equivalent = f64::from(transferred) * 1000. / self.cfg.pulse_ms;
        let vertical = equivalent * f64::from(normal.y);
        let mut r = Record {
            event_id: e.id,
            tick: e.tick,
            part: e.part,
            point_local_m: point.to_array(),
            normal_local: normal.to_array(),
            contact_ns: e.normal_impulse_ns,
            transferred_ns: transferred,
            crossmember: if front { "axle_front" } else { "axle_rear" },
            lug_x_m,
            vertical_n: vertical,
            bracket_response: None,
            cross_response: None,
            rails: None,
            balance,
            rejection: None,
        };
        // Stage the complete load path transactionally. A failed section must
        // leave every previously accepted bend intact.
        let mut trial = self.pending.map_or(self.active, |p| p.0);
        let mut evaluate = || -> Result<[Response; 2], String> {
            if !balance.valid() || !normal.is_finite() || !point.is_finite() {
                return Err("invalid mechanical balance or load frame".into());
            }
            self.cross
                .check_axial(equivalent * f64::from(normal.x.abs()))
                .map_err(|e| e.to_string())?;
            self.rail
                .check_axial(equivalent * f64::from(normal.z.abs()))
                .map_err(|e| e.to_string())?;
            let transmitted = if e.part == Part::Chassis {
                vertical
            } else {
                self.bracket
                    .check_axial(equivalent * f64::from(normal.z.abs()))
                    .map_err(|e| format!("bracket {e}"))?;
                let bracket = self
                    .bracket
                    .load(&mut Bend::default(), self.bracket.span_m * 0.5, vertical)
                    .map_err(|e| format!("bracket {e}"))?;
                r.bracket_response = Some(bracket);
                if bracket.yielded {
                    return Err("wheel bracket beyond elastic joint model".into());
                }
                bracket.first_reaction_n + bracket.second_reaction_n
            };
            let cross = self
                .cross
                .load(
                    &mut Bend::default(),
                    lug_x_m + f64::from(self.half_track),
                    transmitted,
                )
                .map_err(|e| e.to_string())?;
            r.cross_response = Some(cross);
            if cross.yielded {
                return Err("transverse member beyond elastic joint model".into());
            }
            let loads = [cross.first_reaction_n, cross.second_reaction_n];
            let mut member = |side: usize| {
                self.rail
                    .load(&mut trial[side], at_m, loads[side])
                    .map_err(|e| format!("rail {side} {e}"))
            };
            let rails = [member(0)?, member(1)?];
            let loss = if self.cfg.rigid_control {
                0.
            } else {
                rails
                    .iter()
                    .map(|a| a.dissipated_j + a.hardening_change_j)
                    .sum::<f64>()
            };
            if loss > *available + 1e-6 {
                return Err("plastic dissipation exceeds observed mechanical loss".into());
            }
            *available = (*available - loss).max(0.);
            Ok(rails)
        };
        match evaluate() {
            Err(reason) => r.rejection = Some(reason),
            Ok(rails) => {
                r.rails = Some(rails);
                for (side, response) in rails.iter().enumerate() {
                    let cross = r.cross_response.unwrap();
                    let load = Load {
                        event_id: e.id,
                        tick: e.tick,
                        effective_tick: e.tick + 1,
                        part: e.part,
                        side,
                        point_local_m: r.point_local_m,
                        lug_x_m,
                        impulse_ns: transferred,
                        force_n: if side == 0 {
                            cross.first_reaction_n
                        } else {
                            cross.second_reaction_n
                        },
                        at_m,
                        stress_pa: response.stress_pa,
                        yield_pa: self.rail.yield_pa,
                        deflection_m: response.deflection_m,
                        residual_angle_rad: response.residual_angle_rad,
                        residual_m: response.residual_m,
                    };
                    if self
                        .peak
                        .is_none_or(|p| p.stress_pa.abs() < load.stress_pa.abs())
                    {
                        self.peak = Some(load);
                    }
                    if response.yielded && !self.cfg.rigid_control {
                        self.first_yield.get_or_insert(load);
                        self.pending = Some((trial, e.tick + 1));
                        self.plastic_work_j += response.dissipated_j;
                    }
                }
            }
        }
        self.record(r);
    }

    pub fn report(&self, robot: &Robot) -> Value {
        let inertia = robot.hull_inertia.unwrap();
        let mounts:Vec<_>=(0..4).map(|i|{
            let t=self.anchor(robot,i);
            json!({"slot":i,"position_m":t.translation.to_array(),"axis":(t.rotation*Vec3::X).to_array()})
        }).collect();
        let sensors = [robot.camera, robot.lidar, robot.imu].map(|t| {
            let a = self.mount(t);
            json!({"position_m":a.translation.to_array(),"rotation_xyzw":a.rotation.to_array()})
        });
        let separations: Vec<_> = self
            .separations
            .iter()
            .map(|(tick, part, balance)| {
                json!({
                    "effective_tick":tick,"part":part,"balance":balance
                })
            })
            .collect();
        json!({
            "separations":separations,"invalid_balance":self.invalid_balance,
            "valid":self.valid(),"rejected":self.rejected,"records_evicted":self.evicted,
            "rail":self.rail,"crossmember":self.cross,"wheel_bracket":self.bracket,
            "bracket_attachments":{"members":["Wheel_FL","Wheel_FR","Wheel_RL","Wheel_RR"],
                "axis":"+Z","tab_offsets_m":[-0.20,0.20],"joint":"pinned clevis, elastic only"},
            "energy_convention":"One balance per tick, repeated for simultaneous contacts. Plastic work is included in the observed loss.",
            "load_path":{"supports":"pin at front, roller at rear","rails":["Frame_Left","Frame_Right"],
                "axis":"+Z","transverse":"+Y","span_z_m":[-0.70,0.70],"rail_x_m":[-self.half_track,self.half_track],
                "joint":"pinned inboard lug","bracket_x_m":[-LUG_X,LUG_X],"crossmembers":["axle_front","axle_rear"],"crossmember_z_m":[-0.54,0.54]},
            "assembly_kg":robot.mass(),"hull_kg":robot.hull_mass,
            "hull_com_m":inertia.local_center_of_mass.to_array(),
            "principal_inertia_kg_m2":inertia.principal_inertia.to_array(),
            "inertia_rotation_xyzw":inertia.principal_inertia_local_frame.to_array(),
            "first_yield":self.first_yield,"peak":self.peak,"pending_tick":self.pending.map(|p|p.1),
            "last_applied_tick":self.applied_tick,"plastic_work_j":self.plastic_work_j,
            "residual_curvature_per_m":self.active,"hinges":mounts,"sensor_order":["camera","lidar","imu"],"frame_sensors":sensors,
            "records":self.records,"record_bytes":self.bytes(),
        })
    }
}

/// Merge only the frame's temporary copy. The impact log stays per surface.
/// With two solver passes, each onset covers pass 1, pass 2 or both. All
/// surfaces loaded in one pass see the same wheel-side joint reaction.
fn merge_wheel_hits(hit: &mut Impact, other: &Impact) {
    debug_assert_eq!((hit.tick, hit.part), (other.tick, other.part));
    let (start, duration, reaction) = if hit.interval_s > SUBSTEP_DT {
        (hit.substep, hit.interval_s, hit.mount_impulse_ns)
    } else if other.interval_s > SUBSTEP_DT || hit.substep == other.substep {
        (other.substep, other.interval_s, other.mount_impulse_ns)
    } else {
        (
            1,
            2. * SUBSTEP_DT,
            hit.mount_impulse_ns
                .zip(other.mount_impulse_ns)
                .map(|(a, b)| a + b),
        )
    };
    // The strongest contact supplies the direction, location and source ID.
    if hit.normal_impulse_ns < other.normal_impulse_ns {
        *hit = other.clone();
    }
    hit.substep = start;
    hit.interval_s = duration;
    hit.mount_impulse_ns = reaction;
}

pub(crate) fn resolve(
    clock: Res<SimControl>,
    mut damage: ResMut<DamageState>,
    samples: Res<Samples>,
    rover: Single<&Transform, With<Rover>>,
) {
    let tick = clock.tick + 1;
    if !samples.balance.valid()
        && let Some(frame) = damage.frame.as_mut()
    {
        frame
            .invalid_balance
            .get_or_insert((tick, samples.balance.status));
    }
    let detachments: Vec<_> = damage
        .transitions()
        .iter()
        .filter(|t| t.effective_tick == tick && t.effect == crate::damage::Effect::Detach)
        .map(|t| (tick, t.part, samples.balance))
        .collect();
    if let Some(frame) = damage.frame.as_mut() {
        frame.separations.extend(detachments);
    }
    if damage.events().back().is_none_or(|e| e.tick != tick) {
        return;
    }
    let mut events: Vec<Impact> = Vec::new();
    for e in damage.events().iter().filter(|e| e.tick == tick) {
        if e.part != Part::Chassis
            && let Some(old) = events.iter_mut().find(|a| a.part == e.part)
        {
            merge_wheel_hits(old, e);
            continue;
        }
        events.push(e.clone());
    }
    let Some(state) = damage.frame.as_mut() else {
        return;
    };
    let mut available = samples.balance.loss_j();
    for e in events {
        state.impact(&e, &rover, samples.balance, &mut available);
    }
}

pub(crate) fn apply(
    clock: Res<SimControl>,
    mut damage: ResMut<DamageState>,
    robot: Res<Robot>,
    mut hull: Single<&mut Collider, With<Rover>>,
    mut joints: Query<(&Wheel, &mut ImpulseJoint)>,
) {
    let Some(frame) = damage.frame.as_mut() else {
        return;
    };
    let Some((bends, tick)) = frame.pending.take() else {
        return;
    };
    assert_eq!(tick, clock.tick + 1);
    frame.active = bends;
    frame.applied_tick = Some(tick);
    **hull = frame.collider(robot.hull_size);
    for (wheel, mut joint) in &mut joints {
        let mount = frame.anchor(&robot, wheel.slot());
        // A complete basis retains both small tilt and the material frame.
        joint
            .data
            .as_mut()
            .set_local_anchor1(mount.translation)
            .set_local_basis1(mount.rotation);
    }
}

#[test]
fn wheel_load_counts_each_substep_once_across_surfaces() {
    use crate::damage::Object;
    let mut hit = Impact {
        id: 1,
        tick: 76,
        substep: 1,
        part: Part::WheelFl,
        other: Object::Terrain,
        material: MaterialId::Granite,
        point_m: [0.; 3],
        normal: Vec3::Y.to_array(),
        closing_mps: 2.,
        normal_impulse_ns: 8.,
        interval_s: SUBSTEP_DT,
        mount_impulse_ns: Some(6.),
        last_iteration_ns: None,
        obstacle: None,
    };
    let second = Impact {
        id: 2,
        substep: 2,
        other: Object::Fixture,
        normal_impulse_ns: 15.,
        mount_impulse_ns: Some(10.),
        ..hit.clone()
    };
    let mut both = Impact {
        id: 3,
        interval_s: 2. * SUBSTEP_DT,
        mount_impulse_ns: Some(16.),
        other: Object::Barrier { center_mm: [0; 3] },
        ..hit.clone()
    };
    let shared = Impact {
        id: 4,
        other: Object::Fixture,
        ..hit.clone()
    };
    merge_wheel_hits(&mut hit, &shared);
    assert_eq!(hit.mount_impulse_ns, Some(6.));
    merge_wheel_hits(&mut hit, &second);
    assert_eq!((hit.id, hit.mount_impulse_ns), (2, Some(16.)));
    let mut partial = second.clone();
    merge_wheel_hits(&mut partial, &both);
    assert_eq!(partial.mount_impulse_ns, Some(16.));
    merge_wheel_hits(&mut hit, &both);
    merge_wheel_hits(&mut both, &second);
    assert_eq!(hit.mount_impulse_ns, Some(16.));
    assert_eq!(both.mount_impulse_ns, Some(16.));
}
