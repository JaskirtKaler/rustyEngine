//! B05 measures the closed set of five MK1 bodies across both Rapier solves.
//! A detached wheel remains in this set. Hinge forces and contacts between
//! members cancel internally. The interval starts after SyncBackend applies
//! queued impulses, including rolling resistance.
use super::substeps::Motion;
use bevy::{ecs::entity::EntityHashMap, math::DVec3, prelude::*};
use bevy_rapier3d::prelude::*;
use serde::Serialize;

/// Angular momentum and torques are about a single fixed world point,
/// the assembly COM immediately before the first solve.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Totals {
    pub mass_kg: f64,
    pub com_m: [f64; 3],
    pub momentum_ns: [f64; 3],
    pub angular_momentum_nms: [f64; 3],
    pub kinetic_j: f64,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    #[default]
    Incomplete,
    Complete,
    MissingBody,
    UnsupportedDynamics,
    NonFinite,
    InvalidInertia,
    MassChanged,
}

/// The twist-friction solver writes back total normal impulse but only
/// warm-start values for shear. The residual includes friction, solver error
/// and unmeasured impulses. The energy change also includes motor work and
/// interaction with moving supports. Neither identifies plastic work alone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Balance {
    pub before: Totals,
    pub after: Totals,
    pub gravity_impulse_ns: [f64; 3],
    pub user_impulse_ns: [f64; 3],
    pub normal_impulse_ns: [f64; 3],
    pub continuous_angular_impulse_nms: [f64; 3],
    pub normal_angular_impulse_nms: [f64; 3],
    pub inferred_shear_and_solver_ns: [f64; 3],
    pub angular_residual_nms: [f64; 3],
    pub gravity_work_j: f64,
    pub user_work_j: f64,
    pub net_loss_j: f64,
    pub net_gain_j: f64,
    pub status: Status,
}

fn add(sum: &mut [f64; 3], term: DVec3) {
    *sum = (DVec3::from(*sum) + term).to_array();
}

impl Balance {
    pub fn valid(&self) -> bool {
        self.status == Status::Complete
    }
    pub fn loss_j(&self) -> f64 {
        if self.valid() { self.net_loss_j } else { 0. }
    }

    pub(super) fn start(&mut self, members: &[Entity; 5], set: &RapierRigidBodySet) {
        match total(members, set, None) {
            Ok(before) => self.before = before,
            Err(status) => self.status = status,
        }
    }

    pub(super) fn normal(&mut self, point: Vec3, impulse: Vec3) {
        let arm = point.as_dvec3() - DVec3::from(self.before.com_m);
        add(&mut self.normal_impulse_ns, impulse.as_dvec3());
        add(
            &mut self.normal_angular_impulse_nms,
            arm.cross(impulse.as_dvec3()),
        );
    }

    pub(super) fn solved(
        &mut self,
        members: &[Entity; 5],
        set: &RapierRigidBodySet,
        before: &EntityHashMap<Motion>,
        gravity: Vec3,
        last: bool,
    ) {
        if self.status != Status::Incomplete {
            return;
        }
        let dt = f64::from(super::substeps::SUBSTEP_DT);
        let origin = DVec3::from(self.before.com_m);
        for entity in members {
            let Some((v, h)) = before.get(entity).zip(set.entity2body().get(entity)) else {
                self.status = Status::MissingBody;
                return;
            };
            let rb = &set.bodies[*h];
            let gravity = gravity.as_dvec3() * f64::from(rb.gravity_scale()) * f64::from(rb.mass());
            let force = rb.user_force().as_dvec3();
            let torque = rb.user_torque().as_dvec3();
            // Trapezoidal power and moment integration for this half-step.
            let dx = (v.linear.as_dvec3() + rb.linvel().as_dvec3()) * (0.5 * dt);
            let da = (v.angular.as_dvec3() + rb.angvel().as_dvec3()) * (0.5 * dt);
            let arm = (v.center.as_dvec3() + rb.center_of_mass().as_dvec3()) * 0.5 - origin;
            add(&mut self.gravity_impulse_ns, gravity * dt);
            add(&mut self.user_impulse_ns, force * dt);
            add(
                &mut self.continuous_angular_impulse_nms,
                (arm.cross(force + gravity) + torque) * dt,
            );
            self.gravity_work_j += gravity.dot(dx);
            self.user_work_j += force.dot(dx) + torque.dot(da);
        }
        if last {
            match total(members, set, Some(origin)) {
                Ok(after) => {
                    self.after = after;
                    self.close();
                }
                Err(status) => self.status = status,
            }
        }
    }

    fn close(&mut self) {
        if (self.after.mass_kg - self.before.mass_kg).abs() > 1e-5 {
            self.status = Status::MassChanged;
            return;
        }
        let residual = DVec3::from(self.after.momentum_ns)
            - DVec3::from(self.before.momentum_ns)
            - DVec3::from(self.gravity_impulse_ns)
            - DVec3::from(self.user_impulse_ns)
            - DVec3::from(self.normal_impulse_ns);
        let angular = DVec3::from(self.after.angular_momentum_nms)
            - DVec3::from(self.before.angular_momentum_nms)
            - DVec3::from(self.continuous_angular_impulse_nms)
            - DVec3::from(self.normal_angular_impulse_nms);
        let loss =
            self.before.kinetic_j + self.gravity_work_j + self.user_work_j - self.after.kinetic_j;
        if !residual.is_finite() || !angular.is_finite() || !loss.is_finite() {
            self.status = Status::NonFinite;
            return;
        }
        self.inferred_shear_and_solver_ns = residual.to_array();
        self.angular_residual_nms = angular.to_array();
        self.net_loss_j = loss.max(0.);
        self.net_gain_j = (-loss).max(0.);
        self.status = Status::Complete;
    }
}

fn total(
    members: &[Entity; 5],
    set: &RapierRigidBodySet,
    origin: Option<DVec3>,
) -> Result<Totals, Status> {
    let mut mass = 0.;
    let mut first_moment = DVec3::ZERO;
    let mut momentum = DVec3::ZERO;
    let mut angular = DVec3::ZERO;
    let mut energy = 0.;
    for entity in members {
        let h = set.entity2body().get(entity).ok_or(Status::MissingBody)?;
        let body = &set.bodies[*h];
        if !body.is_dynamic()
            || body.is_sleeping()
            || !body.locked_axes().is_empty()
            || body.linear_damping() != 0.
            || body.angular_damping() != 0.
        {
            return Err(Status::UnsupportedDynamics);
        }
        let m = f64::from(body.mass());
        let inertia = &body.mass_properties().local_mprops;
        if !m.is_finite() || !inertia.inv_principal_inertia.is_finite() {
            return Err(Status::NonFinite);
        }
        if m <= 0. || inertia.inv_principal_inertia.min_element() <= 0. {
            return Err(Status::InvalidInertia);
        }
        let center = (body.position() * body.local_center_of_mass()).as_dvec3();
        let p = body.linvel().as_dvec3() * m;
        let omega = body.angvel().as_dvec3();
        let axes = (*body.rotation() * inertia.principal_inertia_local_frame).as_dquat();
        let spin = axes * ((axes.conjugate() * omega) / inertia.inv_principal_inertia.as_dvec3());
        angular += spin + center.cross(p);
        energy += 0.5 * (p.dot(body.linvel().as_dvec3()) + omega.dot(spin));
        first_moment += center * m;
        mass += m;
        momentum += p;
    }
    let center = first_moment / mass;
    angular -= origin.unwrap_or(center).cross(momentum);
    if !center.is_finite() || !momentum.is_finite() || !angular.is_finite() || !energy.is_finite() {
        return Err(Status::NonFinite);
    }
    Ok(Totals {
        mass_kg: mass,
        com_m: center.to_array(),
        momentum_ns: momentum.to_array(),
        angular_momentum_nms: angular.to_array(),
        kinetic_j: energy,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        WorldConfig,
        damage::{DamageConfig, substeps::Samples},
        headless_app_with_damage,
        materials::MaterialRegistry,
        robotics::{MK1, Robot},
    };

    fn roll() -> App {
        let registry = MaterialRegistry::default();
        let robot = Robot::load(MK1, &registry).unwrap();
        let config =
            DamageConfig::from_json(include_str!("../../assets/damage/b05-roll.json")).unwrap();
        headless_app_with_damage(WorldConfig::forest(12345), registry, robot, config)
    }

    #[test]
    fn airborne_mk1_and_touchdown_include_both_solves_and_all_five_bodies() {
        let mut app = roll();
        let mut impact = None;
        for tick in 1..=120 {
            app.update();
            let audit = app.world().resource::<Samples>().balance;
            assert!(audit.valid(), "tick {tick} {audit:?}");
            let mass = f64::from(app.world().resource::<Robot>().mass());
            assert!((audit.before.mass_kg - mass).abs() < 1e-4);
            assert!((audit.after.mass_kg - mass).abs() < 1e-4);
            let gravity = f64::from(
                app.world()
                    .resource::<crate::sim_state::SimConfig>()
                    .gravity,
            );
            let dt = f64::from(crate::sim_state::DT);
            let weight = DVec3::NEG_Y * mass * gravity * dt;
            assert!(weight.abs_diff_eq(audit.gravity_impulse_ns.into(), 1e-5));
            if DVec3::from(audit.normal_impulse_ns).length() > 1. {
                impact = Some(audit);
                break;
            }
            let p =
                DVec3::from(audit.before.momentum_ns) + weight + DVec3::from(audit.user_impulse_ns);
            assert!(
                p.abs_diff_eq(audit.after.momentum_ns.into(), 0.005),
                "tick {tick} {audit:?}"
            );
            assert!(
                audit.angular_residual_nms.iter().all(|x| x.abs() < 0.1),
                "tick {tick} {audit:?}"
            );
        }
        let audit = impact.expect("controlled landing");
        assert!(audit.loss_j() > 0.);
        assert_eq!(audit.net_gain_j, 0.);
        assert!(audit.normal_impulse_ns[1] > 0.);
    }

    #[test]
    fn incomplete_mass_changing_and_nonfinite_data_cannot_supply_energy() {
        let mut audit = Balance::default();
        assert!(!audit.valid());
        audit.before.mass_kg = 112.;
        audit.after.mass_kg = 106.;
        audit.before.kinetic_j = 55.;
        audit.close();
        assert_eq!(audit.status, Status::MassChanged);
        assert_eq!(audit.loss_j(), 0.);
        audit.after.mass_kg = 112.;
        audit.normal_impulse_ns[1] = f64::NAN;
        audit.close();
        assert_eq!(audit.status, Status::NonFinite);
        assert_eq!(audit.loss_j(), 0.);
        audit.normal_impulse_ns[1] = 1.;
        audit.after.kinetic_j = 62.;
        audit.close();
        assert_eq!(audit.net_gain_j, 7.);
        assert_eq!(audit.loss_j(), 0.);
    }
}
