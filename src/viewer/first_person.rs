//! Shared optics for the desktop preview and the independent MCP image.
use bevy::prelude::*;
use rusty_engine::{damage::DamageState, robotics::Robot};

/// Use the post-physics chassis transform, including the grade and body roll.
/// Parenting a camera to a rigid body changes the ECS layout used by Rapier.
pub fn pose(rover: &Transform, robot: &Robot, damage: &DamageState) -> Transform {
    *rover * damage.camera(robot)
}

pub fn projection() -> Projection {
    Projection::Perspective(PerspectiveProjection {
        fov: 64_f32.to_radians(),
        near: 0.05,
        ..default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::viewer::{Orbit, test_viewer};
    use rusty_engine::{
        WorldConfig,
        plugins::{forest_view::ViewSettings, robot::Rover},
        sim_state::SimControl,
    };

    #[test]
    fn mount_respects_the_full_chassis_basis() {
        let body = Transform::from_xyz(5., 4., -3.).with_rotation(Quat::from_euler(
            EulerRot::YXZ,
            1.5,
            0.3,
            -0.2,
        ));
        let camera = pose(&body, &Robot::default(), &DamageState::default());
        let local = body.rotation.inverse() * (camera.translation - body.translation);
        assert!(local.abs_diff_eq(Vec3::new(0., 0.44, -0.65), 1e-5));
        assert!(camera.right().abs_diff_eq(*body.right(), 1e-5));
        assert!((camera.forward().dot(*body.up()) + 9_f32.to_radians().sin()).abs() < 1e-5);
    }

    #[test]
    fn desktop_preview_preserves_orbit_and_tracks_the_respawned_body() {
        let mut app = test_viewer(WorldConfig::forest(12345));
        let w = app.world_mut();
        w.resource_mut::<SimControl>().paused = true;
        let camera = w.query_filtered::<Entity, With<Orbit>>().single(w).unwrap();
        w.get_mut::<Orbit>(camera).unwrap().pan = Vec3::X * 5.;
        app.update();
        let orbit = *app.world().get::<Transform>(camera).unwrap();
        app.world_mut().resource_mut::<ViewSettings>().first_person = true;
        app.update();
        let w = app.world_mut();
        let actual = *w.get::<Transform>(camera).unwrap();
        assert_eq!(
            actual,
            pose(
                w.query_filtered::<&Transform, With<Rover>>()
                    .single(w)
                    .unwrap(),
                &Robot::default(),
                &DamageState::default(),
            )
        );
        assert_ne!(orbit, actual);
        let Projection::Perspective(view) = w.get::<Projection>(camera).unwrap() else {
            panic!()
        };
        assert!((view.fov.to_degrees() - 64.).abs() < 1e-4);
        w.resource_mut::<ViewSettings>().first_person = false;
        app.update();
        let w = app.world_mut();
        assert_eq!(w.get::<Transform>(camera), Some(&orbit));
        let Projection::Perspective(view) = w.get::<Projection>(camera).unwrap() else {
            panic!()
        };
        assert_eq!(view.fov, PerspectiveProjection::default().fov);
        w.resource_mut::<ViewSettings>().first_person = true;
        w.resource_mut::<SimControl>().reset_requested = true;
        app.update();
        let w = app.world_mut();
        let expected = pose(
            w.query_filtered::<&Transform, With<Rover>>()
                .single(w)
                .unwrap(),
            &Robot::default(),
            &DamageState::default(),
        );
        assert_eq!(w.get::<Transform>(camera), Some(&expected));
        assert_eq!(w.resource::<SimControl>().tick, 0);
    }
}
