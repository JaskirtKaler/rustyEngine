//! Real local transport and full viewer schedule, with no window or GPU required.
use super::*;
use bevy_rapier3d::prelude::{ImpulseJoint, RapierContextJoints};
use rusty_engine::{
    agent::{Episode, link::Client, session::SENSOR_RESET_SEED},
    damage::{DamageConfig, DamageState, Detached, Part},
    materials::MaterialRegistry,
    robotics::{MK1, Robot},
};
use std::{
    thread,
    time::{Duration, Instant},
};

fn setup() -> (App, String, Client) {
    setup_with_robot(Robot::default())
}

fn setup_with_robot(robot: Robot) -> (App, String, Client) {
    let mut app = super::super::test_viewer_with_robot(WorldConfig::forest(12345), robot);
    let name = format!("viewer-{:016x}", rand::random::<u64>());
    install(&mut app, name.clone()).unwrap();
    let client = Client::connect(&name).unwrap();
    (app, name, client)
}

fn pump(app: &mut App, done: impl Fn(&World) -> bool) {
    let start = Instant::now();
    while !done(app.world()) {
        assert!(
            start.elapsed() < Duration::from_secs(8),
            "viewer did not respond"
        );
        app.update();
        thread::yield_now();
    }
}

fn call(app: &mut App, client: &mut Client, cmd: Value) -> Result<Value, Value> {
    thread::scope(|scope| {
        let reply = scope.spawn(move || client.request(cmd).unwrap());
        pump(app, |_| reply.is_finished());
        reply.join().unwrap()
    })
}

fn approve(app: &mut App) {
    pump(app, |w| w.resource::<AgentPanel>().connected);
    app.world_mut().resource_mut::<AgentPanel>().decision = Some(true);
    app.update();
    assert!(app.world().resource::<SimControl>().paused);
}

fn reset(s: &Value) -> Value {
    json!({"Reset":{"op":s["next_op"],"expected_episode_id":s["episode_id"],
        "instance_id":s["instance_id"], "expected_tick":s["tick"],
        "task":"reach_north_v1","seed":"12345"}})
}

fn step(s: &Value) -> Value {
    json!({"Step":{"op":s["next_op"],"episode_id":s["episode_id"],
        "instance_id":s["instance_id"],"expected_tick":s["tick"],"throttle":1.0,"turn":0.0}})
}

// Inspect the actual egui text before tessellation. This catches rows clipped
// by the initial window height even when a Metal device is unavailable.
#[derive(Resource, Default)]
struct InspectorLabels(Vec<String>);

fn read_inspector_labels(
    clock: Res<SimControl>,
    output: Single<&bevy_egui::EguiFullOutput>,
    mut labels: ResMut<InspectorLabels>,
) {
    use bevy_egui::egui::Shape;
    if !matches!(clock.tick, 1308 | 84) {
        return;
    }
    labels.0.clear();
    for shape in &output.0.as_ref().unwrap().shapes {
        if let Shape::Text(text) = &shape.shape
            && shape.clip_rect.contains_rect(text.visual_bounding_rect())
        {
            labels.0.push(text.galley.text().to_owned());
        }
    }
}

#[test]
fn approved_actions_match_the_headless_episode_across_the_ford() {
    compare_attached_drive(Robot::default());
}

#[test]
fn mk1_viewer_matches_the_procedural_episode_across_the_ford() {
    compare_attached_drive(Robot::load(MK1, MaterialRegistry::reference()).unwrap());
}

fn compare_attached_drive(robot: Robot) {
    use bevy_egui::EguiPostUpdateSet;
    let imported = robot.imported();
    let (mut app, _, mut client) = setup_with_robot(robot);
    app.init_resource::<InspectorLabels>().add_systems(
        PostUpdate,
        read_inspector_labels
            .after(EguiPostUpdateSet::EndPass)
            .before(EguiPostUpdateSet::ProcessOutput),
    );
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(status, json!({"mode":"attach","controller":"pending"}));
    let error = call(&mut app, &mut client, reset(&status)).unwrap_err();
    assert_eq!(error["code"], "approval_required");
    assert_eq!(error["status"], status);
    approve(&mut app);
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(status["controller"], "approved");
    assert_eq!(status["profile"], "developer");
    assert_eq!(status["viewer_seed"], "12345");
    assert!(status.get("adapter").is_none() && status.get("engine_version").is_none());
    assert!(status["episode_id"].is_null());
    let mut wrong = reset(&status);
    wrong["Reset"]["seed"] = json!("1");
    assert_eq!(
        call(&mut app, &mut client, wrong).unwrap_err()["code"],
        "world_mismatch"
    );
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::KeyA);
    let mut state = call(&mut app, &mut client, reset(&status)).unwrap();
    assert_eq!(state["tick"], 0);
    let mut local = Episode::new(12345).unwrap();
    for action in 0..300 {
        let cmd = step(&state);
        state = call(&mut app, &mut client, cmd.clone()).unwrap();
        let reference = local
            .step(Action {
                throttle: 1.,
                turn: 0.,
            })
            .unwrap();
        assert_eq!(state["tick"], reference.snapshot.tick);
        if reference.snapshot.tick == 1308 {
            let labels = &app.world().resource::<InspectorLabels>().0;
            if imported {
                assert!(
                    labels
                        .iter()
                        .any(|s| s.contains("rover_mk1") && s.contains("112.0 kg")),
                    "{labels:?}"
                );
            }
            assert_eq!(
                labels.iter().filter(|s| *s == "mud · Wet").count(),
                4,
                "{labels:?}"
            );
            assert!(
                labels.iter().any(|s| s.starts_with("freshwater")),
                "{labels:?}"
            );
            assert!(
                labels
                    .iter()
                    .any(|s| s.contains("Synthetic · Low confidence")),
                "{labels:?}"
            );
        }
        assert_eq!(state["terminated"], reference.snapshot.terminated);
        assert_eq!(state["ticks_advanced"], reference.ticks_advanced);
        assert!((state["reward"].as_f64().unwrap() - reference.reward).abs() < 1e-4);
        let observed = &state["observation"];
        let expected = reference.snapshot.observation;
        assert_eq!(observed["lidar_valid"], json!(expected.lidar_valid));
        for (name, values) in [
            ("goal_right_forward_m", &expected.goal_right_forward_m[..]),
            ("lidar_m", &expected.lidar_m[..]),
        ] {
            for (index, &value) in values.iter().enumerate() {
                assert!(
                    (observed[name][index].as_f64().unwrap() - value as f64).abs() < 0.005,
                    "{name} at action {action}"
                );
            }
        }
        if action == 0 {
            assert_eq!(state["tick"], 12);
            assert_eq!(call(&mut app, &mut client, cmd).unwrap(), state);
            for (tick, error) in [(11, "tick_conflict"), (12, "capture_unavailable")] {
                let capture = json!({"Capture":{"episode_id":state["episode_id"],"expected_tick":tick,"view":"follow"}});
                assert_eq!(
                    call(&mut app, &mut client, capture).unwrap_err()["code"],
                    error
                );
            }
            let observe = json!({"Observe":{"episode_id":state["episode_id"]}});
            assert_eq!(
                call(&mut app, &mut client, observe).unwrap()["observation"],
                *observed
            );
            assert_eq!(app.world().resource::<SimControl>().tick, 12);
        }
        if reference.snapshot.terminated {
            break;
        }
    }
    assert_eq!(state["reason"], "goal");
    assert!(state["ticks_advanced"].as_u64().unwrap() < ACTION_TICKS);
    assert!(app.world().resource::<SimControl>().paused);
    assert_eq!(app.world().resource::<DriveInput>().throttle, 0.);
}

fn check_assembly(world: &mut World, loose: usize) {
    assert_eq!(world.resource::<DamageState>().detached_count(), loose);
    assert_eq!(world.query::<&Detached>().iter(world).count(), loose);
    assert_eq!(
        world.query::<&ImpulseJoint>().iter(world).count(),
        4 - loose
    );
    // New bodies enter Rapier on the first actual step after reset.
    if world.resource::<SimControl>().tick > 0 {
        let joints = world.query::<&RapierContextJoints>().single(world).unwrap();
        assert_eq!(joints.impulse_joints.len(), 4 - loose);
    }
}

fn interrupt_mk1_drop() -> (App, String, Value) {
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let (mut app, name, mut client) = setup_with_robot(robot);
    approve(&mut app);
    app.insert_resource(
        DamageConfig::from_json(include_str!("../../../tests/fixtures/d03_tick3.json")).unwrap(),
    );
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    let state = call(&mut app, &mut client, reset(&status)).unwrap();
    thread::scope(|scope| {
        let pending = scope.spawn(|| client.request(step(&state)));
        pump(&mut app, |w| w.resource::<SimControl>().tick >= 3);
        app.world_mut().resource_mut::<AgentPanel>().decision = Some(false);
        app.update();
        assert!(pending.join().unwrap().is_err());
    });
    assert_eq!(app.world().resource::<DriveInput>().throttle, 0.);
    assert!(app.world().resource::<SimControl>().paused);
    assert_eq!(app.world().resource::<SimControl>().tick, 3);
    check_assembly(app.world_mut(), 0);
    let damage = app.world().resource::<DamageState>();
    assert_eq!(damage.events().len(), 1);
    assert_eq!(damage.transitions().len(), 1);
    assert_eq!(damage.pending_count(), 1);
    let failed = damage.transitions().front().unwrap();
    assert_eq!(failed.part, Part::WheelFl);
    assert_eq!((failed.impact_tick, failed.effective_tick), (3, 4));
    (app, name, state)
}

#[test]
fn takeover_during_motion_cancels_remaining_ticks_and_releases_the_controller() {
    let (mut app, name, state) = interrupt_mk1_drop();
    let mut next = Client::connect(&name).unwrap();
    let fresh = call(&mut app, &mut next, json!("Status")).unwrap();
    assert_eq!(fresh, json!({"mode":"attach","controller":"pending"}));
    assert_eq!(app.world().resource::<AgentPanel>().last_stop, Some((3, 3)));
    approve(&mut app);
    let status = call(&mut app, &mut next, json!("Status")).unwrap();
    assert_ne!(status["instance_id"], state["instance_id"]);
    assert!(status.get("interrupted_ticks").is_none() && status.get("last_stop_tick").is_none());
    assert_eq!(status["next_op"], 1);
    assert!(status["episode_id"].is_null());
    assert_eq!(
        call(&mut app, &mut next, step(&state)).unwrap_err()["code"],
        "stale_instance"
    );
    drop(next);
    pump(&mut app, |w| !w.resource::<AgentPanel>().connected);
    assert_eq!(app.world().resource::<SimControl>().tick, 3);
    assert!(app.world().resource::<SimControl>().paused);
    assert_eq!(app.world().resource::<DamageState>().pending_count(), 1);

    // A manual single step applies the queued failure. None of the nine
    // remaining agent ticks may be completed by reconnecting or waiting.
    app.world_mut().resource_mut::<SimControl>().step_requested = true;
    app.update();
    assert_eq!(app.world().resource::<SimControl>().tick, 4);
    assert_eq!(app.world().resource::<DamageState>().pending_count(), 0);
    check_assembly(app.world_mut(), 1);
}

#[test]
fn viewer_limits_sensor_leases_even_when_the_relay_is_bypassed() {
    let (mut app, name, _) = interrupt_mk1_drop();
    let mut client = Client::connect_with_profile(&name, Profile::SensorsOnly).unwrap();
    let pending = json!({"mode":"attach","controller":"pending"});
    assert_eq!(
        call(&mut app, &mut client, json!("Status")).unwrap(),
        pending
    );
    let error = call(&mut app, &mut client, json!({"bad":1})).unwrap_err();
    assert_eq!(error["status"], pending);
    assert_eq!(error["code"], "approval_required");
    approve(&mut app);
    assert_eq!(
        app.world().resource::<AgentPanel>().profile,
        Some(Profile::SensorsOnly)
    );
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(status["profile"], "sensors_only");
    assert_eq!(status["tick"], 0);
    let check_privacy = |v: &Value| {
        for key in [
            "viewer_seed",
            "viewer_tick",
            "interrupted_ticks",
            "last_stop_tick",
            "adapter",
            "engine_version",
            "goal_right_forward_m",
            "imu_age_ticks",
            "settings",
            "reward",
        ] {
            assert!(!v.to_string().contains(key), "{key} in {v}");
        }
    };
    check_privacy(&status);
    let manual = json!({"Capture":{"episode_id":null,"expected_tick":3,"view":"first_person"}});
    let err = call(&mut app, &mut client, manual).unwrap_err();
    assert_eq!(err["code"], "reset_required");
    check_privacy(&err);
    // The real seed and a wrong guess must be indistinguishable.
    let mut command = reset(&status);
    let err = call(&mut app, &mut client, command.clone()).unwrap_err();
    assert_eq!(err["code"], "invalid_seed");
    command["Reset"]["seed"] = json!("33");
    assert_eq!(
        call(&mut app, &mut client, command.clone()).unwrap_err(),
        err
    );
    check_privacy(&err);
    command["Reset"]["seed"] = json!(SENSOR_RESET_SEED);
    let initial = call(&mut app, &mut client, command.clone()).unwrap();
    assert_eq!(app.world().resource::<WorldConfig>().seed, 12345);
    assert_eq!(initial, call(&mut app, &mut client, command).unwrap());
    let command = step(&initial);
    let stepped = call(&mut app, &mut client, command.clone()).unwrap();
    assert_eq!(stepped, call(&mut app, &mut client, command).unwrap());
    let observe = json!({"Observe":{"episode_id":stepped["episode_id"]}});
    let observed = call(&mut app, &mut client, observe).unwrap();
    for reply in [&initial, &stepped, &observed] {
        check_privacy(reply);
        let obs = reply["observation"].as_object().unwrap();
        assert_eq!(obs.len(), 3);
        assert!(obs.keys().all(|k| k.starts_with("lidar_")));
    }
    assert_eq!(stepped["observation"], observed["observation"]);
    let capture = |view: &str| {
        json!({"Capture":{
            "episode_id":stepped["episode_id"],"expected_tick":12,"view":view
        }})
    };
    capture::tests::mock_onboard_readback(&mut app);
    for view in ["follow", "overview", "ford_side"] {
        let err = call(&mut app, &mut client, capture(view)).unwrap_err();
        assert_eq!(err["code"], "view_forbidden");
        check_privacy(&err);
        assert!(!app.world().contains_resource::<capture::Capture>());
    }
    let image = call(&mut app, &mut client, capture("first_person")).unwrap();
    assert_eq!(image["view"], "first_person");
    assert_eq!(image["inspector_visible"], false);
    assert!(image["_png"].is_string());
    assert!(image["camera_position_m"].is_null() && image["camera_xyzw"].is_null());
    assert_eq!(app.world().resource::<SimControl>().tick, 12);

    // A new controller cannot inherit the old approval or replay its cache.
    drop(client);
    pump(&mut app, |w| !w.resource::<AgentPanel>().connected);
    app.world_mut().resource_mut::<AgentPanel>().sensors_only = true;
    app.update();
    let mut next = Client::connect(&name).unwrap();
    assert_eq!(next.profile(), Profile::SensorsOnly);
    assert_eq!(call(&mut app, &mut next, json!("Status")).unwrap(), pending);
    approve(&mut app);
    let err = call(&mut app, &mut next, step(&initial)).unwrap_err();
    assert_eq!(err["code"], "stale_instance");
    check_privacy(&err);
    assert_eq!(app.world().resource::<SimControl>().tick, 12);
}

#[test]
fn interrupted_sensor_capture_is_revoked_before_developer_reconnect() {
    let mut app =
        super::super::test_viewer_with_robot(WorldConfig::forest(12345), Robot::default());
    let name = format!("sensor-{:016x}", rand::random::<u64>());
    install(&mut app, name.clone()).unwrap();
    capture::tests::mock_onboard_readback(&mut app);
    let mut client = Client::connect_with_profile(&name, Profile::SensorsOnly).unwrap();
    approve(&mut app);
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    let mut cmd = reset(&status);
    cmd["Reset"]["seed"] = json!(SENSOR_RESET_SEED);
    let state = call(&mut app, &mut client, cmd).unwrap();
    let capture = json!({"Capture":{
        "episode_id":state["episode_id"],"expected_tick":0,"view":"first_person"
    }});
    thread::scope(|scope| {
        let reply = scope.spawn(|| client.request(capture));
        pump(&mut app, |world| {
            world.contains_resource::<capture::Capture>()
        });
        app.world_mut().resource_mut::<AgentPanel>().decision = Some(false);
        app.update();
        assert!(reply.join().unwrap().is_err());
    });
    assert!(!app.world().contains_resource::<capture::Capture>());
    assert_eq!(app.world().resource::<SimControl>().tick, 0);
    assert!(app.world().resource::<SimControl>().paused);
    let mut next = Client::connect(&name).unwrap();
    let pending = call(&mut app, &mut next, json!("Status")).unwrap();
    assert_eq!(pending, json!({"mode":"attach","controller":"pending"}));
    approve(&mut app);
    let status = call(&mut app, &mut next, json!("Status")).unwrap();
    assert_eq!(status["profile"], "developer");
    assert_ne!(status["instance_id"], state["instance_id"]);
    assert!(status["episode_id"].is_null());
}

#[test]
fn mk1_reset_cancels_pending_failure_and_replays_the_same_impact() {
    let (mut app, name, _) = interrupt_mk1_drop();
    let load = app.world().resource::<DamageState>().transitions()[0].measured_ns;
    let mut client = Client::connect(&name).unwrap();
    approve(&mut app);
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    let start = call(&mut app, &mut client, reset(&status)).unwrap();
    assert_eq!(start["tick"], 0);
    assert_eq!(start["observation"]["lidar_age_ticks"], -1);
    assert_eq!(start["observation"]["imu_age_ticks"], -1);
    let damage = app.world().resource::<DamageState>();
    assert!(damage.events().is_empty() && damage.transitions().is_empty());
    assert_eq!(damage.pending_count(), 0);
    check_assembly(app.world_mut(), 0);
    let (first, state) = thread::scope(|scope| {
        let pending = scope.spawn(|| client.request(step(&start)).unwrap());
        pump(&mut app, |w| w.resource::<SimControl>().tick >= 1);
        let damage = app.world().resource::<DamageState>();
        let first = (
            app.world().resource::<SimControl>().tick,
            damage.transitions().len(),
            damage.detached_count(),
        );
        pump(&mut app, |_| pending.is_finished());
        (first, pending.join().unwrap().unwrap())
    });
    assert_eq!(first, (1, 0, 0));
    assert_eq!(state["ticks_advanced"], 12);
    assert_eq!(state["observation"].as_object().unwrap().len(), 7);
    assert_eq!(call(&mut app, &mut client, step(&start)).unwrap(), state);
    capture::tests::mock_onboard_readback(&mut app);
    for _ in 0..2 {
        let observe = json!({"Observe":{"episode_id":state["episode_id"]}});
        assert_eq!(
            call(&mut app, &mut client, observe).unwrap()["observation"],
            state["observation"]
        );
        let capture = json!({"Capture":{"episode_id":state["episode_id"],"expected_tick":12,"view":"first_person"}});
        let image = call(&mut app, &mut client, capture).unwrap();
        assert_eq!(image["tick"], 12);
        assert_eq!(image["inspector_visible"], false);
        assert!(image["camera_position_m"].is_null() && image["camera_xyzw"].is_null());
        assert!(image["_png"].is_string());
    }
    check_assembly(app.world_mut(), 1);
    let damage = app.world().resource::<DamageState>();
    assert_eq!(app.world().resource::<SimControl>().tick, 12);
    assert_eq!(damage.events().len(), 1);
    assert_eq!(damage.transitions().len(), 1);
    assert_eq!(damage.pending_count(), 0);
    let failed = damage.transitions().front().unwrap();
    assert_eq!(failed.part, Part::WheelFl);
    assert_eq!((failed.impact_tick, failed.effective_tick), (3, 4));
    assert!((failed.measured_ns - load).abs() < 0.001);
}

#[test]
fn inspector_grants_control_and_escape_returns_it_without_a_reset() {
    use bevy_egui::{EguiInput, egui};
    let (mut app, _, mut client) = setup();
    pump(&mut app, |w| w.resource::<AgentPanel>().connected);
    app.update();
    // Press and release on Allow control in the display-free inspector.
    let pos = egui::pos2(105., 162.);
    for pressed in [true, false] {
        let world = app.world_mut();
        let mut input = world.query::<&mut EguiInput>().single_mut(world).unwrap();
        input.events.push(egui::Event::PointerMoved(pos));
        input.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::default(),
        });
        app.update();
    }
    let tick = app.world().resource::<SimControl>().tick;
    app.update();
    assert!(app.world().resource::<AgentPanel>().approved);
    assert!(tick > 0);
    let manual = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(manual["viewer_tick"], tick);
    assert_eq!(manual["tick"], 0);
    let capture = json!({"Capture":{"episode_id":null,"expected_tick":tick,"view":"overview"}});
    assert_eq!(
        call(&mut app, &mut client, capture).unwrap_err()["code"],
        "capture_unavailable"
    );
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::Escape);
    app.update();
    assert!(!app.world().resource::<AgentPanel>().connected);
    assert!(app.world().resource::<SimControl>().paused);
    assert_eq!(app.world().resource::<SimControl>().tick, tick);
}

#[test]
fn mk1_damage_inspector_shows_effective_ticks_and_synthetic_limits() {
    use bevy_egui::EguiPostUpdateSet;
    let (mut app, _, mut client) =
        setup_with_robot(Robot::load(MK1, MaterialRegistry::reference()).unwrap());
    app.init_resource::<InspectorLabels>()
        .insert_resource(
            DamageConfig::from_json(include_str!("../../../assets/damage/d03-corner.json"))
                .unwrap(),
        )
        .add_systems(
            PostUpdate,
            read_inspector_labels
                .after(EguiPostUpdateSet::EndPass)
                .before(EguiPostUpdateSet::ProcessOutput),
        );
    approve(&mut app);
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    let mut state = call(&mut app, &mut client, reset(&status)).unwrap();
    for _ in 0..7 {
        let mut cmd = step(&state);
        cmd["Step"]["throttle"] = json!(0.);
        state = call(&mut app, &mut client, cmd).unwrap();
    }
    assert_eq!(state["tick"], 84);
    app.update();
    let labels = &app.world().resource::<InspectorLabels>().0;
    for expected in [
        "SYNTHETIC LIMITS",
        "2.00 m drop onto granite rock",
        "3 wheels attached",
        "106.0 kg",
        "hit #77",
        "active #78",
        "Wheel detached",
        "190.00 N·s limit",
        "Sensor bracket",
        "Camera +12°",
    ] {
        assert!(
            labels.iter().any(|s| s.contains(expected)),
            "{expected} missing from {labels:?}"
        );
    }
}
