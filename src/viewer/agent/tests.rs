//! Real local transport and full viewer schedule, with no window or GPU required.
use super::*;
use rusty_engine::agent::{Episode, link::Client};
use std::{
    thread,
    time::{Duration, Instant},
};

fn setup() -> (App, String, Client) {
    let mut app = super::super::test_viewer(WorldConfig::forest(12345));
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

#[test]
fn approved_actions_match_the_headless_episode_across_the_ford() {
    let (mut app, _, mut client) = setup();
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(status["controller"], "pending");
    assert_eq!(status["mode"], "attach");
    assert_eq!(status["viewer_seed"], "12345");
    assert_eq!(
        call(&mut app, &mut client, reset(&status)).unwrap_err()["code"],
        "approval_required"
    );
    approve(&mut app);
    let status = call(&mut app, &mut client, json!("Status")).unwrap();
    assert_eq!(status["controller"], "approved");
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

#[test]
fn takeover_during_motion_cancels_remaining_ticks_and_releases_the_controller() {
    let (mut app, name, mut client) = setup();
    approve(&mut app);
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
    let mut next = Client::connect(&name).unwrap();
    let fresh = call(&mut app, &mut next, json!("Status")).unwrap();
    assert_eq!(fresh["controller"], "pending");
    assert_ne!(fresh["instance_id"], status["instance_id"]);
    assert_eq!(fresh["interrupted_ticks"], 3);
    assert_eq!(fresh["last_stop_tick"], 3);
    assert_eq!(fresh["next_op"], 1);
    assert!(fresh["episode_id"].is_null());
    approve(&mut app);
    assert_eq!(
        call(&mut app, &mut next, step(&state)).unwrap_err()["code"],
        "stale_instance"
    );
    drop(next);
    pump(&mut app, |w| !w.resource::<AgentPanel>().connected);
    assert_eq!(app.world().resource::<SimControl>().tick, 3);
    assert!(app.world().resource::<SimControl>().paused);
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
