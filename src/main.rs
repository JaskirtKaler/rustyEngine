//! Native desktop entry point and finite, unpaced headless rollouts.
use bevy::prelude::*;
use bevy_rapier3d::prelude::Velocity;
use rusty_engine::{
    headless_app_with,
    plugins::{
        robot::{DriveInput, DriveTelemetry, Rover},
        sensors::LidarScan,
    },
    sim_state::{HZ, SimControl},
    world::{Environment, WorldConfig},
};

const USAGE: &str = "rusty-engine [--world track|forest] [--seed N] [--diagnostics]
             [--agent-endpoint NAME (requires agent-viewer and --world forest)]
             [--headless [--steps N] [--throttle -1..1] [--turn -1..1]]
  Default headless run: 600 ticks, no motor input. Positive turn steers right.";

enum Mode {
    Help,
    #[cfg(feature = "viewer")]
    Viewer(WorldConfig, bool, Option<String>),
    Headless {
        config: WorldConfig,
        diagnostics: bool,
        steps: u64,
        drive: DriveInput,
    },
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Mode, String> {
    let mut config = WorldConfig::default();
    let mut diagnostics = false;
    let mut endpoint = None;
    let mut steps = 600;
    let mut drive = DriveInput::default();
    let mut headless = false;
    let mut has_action = false;
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--headless" => headless = true,
            "--diagnostics" => diagnostics = true,
            "--agent-endpoint" => {
                if !cfg!(feature = "agent-viewer") {
                    return Err("Build the desktop viewer with --features agent-viewer".into());
                }
                if endpoint.is_some() {
                    return Err("Choose a single viewer endpoint".into());
                }
                endpoint = Some(args.next().ok_or("Expected an endpoint name")?);
            }
            "--world" => {
                config.environment = match args.next().as_deref() {
                    Some("track") => Environment::Track,
                    Some("forest") => Environment::Forest,
                    _ => return Err("Choose --world track or --world forest".into()),
                };
            }
            "--seed" => {
                config.seed = args
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("Expected an unsigned 64-bit seed")?
            }
            "--help" | "-h" => return Ok(Mode::Help),
            "--steps" | "--throttle" | "--turn" => {
                has_action = true;
                let raw = args
                    .next()
                    .ok_or_else(|| format!("Missing value for {flag}"))?;
                if flag == "--steps" {
                    steps = raw.parse().map_err(|_| "Expected an unsigned step count")?;
                } else {
                    let value = raw
                        .parse::<f32>()
                        .ok()
                        .filter(|v| (-1.0..=1.0).contains(v))
                        .ok_or_else(|| format!("{flag} must be between -1 and 1"))?;
                    if flag == "--throttle" {
                        drive.throttle = value;
                    } else {
                        drive.turn = value;
                    }
                }
            }
            _ => return Err(format!("Unknown option {flag}")),
        }
    }
    if endpoint.is_some() && (headless || config.environment != Environment::Forest) {
        return Err("--agent-endpoint requires a desktop --world forest run".into());
    }
    if headless {
        return Ok(Mode::Headless {
            config,
            diagnostics,
            steps,
            drive,
        });
    }
    if has_action {
        return Err("Rollout options require --headless".into());
    }
    #[cfg(feature = "viewer")]
    return Ok(Mode::Viewer(config, diagnostics, endpoint));
    #[cfg(not(feature = "viewer"))]
    Err("Viewer disabled in this build. Pass --headless".into())
}

fn main() -> AppExit {
    match parse_args(std::env::args().skip(1)) {
        Ok(Mode::Help) => println!("{USAGE}"),
        Ok(Mode::Headless {
            config,
            diagnostics,
            steps,
            drive,
        }) => run_rollout(config, diagnostics, steps, drive),
        #[cfg(feature = "viewer")]
        Ok(Mode::Viewer(config, diagnostics, endpoint)) => {
            return viewer::run(config, diagnostics, endpoint);
        }
        Err(message) => {
            eprintln!("{message}\n{USAGE}");
            return AppExit::from(2);
        }
    }
    AppExit::Success
}

/// Run at CPU speed. Startup happens before the first action or measured tick.
fn run_rollout(config: WorldConfig, diagnostics: bool, steps: u64, drive: DriveInput) {
    let mut app = headless_app_with(config);
    app.insert_resource(drive);
    for _ in 0..steps {
        app.update();
    }
    let world = app.world_mut();
    if config.environment == Environment::Forest {
        println!(
            "world=forest seed={} version={}",
            config.seed, config.version
        );
    }
    if diagnostics {
        let drive = world
            .query::<&DriveTelemetry>()
            .single(world)
            .expect("one rover");
        println!(
            "forward_mps={:.3} yaw_right_deg_s={:.2} grade_pct={:.1} water_depth_m={:.3} loaded_wheels={}",
            drive.forward_speed,
            drive.yaw_rate.to_degrees(),
            100. * drive.grade,
            drive.water_depth,
            drive.loaded_wheels
        );
        let chunks = world.resource::<rusty_engine::plugins::streaming::PhysicsChunks>();
        println!(
            "chunks={} peak_chunks={} colliders={} generated={} jobs=0 max_generation={:?} max_stream={:?}",
            chunks.len(),
            chunks.peak_chunks,
            chunks.colliders(),
            chunks.generated,
            chunks.max_generation,
            chunks.max_update
        );
    }
    let tick = world.resource::<SimControl>().tick;
    let scan = world.resource::<LidarScan>().min_max().map_or_else(
        || "unavailable".to_owned(),
        |(min, max)| format!("[{min:.3}, {max:.3}]"),
    );
    let (pose, velocity) = world
        .query_filtered::<(&Transform, &Velocity), With<Rover>>()
        .single(world)
        .expect("one rover");
    println!(
        "ticks={tick} seconds={:.4} position_m={:.4?} velocity_mps={:.4?} lidar_min_max_m={scan}",
        tick as f64 / HZ as f64,
        pose.translation.to_array(),
        velocity.linear.to_array(),
    );
}

#[cfg(feature = "viewer")]
mod viewer {
    #[cfg(feature = "agent-viewer")]
    mod agent;
    #[cfg(feature = "agent-viewer")]
    mod capture;
    mod first_person;
    use super::*;
    use bevy::camera::visibility::RenderLayers;
    use bevy::gizmos::config::{DefaultGizmoConfigGroup, GizmoConfigStore};
    use bevy::input::mouse::{
        AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollPixelsPerLine,
    };
    use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext, input::EguiWantsInput};
    use bevy_rapier3d::prelude::RapierDebugRenderPlugin;
    use rusty_engine::{
        CoreSimPlugin,
        plugins::{
            forest_view::ViewSettings, robot::RobotViewPlugin, sensors::SensorViewPlugin,
            terrain::TerrainViewPlugin, ui::InspectorUiPlugin,
        },
    };

    pub fn run(config: WorldConfig, diagnostics: bool, endpoint: Option<String>) -> AppExit {
        // Bevy would panic during startup if a sandbox hides all Metal devices.
        #[cfg(all(feature = "agent-viewer", target_os = "macos"))]
        if endpoint.is_some() && objc2_metal::MTLCopyAllDevices().is_empty() {
            eprintln!(
                "This session has no Metal GPU. Start the forest viewer in Mac Terminal, then connect the MCP agent to that window."
            );
            return AppExit::error();
        }
        if config.environment == Environment::Forest {
            println!(
                "world=forest seed={} version={}",
                config.seed, config.version
            );
        }
        let mut app = App::new();
        app.insert_resource(config)
            .insert_resource(rusty_engine::plugins::forest_view::ViewSettings {
                diagnostics,
                ..default()
            })
            .add_plugins(DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "Rusty Engine  /  Rover lab".into(),
                    resolution: (1360, 840).into(),
                    ..default()
                }),
                ..default()
            }))
            .add_plugins(ViewerPlugin);
        #[cfg(feature = "agent-viewer")]
        if let Some(name) = endpoint
            && let Err(error) = agent::install(&mut app, name)
        {
            eprintln!("Could not start the viewer endpoint: {error}");
            return AppExit::error();
        }
        #[cfg(not(feature = "agent-viewer"))]
        let _ = endpoint;
        app.run()
    }

    struct ViewerPlugin;

    impl Plugin for ViewerPlugin {
        fn build(&self, app: &mut App) {
            let orbit = orbit_camera.before(rusty_engine::plugins::forest_view::VisualStream);
            #[cfg(feature = "agent-viewer")]
            let orbit = orbit.run_if(not(capture::active));
            app.insert_resource(ClearColor(Color::srgb_u8(38, 49, 61)))
                .add_plugins((
                    CoreSimPlugin,
                    TerrainViewPlugin,
                    RobotViewPlugin,
                    SensorViewPlugin,
                    RapierDebugRenderPlugin {
                        enabled: false,
                        ..default()
                    },
                    InspectorUiPlugin,
                ))
                .add_systems(Startup, setup_view)
                .add_systems(Update, orbit);
        }
    }

    #[derive(Component)]
    struct Orbit {
        yaw: f32,
        pitch: f32,
        radius: f32,
        pan: Vec3,
    }

    impl Default for Orbit {
        fn default() -> Self {
            Self {
                yaw: 0.40,
                pitch: 0.63,
                radius: 12.0,
                pan: Vec3::ZERO,
            }
        }
    }

    /// Light the track from the side to make slopes and wheel contact readable.
    fn setup_view(
        mut commands: Commands,
        config: Res<WorldConfig>,
        mut egui: ResMut<EguiGlobalSettings>,
        mut gizmos: ResMut<GizmoConfigStore>,
    ) {
        commands.insert_resource(GlobalAmbientLight {
            color: Color::srgb_u8(215, 233, 255),
            brightness: 500.0,
            ..default()
        });
        commands.spawn((
            DirectionalLight {
                illuminance: 14_000.0,
                shadow_maps_enabled: true,
                ..default()
            },
            Transform::from_xyz(6.0, 10.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
        ));
        // Both Rapier wireframes and the LiDAR rays use the default gizmo
        // group. Only the operator's camera sees this second layer and egui.
        egui.auto_create_primary_context = false;
        gizmos
            .config_mut::<DefaultGizmoConfigGroup>()
            .0
            .render_layers = RenderLayers::layer(1);
        let mut desktop = commands.spawn((
            Camera3d::default(),
            Orbit::default(),
            PrimaryEguiContext,
            RenderLayers::layer(0).with(1),
        ));
        if config.environment == Environment::Forest {
            desktop.insert(DistanceFog::default());
            commands.insert_resource(ClearColor(rusty_engine::plugins::forest_view::SKY));
        }
    }

    #[derive(bevy::ecs::system::SystemParam)]
    struct CameraInput<'w> {
        keys: Res<'w, ButtonInput<KeyCode>>,
        ui: Res<'w, EguiWantsInput>,
        buttons: Res<'w, ButtonInput<MouseButton>>,
        motion: Res<'w, AccumulatedMouseMotion>,
        scroll: Res<'w, AccumulatedMouseScroll>,
        pixels: Res<'w, MouseScrollPixelsPerLine>,
    }

    /// The mounted view copies the full chassis pose. Orbit keeps its own
    /// pan and zoom while the operator looks through the rover camera.
    fn orbit_camera(
        mut camera: Single<(&mut Transform, &mut Orbit, &mut Projection), Without<Rover>>,
        rover: Single<(&Transform, Ref<Rover>)>,
        input: CameraInput,
        config: Res<WorldConfig>,
        mut settings: ResMut<ViewSettings>,
        mut saved_projection: Local<Option<Projection>>,
    ) {
        let (pose, orbit, projection) = &mut *camera;
        let (rover, body) = rover.into_inner();
        let keyboard = !input.ui.wants_any_keyboard_input();
        if keyboard && input.keys.just_pressed(KeyCode::KeyV) {
            settings.first_person = !settings.first_person;
        }
        if settings.first_person {
            if body.is_added() {
                **orbit = Orbit::default();
            }
            if saved_projection.is_none() {
                *saved_projection = Some(std::mem::replace(
                    &mut **projection,
                    first_person::projection(),
                ));
            }
            **pose = first_person::pose(rover);
            return;
        }
        if let Some(saved) = saved_projection.take() {
            **projection = saved;
        }
        // Recenter before the stream selects tiles. Ignore any accumulated
        // drag or zoom from the previous episode in this frame.
        if body.is_added() || input.keys.just_pressed(KeyCode::KeyF) && keyboard {
            **orbit = Orbit::default();
        } else if !input.ui.wants_any_pointer_input() {
            let delta = input.motion.delta;
            if input.buttons.pressed(MouseButton::Right) {
                orbit.yaw -= delta.x * 0.005;
                orbit.pitch = (orbit.pitch + delta.y * 0.005).clamp(0.10, 1.54);
            }
            if input.buttons.pressed(MouseButton::Middle)
                || input.buttons.pressed(MouseButton::Left)
            {
                let scale = 0.0013 * orbit.radius;
                let rotation = Quat::from_rotation_y(orbit.yaw);
                orbit.pan -= rotation * Vec3::new(delta.x, 0.0, delta.y) * scale;
            }
            let zoom = input.scroll.to_lines(&input.pixels).delta.y;
            orbit.radius = (orbit.radius * (-zoom * 0.10).exp()).clamp(2.5, 55.0);
        }

        let heading = Quat::from_rotation_y(orbit.yaw);
        pose.rotation = heading * Quat::from_rotation_x(-orbit.pitch);
        // Leave space on the left for the inspector and ahead for the road.
        let focus =
            rover.translation + orbit.pan + heading * Vec3::new(-0.17, 0.0, -0.14) * orbit.radius;
        pose.translation = focus + pose.rotation * Vec3::Z * orbit.radius;
        if config.environment == Environment::Forest {
            let p = pose.translation;
            let ground = config.sample(p.x, p.z);
            pose.translation.y = p.y.max(ground.water.unwrap_or(ground.height) + 0.8);
        }
    }

    /// Exercise the viewer schedule and egui paint output without a GPU.
    #[cfg(test)]
    fn test_viewer(config: WorldConfig) -> App {
        use bevy::{
            gizmos::GizmoPlugin, input::InputPlugin, shader::Shader, time::TimeUpdateStrategy,
        };
        let mut app = App::new();
        app.insert_resource(config)
            .add_plugins((
                MinimalPlugins,
                TransformPlugin,
                InputPlugin,
                WindowPlugin::default(),
                AssetPlugin::default(),
                bevy::mesh::MeshPlugin,
                GizmoPlugin,
            ))
            .init_asset::<StandardMaterial>()
            .init_asset::<Image>()
            .init_asset::<Shader>()
            .add_plugins(ViewerPlugin)
            .insert_resource(TimeUpdateStrategy::FixedTimesteps(4));
        app.finish();
        app.cleanup();
        app.update();
        app
    }

    #[test]
    fn viewer_systems_build_the_scene_and_inspector() {
        use bevy_egui::EguiRenderOutput;
        let mut app = test_viewer(WorldConfig::default());
        app.world_mut().resource_mut::<SimControl>().debug = true;
        app.world_mut()
            .resource_mut::<bevy_rapier3d::prelude::DebugRenderContext>()
            .enabled = true;
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .press(KeyCode::KeyW);
        for _ in 0..HZ / 4 {
            app.update();
        }
        let world = app.world_mut();
        assert_eq!(world.resource::<DriveInput>().throttle, 1.0);
        assert!(world.query::<&Mesh3d>().iter(world).count() > 10);
        let (camera, ui) = world
            .query_filtered::<(&Transform, &EguiRenderOutput), With<Camera3d>>()
            .single(world)
            .unwrap();
        assert!(camera.translation.y > 1.);
        assert!(!ui.paint_jobs.is_empty());

        let position = |world: &mut World| {
            world
                .query_filtered::<&Transform, With<Rover>>()
                .single(world)
                .unwrap()
                .translation
        };
        let mut reference = rusty_engine::headless_app();
        reference.world_mut().resource_mut::<DriveInput>().throttle = 1.0;
        for _ in 0..HZ {
            reference.update();
        }
        assert_eq!(world.resource::<SimControl>().tick, HZ as u64);
        let (a, b) = (position(world), position(reference.world_mut()));
        assert!(a.distance(b) < 0.001, "viewer {a:?}, headless {b:?}");
        let expected = reference.world().resource::<LidarScan>().distances;
        for (seen, expected) in world.resource::<LidarScan>().distances.iter().zip(expected) {
            assert!((seen.unwrap() - expected.unwrap()).abs() < 0.005);
        }
        // Reset while playing. The previous frame's time must not leak into the new episode.
        let meshes = world.query::<&Mesh3d>().iter(world).count();
        world.resource_mut::<SimControl>().reset_requested = true;
        app.update();
        let world = app.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, 0);
        assert_eq!(world.query::<&Mesh3d>().iter(world).count(), meshes);
        app.update();
        assert_eq!(app.world().resource::<SimControl>().tick, 4);
    }

    #[test]
    fn shift_halves_steering_without_cutting_throttle_or_surviving_reset() {
        let mut app = test_viewer(WorldConfig::default());
        {
            let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
            keys.press(KeyCode::KeyW);
            keys.press(KeyCode::KeyD);
            keys.press(KeyCode::ShiftLeft);
        }
        for _ in 0..HZ / 4 {
            app.update();
        }
        let input = app.world().resource::<DriveInput>();
        assert_eq!((input.throttle, input.turn), (1., 0.5));
        let world = app.world_mut();
        let drive = world.query::<&DriveTelemetry>().single(world).unwrap();
        assert!(drive.yaw_rate > 0.1 && drive.forward_speed > 0.5);
        world
            .resource_mut::<ButtonInput<KeyCode>>()
            .release(KeyCode::ShiftLeft);
        app.update();
        assert_eq!(app.world().resource::<DriveInput>().turn, 1.);
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        app.update();
        let world = app.world_mut();
        let input = world.resource::<DriveInput>();
        assert_eq!((input.throttle, input.turn), (0., 0.));
        let drive = world.query::<&DriveTelemetry>().single(world).unwrap();
        assert!(drive.yaw_rate.abs() < 0.01 && drive.forward_speed.abs() < 0.01);
    }

    #[test]
    fn forest_camera_and_uploads_are_independent_of_physics() {
        use bevy::time::TimeUpdateStrategy;
        use rusty_engine::{
            plugins::{
                forest_view::{FADE_FRAMES, UPLOAD_BUDGET, ViewSettings, VisualChunks},
                streaming::PhysicsChunks,
            },
            world::{ChunkCoord, SPAWN},
        };
        let config = WorldConfig::forest(12345);
        let mut app = test_viewer(config);
        let mut reference = headless_app_with(config);
        let world = app.world_mut();
        let initial = world.resource::<VisualChunks>().mesh_count();
        let base_meshes = world.resource::<Assets<Mesh>>().len() - initial;
        let base_entities = world.query::<&Mesh3d>().iter(world).count() - initial;
        world
            .resource_mut::<ButtonInput<KeyCode>>()
            .press(KeyCode::KeyW);
        reference.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        use bevy::camera::visibility::VisibilityRange;
        let mut peak = (0, 0, 0);
        let mut check_assets = |world: &mut World| {
            let visuals = world.resource::<VisualChunks>();
            let count = visuals.levels.iter().sum::<usize>();
            let meshes = visuals.mesh_count();
            peak.0 = peak.0.max(count);
            peak.1 = peak.1.max(meshes);
            assert!(
                count <= 289
                    && meshes <= 3 * count + 2 * FADE_FRAMES * UPLOAD_BUDGET
                    && visuals.uploaded <= UPLOAD_BUDGET
            );
            let transitions = world.query::<&VisibilityRange>().iter(world).count();
            assert!(transitions <= 4 * FADE_FRAMES * UPLOAD_BUDGET);
            peak.2 = peak.2.max(transitions);
            assert_eq!(world.resource::<Assets<Mesh>>().len(), base_meshes + meshes);
            assert_eq!(
                world.query::<&Mesh3d>().iter(world).count(),
                base_entities + meshes
            );
        };
        let pose = |w: &mut World| {
            *w.query_filtered::<&Transform, With<Rover>>()
                .single(w)
                .unwrap()
        };
        for frame in 0..200 {
            let world = app.world_mut();
            let ticks = [4, 12, 20][frame % 3];
            world.insert_resource(TimeUpdateStrategy::FixedTimesteps(ticks));
            if frame == 40 || frame == 130 {
                let mut orbit = world.query::<&mut Orbit>().single_mut(world).unwrap();
                orbit.pan = Vec3::new(560., 0., -420.);
                orbit.radius = 50.;
            } else if frame == 90 {
                *world.query::<&mut Orbit>().single_mut(world).unwrap() = Orbit::default();
            }
            let mut settings = world.resource_mut::<ViewSettings>();
            settings.diagnostics = true;
            settings.distance = match frame {
                40..90 => 80.,
                130.. => 250.,
                _ => 200.,
            };
            settings.full = if (60..70).contains(&frame) {
                45.
            } else if frame < 90 {
                25.
            } else {
                10.
            };
            app.update();
            for _ in 0..ticks {
                reference.update();
            }
            let world = app.world_mut();
            check_assets(world);
            assert_eq!(
                world.resource::<SimControl>().tick,
                reference.world().resource::<SimControl>().tick
            );
            let (a, b) = (pose(world), pose(reference.world_mut()));
            assert!(
                a.translation.distance(b.translation) < 0.001,
                "frame {frame} {a:?} {b:?}"
            );
            assert!(a.rotation.angle_between(b.rotation) < 0.002);
            let expected = reference.world().resource::<LidarScan>().distances;
            for (seen, expected) in world.resource::<LidarScan>().distances.iter().zip(expected) {
                assert!((seen.unwrap() - expected.unwrap()).abs() < 0.005);
            }
            let coord = ChunkCoord::at(a.translation.xz());
            assert!(world.resource::<PhysicsChunks>().contains(coord));
            if frame == 80 || frame == 199 {
                assert!(!world.resource::<VisualChunks>().contains(coord));
            }
        }
        assert!(pose(app.world_mut()).translation.z < -42.);
        app.world_mut().resource_mut::<SimControl>().paused = true;
        for _ in 0..80 {
            app.update();
            check_assets(app.world_mut());
            let world = app.world_mut();
            if world.resource::<VisualChunks>().pending == 0
                && world.query::<&VisibilityRange>().iter(world).count() == 0
            {
                break;
            }
        }
        assert!(peak.2 > 0);
        let world = app.world_mut();
        assert_eq!(world.query::<&VisibilityRange>().iter(world).count(), 0);
        let cache = app.world().resource::<VisualChunks>();
        assert_eq!(cache.pending, 0);
        assert!(cache.levels.iter().all(|&n| n > 0));
        println!(
            "camera travel: peak {} tiles, {} unique terrain/prop/water meshes, longest CPU stream pass {:?}",
            peak.0, peak.1, cache.max_update
        );
        let world = app.world_mut();
        let old_epoch = world.resource::<PhysicsChunks>().epoch;
        world.resource_mut::<WorldConfig>().seed += 1;
        app.update();
        let world = app.world_mut();
        assert_eq!(world.resource::<SimControl>().tick, 0);
        assert_eq!(world.resource::<PhysicsChunks>().epoch, old_epoch + 1);
        let cache = world.resource::<VisualChunks>();
        assert_eq!(cache.levels.iter().sum::<usize>(), UPLOAD_BUDGET);
        assert!(cache.contains(ChunkCoord::at(SPAWN)));
        assert_eq!(
            world.query::<&Mesh3d>().iter(world).count(),
            base_entities + world.resource::<VisualChunks>().mesh_count()
        );
    }

    #[test]
    fn reset_recenters_the_view_and_releases_held_drive_commands() {
        use bevy_egui::{EguiInput, egui};
        use rusty_engine::plugins::forest_view::VisualChunks;
        use rusty_engine::world::{ChunkCoord, SPAWN};
        for config in [WorldConfig::default(), WorldConfig::forest(12345)] {
            let mut app = test_viewer(config);
            let camera = |w: &mut World| {
                *w.query_filtered::<&Transform, With<Orbit>>()
                    .single(w)
                    .unwrap()
            };
            let initial = camera(app.world_mut());
            for paused in [false, true] {
                let world = app.world_mut();
                world
                    .resource_mut::<ButtonInput<KeyCode>>()
                    .press(KeyCode::KeyW);
                let mut orbit = world.query::<&mut Orbit>().single_mut(world).unwrap();
                orbit.pan = Vec3::new(0., 0., -300.);
                orbit.yaw = 2.;
                orbit.radius = 34.;
                app.update();
                assert_eq!(app.world().resource::<DriveInput>().throttle, 1.);
                app.world_mut().resource_mut::<SimControl>().paused = paused;
                // Press and release inside the inspector's Reset episode
                // button, in egui points on the display-free test window.
                let pos = egui::pos2(265., 107.);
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
                assert!(app.world().resource::<SimControl>().reset_requested);
                app.update();
                let world = app.world_mut();
                assert!(!world.resource::<SimControl>().reset_requested);
                assert_eq!(world.resource::<SimControl>().tick, 0);
                assert_eq!(world.resource::<SimControl>().paused, paused);
                assert_eq!(camera(world), initial);
                if config.environment == Environment::Forest {
                    assert!(
                        world
                            .resource::<VisualChunks>()
                            .contains(ChunkCoord::at(SPAWN))
                    );
                }
                assert_eq!(world.resource::<DriveInput>().throttle, 0.);
                app.update();
                assert_eq!(app.world().resource::<DriveInput>().throttle, 0.);
                app.world_mut()
                    .resource_mut::<ButtonInput<KeyCode>>()
                    .release(KeyCode::KeyW);
                app.update();
            }
        }
    }
}
