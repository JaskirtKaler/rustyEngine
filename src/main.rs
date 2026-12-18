//! Native desktop entry point and finite, unpaced headless rollouts.
use bevy::prelude::*;
use bevy_rapier3d::prelude::Velocity;
use rusty_engine::{
    damage::{DamageConfig, DamageState},
    endurance::Snapshot,
    files, headless_app_with_damage,
    materials::{MaterialRegistry, SCHEMA_VERSION},
    plugins::{
        robot::{DriveInput, DriveTelemetry, Rover},
        sensors::LidarScan,
    },
    robotics::{MK1, Robot},
    sim_state::{HZ, SimControl},
    world::{Environment, WorldConfig},
};

const USAGE: &str = "rusty-engine [--world track|forest] [--seed N] [--diagnostics]
             [--materials PATH.json] [--robot rover_mk1|PATH/robot.toml]
             [--damage PATH.json] [--damage-log PATH.json [--overwrite-damage-log] (headless only)]
             [--load-endurance PATH.json [--rest-ticks N]] [--save-endurance NEW.json] (F07 headless)
             [--agent-endpoint NAME (requires agent-viewer and --world forest)]
             [--headless [--steps N] [--throttle -1..1] [--turn -1..1]]
  Default headless run: 600 ticks, no motor input. Positive turn steers right.";

#[derive(Default)]
struct DamageOptions {
    preset: DamageConfig,
    log: Option<String>,
    overwrite_log: bool,
    load: Option<String>,
    save: Option<String>,
    rest_ticks: Option<u64>,
}

enum Mode {
    Help,
    #[cfg(feature = "viewer")]
    Viewer(
        WorldConfig,
        MaterialRegistry,
        Box<Robot>,
        Box<DamageConfig>,
        bool,
        Option<String>,
    ),
    Headless {
        config: WorldConfig,
        materials: MaterialRegistry,
        robot: Box<Robot>,
        damage: Box<DamageOptions>,
        diagnostics: bool,
        steps: u64,
        drive: DriveInput,
    },
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Mode, String> {
    let mut config = WorldConfig::default();
    let mut materials = MaterialRegistry::default();
    let mut robot_path = None;
    let mut damage = DamageOptions::default();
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
            "--damage" => {
                if damage.preset.enabled() {
                    return Err("Choose one --damage preset".into());
                }
                let path = args.next().ok_or("Expected a damage preset path")?;
                let raw = files::read_config(&path)?;
                damage.preset = DamageConfig::from_json(&raw)
                    .map_err(|e| format!("{}: {e}", files::label(path.as_ref())))?;
            }
            "--damage-log" => {
                let path = args.next().ok_or("Expected a damage report path")?;
                if damage.log.replace(path).is_some() {
                    return Err("Choose one --damage-log path".into());
                }
            }
            "--load-endurance" | "--save-endurance" => {
                let path = args.next().ok_or("Expected an endurance snapshot path")?;
                let entry = if flag == "--load-endurance" {
                    &mut damage.load
                } else {
                    &mut damage.save
                };
                if entry.replace(path).is_some() {
                    return Err(format!("Choose one {flag} path"));
                }
            }
            "--rest-ticks" => {
                let ticks = args
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("Expected a rest duration in ticks")?;
                if damage.rest_ticks.replace(ticks).is_some() {
                    return Err("Choose one --rest-ticks duration".into());
                }
            }
            "--overwrite-damage-log" => damage.overwrite_log = true,
            "--robot" => {
                let path = args
                    .next()
                    .ok_or("Expected rover_mk1 or a path to robot.toml")?;
                if robot_path.replace(path).is_some() {
                    return Err("Choose one --robot definition".into());
                }
            }
            "--materials" => {
                let path = args.next().ok_or("Expected a material catalog path")?;
                let contents = files::read_config(&path)?;
                materials = MaterialRegistry::from_json(files::label(path.as_ref()), &contents)?;
            }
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
    if damage.preset.forest().is_some() && config.environment != Environment::Forest {
        return Err("Forest obstacle damage requires --world forest".into());
    }
    if damage.rest_ticks.is_some() && damage.load.is_none() {
        return Err("--rest-ticks requires --load-endurance".into());
    }
    if damage.load.is_some() || damage.save.is_some() {
        if damage.preset.electrical().is_some() {
            return Err("E08 missions cannot load or save F07-only snapshots".into());
        }
        if !headless || damage.preset.endurance().is_none() {
            return Err("Endurance snapshots require --headless and an F07 --damage preset".into());
        }
        if damage
            .log
            .as_ref()
            .is_some_and(|p| damage.save.as_ref() == Some(p) || damage.load.as_ref() == Some(p))
        {
            return Err("Use separate paths for the damage report and endurance snapshot".into());
        }
    }
    if damage.overwrite_log && damage.log.is_none() {
        return Err("--overwrite-damage-log requires --damage-log".into());
    }
    if damage.log.is_some() && (!headless || !damage.preset.enabled()) {
        return Err("--damage-log requires --headless and --damage".into());
    }
    if endpoint.is_some() && (headless || config.environment != Environment::Forest) {
        return Err("--agent-endpoint requires a desktop --world forest run".into());
    }
    let robot = Box::new(match robot_path.as_deref() {
        None => Robot::default(),
        Some("rover_mk1") => Robot::load(MK1, &materials)?,
        Some(path) => Robot::load(path, &materials)?,
    });
    if damage
        .preset
        .water()
        .is_some_and(|p| !p.supports(&config, &robot))
    {
        return Err("Water experiment requires --world forest --robot rover_mk1".into());
    }
    if damage
        .preset
        .endurance()
        .is_some_and(|p| !p.supports(&config, &robot))
    {
        return Err("Endurance requires --world forest --robot rover_mk1".into());
    }
    if let Some(frame) = damage.preset.frame() {
        if config.environment != Environment::Forest {
            return Err("Frame experiment requires --world forest".into());
        }
        robot.with_frame(frame.material, frame.wall_mm, &materials)?;
    }
    if headless {
        return Ok(Mode::Headless {
            config,
            materials,
            robot,
            damage: Box::new(damage),
            diagnostics,
            steps,
            drive,
        });
    }
    if has_action {
        return Err("Rollout options require --headless".into());
    }
    #[cfg(feature = "viewer")]
    return Ok(Mode::Viewer(
        config,
        materials,
        robot,
        Box::new(damage.preset),
        diagnostics,
        endpoint,
    ));
    #[cfg(not(feature = "viewer"))]
    Err("Viewer disabled in this build. Pass --headless".into())
}

fn main() -> AppExit {
    match parse_args(std::env::args().skip(1)) {
        Ok(Mode::Help) => println!("{USAGE}"),
        Ok(Mode::Headless {
            config,
            materials,
            robot,
            damage,
            diagnostics,
            steps,
            drive,
        }) => {
            if let Err(e) = run_rollout(
                config,
                materials,
                *robot,
                *damage,
                diagnostics,
                steps,
                drive,
            ) {
                eprintln!("Rollout failed: {e}");
                return AppExit::error();
            }
        }
        #[cfg(feature = "viewer")]
        Ok(Mode::Viewer(config, materials, robot, damage, diagnostics, endpoint)) => {
            return viewer::run(config, materials, *robot, *damage, diagnostics, endpoint);
        }
        Err(message) => {
            eprintln!("{message}\n{USAGE}");
            return AppExit::from(2);
        }
    }
    AppExit::Success
}

/// Run at CPU speed. Startup happens before the first action or measured tick.
fn run_rollout(
    config: WorldConfig,
    materials: MaterialRegistry,
    robot: Robot,
    damage: DamageOptions,
    diagnostics: bool,
    steps: u64,
    drive: DriveInput,
) -> std::io::Result<()> {
    let mut app = headless_app_with_damage(config, materials, robot, damage.preset);
    if let Some(path) = damage.load.as_deref() {
        let json = files::read_config(path).map_err(std::io::Error::other)?;
        let saved: Snapshot = serde_json::from_str(&json)?;
        saved
            .restore(app.world_mut(), damage.rest_ticks.unwrap_or(0))
            .map_err(std::io::Error::other)?;
    }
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
        let materials = world.resource::<MaterialRegistry>();
        println!(
            "materials={} schema={SCHEMA_VERSION} materials_sha256={}",
            materials.preset(),
            materials.sha256()
        );
        let robot = world.resource::<Robot>();
        println!("robot={} mass_kg={:.3}", robot.id(), robot.mass());
        if let (Some((definition, model)), Some(rig)) = (robot.source_hashes(), robot.rig_sha256())
        {
            println!("definition_sha256={definition} model_sha256={model} rig_sha256={rig}");
        }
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
    let preset = world.resource::<DamageConfig>();
    if preset.enabled() {
        let robot = world.resource::<Robot>();
        let state = world.resource::<DamageState>();
        println!(
            "damage={}_synthetic events={} transitions={} pending={} detached={} attached_mass_kg={:.3}",
            if preset.mission().is_some() {
                rusty_engine::mission::ID
            } else if preset.electrical().is_some() {
                "E08"
            } else if preset.endurance().is_some() {
                "F07"
            } else if preset.water().is_some() {
                "C06"
            } else if preset.frame().is_some() {
                "B05"
            } else if preset.forest().is_some() {
                "W04"
            } else {
                "D03"
            },
            state.events().len(),
            state.transitions().len(),
            state.pending_count(),
            state.detached_count(),
            state.attached_mass(robot)
        );
        for change in state.transitions() {
            println!(
                "impact_tick={} effective_tick={} part={:?} effect={:?} measured_ns={:.4} limit_ns={:.4}",
                change.impact_tick,
                change.effective_tick,
                change.part,
                change.effect,
                change.measured_ns,
                change.limit_ns
            );
        }
        if let Some(m) = &state.mission {
            println!(
                "mission={} tick={} goal_m={:.3} distance_m={:.3} entry={:?} exit={:?} aged_s={} score={}",
                rusty_engine::mission::ID,
                m.tick,
                m.goal_m,
                m.distance_m,
                m.ford_entry,
                m.ford_exit,
                m.aged_s,
                m.score()
            );
        }
        if let Some(p) = &state.power {
            println!(
                "remaining_wh={:.8} used_wh={:.8} bus_v={:.3} draw_w={:.3} peak_w={:.3} current_a={:.3} shaft_wh={:.7} loss_wh={:.7} balance_wh={:.3e} limited_ticks={} depleted_tick={:?}",
                p.remaining_wh,
                p.used_wh,
                p.voltage_v,
                p.battery_w,
                p.peak_w,
                p.current_a,
                p.shaft_wh,
                p.loss_wh,
                p.balance_error_wh(),
                p.limited_ticks,
                p.depleted_tick
            );
            println!(
                "left={} right={} lidar={} imu={} camera={} lidar_gap_ticks={} left_latch_tick={:?}",
                p.drive_online[0],
                p.drive_online[1],
                p.sensors.lidar,
                p.sensors.imu,
                p.sensors.camera,
                p.protection.lidar_gap_ticks,
                p.protection.left_latch_tick
            );
            for (name, m) in ["FL", "FR", "RL", "RR"].into_iter().zip(p.motors) {
                println!(
                    "drive={name} requested_nm={:.4} limit_nm={:.4} delivered_nm={:.4} shaft_w={:.4} losses_w={:.4}",
                    m.requested_nm, m.limit_nm, m.delivered_nm, m.shaft_w, m.loss_w
                );
            }
        }
        if let Some(e) = &state.endurance {
            println!(
                "endurance_ticks={} rest_ticks={} failures={} valid={}",
                e.elapsed_ticks,
                e.rest_ticks,
                e.failures.len(),
                e.valid()
            );
            let limit_label = if state.power.is_some() {
                "thermal_and_fatigue_limit_nm"
            } else {
                "next_limit_nm"
            };
            for (i, w) in e.wheels.iter().enumerate() {
                println!(
                    "wheel={} motor_c={:.2} {limit_label}={:.3} slip_j={:.4} tread_loss_mm={:.6} bearing={:.4e} joint_cycles={} joint_damage={:.4e}",
                    ["FL", "FR", "RL", "RR"][i],
                    w.motor.temperature_c,
                    f64::from(robot.torque) * e.drive_fraction(i),
                    w.wear.friction_work_j,
                    w.wear.tread_loss_mm,
                    w.wear.bearing_wear,
                    w.joint.cycles,
                    w.joint.damage
                );
            }
            if let Some(path) = damage.save.as_deref() {
                let snapshot = Snapshot::capture(world).map_err(std::io::Error::other)?;
                files::write(path.as_ref(), &serde_json::to_vec_pretty(&snapshot)?, false)
                    .map_err(|e| {
                        std::io::Error::new(
                            e.kind(),
                            format!("{}: {e}", files::label(path.as_ref())),
                        )
                    })?;
            }
        }
        if let Some(w) = &state.water {
            println!(
                "water={} seal_breached={} seam_wet_s={:.4} retained_l={:.5} applied_kg={:.5} residue_mg={:.5} exposure_index={:.8} valid={}",
                w.fluid.kind,
                w.seal_breached,
                w.ports[0].wet_s,
                w.water_l,
                w.applied_water_kg,
                w.ports[0].residue_g * 1000.,
                w.ports[0].exposure_index,
                w.valid
            );
        }
        if let Some(f) = &state.frame {
            println!(
                "frame_first_yield={:?} rejected={} valid={}",
                f.first_yield.map(|l| (l.tick, l.part, l.side)),
                f.rejected,
                f.valid()
            );
        }
        if let Some(forest) = preset.forest() {
            let edits = &state.edits;
            println!(
                "forest_mapping={} changed={} moving={} loaded={} queued={} saturated={} peak_moving={} peak_loaded={} edit_bytes={}",
                forest.mapping_version,
                edits.changes().len(),
                edits.moving(),
                edits.loaded(),
                edits.pending(),
                edits.saturated,
                edits.peak_moving,
                edits.peak_loaded,
                edits.bytes()
            );
            for c in edits.changes() {
                let tile = c.current_tile();
                println!(
                    "id={} material={} home=[{},{}] current=[{},{}] position_m={:.4?} moving={}",
                    c.key.id,
                    c.profile.material.id(),
                    c.key.home.x,
                    c.key.home.z,
                    tile.x,
                    tile.z,
                    c.pose.translation.to_array(),
                    c.is_moving()
                );
            }
        }
        if let Some(path) = damage.log {
            // Both snapshot paths now exist. Resolve aliases before replacing
            // any existing report, including ./file and symlinked parents.
            if damage.overwrite_log
                && preset.endurance().is_some()
                && std::path::Path::new(&path).try_exists()?
            {
                let output = std::fs::canonicalize(&path)?;
                for snapshot in damage.load.iter().chain(&damage.save) {
                    if output == std::fs::canonicalize(snapshot)? {
                        return Err(std::io::Error::other(
                            "Report path aliases an endurance snapshot",
                        ));
                    }
                }
            }
            let mut report = state.report(
                preset,
                &config,
                robot,
                world.resource::<MaterialRegistry>(),
                tick,
            );
            report["controls"] =
                serde_json::json!({"throttle": drive.throttle, "turn": drive.turn});
            files::write(
                path.as_ref(),
                &serde_json::to_vec_pretty(&report)?,
                damage.overwrite_log,
            )
            .map_err(|e| {
                let reason = if e.kind() == std::io::ErrorKind::AlreadyExists {
                    "file exists, use --overwrite-damage-log to replace it".to_owned()
                } else {
                    e.to_string()
                };
                std::io::Error::new(
                    e.kind(),
                    format!("{}: {reason}", files::label(path.as_ref())),
                )
            })?;
        }
    }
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
    Ok(())
}

#[cfg(feature = "viewer")]
mod viewer {
    #[cfg(test)]
    use rusty_engine::headless_app_with;
    #[cfg(feature = "agent-viewer")]
    mod agent;
    #[cfg(feature = "agent-viewer")]
    mod capture;
    mod first_person;
    #[cfg(test)]
    mod robot_tests;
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

    pub fn run(
        config: WorldConfig,
        materials: MaterialRegistry,
        robot: Robot,
        damage: DamageConfig,
        diagnostics: bool,
        endpoint: Option<String>,
    ) -> AppExit {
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
        if damage.has_drop() || damage.forest().is_some_and(|f| f.fixture.is_some()) {
            app.insert_resource(SimControl {
                paused: true,
                ..default()
            });
        }
        app.insert_resource(config)
            .insert_resource(materials)
            .insert_resource(robot)
            .insert_resource(damage)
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
                    rusty_engine::robotics::view::RobotModelPlugin,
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
        (robot, damage): (Res<Robot>, Res<DamageState>),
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
        if damage.power.as_ref().is_some_and(|p| !p.sensors.camera) {
            settings.first_person = false;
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
            **pose = first_person::pose(rover, &robot, &damage);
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
        test_viewer_with_robot(config, Robot::default())
    }

    #[cfg(test)]
    fn test_viewer_with_robot(config: WorldConfig, robot: Robot) -> App {
        use bevy::{
            gizmos::GizmoPlugin, input::InputPlugin, shader::Shader, time::TimeUpdateStrategy,
        };
        let mut app = App::new();
        app.insert_resource(config)
            .insert_resource(robot)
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
    fn changing_only_tire_paint_preserves_motion_and_sensor_samples() {
        use rusty_engine::plugins::sensors::ImuReading;
        let config = WorldConfig::forest(12345);
        let mut original = test_viewer(config);
        let mut repainted = test_viewer(config);
        let mut assets = repainted
            .world_mut()
            .resource_mut::<Assets<StandardMaterial>>();
        let (_, rubber) = assets
            .iter_mut()
            .find(|(_, material)| material.base_color == Color::srgb_u8(20, 24, 30))
            .expect("reference tire visual");
        rubber.base_color = Color::srgb_u8(247, 96, 29);
        rubber.perceptual_roughness = 0.1;
        for app in [&mut original, &mut repainted] {
            app.world_mut()
                .resource_mut::<ButtonInput<KeyCode>>()
                .press(KeyCode::KeyW);
        }
        let snapshot = |world: &mut World| {
            let pose = *world
                .query_filtered::<&Transform, With<Rover>>()
                .single(world)
                .unwrap();
            let scan = world.resource::<LidarScan>();
            let imu = world.resource::<ImuReading>();
            (
                pose,
                scan.distances,
                scan.sample_tick,
                imu.acceleration,
                imu.angular_velocity,
                imu.sample_tick,
            )
        };
        for _ in 0..60 {
            original.update();
            repainted.update();
            assert_eq!(
                snapshot(original.world_mut()),
                snapshot(repainted.world_mut())
            );
        }
        assert!(snapshot(original.world_mut()).0.translation.z < 2.);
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
