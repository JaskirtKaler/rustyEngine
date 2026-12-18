//! Developer views use the primary window. The rover sees only the scene
//! through a temporary image camera, independent of the operator's view.
use super::first_person;
use base64::prelude::*;
use bevy::{
    camera::{RenderTarget, visibility::RenderLayers},
    prelude::*,
    render::{
        ExtractSchedule, MainWorld, RenderApp,
        render_asset::RenderAssets,
        render_resource::{PipelineCache, TextureFormat},
        texture::GpuImage,
        view::screenshot::{Captured, Screenshot, ScreenshotCaptured},
    },
    tasks::{AsyncComputeTaskPool, Task, futures::check_ready},
};
use image::{ExtendedColorType, ImageEncoder, codecs::png::PngEncoder};
use rusty_engine::{
    WorldConfig,
    damage::DamageState,
    plugins::{forest_view::VisualChunks, robot::Rover, streaming::PhysicsChunks},
    sim_state::SimControl,
};
use serde_json::{Value, json};
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(10);
const MAX_PNG_BYTES: usize = 3 * 1024 * 1024;
const SENSOR_SIZE: (u32, u32) = (960, 540);

#[derive(Resource, Default)]
struct PipelinesReady(bool);

pub fn install(app: &mut App) {
    if let Some(render) = app.get_sub_app_mut(RenderApp) {
        render.add_systems(
            ExtractSchedule,
            |mut main: ResMut<MainWorld>,
             cache: Res<PipelineCache>,
             images: Res<RenderAssets<GpuImage>>| {
                // An image screenshot requested before its target reaches the
                // render world can be skipped permanently by Bevy.
                let uploaded = match main.get_resource::<Capture>().map(|c| &c.source) {
                    Some(Source::Onboard(target)) => images.get(target).is_some(),
                    _ => true,
                };
                main.resource_mut::<PipelinesReady>().0 =
                    uploaded && cache.waiting_pipelines().next().is_none();
            },
        );
        app.init_resource::<PipelinesReady>();
        #[cfg(target_os = "macos")]
        app.add_systems(PostUpdate, sample_metal);
    }
}

/// Operator diagnostics only. Sample each active capture frame and again
/// after 12 quiet frames to allow deferred GPU work to drain. Metal reports
/// all allocations for this process on the device, including the main view.
#[cfg(target_os = "macos")]
fn sample_metal(
    settings: Res<rusty_engine::plugins::forest_view::ViewSettings>,
    request: Option<Res<Capture>>,
    mut quiet: Local<u8>,
) {
    use objc2_metal::{MTLCopyAllDevices, MTLDevice};
    if !settings.diagnostics {
        *quiet = 0;
        return;
    }
    let stage = if request.is_some() {
        *quiet = 12;
        "active"
    } else {
        if *quiet == 0 {
            return;
        }
        *quiet -= 1;
        if *quiet > 0 {
            return;
        }
        "idle"
    };
    let devices = MTLCopyAllDevices();
    for index in 0..devices.count() {
        let bytes = devices.objectAtIndex(index).currentAllocatedSize();
        eprintln!("capture={stage} metal_device={index} allocated_bytes={bytes}");
    }
}

#[derive(Resource)]
pub struct Capture {
    started: Instant,
    tick: u64,
    epoch: u64,
    camera: Entity,
    source: Source,
    pose: Transform,
    view: String,
    stage: Stage,
}

enum Source {
    Window { saved: Transform },
    Onboard(Handle<Image>),
}

enum Stage {
    Settling(u8),
    Readback(Entity),
    Encoding(Task<Result<Value, String>>),
}

pub fn active(request: Option<Res<Capture>>) -> bool {
    request.is_some()
}

/// Keep the user's orbit controls intact. Only the pose is overridden.
fn preset(view: &str, rover: Transform, world: &WorldConfig) -> Result<Transform, String> {
    let at = rover.translation;
    let (mut eye, focus) = match view {
        "follow" => {
            let heading = rover.forward().with_y(0.).normalize_or(Vec3::NEG_Z);
            let right = heading.cross(Vec3::Y);
            (
                at - heading * 8. + Vec3::Y * 4.,
                at + heading * 2. - right * 1.8,
            )
        }
        "ford_side" => {
            let ford = Vec3::new(0., world.sample(0., -42.).height, -42.);
            // Stay over the channel, away from trees on either bank.
            (ford + Vec3::new(9., 5., 1.5), ford + Vec3::Z * 1.8)
        }
        "overview" => (at + Vec3::new(-8., 48., 10.), at - Vec3::X * 8.),
        _ => return Err("Use first_person, follow, ford_side or overview.".into()),
    };
    let ground = world.sample(eye.x, eye.z);
    eye.y = eye.y.max(ground.water.unwrap_or(ground.height) + 0.8);
    Ok(Transform::from_translation(eye).looking_at(focus, Vec3::Y))
}

pub fn begin(world: &mut World, view: &str) -> Result<(), String> {
    if !world.contains_resource::<PipelinesReady>() {
        return Err("The viewer has no renderer.".into());
    }
    if world.contains_resource::<Capture>()
        || world
            .query_filtered::<&Screenshot, Without<Captured>>()
            .iter(world)
            .next()
            .is_some()
    {
        return Err("A frame is already being captured.".into());
    }
    let rover = *world
        .query_filtered::<&Transform, With<Rover>>()
        .single(world)
        .map_err(|_| "The rover is unavailable.")?;
    let (camera, pose, source) = if view == "first_person" {
        let damage = world.resource::<DamageState>();
        if damage.power.as_ref().is_some_and(|p| !p.sensors.camera) {
            return Err("The rover camera is unavailable.".into());
        }
        let pose = first_person::pose(
            &rover,
            world.resource::<rusty_engine::robotics::Robot>(),
            damage,
        );
        let target = world
            .resource_mut::<Assets<Image>>()
            .add(Image::new_target_texture(
                SENSOR_SIZE.0,
                SENSOR_SIZE.1,
                TextureFormat::Rgba8UnormSrgb,
                None,
            ));
        let camera = world
            .spawn((
                Camera3d::default(),
                Camera {
                    order: -1,
                    ..default()
                },
                RenderTarget::Image(target.clone().into()),
                RenderLayers::layer(0),
                first_person::projection(),
                DistanceFog::default(),
                pose,
            ))
            .id();
        (camera, pose, Source::Onboard(target))
    } else {
        let pose = preset(view, rover, world.resource::<WorldConfig>())?;
        let (camera, mut transform) = world
            .query_filtered::<(Entity, &mut Transform), With<super::Orbit>>()
            .single_mut(world)
            .map_err(|_| "The viewer camera is unavailable.")?;
        let saved = *transform;
        *transform = pose;
        (camera, pose, Source::Window { saved })
    };
    world.insert_resource(Capture {
        started: Instant::now(),
        tick: world.resource::<SimControl>().tick,
        epoch: world.resource::<PhysicsChunks>().epoch,
        camera,
        source,
        pose,
        view: view.into(),
        stage: Stage::Settling(0),
    });
    Ok(())
}

pub fn cancel(world: &mut World) {
    // Bevy owns the screenshot entity until GPU readback completes. A late
    // callback can only deliver to its own matching request.
    let Some(capture) = world.remove_resource::<Capture>() else {
        return;
    };
    match capture.source {
        Source::Window { saved } => {
            if let Some(mut pose) = world.get_mut::<Transform>(capture.camera) {
                *pose = saved;
            }
        }
        Source::Onboard(_) => {
            // Dropping the target's strong handles releases its image asset
            // after any outstanding readback finishes.
            let _ = world.try_despawn(capture.camera);
        }
    }
}

/// Called at Last, after camera streaming and all physics work for this frame.
pub fn poll(world: &mut World) -> Option<Result<Value, String>> {
    if !world.contains_resource::<Capture>() {
        return Some(Err("Capture was canceled.".into()));
    }
    let result = world.resource_scope(|world, mut request: Mut<Capture>| request.advance(world));
    if result.is_some() {
        cancel(world);
    }
    result
}

impl Capture {
    fn advance(&mut self, world: &mut World) -> Option<Result<Value, String>> {
        let control = world.resource::<SimControl>();
        if !control.paused
            || control.tick != self.tick
            || world.resource::<PhysicsChunks>().epoch != self.epoch
            || world.get::<Transform>(self.camera) != Some(&self.pose)
        {
            return Some(Err(
                "The simulation or camera changed during capture.".into()
            ));
        }
        if self.started.elapsed() >= TIMEOUT {
            return Some(Err(
                "Capture timed out. Keep the viewer visible and retry.".into()
            ));
        }
        match &mut self.stage {
            Stage::Settling(frames) => {
                if !world.resource::<VisualChunks>().settled()
                    || !world.resource::<PipelinesReady>().0
                {
                    *frames = 0;
                    return None;
                }
                // The render world reports the previous frame's pipeline queue.
                // Leave an extra frame for extraction and material specialization.
                *frames += 1;
                if *frames >= 3 {
                    let screenshot = match &self.source {
                        Source::Window { .. } => Screenshot::primary_window(),
                        Source::Onboard(image) => Screenshot::image(image.clone()),
                    };
                    let id = world.spawn(screenshot).observe(readback).id();
                    self.stage = Stage::Readback(id);
                }
                None
            }
            Stage::Readback(_) => None,
            Stage::Encoding(task) => check_ready(task).map(|result| {
                result.and_then(|mut data| {
                    let operator_view = matches!(self.source, Source::Window { .. });
                    if !operator_view
                        && (data["width"] != SENSOR_SIZE.0 || data["height"] != SENSOR_SIZE.1)
                    {
                        return Err("Rover camera returned unexpected image dimensions.".into());
                    }
                    data["camera_position_m"] =
                        json!(operator_view.then(|| self.pose.translation.to_array()));
                    data["camera_xyzw"] =
                        json!(operator_view.then(|| self.pose.rotation.to_array()));
                    data["view"] = json!(self.view);
                    data["inspector_visible"] = json!(operator_view);
                    data["capture_status"] = json!("settled");
                    Ok(data)
                })
            }),
        }
    }
}

fn readback(event: On<ScreenshotCaptured>, capture: Option<ResMut<Capture>>) {
    let Some(mut capture) = capture else { return };
    if matches!(capture.stage, Stage::Readback(id) if id == event.entity) {
        let image = event.image.clone();
        capture.stage =
            Stage::Encoding(AsyncComputeTaskPool::get().spawn(async move { encode(image) }));
    }
}

fn encode(image: Image) -> Result<Value, String> {
    let mut image = image
        .try_into_dynamic()
        .map_err(|_| "Unsupported viewer pixel format.")?;
    // Bound even noisy Retina frames before encoding. Ignore the window's
    // alpha channel, which can contain brightness information.
    if image.width() > 1280 || image.height() > 768 {
        image = image.thumbnail(1280, 768);
    }
    let rgb = image.into_rgb8();
    if rgb.as_raw().iter().all(|&v| v == 0) {
        return Err("The captured frame was black. Uncover the viewer and retry.".into());
    }
    let (width, height) = rgb.dimensions();
    let mut png = Vec::new();
    PngEncoder::new(&mut png)
        .write_image(&rgb, width, height, ExtendedColorType::Rgb8)
        .map_err(|_| "Could not encode the screenshot.")?;
    if png.len() > MAX_PNG_BYTES {
        return Err("Encoded screenshot exceeds the 3 MiB limit.".into());
    }
    Ok(json!({"width": width, "height": height, "_png": BASE64_STANDARD.encode(png)}))
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};

    fn frame(width: u32, height: u32, bgra: [u8; 4]) -> Image {
        Image::new_fill(
            Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            &bgra,
            TextureFormat::Bgra8UnormSrgb,
            default(),
        )
    }

    // Replace only GPU readback in display-free agent tests. The viewer
    // still waits for streaming, captures the onboard pose and encodes PNG.
    pub(in crate::viewer) fn mock_onboard_readback(app: &mut App) {
        app.insert_resource(PipelinesReady(true)).add_systems(
            Update,
            |mut commands: Commands, shots: Query<Entity, Added<Screenshot>>| {
                for entity in &shots {
                    let image = frame(SENSOR_SIZE.0, SENSOR_SIZE.1, [195, 105, 10, 255]);
                    commands.trigger(ScreenshotCaptured { entity, image });
                    commands.entity(entity).despawn();
                }
            },
        );
    }

    #[test]
    fn capture_waits_for_the_renderer_and_returns_the_matching_rgb_image() {
        let mut app = super::super::test_viewer(WorldConfig::forest(12345));
        let world = app.world_mut();
        world.resource_mut::<SimControl>().paused = true;
        let tick = world.resource::<SimControl>().tick;
        assert!(
            begin(world, "overview")
                .unwrap_err()
                .contains("no renderer")
        );
        world.insert_resource(PipelinesReady(false));
        assert!(begin(world, "invalid").is_err());
        begin(world, "overview").unwrap();
        assert!(begin(world, "follow").is_err());
        let request = world.resource::<Capture>();
        let Source::Window { saved } = request.source else {
            panic!()
        };
        let (camera, pose) = (request.camera, request.pose);
        assert_ne!(saved, pose);
        for _ in 0..60 {
            app.update();
            assert!(poll(app.world_mut()).is_none());
        }
        let world = app.world_mut();
        assert!(world.resource::<VisualChunks>().settled());
        assert!(world.query::<&Screenshot>().iter(world).next().is_none());
        world.resource_mut::<PipelinesReady>().0 = true;
        for _ in 0..3 {
            app.update();
            assert!(poll(app.world_mut()).is_none());
        }
        let world = app.world_mut();
        let entity = world
            .query_filtered::<Entity, With<Screenshot>>()
            .single(world)
            .unwrap();
        // Substitute only the GPU readback. Exercise the real observer and worker.
        world.trigger(ScreenshotCaptured {
            entity,
            image: frame(4, 2, [20, 90, 180, 0]),
        });
        let reply = loop {
            if let Some(reply) = poll(world) {
                break reply.unwrap();
            }
            std::thread::yield_now();
        };
        assert_eq!(reply["view"], "overview");
        assert_eq!(reply["capture_status"], "settled");
        assert_eq!(
            reply["camera_position_m"],
            json!(pose.translation.to_array())
        );
        assert_eq!(reply["camera_xyzw"], json!(pose.rotation.to_array()));
        assert_eq!(reply["inspector_visible"], true);
        assert_eq!(reply["width"], 4);
        assert_eq!(reply["height"], 2);
        let png = BASE64_STANDARD
            .decode(reply["_png"].as_str().unwrap())
            .unwrap();
        let rgb = image::load_from_memory_with_format(&png, image::ImageFormat::Png)
            .unwrap()
            .into_rgb8();
        assert_eq!(rgb.get_pixel(0, 0).0, [180, 90, 20]);
        assert_eq!(world.get::<Transform>(camera), Some(&saved));
        assert_eq!(world.resource::<SimControl>().tick, tick);
        assert!(!world.contains_resource::<Capture>());
    }

    #[test]
    fn timeout_and_world_changes_restore_the_camera() {
        let mut app = super::super::test_viewer(WorldConfig::forest(12345));
        let world = app.world_mut();
        world.resource_mut::<SimControl>().paused = true;
        world.insert_resource(PipelinesReady(false));
        begin(world, "ford_side").unwrap();
        let request = world.resource::<Capture>();
        let Source::Window { saved } = request.source else {
            panic!()
        };
        let camera = request.camera;
        world.resource_mut::<Capture>().started -= TIMEOUT;
        assert!(poll(world).unwrap().unwrap_err().contains("timed out"));
        assert_eq!(world.get::<Transform>(camera), Some(&saved));
        begin(world, "follow").unwrap();
        world.resource_mut::<SimControl>().tick += 1;
        assert!(poll(world).unwrap().unwrap_err().contains("changed"));
        assert_eq!(world.get::<Transform>(camera), Some(&saved));
    }

    #[test]
    fn large_frames_are_resized_and_black_frames_are_rejected() {
        assert!(encode(frame(4, 2, [0, 0, 0, 255])).is_err());
        let reply = encode(frame(1600, 800, [30, 40, 50, 255])).unwrap();
        assert_eq!(reply["width"], 1280);
        assert_eq!(reply["height"], 640);
    }
    #[test]
    fn onboard_image_is_independent_of_the_window_and_debug_layers() {
        use super::super::Orbit;
        use bevy::gizmos::config::{DefaultGizmoConfigGroup, GizmoConfigStore};
        use bevy_egui::{EguiContext, EguiRenderOutput, PrimaryEguiContext};
        use rusty_engine::{
            plugins::forest_view::{UPLOAD_BUDGET, ViewSettings},
            world::ChunkCoord,
        };
        let mut app = super::super::test_viewer(WorldConfig::forest(12345));
        let world = app.world_mut();
        world.resource_mut::<SimControl>().paused = true;
        world.resource_mut::<SimControl>().debug = true;
        world
            .resource_mut::<bevy_rapier3d::prelude::DebugRenderContext>()
            .enabled = true;
        world.resource_mut::<ViewSettings>().distance = 60.;
        world.insert_resource(PipelinesReady(true));
        let desktop = world
            .query_filtered::<Entity, With<PrimaryEguiContext>>()
            .single(world)
            .unwrap();
        world.get_mut::<Orbit>(desktop).unwrap().pan = Vec3::X * 800.;
        for _ in 0..30 {
            app.update();
        }
        let world = app.world_mut();
        let saved = *world.get::<Transform>(desktop).unwrap();
        let rover = *world
            .query_filtered::<&Transform, With<Rover>>()
            .single(world)
            .unwrap();
        let spawn = ChunkCoord::at(rover.translation.xz());
        let distant = ChunkCoord::at(saved.translation.xz());
        let tick = world.resource::<SimControl>().tick;
        assert!(!world.resource::<VisualChunks>().contains(spawn));
        world.insert_resource(DamageState::with_brackets(0., 24., false));
        begin(world, "first_person").unwrap();
        let req = world.resource::<Capture>();
        let Source::Onboard(target) = &req.source else {
            panic!()
        };
        let camera = req.camera;
        let id = target.id();
        let mut optics = world.resource::<rusty_engine::robotics::Robot>().camera;
        optics.rotation = Quat::from_rotation_y(-24_f32.to_radians()) * optics.rotation;
        assert_eq!(req.pose, rover * optics);
        assert_eq!(
            world.get::<RenderTarget>(camera).unwrap().as_image(),
            Some(target)
        );
        let asset = world.resource::<Assets<Image>>().get(target).unwrap();
        assert_eq!((asset.width(), asset.height()), SENSOR_SIZE);
        assert_eq!(
            asset.texture_descriptor.format,
            TextureFormat::Rgba8UnormSrgb
        );
        let debug = &world
            .resource::<GizmoConfigStore>()
            .config::<DefaultGizmoConfigGroup>()
            .0
            .render_layers;
        let sensor = world.get::<RenderLayers>(camera).unwrap();
        assert!(sensor.intersects(&RenderLayers::default()));
        assert!(!sensor.intersects(debug));
        assert!(
            world
                .get::<RenderLayers>(desktop)
                .unwrap()
                .intersects(debug)
        );
        for _ in 0..60 {
            app.update();
            let world = app.world_mut();
            assert_eq!(world.get::<Transform>(desktop), Some(&saved));
            assert!(world.resource::<VisualChunks>().uploaded <= UPLOAD_BUDGET);
            assert!(poll(world).is_none());
            if matches!(world.resource::<Capture>().stage, Stage::Readback(_)) {
                break;
            }
        }
        let world = app.world_mut();
        let cache = world.resource::<VisualChunks>();
        assert!(cache.contains(spawn) && cache.contains(distant) && cache.settled());
        assert!(world.get::<EguiContext>(camera).is_none());
        assert!(world.get::<EguiRenderOutput>(camera).is_none());
        assert!(world.get::<EguiRenderOutput>(desktop).is_some());
        let (entity, shot) = world
            .query::<(Entity, &Screenshot)>()
            .single(world)
            .unwrap();
        assert_eq!(shot.0.as_image().unwrap().id(), id);
        let mut pixels = frame(SENSOR_SIZE.0, SENSOR_SIZE.1, [195, 105, 10, 255]);
        pixels.texture_descriptor.format = TextureFormat::Rgba8UnormSrgb;
        world.trigger(ScreenshotCaptured {
            entity,
            image: pixels,
        });
        world.despawn(entity);
        let reply = loop {
            if let Some(done) = poll(world) {
                break done.unwrap();
            }
            std::thread::yield_now()
        };
        assert_eq!(reply["view"], "first_person");
        assert_eq!(reply["inspector_visible"], false);
        assert_eq!(reply.get("camera_position_m"), Some(&Value::Null));
        assert_eq!(reply.get("camera_xyzw"), Some(&Value::Null));
        assert_eq!(reply["width"], 960);
        assert_eq!(reply["height"], 540);
        let png = BASE64_STANDARD
            .decode(reply["_png"].as_str().unwrap())
            .unwrap();
        let rgb = image::load_from_memory_with_format(&png, image::ImageFormat::Png)
            .unwrap()
            .into_rgb8();
        assert_eq!(rgb.get_pixel(0, 0).0, [195, 105, 10]);
        assert!(world.get_entity(camera).is_err());
        assert_eq!(world.get::<Transform>(desktop), Some(&saved));
        assert_eq!(world.resource::<SimControl>().tick, tick);
        for _ in 0..5 {
            app.update();
        }
        assert!(!app.world().resource::<VisualChunks>().contains(spawn));
        assert!(!app.world().resource::<Assets<Image>>().contains(id));
    }

    #[test]
    fn repeated_onboard_captures_and_cancellations_retire_their_targets() {
        let mut app = super::super::test_viewer(WorldConfig::forest(12345));
        app.world_mut().resource_mut::<SimControl>().paused = true;
        mock_onboard_readback(&mut app);
        for cycle in 0..24 {
            let world = app.world_mut();
            begin(world, "first_person").unwrap();
            let Source::Onboard(target) = &world.resource::<Capture>().source else {
                unreachable!()
            };
            let id = target.id();
            if cycle % 3 == 0 {
                cancel(world);
            } else {
                // Cancel alternate requests after submission. A late readback
                // must release its handles without delivering to a new request.
                for _ in 0..80 {
                    app.update();
                    let world = app.world_mut();
                    assert!(poll(world).is_none());
                    if matches!(world.resource::<Capture>().stage, Stage::Readback(_)) {
                        break;
                    }
                }
                assert!(matches!(
                    app.world().resource::<Capture>().stage,
                    Stage::Readback(_)
                ));
                if cycle % 3 == 1 {
                    cancel(app.world_mut());
                } else {
                    app.update();
                    let deadline = Instant::now() + TIMEOUT;
                    loop {
                        if let Some(result) = poll(app.world_mut()) {
                            assert_eq!(result.unwrap()["view"], "first_person");
                            break;
                        }
                        assert!(Instant::now() < deadline);
                        std::thread::yield_now();
                    }
                }
            }
            for _ in 0..5 {
                app.update();
            }
            let world = app.world_mut();
            assert!(!world.contains_resource::<Capture>());
            assert!(!world.resource::<Assets<Image>>().contains(id));
            assert_eq!(world.query::<&Camera3d>().iter(world).count(), 1);
            assert_eq!(world.query::<&Screenshot>().iter(world).count(), 0);
        }
    }

    #[test]
    fn cancelling_or_timing_out_drops_the_extra_camera() {
        let mut app = super::super::test_viewer(WorldConfig::forest(12345));
        let world = app.world_mut();
        world.resource_mut::<SimControl>().paused = true;
        world.insert_resource(PipelinesReady(false));
        begin(world, "first_person").unwrap();
        let first = world.resource::<Capture>().camera;
        cancel(world);
        assert!(world.get_entity(first).is_err());
        begin(world, "first_person").unwrap();
        world.resource_mut::<Capture>().started -= TIMEOUT;
        assert!(poll(world).unwrap().unwrap_err().contains("timed out"));
        assert_eq!(world.query::<&Camera3d>().iter(world).count(), 1);
        begin(world, "follow").unwrap();
        cancel(world);
    }
}
