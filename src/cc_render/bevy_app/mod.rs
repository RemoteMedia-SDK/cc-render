//! Bevy 0.15 app driving the CC5 avatar renderer.

pub(super) mod assets;
pub(super) mod camera;
pub(super) mod capture;
mod camera_cut;
mod clips;
mod soma;
mod face_mask;
mod video_screens;
pub(super) mod gpu_select;
mod hud;
pub(super) mod joint_debug;
pub(super) mod overrides;
pub(super) mod pose;
pub(crate) mod twist;
mod skinning;
mod hand_clamp;
mod tissue;
mod tissue_collision;
mod tissue_embedding;
mod tissue_motion;
mod tissue_morph;
mod tissue_smoothing;
mod tissue_surface;
mod texture_cap;
mod visibility;
mod environment;
mod mechanisms;
mod scene_props;
mod pouring;
pub(crate) mod cloth;
mod sky;
mod texture_filtering;
mod lightmaps;
mod city_windows;
mod vehicle_lights;
mod street_lights;
mod practical_lights;
mod plumbing;
mod water_collision;
mod water_dynamics;
mod water_skin;
pub(crate) mod weather;
mod weather_transition;
mod wet_surfaces;

pub(super) mod physics;

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::watch;

use bevy::{
    app::{Animation as AnimationSet, AppExit, ScheduleRunnerPlugin},
    asset::{
        io::{AssetSource, AssetSourceId},
        AssetApp, AssetPlugin,
    },
    log::LogPlugin,
    pbr::DirectionalLightShadowMap,
    prelude::*,
    render::{
        extract_resource::ExtractResourcePlugin,
        settings::{InstanceFlags, WgpuSettings},
        Render, RenderApp, RenderPlugin, RenderSet,
    },
    transform::TransformSystem,
    window::ExitCondition,
    winit::WinitPlugin,
};

use super::renderer::{ArkitPose, RenderedFrame, RendererConfig, SkeletalPose};

use super::renderer::{GrabOrRelease, PropCmd, PropId, SceneState};

use assets::{load_arkit_map, parse_material_names_from_glb, ArkitMapping, MaterialNames};
use camera::{
    auto_orient_avatar, fit_camera_to_avatar, follow_avatar_camera, setup_scene,
    strip_scene_lights, AvatarRoot, GlbAsset,
};
use capture::{
    copy_render_target_to_cpu, CaptureChannelTx, CapturedFrame, LastAppliedPts,
    MonotonicCaptureClock,
};
use joint_debug::{
    configure_gizmo_overlay, draw_joint_skeleton, spawn_joint_labels, update_joint_labels,
    JointDebugConfig, JointLabelsSpawned,
};
use pose::{
    apply_arkit_face_bones, apply_arkit_pose, apply_skeletal_pose, capture_cc5_bind_rotations,
    capture_face_bones, inspect_morph_pipeline, start_pose_animation, CC5BindRotations, FaceBones,
    PoseAnimation, PoseWatchRx, SkeletalPoseWatchRx,
};

/// Holds the shutdown receiver so a Bevy system can ask the app to
/// exit when the parent `CcRenderer` is dropped.
#[derive(Resource)]
struct ShutdownRx(crossbeam_channel::Receiver<()>);

fn check_shutdown(rx: Res<ShutdownRx>, mut exit: EventWriter<AppExit>) {
    if rx.0.try_recv().is_ok() {
        exit.send(AppExit::Success);
    }
}

/// Cross-thread readiness flag flipped to `true` once the GLB scene
/// has settled enough to start writing the MP4: bind-pose capture
/// done + a small margin of frames rendered (= textures/materials are
/// uploaded + visible). Read from the smoke binary via
/// `CcRenderer::is_ready()`.
#[derive(Resource, Clone)]
struct ReadySignal(Arc<AtomicBool>);

/// Counts settled frames once ALL load conditions are simultaneously
/// true. Reset to 0 if any condition becomes false again (e.g. another
/// SceneSpawner pass adds entities).
#[derive(Resource, Default)]
struct ReadyMonitor {
    settled_frames: u32,
    last_mesh_count: usize,
    last_material_count: usize,
    stable_count_ticks: u32,
    fired: bool,
}

/// Frames to hold AFTER all gates are satisfied — gives wgpu time to
/// finish uploading textures + run a few full-material renders so the
/// first emitted MP4 frame has a visibly-shaded avatar instead of a
/// half-loaded shimmering one.
const READY_SETTLE_FRAMES: u32 = 60;
/// Mesh/material entity count must stay stable for this many ticks
/// before we trust SceneSpawner is fully done populating the scene.
const READY_STABLE_TICKS: u32 = 8;

#[derive(bevy::ecs::system::SystemParam)]
struct SceneReadiness<'w, 's> {
    avatar: Query<'w, 's, &'static SceneRoot, With<AvatarRoot>>,
    environment: Query<'w, 's, &'static SceneRoot, Without<AvatarRoot>>,
    package: Option<Res<'w, super::scene_package::ScenePackage>>,
    meshes: Query<'w, 's, &'static Mesh3d>,
    materials: Query<'w, 's, &'static MeshMaterial3d<StandardMaterial>>,
    lightmaps: Query<'w, 's, (&'static Name, &'static bevy::pbr::Lightmap)>,
    mechanisms: Option<Res<'w, mechanisms::MechanismReadiness>>,
    cloth: Option<Res<'w, cloth::ClothReadiness>>,
    tissue: Option<Res<'w, tissue::TissueReadiness>>,
}

impl SceneReadiness<'_, '_> {
    fn environment_loaded(&self, assets: &AssetServer) -> bool {
        if self.tissue.as_ref().is_some_and(|t| !t.ready) { return false; }
        let Some(package) = &self.package else { return true };
        if self.mechanisms.as_ref().is_some_and(|m| !m.ready(package)) { return false; }
        if self.cloth.as_ref().is_some_and(|c| !c.ready(package)) { return false; }
        !self.environment.is_empty() && self.environment.iter().all(|root|
            matches!(assets.recursive_dependency_load_state(root.0.id()), bevy::asset::RecursiveDependencyLoadState::Loaded))
            && package.lightmaps.iter().all(|map|
                self.lightmaps.iter().any(|(name, lightmap)| name.as_str() == map.mesh
                    && assets.is_loaded_with_dependencies(lightmap.image.id())))
    }
}

fn mark_ready_when_settled(
    bind: Res<pose::CC5BindRotations>,
    asset_server: Res<AssetServer>,
    scenes: SceneReadiness,
    signal: Res<ReadySignal>,
    mut monitor: ResMut<ReadyMonitor>,
    mut log_throttle: Local<u32>,
) {
    if monitor.fired {
        return;
    }

    // Gate 1: bind capture done (bones found, scene at least
    // partially spawned).
    if !bind.captured {
        monitor.settled_frames = 0;
        return;
    }

    // Gate 2: load the avatar's complete dependency tree. Packaged scenes
    // also require their environment and traffic prefabs; legacy optional
    // scene GLBs retain the avatar-only readiness behavior.
    let mut scene_seen = 0_usize;
    let mut deps_loaded = true;
    for scene_root in scenes.avatar.iter() {
        scene_seen += 1;
        match asset_server.recursive_dependency_load_state(scene_root.0.id()) {
            bevy::asset::RecursiveDependencyLoadState::Loaded => {}
            _ => {
                deps_loaded = false;
                break;
            }
        }
    }
    if scene_seen == 0 || !deps_loaded {
        monitor.settled_frames = 0;
        // Periodic log so a stuck load is visible.
        *log_throttle += 1;
        if *log_throttle % 60 == 0 {
            tracing::info!(
                target: "cc_render",
                "ready: waiting on avatar scene deps (avatars={} deps_loaded={})",
                scene_seen, deps_loaded,
            );
        }
        return;
    }

    if !scenes.environment_loaded(&asset_server) {
        monitor.settled_frames = 0;
        return;
    }

    // Gate 3: SceneSpawner has stopped adding entities. We watch
    // mesh + material counts and only proceed once they've stayed
    // constant for `READY_STABLE_TICKS` ticks. Catches the case where
    // a GLB's children spawn over multiple frames.
    let mesh_count = scenes.meshes.iter().count();
    let material_count = scenes.materials.iter().count();
    if mesh_count != monitor.last_mesh_count || material_count != monitor.last_material_count {
        monitor.last_mesh_count = mesh_count;
        monitor.last_material_count = material_count;
        monitor.stable_count_ticks = 0;
        monitor.settled_frames = 0;
        return;
    }
    monitor.stable_count_ticks = monitor.stable_count_ticks.saturating_add(1);
    if monitor.stable_count_ticks < READY_STABLE_TICKS {
        return;
    }

    // Gate 4: small final settle so wgpu finishes its texture upload
    // queue and we've rendered at least N fully-shaded frames.
    monitor.settled_frames = monitor.settled_frames.saturating_add(1);
    if monitor.settled_frames >= READY_SETTLE_FRAMES {
        signal.0.store(true, Ordering::Release);
        monitor.fired = true;
        tracing::info!(
            target: "cc_render",
            "ready: scene fully loaded — meshes={} materials={} settle_frames={} \
             — driver may start recording",
            mesh_count, material_count, monitor.settled_frames,
        );
    }
}

/// Bridges from the capture system's internal `CapturedFrame` channel
/// to the public `RenderedFrame` consumed by `CcRenderer`. We keep a
/// dedicated bridge channel because the RenderApp side speaks only
/// `crossbeam_channel`, and we don't want it to depend on the
/// public renderer types.
#[derive(Resource)]
struct FrameBridgeRx(crossbeam_channel::Receiver<CapturedFrame>);

fn forward_frames(rx: Res<FrameBridgeRx>, sink: Res<FrameSinkTx>, mut count: Local<u64>) {
    while let Ok(c) = rx.0.try_recv() {
        *count += 1;

        // Frame brightness sample: average of channel-0 byte across the
        // first 64 pixels. Helps distinguish "all-zero" (real black) from
        // "near-clear-color" (charcoal) from "actual content rendered".
        let sample_n = 64.min(c.pixels.len() / 4);
        let mut sum_r: u64 = 0;
        let mut sum_g: u64 = 0;
        let mut sum_b: u64 = 0;
        for i in 0..sample_n {
            sum_r += c.pixels[i * 4] as u64;
            sum_g += c.pixels[i * 4 + 1] as u64;
            sum_b += c.pixels[i * 4 + 2] as u64;
        }
        let avg_r = sum_r / sample_n.max(1) as u64;
        let avg_g = sum_g / sample_n.max(1) as u64;
        let avg_b = sum_b / sample_n.max(1) as u64;

        if *count == 1 || *count % 30 == 0 {
            tracing::debug!(
                target: "cc_render",
                "forward_frames: frame #{} ({}×{}, {} bytes, pts_ms={}) avg_rgb=({},{},{})",
                *count,
                c.width,
                c.height,
                c.pixels.len(),
                c.pts_ms,
                avg_r, avg_g, avg_b,
            );
        }

        // Dump frames at well-defined milestones so the user can inspect
        // what Bevy is actually rendering. Uses /tmp/cc_render_debug_*.png.
        // Spaced to cover both pre-asset-load (clear color) and
        // post-asset-load (real scene) — assistant.alphabaked.glb
        // is ~130MB and SceneSpawner usually settles by frame ~600 at 30fps.
        if matches!(
            *count,
            1 | 30 | 120 | 300 | 600 | 900 | 1200 | 1800 | 2400 | 3000
        ) {
            let path = format!("/tmp/cc_render_debug_frame_{:04}.png", *count);
            match image::RgbaImage::from_raw(c.width, c.height, c.pixels.clone()) {
                Some(img) => match img.save(&path) {
                    Ok(_) => tracing::debug!(
                        target: "cc_render",
                        "wrote debug frame snapshot: {}",
                        path
                    ),
                    Err(e) => tracing::warn!(
                        target: "cc_render",
                        "save debug frame {}: {e}",
                        path
                    ),
                },
                None => tracing::warn!(
                    target: "cc_render",
                    "frame #{} pixel buffer not RGBA-shaped ({} bytes for {}x{})",
                    *count,
                    c.pixels.len(),
                    c.width,
                    c.height
                ),
            }
        }

        let _ = sink.0.try_send(RenderedFrame {
            pixels: c.pixels,
            width: c.width,
            height: c.height,
            pts_ms: c.pts_ms,
            body_pts_ms: c.body_pts_ms,
            tissue_pts_ms: c.tissue_pts_ms,
        });
    }
}

#[derive(Resource)]
struct FrameSinkTx(crossbeam_channel::Sender<RenderedFrame>);

/// A frame read back for an off-line render (`Present::Offline`).
pub(crate) type OfflineFrame = CapturedFrame;

/// `Present::Offline` wiring: each step lets one update (one frame) run;
/// frames go straight from the render world to the renderer, so a frame
/// never waits on the next step.
pub(crate) struct OfflineGate {
    pub step_rx: crossbeam_channel::Receiver<()>,
    pub frames_tx: crossbeam_channel::Sender<CapturedFrame>,
}

#[derive(Resource)]
struct OfflineStepRx(crossbeam_channel::Receiver<()>);

/// Off-line: once the scene is ready, wait for the next step before each
/// update. Until then the app runs freely to load. Gives up when the
/// renderer drops its end (shutdown).
fn offline_gate(step: Res<OfflineStepRx>, ready: Res<ReadySignal>) {
    if !ready.0.load(Ordering::Acquire) {
        return;
    }
    loop {
        match step.0.recv_timeout(Duration::from_millis(250)) {
            Ok(()) | Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
        }
    }
}

/// Build + run the Bevy app on the calling (dedicated) thread. Returns
/// when the app exits (either via shutdown signal or fatal error).
#[allow(clippy::too_many_arguments)]
pub(super) fn run(
    config: Arc<RendererConfig>,
    pose_rx: watch::Receiver<ArkitPose>,
    skeletal_pose_rx: crossbeam_channel::Receiver<Option<SkeletalPose>>,
    frame_tx: crossbeam_channel::Sender<RenderedFrame>,
    shutdown_rx: crossbeam_channel::Receiver<()>,
    ready_signal: Arc<AtomicBool>,
    prop_cmd_rx: tokio::sync::mpsc::UnboundedReceiver<PropCmd>,
    despawn_cmd_rx: tokio::sync::mpsc::UnboundedReceiver<PropId>,
    grab_cmd_rx: tokio::sync::mpsc::UnboundedReceiver<GrabOrRelease>,
    scene_state_tx: tokio::sync::watch::Sender<SceneState>,
    hud_rx: watch::Receiver<Option<super::office::home_hud::HomeHud>>,
    package: Option<super::scene_package::ScenePackage>,
    weather_bridge: super::scene_weather::WeatherBridge,
    water_bridge: super::scene_water::WaterBridge,
    face_mask_rx: watch::Receiver<bool>,
    screen_rx: watch::Receiver<Option<Arc<super::renderer::ScreenFrame>>>,
    overlay: Option<super::overlay::OverlaySink>,
    offline: Option<OfflineGate>,
) {
    let glb_path = match config.glb_path.canonicalize() {
        Ok(p) => p,
        Err(e) => {
            tracing::error!(
                "cc_render: canonicalize glb {:?} failed: {e}",
                config.glb_path
            );
            return;
        }
    };
    let glb_dir = match glb_path.parent() {
        Some(p) => p.to_path_buf(),
        None => {
            tracing::error!("cc_render: glb has no parent: {:?}", glb_path);
            return;
        }
    };
    let glb_filename = match glb_path.file_name() {
        Some(n) => n.to_string_lossy().to_string(),
        None => {
            tracing::error!("cc_render: glb has no filename: {:?}", glb_path);
            return;
        }
    };

    // Resolve the optional scene GLB. We canonicalize so a relative
    // path passed in via `RendererConfig::scene_glb_path` works from
    // any working directory, then split into (parent_dir, filename).
    // The parent_dir backs a separate `scene://` AssetSource so the
    // scene can live independently of the avatar's directory.
    let scene_dir_and_name: Option<(PathBuf, String)> =
        config.scene_glb_path.as_ref().and_then(|p| {
            let canonical = match p.canonicalize() {
                Ok(c) => c,
                Err(e) => {
                    tracing::error!(
                        target: "cc_render",
                        "canonicalize scene glb {:?} failed: {e} — scene will be skipped",
                        p,
                    );
                    return None;
                }
            };
            let dir = canonical.parent()?.to_path_buf();
            let name = canonical.file_name()?.to_string_lossy().to_string();
            Some((dir, name))
        });

    let map = match load_arkit_map(&config.arkit_map_path) {
        Ok(m) => m,
        Err(e) => {
            tracing::error!("cc_render: load arkit map: {e}");
            return;
        }
    };

    // RenderApp → main App readback channel; for the desktop overlay,
    // RenderApp → the overlay window directly.
    let (cap_tx, cap_rx) = crossbeam_channel::unbounded::<CapturedFrame>();
    let (cap_tx, overlay_px) = match overlay {
        Some(o) => (o.tx, Some(o.target_px)),
        None => (cap_tx, None),
    };
    let (cap_tx, offline_step) = match offline {
        Some(o) => (o.frames_tx, Some(o.step_rx)),
        None => (cap_tx, None),
    };
    // The overlay window picked its size (side x monitor scale).
    let (width, height) = match &overlay_px {
        Some(px) => {
            let side = px.load(std::sync::atomic::Ordering::Acquire).max(16);
            (side, side)
        }
        None => (config.width, config.height),
    };

    // Tick rate from config.fps. Bevy uses ScheduleRunnerPlugin to
    // pace itself when there's no winit window driving the loop.
    //
    // `CC_RENDER_FAST=1` (offline batch render) drops the wait to
    // ZERO so the app ticks as fast as the GPU can render. Combined
    // with the lockstep streaming loop in the smoke binary, this
    // collapses a 5s-of-motion render from ~25s wall to ~3s wall
    // (1280×1280 on Mesa-WSL2). NEVER set this for realtime stream
    // pipelines — Bevy will spin a CPU core flat-out.
    let tick = if offline_step.is_some() {
        Duration::ZERO
    } else if std::env::var("CC_RENDER_FAST").ok().as_deref() == Some("1") {
        tracing::info!(
            target: "cc_render",
            "fast-render: ScheduleRunnerPlugin tick=0 (uncapped fps)"
        );
        Duration::ZERO
    } else {
        Duration::from_secs_f64(1.0 / config.fps.max(1) as f64)
    };

    let mut app = App::new();

    // Register the `env://` asset source so KTX2 environment maps load
    // from a fixed location regardless of where the GLB sits. Resolution
    // order:
    //   1. CC_AVATAR_ENVMAP_DIR env var (absolute or repo-relative)
    //   2. <repo>/avatars/env (working-directory walk-up)
    //   3. <glb_dir>/env (legacy default; matches the old behavior)
    // Must run before `add_plugins(AssetPlugin)` — registered sources are
    // built when AssetPlugin initializes and cannot be added afterward.
    let env_dir = if std::env::var_os("CC_AVATAR_ENVMAP_DIR").is_none() {
        package.as_ref().map(|p|p.geometry.with_file_name("env"))
            .unwrap_or_else(||resolve_envmap_dir(&glb_dir))
    } else { resolve_envmap_dir(&glb_dir) };
    tracing::info!(
        target: "cc_render",
        "asset source 'env://' → {}",
        env_dir.display()
    );
    app.register_asset_source(
        AssetSourceId::from_static("env"),
        AssetSource::build().with_reader(AssetSource::get_default_reader(
            env_dir.to_string_lossy().into_owned(),
        )),
    );

    // Register `scene://` if a separate scene GLB has been configured.
    // Pointing at the scene's parent dir lets `setup_scene` load it via
    // `scene://{filename}#Scene0` regardless of where the avatar lives.
    if let Some((scene_dir, _)) = scene_dir_and_name.as_ref() {
        tracing::info!(
            target: "cc_render",
            "asset source 'scene://' → {}",
            scene_dir.display()
        );
        app.register_asset_source(
            AssetSourceId::from_static("scene"),
            AssetSource::build().with_reader(AssetSource::get_default_reader(
                scene_dir.to_string_lossy().into_owned(),
            )),
        );
    }

    let plugins = DefaultPlugins
            .set(AssetPlugin {
                file_path: glb_dir.to_string_lossy().into_owned(),
                ..default()
            })
            .set(WindowPlugin {
                primary_window: None,
                exit_condition: ExitCondition::DontExit,
                close_when_requested: false,
            })
            .set(LogPlugin {
                // `bevy_animation=error` suppresses the per-track
                // "ComponentNotPresent" warnings: the FBX-exported pose
                // animation (`FBXExportClip_0`) has 172 channels — many
                // target room props (Chair, Sofa, …) or morph-weight
                // tracks on meshes whose target entity doesn't carry a
                // `MorphWeights` component. Bevy warns + skips them
                // (non-fatal); we just don't want the noise.
                filter: "warn,cc_render=info,bevy_render=warn,wgpu=warn,bevy_app=info,\
                     bevy_animation=error"
                    .into(),
                ..default()
            })
            .set(RenderPlugin {
                // `gpu_select::build_render_creation` returns
                // `RenderCreation::Automatic(default_settings)` unless
                // `AVATAR_BEVY_GPU_INDEX=N` is set, in which case it
                // hand-picks the Nth wgpu adapter so Bevy doesn't end
                // up on the same physical GPU as Windows-side encoders
                // (Snipping Tool / NVENC) on a multi-GPU host.
                render_creation: gpu_select::build_render_creation(WgpuSettings {
                    instance_flags: InstanceFlags::default()
                        | InstanceFlags::ALLOW_UNDERLYING_NONCOMPLIANT_ADAPTER,
                    ..default()
                }),
                ..default()
            })
            .disable::<WinitPlugin>()
            // Its process-wide Ctrl+C handler consumes the event, so the
            // host (which owns shutdown) never sees it: the renderer quits
            // and the host keeps running. Installed after the host's (the
            // app builds on the render thread), Windows calls it first.
            .disable::<bevy::app::TerminalCtrlCHandlerPlugin>();
    // Off-line, each update renders its own frame before the next starts:
    // with pipelined rendering the frame would render during the next
    // update, which waits for the next pose, which waits for the frame.
    let plugins = if offline_step.is_some() {
        plugins.disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>()
    } else {
        plugins
    };
    app.add_plugins(plugins)
    .add_plugins(ScheduleRunnerPlugin::run_loop(tick))
    .add_plugins(ExtractResourcePlugin::<capture::CaptureTarget>::default())
    .add_plugins(ExtractResourcePlugin::<LastAppliedPts>::default())
    .add_plugins(ExtractResourcePlugin::<capture::TissueFramePts>::default())
    .insert_resource(DirectionalLightShadowMap {
        size: config.quality.and_then(|q| q.shadow_map()).unwrap_or(4096),
    })
    .insert_resource(GlbAsset {
        filename: glb_filename,
        width,
        height,
        transparent: overlay_px.is_some() || offline_step.is_some(),
        quality: config.quality,
        scene_filename: scene_dir_and_name.as_ref().map(|(_, n)| n.clone()),
        env_background: config.env_background,
        env_background_brightness: config.env_background_brightness,
        cc5_materials: config.cc5_materials,
        // A scene package authors its own lights, exposure and fog.
        studio_lighting: config.studio_lighting && package.is_none(),
    })
    .insert_resource(MaterialNames(parse_material_names_from_glb(&glb_path)))
    .insert_resource(ArkitMapping { map: Arc::new(map) })
    .insert_resource(PoseWatchRx(pose_rx))
    .insert_resource(SkeletalPoseWatchRx(skeletal_pose_rx))
    .insert_resource(LastAppliedPts(0))
    .insert_resource(FrameBridgeRx(cap_rx))
    .insert_resource(FrameSinkTx(frame_tx))
    .insert_resource(ShutdownRx(shutdown_rx))
    .insert_resource(ReadySignal(ready_signal))
    .init_resource::<ReadyMonitor>()
    .init_resource::<PoseAnimation>()
    .init_resource::<CC5BindRotations>()
    .init_resource::<twist::ForearmRigs>()
    .init_resource::<FaceBones>()
    .insert_resource(JointDebugConfig::from_env())
    .init_resource::<JointLabelsSpawned>()
    .insert_resource(hud::HomeHudRx(hud_rx))
    .add_systems(Startup, (setup_scene, configure_gizmo_overlay, hud::spawn_home_hud))
    .add_systems(Update, hud::update_home_hud);
    face_mask::plugin(&mut app, face_mask_rx);
    camera_cut::install(&mut app);
    clips::install(&mut app);
    app.add_systems(
        Update,
        (
            apply_arkit_pose,
            overrides::override_hair_alpha,
            visibility::keep_avatar_skins_visible,
            skinning::normalize_avatar_skin_weights,
            start_pose_animation,
            capture_cc5_bind_rotations,
            twist::capture_forearm_rigs.after(capture_cc5_bind_rotations),
            // Face-bone capture: cache jaw + eye bone entities + their
            // bind-pose rotations once. Cheap, gated on captured flag.
            capture_face_bones,
            // Runs after capture so it can read pelvis_world / eye_axis_world.
            auto_orient_avatar.after(capture_cc5_bind_rotations),
            // Fit camera to avatar AABB (gated by CC_AVATAR_FIT_FRAME).
            // Runs AFTER auto_orient so the orbit doesn't fight the fit.
            fit_camera_to_avatar.after(auto_orient_avatar),
            // Optional: strip authored lights from the environment
            // scene so they don't layer on top of the portrait rig.
            // No-op unless `CC_SCENE_KEEP_LIGHTS=0`.
            strip_scene_lights,
            check_shutdown,
            // Joint-debug overlay: spawn labels lazily after bind capture.
            spawn_joint_labels.after(capture_cc5_bind_rotations),
            // Flip the cross-thread readiness flag once bind capture
            // has completed and the scene has had a settle margin.
            mark_ready_when_settled.after(capture_cc5_bind_rotations),
        ),
    )
    // Skeletal-pose override needs explicit ordering: AFTER the
    // bevy_animation `Animation` set (so we override the animation's
    // last-evaluated pose, even when paused) and BEFORE
    // `TransformSystem::TransformPropagate` (so our writes reach
    // GlobalTransform and thus the GPU this frame). This mirrors the
    // proven pattern in examples/avatar-render-proto.
    .add_systems(
        PostUpdate,
        apply_skeletal_pose
            .after(AnimationSet)
            .before(bevy_rapier3d::plugin::PhysicsSet::SyncBackend)
            .before(TransformSystem::TransformPropagate),
    )
    // Face bones (jaw + eyes) — same scheduling slot as
    // apply_skeletal_pose so the rotations reach GlobalTransform this
    // frame, but explicitly AFTER skeletal so the body-bone writes
    // don't overwrite the head/jaw/eye chain. Reads PoseWatchRx
    // (latest-wins watch) so it sees the freshest A2F weights even
    // when Bevy renders faster than the gate paces them.
    // Forearm twist bones share the hand's roll (the retarget never moves them), after the
    // body pose and before propagation.
    .add_systems(
        PostUpdate,
        twist::distribute_forearm_twist
            .after(apply_skeletal_pose)
            .before(TransformSystem::TransformPropagate),
    )
    .add_systems(
        PostUpdate,
        apply_arkit_face_bones
            .after(apply_skeletal_pose)
            .before(TransformSystem::TransformPropagate),
    )
    // Diagnostic: read MeshMorphWeights AFTER Bevy's `inherit_weights`
    // (PostUpdate) propagates parent MorphWeights to child entities, so
    // we see exactly what's about to hit the GPU. Logs at ~1 Hz.
    .add_systems(PostUpdate, inspect_morph_pipeline)
    // Camera-follow runs in PostUpdate before TransformPropagate so
    // its Transform write reaches GlobalTransform this same frame.
    // Reads pelvis GlobalTransform from the PREVIOUS frame
    // (acceptable 1-frame lag); gated by CC_AVATAR_FOLLOW=1.
    .add_systems(
        PostUpdate,
        follow_avatar_camera
            .after(apply_skeletal_pose)
            .before(TransformSystem::TransformPropagate),
    )
    // Joint-debug skeleton + labels read GlobalTransforms — must run
    // AFTER `TransformPropagate` so the freshly-applied pose is
    // visible. No-op when `CC_AVATAR_DEBUG_JOINTS` != "1".
    .add_systems(
        PostUpdate,
        (draw_joint_skeleton, update_joint_labels).after(TransformSystem::TransformPropagate),
    );

    let packaged = package.is_some();
    if let Some(package) = package {
        app.insert_resource(weather_bridge);
        app.insert_resource(water_bridge);
        environment::install(&mut app, package);
        video_screens::install(&mut app, screen_rx);
    }

    match (&overlay_px, offline_step) {
        // Frames go straight to the overlay window; follow its size.
        (Some(px), _) => {
            app.insert_resource(OverlayTargetPx(px.clone()))
                .add_systems(Update, follow_overlay_size);
        }
        // One frame per step, each a fixed 1/fps later: physics, the idle
        // animation and TAA advance exactly one frame per pose.
        (None, Some(step_rx)) => {
            app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
                1.0 / config.fps.max(1) as f64,
            )))
            .insert_resource(OfflineStepRx(step_rx))
            .add_systems(First, offline_gate);
        }
        (None, None) => {
            app.add_systems(Update, forward_frames);
        }
    }

    // CC5 shaders for materials carrying `extras.cc5`
    // (`RendererConfig::cc5_materials`); the camera adds TAA for CC5 hair,
    // as the studio look does.
    if config.cc5_materials || config.studio_lighting {
        app.add_plugins(bevy::core_pipeline::experimental::taa::TemporalAntiAliasPlugin);
    }
    if config.cc5_materials {
        app.add_plugins(crate::cc_render::cc5_materials::Cc5MaterialsPlugin);
    }
    // Mips for alpha-cutout hair cards (with or without the CC5 shaders),
    // after any texture cap (which runs before this set).
    app.add_systems(
        Update,
        crate::cc_render::cc5_materials::cutout_mipmaps.in_set(crate::cc_render::cc5_materials::Cc5MaterialsSet),
    );
    // CC_AVATAR_MAX_TEXTURE: shrink large maps as they load (before the CC5
    // materials build mips from them), to leave a shared GPU's memory free.
    let max_texture = texture_cap::MaxTexture::from_env()
        .or_else(|| config.quality.and_then(|q| q.max_texture()).map(texture_cap::MaxTexture));
    if let Some(max) = max_texture {
        tracing::info!(target: "cc_render", "texture cap: {} px per side", max.0);
        app.insert_resource(max).add_systems(
            Update,
            texture_cap::cap_texture_size.before(crate::cc_render::cc5_materials::Cc5MaterialsSet),
        );
    }
    app.init_resource::<super::office::timeline::PoseTimeline>();
    capture::install_body_clock(&mut app, config.offline_frame_step);
    if let Err(error) = tissue::install(&mut app, &config.glb_path) {
        tracing::error!(%error, "volumetric tissue setup failed");
        return;
    }
    if let Some(mut phys) = config.physics.clone() {
        let office_enabled = packaged || std::env::var("CC_OFFICE").as_deref() == Ok("1");
        if office_enabled {
            phys.ground_y = Some(0.0);
        }

        physics::install(&mut app, phys, config.glb_path.clone());
        // mpsc::UnboundedReceiver is !Sync; Bevy `Resource` requires
        // Sync, so wrap in Mutex. The polling system locks once per
        // tick, which is cheap.
        app.insert_resource(physics::props::PropCmdRx(std::sync::Mutex::new(
            prop_cmd_rx,
        )));
        app.insert_resource(physics::props::DespawnCmdRx(std::sync::Mutex::new(
            despawn_cmd_rx,
        )));
        app.insert_resource(physics::props::GrabCmdRx(std::sync::Mutex::new(
            grab_cmd_rx,
        )));
        app.insert_resource(physics::props::SceneStateTx(scene_state_tx));
        if office_enabled {
            super::office::systems::install(&mut app);
        }
    } else {
        // Physics disabled (e.g. CC_PHYSICS_DISABLE=1) — drop the
        // channels so the renderer's `Sender`s don't block expecting a
        // receiver. The cdylib still ships rapier in the binary; the
        // user just opted out at runtime.
        drop((prop_cmd_rx, despawn_cmd_rx, grab_cmd_rx, scene_state_tx));
    }

    // RenderApp side: install texture-to-buffer copy + sender.
    let render_app = app.sub_app_mut(RenderApp);
    render_app.insert_resource(CaptureChannelTx { tx: cap_tx });
    render_app.insert_resource(MonotonicCaptureClock {
        frame_count: 0,
        frame_interval_ms: 1000_u64 / config.fps.max(1) as u64,
    });
    if overlay_px.is_some() {
        render_app
            .init_resource::<capture::ReadbackRing>()
            .add_systems(Render, capture::copy_render_target_ring.in_set(RenderSet::Cleanup));
    } else {
        render_app.add_systems(Render, copy_render_target_to_cpu.in_set(RenderSet::Cleanup));
    }

    app.run();
}

/// The overlay window's wanted render size (physical pixels per side).
#[derive(Resource)]
struct OverlayTargetPx(Arc<std::sync::atomic::AtomicU32>);

/// Resize the render target when the overlay is scaled or moved to a
/// monitor of another scale. The camera follows the image's size; the
/// readback ring follows the GPU image's.
fn follow_overlay_size(
    px: Res<OverlayTargetPx>,
    target: Option<ResMut<capture::CaptureTarget>>,
    mut images: ResMut<Assets<Image>>,
) {
    let Some(mut target) = target else { return };
    let side = px.0.load(Ordering::Acquire).clamp(16, 4096);
    if target.width == side && target.height == side {
        return;
    }
    let Some(image) = images.get_mut(&target.image) else { return };
    image.resize(bevy::render::render_resource::Extent3d { width: side, height: side, depth_or_array_layers: 1 });
    tracing::info!(target: "cc_render", "overlay: render target {}x{} -> {side}x{side}", target.width, target.height);
    target.width = side;
    target.height = side;
}

/// Resolve the directory holding KTX2 environment maps (`pisa_diffuse…`,
/// `pisa_specular…`). The renderer registers this as the `env://` asset
/// source so loads work no matter where the GLB sits on disk.
///
/// Order:
///   1. `CC_AVATAR_ENVMAP_DIR` env var
///   2. Walk up from the current working directory looking for
///      `avatars/env/`
///   3. Fall back to `<glb_dir>/env`
fn resolve_envmap_dir(glb_dir: &Path) -> PathBuf {
    if let Ok(p) = std::env::var("CC_AVATAR_ENVMAP_DIR") {
        let pb = PathBuf::from(p);
        if pb.is_dir() {
            return pb;
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        let mut cur = cwd.as_path();
        loop {
            let candidate = cur.join("avatars").join("env");
            if candidate.is_dir() {
                return candidate;
            }
            match cur.parent() {
                Some(p) => cur = p,
                None => break,
            }
        }
    }
    glb_dir.join("env")
}

/// Re-export for the test/diagnostic path that wants to verify the
/// asset paths exist before kicking the renderer.
#[allow(dead_code)]
pub(super) fn validate_asset_paths(glb: &Path, map: &Path) -> anyhow::Result<()> {
    if !glb.exists() {
        anyhow::bail!("GLB not found: {:?}", glb);
    }
    if !map.exists() {
        anyhow::bail!("ARKit map not found: {:?}", map);
    }
    let _ = PathBuf::from(glb);
    Ok(())
}
