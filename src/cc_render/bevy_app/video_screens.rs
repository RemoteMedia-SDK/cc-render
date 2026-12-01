//! The call's remote video on the room's displays (`ScenePackage::video_screens`): a quad laid
//! over each authored display shows the latest frame, cropped to fill it, as an emissive picture
//! under the scene's exposure. A screen stays hidden (the display as authored) until video
//! arrives, and hides again when the video stops. No avatar state.
//!
//! Each picture's texture keeps one size for its whole life and frames are written straight into
//! it on the render queue: in Bevy 0.15 a material keeps sampling the GPU texture it was prepared
//! with, so replacing the `Image` asset would leave the screen showing its first (black) texture,
//! and touching the material to rebind it corrupts other meshes' bindings (see `overrides.rs`).
use crate::cc_render::renderer::ScreenFrame;
use crate::cc_render::scene_package::{SceneVideoScreen, ScenePackage};
use bevy::{
    image::ImageSampler,
    pbr::NotShadowCaster,
    prelude::*,
    render::{
        extract_resource::{ExtractResource, ExtractResourcePlugin},
        render_asset::{RenderAssetUsages, RenderAssets},
        render_resource::{
            Extent3d, ImageCopyTexture, ImageDataLayout, Origin3d, TextureAspect, TextureDimension,
            TextureFormat,
        },
        renderer::RenderQueue,
        texture::GpuImage,
        Render, RenderApp, RenderSet,
    },
};
use std::sync::Arc;
use tokio::sync::watch;

/// The video stops showing this long after its last frame (the caller left, or the camera is off).
const STALE_AFTER_S: f32 = 2.0;
/// Picture texture width in pixels; its height follows the screen's aspect.
const PICTURE_WIDTH: u32 = 640;

#[derive(Resource)]
pub(super) struct ScreenFrameRx(pub watch::Receiver<Option<Arc<ScreenFrame>>>);

#[derive(Component)]
pub(super) struct VideoScreen {
    image: Handle<Image>,
    /// The picture texture's fixed size.
    size: (u32, u32),
    /// Real time of the last frame shown.
    shown_at: Option<f32>,
}

/// One picture to write: its texture, size and RGBA rows.
#[derive(Clone)]
pub(super) struct Picture {
    image: AssetId<Image>,
    size: (u32, u32),
    rgba: Arc<Vec<u8>>,
}

/// The latest pictures for the render world; `revision` advances with every new frame.
#[derive(Resource, Clone, Default, ExtractResource)]
pub(super) struct ScreenUploads {
    revision: u64,
    pictures: Vec<Picture>,
}

pub(super) fn install(app: &mut App, rx: watch::Receiver<Option<Arc<ScreenFrame>>>) {
    app.insert_resource(ScreenFrameRx(rx))
        .init_resource::<ScreenUploads>()
        .add_plugins(ExtractResourcePlugin::<ScreenUploads>::default())
        .add_systems(Startup, spawn)
        .add_systems(Update, show_frames);
    if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
        // After the picture textures exist (PrepareAssets), before anything draws with them.
        render_app.add_systems(Render, write_pictures.in_set(RenderSet::PrepareResources));
    }
}

fn picture_size(screen: &SceneVideoScreen) -> (u32, u32) {
    let height = (PICTURE_WIDTH as f32 * screen.size_m[1] / screen.size_m[0]).round() as u32;
    (PICTURE_WIDTH, height.clamp(1, 4 * PICTURE_WIDTH))
}

fn blank((width, height): (u32, u32)) -> Image {
    let mut image = Image::new_fill(
        Extent3d { width, height, depth_or_array_layers: 1 },
        TextureDimension::D2,
        &[0, 0, 0, 255],
        TextureFormat::Rgba8UnormSrgb,
        // Written on the render queue from then on; the main world never changes it.
        RenderAssetUsages::RENDER_WORLD,
    );
    image.sampler = ImageSampler::linear();
    image
}

fn spawn(
    mut commands: Commands,
    package: Res<ScenePackage>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    for screen in &package.video_screens {
        let size = picture_size(screen);
        let image = images.add(blank(size));
        commands.spawn((
            Name::new(format!("Video screen: {}", screen.id)),
            Mesh3d(meshes.add(Rectangle::new(screen.size_m[0], screen.size_m[1]))),
            MeshMaterial3d(materials.add(material(screen, image.clone()))),
            screen.transform(),
            Visibility::Hidden,
            NotShadowCaster,
            VideoScreen { image, size, shown_at: None },
        ));
        tracing::info!(target: "cc_render", "video screen: {} size={:?} nits={} picture={size:?}",
            screen.id, screen.size_m, screen.luminance_nits);
    }
}

/// A glossy black panel whose picture is light it emits, so exposure and tone mapping treat it
/// like the room's other light sources.
fn material(screen: &SceneVideoScreen, image: Handle<Image>) -> StandardMaterial {
    StandardMaterial {
        base_color: Color::BLACK,
        emissive: LinearRgba::rgb(screen.luminance_nits, screen.luminance_nits, screen.luminance_nits),
        emissive_texture: Some(image),
        emissive_exposure_weight: 1.0,
        perceptual_roughness: 0.24,
        metallic: 0.0,
        ..default()
    }
}

/// The centred region of a `width`x`height` frame with the picture's aspect: (x, y, w, h).
pub(super) fn fill_crop(width: u32, height: u32, aspect: f32) -> (u32, u32, u32, u32) {
    if width as f32 / height as f32 > aspect {
        let w = ((height as f32 * aspect).round() as u32).clamp(1, width);
        ((width - w) / 2, 0, w, height)
    } else {
        let h = ((width as f32 / aspect).round() as u32).clamp(1, height);
        (0, (height - h) / 2, width, h)
    }
}

/// The frame's centred crop sampled (nearest pixel centre) to a `width`x`height` picture.
pub(super) fn resample_crop(frame: &ScreenFrame, (width, height): (u32, u32)) -> Vec<u8> {
    let (x0, y0, cw, ch) = fill_crop(frame.width, frame.height, width as f32 / height as f32);
    let centre = |t: u32, crop: u32, n: u32| ((2 * t as u64 + 1) * crop as u64 / (2 * n as u64)) as usize;
    let mut out = Vec::with_capacity(width as usize * height as usize * 4);
    for ty in 0..height {
        let row = (y0 as usize + centre(ty, ch, height)) * frame.width as usize;
        for tx in 0..width {
            let i = (row + x0 as usize + centre(tx, cw, width)) * 4;
            out.extend_from_slice(&frame.rgba[i..i + 4]);
        }
    }
    out
}

fn show_frames(
    mut rx: ResMut<ScreenFrameRx>,
    time: Res<Time<Real>>,
    mut uploads: ResMut<ScreenUploads>,
    mut screens: Query<(&mut VideoScreen, &mut Visibility)>,
) {
    let now = time.elapsed_secs();
    let fresh = rx.0.has_changed().unwrap_or(false);
    let latest = rx.0.borrow_and_update().clone();
    let frame = latest.as_deref().filter(|_| fresh);
    if let Some(frame) = frame {
        let mut pictures: Vec<Picture> = Vec::new();
        for (screen, _) in &screens {
            // Screens of one size share the resampled picture.
            let rgba = pictures.iter().find(|p| p.size == screen.size).map(|p| p.rgba.clone())
                .unwrap_or_else(|| Arc::new(resample_crop(frame, screen.size)));
            pictures.push(Picture { image: screen.image.id(), size: screen.size, rgba });
        }
        uploads.revision += 1;
        uploads.pictures = pictures;
    }
    for (mut screen, mut visibility) in &mut screens {
        match frame {
            Some(frame) => {
                if screen.shown_at.is_none() {
                    tracing::info!(target: "cc_render", "video screen showing {}x{}", frame.width, frame.height);
                }
                screen.shown_at = Some(now);
                visibility.set_if_neq(Visibility::Inherited);
            }
            None => {
                if screen.shown_at.is_some_and(|at| now - at > STALE_AFTER_S) {
                    screen.shown_at = None;
                    visibility.set_if_neq(Visibility::Hidden);
                    tracing::info!(target: "cc_render", "video screen idle");
                }
            }
        }
    }
}

/// Render world: write each new picture into its texture.
fn write_pictures(
    uploads: Res<ScreenUploads>,
    images: Res<RenderAssets<GpuImage>>,
    queue: Res<RenderQueue>,
    mut written: Local<u64>,
) {
    if uploads.revision == *written {
        return;
    }
    let mut complete = true;
    for picture in &uploads.pictures {
        let (width, height) = picture.size;
        // Not prepared yet (the first frames): try again next frame.
        let Some(gpu) = images.get(picture.image).filter(|g| g.size == UVec2::new(width, height)) else {
            complete = false;
            continue;
        };
        queue.write_texture(
            ImageCopyTexture { texture: &gpu.texture, mip_level: 0, origin: Origin3d::ZERO, aspect: TextureAspect::All },
            &picture.rgba,
            ImageDataLayout { offset: 0, bytes_per_row: Some(width * 4), rows_per_image: Some(height) },
            Extent3d { width, height, depth_or_array_layers: 1 },
        );
    }
    if complete {
        *written = uploads.revision;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crop_fills_the_picture_from_the_centre() {
        // 4:3 camera on a 16:9 screen: full width, middle rows.
        assert_eq!(fill_crop(640, 480, 16.0 / 9.0), (0, 60, 640, 360));
        // Wider than the screen: full height, middle columns.
        assert_eq!(fill_crop(1920, 800, 16.0 / 9.0), (249, 0, 1422, 800));
        assert_eq!(fill_crop(1280, 720, 16.0 / 9.0), (0, 0, 1280, 720));
        assert_eq!(fill_crop(1, 1, 16.0 / 9.0), (0, 0, 1, 1));
    }

    fn frame(width: u32, height: u32) -> ScreenFrame {
        // Each pixel encodes its column in red and its row in green.
        let rgba = (0..height).flat_map(|y| (0..width).flat_map(move |x| [x as u8, y as u8, 0, 255])).collect();
        ScreenFrame { width, height, rgba }
    }

    #[test]
    fn resample_takes_the_centred_crop_upright() {
        // 8x6 into a 2:1 picture keeps rows 1..5; 4x2 samples every other pixel centre.
        let picture = resample_crop(&frame(8, 6), (4, 2));
        assert_eq!(picture.len(), 4 * 2 * 4);
        assert_eq!(&picture[..4], &[1, 2, 0, 255]);
        assert_eq!(&picture[picture.len() - 4..], &[7, 4, 0, 255]);
        // Same size and aspect: unchanged, not mirrored.
        let same = frame(4, 2);
        assert_eq!(resample_crop(&same, (4, 2)), same.rgba);
    }

    #[test]
    fn desk_call_monitor_faces_the_chair_over_the_screen_mesh() {
        let package: ScenePackage =
            serde_json::from_str(include_str!("../../../scenes/toronto_condo/scene-desk-call.json")).unwrap();
        package.validate().unwrap();
        let screen = package.video_screens.iter().find(|s| s.id == "workspace_monitor").unwrap();
        let chair = package.props.iter().find(|p| p.object.id == "workspace_chair").unwrap();
        let monitor = package.solids.iter().find(|s| s.id == "workspace_monitor").unwrap();
        // In plan: the chair sits well below the screen.
        let to_chair = (Vec3::from(chair.object.position) - Vec3::from(screen.center)) * Vec3::new(1.0, 0.0, 1.0);
        assert!(Vec3::from(screen.normal).dot(to_chair) > 0.95 * to_chair.length(), "faces the seated caller");
        // Within the monitor's bounds, on the screen face (x = 1.672) and smaller than it (0.692 x 0.39 m).
        for axis in 0..3 {
            assert!((screen.center[axis] - monitor.position[axis]).abs() < monitor.half_extents[axis]);
        }
        assert!((1.668..1.672).contains(&screen.center[0]));
        assert!(screen.size_m[0] < 0.692 && screen.size_m[1] < 0.39);
    }

    fn package() -> ScenePackage {
        serde_json::from_value(serde_json::json!({
            "schema_version":1,"id":"test","geometry":"missing.glb","floor_y":0,
            "solids":[{"id":"floor","position":[0,-0.1,0],"half_extents":[6,0.1,5]}],
            "cameras":[{"id":"living","position":[0,1,-3],"look_at":[0,1,0],"fov_deg":60}],
            "traffic":[],"lake_center":[0,-90,1000],"lake_size":[6000,6000],
            "geographic_origin":[43.64,-79.39],"provenance":"fixture",
            "video_screens":[{"id":"monitor","center":[1.67,1.2,-3.15],"normal":[-1,0,0],
                "size_m":[0.68,0.38],"luminance_nits":200}]
        })).unwrap()
    }

    #[test]
    fn a_screen_shows_while_video_arrives_and_hides_after() {
        let (tx, rx) = watch::channel(None);
        let mut app = App::new();
        app.add_plugins(MinimalPlugins)
            .init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .init_resource::<Assets<Image>>()
            .insert_resource(package());
        install(&mut app, rx);
        app.update();
        let mut query = app.world_mut().query::<(&VideoScreen, &Visibility, &Transform)>();
        let (_, visibility, transform) = query.single(app.world());
        assert_eq!(*visibility, Visibility::Hidden);
        assert_eq!(transform.translation, Vec3::new(1.67, 1.2, -3.15));

        tx.send(Some(Arc::new(frame(64, 36)))).unwrap();
        app.update();
        let (screen, visibility, _) = query.single(app.world());
        assert_eq!(*visibility, Visibility::Inherited);
        let image = app.world().resource::<Assets<Image>>().get(&screen.image).unwrap();
        // 0.68 x 0.38 m at 640 px wide; the texture never changes size.
        assert_eq!((image.texture_descriptor.size.width, image.texture_descriptor.size.height), (640, 358));
        let uploads = app.world().resource::<ScreenUploads>();
        assert_eq!(uploads.revision, 1);
        assert_eq!(uploads.pictures.len(), 1);
        assert_eq!(uploads.pictures[0].image, screen.image.id());
        assert_eq!(uploads.pictures[0].rgba.len(), 640 * 358 * 4);

        // No new frame: still showing until the video is stale, and nothing new to write.
        app.update();
        assert_eq!(*query.single(app.world()).1, Visibility::Inherited);
        assert_eq!(app.world().resource::<ScreenUploads>().revision, 1);
        let mut screens = app.world_mut().query::<&mut VideoScreen>();
        screens.single_mut(app.world_mut()).shown_at = Some(-STALE_AFTER_S - 1.0);
        app.update();
        assert_eq!(*query.single(app.world()).1, Visibility::Hidden);
    }
}
