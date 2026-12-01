//! Display-only camera cuts to authored package views (the node's `camera_view` input),
//! for example from the room camera to the desk "webcam" once the avatar is seated.
//! Applies once per cut revision; never motion input.
use bevy::{
    core_pipeline::tonemapping::Tonemapping,
    prelude::*,
    render::view::{ColorGrading, ColorGradingGlobal, ColorGradingSection},
};
use crate::cc_render::{office::controller::OfficeController, scene_package::ScenePackage};

/// Set once a cut has been applied; the follow camera then stays put.
#[derive(Resource, Default)]
pub(crate) struct CameraCutActive(pub bool);

/// Where the avatar's eyes look: the cut camera's lens, so a video call reads as eye contact.
/// `None` until a cut; the eyes then follow the face weights.
#[derive(Resource, Default)]
pub(crate) struct GazeTarget(pub Option<Vec3>);

pub(super) fn install(app: &mut App) {
    app.init_resource::<CameraCutActive>()
        .init_resource::<GazeTarget>()
        .add_systems(Update, apply_camera_cut);
}

/// Tonemapper by name; unknown names keep the condo's AgX.
pub(super) fn tonemapping(name: &str) -> Tonemapping {
    match name {
        "aces" => Tonemapping::AcesFitted,
        "tony" => Tonemapping::TonyMcMapface,
        "blender" => Tonemapping::BlenderFilmic,
        "reinhard" => Tonemapping::ReinhardLuminance,
        _ => Tonemapping::AgX,
    }
}

/// [post saturation, contrast, lift] as a grade applied equally to shadows, midtones and highlights.
pub(super) fn grade([saturation, contrast, lift]: [f32; 3]) -> ColorGrading {
    ColorGrading::with_identical_sections(
        ColorGradingGlobal { post_saturation: saturation, ..default() },
        ColorGradingSection { contrast, lift, ..default() },
    )
}

fn apply_camera_cut(
    office: Option<Res<OfficeController>>,
    package: Option<Res<ScenePackage>>,
    weather: Option<ResMut<super::weather_transition::AppliedWeather>>,
    mut cameras: Query<(Entity, &mut Transform, &mut Projection), (With<Camera3d>, Without<DirectionalLight>)>,
    mut active: ResMut<CameraCutActive>,
    mut gaze: ResMut<GazeTarget>,
    mut applied: Local<u64>,
    mut commands: Commands,
) {
    let (Some(office), Some(package)) = (office, package) else { return };
    let Some((revision, cut)) = office.camera_cut.as_ref() else { return };
    if *revision == *applied { return; }
    *applied = *revision;
    let Some(view) = package.cameras.iter().find(|camera| camera.id == cut.view) else {
        tracing::warn!(target: "cc_render", view = %cut.view, "camera_view: unknown package camera");
        return;
    };
    for (entity, mut transform, mut projection) in &mut cameras {
        *transform = Transform::from_translation(Vec3::from(view.position))
            .looking_at(Vec3::from(view.look_at), Vec3::Y);
        if let Projection::Perspective(perspective) = &mut *projection {
            perspective.fov = view.fov_deg.to_radians();
        }
        if let Some(name) = &cut.tonemap {
            commands.entity(entity).insert(tonemapping(name));
        }
        if let Some(values) = cut.grade {
            commands.entity(entity).insert(grade(values));
        }
    }
    if let (Some(ev100), Some(mut weather)) = (cut.ev100, weather) {
        weather.set_exposure_override(Some(ev100.clamp(6.0, 18.0)));
    }
    active.0 = true;
    gaze.0 = Some(Vec3::from(view.position));
    tracing::info!(target: "cc_render", view = %cut.view, revision, ev100 = ?cut.ev100,
        tonemap = ?cut.tonemap, grade = ?cut.grade, "camera cut applied");
}
