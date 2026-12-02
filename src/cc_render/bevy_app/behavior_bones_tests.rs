//! The behavior layer leaves the head, neck and eye bones bit-identical (openspec:
//! add-ellsa-behavior-face, "Behavior Composition Isolation", task 2.8).
//!
//! The same idle and speech face streams are composed with and without behavior frames (as the
//! node's tick composes them: idle + gated lane frame → `FaceLayers::on_live`), then drive
//! `apply_arkit_face_bones` in a headless app on a fixed clock, with and without a gaze target.
//! Body and root bones are not driven by the face pose at all (`apply_skeletal_pose` never reads
//! `PoseWatchRx`), so this pass covers every bone the face pose can reach.

use super::*;
use crate::arkit::{BlendshapeFrame, ARKIT_52};
use crate::cc_render::behavior_gate::BehaviorGate;
use crate::cc_render::face_layers::FaceLayers;
use std::time::{Duration, Instant};

const BONES: [&str; 9] = ["neck", "head", "l_eye", "r_eye", "jaw", "upper_jaw", "tongue1", "tongue2", "tongue3"];

struct Rig {
    app: App,
    tx: watch::Sender<ArkitPose>,
    bones: [Entity; 9],
}

fn bone(world: &mut World, parent: Option<Entity>, at: Vec3, rot: Quat) -> Entity {
    let e = world.spawn((Transform { translation: at, rotation: rot, ..default() }, GlobalTransform::default())).id();
    if let Some(p) = parent {
        world.entity_mut(p).add_child(e);
    }
    e
}

fn rig(gaze: Option<Vec3>) -> Rig {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, TransformPlugin, HierarchyPlugin));
    app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(Duration::from_millis(33)));
    let (tx, rx) = watch::channel(ArkitPose::default());
    app.insert_resource(PoseWatchRx(rx));
    app.insert_resource(ArkitMapping {
        map: std::sync::Arc::new(super::super::assets::ArkitMap {
            mapping: Default::default(),
            correctives: Vec::new(),
            jaw_open_deg: Some(28.0),
            jaw_pivot_m: None,
        }),
    });
    app.insert_resource(super::super::camera_cut::GazeTarget(gaze));
    let w = app.world_mut();
    let tilt = Quat::from_rotation_z(0.3) * Quat::from_rotation_x(-0.1);
    let root = bone(w, None, Vec3::ZERO, Quat::IDENTITY);
    let neck = bone(w, Some(root), Vec3::new(0.0, 1.45, 0.0), Quat::from_rotation_x(0.05));
    let head = bone(w, Some(neck), Vec3::new(0.0, 0.1, 0.01), tilt);
    let l_eye = bone(w, Some(head), Vec3::new(0.032, 0.06, 0.08), tilt.inverse());
    let r_eye = bone(w, Some(head), Vec3::new(-0.032, 0.06, 0.08), tilt.inverse());
    let jaw = bone(w, Some(head), Vec3::new(0.0, -0.02, 0.02), Quat::from_rotation_z(1.57));
    let upper_jaw = bone(w, Some(head), Vec3::new(0.0, 0.0, 0.03), Quat::IDENTITY);
    let tongue1 = bone(w, Some(jaw), Vec3::new(0.0, 0.0, 0.02), Quat::IDENTITY);
    let tongue2 = bone(w, Some(tongue1), Vec3::new(0.0, 0.0, 0.01), Quat::IDENTITY);
    let tongue3 = bone(w, Some(tongue2), Vec3::new(0.0, 0.0, 0.01), Quat::IDENTITY);
    let rest = |e: Entity, w: &World| w.get::<Transform>(e).unwrap().rotation;
    let face = FaceBones {
        captured: true,
        jaw_root: Some(jaw),
        l_eye: Some(l_eye),
        r_eye: Some(r_eye),
        upper_jaw: Some(upper_jaw),
        tongue1: Some(tongue1),
        tongue2: Some(tongue2),
        tongue3: Some(tongue3),
        neck: Some(neck),
        head: Some(head),
        neck_rest: rest(neck, w),
        head_rest: rest(head, w),
        jaw_root_rest: rest(jaw, w),
        jaw_root_rest_t: w.get::<Transform>(jaw).unwrap().translation,
        l_eye_rest: rest(l_eye, w),
        r_eye_rest: rest(r_eye, w),
        upper_jaw_rest: Quat::IDENTITY,
        tongue1_rest: Quat::IDENTITY,
        tongue2_rest: Quat::IDENTITY,
        tongue3_rest: Quat::IDENTITY,
    };
    app.insert_resource(face);
    app.add_systems(Update, apply_arkit_face_bones);
    app.update();
    Rig { app, tx, bones: [neck, head, l_eye, r_eye, jaw, upper_jaw, tongue1, tongue2, tongue3] }
}

impl Rig {
    /// Show `pose` for one frame: every bone's transform, as bits.
    fn show(&mut self, pose: ArkitPose) -> Vec<[u32; 10]> {
        self.tx.send_replace(pose);
        self.app.update();
        self.bones
            .iter()
            .map(|e| {
                let t = self.app.world().get::<Transform>(*e).unwrap();
                let mut bits = [0u32; 10];
                for (i, x) in t.translation.to_array().into_iter().chain(t.rotation.to_array()).chain(t.scale.to_array()).enumerate() {
                    bits[i] = x.to_bits();
                }
                bits
            })
            .collect()
    }
}

/// Idle face, speech poses (Audio2Face-like, including eye look and jaw) and a loud behavior
/// frame, composed per frame with and without the lane, through listening, speaking, the fade
/// and listening again. Returns (without, with, speech weight) per frame.
fn face_streams() -> Vec<(ArkitPose, ArkitPose, f32)> {
    let gate = BehaviorGate::shipped();
    let idle = |t: u32| ArkitPose {
        weights: [("mouthSmileLeft", 0.08), ("mouthSmileRight", 0.08), ("browInnerUp", 0.02), ("jawOpen", 0.0),
            ("eyeBlinkLeft", (t % 9) as f32 / 9.0), ("eyeBlinkRight", (t % 9) as f32 / 9.0)]
            .into_iter()
            .map(|(k, v)| (k.to_string(), v))
            .collect(),
        pts_ms: 0,
    };
    let speech = |t: u32| {
        crate::cc_render::CcRenderNode::arkit_pose_from_json(
            &BlendshapeFrame::new(std::array::from_fn(|j| ((t as usize * 3 + j) % 11) as f32 / 11.0), t as u64 * 33, None)
                .to_json(),
        )
        .unwrap()
    };
    let behavior: [f32; ARKIT_52] = std::array::from_fn(|j| 0.2 + (j % 5) as f32 * 0.15);
    let t0 = Instant::now();
    let (mut plain, mut lane) = (FaceLayers::default(), FaceLayers::default());
    (0..90u32)
        .map(|t| {
            let now = t0 + Duration::from_millis(t as u64 * 33);
            if (20..50).contains(&t) {
                plain.on_speech(speech(t), now);
                lane.on_speech(speech(t), now);
            }
            let w = lane.speech_weight(now);
            let a = plain.on_live(idle(t), now);
            let mut live = idle(t);
            gate.compose_onto(&mut live, &behavior, w);
            (a, lane.on_live(live, now), w)
        })
        .collect()
}

#[test]
fn head_neck_and_eye_bones_are_bit_identical_with_and_without_behavior() {
    let streams = face_streams();
    assert!(streams.iter().any(|(a, b, _)| a.weights["browInnerUp"] != b.weights["browInnerUp"]), "lane active");
    for gaze in [Some(Vec3::new(0.3, 1.6, 2.0)), None] {
        let (mut plain, mut lane) = (rig(gaze), rig(gaze));
        let mut jaw_moved_listening = false;
        for (t, (a, b, w)) in streams.iter().enumerate() {
            let (x, y) = (plain.show(a.clone()), lane.show(b.clone()));
            for (i, name) in BONES.iter().enumerate() {
                match *name {
                    // The listening jawOpen cap (0.04) may turn the jaw; while speech owns the
                    // mouth (weight 1) the jaw is the speech jaw exactly.
                    "jaw" if *w < 1.0 => jaw_moved_listening |= x[i] != y[i],
                    _ => assert_eq!(x[i], y[i], "gaze {gaze:?}, frame {t} (speech weight {w}): {name}"),
                }
            }
        }
        assert!(jaw_moved_listening, "the jaw cap is visible while listening (by design)");
    }
}
