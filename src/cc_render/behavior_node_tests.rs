//! The behavior lane inside `CcRenderNode` (openspec: add-ellsa-behavior-face): routing,
//! layer rejection, barge-in, composition with the idle and speech faces, and telemetry.

use super::*;
use crate::arkit::{BlendshapeBlock, BlockClock, ARKIT_52};
use crate::cc_render::face_layers::{is_articulation, FaceLayers};
use crate::cc_render::renderer::RenderedFrame;

#[derive(Default)]
struct Recorder {
    poses: parking_lot::Mutex<Vec<ArkitPose>>,
}

impl Renderer for Recorder {
    fn push_pose(&self, pose: ArkitPose) {
        self.poses.lock().push(pose);
    }
    fn push_skeletal_pose(&self, _pose: Option<SkeletalPose>) {}
    fn drain_frames(&self, sink: &mut Vec<RenderedFrame>) {
        sink.push(RenderedFrame { pixels: vec![0; 4], width: 1, height: 1, pts_ms: 0, body_pts_ms: None,
            tissue_pts_ms: None });
    }
}

fn idx(name: &str) -> usize {
    ARKIT_BLENDSHAPE_NAMES.iter().position(|n| *n == name).unwrap()
}

fn node(idle_face: bool, realtime_mode: bool) -> (CcRenderNode, Arc<Recorder>) {
    let renderer = Arc::new(Recorder::default());
    let config = CcRenderConfig { realtime_mode, idle_face, ..Default::default() };
    (CcRenderNode::with_renderer(config, renderer.clone()), renderer)
}

fn block(clock: BlockClock, epoch: u64, frames: Vec<[f32; ARKIT_52]>) -> serde_json::Value {
    BlendshapeBlock {
        clock,
        fps: 30.0,
        frames,
        speech_epoch: epoch,
        content_start_ms: (clock == BlockClock::Speech).then_some(0),
        source_start_ms: 1_000,
        source_end_ms: 1_800,
        emitted_at_ms: 1_900,
    }
    .to_json()
}

/// A behavior frame that tries every channel: lids, eye look, articulation, upper face.
fn loud_frame() -> [f32; ARKIT_52] {
    [0.5; ARKIT_52]
}

async fn send(node: &CcRenderNode, v: serde_json::Value) {
    node.process_streaming(RuntimeData::Json(v), None, |_| Ok(())).await.unwrap();
}

async fn tick(node: &CcRenderNode, index: u64) -> Vec<RuntimeData> {
    let out = Arc::new(parking_lot::Mutex::new(Vec::new()));
    let sink = out.clone();
    node.tick(
        Tick { clock_id: "avatar".into(), pts_us: index * 1_000_000 / 30, frame_idx: index, deadline_us: 0 },
        None,
        Box::new(move |d| {
            sink.lock().push(d);
            Ok(())
        }),
    )
    .await
    .unwrap();
    let v = std::mem::take(&mut *out.lock());
    v
}

/// Queue `seconds` of speech audio and a full-weight Audio2Face pose every 33 ms.
fn queue_speech(node: &CcRenderNode, seconds: u64) {
    let mut audio = node.audio_buf.lock();
    let epoch = audio.speech_epoch;
    audio.push_audio(&vec![0.1; 16_000 * seconds as usize], 16_000, 1, Some(epoch), None).unwrap();
    for i in 0..seconds * 30 {
        let arkit: [f32; ARKIT_52] = std::array::from_fn(|j| ((i as usize * 7 + j) % 10) as f32 / 10.0);
        let mut pose = CcRenderNode::frame_to_pose(&BlendshapeFrame::new(arkit, i * 33, None));
        pose.pts_ms = i * 33;
        audio.faces.push_back(pose);
    }
}

fn stats_outputs(out: &[RuntimeData]) -> usize {
    out.iter().filter(|d| matches!(d, RuntimeData::Json(v) if v["kind"] == "behavior_lane_stats")).count()
}

#[tokio::test]
async fn valid_block_is_queued_for_display_and_speech_queues_are_unchanged() {
    let (node, _) = node(true, true);
    queue_speech(&node, 1);
    let (faces, samples) = { let a = node.audio_buf.lock(); (a.faces.len(), a.samples.len()) };
    send(&node, block(BlockClock::Wall, 0, vec![loud_frame(); 24])).await;
    assert_eq!(node.behavior.lock().queued(), (24, 0));
    let a = node.audio_buf.lock();
    assert_eq!((a.faces.len(), a.samples.len()), (faces, samples));
    assert!(node.first_bs_recv_at.lock().is_none(), "not speech face input");
}

#[tokio::test]
async fn malformed_blocks_and_foreign_layers_are_rejected_and_counted() {
    let (node, renderer) = node(false, true);
    let mut short = block(BlockClock::Wall, 0, vec![loud_frame(); 24]);
    short["frames"][3] = serde_json::json!(vec![0.0; 51]);
    send(&node, short).await;
    let mut speech = block(BlockClock::Speech, 0, vec![loud_frame(); 24]);
    speech.as_object_mut().unwrap().remove("content_start_ms");
    send(&node, speech).await;
    let frame = |layer: serde_json::Value| {
        let mut v = BlendshapeFrame::new([0.3; ARKIT_52], 0, None).to_json();
        v["layer"] = layer;
        v
    };
    for layer in [serde_json::json!("behavior"), serde_json::json!("affect"), serde_json::json!("gaze"),
        serde_json::json!("idle"), serde_json::json!(7)] {
        let mut live = frame(layer);
        live["live"] = serde_json::json!(true);
        send(&node, live).await;
    }
    let lane = node.behavior.lock();
    assert_eq!(lane.queued(), (0, 0));
    assert!(!lane.received(), "no lane frame was added");
    assert_eq!(lane.stats.rejected.get("frame_width"), Some(&1));
    assert_eq!(lane.stats.rejected.get("content_start"), Some(&1));
    assert_eq!(lane.stats.rejected.get("behavior_frame"), Some(&1));
    assert_eq!(lane.stats.rejected.get("layer"), Some(&4));
    assert!(renderer.poses.lock().is_empty(), "no rejected frame reached any layer");
    assert!(node.audio_buf.lock().faces.is_empty());
}

#[tokio::test]
async fn speech_tagged_frames_are_todays_speech_frames() {
    let (node, _) = node(false, true);
    let untagged = BlendshapeFrame::new([0.3; ARKIT_52], 10, None).to_json();
    let tagged = BlendshapeFrame::new([0.3; ARKIT_52], 20, None).with_layer("speech").to_json();
    send(&node, untagged).await;
    send(&node, tagged).await;
    let a = node.audio_buf.lock();
    assert_eq!(a.faces.len(), 2);
    assert_eq!(a.faces[0].weights, a.faces[1].weights);
    assert!(node.behavior.lock().stats.rejected.is_empty());
}

#[tokio::test]
async fn blocks_need_realtime_mode() {
    let (node, _) = node(false, false);
    send(&node, block(BlockClock::Wall, 0, vec![loud_frame(); 2])).await;
    assert_eq!(node.behavior.lock().stats.rejected.get("not_realtime"), Some(&1));
    assert_eq!(node.behavior.lock().queued(), (0, 0));
}

#[tokio::test]
async fn no_behavior_input_leaves_every_output_as_today() {
    // Idle face off: the pushed faces are exactly the released speech poses (pass-through), the
    // outputs carry no lane telemetry, and the lane never ticks.
    let (node, renderer) = node(false, true);
    queue_speech(&node, 1);
    let expected: Vec<_> = node.audio_buf.lock().faces.iter().map(|p| p.weights.clone()).collect();
    let mut outputs = Vec::new();
    for i in 0..90 {
        outputs.extend(tick(&node, i).await);
    }
    let poses = renderer.poses.lock();
    assert_eq!(poses.len(), 30, "one push per released speech pose, nothing else");
    for (p, e) in poses.iter().zip(&expected) {
        assert_eq!(&p.weights, e);
    }
    assert_eq!(stats_outputs(&outputs), 0);
    assert!(!node.behavior_seen.load(Ordering::Relaxed));
    assert_eq!(node.behavior.lock().stats.ticks, 0);
}

#[tokio::test]
async fn articulation_and_lids_are_bit_identical_while_speaking() {
    // Two nodes, idle face off, same speech; one also gets behavior frames on every channel.
    let (plain, plain_r) = node(false, true);
    let (lane, lane_r) = node(false, true);
    queue_speech(&plain, 1);
    queue_speech(&lane, 1);
    send(&lane, block(BlockClock::Wall, 0, vec![loud_frame(); 60])).await;
    let mut upper_changed = false;
    for i in 0..28 {
        tick(&plain, i).await;
        tick(&lane, i).await;
        let a = plain_r.poses.lock().last().cloned().unwrap();
        let b = lane_r.poses.lock().last().cloned().unwrap();
        for name in ARKIT_BLENDSHAPE_NAMES {
            if is_articulation(name) || name.starts_with("eyeBlink") || name.starts_with("eyeLook") {
                assert_eq!(a.weights.get(name).map(|w| w.to_bits()), b.weights.get(name).map(|w| w.to_bits()),
                    "tick {i}: {name}");
            }
        }
        upper_changed |= a.weights["browInnerUp"] != b.weights["browInnerUp"];
    }
    assert!(upper_changed, "the behavior layer did reach the upper face");
}

#[tokio::test]
async fn listening_frame_composes_onto_the_idle_face_through_the_gate() {
    let (node, renderer) = node(true, true);
    let mut frame = [0.0; ARKIT_52];
    frame[idx("browInnerUp")] = 0.2;
    frame[idx("eyeBlinkLeft")] = 1.0;
    frame[idx("eyeLookUpLeft")] = 1.0;
    frame[idx("jawOpen")] = 0.3;
    frame[idx("mouthFunnel")] = 0.4;
    frame[idx("mouthSmileLeft")] = 0.1;
    send(&node, block(BlockClock::Wall, 0, vec![frame; 24])).await;
    tick(&node, 0).await;
    let p = renderer.poses.lock().last().cloned().unwrap();
    // The idle face rests (no brow, no jaw, eyes open) within its first second.
    assert!((p.weights["browInnerUp"] - 0.4).abs() < 1e-6, "gain 2 over idle");
    assert!((p.weights["jawOpen"] - 0.04).abs() < 1e-6, "capped");
    assert!(!p.weights.contains_key("mouthFunnel"), "articulation dropped while listening");
    assert!(!p.weights.contains_key("eyeLookUpLeft"));
    assert_eq!(p.weights["eyeBlinkLeft"], p.weights["eyeBlinkRight"], "lids stay the idle face's");
    assert!(p.weights["mouthSmileLeft"] > p.weights["mouthSmileRight"], "smile gain on top of the resting smile");
}

#[tokio::test]
async fn barge_in_drops_queued_frames_of_the_old_epoch() {
    let (node, renderer) = node(false, true);
    queue_speech(&node, 1);
    send(&node, block(BlockClock::Wall, 0, vec![loud_frame(); 60])).await;
    for i in 0..3 {
        tick(&node, i).await;
    }
    let barge = RuntimeData::Json(serde_json::json!({ crate::session_control::AUX_PORT_ENVELOPE_KEY: BARGE_IN_PORT }));
    assert!(node.process_control_message(barge, None).await.unwrap());
    assert_eq!(node.behavior.lock().queued(), (0, 0));
    // A block of the cancelled epoch still in flight is dropped too.
    send(&node, block(BlockClock::Wall, 0, vec![loud_frame(); 24])).await;
    assert_eq!(node.behavior.lock().queued(), (0, 0));
    let before = renderer.poses.lock().len();
    for i in 3..10 {
        tick(&node, i).await;
    }
    assert_eq!(node.behavior.lock().stats.shown_wall, 3, "no frame of the old epoch after the barge-in");
    for p in &renderer.poses.lock()[before..] {
        assert!(p.weights.is_empty(), "nor a held one: the face is the (empty) live face again");
    }
    // The new epoch plays.
    send(&node, block(BlockClock::Wall, 1, vec![loud_frame(); 24])).await;
    assert_eq!(node.behavior.lock().queued(), (24, 0));
}

#[tokio::test]
async fn lane_telemetry_is_a_periodic_output() {
    let (node, _) = node(true, true);
    send(&node, block(BlockClock::Wall, 0, vec![loud_frame(); 24])).await;
    let mut outputs = Vec::new();
    for i in 0..BEHAVIOR_STATS_EVERY {
        outputs.extend(tick(&node, i).await);
    }
    assert_eq!(stats_outputs(&outputs), 1);
    let stats = outputs.iter().find_map(|d| match d {
        RuntimeData::Json(v) if v["kind"] == "behavior_lane_stats" => Some(v.clone()),
        _ => None,
    }).unwrap();
    assert_eq!(stats["shown"]["wall"], 24);
    assert_eq!(stats["counters"]["underruns"], 1);
    assert_eq!(stats["reaction_latency_ms"]["wall"]["n"], 24);
}

#[test]
fn composition_keeps_speech_and_lids_bit_identical_over_a_whole_turn() {
    // Idle-on composition math (the node's tick, without its wall clock): idle face + gated
    // lane frame → FaceLayers::on_live, against the same without the lane, through listening,
    // speaking (w = 1), the fade, and listening again.
    let gate = crate::cc_render::behavior_gate::BehaviorGate::shipped();
    let idle = |t: u32| ArkitPose {
        weights: [("mouthSmileLeft", 0.08), ("mouthSmileRight", 0.08), ("jawOpen", 0.0),
            ("eyeBlinkLeft", (t % 7) as f32 / 7.0), ("eyeBlinkRight", (t % 7) as f32 / 7.0), ("headYaw", 0.1)]
            .into_iter().map(|(k, v)| (k.to_string(), v)).collect(),
        pts_ms: 0,
    };
    let speech = |t: u32| CcRenderNode::frame_to_pose(&BlendshapeFrame::new(
        std::array::from_fn(|j| ((t as usize + j) % 9) as f32 / 9.0), t as u64 * 33, None));
    let t0 = std::time::Instant::now();
    let (mut plain, mut lane) = (FaceLayers::default(), FaceLayers::default());
    for t in 0..60u32 {
        let now = t0 + std::time::Duration::from_millis(t as u64 * 33);
        if (10..30).contains(&t) {
            plain.on_speech(speech(t), now);
            lane.on_speech(speech(t), now);
        }
        let a = plain.on_live(idle(t), now);
        let mut live = idle(t);
        let w = lane.speech_weight(now);
        gate.compose_onto(&mut live, &[0.45; ARKIT_52], w);
        let b = lane.on_live(live, now);
        for name in ARKIT_BLENDSHAPE_NAMES.iter().copied().chain(["headYaw"]) {
            let bits = |p: &ArkitPose| p.weights.get(name).map(|w| w.to_bits());
            let lid = name.starts_with("eyeBlink") || name.starts_with("eyeLook") || name == "headYaw";
            if lid || (is_articulation(name) && w == 1.0) {
                assert_eq!(bits(&a), bits(&b), "t {t} (speech weight {w}): {name}");
            }
        }
    }
}
