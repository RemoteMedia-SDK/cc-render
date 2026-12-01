//! Recorded body clips: replay body-model motion instead of regenerating it.
//!
//! The condo desk call always starts from the same place and sits in the same chair, so its
//! motion can be generated once and reused:
//!
//! - **Recording** (`CC_RECORD_SKELETAL=<file.ndjson>`): every displayed body-model frame is
//!   appended as `{"t", "rev", "pts", "q", "root"}`: the 22 SMPL parent-local quaternions and the
//!   resolved world pelvis position, tagged with the goal revision it belongs to.
//! - **Playback** (`play_clip`, clips in `CC_CLIP_DIR`, one `<name>.ndjson` each, lines carrying
//!   `q` and `root` at 30 fps): a *lead* clip (the intro walk to the desk) replaces the body
//!   model while it plays; its last frame becomes the held *base* pose.
//! - **Seated life**: while the call holds the body, a random `seated_*` clip is layered over the
//!   base every 6–14 s, eased in and out, so she shifts and gestures instead of freezing. Layering
//!   is additive (the clip's motion since its first frame, applied to the base), so clips recorded
//!   from other seated poses still start and end on the base.
//!
//! The body model keeps running underneath; its frames are ignored while a clip or base shows.

use std::collections::HashMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::cc_render::office::controller::{ClipStatus, OfficeController};

/// Recorded and played at the renderer's capture rate.
pub(crate) const CLIP_FPS: f32 = 30.0;
/// Overlay clips ease in and out over this long.
const OVERLAY_BLEND_S: f32 = 0.8;
/// She counts as speaking this long after the last jaw activity (pauses between sentences).
const SPEECH_LINGER_S: f32 = 1.5;
/// Jaw opening (ARKit `jawOpen`) above which the face is speaking.
const SPEECH_JAW_OPEN: f32 = 0.12;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub(crate) struct ClipFrame {
    /// 22 SMPL parent-local quaternions (x, y, z, w).
    pub q: [[f32; 4]; 22],
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub soma77: Vec<[f32; 4]>,
    /// World pelvis position (metres).
    pub root: [f32; 3],
}

impl ClipFrame {
    /// Per-joint slerp and root lerp from `self` (w = 0) to `other` (w = 1).
    pub fn blend(&self, other: &ClipFrame, w: f32) -> ClipFrame {
        let w = w.clamp(0.0, 1.0);
        let mut q = self.q;
        for (j, out) in q.iter_mut().enumerate() {
            let a = Quat::from_array(self.q[j]).normalize();
            let b = Quat::from_array(other.q[j]).normalize();
            *out = a.slerp(b, w).normalize().to_array();
        }
        let root = Vec3::from(self.root).lerp(Vec3::from(other.root), w).to_array();
        let soma77 = self.soma77.iter().zip(&other.soma77)
            .map(|(a,b)| Quat::from_array(*a).slerp(Quat::from_array(*b), w).to_array()).collect();
        ClipFrame { q, root, soma77 }
    }

    /// `self` (the base pose) plus a clip's motion since its first frame (`from` → `to`), scaled by
    /// `w`: per joint `base · slerp(I, from⁻¹ · to, w)`, root `base + w (to − from)`. Starts exactly
    /// at the base whatever pose the clip was recorded from, and returns to it as `w` falls.
    pub fn additive(&self, from: &ClipFrame, to: &ClipFrame, w: f32) -> ClipFrame {
        let w = w.clamp(0.0, 1.0);
        let mut q = self.q;
        for (j, out) in q.iter_mut().enumerate() {
            let base = Quat::from_array(self.q[j]).normalize();
            let delta = Quat::from_array(from.q[j]).normalize().inverse() * Quat::from_array(to.q[j]).normalize();
            *out = (base * Quat::IDENTITY.slerp(delta.normalize(), w)).normalize().to_array();
        }
        let motion = Vec3::from(to.root) - Vec3::from(from.root);
        let root = (Vec3::from(self.root) + motion * w).to_array();
        let soma77 = self.soma77.iter().zip(from.soma77.iter().zip(&to.soma77))
            .map(|(base,(a,b))| {
                let delta = Quat::from_array(*a).inverse() * Quat::from_array(*b);
                (Quat::from_array(*base) * Quat::IDENTITY.slerp(delta.normalize(), w)).normalize().to_array()
            }).collect();
        ClipFrame { q, root, soma77 }
    }
}

#[derive(Debug)]
pub(crate) struct Clip {
    pub name: String,
    pub frames: Vec<ClipFrame>,
}

impl Clip {
    pub fn parse(name: &str, text: &str) -> Result<Self, String> {
        let frames = text
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(serde_json::from_str::<ClipFrame>)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| format!("clip {name}: {e}"))?;
        if frames.is_empty() {
            return Err(format!("clip {name}: no frames"));
        }
        if frames.iter().any(|f| f.soma77.len() != frames[0].soma77.len() ||
            (!f.soma77.is_empty() && (f.soma77.len() != 77 || f.soma77.iter().any(|q|
                (Quat::from_array(*q).length_squared() - 1.).abs() > 0.001 || !Quat::from_array(*q).is_finite())))) {
            return Err(format!("clip {name}: malformed native SOMA poses"));
        }
        Ok(Self { name: name.to_owned(), frames })
    }

    pub fn duration_s(&self) -> f32 {
        self.frames.len() as f32 / CLIP_FPS
    }

    /// The frame at `t` seconds, interpolated between recorded frames; holds the last.
    pub fn sample(&self, t: f32) -> ClipFrame {
        let x = (t.max(0.0) * CLIP_FPS).min((self.frames.len() - 1) as f32);
        let i = x.floor() as usize;
        let next = (i + 1).min(self.frames.len() - 1);
        self.frames[i].blend(&self.frames[next], x - i as f32)
    }

    pub fn last(&self) -> ClipFrame {
        self.frames[self.frames.len() - 1].clone()
    }
}

#[derive(Resource)]
pub(crate) struct ClipPlayer {
    dir: Option<PathBuf>,
    cache: HashMap<String, Option<Arc<Clip>>>,
    seated: Option<Vec<String>>,
    lead: Option<(Arc<Clip>, f32)>,
    overlay: Option<(Arc<Clip>, f32)>,
    /// Shown between clips: the lead clip's last frame, or the body model's pose when a call hold
    /// began.
    pub base: Option<ClipFrame>,
    /// The frame displayed last (clip or body model), with its resolved world root.
    pub last_display: Option<ClipFrame>,
    /// When the current call hold began (`apply_skeletal_pose`).
    pub held_since: Option<f32>,
    next_overlay_at: Option<f32>,
    /// Talking clips are chosen until then (`heard_speech`).
    speaking_until: f32,
    rng: u64,
    applied_revision: u64,
    status: Option<ClipStatus>,
    recorder: Option<std::io::BufWriter<std::fs::File>>,
    recorded: u64,
}

impl Default for ClipPlayer {
    fn default() -> Self {
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0x2545_f491, |d| d.as_nanos() as u64)
            | 1;
        let recorder = std::env::var_os("CC_RECORD_SKELETAL").and_then(|path| {
            match std::fs::OpenOptions::new().create(true).append(true).open(&path) {
                Ok(file) => {
                    tracing::info!(target: "cc_render", path = ?path, "recording body-model frames");
                    Some(std::io::BufWriter::new(file))
                }
                Err(e) => {
                    tracing::warn!(target: "cc_render", path = ?path, "cannot record body frames: {e}");
                    None
                }
            }
        });
        Self {
            dir: std::env::var_os("CC_CLIP_DIR").map(PathBuf::from),
            cache: HashMap::new(),
            seated: None,
            lead: None,
            overlay: None,
            base: None,
            last_display: None,
            held_since: None,
            next_overlay_at: None,
            speaking_until: f32::NEG_INFINITY,
            rng: seed,
            applied_revision: 0,
            status: None,
            recorder,
            recorded: 0,
        }
    }
}

impl ClipPlayer {
    fn load(&mut self, name: &str) -> Option<Arc<Clip>> {
        if let Some(cached) = self.cache.get(name) {
            return cached.clone();
        }
        let loaded = self.dir.as_ref().and_then(|dir| {
            let path = dir.join(format!("{name}.ndjson"));
            let text = std::fs::read_to_string(&path)
                .map_err(|e| tracing::warn!(target: "cc_render", path = ?path, "clip unreadable: {e}"))
                .ok()?;
            Clip::parse(name, &text)
                .map_err(|e| tracing::warn!(target: "cc_render", "{e}"))
                .ok()
                .map(Arc::new)
        });
        self.cache.insert(name.to_owned(), loaded.clone());
        loaded
    }

    /// Speech was heard at `now` (jaw activity from the speech face): talking clips for a while.
    pub fn heard_speech(&mut self, now: f32) {
        self.speaking_until = now + SPEECH_LINGER_S;
    }

    fn speaking(&self, now: f32) -> bool {
        now < self.speaking_until
    }

    /// Names of the `seated_*` clips in the library.
    fn seated_names(&mut self) -> Vec<String> {
        if self.seated.is_none() {
            let mut names: Vec<String> = self
                .dir
                .as_ref()
                .and_then(|dir| std::fs::read_dir(dir).ok())
                .into_iter()
                .flatten()
                .filter_map(|entry| entry.ok()?.file_name().into_string().ok())
                .filter_map(|file| file.strip_suffix(".ndjson").map(str::to_owned))
                .filter(|name| name.starts_with("seated_"))
                .collect();
            names.sort();
            self.seated = Some(names);
        }
        self.seated.clone().unwrap_or_default()
    }

    fn uniform(&mut self, lo: f32, hi: f32) -> f32 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        let x = (self.rng.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 40) as f32 / (1u64 << 24) as f32;
        lo + (hi - lo) * x
    }

    /// Start a lead clip (or report it missing).
    pub fn play(&mut self, name: &str, revision: u64, now: f32) {
        match self.load(name) {
            Some(clip) => {
                self.status = Some(ClipStatus {
                    clip: name.to_owned(),
                    revision,
                    state: "playing".into(),
                    duration_ms: (clip.duration_s() * 1000.0) as u64,
                });
                tracing::info!(target: "cc_render", clip = name, frames = clip.frames.len(), "clip playing");
                self.lead = Some((clip, now));
                self.overlay = None;
            }
            None => {
                self.status = Some(ClipStatus { clip: name.to_owned(), revision, state: "missing".into(), duration_ms: 0 });
            }
        }
    }

    /// The frame to display now instead of the body model's, if any. `holding`: the call holds
    /// the body, so seated clips are layered over the base.
    pub fn display(&mut self, now: f32, holding: bool) -> Option<ClipFrame> {
        if let Some((clip, start)) = self.lead.clone() {
            let t = now - start;
            if t < clip.duration_s() {
                return Some(clip.sample(t));
            }
            self.base = Some(clip.last());
            self.lead = None;
            if let Some(status) = self.status.as_mut() {
                status.state = "done".into();
            }
            tracing::info!(target: "cc_render", clip = %clip.name, "clip done; holding its last frame");
        }
        if holding && self.base.is_none() {
            self.base = self.last_display.clone();
        }
        let base = self.base.clone()?;
        if !holding {
            self.overlay = None;
            self.next_overlay_at = None;
            return Some(base);
        }
        if let Some((clip, start)) = self.overlay.clone() {
            let t = now - start;
            let length = clip.duration_s();
            if t < length {
                let ramp = (t / OVERLAY_BLEND_S).min((length - t) / OVERLAY_BLEND_S).clamp(0.0, 1.0);
                let w = ramp * ramp * (3.0 - 2.0 * ramp);
                return Some(base.additive(&clip.frames[0], &clip.sample(t), w));
            }
            self.overlay = None;
        }
        // Talking gestures while she speaks (sooner and more often), quiet fidgets while she listens.
        let speaking = self.speaking(now);
        let mut due = *self.next_overlay_at.get_or_insert_with(|| now + 6.0);
        if speaking && due > now + 1.0 {
            due = now + 0.6;
            self.next_overlay_at = Some(due);
        }
        if now >= due {
            let names = self.seated_names();
            let fitting: Vec<&String> =
                names.iter().filter(|n| n.starts_with("seated_talk_") == speaking).collect();
            let pool = if fitting.is_empty() { names.iter().collect() } else { fitting };
            if !pool.is_empty() {
                let pick = (self.uniform(0.0, pool.len() as f32) as usize).min(pool.len() - 1);
                let name = pool[pick].clone();
                if let Some(clip) = self.load(&name) {
                    tracing::debug!(target: "cc_render", clip = %clip.name, speaking, "seated clip");
                    self.overlay = Some((clip, now));
                }
            }
            let gap = if speaking { self.uniform(2.5, 5.0) } else { self.uniform(6.0, 14.0) };
            self.next_overlay_at = Some(now + gap);
        }
        Some(base)
    }

    /// Append a displayed body-model frame to the recording, if one is open.
    pub fn record(&mut self, now: f32, revision: Option<u64>, pts_ms: u64, frame: &ClipFrame) {
        let Some(out) = self.recorder.as_mut() else { return };
        let line = serde_json::json!({"t": now, "rev": revision, "pts": pts_ms, "q": frame.q, "soma77": &frame.soma77, "root": frame.root});
        if writeln!(out, "{line}").is_err() {
            self.recorder = None;
            return;
        }
        self.recorded += 1;
        if self.recorded % 30 == 0 {
            let _ = out.flush();
        }
    }
}

/// Start requested clips and publish their status into the office snapshot.
pub(crate) fn sync_clip_requests(
    office: Option<ResMut<OfficeController>>,
    mut player: ResMut<ClipPlayer>,
    time: Res<Time>,
) {
    let Some(mut office) = office else { return };
    if let Some((revision, request)) = office.clip_request.clone() {
        if revision != player.applied_revision {
            player.applied_revision = revision;
            player.play(&request.clip, revision, time.elapsed_secs());
        }
    }
    if office.clip_status != player.status {
        office.clip_status = player.status.clone();
    }
}

/// Speech shows as jaw activity in the face the renderer is about to show (Audio2Face articulation).
pub(crate) fn sense_speech(pose_rx: Res<super::pose::PoseWatchRx>, mut player: ResMut<ClipPlayer>, time: Res<Time>) {
    let jaw = pose_rx.0.borrow().weights.get("jawOpen").copied().unwrap_or(0.0);
    if jaw > SPEECH_JAW_OPEN {
        player.heard_speech(time.elapsed_secs());
    }
}

pub(super) fn install(app: &mut App) {
    app.init_resource::<ClipPlayer>().add_systems(Update, (sync_clip_requests, sense_speech));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(angle: f32, x: f32) -> ClipFrame {
        let mut q = [[0.0, 0.0, 0.0, 1.0]; 22];
        q[3] = Quat::from_rotation_x(angle).to_array();
        ClipFrame { q, soma77: Vec::new(), root: [x, 0.5, 0.0] }
    }

    fn clip(frames: Vec<ClipFrame>) -> Clip {
        Clip { name: "test".into(), frames }
    }

    #[test]
    fn parses_ndjson_and_ignores_extra_keys() {
        let line = serde_json::json!({"t": 1.0, "rev": 4, "pts": 33, "q": frame(0.1, 0.0).q, "root": [1.0, 2.0, 3.0]});
        let parsed = Clip::parse("x", &format!("{line}\n\n{line}\n")).unwrap();
        assert_eq!(parsed.frames.len(), 2);
        assert_eq!(parsed.frames[0].root, [1.0, 2.0, 3.0]);
        assert!(Clip::parse("x", "").is_err());
    }

    #[test]
    fn samples_between_frames_and_holds_the_last() {
        let c = clip(vec![frame(0.0, 0.0), frame(0.2, 1.0)]);
        let mid = c.sample(0.5 / CLIP_FPS);
        assert!((mid.root[0] - 0.5).abs() < 1e-5);
        let angle = Quat::from_array(mid.q[3]).to_axis_angle().1;
        assert!((angle - 0.1).abs() < 1e-4, "{angle}");
        assert_eq!(c.sample(10.0), c.last());
    }

    #[test]
    fn lead_clip_hands_over_to_its_last_frame_then_layers_seated_clips() {
        let mut player = ClipPlayer::default();
        let lead = Arc::new(clip(vec![frame(0.0, 0.0), frame(0.0, 1.0), frame(0.0, 2.0)]));
        player.lead = Some((lead.clone(), 0.0));
        player.status = Some(ClipStatus { state: "playing".into(), ..Default::default() });
        assert_eq!(player.display(0.0, false).unwrap().root[0], 0.0);
        let after = player.display(1.0, false).unwrap();
        assert_eq!(after, lead.last());
        assert_eq!(player.status.as_ref().unwrap().state, "done");
        // While holding, an overlay adds its own motion (not its absolute pose) to the base: this
        // clip was recorded from a pose 0.5 rad away and moves another 0.3 rad over its 2 s.
        let overlay = Arc::new(clip((0..60).map(|i| frame(0.5 + 0.3 * i as f32 / 59.0, 9.0)).collect()));
        player.overlay = Some((overlay, 2.0));
        let start = player.display(2.0, true).unwrap();
        let middle = player.display(3.0, true).unwrap();
        assert_eq!(start.q[3], lead.last().q[3], "starts exactly on the base");
        let added = Quat::from_array(middle.q[3]).to_axis_angle().1;
        assert!((added - 0.3 * 30.0 / 59.0).abs() < 2e-3, "base plus the clip's motion so far: {added}");
        assert_eq!(middle.root, lead.last().root, "a clip that never moves its root leaves the base root");
        assert_eq!(player.display(4.1, true).unwrap(), lead.last(), "back on the base after the clip");
    }

    #[test]
    fn talking_gestures_while_speaking_fidgets_while_listening() {
        let mut player = ClipPlayer::default();
        player.base = Some(frame(0.0, 0.0));
        player.seated = Some(vec!["seated_nod".into(), "seated_talk_hand".into()]);
        for name in ["seated_nod", "seated_talk_hand"] {
            let mut c = clip(vec![frame(0.0, 0.0); 30]);
            c.name = name.into();
            player.cache.insert(name.into(), Some(Arc::new(c)));
        }
        player.next_overlay_at = Some(0.0);
        player.display(0.0, true);
        assert_eq!(player.overlay.as_ref().unwrap().0.name, "seated_nod", "listening: a fidget");
        player.overlay = None;
        player.heard_speech(10.0);
        player.display(10.0, true);
        player.display(10.7, true);
        assert_eq!(player.overlay.as_ref().unwrap().0.name, "seated_talk_hand", "speaking: a gesture, promptly");
    }

    #[test]
    fn additive_layer_is_the_base_at_zero_weight() {
        let base = frame(0.2, 1.0);
        let (from, to) = (frame(0.7, 5.0), frame(0.9, 5.5));
        assert_eq!(base.additive(&from, &to, 0.0).q[3], base.q[3]);
        let full = base.additive(&from, &to, 1.0);
        assert!((Quat::from_array(full.q[3]).to_axis_angle().1 - 0.4).abs() < 1e-4);
        assert!((full.root[0] - 1.5).abs() < 1e-5);
    }
}
