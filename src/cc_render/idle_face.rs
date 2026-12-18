//! The idle face: a live layer for a talking avatar that has no camera-driven face.
//!
//! Without it the face only moves while Audio2Face speech plays: between sentences it freezes, and no
//! blink ever happens in silence. [`IdleFace`] produces a live pose every tick instead:
//!
//! - **Blinks** at natural, irregular intervals (2.2–5.8 s, sometimes a double blink), ~0.2 s each.
//! - **Mood**: the latest `emotion` event (an `EmotionExtractorNode` emoji tag) sets a light resting
//!   expression (brows, cheeks, lids and, in silence, the mouth), eased in and out. It relaxes to a
//!   faint resting smile some seconds after the last tag.
//!
//! It feeds [`super::face_layers::FaceLayers::on_live`], so while speech plays Audio2Face keeps the
//! articulation (jaw, mouth) and this layer keeps the eyes, lids, brows and cheeks.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use super::renderer::ArkitPose;

/// A resting expression: ARKit channel → weight.
type Mood = &'static [(&'static str, f32)];

const RESTING: Mood = &[("mouthSmileLeft", 0.08), ("mouthSmileRight", 0.08)];
const CALM: Mood = &[
    ("mouthSmileLeft", 0.16), ("mouthSmileRight", 0.16), ("cheekSquintLeft", 0.06), ("cheekSquintRight", 0.06),
];
const WARM: Mood = &[
    ("mouthSmileLeft", 0.30), ("mouthSmileRight", 0.30), ("cheekSquintLeft", 0.15), ("cheekSquintRight", 0.15),
    ("eyeSquintLeft", 0.08), ("eyeSquintRight", 0.08),
];
const DELIGHTED: Mood = &[
    ("mouthSmileLeft", 0.55), ("mouthSmileRight", 0.55), ("cheekSquintLeft", 0.32), ("cheekSquintRight", 0.32),
    ("eyeSquintLeft", 0.18), ("eyeSquintRight", 0.18), ("browInnerUp", 0.08),
];
const THOUGHTFUL: Mood = &[
    ("browDownLeft", 0.22), ("browInnerUp", 0.18), ("mouthPressLeft", 0.12), ("mouthPressRight", 0.08),
    ("eyeSquintLeft", 0.10), ("eyeSquintRight", 0.10),
];
const SURPRISED: Mood = &[
    ("browInnerUp", 0.45), ("browOuterUpLeft", 0.40), ("browOuterUpRight", 0.40),
    ("eyeWideLeft", 0.30), ("eyeWideRight", 0.30), ("jawOpen", 0.06),
];
const SAD: Mood = &[
    ("browInnerUp", 0.40), ("mouthFrownLeft", 0.30), ("mouthFrownRight", 0.30), ("eyeSquintLeft", 0.05),
    ("eyeSquintRight", 0.05),
];
const CROSS: Mood = &[
    ("browDownLeft", 0.45), ("browDownRight", 0.45), ("eyeSquintLeft", 0.20), ("eyeSquintRight", 0.20),
    ("mouthPressLeft", 0.20), ("mouthPressRight", 0.20),
];
const MOODS: [Mood; 9] = [RESTING, CALM, WARM, DELIGHTED, THOUGHTFUL, SURPRISED, SAD, CROSS, &[]];

/// The resting expression for an emotion-tag emoji; unknown tags rest.
pub fn mood_for_emoji(emoji: &str) -> Mood {
    match emoji.trim_end_matches('\u{fe0f}') {
        "🙂" => CALM,
        "😊" | "☺" | "😉" | "😏" => WARM,
        "😄" | "😁" | "😃" | "😀" | "😂" | "🤣" | "🤩" => DELIGHTED,
        "🤔" => THOUGHTFUL,
        "😮" | "😲" | "😯" => SURPRISED,
        "😢" | "😞" | "😔" | "😭" => SAD,
        "😠" | "😡" => CROSS,
        _ => RESTING,
    }
}

/// How long a tag's mood holds after it arrives before relaxing to [`RESTING`].
pub const MOOD_HOLD: Duration = Duration::from_secs(8);
/// Time constant of the ease between moods.
const MOOD_EASE_S: f32 = 0.35;
/// Blink phases: lids close fast, hold briefly, open slower.
const BLINK_CLOSE_S: f32 = 0.07;
const BLINK_HOLD_S: f32 = 0.03;
const BLINK_OPEN_S: f32 = 0.11;
const BLINK_S: f32 = BLINK_CLOSE_S + BLINK_HOLD_S + BLINK_OPEN_S;

#[derive(Debug)]
pub struct IdleFace {
    rng: u64,
    next_blink: Instant,
    blink_started: Option<Instant>,
    mood: Mood,
    mood_at: Option<Instant>,
    current: HashMap<&'static str, f32>,
    last: Option<Instant>,
}

impl IdleFace {
    pub fn new(now: Instant) -> Self {
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0x9e37_79b9_7f4a_7c15, |d| d.as_nanos() as u64)
            | 1;
        let mut face = Self {
            rng: seed,
            next_blink: now,
            blink_started: None,
            mood: RESTING,
            mood_at: None,
            current: HashMap::new(),
            last: None,
        };
        face.next_blink = now + Duration::from_secs_f32(face.uniform(1.0, 3.0));
        face
    }

    /// An emotion tag arrived (an `EmotionExtractorNode` emoji).
    pub fn set_emotion(&mut self, emoji: &str, now: Instant) {
        self.mood = mood_for_emoji(emoji);
        self.mood_at = Some(now);
    }

    /// The live face for `now`.
    pub fn pose(&mut self, now: Instant) -> ArkitPose {
        let dt = self.last.map_or(0.0, |t| now.saturating_duration_since(t).as_secs_f32()).min(0.25);
        self.last = Some(now);
        let target = match self.mood_at {
            Some(at) if now.saturating_duration_since(at) <= MOOD_HOLD => self.mood,
            _ => RESTING,
        };
        let ease = if dt == 0.0 { 1.0 } else { 1.0 - (-dt / MOOD_EASE_S).exp() };
        for &name in MOODS.iter().flat_map(|m| m.iter()).map(|(name, _)| name) {
            let goal = target.iter().find(|(n, _)| *n == name).map_or(0.0, |(_, w)| *w);
            let value = self.current.entry(name).or_insert(0.0);
            *value += (goal - *value) * ease;
        }
        let blink = self.blink(now);
        let mut weights: HashMap<String, f32> =
            self.current.iter().map(|(name, w)| ((*name).to_string(), *w)).collect();
        for side in ["eyeBlinkLeft", "eyeBlinkRight"] {
            weights.insert(side.to_string(), blink);
        }
        // A closing lid lets go of any squint, as real lids do.
        for side in ["eyeSquintLeft", "eyeSquintRight", "eyeWideLeft", "eyeWideRight"] {
            if let Some(w) = weights.get_mut(side) {
                *w *= 1.0 - blink;
            }
        }
        ArkitPose { weights, pts_ms: 0 }
    }

    /// Lid closure (0 open .. 1 closed) and blink scheduling.
    fn blink(&mut self, now: Instant) -> f32 {
        if self.blink_started.is_none() && now >= self.next_blink {
            self.blink_started = Some(now);
            // Sometimes a quick double blink; otherwise an irregular pause.
            let gap = if self.uniform(0.0, 1.0) < 0.18 { BLINK_S + 0.12 } else { self.uniform(2.2, 5.8) };
            self.next_blink = now + Duration::from_secs_f32(gap);
        }
        let Some(started) = self.blink_started else { return 0.0 };
        let t = now.saturating_duration_since(started).as_secs_f32();
        if t >= BLINK_S {
            self.blink_started = None;
            return 0.0;
        }
        let closure = if t < BLINK_CLOSE_S {
            t / BLINK_CLOSE_S
        } else if t < BLINK_CLOSE_S + BLINK_HOLD_S {
            1.0
        } else {
            1.0 - (t - BLINK_CLOSE_S - BLINK_HOLD_S) / BLINK_OPEN_S
        };
        // Smoothstep: lids ease at both ends of each phase.
        let c = closure.clamp(0.0, 1.0);
        c * c * (3.0 - 2.0 * c)
    }

    /// xorshift64*: uniform in [lo, hi).
    fn uniform(&mut self, lo: f32, hi: f32) -> f32 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        let x = (self.rng.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 40) as f32 / (1u64 << 24) as f32;
        lo + (hi - lo) * x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(face: &mut IdleFace, start: Instant, seconds: f32) -> Vec<ArkitPose> {
        (0..(seconds * 30.0) as u32)
            .map(|i| face.pose(start + Duration::from_secs_f32(i as f32 / 30.0)))
            .collect()
    }

    #[test]
    fn blinks_in_silence_at_natural_intervals() {
        let start = Instant::now();
        let mut face = IdleFace::new(start);
        let poses = run(&mut face, start, 30.0);
        let closed = poses.windows(2).filter(|w| w[0].weights["eyeBlinkLeft"] < 0.5 && w[1].weights["eyeBlinkLeft"] >= 0.5).count();
        assert!((4..=16).contains(&closed), "{closed} blinks in 30 s");
        assert!(poses.iter().all(|p| p.weights["eyeBlinkLeft"] == p.weights["eyeBlinkRight"]));
    }

    #[test]
    fn mood_eases_in_then_relaxes_to_resting() {
        let start = Instant::now();
        let mut face = IdleFace::new(start);
        // The face runs every tick before any tag arrives (its first frame starts at the target).
        face.pose(start);
        face.set_emotion("😄", start);
        let poses = run(&mut face, start + Duration::from_millis(33), 2.0);
        let smile = poses.last().unwrap().weights["mouthSmileLeft"];
        assert!((0.5..=0.56).contains(&smile), "delighted smile {smile}");
        assert!(poses[1].weights["mouthSmileLeft"] < smile, "eased, not snapped");
        let later = start + MOOD_HOLD + Duration::from_secs(3);
        let relaxed = run(&mut face, later, 2.0).last().unwrap().weights["mouthSmileLeft"];
        assert!((relaxed - 0.08).abs() < 0.02, "rests at {relaxed}");
    }

    #[test]
    fn unknown_tags_rest_and_tags_tolerate_variation_selector() {
        assert_eq!(mood_for_emoji("🦄"), RESTING);
        assert_eq!(mood_for_emoji("☺\u{fe0f}"), WARM);
    }
}
