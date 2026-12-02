//! ARKit-52 blendshape constants, the [`BlendshapeFrame`] envelope and the
//! [`BlendshapeBlock`] envelope (behavior layer, openspec: add-ellsa-behavior-face).
//!
//! Inlined from `remotemedia-core::nodes::lip_sync::blendshape` so this
//! Path-3 plugin doesn't link the host crate.

use remotemedia_plugin_sdk::types::Error;
use serde_json::{json, Value};

/// Number of ARKit blendshapes (canonical face animation set).
pub const ARKIT_52: usize = 52;

/// ARKit blendshape names in canonical order. Index `i` of the
/// `arkit_52` array corresponds to `ARKIT_BLENDSHAPE_NAMES[i]`.
///
/// Mirrors Apple's `ARFaceAnchor.BlendShapeLocation` enumeration.
pub const ARKIT_BLENDSHAPE_NAMES: [&str; ARKIT_52] = [
    // Eyes (8)
    "eyeBlinkLeft",
    "eyeLookDownLeft",
    "eyeLookInLeft",
    "eyeLookOutLeft",
    "eyeLookUpLeft",
    "eyeSquintLeft",
    "eyeWideLeft",
    "eyeBlinkRight",
    // (continuing — index 8..16)
    "eyeLookDownRight",
    "eyeLookInRight",
    "eyeLookOutRight",
    "eyeLookUpRight",
    "eyeSquintRight",
    "eyeWideRight",
    // Jaw / mouth area (4)
    "jawForward",
    "jawLeft",
    // index 16..27
    "jawRight",
    "jawOpen",
    "mouthClose",
    "mouthFunnel",
    "mouthPucker",
    "mouthLeft",
    "mouthRight",
    "mouthSmileLeft",
    "mouthSmileRight",
    "mouthFrownLeft",
    "mouthFrownRight",
    "mouthDimpleLeft",
    // index 28..39
    "mouthDimpleRight",
    "mouthStretchLeft",
    "mouthStretchRight",
    "mouthRollLower",
    "mouthRollUpper",
    "mouthShrugLower",
    "mouthShrugUpper",
    "mouthPressLeft",
    "mouthPressRight",
    "mouthLowerDownLeft",
    "mouthLowerDownRight",
    "mouthUpperUpLeft",
    // index 40..47
    "mouthUpperUpRight",
    // Brows (4)
    "browDownLeft",
    "browDownRight",
    "browInnerUp",
    "browOuterUpLeft",
    "browOuterUpRight",
    // Cheeks (3)
    "cheekPuff",
    "cheekSquintLeft",
    // index 48..51
    "cheekSquintRight",
    // Nose (2)
    "noseSneerLeft",
    "noseSneerRight",
    // Tongue (1)
    "tongueOut",
];

const _ASSERT_ARKIT_NAMES_LEN: () = assert!(ARKIT_BLENDSHAPE_NAMES.len() == ARKIT_52);

/// One timed blendshape keyframe — the unit a `LipSyncNode` emits
/// per output tick. Renderer treats consecutive keyframes as a
/// sampleable timeline keyed by `pts_ms` (audio playback time).
#[derive(Debug, Clone, PartialEq)]
pub struct BlendshapeFrame {
    /// 52 ARKit blendshape activations, indexed per
    /// [`ARKIT_BLENDSHAPE_NAMES`].
    pub arkit_52: [f32; ARKIT_52],
    /// Presentation timestamp (ms) — matches the audio frame the
    /// keyframe was derived from, NOT wall time.
    pub pts_ms: u64,
    /// Conversational turn id, forwarded if upstream metadata had one.
    pub turn_id: Option<u64>,
    /// The face layer named by the envelope's optional `layer` field
    /// (openspec: add-layered-face-composition). Absent means `speech`.
    /// Parsed verbatim; the renderer decides which values it accepts.
    pub layer: Option<String>,
}

impl BlendshapeFrame {
    /// Build a frame; the array is borrowed in by value. No layer tag.
    pub fn new(arkit_52: [f32; ARKIT_52], pts_ms: u64, turn_id: Option<u64>) -> Self {
        Self {
            arkit_52,
            pts_ms,
            turn_id,
            layer: None,
        }
    }

    /// The same frame tagged for `layer`.
    pub fn with_layer(mut self, layer: impl Into<String>) -> Self {
        self.layer = Some(layer.into());
        self
    }

    /// All-zero blendshapes — the neutral pose.
    pub fn neutral(pts_ms: u64) -> Self {
        Self::new([0.0; ARKIT_52], pts_ms, None)
    }

    /// Encode the frame as the canonical `RuntimeData::Json` payload.
    pub fn to_json(&self) -> Value {
        let mut v = json!({
            "kind": "blendshapes",
            "arkit_52": self.arkit_52.as_slice(),
            "pts_ms": self.pts_ms,
        });
        if let Some(turn) = self.turn_id {
            v["turn_id"] = json!(turn);
        }
        if let Some(layer) = &self.layer {
            v["layer"] = json!(layer);
        }
        v
    }

    /// Inverse of [`Self::to_json`].
    pub fn from_json(v: &Value) -> Result<Self, Error> {
        let kind = v.get("kind").and_then(|k| k.as_str()).unwrap_or("");
        if kind != "blendshapes" {
            return Err(Error::InvalidData(format!(
                "BlendshapeFrame::from_json: expected kind='blendshapes', got {:?}",
                kind
            )));
        }
        let arr = v
            .get("arkit_52")
            .and_then(|a| a.as_array())
            .ok_or_else(|| Error::InvalidData("missing arkit_52 array".into()))?;
        if arr.len() != ARKIT_52 {
            return Err(Error::InvalidData(format!(
                "arkit_52 must have {} entries, got {}",
                ARKIT_52,
                arr.len()
            )));
        }
        let mut arkit_52 = [0.0f32; ARKIT_52];
        for (i, item) in arr.iter().enumerate() {
            arkit_52[i] = item
                .as_f64()
                .ok_or_else(|| Error::InvalidData(format!("arkit_52[{}] is not a number", i)))?
                as f32;
        }
        let pts_ms = v
            .get("pts_ms")
            .and_then(|p| p.as_u64())
            .ok_or_else(|| Error::InvalidData("missing or non-u64 pts_ms".into()))?;
        let turn_id = v.get("turn_id").and_then(|t| t.as_u64());
        let layer = match v.get("layer") {
            None => None,
            Some(Value::String(layer)) => Some(layer.clone()),
            Some(other) => {
                return Err(Error::InvalidData(format!("layer must be a string, got {other}")))
            }
        };
        Ok(Self { layer, ..Self::new(arkit_52, pts_ms, turn_id) })
    }
}

/// Most frames one [`BlendshapeBlock`] may carry: two seconds at 30 fps, so a
/// block can be a whole 0.8 s ELLSA window or one progressive part of it.
pub const BLOCK_MAX_FRAMES: usize = 60;

/// The clock a behavior block's frames are displayed on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockClock {
    /// Played one per render tick on arrival (behind an adaptive preroll).
    Wall,
    /// Released on the speech content clock of the block's `speech_epoch`.
    Speech,
}

impl BlockClock {
    pub fn as_str(self) -> &'static str {
        match self {
            BlockClock::Wall => "wall",
            BlockClock::Speech => "speech",
        }
    }
}

/// A run of behavior-layer ARKit frames (`kind:"blendshapes_block"`), e.g. one
/// ELLSA 2 window. Shape (openspec: add-ellsa-behavior-face, "Block envelope"):
///
/// ```json
/// {"kind": "blendshapes_block", "layer": "behavior",
///  "clock": "wall" | "speech",          // optional, default "wall"
///  "fps": 30,
///  "frames": [[52 floats], ...],         // 1..=60 frames, ARKit-52 order
///  "speech_epoch": u64,
///  "content_start_ms": u64,              // required when clock = "speech"
///  "source_start_ms": u64, "source_end_ms": u64, "emitted_at_ms": u64}
/// ```
///
/// `source_start_ms`, `source_end_ms` and `emitted_at_ms` are Unix wall-clock
/// milliseconds (the producer runs on the renderer's host; the two processes
/// share no monotonic clock). `content_start_ms` is on the speech content
/// clock of `speech_epoch`: milliseconds of that epoch's speech played.
#[derive(Debug, Clone, PartialEq)]
pub struct BlendshapeBlock {
    pub clock: BlockClock,
    pub fps: f64,
    pub frames: Vec<[f32; ARKIT_52]>,
    pub speech_epoch: u64,
    pub content_start_ms: Option<u64>,
    pub source_start_ms: u64,
    pub source_end_ms: u64,
    pub emitted_at_ms: u64,
}

/// Why a [`BlendshapeBlock`] was rejected. `code` is a stable counter key.
#[derive(Debug, Clone, PartialEq)]
pub struct BlockRejection {
    pub code: &'static str,
    pub detail: String,
}

impl std::fmt::Display for BlockRejection {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.code, self.detail)
    }
}

fn reject(code: &'static str, detail: impl Into<String>) -> BlockRejection {
    BlockRejection { code, detail: detail.into() }
}

impl BlendshapeBlock {
    /// The only layer a block may name.
    pub const LAYER: &'static str = "behavior";

    /// Source time of frame `i` (Unix ms): `source_start_ms + i·1000/fps`.
    pub fn frame_source_ms(&self, i: usize) -> f64 {
        self.source_start_ms as f64 + i as f64 * 1000.0 / self.fps
    }

    /// Encode as the canonical `RuntimeData::Json` payload.
    pub fn to_json(&self) -> Value {
        let mut v = json!({
            "kind": "blendshapes_block",
            "layer": Self::LAYER,
            "clock": self.clock.as_str(),
            "fps": self.fps,
            "frames": self.frames.iter().map(|f| f.as_slice()).collect::<Vec<_>>(),
            "speech_epoch": self.speech_epoch,
            "source_start_ms": self.source_start_ms,
            "source_end_ms": self.source_end_ms,
            "emitted_at_ms": self.emitted_at_ms,
        });
        if let Some(c) = self.content_start_ms {
            v["content_start_ms"] = json!(c);
        }
        v
    }

    /// Inverse of [`Self::to_json`], validating the whole block: any problem
    /// rejects all of it.
    pub fn from_json(v: &Value) -> Result<Self, BlockRejection> {
        if v.get("kind").and_then(|k| k.as_str()) != Some("blendshapes_block") {
            return Err(reject("kind", format!("expected kind 'blendshapes_block', got {}", v["kind"])));
        }
        match v.get("layer") {
            Some(Value::String(l)) if l == Self::LAYER => {}
            other => return Err(reject("layer", format!("a block's layer must be \"behavior\", got {other:?}"))),
        }
        let clock = match v.get("clock") {
            None => BlockClock::Wall,
            Some(Value::String(c)) if c == "wall" => BlockClock::Wall,
            Some(Value::String(c)) if c == "speech" => BlockClock::Speech,
            Some(other) => {
                return Err(reject("clock", format!("clock must be \"wall\" or \"speech\", got {other}")))
            }
        };
        let fps = v
            .get("fps")
            .and_then(|f| f.as_f64())
            .filter(|f| f.is_finite() && *f > 0.0 && *f <= 240.0)
            .ok_or_else(|| reject("fps", format!("fps must be a number in (0, 240], got {}", v["fps"])))?;
        let u64_field = |name: &'static str| {
            v.get(name)
                .and_then(|x| x.as_u64())
                .ok_or_else(|| reject("field", format!("missing or non-u64 {name}")))
        };
        let speech_epoch = u64_field("speech_epoch")?;
        let source_start_ms = u64_field("source_start_ms")?;
        let source_end_ms = u64_field("source_end_ms")?;
        let emitted_at_ms = u64_field("emitted_at_ms")?;
        if source_end_ms < source_start_ms {
            return Err(reject(
                "source_interval",
                format!("source_end_ms {source_end_ms} < source_start_ms {source_start_ms}"),
            ));
        }
        let content_start_ms = match v.get("content_start_ms") {
            None => None,
            Some(c) => Some(
                c.as_u64()
                    .ok_or_else(|| reject("content_start", format!("content_start_ms must be u64, got {c}")))?,
            ),
        };
        if clock == BlockClock::Speech && content_start_ms.is_none() {
            return Err(reject("content_start", "a speech block needs content_start_ms"));
        }
        let raw = v
            .get("frames")
            .and_then(|f| f.as_array())
            .ok_or_else(|| reject("frame_count", "missing frames array"))?;
        if raw.is_empty() || raw.len() > BLOCK_MAX_FRAMES {
            return Err(reject(
                "frame_count",
                format!("frames must hold 1..={BLOCK_MAX_FRAMES} frames, got {}", raw.len()),
            ));
        }
        let mut frames = Vec::with_capacity(raw.len());
        for (i, frame) in raw.iter().enumerate() {
            let values = frame.as_array().filter(|a| a.len() == ARKIT_52).ok_or_else(|| {
                let len = frame.as_array().map_or(0, |a| a.len());
                reject("frame_width", format!("frame {i} must hold {ARKIT_52} values, got {len}"))
            })?;
            let mut out = [0.0f32; ARKIT_52];
            for (j, x) in values.iter().enumerate() {
                out[j] = x
                    .as_f64()
                    .map(|x| x as f32)
                    .filter(|x| x.is_finite())
                    .ok_or_else(|| reject("non_finite", format!("frame {i} value {j} is not a finite number")))?;
            }
            frames.push(out);
        }
        Ok(Self { clock, fps, frames, speech_epoch, content_start_ms, source_start_ms, source_end_ms, emitted_at_ms })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(clock: BlockClock, n: usize) -> BlendshapeBlock {
        let frames = (0..n)
            .map(|i| std::array::from_fn(|j| ((i * 52 + j) % 97) as f32 / 97.0 + 0.1f32))
            .collect();
        BlendshapeBlock {
            clock,
            fps: 30.0,
            frames,
            speech_epoch: 3,
            content_start_ms: (clock == BlockClock::Speech).then_some(1_200),
            source_start_ms: 1_764_000_000_000,
            source_end_ms: 1_764_000_000_800,
            emitted_at_ms: 1_764_000_000_950,
        }
    }

    fn code(v: &Value) -> &'static str {
        BlendshapeBlock::from_json(v).expect_err("rejected").code
    }

    #[test]
    fn frame_layer_round_trips_and_absent_stays_absent() {
        let untagged = BlendshapeFrame::new([0.25; ARKIT_52], 10, Some(2));
        let json = untagged.to_json();
        assert!(json.get("layer").is_none());
        assert_eq!(BlendshapeFrame::from_json(&json).unwrap(), untagged);
        let tagged = untagged.clone().with_layer("speech");
        assert_eq!(tagged.to_json()["layer"], "speech");
        assert_eq!(BlendshapeFrame::from_json(&tagged.to_json()).unwrap(), tagged);
        let mut bad = json;
        bad["layer"] = json!(1);
        assert!(BlendshapeFrame::from_json(&bad).is_err());
    }

    #[test]
    fn block_round_trips() {
        for (clock, n) in [(BlockClock::Wall, 24), (BlockClock::Speech, 4), (BlockClock::Wall, 1), (BlockClock::Speech, 60)] {
            let b = block(clock, n);
            let json = b.to_json();
            assert_eq!(json["kind"], "blendshapes_block");
            assert_eq!(json["layer"], "behavior");
            assert_eq!(BlendshapeBlock::from_json(&json).unwrap(), b, "{clock:?} x{n}");
        }
    }

    #[test]
    fn clock_defaults_to_wall() {
        let mut json = block(BlockClock::Wall, 2).to_json();
        json.as_object_mut().unwrap().remove("clock");
        assert_eq!(BlendshapeBlock::from_json(&json).unwrap().clock, BlockClock::Wall);
    }

    #[test]
    fn frame_source_times_step_at_fps() {
        let b = block(BlockClock::Wall, 24);
        assert_eq!(b.frame_source_ms(0), 1_764_000_000_000.0);
        assert!((b.frame_source_ms(3) - 1_764_000_000_100.0).abs() < 1e-6);
    }

    #[test]
    fn each_malformed_block_is_rejected() {
        let good = block(BlockClock::Speech, 24).to_json();
        let with = |f: &dyn Fn(&mut Value)| {
            let mut v = good.clone();
            f(&mut v);
            v
        };
        let remove = |field: &'static str| with(&|v: &mut Value| { v.as_object_mut().unwrap().remove(field); });
        assert_eq!(code(&with(&|v| v["kind"] = json!("blendshapes"))), "kind");
        assert_eq!(code(&with(&|v| v["layer"] = json!("speech"))), "layer");
        assert_eq!(code(&with(&|v| v["layer"] = json!("affect"))), "layer");
        assert_eq!(code(&remove("layer")), "layer");
        assert_eq!(code(&with(&|v| v["clock"] = json!("audio"))), "clock");
        assert_eq!(code(&with(&|v| v["fps"] = json!(0))), "fps");
        assert_eq!(code(&with(&|v| v["fps"] = json!("30"))), "fps");
        assert_eq!(code(&with(&|v| v["frames"] = json!([]))), "frame_count");
        assert_eq!(code(&with(&|v| v["frames"] = json!(vec![vec![0.0; 52]; 61]))), "frame_count");
        assert_eq!(code(&with(&|v| v["frames"][5] = json!(vec![0.0; 51]))), "frame_width");
        assert_eq!(code(&with(&|v| v["frames"][5] = json!(vec![0.0; 53]))), "frame_width");
        assert_eq!(code(&with(&|v| v["frames"][2][7] = json!(null))), "non_finite");
        assert_eq!(code(&with(&|v| v["frames"][2][7] = json!(1e300))), "non_finite", "overflows f32");
        assert_eq!(code(&remove("content_start_ms")), "content_start");
        assert_eq!(code(&with(&|v| v["content_start_ms"] = json!(-5))), "content_start");
        for field in ["speech_epoch", "source_start_ms", "source_end_ms", "emitted_at_ms"] {
            assert_eq!(code(&remove(field)), "field", "{field}");
        }
        assert_eq!(code(&with(&|v| v["source_end_ms"] = json!(1))), "source_interval");
        // A wall block does not need content_start_ms.
        let mut wall = good.clone();
        wall["clock"] = json!("wall");
        wall.as_object_mut().unwrap().remove("content_start_ms");
        assert!(BlendshapeBlock::from_json(&wall).is_ok());
    }
}
