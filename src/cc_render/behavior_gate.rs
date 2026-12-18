//! The behavior layer's region gate (openspec: add-ellsa-behavior-face, "Behavior Region Gate").
//!
//! A data file ([`SHIPPED_GATE`], `behavior_gate.json`) gives every ARKit-52 channel a mode for
//! listening and one for speaking: `"drop"`, `{"cap": v}` (the smaller of the behavior value and
//! `v`) or `{"gain": g}` (the behavior value times `g`). The two results are blended by
//! [`super::face_layers::FaceLayers::speech_weight`], so the switch at a turn has no jump. The
//! gated values are added to the idle face and clamped to `[0, 1]` ([`BehaviorGate::compose_onto`]).
//!
//! The loader rejects unknown channels, unknown modes, missing channels and out-of-range values,
//! naming the offender, and it enforces the layer's isolation rules whatever the table says:
//! lids (`eyeBlink*`) and eye look (`eyeLook*`, which drives the eye bones) never pass, and no
//! articulation channel passes while speaking (speech owns the mouth).

use std::path::Path;

use crate::arkit::{ARKIT_52, ARKIT_BLENDSHAPE_NAMES};

use super::face_layers::is_articulation;
use super::renderer::ArkitPose;

/// The shipped gate (design.md "Region gate", gains chosen 2026-12-02).
pub const SHIPPED_GATE: &str = include_str!("behavior_gate.json");

/// `jawOpen` in the ARKit-52 order.
const JAW_OPEN: usize = 17;
const _: () = assert!(matches!(ARKIT_BLENDSHAPE_NAMES[JAW_OPEN].as_bytes(), b"jawOpen"));

/// What a gate column does to one channel's behavior value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GateMode {
    Drop,
    Cap(f32),
    Gain(f32),
}

impl GateMode {
    pub fn apply(self, x: f32) -> f32 {
        match self {
            GateMode::Drop => 0.0,
            GateMode::Cap(v) => x.min(v),
            GateMode::Gain(g) => x * g,
        }
    }
}

/// A validated gate: per channel (ARKit-52 order), the listening and the speaking mode.
#[derive(Debug, Clone, PartialEq)]
pub struct BehaviorGate {
    pub listening: [GateMode; ARKIT_52],
    pub speaking: [GateMode; ARKIT_52],
}

impl Default for BehaviorGate {
    fn default() -> Self {
        Self::shipped()
    }
}

/// Channels that never pass in either mode: lids stay with the idle face, and eye look drives
/// the eye bones.
fn never_passes(name: &str) -> bool {
    name.starts_with("eyeBlink") || name.starts_with("eyeLook")
}

fn parse_mode(channel: &str, column: &str, v: &serde_json::Value) -> Result<GateMode, String> {
    let at = || format!("behavior gate: channel {channel:?} {column}");
    match v {
        serde_json::Value::String(s) if s == "drop" => Ok(GateMode::Drop),
        serde_json::Value::String(s) => Err(format!("{}: unknown mode {s:?} (modes: drop, cap, gain)", at())),
        serde_json::Value::Object(o) if o.len() == 1 => {
            let (mode, value) = o.iter().next().expect("one entry");
            let number = value
                .as_f64()
                .map(|x| x as f32)
                .filter(|x| x.is_finite())
                .ok_or_else(|| format!("{}: {mode} needs a finite number, got {value}", at()))?;
            match mode.as_str() {
                "cap" if (0.0..=1.0).contains(&number) => Ok(GateMode::Cap(number)),
                "cap" => Err(format!("{}: cap {number} outside [0, 1]", at())),
                "gain" if number >= 0.0 => Ok(GateMode::Gain(number)),
                "gain" => Err(format!("{}: negative gain {number}", at())),
                other => Err(format!("{}: unknown mode {other:?} (modes: drop, cap, gain)", at())),
            }
        }
        other => Err(format!("{}: a mode is \"drop\", {{\"cap\": v}} or {{\"gain\": g}}, got {other}", at())),
    }
}

impl BehaviorGate {
    /// The shipped table. It is validated by a unit test, so this cannot fail in a release.
    pub fn shipped() -> Self {
        Self::parse(SHIPPED_GATE).expect("shipped behavior_gate.json is valid")
    }

    /// Load a gate file (the node's `behavior_lane.gate_path`).
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("behavior gate {}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{e} (in {})", path.display()))
    }

    /// Parse and validate a gate table.
    pub fn parse(text: &str) -> Result<Self, String> {
        let root: serde_json::Value =
            serde_json::from_str(text).map_err(|e| format!("behavior gate: invalid JSON: {e}"))?;
        let root = root.as_object().ok_or("behavior gate: the table must be a JSON object")?;
        for key in root.keys() {
            if key != "channels" && key != "description" {
                return Err(format!("behavior gate: unknown key {key:?} (keys: channels, description)"));
            }
        }
        let channels = root
            .get("channels")
            .and_then(|c| c.as_object())
            .ok_or("behavior gate: missing \"channels\" object")?;
        let mut listening = [None; ARKIT_52];
        let mut speaking = [None; ARKIT_52];
        for (channel, entry) in channels {
            let i = ARKIT_BLENDSHAPE_NAMES
                .iter()
                .position(|n| n == channel)
                .ok_or_else(|| format!("behavior gate: unknown channel {channel:?} (not an ARKit-52 name)"))?;
            let entry = entry
                .as_object()
                .ok_or_else(|| format!("behavior gate: channel {channel:?} needs {{\"listening\", \"speaking\"}}"))?;
            for key in entry.keys() {
                if key != "listening" && key != "speaking" {
                    return Err(format!("behavior gate: channel {channel:?}: unknown key {key:?}"));
                }
            }
            let column = |name: &str| {
                entry
                    .get(name)
                    .ok_or_else(|| format!("behavior gate: channel {channel:?} has no {name} mode"))
                    .and_then(|v| parse_mode(channel, name, v))
            };
            listening[i] = Some(column("listening")?);
            speaking[i] = Some(column("speaking")?);
        }
        let mut gate = Self { listening: [GateMode::Drop; ARKIT_52], speaking: [GateMode::Drop; ARKIT_52] };
        for (i, name) in ARKIT_BLENDSHAPE_NAMES.iter().enumerate() {
            let (Some(l), Some(s)) = (listening[i], speaking[i]) else {
                return Err(format!("behavior gate: channel {name:?} is missing"));
            };
            if never_passes(name) && (l != GateMode::Drop || s != GateMode::Drop) {
                return Err(format!("behavior gate: channel {name:?} must be drop while listening and speaking"));
            }
            if is_articulation(name) && s != GateMode::Drop {
                return Err(format!("behavior gate: channel {name:?} must be drop while speaking (speech owns it)"));
            }
            gate.listening[i] = l;
            gate.speaking[i] = s;
        }
        Ok(gate)
    }

    /// The gated behavior frame at speech weight `w` (0 listening .. 1 speaking).
    pub fn gated(&self, frame: &[f32; ARKIT_52], w: f32) -> [f32; ARKIT_52] {
        let w = w.clamp(0.0, 1.0);
        std::array::from_fn(|i| {
            // The body's clip selector reads the composed jawOpen as a speaking signal
            // (bevy_app/clips.rs `sense_speech`): the behavior layer adds no jaw while any speech
            // weight remains, so it cannot lengthen a speaking clip through the speech fade.
            if i == JAW_OPEN && w > 0.0 {
                return 0.0;
            }
            let listen = self.listening[i].apply(frame[i]);
            let speak = self.speaking[i].apply(frame[i]);
            listen * (1.0 - w) + speak * w
        })
    }

    /// Add the gated `frame` to `pose` (the idle face), clamped to `[0, 1]`. A channel the gate
    /// passes nothing for is not touched, not even inserted, so the pose stays bit-identical
    /// wherever the behavior layer has no say.
    pub fn compose_onto(&self, pose: &mut ArkitPose, frame: &[f32; ARKIT_52], speech_weight: f32) {
        for (i, g) in self.gated(frame, speech_weight).into_iter().enumerate() {
            if g == 0.0 {
                continue;
            }
            let name = ARKIT_BLENDSHAPE_NAMES[i];
            let base = pose.weights.get(name).copied().unwrap_or(0.0);
            pose.weights.insert(name.to_string(), (base + g).clamp(0.0, 1.0));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn idx(name: &str) -> usize {
        ARKIT_BLENDSHAPE_NAMES.iter().position(|n| *n == name).unwrap()
    }

    fn table_with(channel: &str, entry: serde_json::Value) -> String {
        let mut v: serde_json::Value = serde_json::from_str(SHIPPED_GATE).unwrap();
        v["channels"][channel] = entry;
        v.to_string()
    }

    #[test]
    fn shipped_gate_is_the_design_table() {
        let g = BehaviorGate::shipped();
        for (i, name) in ARKIT_BLENDSHAPE_NAMES.iter().enumerate() {
            let expected = if name.starts_with("eyeBlink") || name.starts_with("eyeLook") {
                (GateMode::Drop, GateMode::Drop)
            } else if *name == "jawOpen" {
                (GateMode::Cap(0.04), GateMode::Drop)
            } else if ["mouthSmile", "mouthDimple", "mouthFrown", "mouthPress", "mouthStretch"]
                .iter()
                .any(|p| name.starts_with(p))
            {
                (GateMode::Gain(2.0), GateMode::Drop)
            } else if is_articulation(name) {
                (GateMode::Drop, GateMode::Drop)
            } else if ["brow", "cheekSquint", "noseSneer", "eyeSquint", "eyeWide"].iter().any(|p| name.starts_with(p)) {
                (GateMode::Gain(2.0), GateMode::Gain(1.0))
            } else {
                panic!("{name} is not in the design table");
            };
            assert_eq!((g.listening[i], g.speaking[i]), expected, "{name}");
        }
    }

    #[test]
    fn no_silent_mouthing_while_listening() {
        let g = BehaviorGate::shipped();
        let mut frame = [0.0; ARKIT_52];
        frame[idx("jawOpen")] = 0.3;
        frame[idx("mouthFunnel")] = 0.4;
        let idle = ArkitPose { weights: [("jawOpen".to_string(), 0.02)].into(), pts_ms: 0 };
        let mut pose = idle.clone();
        g.compose_onto(&mut pose, &frame, 0.0);
        assert!((pose.weights["jawOpen"] - 0.02 - 0.04).abs() < 1e-6, "capped at 0.04 over idle");
        assert!(!pose.weights.contains_key("mouthFunnel"), "funnel stays the idle value");
    }

    #[test]
    fn blinks_stay_with_the_idle_face() {
        let g = BehaviorGate::shipped();
        let mut frame = [0.0; ARKIT_52];
        frame[idx("eyeBlinkLeft")] = 1.0;
        frame[idx("eyeLookUpLeft")] = 1.0;
        for w in [0.0, 0.4, 1.0] {
            let mut pose = ArkitPose { weights: [("eyeBlinkLeft".to_string(), 0.0)].into(), pts_ms: 0 };
            g.compose_onto(&mut pose, &frame, w);
            assert_eq!(pose.weights["eyeBlinkLeft"], 0.0);
            assert!(!pose.weights.contains_key("eyeLookUpLeft"));
        }
    }

    #[test]
    fn listening_and_speaking_blend_by_speech_weight() {
        let g = BehaviorGate::shipped();
        let mut frame = [0.0; ARKIT_52];
        frame[idx("browInnerUp")] = 0.1;
        frame[idx("mouthSmileLeft")] = 0.1;
        let at = |w| g.gated(&frame, w);
        assert!((at(0.0)[idx("browInnerUp")] - 0.2).abs() < 1e-6);
        assert!((at(1.0)[idx("browInnerUp")] - 0.1).abs() < 1e-6);
        assert!((at(0.5)[idx("browInnerUp")] - 0.15).abs() < 1e-6);
        assert!((at(0.5)[idx("mouthSmileLeft")] - 0.1).abs() < 1e-6);
        assert_eq!(at(1.0)[idx("mouthSmileLeft")], 0.0, "speech owns the smile");
        // Clamped after adding to the idle face.
        let mut pose = ArkitPose { weights: [("browInnerUp".to_string(), 0.95)].into(), pts_ms: 0 };
        g.compose_onto(&mut pose, &frame, 0.0);
        assert_eq!(pose.weights["browInnerUp"], 1.0);
    }

    #[test]
    fn no_behavior_jaw_while_any_speech_weight_remains() {
        // The clip selector reads the composed jawOpen; through the speech fade the layer must
        // not add to it, or a speaking clip could run longer than without the layer.
        let g = BehaviorGate::shipped();
        let mut frame = [0.0; ARKIT_52];
        frame[idx("jawOpen")] = 0.3;
        assert!((g.gated(&frame, 0.0)[idx("jawOpen")] - 0.04).abs() < 1e-6, "listening: capped");
        for w in [0.01, 0.3, 0.99, 1.0] {
            assert_eq!(g.gated(&frame, w)[idx("jawOpen")], 0.0, "speech weight {w}");
        }
    }

    #[test]
    fn invalid_gates_are_rejected_naming_the_offender() {
        let err = |text: String| BehaviorGate::parse(&text).expect_err("rejected");
        let e = err(table_with("mouthGrin", serde_json::json!({"listening": "drop", "speaking": "drop"})));
        assert!(e.contains("mouthGrin"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": "boost", "speaking": "drop"})));
        assert!(e.contains("boost") && e.contains("browInnerUp"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": {"boost": 2.0}, "speaking": "drop"})));
        assert!(e.contains("boost"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": {"cap": 1.5}, "speaking": "drop"})));
        assert!(e.contains("cap"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": {"gain": -1}, "speaking": "drop"})));
        assert!(e.contains("gain"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": "drop"})));
        assert!(e.contains("speaking"), "{e}");
        let e = err(table_with("browInnerUp", serde_json::json!({"listening": "drop", "speaking": "drop", "loud": 1})));
        assert!(e.contains("loud"), "{e}");
        // Isolation rules hold whatever the table says.
        let e = err(table_with("eyeBlinkLeft", serde_json::json!({"listening": {"gain": 1.0}, "speaking": "drop"})));
        assert!(e.contains("eyeBlinkLeft"), "{e}");
        let e = err(table_with("eyeLookInRight", serde_json::json!({"listening": "drop", "speaking": {"cap": 0.1}})));
        assert!(e.contains("eyeLookInRight"), "{e}");
        let e = err(table_with("mouthSmileLeft", serde_json::json!({"listening": "drop", "speaking": {"gain": 1.0}})));
        assert!(e.contains("mouthSmileLeft"), "{e}");
        // A missing channel.
        let mut v: serde_json::Value = serde_json::from_str(SHIPPED_GATE).unwrap();
        v["channels"].as_object_mut().unwrap().remove("tongueOut");
        let e = err(v.to_string());
        assert!(e.contains("tongueOut"), "{e}");
        assert!(BehaviorGate::parse("{\"channels\": []}").is_err());
        assert!(BehaviorGate::parse("not json").is_err());
    }

    #[test]
    fn load_reports_the_file() {
        let e = BehaviorGate::load(Path::new("no/such/gate.json")).unwrap_err();
        assert!(e.contains("gate.json"), "{e}");
    }
}
