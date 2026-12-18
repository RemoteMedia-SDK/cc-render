//! Character Creator 5 shaping sliders outside CC5.
//!
//! - [`pack`]: load a slider pack (`pack.json` + `pack.bin`, built from a CC5
//!   capture) and evaluate a slider mix into vertex and joint deltas.
//! - [`eyes`]: the same mix with the thin layers over the eyes kept on them.
//! - [`glb`]: write those deltas into a character GLB (bind mesh, joints and
//!   inverse bind matrices), or bake expressions into it as morph targets.
//! - [`subdiv`]: drive CC5's HD (subdivided) mesh from the level-0 pack.
//! - [`conform`]: make uncaptured meshes (hair cards, beards from a hair library)
//!   follow the body's shape from its anchors (scalp / face).
//! - [`expr`]: facial expressions (CC5's ~400 morph targets, more than Bevy's 256
//!   per mesh) as sparse vertex deltas in the same space, for CPU morphing.
//! - [`normals`]: turn the character's normals with a reshaped surface.
//!
//! With the `python` feature this crate is also the CPython module `cc5_shape`.

pub mod conform;
pub mod expr;
pub mod eyes;
pub mod glb;
pub mod normals;
pub mod pack;
pub mod subdiv;

#[cfg(feature = "python")]
mod python;

pub use conform::{Conform, ConformOptions};
pub use expr::{ArkitMap, ExpressionPack};
pub use eyes::EyeFit;
pub use glb::{bake_morphs, shape_glb, shape_glb_hd, BakedMorph};
pub use pack::{ShapeDelta, ShapePack, Slider, StateDeltas};
pub use subdiv::SubdivMap;
