//! Loose and fixed authored props. Geometry and initial placement, never motion.
use anyhow::{ensure, Context, Result};
use serde::Deserialize;
use std::path::{Component, Path};
use super::office::OfficeObject;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneProp {
    pub object: OfficeObject,
    /// Package-relative GLB. Empty when `moves_node` supplies the visible geometry.
    #[serde(default)]
    pub geometry: String,
    #[serde(default)]
    pub sha256: String,
    pub mass_kg: Option<f32>,
    /// A top-level environment GLB node used as this prop's visible geometry instead of
    /// `geometry`. It is shifted by the offset from `replaces_solid` to this prop's position;
    /// its orientation is unchanged. Avoids duplicating baked meshes and textures.
    #[serde(default)]
    pub moves_node: Option<String>,
    /// A baked static solid this prop stands in for (for example a chair re-placed as a seat).
    /// The solid stops being an office object; the prop may reuse its id.
    #[serde(default)]
    pub replaces_solid: Option<String>,
    /// Environment GLB nodes hidden because this prop's geometry replaces them.
    #[serde(default)]
    pub replaces_nodes: Vec<String>,
}

impl SceneProp {
    pub(crate) fn validate(&self) -> Result<()> {
        ensure!(self.object.dynamic == self.mass_kg.is_some(), "prop mass must match dynamic state");
        ensure!(self.mass_kg.is_none_or(|m| m.is_finite() && m > 0. && m <= 100.), "invalid prop mass");
        ensure!(!self.object.pushable, "loose props cannot use legacy push control");
        if let Some(node) = &self.moves_node {
            ensure!(!node.is_empty() && self.geometry.is_empty() && self.sha256.is_empty(),
                "a prop that moves an environment node has no geometry file");
            ensure!(self.replaces_solid.is_some() && !self.object.dynamic,
                "a moved environment node must replace a static solid");
        } else {
            ensure!(!self.geometry.is_empty() && Path::new(&self.geometry).components().all(|c|
                matches!(c, Component::Normal(_))), "prop geometry must be package-relative");
            ensure!(self.sha256.len() == 64 && self.sha256.bytes().all(|b| b.is_ascii_hexdigit()), "invalid prop digest");
        }
        ensure!(self.object.parts.len() <= 64, "prop collider capacity exceeded");
        ensure!(self.replaces_nodes.iter().all(|n| !n.is_empty()), "prop replaced node names must be non-empty");
        ensure!(self.replaces_solid.is_none() || !self.object.dynamic, "only fixed props may replace a static solid");
        for part in &self.object.parts {
            ensure!(!part.cylinder || (part.half_extents[0] - part.half_extents[2]).abs() < 1e-6,
                "cylinder must have equal horizontal radii");
        }
        Ok(())
    }

    pub(crate) fn verify_asset(&self, folder: &Path) -> Result<()> {
        if self.moves_node.is_some() { return Ok(()); }
        let path = folder.join(&self.geometry).canonicalize().context("missing prop geometry")?;
        ensure!(path.starts_with(folder), "prop geometry escapes scene asset root");
        let bytes = std::fs::read(path)?;
        let digest: String = hmac_sha256::Hash::hash(&bytes).iter().map(|b| format!("{b:02x}")).collect();
        ensure!(digest.eq_ignore_ascii_case(&self.sha256), "prop geometry hash mismatch: {}", self.object.id);
        Ok(())
    }
}
