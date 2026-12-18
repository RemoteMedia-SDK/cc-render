//! Fixed, asset-calibrated native SOMA retarget for Mira.
use bevy::prelude::*;
use serde::Deserialize;
use std::{collections::HashMap, ffi::OsStr};

#[derive(Deserialize)]
struct Document { parents: Vec<i32>, bones: Vec<Bone> }

#[derive(Deserialize)]
struct Bone {
    name: String, source: usize, ancestor: i32,
    inter: [f32; 4], rest: [f32; 4],
}

pub(super) struct Skin {
    parents: Vec<i32>,
    bones: Vec<(Entity, Bone)>,
}

impl Skin {
    pub(super) fn load(path: &OsStr, entities: &HashMap<&str, Entity>) -> anyhow::Result<Self> {
        let doc: Document = serde_json::from_slice(&std::fs::read(path)?)?;
        anyhow::ensure!(doc.parents.len() == 77 && doc.parents[0] == -1);
        for (i, &parent) in doc.parents.iter().enumerate().skip(1) {
            anyhow::ensure!(parent >= 0 && (parent as usize) < i);
        }
        let mut seen = [false; 77];
        let mut bones = Vec::new();
        for bone in doc.bones {
            anyhow::ensure!(bone.source < 77 && !seen[bone.source]);
            anyhow::ensure!(bone.ancestor == -1 || (bone.ancestor >= 0 &&
                seen.get(bone.ancestor as usize).copied() == Some(true)));
            anyhow::ensure!(Quat::from_array(bone.inter).is_normalized() && Quat::from_array(bone.rest).is_normalized());
            let entity = entities.get(bone.name.as_str()).ok_or_else(|| anyhow::anyhow!("Missing {}", bone.name))?;
            seen[bone.source] = true;
            bones.push((*entity, bone));
        }
        anyhow::ensure!(seen[0], "Missing SOMA pelvis");
        tracing::info!(bones=bones.len(), "Bound native SOMA77 skin");
        Ok(Self { parents: doc.parents, bones })
    }

    pub(super) fn apply(&self, local: &[[f32; 4]], transforms: &mut Query<&mut Transform>) {
        let mut source = [Quat::IDENTITY; 77];
        for (i, (&q, &parent)) in local.iter().zip(&self.parents).enumerate() {
            let rot = Quat::from_array(q);
            source[i] = if parent < 0 { rot } else { source[parent as usize] * rot };
        }
        let mut target = [Quat::IDENTITY; 77];
        for (entity, bone) in &self.bones {
            let parent = if bone.ancestor < 0 { Quat::IDENTITY } else { target[bone.ancestor as usize] };
            let world = source[bone.source] * Quat::from_array(bone.rest);
            target[bone.source] = world;
            if let Ok(mut transform) = transforms.get_mut(*entity) {
                transform.rotation = ((parent * Quat::from_array(bone.inter)).inverse() * world).normalize();
            }
        }
    }
}
