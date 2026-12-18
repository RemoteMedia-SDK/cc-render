//! Write a shaped copy of a GLB: apply a [`ShapeDelta`] to the bind mesh and skeleton
//! ([`bake_morphs`]: add expressions as glTF morph targets).
//!
//! The GLB must carry the `_CCIDX` vertex attribute (CC5 vertex index per glTF
//! vertex, written by `cc5-fbx`) so seam-split glTF vertices map back to
//! the pack's global vertex space.
//!
//! - Vertex positions: `bind + delta`, with the world-space delta taken into each
//!   skinned mesh's bind space (`W(joint) · IBM(joint)`).
//! - Joints: every node's world translation moves by its pack delta, or by its
//!   parent's when it has none (helpers ride along). Rotations are unchanged, so
//!   a node's local translation changes by `parent_linear⁻¹ · (Δnode − Δparent)`.
//! - Inverse bind matrices: `IBM' = W'⁻¹ · W · IBM`, so the new bind mesh renders
//!   exactly as written in the bind pose.
//! - Normals and tangents: turned with the surface ([`crate::normals`]); kept
//!   exactly where it did not move.

use std::collections::HashMap;

use anyhow::{anyhow, bail, Context, Result};
use glam::{Mat3, Mat4, Quat, Vec3};
use serde_json::Value;

use crate::expr::ExpressionPack;
use crate::normals;
use crate::pack::{ShapeDelta, ShapePack};
use crate::subdiv::SubdivMap;

const GLB_MAGIC: u32 = 0x4654_6C67;
const CHUNK_JSON: u32 = 0x4E4F_534A;
const CHUNK_BIN: u32 = 0x004E_4942;

struct Glb {
    json: Value,
    bin: Vec<u8>,
}

fn parse(glb: &[u8]) -> Result<Glb> {
    let u32_at = |o: usize| -> Result<u32> {
        Ok(u32::from_le_bytes(glb.get(o..o + 4).ok_or_else(|| anyhow!("truncated GLB"))?.try_into()?))
    };
    if u32_at(0)? != GLB_MAGIC {
        bail!("not a GLB file");
    }
    let (mut json, mut bin, mut off) = (None, None, 12usize);
    while off + 8 <= glb.len() {
        let (len, kind) = (u32_at(off)? as usize, u32_at(off + 4)?);
        let body = glb.get(off + 8..off + 8 + len).ok_or_else(|| anyhow!("truncated GLB chunk"))?;
        match kind {
            CHUNK_JSON => json = Some(serde_json::from_slice(body)?),
            CHUNK_BIN => bin = Some(body.to_vec()),
            _ => {}
        }
        off += 8 + len;
    }
    Ok(Glb { json: json.context("GLB has no JSON chunk")?, bin: bin.context("GLB has no BIN chunk")? })
}

fn write(glb: &Glb) -> Result<Vec<u8>> {
    let mut json = serde_json::to_vec(&glb.json)?;
    while json.len() % 4 != 0 {
        json.push(b' ');
    }
    let mut bin = glb.bin.clone();
    while bin.len() % 4 != 0 {
        bin.push(0);
    }
    let total = 12 + 8 + json.len() + 8 + bin.len();
    let mut out = Vec::with_capacity(total);
    for v in [GLB_MAGIC, 2, total as u32, json.len() as u32, CHUNK_JSON] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(&json);
    out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_BIN.to_le_bytes());
    out.extend_from_slice(&bin);
    Ok(out)
}

/// Byte offset and stride of each element of a float accessor with `comps` components.
fn accessor_layout(json: &Value, acc: usize, comps: usize) -> Result<(usize, usize, usize)> {
    let a = &json["accessors"][acc];
    if a["componentType"].as_u64() != Some(5126) {
        bail!("accessor {acc} is not float");
    }
    let bv = &json["bufferViews"][a["bufferView"].as_u64().context("sparse accessors unsupported")? as usize];
    let start = bv["byteOffset"].as_u64().unwrap_or(0) as usize + a["byteOffset"].as_u64().unwrap_or(0) as usize;
    let stride = bv["byteStride"].as_u64().map(|s| s as usize).unwrap_or(4 * comps);
    Ok((start, stride, a["count"].as_u64().context("accessor count")? as usize))
}

fn read_f32s<const N: usize>(g: &Glb, acc: usize) -> Result<Vec<[f32; N]>> {
    let (start, stride, count) = accessor_layout(&g.json, acc, N)?;
    (0..count)
        .map(|i| {
            let b = start + i * stride;
            let mut v = [0f32; N];
            for (k, x) in v.iter_mut().enumerate() {
                let s = g.bin.get(b + 4 * k..b + 4 * k + 4).ok_or_else(|| anyhow!("accessor past BIN"))?;
                *x = f32::from_le_bytes(s.try_into()?);
            }
            Ok(v)
        })
        .collect()
}

fn write_f32s<const N: usize>(g: &mut Glb, acc: usize, vals: &[[f32; N]]) -> Result<()> {
    let (start, stride, count) = accessor_layout(&g.json, acc, N)?;
    if count != vals.len() {
        bail!("accessor {acc}: {} values for {count} elements", vals.len());
    }
    for (i, v) in vals.iter().enumerate() {
        let b = start + i * stride;
        for (k, x) in v.iter().enumerate() {
            g.bin[b + 4 * k..b + 4 * k + 4].copy_from_slice(&x.to_le_bytes());
        }
    }
    Ok(())
}

fn node_local(node: &Value) -> Mat4 {
    if let Some(m) = node["matrix"].as_array() {
        let a: Vec<f32> = m.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect();
        return Mat4::from_cols_slice(&a);
    }
    let v = |k: &str, d: &[f32]| -> Vec<f32> {
        node[k].as_array().map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect()).unwrap_or(d.to_vec())
    };
    let (t, r, s) = (v("translation", &[0.0; 3]), v("rotation", &[0.0, 0.0, 0.0, 1.0]), v("scale", &[1.0; 3]));
    Mat4::from_scale_rotation_translation(Vec3::new(s[0], s[1], s[2]), Quat::from_xyzw(r[0], r[1], r[2], r[3]), Vec3::new(t[0], t[1], t[2]))
}

/// Shaped copy of `glb` for `delta` (from [`crate::EyeFit::evaluate`], or `pack.evaluate`).
pub fn shape_glb(glb: &[u8], pack: &ShapePack, delta: &ShapeDelta) -> Result<Vec<u8>> {
    if delta.verts.len() != pack.vertex_count {
        bail!("delta has {} vertices, pack {}", delta.verts.len(), pack.vertex_count);
    }
    shape(glb, &pack.joints, &|n| pack.mesh_offset(n), delta)
}

/// Shaped copy of an HD character GLB (CC5 export at `map.level`, `_CCIDX` in
/// CC5's HD vertex order) for an HD delta (`map.expand(&delta)`).
pub fn shape_glb_hd(glb: &[u8], pack: &ShapePack, map: &SubdivMap, hd_delta: &ShapeDelta) -> Result<Vec<u8>> {
    if hd_delta.verts.len() != map.vertex_count {
        bail!("delta has {} vertices, HD map {}", hd_delta.verts.len(), map.vertex_count);
    }
    shape(glb, &pack.joints, &|n| map.mesh_offset(n), hd_delta)
}

/// Each node's parent, the nodes in hierarchy order (parents first), and their
/// world matrices.
fn hierarchy(nodes: &[Value]) -> Result<(Vec<Option<usize>>, Vec<usize>, Vec<Mat4>)> {
    let mut parent = vec![None; nodes.len()];
    for (i, n) in nodes.iter().enumerate() {
        for c in n["children"].as_array().into_iter().flatten() {
            parent[c.as_u64().context("child index")? as usize] = Some(i);
        }
    }
    // Hierarchy order (parents first) and base world matrices.
    let mut order: Vec<usize> = Vec::with_capacity(nodes.len());
    let mut placed = vec![false; nodes.len()];
    while order.len() < nodes.len() {
        let before = order.len();
        for i in 0..nodes.len() {
            if !placed[i] && parent[i].map_or(true, |p| placed[p]) {
                placed[i] = true;
                order.push(i);
            }
        }
        if order.len() == before {
            bail!("node hierarchy has a cycle");
        }
    }
    let local: Vec<Mat4> = nodes.iter().map(node_local).collect();
    let mut world = vec![Mat4::IDENTITY; nodes.len()];
    for &i in &order {
        world[i] = parent[i].map_or(local[i], |p| world[p] * local[i]);
    }
    Ok((parent, order, world))
}

fn shape(glb: &[u8], joints: &[String], mesh_offset: &dyn Fn(&str) -> Option<u32>, delta: &ShapeDelta) -> Result<Vec<u8>> {
    let mut g = parse(glb)?;
    let nodes = g.json["nodes"].as_array().cloned().unwrap_or_default();
    let (parent, order, world) = hierarchy(&nodes)?;

    // World translation delta per node: its pack delta, else its parent's.
    let pack_joint: HashMap<&str, usize> = joints.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
    let mut dworld = vec![Vec3::ZERO; nodes.len()];
    for &i in &order {
        let own = nodes[i]["name"].as_str().and_then(|n| pack_joint.get(n));
        dworld[i] = match own {
            Some(&j) => Vec3::from(delta.joints[j]),
            None => parent[i].map_or(Vec3::ZERO, |p| dworld[p]),
        };
    }
    for &i in &order {
        if dworld[i] == parent[i].map_or(Vec3::ZERO, |p| dworld[p]) {
            continue;
        }
        if nodes[i].get("matrix").is_some() {
            bail!("node {i} uses a matrix; only TRS joints are supported");
        }
        let plin = parent[i].map_or(Mat3::IDENTITY, |p| Mat3::from_mat4(world[p]));
        let d = plin.inverse() * (dworld[i] - parent[i].map_or(Vec3::ZERO, |p| dworld[p]));
        let n = &mut g.json["nodes"][i];
        let t = n["translation"].as_array().map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect::<Vec<_>>()).unwrap_or(vec![0.0; 3]);
        n["translation"] = serde_json::json!([t[0] + d.x, t[1] + d.y, t[2] + d.z]);
    }
    let world_new = |i: usize| Mat4::from_translation(dworld[i]) * world[i];

    // Inverse bind matrices; remember each skin's bind-space transform.
    let skins = g.json["skins"].as_array().cloned().unwrap_or_default();
    let mut mesh_space = HashMap::new();
    for (s, skin) in skins.iter().enumerate() {
        let joints: Vec<usize> = skin["joints"].as_array().context("skin joints")?.iter().filter_map(|j| j.as_u64().map(|j| j as usize)).collect();
        let acc = skin["inverseBindMatrices"].as_u64().context("skin without inverseBindMatrices")? as usize;
        let ibm: Vec<[f32; 16]> = read_f32s(&g, acc)?;
        let base: Vec<Mat4> = ibm.iter().map(Mat4::from_cols_array).collect();
        mesh_space.insert(s, world[joints[0]] * base[0]);
        let new: Vec<[f32; 16]> = joints.iter().zip(&base).map(|(&j, b)| (world_new(j).inverse() * world[j] * *b).to_cols_array()).collect();
        write_f32s(&mut g, acc, &new)?;
    }

    // Vertex positions.
    let mut skin_of_mesh = HashMap::new();
    for n in &nodes {
        if let (Some(m), Some(s)) = (n["mesh"].as_u64(), n["skin"].as_u64()) {
            skin_of_mesh.insert(m as usize, s as usize);
        }
    }
    struct Prim {
        global: Vec<u32>,
        bind: Vec<[f32; 3]>,
        pos: Vec<[f32; 3]>,
        tris: Option<Vec<u32>>,
        normal: Option<usize>,
        tangent: Option<usize>,
    }
    let mut prims = Vec::new();
    let meshes = g.json["meshes"].as_array().cloned().unwrap_or_default();
    for (m, mesh) in meshes.iter().enumerate() {
        let name = mesh["name"].as_str().unwrap_or_default();
        let Some(offset) = mesh_offset(name) else { continue };
        let to_mesh = skin_of_mesh.get(&m).and_then(|s| mesh_space.get(s)).map_or(Mat3::IDENTITY, |w| Mat3::from_mat4(w.inverse()));
        for (p, prim) in mesh["primitives"].as_array().into_iter().flatten().enumerate() {
            let attrs = &prim["attributes"];
            let (Some(pos_acc), Some(idx_acc)) = (attrs["POSITION"].as_u64(), attrs["_CCIDX"].as_u64()) else {
                bail!("mesh {name} primitive {p} lacks POSITION or _CCIDX");
            };
            let ccidx: Vec<[f32; 1]> = read_f32s(&g, idx_acc as usize)?;
            let bind: Vec<[f32; 3]> = read_f32s(&g, pos_acc as usize)?;
            let mut pos = bind.clone();
            let mut global = Vec::with_capacity(pos.len());
            for (v, [ci]) in pos.iter_mut().zip(&ccidx) {
                let gi = offset as usize + *ci as usize;
                let d = to_mesh * Vec3::from(*delta.verts.get(gi).ok_or_else(|| anyhow!("{name}: _CCIDX {ci} past pack"))?);
                *v = (Vec3::from(*v) + d).into();
                global.push(gi as u32);
            }
            write_f32s(&mut g, pos_acc as usize, &pos)?;
            let (lo, hi) = pos.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(lo, hi), v| (lo.min(Vec3::from(*v)), hi.max(Vec3::from(*v))));
            g.json["accessors"][pos_acc as usize]["min"] = serde_json::json!([lo.x, lo.y, lo.z]);
            g.json["accessors"][pos_acc as usize]["max"] = serde_json::json!([hi.x, hi.y, hi.z]);
            let tris = match (prim["mode"].as_u64().unwrap_or(4), prim["indices"].as_u64()) {
                (4, Some(acc)) => Some(read_indices(&g, acc as usize)?),
                (4, None) => Some((0..pos.len() as u32).collect()),
                _ => None, // not a triangle list: normals left as they are
            };
            let acc = |k: &str| attrs[k].as_u64().map(|a| a as usize);
            prims.push(Prim { global, bind, pos, tris, normal: acc("NORMAL"), tangent: acc("TANGENT") });
        }
    }

    // Normals (and tangents) turned with the surface; see `normals`.
    let surface = |shaped: bool| {
        let it = prims.iter().filter_map(|p| Some((&p.global[..], if shaped { &p.pos[..] } else { &p.bind[..] }, &p.tris.as_ref()?[..])));
        normals::welded_normals(delta.verts.len(), it)
    };
    let (bind_n, shaped_n) = (surface(false), surface(true));
    for p in prims.iter().filter(|p| p.tris.is_some()) {
        let Some(n_acc) = p.normal else { continue };
        let mut n: Vec<[f32; 3]> = read_f32s(&g, n_acc)?;
        let mut t: Option<Vec<[f32; 4]>> = p.tangent.map(|a| read_f32s(&g, a)).transpose()?;
        normals::reorient(&bind_n, &shaped_n, &p.global, &mut n, t.as_deref_mut());
        write_f32s(&mut g, n_acc, &n)?;
        if let (Some(a), Some(t)) = (p.tangent, t) {
            write_f32s(&mut g, a, &t)?;
        }
    }
    write(&g)
}

/// World-space bind position of each global vertex (`None`: not in the GLB).
pub(crate) fn bind_positions(glb: &[u8], count: usize, mesh_offset: &dyn Fn(&str) -> Option<u32>) -> Result<Vec<Option<[f32; 3]>>> {
    let g = parse(glb)?;
    let list = |k: &str| g.json[k].as_array().map_or(&[][..], |a| a);
    let (nodes, meshes) = (list("nodes"), list("meshes"));
    let (_, _, world) = hierarchy(nodes)?;
    let mut out = vec![None; count];
    for n in nodes {
        let Some(mesh) = n["mesh"].as_u64().and_then(|m| meshes.get(m as usize)) else { continue };
        let name = mesh["name"].as_str().unwrap_or_default();
        let Some(offset) = mesh_offset(name) else { continue };
        let to_world = match n["skin"].as_u64() {
            Some(s) => {
                let skin = &g.json["skins"][s as usize];
                let joint = skin["joints"][0].as_u64().context("skin joints")? as usize;
                let acc = skin["inverseBindMatrices"].as_u64().context("skin without inverseBindMatrices")? as usize;
                let ibm: Vec<[f32; 16]> = read_f32s(&g, acc)?;
                world[joint] * Mat4::from_cols_array(ibm.first().context("no inverse bind matrix")?)
            }
            None => Mat4::IDENTITY, // as `shape` writes them
        };
        for prim in mesh["primitives"].as_array().into_iter().flatten() {
            let attrs = &prim["attributes"];
            let (Some(pos), Some(idx)) = (attrs["POSITION"].as_u64(), attrs["_CCIDX"].as_u64()) else {
                bail!("mesh {name} lacks POSITION or _CCIDX");
            };
            let idx: Vec<[f32; 1]> = read_f32s(&g, idx as usize)?;
            for ([i], p) in idx.into_iter().zip(read_f32s::<3>(&g, pos as usize)?) {
                let v = out.get_mut(offset as usize + i as usize).ok_or_else(|| anyhow!("{name}: _CCIDX {i} past pack"))?;
                *v = Some(to_world.transform_point3(Vec3::from(p)).into());
            }
        }
    }
    Ok(out)
}

/// A morph target [`bake_morphs`] wrote: the expression and the meshes it went on.
#[derive(Debug, Clone)]
pub struct BakedMorph {
    pub name: String,
    pub meshes: Vec<String>,
}

/// Copy of `glb` (with `_CCIDX`, in `pack`'s vertex space) with the expressions
/// `names` as glTF morph targets, for renderers that morph on the GPU instead of
/// mixing [`ExpressionPack`] deltas on the CPU.
///
/// Each mesh gets the expressions that move it, in `names` order
/// (`extras.targetNames`, default weights 0), on every primitive: POSITION is
/// the pack's delta at weight 1 in the mesh's bind space; NORMAL is the authored
/// normal turned with the surface at weight 1 ([`normals`]) minus the authored
/// one. Meshes no expression moves are unchanged. A mesh that already has morph
/// targets is an error.
pub fn bake_morphs(glb: &[u8], pack: &ExpressionPack, names: &[&str]) -> Result<(Vec<u8>, Vec<BakedMorph>)> {
    let mut g = parse(glb)?;
    let exprs = names.iter().map(|n| pack.find(n).with_context(|| format!("no expression named {n:?}"))).collect::<Result<Vec<_>>>()?;
    let nodes = g.json["nodes"].as_array().cloned().unwrap_or_default();
    let (_, _, world) = hierarchy(&nodes)?;

    // World -> bind space of each skinned mesh (as in `shape`).
    let skins = g.json["skins"].as_array().cloned().unwrap_or_default();
    let mut skin_space = HashMap::new();
    for (s, skin) in skins.iter().enumerate() {
        let j0 = skin["joints"][0].as_u64().context("skin joints")? as usize;
        let acc = skin["inverseBindMatrices"].as_u64().context("skin without inverseBindMatrices")? as usize;
        let ibm0 = Mat4::from_cols_array(read_f32s::<16>(&g, acc)?.first().context("empty inverseBindMatrices")?);
        skin_space.insert(s, Mat3::from_mat4((world[j0] * ibm0).inverse()));
    }
    let mut to_mesh = HashMap::new();
    for n in &nodes {
        if let (Some(m), Some(s)) = (n["mesh"].as_u64(), n["skin"].as_u64()) {
            to_mesh.insert(m as usize, *skin_space.get(&(s as usize)).context("node skin index")?);
        }
    }

    let offsets: HashMap<&str, u32> = pack.meshes.iter().map(|m| (m.name.as_str(), m.offset)).collect();
    let deltas: Vec<Vec<[f32; 3]>> = exprs.iter().map(|&i| pack.evaluate(&[(i, 1.0)])).collect();
    let mut baked: Vec<BakedMorph> = names.iter().map(|n| BakedMorph { name: n.to_string(), meshes: Vec::new() }).collect();
    let mut zeros: Option<(usize, usize)> = None; // shared all-zero bufferView and its length

    struct Prim {
        global: Vec<u32>,
        bind: Vec<[f32; 3]>,
        normals: Option<Vec<[f32; 3]>>,
        tris: Option<Vec<u32>>,
    }
    let meshes = g.json["meshes"].as_array().cloned().unwrap_or_default();
    for (m, mesh) in meshes.iter().enumerate() {
        let name = mesh["name"].as_str().unwrap_or_default();
        let on: Vec<usize> = (0..exprs.len()).filter(|&k| pack.expressions[exprs[k]].meshes.iter().any(|x| x == name)).collect();
        if on.is_empty() {
            continue;
        }
        let offset = *offsets.get(name).with_context(|| format!("{name}: moved by expressions but not in the pack's meshes"))?;
        let prim_json = mesh["primitives"].as_array().cloned().unwrap_or_default();
        if prim_json.iter().any(|p| p.get("targets").is_some()) {
            bail!("{name} already has morph targets");
        }
        let rot = to_mesh.get(&m).copied().unwrap_or(Mat3::IDENTITY);
        let mut prims = Vec::new();
        for (p, prim) in prim_json.iter().enumerate() {
            let attrs = &prim["attributes"];
            let (Some(pos_acc), Some(idx_acc)) = (attrs["POSITION"].as_u64(), attrs["_CCIDX"].as_u64()) else {
                bail!("mesh {name} primitive {p} lacks POSITION or _CCIDX");
            };
            let global = read_f32s::<1>(&g, idx_acc as usize)?.iter().map(|[c]| offset + *c as u32).collect::<Vec<_>>();
            if let Some(&gi) = global.iter().find(|&&gi| gi as usize >= pack.vertex_count) {
                bail!("{name}: vertex {gi} past the pack's {}", pack.vertex_count);
            }
            let tris = match (prim["mode"].as_u64().unwrap_or(4), prim["indices"].as_u64()) {
                (4, Some(acc)) => Some(read_indices(&g, acc as usize)?),
                (4, None) => Some((0..global.len() as u32).collect()),
                _ => None,
            };
            let normals = attrs["NORMAL"].as_u64().map(|a| read_f32s::<3>(&g, a as usize)).transpose()?;
            prims.push(Prim { global, bind: read_f32s(&g, pos_acc as usize)?, normals, tris });
        }
        let surface = |pos: &[Vec<[f32; 3]>]| {
            normals::welded_normals(pack.vertex_count, prims.iter().zip(pos).filter_map(|(p, x)| Some((&p.global[..], &x[..], &p.tris.as_ref()?[..]))))
        };
        let bind_n = surface(&prims.iter().map(|p| p.bind.clone()).collect::<Vec<_>>());

        let mut targets = vec![Vec::new(); prims.len()];
        for &k in &on {
            let moved: Vec<Vec<[f32; 3]>> = prims.iter().map(|p| p.global.iter().map(|&gi| (rot * Vec3::from(deltas[k][gi as usize])).into()).collect()).collect();
            let shaped: Vec<Vec<[f32; 3]>> = prims
                .iter()
                .zip(&moved)
                .map(|(p, d)| p.bind.iter().zip(d).map(|(b, d)| (Vec3::from(*b) + Vec3::from(*d)).into()).collect())
                .collect();
            let shaped_n = surface(&shaped);
            for (pi, p) in prims.iter().enumerate() {
                let mut t = serde_json::Map::new();
                t.insert("POSITION".into(), push_vec3s(&mut g, &moved[pi], &mut zeros).into());
                if let Some(n0) = &p.normals {
                    let mut n = n0.clone();
                    normals::reorient(&bind_n, &shaped_n, &p.global, &mut n, None);
                    let dn: Vec<[f32; 3]> = n.iter().zip(n0).map(|(a, b)| (Vec3::from(*a) - Vec3::from(*b)).into()).collect();
                    t.insert("NORMAL".into(), push_vec3s(&mut g, &dn, &mut zeros).into());
                }
                targets[pi].push(Value::Object(t));
            }
            baked[k].meshes.push(name.to_string());
        }
        let out = &mut g.json["meshes"][m];
        for (pi, t) in targets.into_iter().enumerate() {
            out["primitives"][pi]["targets"] = Value::Array(t);
        }
        out["weights"] = serde_json::json!(vec![0.0; on.len()]);
        if !out["extras"].is_object() {
            out["extras"] = serde_json::json!({});
        }
        out["extras"]["targetNames"] = serde_json::json!(on.iter().map(|&k| names[k]).collect::<Vec<_>>());
    }
    let len = g.bin.len();
    g.json["buffers"][0]["byteLength"] = serde_json::json!(len);
    Ok((write(&g)?, baked))
}

/// Append a float VEC3 accessor (with min / max) and return its index. All-zero
/// data shares one zero-filled bufferView (`zeros`).
fn push_vec3s(g: &mut Glb, vals: &[[f32; 3]], zeros: &mut Option<(usize, usize)>) -> usize {
    let bytes = vals.len() * 12;
    let new_view = |g: &mut Glb, data: Option<&[[f32; 3]]>| -> usize {
        while g.bin.len() % 4 != 0 {
            g.bin.push(0);
        }
        let start = g.bin.len();
        match data {
            Some(d) => d.iter().flatten().for_each(|x| g.bin.extend_from_slice(&x.to_le_bytes())),
            None => g.bin.resize(start + bytes, 0),
        }
        let views = g.json["bufferViews"].as_array_mut().expect("bufferViews");
        views.push(serde_json::json!({"buffer": 0, "byteOffset": start, "byteLength": bytes}));
        views.len() - 1
    };
    let (view, lo, hi) = if vals.iter().all(|v| *v == [0.0; 3]) {
        let view = match *zeros {
            Some((view, len)) if len >= bytes => view,
            _ => {
                let view = new_view(g, None);
                *zeros = Some((view, bytes));
                view
            }
        };
        (view, Vec3::ZERO, Vec3::ZERO)
    } else {
        let (lo, hi) = vals.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(lo, hi), v| (lo.min(Vec3::from(*v)), hi.max(Vec3::from(*v))));
        (new_view(g, Some(vals)), lo, hi)
    };
    let accessors = g.json["accessors"].as_array_mut().expect("accessors");
    accessors.push(serde_json::json!({
        "bufferView": view, "componentType": 5126, "count": vals.len(), "type": "VEC3",
        "min": [lo.x, lo.y, lo.z], "max": [hi.x, hi.y, hi.z],
    }));
    accessors.len() - 1
}

/// Triangle indices (unsigned byte / short / int accessor).
fn read_indices(g: &Glb, acc: usize) -> Result<Vec<u32>> {
    let a = &g.json["accessors"][acc];
    let size = match a["componentType"].as_u64() {
        Some(5121) => 1,
        Some(5123) => 2,
        Some(5125) => 4,
        t => bail!("accessor {acc}: index component type {t:?}"),
    };
    let bv = &g.json["bufferViews"][a["bufferView"].as_u64().context("sparse accessors unsupported")? as usize];
    let start = bv["byteOffset"].as_u64().unwrap_or(0) as usize + a["byteOffset"].as_u64().unwrap_or(0) as usize;
    let count = a["count"].as_u64().context("accessor count")? as usize;
    let bytes = g.bin.get(start..start + count * size).ok_or_else(|| anyhow!("accessor {acc} past BIN"))?;
    Ok(bytes
        .chunks_exact(size)
        .map(|c| match size {
            1 => c[0] as u32,
            2 => u16::from_le_bytes([c[0], c[1]]) as u32,
            _ => u32::from_le_bytes([c[0], c[1], c[2], c[3]]),
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pack::ShapeDelta;

    /// Two-joint chain (Hip -> Head, Head rotated 90° about Y), one skinned mesh
    /// with 3 glTF vertices mapping to 2 CC5 vertices (index 1 seam-split).
    fn tiny_glb() -> Vec<u8> {
        let mut bin = Vec::new();
        let mut push = |vals: &[f32]| {
            let off = bin.len();
            for v in vals {
                bin.extend_from_slice(&v.to_le_bytes());
            }
            off
        };
        let pos = push(&[0.0, 1.0, 0.0, 0.0, 1.7, 0.0, 0.0, 1.7, 0.0]);
        let cc = push(&[0.0, 1.0, 1.0]);
        let hip = Mat4::from_translation(Vec3::new(0.0, 1.0, 0.0));
        let head = hip * Mat4::from_rotation_translation(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), Vec3::new(0.0, 0.7, 0.0));
        let ibm = push(&[hip.inverse().to_cols_array(), head.inverse().to_cols_array()].concat());
        let json = serde_json::json!({
            "asset": {"version": "2.0"},
            "nodes": [
                {"name": "Hip", "translation": [0.0, 1.0, 0.0], "children": [1]},
                {"name": "Head", "translation": [0.0, 0.7, 0.0], "rotation": [0.0, 0.70710677, 0.0, 0.70710677]},
                {"name": "Body", "mesh": 0, "skin": 0}
            ],
            "skins": [{"joints": [0, 1], "inverseBindMatrices": 2}],
            "meshes": [{"name": "CC_Base_Body", "primitives": [{"attributes": {"POSITION": 0, "_CCIDX": 1}}]}],
            "buffers": [{"byteLength": bin.len()}],
            "bufferViews": [
                {"buffer": 0, "byteOffset": pos, "byteLength": 36},
                {"buffer": 0, "byteOffset": cc, "byteLength": 12},
                {"buffer": 0, "byteOffset": ibm, "byteLength": 128}
            ],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 1, "componentType": 5126, "count": 3, "type": "SCALAR"},
                {"bufferView": 2, "componentType": 5126, "count": 2, "type": "MAT4"}
            ]
        });
        write(&Glb { json, bin }).unwrap()
    }

    fn pack(dir: &std::path::Path) -> ShapePack {
        std::fs::write(dir.join("pack.bin"), []).unwrap();
        let json = serde_json::json!({"version": 1, "vertex_count": 2,
            "meshes": [{"name": "CC_Base_Body", "offset": 0, "count": 2}],
            "joints": ["Head", "Hip"], "sliders": []});
        std::fs::write(dir.join("pack.json"), serde_json::to_vec(&json).unwrap()).unwrap();
        ShapePack::load(dir).unwrap()
    }

    #[test]
    fn moves_mesh_joints_and_keeps_skin_consistent() {
        let dir = tempfile::tempdir().unwrap();
        let pack = pack(dir.path());
        // Hip down 0.1, Head down 0.15 (so the Hip->Head offset shrinks by 0.05);
        // vertex 1 (both seam copies) down 0.15.
        let delta = ShapeDelta {
            verts: vec![[0.0, -0.1, 0.0], [0.0, -0.15, 0.0]],
            joints: vec![[0.0, -0.15, 0.0], [0.0, -0.1, 0.0]],
        };
        let out = parse(&shape_glb(&tiny_glb(), &pack, &delta).unwrap()).unwrap();
        let t = |i: usize| out.json["nodes"][i]["translation"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap() as f32).collect::<Vec<_>>();
        assert!((t(0)[1] - 0.9).abs() < 1e-6, "{:?}", t(0));
        assert!((t(1)[1] - 0.65).abs() < 1e-6, "{:?}", t(1));
        let pos: Vec<[f32; 3]> = read_f32s(&out, 0).unwrap();
        assert!((pos[0][1] - 0.9).abs() < 1e-6 && (pos[1][1] - 1.55).abs() < 1e-6 && (pos[2][1] - 1.55).abs() < 1e-6, "{pos:?}");
        assert!((out.json["accessors"][0]["max"][1].as_f64().unwrap() - 1.55).abs() < 1e-6);

        // Bind renders the written mesh: world(joint) · IBM' is the same for both joints.
        let local: Vec<Mat4> = out.json["nodes"].as_array().unwrap().iter().map(node_local).collect();
        let world = [local[0], local[0] * local[1]];
        let ibm: Vec<[f32; 16]> = read_f32s(&out, 2).unwrap();
        let m: Vec<Mat4> = world.iter().zip(&ibm).map(|(w, i)| *w * Mat4::from_cols_array(i)).collect();
        assert!(m[0].abs_diff_eq(m[1], 1e-5) && m[0].abs_diff_eq(Mat4::IDENTITY, 1e-5), "{m:?}");
    }

    /// Unskinned mesh: a unit quad (vertices 0-3, two triangles) and a separate
    /// triangle (4-6), all facing +Z, with u16 indices and NORMAL.
    fn normals_glb() -> Vec<u8> {
        let mut bin = Vec::new();
        let pos: [[f32; 3]; 7] = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [5., 0., 0.], [6., 0., 0.], [5., 1., 0.]];
        for v in pos.iter().flatten().chain([[0f32, 0., 1.]; 7].iter().flatten()).chain((0..7).map(|i| i as f32).collect::<Vec<_>>().iter()) {
            bin.extend_from_slice(&v.to_le_bytes());
        }
        for i in [0u16, 1, 2, 0, 2, 3, 4, 5, 6] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        bin.extend_from_slice(&[0, 0]);
        let json = serde_json::json!({
            "asset": {"version": "2.0"},
            "nodes": [{"name": "Body", "mesh": 0}],
            "meshes": [{"name": "CC_Base_Body", "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1, "_CCIDX": 2}, "indices": 3}]}],
            "buffers": [{"byteLength": bin.len()}],
            "bufferViews": [
                {"buffer": 0, "byteOffset": 0, "byteLength": 84},
                {"buffer": 0, "byteOffset": 84, "byteLength": 84},
                {"buffer": 0, "byteOffset": 168, "byteLength": 28},
                {"buffer": 0, "byteOffset": 196, "byteLength": 18}
            ],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 7, "type": "VEC3"},
                {"bufferView": 1, "componentType": 5126, "count": 7, "type": "VEC3"},
                {"bufferView": 2, "componentType": 5126, "count": 7, "type": "SCALAR"},
                {"bufferView": 3, "componentType": 5123, "count": 9, "type": "SCALAR"}
            ]
        });
        write(&Glb { json, bin }).unwrap()
    }

    fn normals_pack(dir: &std::path::Path) -> ShapePack {
        std::fs::write(dir.join("pack.bin"), []).unwrap();
        let json = serde_json::json!({"version": 1, "vertex_count": 7,
            "meshes": [{"name": "CC_Base_Body", "offset": 0, "count": 7}], "joints": [], "sliders": []});
        std::fs::write(dir.join("pack.json"), serde_json::to_vec(&json).unwrap()).unwrap();
        ShapePack::load(dir).unwrap()
    }

    #[test]
    fn normals_follow_the_reshaped_surface() {
        let dir = tempfile::tempdir().unwrap();
        let pack = normals_pack(dir.path());
        let src = normals_glb();
        let normals_of = |glb: &[u8]| -> Vec<[f32; 3]> { read_f32s(&parse(glb).unwrap(), 1).unwrap() };

        let still = ShapeDelta { verts: vec![[0.0; 3]; 7], joints: vec![] };
        assert_eq!(normals_of(&shape_glb(&src, &pack, &still).unwrap()), normals_of(&src));

        // Lift vertex 2: the quad tilts, the separate triangle does not move.
        let mut verts = vec![[0.0; 3]; 7];
        verts[2] = [0.0, 0.0, 0.5];
        let out = shape_glb(&src, &pack, &ShapeDelta { verts, joints: vec![] }).unwrap();
        let n = normals_of(&out);
        let pos: Vec<[f32; 3]> = read_f32s(&parse(&out).unwrap(), 0).unwrap();
        let p = |i: usize| Vec3::from(pos[i]);
        let (f0, f1) = ((p(1) - p(0)).cross(p(2) - p(0)), (p(2) - p(0)).cross(p(3) - p(0)));
        // Authored +Z equals the flat bind's smooth normal, so it becomes the new one.
        for (v, want) in [(0, f0 + f1), (1, f0), (2, f0 + f1), (3, f1)] {
            assert!(Vec3::from(n[v]).abs_diff_eq(want.normalize(), 1e-6), "vertex {v}: {:?} vs {:?}", n[v], want.normalize());
        }
        assert_eq!(&n[4..], &[[0.0, 0.0, 1.0]; 3]);
    }

    /// Expression pack over `tiny_glb`'s 2 CC5 vertices: "Up" lifts vertex 1 by 0.1 (Y).
    fn expr_pack(dir: &std::path::Path) -> ExpressionPack {
        let mut bin = Vec::new();
        bin.extend_from_slice(&1u32.to_le_bytes());
        for x in [0.0f32, 0.1, 0.0] {
            bin.extend_from_slice(&x.to_le_bytes());
        }
        std::fs::write(dir.join("expressions.bin"), bin).unwrap();
        let json = serde_json::json!({"version": 1, "vertex_count": 2,
            "meshes": [{"name": "CC_Base_Body", "offset": 0, "count": 2}],
            "expressions": [{"name": "Up", "meshes": ["CC_Base_Body"], "verts": [0, 1]}]});
        std::fs::write(dir.join("expressions.json"), serde_json::to_vec(&json).unwrap()).unwrap();
        ExpressionPack::load(dir).unwrap()
    }

    #[test]
    fn bakes_expressions_as_morph_targets() {
        let dir = tempfile::tempdir().unwrap();
        let pack = expr_pack(dir.path());
        let (out, baked) = bake_morphs(&tiny_glb(), &pack, &["Up"]).unwrap();
        assert_eq!(baked[0].meshes, ["CC_Base_Body"]);
        let g = parse(&out).unwrap();
        let mesh = &g.json["meshes"][0];
        assert_eq!(mesh["extras"]["targetNames"], serde_json::json!(["Up"]));
        assert_eq!(mesh["weights"], serde_json::json!([0.0]));
        let acc = mesh["primitives"][0]["targets"][0]["POSITION"].as_u64().unwrap() as usize;
        // Both seam copies of vertex 1 move; the bind mesh does not.
        let d: Vec<[f32; 3]> = read_f32s(&g, acc).unwrap();
        assert_eq!(d, [[0.0, 0.0, 0.0], [0.0, 0.1, 0.0], [0.0, 0.1, 0.0]]);
        assert_eq!(read_f32s::<3>(&g, 0).unwrap(), read_f32s::<3>(&parse(&tiny_glb()).unwrap(), 0).unwrap());
        assert_eq!(g.json["buffers"][0]["byteLength"].as_u64().unwrap() as usize, g.bin.len());
        assert!(bake_morphs(&out, &pack, &["Up"]).unwrap_err().to_string().contains("already has morph targets"));
        assert!(bake_morphs(&tiny_glb(), &pack, &["Down"]).is_err());
    }

    #[test]
    fn rejects_mesh_without_ccidx() {
        let dir = tempfile::tempdir().unwrap();
        let pack = pack(dir.path());
        let mut g = parse(&tiny_glb()).unwrap();
        g.json["meshes"][0]["primitives"][0]["attributes"].as_object_mut().unwrap().remove("_CCIDX");
        let delta = ShapeDelta { verts: vec![[0.0; 3]; 2], joints: vec![[0.0; 3]; 2] };
        let err = shape_glb(&write(&g).unwrap(), &pack, &delta).unwrap_err().to_string();
        assert!(err.contains("_CCIDX"), "{err}");
    }
}
