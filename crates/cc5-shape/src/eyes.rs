//! Keep the two thin layers over each eye in place when the shape changes:
//! `CC_Base_EyeOcclusion` (shadow) and `CC_Base_TearLine`.
//!
//! CC5 fits them to the new face after a "Head Shape" slider; a captured slider has
//! them as they were before that, up to 26 mm from the eye, where they show as a dark
//! eye shape on the cheek. [`EyeFit`] fits them instead: they follow the eyelids and
//! stay in front of the eyeball. Taking the captured character to CC5's two neutral
//! heads this way lands 0.5 mm from CC5's own fit on average, 1.8 mm at most.

use anyhow::Result;

use crate::glb::bind_positions;
use crate::pack::{ShapeDelta, ShapePack};
use crate::subdiv::SubdivMap;

type P3 = [f32; 3];

/// The layers, and how far (m) each stays outside the eyeball: the least on CC5's neutral
/// heads. The tear line's inner edge is always a little inside.
const LAYERS: [(&str, f32); 2] = [("CC_Base_EyeOcclusion", 0.0002), ("CC_Base_TearLine", -0.0006)];

/// Sliders that are whole captured characters (CC5's neutrals): they have the layers right.
const WHOLE: &str = "Test/Avatars";

/// Skin further than this (m) from a layer never moves it.
const REACH: f32 = 0.025;

/// Vertices of the captured character: global index and bind position.
type Verts = Vec<(usize, P3)>;

/// What [`ShapePack::evaluate`] needs to put the eye layers on the eyes: where the
/// character's eyes, eyelids and layers are. Make one per character and keep it.
#[derive(Debug, Clone, Default)]
pub struct EyeFit {
    skin: Verts,
    eye: Verts,
    layers: [Verts; 2],
}

impl EyeFit {
    /// For the character GLB the sliders are applied to (the one given to `shape_glb`, or
    /// with `hd` to `shape_glb_hd`). Without eyes and layers in it, there is nothing to fit.
    pub fn new(glb: &[u8], pack: &ShapePack, hd: Option<&SubdivMap>) -> Result<Self> {
        let pos = match hd {
            Some(map) => map.base_positions(&bind_positions(glb, map.vertex_count, &|n| map.mesh_offset(n))?),
            None => bind_positions(glb, pack.vertex_count, &|n| pack.mesh_offset(n))?,
        };
        Ok(Self::from_positions(pack, &pos))
    }

    /// The same from bind positions, one per global vertex (`None`: not in the character).
    pub fn from_positions(pack: &ShapePack, pos: &[Option<P3>]) -> Self {
        let mesh = |name: &str| -> Verts {
            let Some(m) = pack.meshes.iter().find(|m| m.name == name) else { return vec![] };
            let (a, n) = (m.offset as usize, m.count as usize);
            (a..a + n).filter_map(|i| Some((i, (*pos.get(i)?)?))).collect()
        };
        let (mut skin, eye, layers) = (mesh("CC_Base_Body"), mesh("CC_Base_Eye"), LAYERS.map(|(l, _)| mesh(l)));
        let near = |p: &P3| layers.iter().flatten().any(|(_, q)| dist2(p, q) < REACH * REACH);
        skin.retain(|(_, p)| near(p));
        if skin.len() < 4 || eye.is_empty() {
            return Self::default();
        }
        Self { skin, eye, layers }
    }

    /// [`ShapePack::evaluate`], with the eye layers on the eyes.
    pub fn evaluate(&self, pack: &ShapePack, weights: &[f32]) -> ShapeDelta {
        let mut out = pack.evaluate(weights);
        if self.eye.is_empty() {
            return out;
        }
        let only = |keep: &dyn Fn(&str) -> bool| -> Option<Vec<P3>> {
            let mut w = pack.base_weights();
            let mut any = false;
            for (i, _) in pack.sliders.iter().enumerate().filter(|(_, s)| keep(&s.category)) {
                any |= weights[i] != w[i];
                w[i] = weights[i];
            }
            any.then(|| pack.evaluate(&w).verts)
        };
        // the fit starts from the whole character chosen; the layers' own sliders go on top
        let start = only(&|c| c == WHOLE);
        let own = only(&|c| LAYERS.iter().any(|(l, _)| c.strip_prefix("Actor Parts/").is_some_and(|c| c.starts_with(l))));
        let at = |v: &Option<Vec<P3>>, i: usize| v.as_ref().map_or([0.0; 3], |v| v[i]);

        let from = |v: &Verts| -> Vec<P3> { v.iter().map(|&(i, p)| add(p, at(&start, i))).collect() };
        let skin = from(&self.skin);
        let moved: Vec<P3> = self.skin.iter().map(|&(i, _)| sub(out.verts[i], at(&start, i))).collect();
        let eyes = [from(&self.eye), self.eye.iter().map(|&(i, p)| add(p, out.verts[i])).collect()].map(|e| Ball::both(&e));
        for (layer, (_, gap)) in self.layers.iter().zip(LAYERS) {
            for (&(i, _), p) in layer.iter().zip(from(layer)) {
                let mut q = add(p, follow(&skin, &moved, &p));
                let side = usize::from(p[0] <= 0.0);
                if let [Some(before), Some(after)] = [&eyes[0][side], &eyes[1][side]] {
                    // never asked to be further out than it started
                    q = after.keep_outside(q, gap.min(before.height(&p)));
                }
                out.verts[i] = add(add(at(&start, i), sub(q, p)), at(&own, i));
            }
        }
        out
    }
}

fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dist2(a: &P3, b: &P3) -> f32 {
    sub(*a, *b).iter().map(|x| x * x).sum()
}

/// How `p` moves when it follows the 4 nearest vertices of `surface`, which move by `moved`.
fn follow(surface: &[P3], moved: &[P3], p: &P3) -> P3 {
    let mut near = [(f32::MAX, 0usize); 4];
    for (i, s) in surface.iter().enumerate() {
        let d = dist2(s, p);
        if d < near[3].0 {
            near[3] = (d, i);
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
    }
    let (mut sum, mut total) = ([0.0; 3], 0.0);
    for (d, i) in near.into_iter().filter(|n| n.0 < f32::MAX) {
        // 0.3 mm keeps a point on a vertex from dividing by zero
        let w = (d.sqrt() + 0.0003).powi(-2);
        total += w;
        sum = add(sum, moved[i].map(|x| x * w));
    }
    sum.map(|x| if total > 0.0 { x / total } else { 0.0 })
}

/// An eyeball: its centre, and each vertex as a direction and distance from there.
struct Ball {
    centre: P3,
    rays: Vec<(P3, f32)>,
}

impl Ball {
    /// The left (x > 0) and right eyeball.
    fn both(eyes: &[P3]) -> [Option<Self>; 2] {
        [true, false].map(|left| Self::new(eyes.iter().filter(|p| (p[0] > 0.0) == left)))
    }

    fn new<'a>(verts: impl Iterator<Item = &'a P3> + Clone) -> Option<Self> {
        verts.clone().next()?;
        let end = |c: usize, f: fn(f32, f32) -> f32| verts.clone().map(|p| p[c]).reduce(f).unwrap();
        let (lo, hi) = ([0, 1, 2].map(|c| end(c, f32::min)), [0, 1].map(|c| end(c, f32::max)));
        // half the ball's width from its back: the cornea bulges at the front
        let centre = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, lo[2] + (hi[0] - lo[0]) / 2.0];
        Some(Self { centre, rays: verts.map(|p| ray(centre, p)).collect() })
    }

    /// The ball's radius towards `dir`: the largest of the 3 vertices nearest to it.
    fn radius(&self, dir: &P3) -> f32 {
        let mut near = [(f32::MIN, 0.0f32); 3];
        for (d, r) in &self.rays {
            let cos = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
            if cos > near[2].0 {
                near[2] = (cos, *r);
                near.sort_by(|a, b| b.0.total_cmp(&a.0));
            }
        }
        near.iter().map(|n| n.1).fold(0.0, f32::max)
    }

    /// How far outside the ball `p` is.
    fn height(&self, p: &P3) -> f32 {
        let (dir, r) = ray(self.centre, p);
        r - self.radius(&dir)
    }

    /// `p`, moved straight out to `gap` outside the ball if it is nearer.
    fn keep_outside(&self, p: P3, gap: f32) -> P3 {
        let (dir, r) = ray(self.centre, &p);
        let least = self.radius(&dir) + gap;
        if r < least { add(self.centre, dir.map(|x| x * least)) } else { p }
    }
}

fn ray(from: P3, to: &P3) -> (P3, f32) {
    let d = sub(*to, from);
    let r = d.iter().map(|x| x * x).sum::<f32>().sqrt().max(1e-9);
    (d.map(|x| x / r), r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    const MM: f32 = 0.001;

    /// One eye: 4 skin vertices, a ball of radius 10 mm, a shadow vertex 1 mm in front of it.
    /// "Head Shape" raises skin and ball 20 mm and leaves the shadow; "Open" moves the skin
    /// 5 mm back, "Occlusion Depth" the shadow 2 mm forward.
    fn scene(dir: &Path) -> (ShapePack, Vec<Option<P3>>) {
        let mut pos: Vec<P3> = [[25.0, 5.0, 11.0], [35.0, 5.0, 11.0], [25.0, -5.0, 11.0], [35.0, -5.0, 11.0]].into();
        pos.extend([[20.0, 0.0, 0.0], [40.0, 0.0, 0.0], [30.0, 10.0, 0.0], [30.0, -10.0, 0.0], [30.0, 0.0, -10.0], [30.0, 0.0, 10.0]]);
        pos.push([30.0, 0.0, 11.0]);
        let mut bin = Vec::new();
        let mut block = |moves: Vec<(u32, P3)>| {
            let at = bin.len();
            moves.iter().for_each(|m| bin.extend(m.0.to_le_bytes()));
            moves.iter().flat_map(|m| m.1).for_each(|x| bin.extend((x * MM).to_le_bytes()));
            serde_json::json!({"max": {"weight": 1.0, "verts": [at, moves.len()], "joints": [0, 0]}})
        };
        let head = block((0..10).map(|i| (i, [0.0, 20.0, 0.0])).collect());
        let open = block((0..4).map(|i| (i, [0.0, 0.0, -5.0])).collect());
        let depth = block(vec![(10, [0.0, 0.0, 2.0])]);
        std::fs::write(dir.join("pack.bin"), &bin).unwrap();
        let slider = |id: &str, cat: &str, states| serde_json::json!({"id": id, "name": id, "category": cat, "min": 0.0, "max": 1.0, "base": 0.0, "states": states});
        let json = serde_json::json!({"version": 1, "vertex_count": 11, "joints": [],
            "meshes": [{"name": "CC_Base_Body", "offset": 0, "count": 4}, {"name": "CC_Base_Eye", "offset": 4, "count": 6}, {"name": "CC_Base_EyeOcclusion", "offset": 10, "count": 1}],
            "sliders": [slider("Head Shape", "Actor/Head", head), slider("Open", "Actor/Head", open), slider("Occlusion Depth", "Actor Parts/CC_Base_EyeOcclusion", depth)]});
        std::fs::write(dir.join("pack.json"), serde_json::to_vec(&json).unwrap()).unwrap();
        (ShapePack::load(dir).unwrap(), pos.into_iter().map(|p| Some(p.map(|x| x * MM))).collect())
    }

    fn close(a: P3, b: P3) {
        assert!(dist2(&a, &b.map(|x| x * MM)).sqrt() < 1e-6, "{a:?} m, expected {b:?} mm");
    }

    #[test]
    fn layers_follow_the_lids_outside_the_eyeball() {
        let dir = tempfile::tempdir().unwrap();
        let (pack, pos) = scene(dir.path());
        let fit = EyeFit::from_positions(&pack, &pos);
        let shadow = |w: [f32; 3]| fit.evaluate(&pack, &w).verts[10];
        close(shadow([0.0; 3]), [0.0; 3]);
        assert_eq!(pack.evaluate(&[1.0, 0.0, 0.0]).verts[10], [0.0; 3], "the captured slider leaves it behind");
        close(shadow([1.0, 0.0, 0.0]), [0.0, 20.0, 0.0]);
        // lids sinking into the ball: it stops 0.2 mm in front
        close(shadow([0.0, 1.0, 0.0]), [0.0, 0.0, -0.8]);
        // its own sliders still work
        close(shadow([1.0, 0.0, 0.5]), [0.0, 20.0, 1.0]);
        // nothing else changes
        assert_eq!(fit.evaluate(&pack, &[1.0; 3]).verts[..10], pack.evaluate(&[1.0; 3]).verts[..10]);
    }

    #[test]
    fn a_character_without_eyes_gets_the_packs_values() {
        let dir = tempfile::tempdir().unwrap();
        let (pack, mut pos) = scene(dir.path());
        pos[4..].fill(None);
        assert_eq!(EyeFit::from_positions(&pack, &pos).evaluate(&pack, &[1.0; 3]), pack.evaluate(&[1.0; 3]));
    }
}
