//! Game control mode for interaction-kit (plan T2): a window that plays the ikit runtime.
//!
//!     python -m ikit.play --env <env> --port 7787      (in interaction-kit, first)
//!     cargo run --release --example ikit_play -- 127.0.0.1:7787
//!
//! The runtime sends one `scene` line (the avatar GLB and its SOMA77 binding, the environment's
//! render layers and which of their nodes move), then a pose line per frame at 30 Hz: SOMA77
//! local quaternions, the root position, a world transform per moving part (rest -> now) and a
//! hint. This window draws it and sends the controls back:
//!
//!     WASD        walk (camera-relative)          Shift   walk slowly
//!     E           interact with what the hint names
//!     F           put down what she holds
//!     Q / R held  with E or F: use the left / right hand
//!     mouse drag (right button) or arrow keys: orbit the camera; wheel: zoom
//!
//! Unattended check: IKIT_PLAY_SHOTS="4,10,18" saves shot_<s>.png at those seconds (into
//! IKIT_PLAY_SHOT_DIR, default the working directory) and exits after the last;
//! IKIT_PLAY_PRESS="3:e,9:w+,11:w-" presses keys at those seconds (e, f, or w held +/released -).
//!
//! Self-contained: it loads the GLBs with plain Bevy and binds the SOMA skin with the same
//! calibration file (`soma-skin.json`) and math as the renderer's native SOMA path.

use bevy::asset::io::{file::FileAssetReader, AssetSourceBuilder, AssetSourceId};
use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::math::Affine3A;
use bevy::prelude::*;
use bevy::render::view::screenshot::{save_to_disk, Screenshot};
use bevy::scene::SceneInstanceReady;
use serde::Deserialize;
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::{mpsc, Mutex};

// ---- protocol -------------------------------------------------------------------------------

#[derive(Deserialize)]
struct SceneMsg {
    avatar_glb: String,
    soma_bind: String,
    layers: Vec<LayerMsg>,
    view: Option<ViewMsg>,
    bounds: Option<BoundsMsg>,
}

#[derive(Deserialize, Clone, Copy)]
struct BoundsMsg {
    lo: [f32; 2],
    hi: [f32; 2],
}

#[derive(Deserialize, Clone)]
struct LayerMsg {
    glb: String,
    origin: [f32; 3],
    skip: Vec<String>,
    mover: Option<String>,
    nodes: HashMap<String, String>,
}

#[derive(Deserialize)]
struct ViewMsg {
    eye: [f32; 3],
    target: [f32; 3],
}

#[derive(Deserialize, Default)]
struct FrameMsg {
    #[serde(default)]
    soma77: Vec<[f32; 4]>,
    root_pos: [f32; 3],
    #[serde(default)]
    scene: SceneState,
    #[serde(default)]
    hint: String,
    #[serde(default)]
    phase: String,
}

#[derive(Deserialize, Default)]
struct SceneState {
    #[serde(default)]
    movers: HashMap<String, Vec<f32>>,
}

// ---- SOMA skin (the renderer's soma.rs, standalone) ------------------------------------------

#[derive(Deserialize)]
struct SkinDoc {
    parents: Vec<i32>,
    bones: Vec<SkinBone>,
}

#[derive(Deserialize, Clone)]
struct SkinBone {
    name: String,
    source: usize,
    ancestor: i32,
    inter: [f32; 4],
    rest: [f32; 4],
}

struct Skin {
    parents: Vec<i32>,
    bones: Vec<(Entity, SkinBone)>,
    pelvis: Entity,
}

impl Skin {
    fn apply(&self, local: &[[f32; 4]], transforms: &mut Query<&mut Transform>) {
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
            if let Ok(mut t) = transforms.get_mut(*entity) {
                t.rotation = ((parent * Quat::from_array(bone.inter)).inverse() * world).normalize();
            }
        }
    }
}

// ---- resources and components ------------------------------------------------------------------

#[derive(Resource)]
struct Link {
    rx: Mutex<mpsc::Receiver<FrameMsg>>,
    tx: Mutex<TcpStream>,
}

#[derive(Resource)]
struct Setup {
    soma_bind: PathBuf,
    layers: Vec<LayerMsg>,
}

#[derive(Component)]
struct Avatar;

#[derive(Component)]
struct Layer(usize);

/// A moving node: its iid, its rest world transform and its parent's (fixed) world transform.
struct Mover {
    entity: Entity,
    iid: String,
    rest: Affine3A,
    parent: Affine3A,
}

#[derive(Resource, Default)]
struct World {
    seen: std::collections::HashSet<String>,
    skin: Option<Skin>,
    pelvis_parent: Affine3A,
    movers: Vec<Mover>,
    root: Vec3,
    hint: String,
    phase: String,
    frames: u64,
}

#[derive(Resource)]
struct Cam {
    yaw: f32,
    pitch: f32,
    dist: f32,
    target: Vec3,
    bounds: Option<BoundsMsg>,
}

#[derive(Resource, Default)]
struct Sent {
    last: String,
}

#[derive(Component)]
struct HintText;

/// Scripted shots and key presses (seconds since the first frame arrived).
#[derive(Resource, Default)]
struct Script {
    shots: Vec<f32>,
    dir: PathBuf,
    press: Vec<(f32, String)>,
    start: Option<f32>,
    walking: bool,
    exit_in: Option<u32>,
    frame_ms: Vec<f32>,
}

// ---- main ----------------------------------------------------------------------------------------

fn main() -> anyhow::Result<()> {
    let addr = std::env::args().nth(1).unwrap_or_else(|| "127.0.0.1:7787".into());
    let stream = loop {
        match TcpStream::connect(&addr) {
            Ok(s) => break s,
            Err(_) => {
                eprintln!("ikit_play: waiting for the runtime on {addr} (python -m ikit.play --env <env>)");
                std::thread::sleep(std::time::Duration::from_secs(1));
            }
        }
    };
    stream.set_nodelay(true)?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    reader.read_line(&mut line)?;
    let scene: SceneMsg = serde_json::from_str(&line)?;

    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let mut line = String::new();
        loop {
            line.clear();
            match reader.read_line(&mut line) {
                Ok(0) | Err(_) => return,
                Ok(_) => match serde_json::from_str::<FrameMsg>(&line) {
                    Ok(f) => {
                        if tx.send(f).is_err() {
                            return;
                        }
                    }
                    Err(e) => eprintln!("ikit_play: bad frame: {e}"),
                },
            }
        }
    });

    // One asset source per directory holding a GLB: paths arrive at run time.
    let mut sources: HashMap<PathBuf, &'static str> = HashMap::new();
    let mut asset = |p: &str| -> String {
        let path = Path::new(p);
        let dir = path.parent().unwrap_or(Path::new(".")).to_path_buf();
        let n = sources.len();
        let name = *sources.entry(dir).or_insert_with(|| Box::leak(format!("d{n}").into_boxed_str()));
        format!("{name}://{}", path.file_name().unwrap().to_string_lossy())
    };
    let avatar = asset(&scene.avatar_glb);
    let layers: Vec<String> = scene.layers.iter().map(|l| asset(&l.glb)).collect();

    let mut app = App::new();
    for (dir, name) in &sources {
        let dir = dir.clone();
        app.register_asset_source(
            AssetSourceId::from(*name),
            AssetSourceBuilder::default().with_reader(move || Box::new(FileAssetReader::new(dir.clone()))),
        );
    }
    let (eye, target) = scene
        .view
        .as_ref()
        .map(|v| (Vec3::from(v.eye), Vec3::from(v.target)))
        .unwrap_or((Vec3::new(0., 2.0, 3.0), Vec3::new(0., 0.9, 0.)));
    let off = eye - target;
    let cam = Cam {
        yaw: off.x.atan2(off.z),
        pitch: (off.y / off.length()).asin().clamp(0.05, 1.2),
        dist: off.length().clamp(1.5, 3.0),
        target,
        bounds: scene.bounds,
    };
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "ikit play".into(),
            resolution: (1280., 720.).into(),
            present_mode: bevy::window::PresentMode::AutoVsync,
            ..default()
        }),
        ..default()
    }))
    .insert_resource(Link { rx: Mutex::new(rx), tx: Mutex::new(stream) })
    .insert_resource(Setup { soma_bind: scene.soma_bind.into(), layers: scene.layers.clone() })
    .insert_resource(World::default())
    .insert_resource(cam)
    .insert_resource(Sent::default())
    .insert_resource(Script {
        shots: std::env::var("IKIT_PLAY_SHOTS").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).unwrap_or_default(),
        dir: std::env::var("IKIT_PLAY_SHOT_DIR").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(".")),
        press: std::env::var("IKIT_PLAY_PRESS").ok().map(|v| v.split(',').filter_map(|x| {
            let (t, k) = x.split_once(':')?;
            Some((t.trim().parse().ok()?, k.trim().to_string()))
        }).collect()).unwrap_or_default(),
        ..default()
    })
    .insert_resource(AmbientLight { color: Color::WHITE, brightness: 600.0 })
    .add_systems(Startup, move |mut commands: Commands, assets: Res<AssetServer>| {
        commands
            .spawn((SceneRoot(assets.load(GltfAssetLabel::Scene(0).from_asset(avatar.clone()))), Avatar))
            .observe(bind_avatar);
        for (k, path) in layers.iter().enumerate() {
            commands
                .spawn((
                    SceneRoot(assets.load(GltfAssetLabel::Scene(0).from_asset(path.clone()))),
                    Transform::default(),
                    Layer(k),
                ))
                .observe(bind_layer);
        }
        commands.spawn((Camera3d::default(), Transform::from_translation(eye).looking_at(target, Vec3::Y)));
        commands.spawn((
            DirectionalLight { illuminance: 6000.0, shadows_enabled: true, ..default() },
            Transform::from_xyz(2.0, 6.0, 3.0).looking_at(Vec3::ZERO, Vec3::Y),
        ));
        commands.spawn((
            Text::new(""),
            TextFont { font_size: 20.0, ..default() },
            Node { position_type: PositionType::Absolute, left: Val::Px(14.0), top: Val::Px(10.0), ..default() },
            HintText,
        ));
    })
    .add_systems(Update, (place_layers, receive, controls, script, camera, hud).chain())
    .run();
    Ok(())
}

// ---- binding -------------------------------------------------------------------------------------

/// The world transform of `e` from the local transforms up its parent chain (valid before
/// transform propagation has run for a freshly spawned scene).
fn world_of(e: Entity, q: &Query<(&Transform, Option<&Parent>)>) -> Affine3A {
    let mut m = Affine3A::IDENTITY;
    let mut cur = Some(e);
    while let Some(c) = cur {
        let Ok((t, p)) = q.get(c) else { break };
        m = t.compute_affine() * m;
        cur = p.map(|p| p.get());
    }
    m
}

fn bind_avatar(
    trigger: Trigger<SceneInstanceReady>,
    mut commands: Commands,
    meshes: Query<(), With<Mesh3d>>,
    children: Query<&Children>,
    names: Query<&Name>,
    chain: Query<(&Transform, Option<&Parent>)>,
    parents: Query<&Parent>,
    setup: Res<Setup>,
    mut world: ResMut<World>,
) {
    let mut by_name: HashMap<String, Entity> = HashMap::new();
    for e in children.iter_descendants(trigger.entity()) {
        // Skinned meshes keep their bind-pose bounds at the origin: never cull her.
        if meshes.contains(e) {
            commands.entity(e).insert(bevy::render::view::NoFrustumCulling);
        }
        if let Ok(n) = names.get(e) {
            by_name.entry(n.as_str().to_string()).or_insert(e);
        }
    }
    let doc: SkinDoc = match std::fs::read(&setup.soma_bind).map_err(anyhow::Error::from).and_then(|b| Ok(serde_json::from_slice(&b)?)) {
        Ok(d) => d,
        Err(e) => {
            error!("SOMA binding {:?}: {e}", setup.soma_bind);
            return;
        }
    };
    let mut bones = Vec::new();
    let mut pelvis = None;
    for b in doc.bones {
        let Some(&e) = by_name.get(&b.name) else {
            error!("avatar has no bone {}", b.name);
            return;
        };
        if b.source == 0 {
            pelvis = Some(e);
        }
        bones.push((e, b));
    }
    let Some(pelvis) = pelvis else { return };
    world.pelvis_parent = parents.get(pelvis).map(|p| world_of(p.get(), &chain)).unwrap_or(Affine3A::IDENTITY);
    world.skin = Some(Skin { parents: doc.parents, bones, pelvis });
    info!("avatar bound: {} SOMA bones", world.skin.as_ref().unwrap().bones.len());
}

fn bind_layer(
    trigger: Trigger<SceneInstanceReady>,
    layer: Query<&Layer>,
    children: Query<&Children>,
    names: Query<&Name>,
    chain: Query<(&Transform, Option<&Parent>)>,
    parents: Query<&Parent>,
    setup: Res<Setup>,
    mut world: ResMut<World>,
    mut vis: Query<&mut Visibility>,
) {
    let root = trigger.entity();
    let Ok(Layer(k)) = layer.get(root) else { return };
    let spec = &setup.layers[*k];
    let origin = Affine3A::from_translation(Vec3::from(spec.origin));
    let mut taken: Vec<Entity> = Vec::new();
    for e in children.iter_descendants(root) {
        let Ok(n) = names.get(e) else { continue };
        if spec.skip.iter().any(|s| s == n.as_str()) {
            if let Ok(mut v) = vis.get_mut(e) {
                *v = Visibility::Hidden;
            }
            continue;
        }
        if let Some(iid) = spec.nodes.get(n.as_str()) {
            // Skip nodes under one already moving (they ride along).
            let mut up = parents.get(e).ok().map(|p| p.get());
            let mut inside = false;
            while let Some(u) = up {
                if taken.contains(&u) {
                    inside = true;
                    break;
                }
                up = parents.get(u).ok().map(|p| p.get());
            }
            if inside {
                continue;
            }
            taken.push(e);
            let parent = parents.get(e).map(|p| origin * world_of(p.get(), &chain)).unwrap_or(origin);
            world.movers.push(Mover { entity: e, iid: iid.clone(), rest: origin * world_of(e, &chain), parent });
        }
    }
    if let Some(iid) = &spec.mover {
        world.movers.push(Mover { entity: root, iid: iid.clone(), rest: origin, parent: Affine3A::IDENTITY });
    }
    info!("layer {k}: {} moving nodes bound (of {} named)", taken.len(), spec.nodes.len());
}

fn place_layers(setup: Res<Setup>, mut q: Query<(&Layer, &mut Transform), Added<Layer>>) {
    for (Layer(k), mut t) in &mut q {
        t.translation = Vec3::from(setup.layers[*k].origin);
    }
}

// ---- per frame -----------------------------------------------------------------------------------

fn receive(link: Res<Link>, mut world: ResMut<World>, mut transforms: Query<&mut Transform>) {
    let rx = link.rx.lock().unwrap();
    let mut latest = None;
    while let Ok(f) = rx.try_recv() {
        latest = Some(f);
        world.frames += 1;
    }
    let Some(f) = latest else { return };
    world.root = Vec3::from(f.root_pos);
    world.hint = f.hint;
    world.phase = f.phase;
    if let Some(skin) = &world.skin {
        if f.soma77.len() == 77 {
            skin.apply(&f.soma77, &mut transforms);
            let local = world.pelvis_parent.inverse().transform_point3(world.root);
            if let Ok(mut t) = transforms.get_mut(skin.pelvis) {
                t.translation = local;
            }
        }
    }
    let mut first = Vec::new();
    for m in &world.movers {
        if f.scene.movers.contains_key(&m.iid) && !world.seen.contains(&m.iid) {
            first.push(m.iid.clone());
        }
        let delta = match f.scene.movers.get(&m.iid) {
            Some(v) if v.len() == 16 => {
                let r = Mat3::from_cols(Vec3::new(v[0], v[4], v[8]), Vec3::new(v[1], v[5], v[9]), Vec3::new(v[2], v[6], v[10]));
                Affine3A::from_mat3_translation(r, Vec3::new(v[3], v[7], v[11]))
            }
            _ => Affine3A::IDENTITY,
        };
        let local = m.parent.inverse() * delta * m.rest;
        if first.contains(&m.iid) {
            info!("{} moves: rest at {:?} -> now {:?}", m.iid, m.rest.translation, (delta * m.rest).translation);
        }
        if let Ok(mut t) = transforms.get_mut(m.entity) {
            *t = Transform::from_matrix(Mat4::from(local));
        }
    }
    world.seen.extend(first);
}

fn controls(keys: Res<ButtonInput<KeyCode>>, cam: Res<Cam>, link: Res<Link>, mut sent: ResMut<Sent>) {
    let hand = if keys.pressed(KeyCode::KeyQ) {
        "\"left\""
    } else if keys.pressed(KeyCode::KeyR) {
        "\"right\""
    } else {
        "null"
    };
    let fwd = Vec3::new(-cam.yaw.sin(), 0.0, -cam.yaw.cos());
    let right = Vec3::new(-fwd.z, 0.0, fwd.x);
    let mut mv = Vec3::ZERO;
    if keys.pressed(KeyCode::KeyW) {
        mv += fwd;
    }
    if keys.pressed(KeyCode::KeyS) {
        mv -= fwd;
    }
    if keys.pressed(KeyCode::KeyD) {
        mv += right;
    }
    if keys.pressed(KeyCode::KeyA) {
        mv -= right;
    }
    let mv = mv.normalize_or_zero();
    let slow = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
    let mut out = Vec::new();
    let held = format!("{{\"move\":[{:.3},{:.3}],\"slow\":{slow}}}", mv.x, mv.z);
    if held != sent.last {
        sent.last = held.clone();
        out.push(held);
    }
    if keys.just_pressed(KeyCode::KeyE) {
        out.push(format!("{{\"interact\":true,\"hand\":{hand}}}"));
    }
    if keys.just_pressed(KeyCode::KeyF) {
        out.push(format!("{{\"place\":true,\"hand\":{hand}}}"));
    }
    if !out.is_empty() {
        let mut s = link.tx.lock().unwrap();
        for m in out {
            let _ = s.write_all(m.as_bytes()).and_then(|_| s.write_all(b"\n"));
        }
    }
}

fn script(
    mut commands: Commands,
    time: Res<Time>,
    world: Res<World>,
    link: Res<Link>,
    mut sc: ResMut<Script>,
    mut exit: EventWriter<AppExit>,
) {
    if world.frames == 0 || (sc.shots.is_empty() && sc.press.is_empty() && sc.exit_in.is_none() && !sc.walking) {
        return;
    }
    let now = time.elapsed_secs();
    let start = *sc.start.get_or_insert(now);
    if now > start + 1.0 {
        sc.frame_ms.push(time.delta_secs() * 1000.0); // after the first second (asset uploads)
    }
    let t = now - start;
    let mut out = Vec::new();
    while sc.press.first().is_some_and(|(at, _)| *at <= t) {
        let (_, k) = sc.press.remove(0);
        match k.as_str() {
            "e" => out.push("{\"interact\":true,\"hand\":null}".to_string()),
            "f" => out.push("{\"place\":true,\"hand\":null}".to_string()),
            "w+" => sc.walking = true,
            "w-" => {
                sc.walking = false;
                out.push("{\"move\":[0,0],\"slow\":false}".to_string());
            }
            _ => {}
        }
    }
    if sc.walking {
        // Walk toward the camera's forward direction is the player's job; scripted walks go -z.
        out.push("{\"move\":[0.0,-1.0],\"slow\":false}".to_string());
    }
    if !out.is_empty() {
        let mut s = link.tx.lock().unwrap();
        for m in out {
            let _ = s.write_all(m.as_bytes()).and_then(|_| s.write_all(b"
"));
        }
    }
    if sc.shots.first().is_some_and(|at| *at <= t) {
        let at = sc.shots.remove(0);
        let path = sc.dir.join(format!("shot_{at:.0}.png"));
        commands.spawn(Screenshot::primary_window()).observe(save_to_disk(path));
        if sc.shots.is_empty() {
            sc.exit_in = Some(30); // frames: let the last screenshot be written
        }
    }
    if let Some(n) = sc.exit_in.as_mut() {
        *n = n.saturating_sub(1);
        if *n == 0 {
            let mut v = sc.frame_ms.clone();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            if !v.is_empty() {
                let at = |q: f32| v[((v.len() - 1) as f32 * q) as usize];
                info!("frame interval ms: p50 {:.1} p95 {:.1} max {:.1} over {} frames", at(0.5), at(0.95), v[v.len() - 1], v.len());
            }
            exit.send(AppExit::Success);
        }
    }
}

fn camera(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    mut motion: EventReader<MouseMotion>,
    mut wheel: EventReader<MouseWheel>,
    world: Res<World>,
    mut cam: ResMut<Cam>,
    mut q: Query<&mut Transform, With<Camera3d>>,
) {
    let dt = time.delta_secs();
    for m in motion.read() {
        if buttons.pressed(MouseButton::Right) {
            cam.yaw -= m.delta.x * 0.005;
            cam.pitch = (cam.pitch + m.delta.y * 0.004).clamp(0.05, 1.3);
        }
    }
    for w in wheel.read() {
        cam.dist = (cam.dist * (1.0 - w.y * 0.1)).clamp(1.0, 8.0);
    }
    if keys.pressed(KeyCode::ArrowLeft) {
        cam.yaw += 1.8 * dt;
    }
    if keys.pressed(KeyCode::ArrowRight) {
        cam.yaw -= 1.8 * dt;
    }
    if keys.pressed(KeyCode::ArrowUp) {
        cam.pitch = (cam.pitch + 1.0 * dt).min(1.3);
    }
    if keys.pressed(KeyCode::ArrowDown) {
        cam.pitch = (cam.pitch - 1.0 * dt).max(0.05);
    }
    if world.frames > 0 {
        let goal = Vec3::new(world.root.x, 1.1, world.root.z);
        let k = 1.0 - (-dt * 6.0).exp();
        cam.target = cam.target.lerp(goal, k);
    }
    let dir = Vec3::new(cam.pitch.cos() * cam.yaw.sin(), cam.pitch.sin(), cam.pitch.cos() * cam.yaw.cos());
    // Indoors: pull the camera in along its line to the target until it is inside the floor bounds.
    let mut dist = cam.dist;
    if let Some(b) = cam.bounds {
        let inside = |p: Vec3| p.x > b.lo[0] + 0.15 && p.x < b.hi[0] - 0.15 && p.z > b.lo[1] + 0.15 && p.z < b.hi[1] - 0.15;
        while inside(cam.target) && dist > 0.6 && !inside(cam.target + dir * dist) {
            dist -= 0.05;
        }
    }
    if let Ok(mut t) = q.get_single_mut() {
        *t = Transform::from_translation(cam.target + dir * dist).looking_at(cam.target, Vec3::Y);
    }
}

fn hud(world: Res<World>, mut q: Query<&mut Text, With<HintText>>) {
    if let Ok(mut t) = q.get_single_mut() {
        let status = if world.frames == 0 { "connecting..." } else { world.phase.as_str() };
        t.0 = format!("{status}\n{}\nWASD walk  Shift slow  E interact  F put down  Q/R+E hand  RMB orbit", world.hint);
    }
}
