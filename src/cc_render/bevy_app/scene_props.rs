//! Passive package props share the normal contact-grip and observation path.
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use crate::cc_render::{scene_package::ScenePackage, scene_props::SceneProp};
use super::physics::props::{Prop, PropRegistry};

pub(super) fn install(app: &mut App) { app.add_systems(Startup, spawn); }

fn spawn(mut commands: Commands, package: Res<ScenePackage>, assets: Res<AssetServer>,
    registry: Option<ResMut<PropRegistry>>) {
    if package.props.is_empty() { return; }
    let mut registry = registry.expect("package props require physics");
    for prop in &package.props {
        let entity = spawn_body(&mut commands, prop);
        // A prop that moves a baked environment node has no geometry of its own.
        if prop.moves_node.is_none() {
            commands.spawn((SceneRoot(assets.load(format!("scene://{}#Scene0", prop.geometry))),
                Transform::default())).set_parent(entity);
        }
        if prop.object.dynamic { registry.by_id.insert(prop.object.id.clone(), entity); }
    }
}

fn spawn_body(commands: &mut Commands, prop: &SceneProp) -> Entity {
    let o = &prop.object;
    let shape = |half: [f32; 3], cylinder| if cylinder {
        Collider::cylinder(half[1], half[0])
    } else { Collider::cuboid(half[0], half[1], half[2]) };
    let collider = if o.parts.is_empty() { shape(o.half_extents, false) } else {
        Collider::compound(o.parts.iter().map(|p|
            (Vec3::from(p.position), Quat::IDENTITY, shape(p.half_extents, p.cylinder))).collect())
    };
    let mut entity = commands.spawn((Name::new(o.id.clone()), o.transform(), Visibility::default(),
        collider, Friction::coefficient(0.6), Restitution::coefficient(0.),
        if o.dynamic { RigidBody::Dynamic } else { RigidBody::Fixed }));
    if let Some(mass) = prop.mass_kg {
        entity.insert((ColliderMassProperties::Mass(mass), Velocity::default(), Ccd::enabled(),
            Damping { linear_damping:0.1, angular_damping:0.1 },
            CollisionGroups::new(Group::GROUP_1, Group::ALL & !Group::GROUP_32),
            Prop { id:o.id.clone(), loading:false,
                grasp_local:o.local_keypoint("grasp")
                    .or_else(|| o.grasp.map(|p| Transform::from_translation(p.into())))
                    .map(|t| t.compute_matrix().to_cols_array_2d()) }));
    }
    entity.id()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn package() -> ScenePackage {
        ScenePackage::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenes/toronto_condo/scene-shower-caddy.json")).unwrap()
    }
    #[test]
    fn caddy_package_rejects_invalid_mass_identity_asset_and_liquid_owner() {
        let p = package();
        assert_eq!(p.props.iter().filter(|p| p.object.dynamic).count(),3);
        for mut bad in [p.clone(),p.clone(),p.clone(),p.clone()] .into_iter().enumerate() {
            match bad.0 {
                0 => bad.1.props[1].mass_kg = None,
                1 => bad.1.props[1].object.id = bad.1.props[0].object.id.clone(),
                2 => bad.1.props[1].geometry = "../outside.glb".into(),
                _ => bad.1.water_fixtures.last_mut().unwrap().container.as_mut().unwrap().prop = "missing".into(),
            }
            assert!(bad.1.validate().is_err());
        }
        let mut tampered = p.props[1].clone();
        tampered.sha256 = "0".repeat(64);
        assert!(tampered.verify_asset(p.geometry.parent().unwrap()).is_err());
    }
    fn settle_app() -> App {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, TransformPlugin, HierarchyPlugin));
        app.init_resource::<Assets<Mesh>>();
        app.init_resource::<SceneSpawner>();
        super::super::physics::install_backend(&mut app);
        app.insert_resource(TimestepMode::Interpolated { dt:1./60., time_scale:1., substeps:4 });
        app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(std::time::Duration::from_secs_f32(1./60.)));
        app
    }

    /// Resting contacts in the default Rapier backend settle a few millimetres deep, and the sink
    /// adds up layer by layer in a stack, independent of collider thickness, mass and CCD.
    /// Measured: the bottom body 1.6..2.9 mm, each layer above +2.1..4.4 mm (wide 0.55 kg boxes).
    const CONTACT_SINK_M: f32 = 0.005;
    #[test]
    fn resting_contacts_sink_a_bounded_amount_per_layer() {
        for (h, cylinder, mass, n) in [([0.095, 0.004, 0.021], false, 0.05, 3), ([0.095, 0.008, 0.021], false, 0.05, 3),
                                       ([0.135, 0.0075, 0.135], true, 0.55, 4), ([0.12, 0.0075, 0.12], false, 0.55, 4)] {
            let mut app = settle_app();
            app.world_mut().spawn((Transform::from_xyz(0., -0.05, 0.), Collider::cuboid(1., 0.05, 1.), RigidBody::Fixed));
            let shape = if cylinder { Collider::cylinder(h[1], h[0]) } else { Collider::cuboid(h[0], h[1], h[2]) };
            let bodies: Vec<_> = (0..n).map(|i| {
                let y = i as f32 * (2.*h[1] + 0.0005);
                (app.world_mut().spawn((Transform::from_xyz(0., y, 0.), RigidBody::Dynamic,
                    Collider::compound(vec![(Vec3::new(0., h[1], 0.), Quat::IDENTITY, shape.clone())]),
                    Friction::coefficient(0.6), Restitution::coefficient(0.), ColliderMassProperties::Mass(mass),
                    Velocity::default(), Ccd::enabled(), Damping { linear_damping:0.1, angular_damping:0.1 })).id(), y)
            }).collect();
            for _ in 0..300 { app.update(); }
            let mut below = 0.;
            for (layer, (e, y)) in bodies.iter().enumerate() {
                let sink = y - app.world().get::<Transform>(*e).unwrap().translation.y;
                assert!(sink > below - 1e-4 && sink - below < CONTACT_SINK_M, "layer {layer} of {h:?}: {sink} over {below}");
                below = sink;
            }
        }
    }

    /// Household props (scripts/condo/household_props.py) load through the normal package path
    /// and stay where they were authored: on shelves, drawer bins, worktops and on each other.
    /// Mechanism parts are fixed here (closed at rest); this is a resting check, not interaction.
    /// A prop may sink one measured contact compliance per loose prop beneath it (`rests_on`
    /// in smart-primitives.json); horizontal drift, tilt and residual speed are not relaxed.
    #[test]
    fn household_props_settle_where_authored() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scenes/toronto_condo");
        let primitives: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(
            root.join("interaction-authoring/household/smart-primitives.json")).unwrap()).unwrap();
        let rests_on = |id: &str| primitives["props"][id]["rests_on"].as_str().map(str::to_owned);
        for (name, loose) in [("scene-household.json", 64), ("scene-desk-call.json", 15)] {
            let p = ScenePackage::load(&root.join(name)).unwrap();
            let household: Vec<_> = p.props.iter().filter(|p| p.object.dynamic).collect();
            assert_eq!(household.len(), loose, "{name}");
            let stacked = |id: &str| {
                let (mut depth, mut at) = (0, rests_on(id));
                while let Some(support) = at.filter(|s| household.iter().any(|p| &p.object.id == s)) {
                    depth += 1;
                    at = rests_on(&support);
                }
                depth
            };
            let mut app = settle_app();
            let mut queue = bevy::ecs::world::CommandQueue::default();
            let mut commands = Commands::new(&mut queue, app.world());
            let fixed = |commands: &mut Commands, at: Vec3, yaw: f32, h: [f32; 3]| {
                commands.spawn((Transform::from_translation(at).with_rotation(Quat::from_rotation_y(yaw.to_radians())),
                    Collider::cuboid(h[0], h[1], h[2]), Friction::coefficient(0.6), RigidBody::Fixed));
            };
            for s in p.static_solids() { fixed(&mut commands, Vec3::from(s.position), s.yaw_deg, s.half_extents); }
            for m in &p.mechanisms {
                for part in &m.parts {
                    for c in &part.colliders {
                        fixed(&mut commands, Vec3::from(m.placement) + Vec3::from(part.position) + Vec3::from(c.position),
                            0., c.half_extents);
                    }
                }
            }
            for prop in p.props.iter().filter(|p| !p.object.dynamic) { spawn_body(&mut commands, prop); }
            let entities: Vec<_> = household.iter().map(|p| spawn_body(&mut commands, p)).collect();
            queue.apply(app.world_mut());
            for _ in 0..300 { app.update(); }
            let moved: Vec<_> = household.iter().zip(&entities).filter_map(|(prop, e)| {
                assert!(rests_on(&prop.object.id).is_some(), "{}: no rests_on", prop.object.id);
                let (t, home) = (app.world().get::<Transform>(*e).unwrap(), prop.object.transform());
                let d = t.translation - home.translation;
                let (sideways, sink) = (Vec2::new(d.x, d.z).length(), -d.y);
                let allowed = 0.006 + CONTACT_SINK_M * stacked(&prop.object.id) as f32;
                let tilt = t.rotation.angle_between(home.rotation);
                let speed = app.world().get::<Velocity>(*e).unwrap().linvel.length();
                (sideways >= 0.006 || !(-0.002..allowed).contains(&sink) || tilt >= 0.05 || speed >= 0.01).then(||
                    format!("{} sideways {:.1} mm sink {:.1}/{:.1} mm tilt {tilt:.3} speed {speed:.3}",
                        prop.object.id, sideways*1e3, sink*1e3, allowed*1e3))
            }).collect();
            assert!(moved.is_empty(), "{name}: {moved:#?}");
        }
    }

    #[test]
    fn caddy_bottles_settle_on_actual_shelf_and_remain_free_bodies() {
        let p = package();
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, TransformPlugin, HierarchyPlugin));
        app.init_resource::<Assets<Mesh>>();
        app.init_resource::<SceneSpawner>();
        super::super::physics::install_backend(&mut app);
        app.insert_resource(TimestepMode::Interpolated { dt:1./60., time_scale:1., substeps:4 });
        app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(std::time::Duration::from_secs_f32(1./60.)));
        let mut queue = bevy::ecs::world::CommandQueue::default();
        let mut commands = Commands::new(&mut queue,app.world());
        let entities:Vec<_> = p.props.iter().map(|p| spawn_body(&mut commands,p)).collect();
        queue.apply(app.world_mut());
        // Diagnostic free fall from 4cm above the shelf, not avatar animation.
        for e in &entities[1..] { app.world_mut().get_mut::<Transform>(*e).unwrap().translation.y += 0.04; }
        for _ in 0..600 { app.update(); }
        for (prop,e) in p.props.iter().zip(&entities).skip(1) {
            let t = app.world().get::<Transform>(*e).unwrap();
            assert!(t.translation.distance(Vec3::from(prop.object.position)) < 0.006, "{} {:?}",prop.object.id,t.translation);
            assert!(t.rotation.angle_between(Quat::IDENTITY) < 0.03);
            assert!(app.world().get::<Velocity>(*e).unwrap().linvel.length() < 0.01);
            assert!(app.world().get::<ImpulseJoint>(*e).is_none());
            assert_eq!(*app.world().get::<RigidBody>(*e).unwrap(),RigidBody::Dynamic);
        }
    }
}
