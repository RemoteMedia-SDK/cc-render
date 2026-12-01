//! Render a scene package with a test card on its video screens (`video_screens`), as a call's
//! remote video would show, and save the view as a PNG:
//!
//!     screen_snapshot <avatar.glb> <arkit-map.json> <scene.json> <out.png>
//!
//! The view is the scene's `CC_CONDO_VIEW` camera, moved with `CC_AVATAR_CAMERA_POS` /
//! `CC_AVATAR_CAMERA_LOOK_AT` / `CC_AVATAR_CAMERA_FOV_DEG`; place the avatar with `AVATAR_START`.
//! `CC_SCREEN_SNAPSHOT_CARD=0` renders without the card (the display as authored).
use cc_render_plugin::cc_render::renderer::ScreenFrame;
use cc_render_plugin::cc_render::{CcRenderer, PhysicsConfig, Renderer, RendererConfig};
use std::{sync::Arc, time::{Duration, Instant}};

/// A 4:3 card (so the 16:9 crop shows): colour bars over a grey ramp, a white ring and an
/// orange marker in the top-left corner (shows the picture is upright and not mirrored).
fn test_card(width: u32, height: u32) -> ScreenFrame {
    const BARS: [[u8; 3]; 7] = [[192, 192, 192], [192, 192, 0], [0, 192, 192], [0, 192, 0],
        [192, 0, 192], [192, 0, 0], [0, 0, 192]];
    let mut rgba = Vec::with_capacity((width * height * 4) as usize);
    let (cx, cy, r) = (width as f32 / 2.0, height as f32 / 2.0, height as f32 * 0.3);
    for y in 0..height {
        for x in 0..width {
            let ring = ((x as f32 - cx).hypot(y as f32 - cy) - r).abs() < height as f32 * 0.02;
            let marker = x < width / 6 && y < height / 4 + height / 8 && y > height / 8;
            let rgb = if marker {
                [255, 120, 0]
            } else if ring {
                [255, 255, 255]
            } else if y < height * 2 / 3 {
                BARS[(x * 7 / width) as usize]
            } else {
                let v = (x * 255 / width) as u8;
                [v, v, v]
            };
            rgba.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
        }
    }
    ScreenFrame { width, height, rgba }
}

fn main() -> anyhow::Result<()> {
    let args: Vec<_> = std::env::args().collect();
    anyhow::ensure!(args.len() == 5, "avatar.glb arkit-map.json scene.json out.png");
    let card = std::env::var("CC_SCREEN_SNAPSHOT_CARD").map_or(true, |v| v != "0");
    let renderer = CcRenderer::spawn(RendererConfig {
        glb_path: args[1].clone().into(),
        arkit_map_path: args[2].clone().into(),
        scene_package_path: Some(args[3].clone().into()),
        width: 1280,
        height: 720,
        fps: 30,
        // Scene props (the desk chair) are physics bodies.
        physics: Some(PhysicsConfig::default()),
        ..Default::default()
    })?;
    let started = Instant::now();
    let mut frames = Vec::new();
    while !renderer.is_ready() {
        anyhow::ensure!(started.elapsed() < Duration::from_secs(600), "scene readiness timeout");
        renderer.drain_frames(&mut frames);
        frames.clear();
        std::thread::sleep(Duration::from_millis(10));
    }
    let frame = Arc::new(test_card(640, 480));
    let mut rendered = 0;
    let mut last = None;
    // Feed the card like a 30 fps call for a few seconds, so exposure and TAA settle.
    while rendered < 90 {
        anyhow::ensure!(started.elapsed() < Duration::from_secs(900), "render timeout");
        if card {
            renderer.screen_frame(frame.clone());
        }
        renderer.drain_frames(&mut frames);
        rendered += frames.len();
        last = frames.drain(..).last().or(last);
        std::thread::sleep(Duration::from_millis(33));
    }
    let last = last.unwrap();
    image::RgbaImage::from_raw(last.width, last.height, last.pixels)
        .ok_or_else(|| anyhow::anyhow!("frame size mismatch"))?
        .save(&args[4])?;
    println!("wrote {} ({}x{}, card={card})", args[4], last.width, last.height);
    renderer.shutdown()?;
    Ok(())
}
