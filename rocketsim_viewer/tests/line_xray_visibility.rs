//! GPU regression: translucent effect lines must not hide retained X-ray items.
//!
//! The viewer draws trails and effects with [`LinesGl`] after the retained
//! transparent layer. It draws X-ray items last, in two depth passes. A
//! translucent effect line must not change the depth buffer. If it does, an
//! X-ray item behind it is reported as hidden and loses full visibility.
//!
//! This fixture renders the viewer order with a surfaceless EGL context:
//! debug opaque, debug transparent, effect lines, then debug X-ray overlay.
//! It checks these cases:
//!
//! - An effect line over an X-ray line leaves the X-ray line fully visible.
//! - The effect line still renders where no X-ray line covers it.
//! - An opaque debug mesh still hides the effect line.
//! - The draw restores the default depth write mask.
//!
//! Run on Linux with a surfaceless EGL driver:
//!
//! ```sh
//! cargo test --locked -p rocketsim_viewer --features debug-bench \
//!   --test line_xray_visibility
//! ```
//!
//! Set `ROCKETSIM_XRAY_CAPTURE_DIR` to save the frames as PNG files. Use an
//! explicit artifact directory under your build output directory.
#![cfg(all(target_os = "linux", feature = "debug-bench"))]

#[path = "../src/test_support/egl.rs"]
mod egl;

use std::{
    fs::File,
    io::BufWriter,
    path::{Path, PathBuf},
    sync::Arc,
};

use egl::Egl;
use glam::{Mat4, Vec3, Vec3A};
use glow::HasContext;
use rocketsim_viewer::{
    geometry::lines::{Color as LineColor, Segment},
    render::{debug::DebugGl, lines::LinesGl, view::view_proj},
};
use rocketsim_vis::debug::{
    Anchor, Color, DebugItem, DebugRenderer, DebugScene, DepthMode, DrawList, GroupOptions,
    Lifetime, MeshInstanceItem, MeshResource, PolylineItem, Width,
};

const W: u32 = 640;
const H: u32 = 360;

/// Build the retained scene. The renderer may drop after the snapshot.
fn xray_scene(
    mesh: Option<MeshResource>,
    items: Vec<DebugItem>,
) -> Result<Arc<DebugScene>, String> {
    let renderer = DebugRenderer::new_detached();
    if let Some(mesh) = mesh {
        renderer.insert_mesh(mesh).map_err(|e| e.to_string())?;
    }
    renderer
        .replace_group(
            "xray",
            DrawList { items },
            GroupOptions {
                anchor: Anchor::World,
                lifetime: Lifetime::Persistent,
                ..Default::default()
            },
        )
        .map_err(|e| e.to_string())?;
    Ok(renderer.snapshot())
}

/// A retained X-ray line that stays at the camera row.
fn xray_line() -> DebugItem {
    DebugItem::Polyline(PolylineItem {
        points: vec![[-500.0, 200.0, 300.0], [500.0, 200.0, 300.0]],
        color: Color::rgb(0.0, 1.0, 0.0),
        width: Width::Pixels(6.0),
        depth: DepthMode::Xray,
        closed: false,
    })
}

/// An opaque red plane at `y = 0`, in front of the effect line.
fn solid_plane() -> MeshResource {
    let positions = vec![
        [-150.0, 0.0, 200.0],
        [150.0, 0.0, 200.0],
        [150.0, 0.0, 400.0],
        [-150.0, 0.0, 400.0],
    ];
    MeshResource::new(
        "blocker",
        positions,
        vec![Color::rgb(1.0, 0.0, 0.0); 4],
        None,
        None,
        vec![0, 2, 1, 0, 3, 2],
    )
    .expect("valid blocker mesh")
}

/// A translucent white effect line at `y = 100`, from `x = -300` to `x = 300`.
fn effect_line() -> Segment {
    Segment::flat(
        Vec3A::new(-300.0, 100.0, 300.0),
        Vec3A::new(300.0, 100.0, 300.0),
        LineColor::new(1.0, 1.0, 1.0, 0.5),
        60.0,
    )
}

fn eye() -> Vec3 {
    Vec3::new(0.0, -1000.0, 300.0)
}

fn view_proj_matrices() -> (Mat4, Mat4) {
    view_proj(eye(), Vec3::new(0.0, 0.0, 300.0), 90.0, W as f32 / H as f32)
}

/// Floor of the projected world point, as a pixel index.
fn pixel_of(mvp: &Mat4, point: Vec3) -> (usize, usize) {
    let clip = *mvp * point.extend(1.0);
    let ndc = clip.truncate() / clip.w;
    (
        (((ndc.x * 0.5 + 0.5) * W as f32).floor() as i32).clamp(0, W as i32 - 1) as usize,
        (((ndc.y * 0.5 + 0.5) * H as f32).floor() as i32).clamp(0, H as i32 - 1) as usize,
    )
}

fn pixel(rgba: &[u8], point: Vec3, mvp: &Mat4) -> [u8; 4] {
    let (x, y) = pixel_of(mvp, point);
    rgba.as_chunks::<4>().0[y * W as usize + x]
}

fn read_rgba(gl: &glow::Context, name: &str) -> Result<Vec<u8>, String> {
    let error = unsafe { gl.get_error() };
    if error != glow::NO_ERROR {
        return Err(format!("OpenGL error 0x{error:04x} in {name}"));
    }
    let mut rgba = vec![0_u8; (W * H * 4) as usize];
    unsafe {
        gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
        gl.read_pixels(
            0,
            0,
            W as i32,
            H as i32,
            glow::RGBA,
            glow::UNSIGNED_BYTE,
            glow::PixelPackData::Slice(Some(&mut rgba)),
        );
    }
    if let Some(bad) = rgba.as_chunks::<4>().0.iter().find(|p| p[3] != 255) {
        return Err(format!("{name} readback contains non-opaque alpha {bad:?}"));
    }
    Ok(rgba)
}

/// Draw the viewer order and return the frame.
fn render(
    gl: &glow::Context,
    lines: &mut LinesGl,
    debug: &mut DebugGl,
    scene: &Arc<DebugScene>,
    segments: &[Segment],
) -> Result<Vec<u8>, String> {
    let (view, proj) = view_proj_matrices();
    unsafe {
        gl.viewport(0, 0, W as i32, H as i32);
        gl.depth_mask(true);
        gl.clear_color(0.025, 0.035, 0.055, 1.0);
        gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
    }
    debug.sync(gl, scene);
    debug.begin_frame(gl, scene, None, &view, &proj, [W as f32, H as f32]);
    debug.draw_opaque(gl);
    debug.draw_transparent(gl);
    lines.upload(gl, segments, eye().into(), &view, proj.y_axis.y, H as f32);
    lines.draw(gl, &view, &proj);
    let write_mask = unsafe { gl.get_parameter_i32(glow::DEPTH_WRITEMASK) };
    if lines.drawn() > 0 && write_mask != 1 {
        return Err(format!(
            "effect lines left depth write mask at {write_mask}; expected 1"
        ));
    }
    debug.draw_overlay(gl);
    debug.end_frame(gl);
    unsafe {
        gl.finish();
    }
    read_rgba(gl, "effect line and X-ray frame")
}

fn save_png(path: &Path, rgba: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let file = BufWriter::new(File::create(path).map_err(|e| e.to_string())?);
    let mut encoder = png::Encoder::new(file, W, H);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|e| e.to_string())?;
    let mut flipped = Vec::with_capacity(rgba.len());
    for row in (0..H as usize).rev() {
        flipped.extend_from_slice(&rgba[row * W as usize * 4..(row + 1) * W as usize * 4]);
    }
    writer.write_image_data(&flipped).map_err(|e| e.to_string())
}

fn capture_path(name: &str) -> Option<PathBuf> {
    std::env::var_os("ROCKETSIM_XRAY_CAPTURE_DIR")
        .map(|dir| PathBuf::from(dir).join(format!("{name}.png")))
}

#[test]
fn effect_line_depth_with_translucent_and_opaque_overlap() -> Result<(), String> {
    let egl = Egl::new(W, H)?;
    let gl = egl.load_gl();
    translucent_effect_line_keeps_xray_line_fully_visible(&gl)?;
    opaque_geometry_still_hides_effect_lines(&gl)
}

/// An effect line over an X-ray line must not count as a solid occluder.
fn translucent_effect_line_keeps_xray_line_fully_visible(gl: &glow::Context) -> Result<(), String> {
    let scene = xray_scene(None, vec![xray_line()])?;
    let mut lines = LinesGl::new(gl);
    let mut debug = DebugGl::new(gl);
    let rgba = render(gl, &mut lines, &mut debug, &scene, &[effect_line()])?;
    let (view, proj) = view_proj_matrices();
    let mvp = proj * view;

    // `behind` is on both lines. `clear` is only on the X-ray line.
    // `effect_only` is on the effect line below the X-ray line.
    let behind = pixel(&rgba, Vec3::new(-250.0, 100.0, 300.0), &mvp);
    let clear = pixel(&rgba, Vec3::new(450.0, 200.0, 300.0), &mvp);
    let effect_only = pixel(&rgba, Vec3::new(-250.0, 100.0, 285.0), &mvp);
    let background = [rgba[0], rgba[1], rgba[2]];

    if let Some(path) = capture_path("xray-overlap") {
        save_png(&path, &rgba)?;
    }

    let full_xray = |c: [u8; 4]| c[1] >= 200 && c[0] <= 40 && c[2] <= 40;
    if !full_xray(clear) {
        return Err(format!(
            "X-ray line is not fully visible outside the effect line: {clear:?}"
        ));
    }
    if effect_only[0..3] == background {
        return Err(format!(
            "effect line did not render below the X-ray line: {effect_only:?}"
        ));
    }
    if !full_xray(behind) {
        return Err(format!(
            "effect line hid the X-ray line: pixel {behind:?}, expected full X-ray green. \
             Unoccluded X-ray pixel is {clear:?}; effect-line pixel is {effect_only:?}"
        ));
    }
    if behind[0..3] != clear[0..3] {
        return Err(format!(
            "X-ray line over the effect line {behind:?} differs from the clear part {clear:?}"
        ));
    }

    lines.destroy(gl);
    debug.destroy(gl);
    println!("PASS xray-overlap: behind {behind:?}, clear {clear:?}, effect {effect_only:?}");
    Ok(())
}

/// The effect line must still be hidden by an opaque object that is in front.
fn opaque_geometry_still_hides_effect_lines(gl: &glow::Context) -> Result<(), String> {
    let scene = xray_scene(
        Some(solid_plane()),
        vec![DebugItem::Instance(MeshInstanceItem {
            mesh: "blocker".into(),
            position: [0.0; 3],
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            scale: [1.0; 3],
            tint: Color::rgb(1.0, 0.0, 0.0),
            texture: None,
            depth: DepthMode::Test,
        })],
    )?;
    let mut lines = LinesGl::new(gl);
    let mut debug = DebugGl::new(gl);
    let reference = render(gl, &mut lines, &mut debug, &scene, &[])?;
    let rgba = render(gl, &mut lines, &mut debug, &scene, &[effect_line()])?;
    let (view, proj) = view_proj_matrices();
    let mvp = proj * view;

    let center = pixel(&rgba, Vec3::new(0.0, 0.0, 300.0), &mvp);
    let solid = pixel(&reference, Vec3::new(0.0, 0.0, 300.0), &mvp);
    let exposed = pixel(&rgba, Vec3::new(242.0, 100.0, 300.0), &mvp);
    let background = [rgba[0], rgba[1], rgba[2]];

    if let Some(path) = capture_path("xray-solid-occlusion") {
        save_png(&path, &rgba)?;
    }

    if center != solid {
        return Err(format!(
            "effect line changed the opaque plane pixel: {center:?}, opaque-only {solid:?}"
        ));
    }
    if exposed[0..3] == background {
        return Err(format!(
            "effect line did not render outside the opaque plane: {exposed:?}"
        ));
    }

    lines.destroy(gl);
    debug.destroy(gl);
    println!(
        "PASS xray-solid-occlusion: center {center:?}, opaque-only {solid:?}, exposed {exposed:?}"
    );
    Ok(())
}
