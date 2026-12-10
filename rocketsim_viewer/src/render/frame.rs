use std::{
    sync::{Arc, Mutex},
    time::Instant,
};

use glam::Vec3;
use glow::HasContext;
use rocketsim_vis::{debug::DebugScene, proto::VisFrame};

use crate::{
    effects::dropshot::DropshotTileMesh,
    geometry::{
        frustum::frustum_planes, lines::EffectLines, mesh::ArenaMesh, pads::build_instances,
    },
    render::{ball::BallDraw, debug::DebugStats, scene::SceneGl, view},
};

pub struct PreparedRenderFrame {
    pub scene: Arc<Mutex<Option<SceneGl>>>,
    pub mesh: Arc<ArenaMesh>,
    pub frame: Option<Arc<VisFrame>>,
    pub debug: Arc<DebugScene>,
    /// Draw retained debug meshes, lines, and world overlays.
    ///
    /// When false, the debug renderer keeps its GPU cache. Do not pass an
    /// empty scene to hide debug rendering.
    pub debug_visible: bool,
    /// Immutable world-space effects for this snapshot and display settings.
    pub(crate) effect_segments: Option<Arc<EffectLines>>,
    pub dropshot_mesh: Arc<DropshotTileMesh>,

    pub camera_position: glam::Vec3A,
    pub camera_direction: glam::Vec3A,
    pub camera_fov: f32,
    /// Include the roof. Its outside faces are still culled.
    pub enclosed: bool,
    pub rebuild_arena: bool,
    /// Connection generation for the debug scene and physics frame.
    pub generation: u64,
    pub show_ball: bool,
    pub show_pads: bool,
    pub ball_radius_scale: f32,
    pub profiling: bool,
    pub measure_gpu: bool,
    pub debug_info: Arc<Mutex<DebugStats>>,
    pub last_draw_ms: Arc<Mutex<f64>>,
    pub gpu_ms: Arc<Mutex<f64>>,
    pub pads_info: Arc<Mutex<(usize, usize)>>,
    pub lines_info: Arc<Mutex<(usize, usize)>>,
}

pub fn paint_callback(rect: egui::Rect, prepared: PreparedRenderFrame) -> egui::PaintCallback {
    egui::PaintCallback {
        rect,
        callback: Arc::new(egui_glow::CallbackFn::new(move |info, painter| {
            let gl = painter.gl();
            let ppp = info.pixels_per_point;
            let w_px = (info.viewport.width() * ppp).round() as i32;
            let h_px = (info.viewport.height() * ppp).round() as i32;
            if w_px <= 1 || h_px <= 1 {
                return;
            }
            let x_px = (info.viewport.min.x * ppp).round() as i32;
            let y_px = (info.screen_size_px[1] as f32 - info.viewport.max.y * ppp).round() as i32;
            let aspect = w_px as f32 / h_px as f32;
            let (view_mat, proj_mat) = view::view_proj(
                Vec3::from(prepared.camera_position),
                Vec3::from(prepared.camera_position + prepared.camera_direction),
                prepared.camera_fov,
                aspect,
            );
            let t0 = Instant::now();
            let mut guard = prepared.scene.lock().expect("viewer scene poisoned");
            if guard.is_none() {
                *guard = Some(SceneGl::new(gl, &prepared.mesh));
            } else if prepared.rebuild_arena
                && let Some(scene) = guard.as_mut()
            {
                scene.rebuild_arena(gl, &prepared.mesh);
            }
            let scene: &mut SceneGl = guard.as_mut().expect("viewer scene built");
            scene.arena.draw(
                gl,
                (x_px, y_px, w_px, h_px),
                &glam::Mat4::IDENTITY,
                &view_mat,
                &proj_mat,
                prepared.enclosed,
            );
            scene.dropshot.upload_shared(gl, &prepared.dropshot_mesh);
            scene.dropshot.draw(gl, &view_mat, &proj_mat);
            let ball = prepared
                .frame
                .as_deref()
                .filter(|_| prepared.show_ball)
                .map(|frame| BallDraw::new(frame, prepared.ball_radius_scale));
            if let Some(ball) = &ball {
                ball.draw_opaque(gl, scene, &view_mat, &proj_mat);
            }
            if prepared.frame.is_some() {
                let _ = scene.sync_cars(gl, prepared.frame.as_ref());
                scene.draw_cars(gl, &view_mat, &proj_mat);
            }
            scene.debug.set_generation(gl, prepared.generation);
            scene.debug.set_visible(prepared.debug_visible);
            scene.debug.sync(gl, &prepared.debug);
            scene.debug.set_profiling(prepared.profiling);
            scene.debug.begin_frame(
                gl,
                &prepared.debug,
                prepared.frame.as_deref().map(|frame| &frame.state),
                &view_mat,
                &proj_mat,
                [w_px as f32, h_px as f32],
            );
            scene.debug.draw_opaque(gl);
            let planes = frustum_planes(proj_mat * view_mat);
            let empty: [Vec<glam::Mat4>; 4] = Default::default();
            let (instances, culled) = match &prepared.frame {
                Some(frame) if prepared.show_pads => {
                    build_instances(&frame.state.boost_pads, &planes, &scene.pad_radii)
                }
                _ => (empty, 0),
            };
            let _ = scene.pads.upload(gl, &instances);
            scene.pads.draw(gl, &view_mat, &proj_mat);
            scene
                .arena
                .draw_net(gl, &glam::Mat4::IDENTITY, &view_mat, &proj_mat);
            if let Some(ball) = &ball {
                ball.draw_translucent(gl, scene, &view_mat, &proj_mat);
            }
            scene.debug.draw_transparent(gl);
            if let Ok(mut info) = prepared.pads_info.lock() {
                *info = (instances.iter().map(|values| values.len()).sum(), culled);
            }
            scene.lines.upload_shared(
                gl,
                prepared.effect_segments.as_ref(),
                prepared.camera_position,
                &view_mat,
                proj_mat.y_axis.y,
                h_px as f32,
            );
            scene.lines.draw(gl, &view_mat, &proj_mat);
            if let Ok(mut info) = prepared.lines_info.lock() {
                *info = (scene.lines.drawn(), scene.lines.truncated);
            }
            scene.debug.draw_overlay(gl);
            scene.debug.end_frame(gl);
            if let Ok(mut info) = prepared.debug_info.lock() {
                *info = scene.debug.stats();
            }
            if prepared.measure_gpu {
                let started = Instant::now();
                unsafe {
                    gl.finish();
                }
                if let Ok(mut gpu_ms) = prepared.gpu_ms.lock() {
                    *gpu_ms = started.elapsed().as_secs_f64() * 1000.0;
                }
            }
            drop(guard);
            if let Ok(mut draw_ms) = prepared.last_draw_ms.lock() {
                *draw_ms = t0.elapsed().as_secs_f64() * 1000.0;
            }
        })),
    }
}
