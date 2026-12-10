//! Line quads and joined ribbons: one dynamic VBO and one draw.
//!
//! [`LineBuffer`] builds camera-facing quads on the CPU. Ribbon sections share
//! edges. Standalone lines use round end caps in the fragment shader.
//! Fully transparent segments do not count against the segment cap.

use std::sync::{Arc, Weak};

use glam::{Mat4, Vec3A};
use glow::HasContext;

use crate::{
    geometry::lines::{EffectLines, LINE_VERTEX_FLOATS, LineBuffer, Segment},
    render::gl_util::{bytes_of, compile_program, uniform_location},
};

/// Line shaders: thin transform + segment-distance discard (CPU expands).
pub const LINE_VERT_SRC: &str = include_str!("../shaders/line_vert.glsl");
pub const LINE_FRAG_SRC: &str = include_str!("../shaders/line_frag.glsl");

/// Segment cap (draws beyond it are dropped; count reported for the HUD).
pub const MAX_LINES: usize = 1024;
/// Floats per corner: world(3) + pa(3) + pb(3) + color(4) + width(1) + ribbon(1).
const STRIDE_FLOATS: usize = LINE_VERTEX_FLOATS;

#[derive(PartialEq)]
struct LineView {
    eye: Vec3A,
    view: Mat4,
    proj11: f32,
    screen_h: f32,
}

/// Owned line pipeline. Create/upload/draw/destroy on the GL thread.
pub struct LinesGl {
    prog: glow::Program,
    u_view: glow::UniformLocation,
    u_proj: glow::UniformLocation,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ibo: glow::Buffer,
    /// Indices staged by the last [`upload`](Self::upload).
    n_drawn: i32,
    packing: LineBuffer,
    shared_upload: Option<(Weak<EffectLines>, LineView)>,
    /// Segments dropped by the [`MAX_LINES`] cap (overlay diagnostics).
    pub truncated: usize,
}

impl LinesGl {
    /// Compiles the line program and builds the quad VAO + index pattern.
    pub fn new(gl: &glow::Context) -> Self {
        let prog = compile_program(gl, "lines", LINE_VERT_SRC, LINE_FRAG_SRC);
        let u_view = uniform_location(gl, prog, "lines", "u_view");
        let u_proj = uniform_location(gl, prog, "lines", "u_proj");
        let (vao, vbo, ibo) = unsafe {
            let vao = gl.create_vertex_array().expect("GL create line VAO");
            gl.bind_vertex_array(Some(vao));
            let vbo = gl.create_buffer().expect("GL create line VBO");
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                &vec![0u8; MAX_LINES * 4 * STRIDE_FLOATS * 4],
                glow::DYNAMIC_DRAW,
            );
            let stride = (STRIDE_FLOATS * 4) as i32;
            let mut off = 0;
            for (loc, size) in [(0u32, 3), (1, 3), (2, 3), (3, 4), (4, 1), (5, 1)] {
                gl.vertex_attrib_pointer_f32(loc, size, glow::FLOAT, false, stride, off);
                gl.enable_vertex_attrib_array(loc);
                off += size * 4;
            }
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            // Static quad pattern: two tris per segment slot.
            let mut idx = Vec::with_capacity(MAX_LINES * 6);
            for k in 0..MAX_LINES as u32 {
                let v = k * 4;
                idx.extend_from_slice(&[v, v + 1, v + 2, v + 1, v + 3, v + 2]);
            }
            let ibo = gl.create_buffer().expect("GL create line IBO");
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ibo));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                bytes_of(&idx),
                glow::STATIC_DRAW,
            );
            gl.bind_vertex_array(None);
            (vao, vbo, ibo)
        };
        Self {
            prog,
            u_view,
            u_proj,
            vao,
            vbo,
            ibo,
            n_drawn: 0,
            packing: LineBuffer::default(),
            shared_upload: None,
            truncated: 0,
        }
    }

    pub(crate) fn upload_shared(
        &mut self,
        gl: &glow::Context,
        segments: Option<&Arc<EffectLines>>,
        eye: Vec3A,
        view: &Mat4,
        proj11: f32,
        screen_h: f32,
    ) {
        let Some(segments) = segments else {
            self.shared_upload = None;
            self.n_drawn = 0;
            self.truncated = 0;
            return;
        };
        let camera = LineView {
            eye,
            view: *view,
            proj11,
            screen_h,
        };
        if self
            .shared_upload
            .as_ref()
            .is_some_and(|(last, view)| last.as_ptr() == Arc::as_ptr(segments) && *view == camera)
        {
            return;
        }
        self.packing.prepare_with_glow(
            &segments.segments,
            eye,
            view,
            proj11,
            screen_h,
            (MAX_LINES, segments.glow_prefix),
        );
        self.upload_prepared(gl);
        self.shared_upload = Some((Arc::downgrade(segments), camera));
    }

    /// Expands + streams segments (skips invisible, truncates past
    /// [`MAX_LINES`]). `eye`/`view`/`proj11`/`screen_h` drive expansion.
    pub fn upload(
        &mut self,
        gl: &glow::Context,
        segs: &[Segment],
        eye: glam::Vec3A,
        view: &Mat4,
        proj11: f32,
        screen_h: f32,
    ) {
        self.shared_upload = None;
        self.packing
            .prepare(segs, eye, view, proj11, screen_h, MAX_LINES);
        self.upload_prepared(gl);
    }

    fn upload_prepared(&mut self, gl: &glow::Context) {
        self.truncated = self.packing.truncated;
        self.n_drawn = (self.packing.drawn * 6) as i32;
        if self.packing.vertices.is_empty() {
            // Nothing staged (all invisible or no segments): the draw skips
            // on `n_drawn == 0`, so stale buffer contents are harmless and
            // the upload costs no GL calls (common with toggles off).
            return;
        }
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, 0, bytes_of(&self.packing.vertices));
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
        }
    }

    /// Segments staged for (or by) the last draw.
    pub fn drawn(&self) -> usize {
        (self.n_drawn / 6) as usize
    }

    /// Draws staged quads (transparent — enables blending).
    ///
    /// Lines test the depth buffer but do not write it. Solid opaque geometry
    /// still hides them. A translucent line must not hide retained X-ray items
    /// or other translucent drawing that uses the same depth buffer.
    /// State reset matches the opaque passes, plus blend for alpha.
    /// Draws nothing when no segments were uploaded.
    pub fn draw(&self, gl: &glow::Context, view: &Mat4, proj: &Mat4) {
        if self.n_drawn == 0 {
            return;
        }
        unsafe {
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::SCISSOR_TEST);
            gl.enable(glow::BLEND);
            // Keep the opaque background's alpha for window capture.
            gl.blend_func_separate(
                glow::SRC_ALPHA,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
            gl.depth_mask(false);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.use_program(Some(self.prog));
            gl.uniform_matrix_4_f32_slice(Some(&self.u_view), false, &view.to_cols_array());
            gl.uniform_matrix_4_f32_slice(Some(&self.u_proj), false, &proj.to_cols_array());
            gl.bind_vertex_array(Some(self.vao));
            gl.draw_elements(glow::TRIANGLES, self.n_drawn, glow::UNSIGNED_INT, 0);
            gl.bind_vertex_array(None);
            gl.use_program(None);
            // Restore the write mask for later opaque passes.
            gl.depth_mask(true);
        }
    }

    /// Deletes every GL object. Call on the GL thread before dropping.
    pub fn destroy(&self, gl: &glow::Context) {
        unsafe {
            gl.delete_buffer(self.vbo);
            gl.delete_buffer(self.ibo);
            gl.delete_vertex_array(self.vao);
            gl.delete_program(self.prog);
        }
    }
}
