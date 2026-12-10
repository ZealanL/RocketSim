use glam::{Mat3, Mat4, Vec3};
use glow::HasContext;
use rocketsim::{GameMode, Team};
use rocketsim_vis::proto::VisFrame;

use super::{
    gl_util::{compile_program, uniform_location},
    main::{BALL_MODEL, BALL_TEXTURE, ModelGl, PUCK_MODEL, model_matrix},
    scene::SceneGl,
};
use crate::{effects::dropshot_ball::DropshotBall, geometry::obj::ObjMesh};

pub(super) struct BallDraw {
    transform: Mat4,
    snowday: bool,
    dropshot: Option<(Team, u8)>,
    time: f32,
}

impl BallDraw {
    pub fn new(frame: &VisFrame, radius_scale: f32) -> Self {
        let snowday = frame.state.game_mode() == GameMode::Snowday;
        let scale = Vec3::new(
            radius_scale,
            radius_scale,
            if snowday { 1.0 } else { radius_scale },
        );
        let ball = &frame.state.ball.phys;
        Self {
            transform: model_matrix(Vec3::from(ball.pos), Mat3::from(ball.rot_mat))
                * Mat4::from_scale(scale),
            snowday,
            dropshot: DropshotBall::from_state(&frame.state)
                .and_then(|ball| ball.team.map(|team| (team, ball.charge))),
            // Use the snapshot clock so a paused or repeated frame keeps the same effect.
            time: (frame.state.tick_count % 65_536) as f32 * frame.dt,
        }
    }

    pub fn draw_opaque(&self, gl: &glow::Context, scene: &mut SceneGl, view: &Mat4, proj: &Mat4) {
        if let Some((team, charge)) = self.dropshot {
            if charge == 3 {
                return;
            }
            let program = scene
                .dropshot_ball
                .get_or_insert_with(|| DropshotBallGl::new(gl));
            program.bind(gl, view, proj, team, self.time);
            let model = if charge == 2 {
                &program.shell
            } else {
                scene.textures[BALL_TEXTURE].bind(gl);
                &scene.models[BALL_MODEL]
            };
            program.draw(gl, model, &self.transform, charge);
            DropshotBallGl::unbind(gl);
            return;
        }
        let model = if self.snowday { PUCK_MODEL } else { BALL_MODEL };
        scene.prog_main.set_view_proj(gl, view, proj);
        scene.prog_main.draw(
            gl,
            &scene.models[model],
            &scene.textures[BALL_TEXTURE],
            &self.transform,
        );
        scene.prog_main.unbind(gl);
    }

    pub fn draw_translucent(
        &self,
        gl: &glow::Context,
        scene: &mut SceneGl,
        view: &Mat4,
        proj: &Mat4,
    ) {
        let Some((team, 3)) = self.dropshot else {
            return;
        };
        let program = scene
            .dropshot_ball
            .get_or_insert_with(|| DropshotBallGl::new(gl));
        unsafe {
            // Test against opaque geometry. Draw only the front of the shell.
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.enable(glow::CULL_FACE);
            gl.depth_mask(false);
            gl.enable(glow::BLEND);
            gl.blend_equation(glow::FUNC_ADD);
            gl.blend_func_separate(
                glow::SRC_ALPHA,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ZERO,
                glow::ONE,
            );
        }
        program.bind(gl, view, proj, team, self.time);
        program.draw(gl, &program.shell, &self.transform, 3);
        DropshotBallGl::unbind(gl);
        unsafe {
            gl.depth_mask(true);
            gl.disable(glow::BLEND);
        }
    }
}

pub(super) struct DropshotBallGl {
    program: glow::Program,
    shell: ModelGl,
    model: glow::UniformLocation,
    view: glow::UniformLocation,
    proj: glow::UniformLocation,
    team: glow::UniformLocation,
    charge: glow::UniformLocation,
    time: glow::UniformLocation,
}

impl DropshotBallGl {
    fn new(gl: &glow::Context) -> Self {
        const NAME: &str = "Dropshot ball";
        let program = compile_program(
            gl,
            NAME,
            include_str!("../shaders/dropshot_ball_vert.glsl"),
            include_str!("../shaders/dropshot_ball_frag.glsl"),
        );
        unsafe {
            gl.use_program(Some(program));
            gl.uniform_1_i32(gl.get_uniform_location(program, "u_texture").as_ref(), 0);
            gl.use_program(None);
        }
        Self {
            program,
            // A convex shell avoids blending overlapping parts of the solid ball model.
            shell: ModelGl::new(gl, &ObjMesh::sphere(91.25)),
            model: uniform_location(gl, program, NAME, "u_model"),
            view: uniform_location(gl, program, NAME, "u_view"),
            proj: uniform_location(gl, program, NAME, "u_proj"),
            team: uniform_location(gl, program, NAME, "u_team"),
            charge: uniform_location(gl, program, NAME, "u_charge"),
            time: uniform_location(gl, program, NAME, "u_time"),
        }
    }

    fn bind(&self, gl: &glow::Context, view: &Mat4, proj: &Mat4, team: Team, time: f32) {
        let [r, g, b] = match team {
            Team::Blue => [0.08, 0.49, 1.0],
            Team::Orange => [1.0, 0.30, 0.045],
        };
        unsafe {
            gl.use_program(Some(self.program));
            gl.uniform_matrix_4_f32_slice(Some(&self.view), false, &view.to_cols_array());
            gl.uniform_matrix_4_f32_slice(Some(&self.proj), false, &proj.to_cols_array());
            gl.uniform_3_f32(Some(&self.team), r, g, b);
            gl.uniform_1_f32(Some(&self.time), time);
        }
    }

    fn draw(&self, gl: &glow::Context, model: &ModelGl, transform: &Mat4, charge: u8) {
        unsafe {
            gl.uniform_matrix_4_f32_slice(Some(&self.model), false, &transform.to_cols_array());
            gl.uniform_1_i32(Some(&self.charge), i32::from(charge));
        }
        model.draw(gl);
    }

    fn unbind(gl: &glow::Context) {
        unsafe { gl.use_program(None) };
    }

    pub fn destroy(&self, gl: &glow::Context) {
        self.shell.destroy(gl);
        unsafe { gl.delete_program(self.program) };
    }
}
