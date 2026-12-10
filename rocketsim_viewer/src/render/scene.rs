//! Owned GL resources for one viewer scene.

use std::{
    collections::HashMap,
    sync::{Arc, Weak},
};

use glam::{Mat3, Mat4, Vec3};
use rocketsim::GameMode;
use rocketsim_vis::proto::VisFrame;

use crate::{
    effects::dropshot::DropshotTilesGl,
    geometry::{
        mesh::ArenaMesh,
        obj::ObjMesh,
        pads::{load_pad_meshes, variant_radius},
    },
    render::{
        arena::ArenaGl,
        ball::{DropshotBallGl, HeatseekerBallGl},
        debug::DebugGl,
        lines::LinesGl,
        main::{
            CAR_INSTANCE_BYTES, CarDrawGroup, InstancedModelGl, MainInstProgram, MainProgram,
            ModelGl, PUCK_TEXTURE, car_model_name, car_texture_name, group_car_draws, model_matrix,
        },
        pads::PadsGl,
        textures::{PngImage, TextureGl},
    },
};

/// Car instance uploads performed for one snapshot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[must_use]
pub struct CarUploadStats {
    /// Draw groups in the cached snapshot.
    pub groups: usize,
    /// Instance buffers uploaded.
    pub uploads: usize,
    /// Instance bytes uploaded.
    pub bytes: u64,
    /// True when the snapshot matched the cache, so grouping was skipped.
    pub skipped: bool,
}

/// Cached car draw groups for the current physics snapshot.
#[derive(Default)]
struct CarDrawCache {
    frame: Option<Weak<VisFrame>>,
    groups: Vec<CarDrawGroup>,
}

impl CarDrawCache {
    fn matches(&self, frame: Option<&Arc<VisFrame>>) -> bool {
        match (&self.frame, frame) {
            (None, None) => true,
            (Some(cached), Some(frame)) => cached
                .upgrade()
                .is_some_and(|cached| Arc::ptr_eq(&cached, frame)),
            _ => false,
        }
    }

    /// Returns the upload work for `frame`. A repeated snapshot reuses the
    /// cached groups and requires no upload. A new snapshot rebuilds groups
    /// and requires one upload per group.
    fn sync(&mut self, frame: Option<&Arc<VisFrame>>) -> CarUploadStats {
        if self.matches(frame) {
            return CarUploadStats {
                groups: self.groups.len(),
                skipped: true,
                ..CarUploadStats::default()
            };
        }
        self.groups = frame.map(build_car_draws).unwrap_or_default();
        self.frame = frame.map(Arc::downgrade);
        let bytes = self
            .groups
            .iter()
            .map(|group| group.matrices.len() * CAR_INSTANCE_BYTES)
            .sum::<usize>();
        CarUploadStats {
            groups: self.groups.len(),
            uploads: self.groups.len(),
            bytes: bytes as u64,
            skipped: false,
        }
    }
}

/// Builds per-(body, team) batches for the cars in `frame`.
fn build_car_draws(frame: &Arc<VisFrame>) -> Vec<CarDrawGroup> {
    let cars: Vec<_> = frame
        .state
        .cars
        .iter()
        .filter(|(_, state)| !state.is_demoed)
        .map(|(info, state)| {
            (
                car_model_name(&info.config),
                car_texture_name(info.team),
                model_matrix(Vec3::from(state.phys.pos), Mat3::from(state.phys.rot_mat)),
            )
        })
        .collect();
    group_car_draws(&cars)
}

/// GL resources for a mode. Destroy this object on its GL context thread.
pub struct SceneGl {
    /// Mode uploaded to this scene.
    pub mode: GameMode,
    /// Arena renderer.
    pub arena: ArenaGl,
    /// Textured model program.
    pub prog_main: MainProgram,
    /// Instanced actor program.
    pub prog_cars: MainInstProgram,
    /// Boost-pad renderer.
    pub pads: PadsGl,
    /// Dynamic Dropshot tile renderer.
    pub dropshot: DropshotTilesGl,
    pub(super) dropshot_ball: Option<DropshotBallGl>,
    pub(super) heatseeker_ball: Option<HeatseekerBallGl>,
    /// Pad culling radii.
    pub pad_radii: [f32; 4],
    /// Debug-line renderer.
    pub lines: LinesGl,
    /// Retained debug scene renderer and GPU cache.
    pub debug: DebugGl,
    /// Uploaded static models.
    pub models: HashMap<String, ModelGl>,
    /// Uploaded instanced actor models.
    pub car_models: HashMap<String, InstancedModelGl>,
    /// Uploaded textures.
    pub textures: HashMap<String, TextureGl>,
    /// Cached car groups for the current snapshot.
    car_cache: CarDrawCache,
}

impl SceneGl {
    /// Creates a complete scene from prebuilt arena geometry.
    pub fn new(gl: &glow::Context, mesh: &ArenaMesh) -> Self {
        use glow::HasContext;
        unsafe {
            eprintln!(
                "rocketsim-viewer: GPU {} / {}",
                gl.get_parameter_string(glow::RENDERER),
                gl.get_parameter_string(glow::VERSION)
            );
        }
        let pad_meshes = load_pad_meshes();
        let pad_radii = [
            variant_radius(&pad_meshes[0]),
            variant_radius(&pad_meshes[1]),
            variant_radius(&pad_meshes[2]),
            variant_radius(&pad_meshes[3]),
        ];
        let pads = PadsGl::new(gl, &pad_meshes);
        let mut models = HashMap::new();
        models.insert(
            crate::render::main::BALL_MODEL.to_string(),
            ModelGl::new(gl, &ObjMesh::load(include_str!("../models/ball.obj"))),
        );
        models.insert(
            crate::render::main::PUCK_MODEL.to_string(),
            ModelGl::new(gl, &ObjMesh::puck()),
        );
        let mut textures = HashMap::new();
        for (name, bytes) in [
            (
                crate::render::main::BALL_TEXTURE,
                include_bytes!("../textures/ball.png").as_slice(),
            ),
            (
                "car_blue",
                include_bytes!("../textures/car_blue.png").as_slice(),
            ),
            (
                "car_orange",
                include_bytes!("../textures/car_orange.png").as_slice(),
            ),
        ] {
            textures.insert(
                name.to_string(),
                TextureGl::new(gl, &PngImage::decode(bytes)),
            );
        }
        let puck_rubber = PngImage {
            width: 1,
            height: 1,
            bytes: vec![42, 42, 43, 255],
        };
        textures.insert(PUCK_TEXTURE.to_string(), TextureGl::new(gl, &puck_rubber));
        let mut car_models = HashMap::new();
        for (name, obj) in [
            ("car_octane", include_str!("../models/car_octane.obj")),
            ("car_dominus", include_str!("../models/car_dominus.obj")),
            ("car_breakout", include_str!("../models/car_breakout.obj")),
            ("car_merc", include_str!("../models/car_merc.obj")),
        ] {
            car_models.insert(
                name.to_string(),
                InstancedModelGl::new(gl, &ObjMesh::load(obj)),
            );
        }
        Self {
            mode: mesh.mode,
            arena: ArenaGl::new(gl, mesh),
            prog_main: MainProgram::new(gl),
            prog_cars: MainInstProgram::new(gl),
            pads,
            dropshot: DropshotTilesGl::new(gl),
            dropshot_ball: None,
            heatseeker_ball: None,
            pad_radii,
            lines: LinesGl::new(gl),
            debug: DebugGl::new(gl),
            models,
            car_models,
            textures,
            car_cache: CarDrawCache::default(),
        }
    }

    /// Uploads car instance data for `frame` when the snapshot changed.
    ///
    /// A repeated snapshot reuses the cached groups and uploads nothing. A
    /// new snapshot groups cars by body and team, then uploads each group to
    /// its own instance slot. All groups of one body share the static mesh.
    pub fn sync_cars(
        &mut self,
        gl: &glow::Context,
        frame: Option<&Arc<VisFrame>>,
    ) -> CarUploadStats {
        let stats = self.car_cache.sync(frame);
        if stats.skipped {
            return stats;
        }
        for group in &self.car_cache.groups {
            let model = self
                .car_models
                .get_mut(group.model)
                .expect("bundled car model");
            model.upload_group(gl, group.texture, &group.matrices);
        }
        stats
    }

    /// Draws the cached car groups in first-seen order without uploading.
    /// Call [`sync_cars`](Self::sync_cars) first.
    pub fn draw_cars(&self, gl: &glow::Context, view: &Mat4, proj: &Mat4) {
        if self.car_cache.groups.is_empty() {
            return;
        }
        self.prog_cars.set_view_proj(gl, view, proj);
        for group in &self.car_cache.groups {
            let model = self.car_models.get(group.model).expect("bundled car model");
            let texture = self
                .textures
                .get(group.texture)
                .expect("bundled car texture");
            self.prog_cars
                .draw_group_for(gl, model, group.texture, texture);
        }
        self.prog_cars.unbind(gl);
    }

    /// Replaces arena buffers and retains all other scene resources.
    pub fn rebuild_arena(&mut self, gl: &glow::Context, mesh: &ArenaMesh) {
        self.arena.destroy(gl);
        self.arena = ArenaGl::new(gl, mesh);
        self.mode = mesh.mode;
    }

    /// Deletes all owned GL resources. Call once, before dropping, on the GL thread.
    pub fn destroy(&self, gl: &glow::Context) {
        self.arena.destroy(gl);
        self.prog_main.destroy(gl);
        self.prog_cars.destroy(gl);
        self.pads.destroy(gl);
        self.dropshot.destroy(gl);
        if let Some(ball) = &self.dropshot_ball {
            ball.destroy(gl);
        }
        if let Some(ball) = &self.heatseeker_ball {
            ball.destroy(gl);
        }
        self.lines.destroy(gl);
        self.debug.destroy(gl);
        for model in self.models.values() {
            model.destroy(gl);
        }
        for model in self.car_models.values() {
            model.destroy(gl);
        }
        for texture in self.textures.values() {
            texture.destroy(gl);
        }
    }
}

#[cfg(test)]
mod tests {
    use rocketsim::{Arena, CarBodyConfig, GameMode, Team};

    use super::*;

    fn frame_with_both_teams() -> Arc<VisFrame> {
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
        arena.add_car(Team::Orange, CarBodyConfig::OCTANE);
        Arc::new(VisFrame::new(arena.get_arena_state(), 1.0 / 120.0))
    }

    #[test]
    fn car_upload_cache_rebuilds_only_for_new_snapshots() {
        let first = frame_with_both_teams();
        let mut cache = CarDrawCache::default();

        let initial = cache.sync(Some(&first));
        assert_eq!(initial.groups, 2);
        assert_eq!(initial.uploads, 2);
        assert_eq!(initial.bytes, 2 * CAR_INSTANCE_BYTES as u64);
        assert!(!initial.skipped);
        // One body on both teams keeps two separate groups and buffers.
        assert_eq!(
            cache
                .groups
                .iter()
                .map(|group| (group.model, group.texture, group.matrices.len()))
                .collect::<Vec<_>>(),
            vec![
                ("car_octane", "car_blue", 1),
                ("car_octane", "car_orange", 1),
            ]
        );

        let repeated = cache.sync(Some(&first));
        assert!(repeated.skipped);
        assert_eq!(repeated.groups, 2);
        assert_eq!(repeated.uploads, 0);
        assert_eq!(repeated.bytes, 0);

        let next = frame_with_both_teams();
        let changed = cache.sync(Some(&next));
        assert!(!changed.skipped);
        assert_eq!(changed.uploads, 2);
        assert_eq!(changed.bytes, 2 * CAR_INSTANCE_BYTES as u64);

        let disconnected = cache.sync(None);
        assert!(!disconnected.skipped);
        assert_eq!(disconnected.groups, 0);
        assert_eq!(disconnected.bytes, 0);
        assert!(cache.groups.is_empty());
        assert!(cache.sync(None).skipped);
    }
}
