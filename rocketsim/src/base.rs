use std::{
    fs,
    io::{Error as IoError, ErrorKind, Result as IoResult},
    path::Path,
    sync::{Arc, Mutex, OnceLock, RwLock},
    time::Instant,
};

use glam::Vec3A;
use log::{info, warn};
use rustc_hash::FxHashMap;

use crate::{
    bullet::collision::shapes::bvh_triangle_mesh_shape::{
        BvhTriangleMeshShape, WorldTrianglePlane,
    },
    logging,
    sim::{
        GameMode,
        collision_mesh_file::{
            COLLISION_MESH_BASE_PATH, COLLISION_MESH_FILE_EXTENSION, CollisionMeshFile,
            CollisionMeshLocalFrame,
        },
    },
};

static HAS_INITIALIZED_LOCK: OnceLock<()> = OnceLock::new();
static INITIALIZING_MUTEX: Mutex<()> = Mutex::new(());

/// Arena mesh with its recovered component translation.
/// Goal components use local vertices plus (0, +/-102.4, 0) BT.
/// Other components use identity.
#[derive(Clone)]
pub(crate) struct ArenaCollisionMesh {
    pub shape: Arc<BvhTriangleMeshShape>,
    pub translation: Vec3A,
}

pub(crate) static ARENA_COLLISION_SHAPES: RwLock<
    Option<FxHashMap<GameMode, Vec<ArenaCollisionMesh>>>,
> = RwLock::new(None);
pub(crate) static ARENA_COLLISION_MESH_FILES: RwLock<
    Option<FxHashMap<GameMode, Vec<CollisionMeshFile>>>,
> = RwLock::new(None);

/// Returns `true` after a successful [`init`]/[`init_from_default`]/[`init_from_mem`]/
/// [`init_from_mem_with_local_frames`] call.
///
/// The flag is set only after the collision mesh stores are published. A `true`
/// result therefore makes the published meshes visible to readers. Use this
/// function as the readiness gate for mesh-backed operations.
///
/// Use this function to guard one-time setup in a binary that can start
/// initialization from more than one entry point.
pub fn is_initialized() -> bool {
    HAS_INITIALIZED_LOCK.get().is_some()
}

/// Returns the game modes whose collision meshes are available.
///
/// The result is in [`GameMode`] declaration order. [`GameMode::TheVoid`] is
/// always included because it needs no arena meshes. The aliases
/// [`GameMode::Heatseeker`] and [`GameMode::Snowday`] are included when the
/// Soccar meshes are loaded.
///
/// This function reports mesh-backed modes only after initialization completes
/// and [`is_initialized`] returns `true`. Meshes are not a ready result while
/// another thread is still publishing them. Before initialization completes,
/// the result is `[GameMode::TheVoid]`. This function never reports a mode
/// whose meshes are not loaded.
///
/// # Example
///
/// ```no_run
/// use rocketsim::{GameMode, loaded_mesh_modes};
///
/// let modes = loaded_mesh_modes();
/// assert!(modes.contains(&GameMode::TheVoid));
/// ```
#[must_use]
pub fn loaded_mesh_modes() -> Vec<GameMode> {
    const ALL_MODES: [GameMode; 6] = [
        GameMode::Soccar,
        GameMode::Hoops,
        GameMode::Heatseeker,
        GameMode::Snowday,
        GameMode::Dropshot,
        GameMode::TheVoid,
    ];

    // Read the readiness gate first. The gate is set after both mesh maps are
    // published, so a `true` result makes the map contents visible here. A
    // concurrent initializer can publish the maps before it sets the gate, and
    // this function then reports only `TheVoid` until initialization finishes.
    if !is_initialized() {
        return vec![GameMode::TheVoid];
    }

    // A panic in `init` can poison the lock. The published data is still valid
    // because publication is one atomic write of both maps.
    let collision_mesh_files = ARENA_COLLISION_MESH_FILES
        .read()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let Some(loaded) = collision_mesh_files.as_ref() else {
        return vec![GameMode::TheVoid];
    };

    ALL_MODES
        .into_iter()
        .filter(|&game_mode| {
            game_mode == GameMode::TheVoid || loaded.contains_key(&canonical_mesh_mode(game_mode))
        })
        .collect()
}

/// Returns a copy of the loaded `.cmf` files for a game mode.
///
/// `Heatseeker`, `Snowday`, and `Soccar` all share the Soccar meshes.
/// `TheVoid` has no arena hull, so this always returns an empty [`Vec`].
///
/// # Panics
///
/// Panics if RocketSim was not initialized with [`init`] first, or if the
/// mode's meshes are not loaded. Use
/// [`try_get_arena_collision_mesh_files`] to report these cases as errors.
pub fn get_arena_collision_mesh_files(game_mode: GameMode) -> Vec<CollisionMeshFile> {
    try_get_arena_collision_mesh_files(game_mode).unwrap_or_else(|error| panic!("{error}"))
}

/// Returns a copy of the loaded `.cmf` files for a game mode, if available.
///
/// `Heatseeker`, `Snowday`, and `Soccar` all share the Soccar meshes.
/// `TheVoid` needs no meshes, so this returns an empty [`Vec`] without a
/// successful initialization.
///
/// Mesh data is available only after initialization completes and
/// [`is_initialized`] returns `true`. A thread that publishes meshes before it
/// sets the readiness gate is not visible as ready.
///
/// # Errors
///
/// Return [`ErrorKind::NotFound`] when RocketSim is not initialized, when
/// initialization is still in progress, or when the mode's mesh set is not
/// loaded.
pub fn try_get_arena_collision_mesh_files(game_mode: GameMode) -> IoResult<Vec<CollisionMeshFile>> {
    if game_mode == GameMode::TheVoid {
        return Ok(Vec::new());
    }

    // Read the readiness gate first. See `loaded_mesh_modes`.
    if !is_initialized() {
        return Err(IoError::new(
            ErrorKind::NotFound,
            "RocketSim collision meshes are not initialized - call init(..) first",
        ));
    }

    let mesh_mode = canonical_mesh_mode(game_mode);
    let collision_mesh_files = ARENA_COLLISION_MESH_FILES
        .read()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let Some(loaded) = collision_mesh_files.as_ref() else {
        return Err(IoError::new(
            ErrorKind::NotFound,
            "RocketSim collision meshes are not initialized - call init(..) first",
        ));
    };
    let meshes = loaded.get(&mesh_mode).ok_or_else(|| {
        IoError::new(
            ErrorKind::NotFound,
            format!("no {} collision meshes are loaded", mesh_mode.name()),
        )
    })?;

    Ok(meshes.clone())
}

/// Initializes RocketSim from the default `./collision_meshes/` folder.
///
/// Equivalent to `init("./collision_meshes/", silent)`. This is the normal
/// entry point for games and examples.
///
/// # Arguments
///
/// * `silent` - when `false`, installs the default `stderr` logger; pass
///   `true` to load the meshes without log output.
///
/// # Errors
///
/// Returns an [`std::io::Error`] if the folder is missing, is not a
/// directory, or a mesh file cannot be read/parsed. Returns `InvalidData` if
/// a supplied mode has duplicate or missing collision mesh components.
///
/// # Example
///
/// ```no_run
/// rocketsim::init_from_default(true).unwrap();
/// assert!(rocketsim::is_initialized());
/// ```
pub fn init_from_default(silent: bool) -> IoResult<()> {
    init(COLLISION_MESH_BASE_PATH, silent)
}

/// Initializes RocketSim from a custom collision-mesh folder.
///
/// The folder is expected to contain one subfolder per game mode
/// (`soccar/`, `hoops/`, `dropshot/`, see [`GameMode::name`]) with `.cmf`
/// files inside. Unknown hashes are skipped with a warning; see
/// [`CollisionMeshFile::read_from_bytes`].
///
/// Successful initialization runs at most once per process. Later calls log a
/// warning and return `Ok(())` without replacing the loaded meshes. Failed
/// initialization does not publish meshes and can be retried.
///
/// # Arguments
///
/// * `collision_meshes_folder` - e.g. `"./collision_meshes"` or a path
///   baked in with `env!("CARGO_MANIFEST_DIR")`.
/// * `silent` - see [`init_from_default`].
///
/// # Example
///
/// ```no_run
/// rocketsim::init("./collision_meshes", true).unwrap();
/// ```
pub fn init<P: AsRef<Path>>(collision_meshes_folder: P, silent: bool) -> IoResult<()> {
    init_from_path(collision_meshes_folder.as_ref(), silent)
}

fn init_from_path(collision_meshes_folder: &Path, silent: bool) -> IoResult<()> {
    const GAMEMODES_WITH_UNIQUE_MESHES: [GameMode; 3] =
        [GameMode::Soccar, GameMode::Hoops, GameMode::Dropshot];

    if !collision_meshes_folder.exists() {
        let working_dir = std::env::current_dir().expect("Could not get working directory");

        return Err(IoError::new(
            ErrorKind::NotFound,
            format!(
                "{} does not exist (from: {})",
                collision_meshes_folder.display(),
                working_dir.display()
            ),
        ));
    }

    if !collision_meshes_folder.is_dir() {
        return Err(IoError::new(
            ErrorKind::NotADirectory,
            format!("{} is not a directory", collision_meshes_folder.display()),
        ));
    }

    let mut mesh_file_map = FxHashMap::default();

    for game_mode in GAMEMODES_WITH_UNIQUE_MESHES {
        let folder = collision_meshes_folder.join(game_mode.name());
        if !folder.exists() {
            continue;
        }

        let mut files = Vec::new();

        for entry in fs::read_dir(folder)? {
            let p = entry?.path();

            if !p.is_file()
                || p.extension()
                    .is_none_or(|ext| ext != COLLISION_MESH_FILE_EXTENSION)
            {
                continue;
            }

            files.push(fs::read(p)?);
        }

        mesh_file_map.insert(game_mode, files);
    }

    init_from_mem(mesh_file_map, silent)
}

/// Initializes RocketSim from already-loaded `.cmf` byte buffers.
///
/// Useful for embedding meshes (e.g. with `include_bytes!`) or for WASM
/// targets without filesystem access. Keys are game modes; values are the
/// raw contents of each `.cmf` file for that mode. Each supplied arena mode
/// must contain all its known components exactly once. Unknown components
/// are skipped. `Heatseeker` and `Snowday` use the `Soccar` mesh set.
/// `TheVoid` does not load meshes.
///
/// Modes with no entry remain unloaded. Creating an [`crate::Arena`] for an
/// unloaded mode with [`crate::Arena::new`] will panic. Use
/// [`crate::Arena::try_new_with_config`] or [`loaded_mesh_modes`] to handle
/// this case without a panic. Initialization publishes no meshes on failure,
/// so callers can correct the input and retry.
///
/// # Errors
///
/// Returns an I/O error on truncated data. Returns `InvalidData` for duplicate
/// or missing components, including an empty list for a supplied arena mode.
/// Returns `InvalidInput` if the same mesh mode is supplied more than once.
///
/// See [`init`] for the once-only semantics and the `silent` flag.
pub fn init_from_mem<I, V, B>(byte_mesh_file_map: I, silent: bool) -> IoResult<()>
where
    I: IntoIterator<Item = (GameMode, V)>,
    V: IntoIterator<Item = B>,
    B: AsRef<[u8]>,
{
    init_from_mem_with_local_frames(
        byte_mesh_file_map,
        std::iter::empty::<((GameMode, u32), CollisionMeshLocalFrame)>(),
        silent,
    )
}

/// Returns the canonical mesh mode for a game mode.
///
/// `Heatseeker` and `Snowday` use the `Soccar` mesh set. Other modes keep
/// their own set.
pub(crate) fn canonical_mesh_mode(game_mode: GameMode) -> GameMode {
    match game_mode {
        GameMode::Heatseeker | GameMode::Snowday => GameMode::Soccar,
        mode => mode,
    }
}

/// Returns true when a component-local frame changes the stored triangle shape.
///
/// A pure translation keeps the geometry. A replaced or reordered vertex table
/// needs the stored triangle planes for the box-mesh normal gate. The test is
/// exact: even a low-bit change selects the stored plane.
fn local_frame_needs_stored_triangle_planes(
    frame: &CollisionMeshLocalFrame,
    world: &[Vec3A],
) -> bool {
    frame.vertices.len() != world.len()
        || frame
            .vertices
            .iter()
            .zip(world)
            .any(|(local, world)| *local + frame.translation != *world)
}

/// Initializes RocketSim from `.cmf` bytes and exact component-local frames.
///
/// This function behaves like [`init_from_mem`], but it lets you supply exact
/// local coordinates for selected components. A supplied frame replaces any
/// built-in frame for that component.
///
/// Frame keys are `(game_mode, mesh_hash)`. Use the canonical mesh mode:
/// `Heatseeker` and `Snowday` map to `Soccar`. The frame must supply one
/// vertex per mesh vertex, in mesh order. The world vertices and the mesh
/// hash do not change. The frame only overrides the local mesh and the
/// component translation.
///
/// # Errors
///
/// Returns an I/O error on truncated data. Returns `InvalidInput` for a
/// duplicate mesh mode or a duplicate frame key. Returns `InvalidData` for
/// incomplete meshes, a frame with the wrong vertex count, a frame with a
/// non-finite value, or a frame that matches no supplied mesh component.
/// The function publishes no meshes on failure.
///
/// See [`init`] for the once-only semantics and the `silent` flag.
pub fn init_from_mem_with_local_frames<I, V, B, F>(
    byte_mesh_file_map: I,
    local_frames: F,
    silent: bool,
) -> IoResult<()>
where
    I: IntoIterator<Item = (GameMode, V)>,
    V: IntoIterator<Item = B>,
    B: AsRef<[u8]>,
    F: IntoIterator<Item = ((GameMode, u32), CollisionMeshLocalFrame)>,
{
    if !silent {
        let _ = logging::try_init();
    }

    // A parser or caller-supplied iterator can panic before publication. Its
    // local data is discarded, so a poisoned initialization lock is retryable.
    let _initializing_lock = INITIALIZING_MUTEX
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());

    if is_initialized() {
        warn!("RocketSim initialized again, ignoring...");
        return Ok(());
    }

    let mut local_frames_by_key: FxHashMap<(GameMode, u32), CollisionMeshLocalFrame> =
        FxHashMap::default();
    for ((game_mode, hash), frame) in local_frames {
        let key = (canonical_mesh_mode(game_mode), hash);
        if local_frames_by_key.insert(key, frame).is_some() {
            return Err(IoError::new(
                ErrorKind::InvalidInput,
                format!(
                    "local frame for {} mesh {hash:#010x} was supplied more than once",
                    key.0.name()
                ),
            ));
        }
    }

    info!("Initializing RocketSim, originally by ZealanL and ported to Rust by VirxEC...");

    let start_time = Instant::now();

    // TODO: DropshotTiles::Init();

    let mut arena_collision_mesh_files = FxHashMap::default();

    for (game_mode, byte_mesh_files) in byte_mesh_file_map {
        if game_mode == GameMode::TheVoid {
            continue;
        }
        let game_mode = canonical_mesh_mode(game_mode);
        if arena_collision_mesh_files.contains_key(&game_mode) {
            return Err(IoError::new(
                ErrorKind::InvalidInput,
                format!("{} mesh set was supplied more than once", game_mode.name()),
            ));
        }
        info!("Loading arena meshes for {}...", game_mode.name());

        let mut mesh_files = Vec::new();
        let mut target_hashes = game_mode.get_hashes();

        for (i, entry) in byte_mesh_files.into_iter().enumerate() {
            let mut mesh_file = CollisionMeshFile::read_from_bytes(entry.as_ref())?;
            let hash = mesh_file.get_hash();
            let Some(hash_count) = target_hashes.get_mut(&hash) else {
                warn!(
                    "Collision mesh [{i}] does not match any known {} collision mesh ({hash:#x}), \
                    make sure they were dumped form a normal {} arena.",
                    game_mode.name(),
                    game_mode.name()
                );
                continue;
            };

            if let Some(frame) = local_frames_by_key.remove(&(game_mode, hash)) {
                mesh_file.set_local_frame(frame)?;
            }

            if *hash_count > 0 {
                return Err(IoError::new(
                    ErrorKind::InvalidData,
                    format!(
                        "duplicate {} collision mesh component at index {i} ({hash:#010x})",
                        game_mode.name()
                    ),
                ));
            }

            *hash_count += 1;
            mesh_files.push(mesh_file);
        }

        let mut missing: Vec<_> = target_hashes
            .into_iter()
            .filter_map(|(hash, count)| (count == 0).then_some(hash))
            .collect();
        if !missing.is_empty() {
            missing.sort_unstable();
            let hashes = missing
                .iter()
                .map(|hash| format!("{hash:#010x}"))
                .collect::<Vec<_>>()
                .join(", ");
            return Err(IoError::new(
                ErrorKind::InvalidData,
                format!(
                    "incomplete {} collision mesh set: missing {} component(s): {hashes}",
                    game_mode.name(),
                    missing.len()
                ),
            ));
        }

        if game_mode == GameMode::Soccar {
            mesh_files.sort_by_key(|mesh| {
                GameMode::soccar_component_order(mesh.get_hash())
                    .expect("validated Soccar mesh hash has a native order")
            });
        }

        arena_collision_mesh_files.insert(game_mode, mesh_files);
    }

    if !local_frames_by_key.is_empty() {
        let mut unused: Vec<_> = local_frames_by_key
            .keys()
            .map(|(mode, hash)| format!("{} {hash:#010x}", mode.name()))
            .collect();
        unused.sort_unstable();
        return Err(IoError::new(
            ErrorKind::InvalidData,
            format!(
                "local frame data has components that are not in the mesh set: {}",
                unused.join(", ")
            ),
        ));
    }

    let mut arena_collision_shapes = FxHashMap::default();
    for (&game_mode, mesh_files) in &arena_collision_mesh_files {
        let meshes = mesh_files
            .iter()
            .map(|mesh_file| {
                let world_triangle_planes = mesh_file
                    .local_frame()
                    .filter(|frame| {
                        local_frame_needs_stored_triangle_planes(frame, mesh_file.get_vertices())
                    })
                    .map(|_| WorldTrianglePlane::from_mesh(&mesh_file.make_bullet_mesh()));

                ArenaCollisionMesh {
                    shape: Arc::new(BvhTriangleMeshShape::new(
                        mesh_file.make_bullet_mesh_local(),
                        world_triangle_planes,
                    )),
                    translation: mesh_file.component_translation(),
                }
            })
            .collect();
        arena_collision_shapes.insert(game_mode, meshes);
    }

    {
        info!("Finished loading arena collision meshes:");
        info!(
            "\tSoccar: {}",
            arena_collision_shapes
                .get(&GameMode::Soccar)
                .map_or(0, Vec::len)
        );
        info!(
            "\tHoops: {}",
            arena_collision_shapes
                .get(&GameMode::Hoops)
                .map_or(0, Vec::len)
        );
        info!(
            "\tDropshot: {}",
            arena_collision_shapes
                .get(&GameMode::Dropshot)
                .map_or(0, Vec::len)
        );

        let elapsed_time = Instant::now().duration_since(start_time);
        info!(
            "Finished initializing RocketSim in {:.3}s!",
            elapsed_time.as_secs_f32()
        );
    }

    {
        let mut arena_collision_shapes_lock = ARENA_COLLISION_SHAPES.write().unwrap();
        let mut arena_collision_mesh_files_lock = ARENA_COLLISION_MESH_FILES.write().unwrap();
        assert!(
            arena_collision_shapes_lock.is_none(),
            "RocketSim initialization called twice"
        );
        *arena_collision_shapes_lock = Some(arena_collision_shapes);
        *arena_collision_mesh_files_lock = Some(arena_collision_mesh_files);
    }
    HAS_INITIALIZED_LOCK
        .set(())
        .expect("RocketSim readiness was already published");

    Ok(())
}
