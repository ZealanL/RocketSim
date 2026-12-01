//! Fallible Rust entry points: malformed mesh data, invalid arena configs, and
//! partial mesh initialization.

use std::{
    fs,
    io::ErrorKind,
    path::Path,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

use rocketsim::{
    Arena, ArenaConfig, BoostPadConfig, CollisionMeshFile, GameMode, MutatorConfig, Vec3A,
};

fn cmf(tris: u32, verts: u32, indices: &[u32], vertices: &[[f32; 3]]) -> Vec<u8> {
    let mut bytes = Vec::new();
    bytes.extend_from_slice(&tris.to_le_bytes());
    bytes.extend_from_slice(&verts.to_le_bytes());
    for &index in indices {
        bytes.extend_from_slice(&index.to_le_bytes());
    }
    for vertex in vertices {
        for value in vertex {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    bytes
}

fn triangle() -> [[f32; 3]; 3] {
    [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
}

fn arena_error(name: &str, config: ArenaConfig) -> ErrorKind {
    match Arena::try_new_with_config(config) {
        Ok(_) => panic!("{name}: unexpected arena construction"),
        Err(error) => error.kind(),
    }
}

fn soccar_mesh_files() -> Vec<Vec<u8>> {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../collision_meshes/soccar");
    let mut files: Vec<_> = fs::read_dir(folder)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "cmf"))
        .map(|path| fs::read(path).unwrap())
        .collect();
    files.sort_by_key(Vec::len);
    files
}

#[test]
fn malformed_mesh_files_return_errors_and_valid_files_still_parse() {
    let cases = [
        ("zero counts", cmf(0, 0, &[], &[]), ErrorKind::InvalidData),
        (
            "zero triangles",
            cmf(0, 3, &[], &[]),
            ErrorKind::InvalidData,
        ),
        ("zero vertices", cmf(1, 0, &[], &[]), ErrorKind::InvalidData),
        (
            "oversized counts",
            cmf(1_000_001, 3, &[], &[]),
            ErrorKind::InvalidData,
        ),
        (
            "truncated body",
            cmf(1, 3, &[], &[]),
            ErrorKind::UnexpectedEof,
        ),
        (
            "index out of range",
            cmf(1, 3, &[0, 1, 3], &triangle()),
            ErrorKind::InvalidData,
        ),
        (
            "non-finite vertex",
            cmf(
                1,
                3,
                &[0, 1, 2],
                &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [f32::NAN, 1.0, 0.0]],
            ),
            ErrorKind::InvalidData,
        ),
    ];

    for (name, bytes, expected) in cases {
        let error = CollisionMeshFile::read_from_bytes(&bytes).unwrap_err();
        assert_eq!(error.kind(), expected, "{name}");
    }

    let mut valid = cmf(1, 3, &[0, 1, 2], &triangle());
    let mesh = CollisionMeshFile::read_from_bytes(&valid).unwrap();
    assert_eq!(mesh.get_indices(), &[0, 1, 2]);

    // Trailing bytes do not change a parsed component.
    valid.push(0);
    let with_trailer = CollisionMeshFile::read_from_bytes(&valid).unwrap();
    assert_eq!(with_trailer.get_hash(), mesh.get_hash());
}

#[test]
fn invalid_arena_configs_return_invalid_input() {
    let base = ArenaConfig::new(GameMode::Soccar);

    let mut zero_car_mass = MutatorConfig::new(GameMode::Soccar);
    zero_car_mass.car_mass = 0.0;
    let mut negative_ball_mass = MutatorConfig::new(GameMode::Soccar);
    negative_ball_mass.ball_mass = -1.0;
    let mut zero_ball_radius = MutatorConfig::new(GameMode::Soccar);
    zero_ball_radius.ball_radius = 0.0;
    let mut non_finite_gravity = MutatorConfig::new(GameMode::Soccar);
    non_finite_gravity.gravity = Vec3A::new(f32::INFINITY, 0.0, 0.0);

    let cases = [
        (
            "non-finite min pos",
            base.clone()
                .with_min_pos(Vec3A::new(f32::NAN, -6000.0, 0.0)),
        ),
        (
            "non-finite max pos",
            base.clone()
                .with_max_pos(Vec3A::new(5600.0, f32::INFINITY, 2200.0)),
        ),
        (
            "reversed bounds",
            base.clone()
                .with_max_pos(Vec3A::new(-5600.0, 6000.0, 2200.0)),
        ),
        ("zero aabb length", base.clone().with_max_aabb_len(0.0)),
        (
            "negative aabb length",
            base.clone().with_max_aabb_len(-10.0),
        ),
        (
            "non-finite aabb length",
            base.clone().with_max_aabb_len(f32::INFINITY),
        ),
        (
            "broadphase cell count overflow",
            base.clone().with_max_aabb_len(1.0),
        ),
        ("zero car mass", base.clone().with_mutators(zero_car_mass)),
        (
            "negative ball mass",
            base.clone().with_mutators(negative_ball_mass),
        ),
        (
            "zero ball radius",
            base.clone().with_mutators(zero_ball_radius),
        ),
        (
            "non-finite gravity",
            base.clone().with_mutators(non_finite_gravity),
        ),
        (
            "empty custom pads",
            base.clone().with_custom_boost_pads(Vec::new()),
        ),
        (
            "non-finite pad position",
            base.clone().with_custom_boost_pads(vec![BoostPadConfig {
                pos: Vec3A::new(0.0, f32::NAN, 0.0),
                is_big: false,
            }]),
        ),
    ];

    for (name, config) in cases {
        assert_eq!(arena_error(name, config), ErrorKind::InvalidInput, "{name}");
    }

    // The empty-pad check does not apply to modes that ignore custom pads.
    let dropshot = ArenaConfig::new(GameMode::Dropshot).with_custom_boost_pads(Vec::new());
    match Arena::try_new_with_config(dropshot) {
        Ok(_) => {}
        Err(error) => assert_ne!(error.kind(), ErrorKind::InvalidInput),
    }

    // A valid TheVoid configuration always constructs; it needs no meshes.
    assert!(Arena::try_new_with_config(ArenaConfig::new(GameMode::TheVoid)).is_ok());
}

#[test]
fn malformed_init_then_success_is_retryable_and_coherent() {
    // This is the only test in this binary that initializes RocketSim.
    assert!(!rocketsim::is_initialized());

    // Malformed mesh content must fail without publishing readiness. The
    // header is valid, so this reaches the index check rather than the size
    // check.
    let malformed_index = cmf(1, 3, &[0, 1, 3], &triangle());
    let error =
        rocketsim::init_from_mem([(GameMode::Soccar, vec![malformed_index])], true).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidData);
    assert!(!rocketsim::is_initialized());
    assert_eq!(rocketsim::loaded_mesh_modes(), vec![GameMode::TheVoid]);
    assert_eq!(
        rocketsim::try_get_arena_collision_mesh_files(GameMode::Soccar)
            .unwrap_err()
            .kind(),
        ErrorKind::NotFound
    );

    // A malformed count also must not publish readiness.
    let error = rocketsim::init_from_mem([(GameMode::Soccar, vec![vec![0; 8]])], true).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidData);
    assert!(!rocketsim::is_initialized());

    // The failed initialization is retryable and no mesh-backed arena is
    // available yet.
    match Arena::try_new_with_config(ArenaConfig::new(GameMode::Soccar)) {
        Ok(_) => panic!("a retry must not create an arena before readiness"),
        Err(error) => assert_eq!(error.kind(), ErrorKind::NotFound),
    }

    // Observe the readiness gate while the real initialization runs. A
    // fallible API may report mesh data only after `is_initialized` is true.
    // The direction is one-way: readiness never returns to false.
    let (stop_tx, stop_rx) = mpsc::channel();
    let observer = thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut built_arena = false;
        loop {
            if rocketsim::loaded_mesh_modes().len() > 1 {
                assert!(
                    rocketsim::is_initialized(),
                    "mesh modes reported before readiness"
                );
            }
            if rocketsim::try_get_arena_collision_mesh_files(GameMode::Soccar).is_ok() {
                assert!(
                    rocketsim::is_initialized(),
                    "mesh files reported before readiness"
                );
            }
            if !built_arena {
                match Arena::try_new_with_config(ArenaConfig::new(GameMode::Soccar)) {
                    Ok(_) => {
                        assert!(rocketsim::is_initialized(), "arena built before readiness");
                        built_arena = true;
                    }
                    Err(error) => assert_eq!(error.kind(), ErrorKind::NotFound),
                }
            }
            if stop_rx.try_recv().is_ok() {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "initialization observer timed out"
            );
            std::hint::spin_loop();
        }
    });

    // Fixture data completes the retried initialization and publishes
    // readiness.
    rocketsim::init_from_mem([(GameMode::Soccar, soccar_mesh_files())], true).unwrap();
    stop_tx.send(()).unwrap();
    observer.join().unwrap();

    assert!(rocketsim::is_initialized());
    assert_eq!(
        rocketsim::loaded_mesh_modes(),
        vec![
            GameMode::Soccar,
            GameMode::Heatseeker,
            GameMode::Snowday,
            GameMode::TheVoid,
        ]
    );
    for mode in [GameMode::Soccar, GameMode::Heatseeker, GameMode::Snowday] {
        assert_eq!(
            rocketsim::try_get_arena_collision_mesh_files(mode)
                .unwrap()
                .len(),
            16,
            "{mode:?}"
        );
    }
    for mode in [GameMode::Hoops, GameMode::Dropshot] {
        assert_eq!(
            rocketsim::try_get_arena_collision_mesh_files(mode)
                .unwrap_err()
                .kind(),
            ErrorKind::NotFound,
            "{mode:?}"
        );
        assert_eq!(
            arena_error(&format!("{mode:?} without meshes"), ArenaConfig::new(mode)),
            ErrorKind::NotFound
        );
    }

    // A missing mode stays usable after the error: the fallible entry point
    // changes no state.
    assert_eq!(
        arena_error("retry Hoops", ArenaConfig::new(GameMode::Hoops)),
        ErrorKind::NotFound
    );
    assert!(Arena::try_new_with_config(ArenaConfig::new(GameMode::Soccar)).is_ok());
    assert!(Arena::try_new_with_config(ArenaConfig::new(GameMode::TheVoid)).is_ok());
}
