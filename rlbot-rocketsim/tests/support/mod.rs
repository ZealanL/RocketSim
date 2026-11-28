use std::sync::Once;

pub fn init_meshes() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        rlbot_rocketsim::rocketsim::init(
            concat!(env!("CARGO_MANIFEST_DIR"), "/../collision_meshes"),
            true,
        )
        .expect("load collision meshes from the workspace root");
    });
}
