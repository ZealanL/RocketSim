mod ball_ray;
mod car_ray;
mod raycaster;
mod vehicle_rl;
mod wheel_info;

pub const NUM_WHEELS: usize = 4;

pub(crate) use car_ray::padded_car_ray_bounds;
pub use vehicle_rl::VehicleRL;
pub use wheel_info::WheelInfo;
