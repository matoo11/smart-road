pub const WINDOW_WIDTH: u32 = 900;
pub const WINDOW_HEIGHT: u32 = 900;

pub const LANE_WIDTH: f64 = 50.0;
pub const INTERSECTION_HALF: f64 = LANE_WIDTH * 3.0;

pub const CENTER_X: f64 = WINDOW_WIDTH as f64 / 2.0;
pub const CENTER_Y: f64 = WINDOW_HEIGHT as f64 / 2.0;

pub const VEHICLE_WIDTH: f64 = 30.0;
pub const VEHICLE_HEIGHT: f64 = 30.0;

pub const VELOCITY_STOP: f64 = 0.0;
pub const VELOCITY_SLOW: f64 = 60.0;
pub const VELOCITY_MEDIUM: f64 = 120.0;
pub const VELOCITY_FAST: f64 = 200.0;

pub const SAFE_DISTANCE: f64 = 40.0;

pub const SPAWN_COOLDOWN_MS: u64 = 700;

pub const FPS: u32 = 60;
pub const FRAME_TIME_MS: u32 = 1000 / FPS;

pub const CAR_SPRITE_PATH: &str = "assets/cars/car.png";
