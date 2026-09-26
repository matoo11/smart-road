// Global constants shared across modules. Keep tuning knobs here so
// physics/render/spawner never hardcode magic numbers separately.

pub const WINDOW_WIDTH: u32 = 900;
pub const WINDOW_HEIGHT: u32 = 900;

// The intersection is a square box centered on the window, spanning
// three lanes in each direction (see the ASCII diagram in the spec).
pub const LANE_WIDTH: f64 = 50.0;
pub const INTERSECTION_HALF: f64 = LANE_WIDTH * 3.0; // 3 lanes per approach

pub const CENTER_X: f64 = WINDOW_WIDTH as f64 / 2.0;
pub const CENTER_Y: f64 = WINDOW_HEIGHT as f64 / 2.0;

pub const VEHICLE_WIDTH: f64 = 30.0;
pub const VEHICLE_HEIGHT: f64 = 30.0;

// Velocity tiers in px/s. The smart intersection algorithm only ever
// assigns a vehicle one of these three speeds (spec requires >= 3).
pub const VELOCITY_SLOW: f64 = 60.0;
pub const VELOCITY_MEDIUM: f64 = 120.0;
pub const VELOCITY_FAST: f64 = 200.0;

// Minimum gap (px) two vehicles must keep between their bounding boxes.
pub const SAFE_DISTANCE: f64 = 40.0;

// Minimum time (ms) between two spawns on the same approach, so that
// holding/spamming a key doesn't stack vehicles on top of each other.
pub const SPAWN_COOLDOWN_MS: u64 = 700;

pub const FPS: u32 = 60;
pub const FRAME_TIME_MS: u32 = 1000 / FPS;
