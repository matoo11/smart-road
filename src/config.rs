pub const WINDOW_WIDTH: u32 = 900;
pub const WINDOW_HEIGHT: u32 = 900;

pub const LANE_WIDTH: f64 = 50.0;
pub const INTERSECTION_HALF: f64 = LANE_WIDTH * 3.0;

pub const CENTER_X: f64 = WINDOW_WIDTH as f64 / 2.0;
pub const CENTER_Y: f64 = WINDOW_HEIGHT as f64 / 2.0;

// Vehicle footprint matches the sprite drawn for each heading, so what you
// see on screen is exactly what the collision logic uses.
pub const SIDE_VIEW_W: f64 = 52.0; // heading east/west
pub const SIDE_VIEW_H: f64 = 35.0;
pub const FRONT_VIEW_W: f64 = 44.0; // heading north/south
pub const FRONT_VIEW_H: f64 = 42.0;

// Each vehicle gets a random cruising speed at spawn; the intersection then
// scales it by one of the SpeedTier factors (full / half / quarter / stop).
pub const BASE_SPEED_MIN: f64 = 50.0;
pub const BASE_SPEED_MAX: f64 = 120.0;

// Radar: how far ahead of its front bumper a vehicle looks, and the free
// distances at which it drops to half speed, quarter speed and a full stop.
pub const RADAR_LENGTH: f64 = 50.0;
pub const HALF_SPEED_GAP: f64 = 42.0;
pub const QUARTER_SPEED_GAP: f64 = 25.0;
pub const STOP_GAP: f64 = 6.0;

// Hard floor enforced on every move: vehicles never get closer than this.
pub const MIN_GAP: f64 = 2.0;

// Random mode (R) spawns one vehicle this often: about as much traffic as
// the intersection can carry while every vehicle keeps moving.
// (Measured in simulation time, so fast-forward doesn't thin out traffic.)
pub const RANDOM_SPAWN_INTERVAL_MS: u64 = 1200;

// Fast-forward: simulation steps run per rendered frame. Each step keeps the
// normal dt, so the collision logic sees exactly the same step size.
pub const SIM_SPEED: u32 = 2;

pub const FPS: u32 = 60;
pub const FRAME_TIME_MS: u32 = 1000 / FPS;
pub const MAX_DT: f64 = 1.0 / 30.0;

pub const CAR_SPRITE_PATH: &str = "assets/cars/car.png";
pub const FONT_PATH: &str = "assets/fonts/DejaVuSansMono.ttf";
