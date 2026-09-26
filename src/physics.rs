use crate::config::{CENTER_X, CENTER_Y, INTERSECTION_HALF, SAFE_DISTANCE};
use crate::vehicle::{Direction, Vehicle};

/// Euclidean distance between two vehicles' centers.
pub fn distance_between(a: &Vehicle, b: &Vehicle) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

/// True when the gap between two vehicles is at or above the safety
/// threshold. Used both to throttle velocity and to flag close calls.
pub fn is_safe_distance(a: &Vehicle, b: &Vehicle) -> bool {
    distance_between(a, b) >= SAFE_DISTANCE
}

/// True while a point sits inside the shared conflict box (the square
/// where all four approaches overlap and no traffic light exists to
/// arbitrate).
pub fn in_conflict_box(x: f64, y: f64) -> bool {
    (x - CENTER_X).abs() <= INTERSECTION_HALF && (y - CENTER_Y).abs() <= INTERSECTION_HALF
}

/// Signed distance (px) from a point to the conflict box's near edge,
/// along the vehicle's own approach. Positive while still outside the
/// box, <= 0 once at or past the entry line.
pub fn distance_to_box_entry(origin: Direction, x: f64, y: f64) -> f64 {
    match origin {
        Direction::North => (CENTER_Y - INTERSECTION_HALF) - y,
        Direction::South => y - (CENTER_Y + INTERSECTION_HALF),
        Direction::East => x - (CENTER_X + INTERSECTION_HALF),
        Direction::West => (CENTER_X - INTERSECTION_HALF) - x,
    }
}

/// velocity = distance / time, exposed as a helper for stats/debug
/// so the relationship stays in one place.
pub fn velocity_from(distance: f64, time: f64) -> f64 {
    if time <= 0.0 {
        0.0
    } else {
        distance / time
    }
}
