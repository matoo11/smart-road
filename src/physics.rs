use crate::config::{CENTER_X, CENTER_Y, INTERSECTION_HALF, SAFE_DISTANCE};
use crate::vehicle::{Direction, Vehicle};

pub fn distance_between(a: &Vehicle, b: &Vehicle) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

pub fn is_safe_distance(a: &Vehicle, b: &Vehicle) -> bool {
    distance_between(a, b) >= SAFE_DISTANCE
}

pub fn in_conflict_box(x: f64, y: f64) -> bool {
    (x - CENTER_X).abs() <= INTERSECTION_HALF && (y - CENTER_Y).abs() <= INTERSECTION_HALF
}

pub fn distance_to_box_entry(origin: Direction, x: f64, y: f64) -> f64 {
    match origin {
        Direction::North => (CENTER_Y - INTERSECTION_HALF) - y,
        Direction::South => y - (CENTER_Y + INTERSECTION_HALF),
        Direction::East => x - (CENTER_X + INTERSECTION_HALF),
        Direction::West => (CENTER_X - INTERSECTION_HALF) - x,
    }
}

pub fn velocity_from(distance: f64, time: f64) -> f64 {
    if time <= 0.0 {
        0.0
    } else {
        distance / time
    }
}
