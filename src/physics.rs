use crate::config::{CENTER_X, CENTER_Y, INTERSECTION_HALF};

/// Axis-aligned box as (x, y, w, h) with (x, y) the top-left corner.
pub type Rect = (f64, f64, f64, f64);

pub fn conflict_box() -> Rect {
    (
        CENTER_X - INTERSECTION_HALF,
        CENTER_Y - INTERSECTION_HALF,
        INTERSECTION_HALF * 2.0,
        INTERSECTION_HALF * 2.0,
    )
}

/// True if the two boxes come closer than `margin` (0 = touching counts as clear).
pub fn rects_within(a: Rect, b: Rect, margin: f64) -> bool {
    a.0 < b.0 + b.2 + margin
        && b.0 < a.0 + a.2 + margin
        && a.1 < b.1 + b.3 + margin
        && b.1 < a.1 + a.3 + margin
}

pub fn velocity_from(distance: f64, time: f64) -> f64 {
    if time <= 0.0 {
        0.0
    } else {
        distance / time
    }
}
