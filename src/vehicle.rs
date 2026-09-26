use std::time::Instant;

use crate::config::*;
use crate::physics::{conflict_box, rects_within, Rect};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    North,
    South,
    East,
    West,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Route {
    Left,
    Straight,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleState {
    Approaching,
    InIntersection,
    Exiting,
}

/// The velocities the intersection can assign, as a fraction of the
/// vehicle's own cruising speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SpeedTier {
    Stop,
    Quarter,
    Half,
    Full,
}

impl SpeedTier {
    pub fn factor(self) -> f64 {
        match self {
            SpeedTier::Stop => 0.0,
            SpeedTier::Quarter => 0.25,
            SpeedTier::Half => 0.5,
            SpeedTier::Full => 1.0,
        }
    }

    /// Pick a tier from the free distance ahead of the front bumper.
    pub fn for_free_distance(free: f64) -> Self {
        if free <= STOP_GAP {
            SpeedTier::Stop
        } else if free <= QUARTER_SPEED_GAP {
            SpeedTier::Quarter
        } else if free <= HALF_SPEED_GAP {
            SpeedTier::Half
        } else {
            SpeedTier::Full
        }
    }
}

/// A lane's path: straight from the spawn point to the turn point, then a
/// snap 90-degree turn and straight on to the edge of the screen.
#[derive(Debug, Clone, Copy)]
pub struct Path {
    spawn: (f64, f64),
    start_angle: f64,
    turn_point: (f64, f64),
    turn_distance: f64,
    end_angle: f64,
}

impl Path {
    pub fn new(o: Direction, r: Route) -> Self {
        let spawn = spawn_position(o, r);
        let start_angle = start_angle(o);
        let end_angle = end_angle(o, r);

        let (turn_point, turn_distance) = if r == Route::Straight {
            (spawn, f64::INFINITY)
        } else {
            let g = exit_lane_center(o, end_angle);
            let p = match o {
                Direction::North | Direction::South => (spawn.0, g),
                Direction::East | Direction::West => (g, spawn.1),
            };
            (p, (p.0 - spawn.0).abs() + (p.1 - spawn.1).abs())
        };

        Path {
            spawn,
            start_angle,
            turn_point,
            turn_distance,
            end_angle,
        }
    }

    /// Distance from spawn until the vehicle has fully left the screen.
    pub fn length(&self) -> f64 {
        let (base, from, a) = if self.turn_distance.is_finite() {
            (self.turn_distance, self.turn_point, self.end_angle)
        } else {
            (0.0, self.spawn, self.start_angle)
        };
        let far = WINDOW_WIDTH.max(WINDOW_HEIGHT) as f64 + SIDE_VIEW_W;
        let rest = match heading_index(a) {
            0 => far - from.0,
            1 => far - from.1,
            2 => from.0 + SIDE_VIEW_W,
            _ => from.1 + SIDE_VIEW_W,
        };
        base + rest
    }

    /// Centre position and heading after travelling `d` pixels along the path.
    pub fn pose_at(&self, d: f64) -> (f64, f64, f64) {
        if d < self.turn_distance {
            let (dx, dy) = heading_vector(self.start_angle);
            (self.spawn.0 + dx * d, self.spawn.1 + dy * d, self.start_angle)
        } else {
            let (dx, dy) = heading_vector(self.end_angle);
            let rest = d - self.turn_distance;
            (
                self.turn_point.0 + dx * rest,
                self.turn_point.1 + dy * rest,
                self.end_angle,
            )
        }
    }
}

/// A reservation through the intersection. The vehicle drives at
/// `first_tier` until `switch_at`, then at `second_tier` until `zone_start`
/// (the first point where its route could touch a crossing route), then
/// crosses and leaves at its cruise speed. Choosing the two tiers and the
/// switch point lets it time its arrival to a free slot using only the
/// fixed velocities. Times are simulation seconds.
#[derive(Debug, Clone, Copy)]
pub struct Plan {
    t0: f64,
    d0: f64,
    switch_at: f64,
    zone_start: f64,
    first_tier: SpeedTier,
    second_tier: SpeedTier,
    v1: f64,
    v2: f64,
    cruise: f64,
}

impl Plan {
    /// `cruise_speed` is the vehicle's own speed, capped at its leader's
    /// cruise speed so it never closes in on it (adaptive cruise control).
    /// `switch_fraction` is how far between here and the zone the vehicle
    /// changes from the first tier to the second.
    pub fn new(
        t0: f64,
        d0: f64,
        cruise_speed: f64,
        zone_start: f64,
        (first_tier, second_tier): (SpeedTier, SpeedTier),
        switch_fraction: f64,
    ) -> Self {
        let zone_start = zone_start.max(d0);
        Plan {
            t0,
            d0,
            switch_at: d0 + (zone_start - d0) * switch_fraction,
            zone_start,
            first_tier,
            second_tier,
            v1: cruise_speed * first_tier.factor(),
            v2: cruise_speed * second_tier.factor(),
            cruise: cruise_speed,
        }
    }

    pub fn cruise_speed(&self) -> f64 {
        self.cruise
    }

    fn time_at_switch(&self) -> f64 {
        self.t0 + (self.switch_at - self.d0) / self.v1
    }

    fn time_at_zone(&self) -> f64 {
        self.time_at_switch() + (self.zone_start - self.switch_at) / self.v2
    }

    pub fn arrival(&self) -> f64 {
        self.time_at_zone()
    }

    /// When the vehicle's centre reaches path distance `s`.
    pub fn time_at(&self, s: f64) -> f64 {
        if s <= self.switch_at {
            self.t0 + (s - self.d0) / self.v1
        } else if s <= self.zone_start {
            self.time_at_switch() + (s - self.switch_at) / self.v2
        } else {
            self.time_at_zone() + (s - self.zone_start) / self.cruise
        }
    }

    /// Where the vehicle's centre should be at time `t`.
    pub fn distance_at(&self, t: f64) -> f64 {
        let (ts, tz) = (self.time_at_switch(), self.time_at_zone());
        if t <= ts {
            self.d0 + (t - self.t0).max(0.0) * self.v1
        } else if t <= tz {
            self.switch_at + (t - ts) * self.v2
        } else {
            self.zone_start + (t - tz) * self.cruise
        }
    }

    /// The velocity tier in force at path distance `d`.
    pub fn tier_at(&self, d: f64) -> SpeedTier {
        if d < self.switch_at {
            self.first_tier
        } else if d < self.zone_start {
            self.second_tier
        } else {
            SpeedTier::Full
        }
    }

    /// Path distances where the speed changes (for piecewise checks).
    pub fn breakpoints(&self) -> [f64; 2] {
        [self.switch_at, self.zone_start]
    }
}

pub struct Vehicle {
    pub id: u64,
    pub origin: Direction,
    pub route: Route,
    pub state: VehicleState,
    path: Path,

    pub x: f64,
    pub y: f64,
    pub angle: f64,

    pub base_speed: f64,
    pub tier: SpeedTier,
    pub velocity: f64,
    pub distance_traveled: f64,

    /// Path distance where this route first comes near a crossing route,
    /// and where it is clear of all of them again.
    pub zone_start: f64,
    pub zone_end: f64,
    pub path_length: f64,
    pub plan: Option<Plan>,
    pub has_stopped: bool,

    pub spawn_time: Instant,
    pub exit_time: Option<Instant>,
}

impl Vehicle {
    pub fn new(id: u64, o: Direction, r: Route, base_speed: f64) -> Self {
        let path = Path::new(o, r);
        let (x, y, angle) = path.pose_at(0.0);

        Vehicle {
            id,
            origin: o,
            route: r,
            state: VehicleState::Approaching,
            path,
            x,
            y,
            angle,
            base_speed,
            tier: SpeedTier::Full,
            velocity: base_speed,
            distance_traveled: 0.0,
            zone_start: f64::INFINITY,
            zone_end: 0.0,
            path_length: path.length(),
            plan: None,
            has_stopped: false,
            spawn_time: Instant::now(),
            exit_time: None,
        }
    }

    pub fn in_or_past_zone(&self) -> bool {
        self.distance_traveled >= self.zone_start
    }

    /// Where the vehicle's box would be after moving `step` further.
    pub fn box_after(&self, step: f64) -> Rect {
        let (x, y, a) = self.path.pose_at(self.distance_traveled + step);
        box_at(x, y, a)
    }

    pub fn advance(&mut self, step: f64) {
        self.distance_traveled += step;
        let (x, y, a) = self.path.pose_at(self.distance_traveled);
        self.x = x;
        self.y = y;
        self.angle = a;

        let in_box = rects_within(self.bounding_box(), conflict_box(), 0.0);
        self.state = match (self.state, in_box) {
            (VehicleState::Approaching, true) => VehicleState::InIntersection,
            (VehicleState::InIntersection, false) => VehicleState::Exiting,
            (s, _) => s,
        };
    }

    pub fn bounding_box(&self) -> Rect {
        box_at(self.x, self.y, self.angle)
    }

    /// How far the vehicle can move along its path before `blocked` reports
    /// that its box would hit something. Scans up to RADAR_LENGTH ahead, so
    /// the radar follows the route round a turn instead of looking straight on.
    pub fn radar_free_distance(&self, blocked: impl Fn(Rect, f64) -> bool) -> f64 {
        let mut s = RADAR_STEP;
        while s <= RADAR_LENGTH {
            if blocked(self.box_after(s), s) {
                return s - RADAR_STEP;
            }
            s += RADAR_STEP;
        }
        f64::INFINITY
    }

    /// Boxes the radar sweeps, for the debug overlay.
    pub fn radar_boxes(&self) -> Vec<Rect> {
        let mut out = Vec::new();
        let mut s = RADAR_STEP;
        while s <= RADAR_LENGTH {
            out.push(self.box_after(s));
            s += RADAR_STEP * 5.0;
        }
        out
    }

    pub fn is_out_of_bounds(&self) -> bool {
        let margin = SIDE_VIEW_W;
        self.x < -margin
            || self.x > WINDOW_WIDTH as f64 + margin
            || self.y < -margin
            || self.y > WINDOW_HEIGHT as f64 + margin
    }

    pub fn elapsed_time(&self) -> f64 {
        self.exit_time
            .unwrap_or_else(Instant::now)
            .duration_since(self.spawn_time)
            .as_secs_f64()
    }
}

const RADAR_STEP: f64 = 2.0;

/// Boxes the route occupies, sampled every `step` pixels along its path,
/// paired with the path distance of each sample.
pub fn path_samples(o: Direction, r: Route, step: f64) -> Vec<(f64, Rect)> {
    let path = Path::new(o, r);
    let total = path.length();
    let mut out = Vec::new();
    let mut d = 0.0;
    while d <= total {
        let (x, y, a) = path.pose_at(d);
        out.push((d, box_at(x, y, a)));
        d += step;
    }
    out
}

fn heading_index(a: f64) -> i64 {
    (a / 90.0).round() as i64 & 3
}

fn is_horizontal(a: f64) -> bool {
    heading_index(a) % 2 == 0
}

fn footprint(a: f64) -> (f64, f64) {
    if is_horizontal(a) {
        (SIDE_VIEW_W, SIDE_VIEW_H)
    } else {
        (FRONT_VIEW_W, FRONT_VIEW_H)
    }
}

fn box_at(x: f64, y: f64, a: f64) -> Rect {
    let (w, h) = footprint(a);
    (x - w / 2.0, y - h / 2.0, w, h)
}

fn heading_vector(a: f64) -> (f64, f64) {
    let r = a.to_radians();
    (r.cos(), r.sin())
}

pub fn lane_order(o: Direction) -> [Route; 3] {
    match o {
        Direction::North | Direction::East => [Route::Right, Route::Straight, Route::Left],
        Direction::South | Direction::West => [Route::Left, Route::Straight, Route::Right],
    }
}

fn lane_index(o: Direction, r: Route) -> f64 {
    lane_order(o)
        .iter()
        .position(|x| *x == r)
        .expect("route is always present in its own lane_order") as f64
}

pub fn lane_center(o: Direction, r: Route) -> f64 {
    let f = LANE_WIDTH * (lane_index(o, r) + 0.5);
    match o {
        Direction::North => CENTER_X - INTERSECTION_HALF + f,
        Direction::South => CENTER_X + f,
        Direction::East => CENTER_Y - INTERSECTION_HALF + f,
        Direction::West => CENTER_Y + f,
    }
}

fn spawn_position(o: Direction, r: Route) -> (f64, f64) {
    let l = lane_center(o, r);
    let off = SIDE_VIEW_W;
    match o {
        Direction::North => (l, -off),
        Direction::South => (l, WINDOW_HEIGHT as f64 + off),
        Direction::East => (WINDOW_WIDTH as f64 + off, l),
        Direction::West => (-off, l),
    }
}

fn start_angle(o: Direction) -> f64 {
    match o {
        Direction::North => 90.0,
        Direction::South => 270.0,
        Direction::East => 180.0,
        Direction::West => 0.0,
    }
}

fn end_angle(o: Direction, r: Route) -> f64 {
    match (o, r) {
        (Direction::North, Route::Right) => 180.0,
        (Direction::North, Route::Straight) => 90.0,
        (Direction::North, Route::Left) => 0.0,
        (Direction::South, Route::Right) => 0.0,
        (Direction::South, Route::Straight) => 270.0,
        (Direction::South, Route::Left) => 180.0,
        (Direction::East, Route::Right) => 270.0,
        (Direction::East, Route::Straight) => 180.0,
        (Direction::East, Route::Left) => 90.0,
        (Direction::West, Route::Left) => 270.0,
        (Direction::West, Route::Straight) => 0.0,
        (Direction::West, Route::Right) => 90.0,
    }
}

fn direction_for_heading(a: f64) -> Direction {
    match a as i32 {
        90 => Direction::North,
        270 => Direction::South,
        180 => Direction::East,
        _ => Direction::West,
    }
}

fn box_entry_coord(o: Direction) -> f64 {
    match o {
        Direction::North => CENTER_Y - INTERSECTION_HALF,
        Direction::South => CENTER_Y + INTERSECTION_HALF,
        Direction::East => CENTER_X + INTERSECTION_HALF,
        Direction::West => CENTER_X - INTERSECTION_HALF,
    }
}

/// Centre line of the lane a turning vehicle leaves on: right turns take the
/// nearest outgoing lane, left turns the far one.
fn exit_lane_center(o: Direction, end_angle: f64) -> f64 {
    let t = direction_for_heading(end_angle);
    let ord = lane_order(t);
    let en = box_entry_coord(o);

    let n = lane_center(t, ord[0]);
    let f = lane_center(t, ord[2]);
    if (n - en).abs() <= (f - en).abs() {
        n
    } else {
        f
    }
}
