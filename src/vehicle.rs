use std::time::Instant;

use crate::config::*;
use crate::physics::in_conflict_box;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    North,
    South,
    East,
    West,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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

pub struct Vehicle {
    pub id: u64,
    pub origin: Direction,
    pub route: Route,
    pub state: VehicleState,

    pub x: f64,
    pub y: f64,
    pub angle: f64,

    a0: f64,
    s: f64,
    m: f64,
    l: f64,
    d: f64,
    pub in_box: bool,

    pub velocity: f64,
    pub distance_traveled: f64,

    pub spawn_time: Instant,
    pub exit_time: Option<Instant>,
}

impl Vehicle {
    pub fn new(id: u64, o: Direction, r: Route) -> Self {
        let (x, y) = spawn_position(o, r);
        let a = start_angle(o);
        let b = end_angle(o, r);
        let diff = normalize_angle_diff(b - a);

        Vehicle {
            id,
            origin: o,
            route: r,
            state: VehicleState::Approaching,
            x,
            y,
            angle: a,
            a0: a,
            s: diff.signum(),
            m: diff.abs(),
            l: required_turn_arc(o, b),
            d: 0.0,
            in_box: false,
            velocity: VELOCITY_MEDIUM,
            distance_traveled: 0.0,
            spawn_time: Instant::now(),
            exit_time: None,
        }
    }

    pub fn update(&mut self, dt: f64) {
        let step = self.velocity * dt;

        if in_conflict_box(self.x, self.y) {
            if !self.in_box {
                self.in_box = true;
                self.state = VehicleState::InIntersection;
            }
        } else if self.in_box {
            self.in_box = false;
            self.state = VehicleState::Exiting;
        }
        if self.in_box && self.d < self.l {
            self.d = (self.d + step).min(self.l);
        }

        let p = if self.m == 0.0 {
            0.0
        } else {
            (self.d / self.l).min(1.0)
        };
        self.angle = self.a0 + self.s * self.m * p;

        let (dx, dy) = self.heading_vector();
        self.x += dx * step;
        self.y += dy * step;
        self.distance_traveled += step;
    }

    pub fn heading_vector(&self) -> (f64, f64) {
        let r = self.angle.to_radians();
        (r.cos(), r.sin())
    }

    pub fn bounding_box(&self) -> (f64, f64, f64, f64) {
        (
            self.x - VEHICLE_WIDTH / 2.0,
            self.y - VEHICLE_HEIGHT / 2.0,
            VEHICLE_WIDTH,
            VEHICLE_HEIGHT,
        )
    }

    pub fn is_out_of_bounds(&self) -> bool {
        self.x < -VEHICLE_WIDTH
            || self.x > WINDOW_WIDTH as f64 + VEHICLE_WIDTH
            || self.y < -VEHICLE_HEIGHT
            || self.y > WINDOW_HEIGHT as f64 + VEHICLE_HEIGHT
    }

    pub fn elapsed_time(&self) -> f64 {
        self.exit_time
            .unwrap_or_else(Instant::now)
            .duration_since(self.spawn_time)
            .as_secs_f64()
    }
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

pub fn route_letter(r: Route) -> char {
    match r {
        Route::Right => 'r',
        Route::Straight => 's',
        Route::Left => 'l',
    }
}

fn spawn_position(o: Direction, r: Route) -> (f64, f64) {
    let l = lane_center(o, r);
    match o {
        Direction::North => (l, -VEHICLE_HEIGHT),
        Direction::South => (l, WINDOW_HEIGHT as f64 + VEHICLE_HEIGHT),
        Direction::East => (WINDOW_WIDTH as f64 + VEHICLE_WIDTH, l),
        Direction::West => (-VEHICLE_WIDTH, l),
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

fn required_turn_arc(o: Direction, e: f64) -> f64 {
    let t = direction_for_heading(e);
    let ord = lane_order(t);
    let en = box_entry_coord(o);

    let n = lane_center(t, ord[0]);
    let f = lane_center(t, ord[2]);
    let g = if (n - en).abs() <= (f - en).abs() { n } else { f };

    let d = (g - en).abs();
    (d * std::f64::consts::FRAC_PI_2).max(LANE_WIDTH * 0.5)
}

fn normalize_angle_diff(mut a: f64) -> f64 {
    while a > 180.0 {
        a -= 360.0;
    }
    while a <= -180.0 {
        a += 360.0;
    }
    a
}
