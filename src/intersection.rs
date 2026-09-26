use crate::config::*;
use crate::physics::{distance_to_box_entry, is_safe_distance};
use crate::stats::Statistics;
use crate::vehicle::{Direction, Route, Vehicle};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Tier {
    Slow,
    Medium,
    Fast,
}

impl Tier {
    fn velocity(self) -> f64 {
        match self {
            Tier::Slow => VELOCITY_SLOW,
            Tier::Medium => VELOCITY_MEDIUM,
            Tier::Fast => VELOCITY_FAST,
        }
    }
}

/// Owns every vehicle currently on the map and runs the collision-free
/// management strategy each tick: instead of traffic lights, each
/// vehicle is assigned one of the fixed velocity tiers by combining
/// two checks: is anything ahead of it in its own lane, and is the
/// shared conflict box currently occupied by traffic on another path.
pub struct IntersectionManager {
    pub vehicles: Vec<Vehicle>,
    next_id: u64,
}

impl IntersectionManager {
    pub fn new() -> Self {
        IntersectionManager {
            vehicles: Vec::new(),
            next_id: 0,
        }
    }

    pub fn spawn(&mut self, origin: Direction, route: Route) {
        let vehicle = Vehicle::new(self.next_id, origin, route);
        self.next_id += 1;
        self.vehicles.push(vehicle);
    }

    /// One simulation tick: resolve velocities, move vehicles, record
    /// stats for anything leaving, then drop anything off-screen.
    pub fn update(&mut self, dt: f64, stats: &mut Statistics) {
        self.resolve_velocities();

        for vehicle in &mut self.vehicles {
            vehicle.update(dt);
        }

        self.detect_close_calls(stats);
        self.retire_finished_vehicles(stats);
    }

    /// The core algorithm, run once per tick for every vehicle:
    ///
    /// 1. Lane following - find the nearest vehicle ahead of it on the
    ///    exact same lane (same origin *and* route, so this holds
    ///    through the turn), and slow down as the gap closes.
    /// 2. Box right-of-way - a vehicle that hasn't entered the shared
    ///    conflict box yet must ease off once it's close to the entry
    ///    line if anyone else is already inside the box on a
    ///    conflicting path. A vehicle already inside is never told to
    ///    yield here, so nothing ever stalls mid-crossing.
    ///
    /// The vehicle takes the slower of the two tiers.
    fn resolve_velocities(&mut self) {
        let snapshot: Vec<(u64, Direction, Route, f64, bool)> = self
            .vehicles
            .iter()
            .map(|v| (v.id, v.origin, v.route, v.distance_traveled, v.in_box))
            .collect();

        let occupants = snapshot.iter().filter(|(.., in_box)| *in_box).count();

        for vehicle in &mut self.vehicles {
            let mut best_gap = f64::INFINITY;
            for (other_id, other_origin, other_route, other_distance, _) in &snapshot {
                if *other_id == vehicle.id
                    || *other_origin != vehicle.origin
                    || *other_route != vehicle.route
                {
                    continue;
                }
                let gap = other_distance - vehicle.distance_traveled;
                if gap > 0.0 && gap < best_gap {
                    best_gap = gap;
                }
            }

            let follow_tier = if best_gap < SAFE_DISTANCE {
                Tier::Slow
            } else if best_gap < SAFE_DISTANCE * 2.4 {
                Tier::Medium
            } else {
                Tier::Fast
            };

            let occupants_excluding_self = occupants - usize::from(vehicle.in_box);
            let box_tier = if !vehicle.in_box
                && occupants_excluding_self > 0
                && distance_to_box_entry(vehicle.origin, vehicle.x, vehicle.y) < LANE_WIDTH * 1.8
            {
                Tier::Slow
            } else {
                Tier::Fast
            };

            vehicle.velocity = follow_tier.min(box_tier).velocity();
        }
    }

    fn detect_close_calls(&self, stats: &mut Statistics) {
        for i in 0..self.vehicles.len() {
            for j in (i + 1)..self.vehicles.len() {
                let a = &self.vehicles[i];
                let b = &self.vehicles[j];
                if !is_safe_distance(a, b) {
                    stats.record_close_call();
                }
            }
        }
    }

    fn retire_finished_vehicles(&mut self, stats: &mut Statistics) {
        let mut remaining = Vec::with_capacity(self.vehicles.len());
        for mut vehicle in self.vehicles.drain(..) {
            if vehicle.is_out_of_bounds() {
                vehicle.exit_time = Some(std::time::Instant::now());
                stats.record_exit(&vehicle);
            } else {
                remaining.push(vehicle);
            }
        }
        self.vehicles = remaining;
    }
}
