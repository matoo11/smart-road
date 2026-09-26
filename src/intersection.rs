use crate::config::*;
use crate::physics::{distance_to_box_entry, is_safe_distance};
use crate::stats::Statistics;
use crate::vehicle::{Direction, Route, Vehicle, VehicleState};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Tier {
    Stop,
    Slow,
    Medium,
    Fast,
}

impl Tier {
    fn velocity(self) -> f64 {
        match self {
            Tier::Stop => VELOCITY_STOP,
            Tier::Slow => VELOCITY_SLOW,
            Tier::Medium => VELOCITY_MEDIUM,
            Tier::Fast => VELOCITY_FAST,
        }
    }
}

fn opposite(d: Direction) -> Direction {
    match d {
        Direction::North => Direction::South,
        Direction::South => Direction::North,
        Direction::East => Direction::West,
        Direction::West => Direction::East,
    }
}

fn paths_cross(o1: Direction, r1: Route, o2: Direction, r2: Route) -> bool {
    use Direction::*;
    use Route::*;

    if r1 == Right || r2 == Right || o1 == o2 {
        return false;
    }
    if opposite(o1) == o2 {
        return r1 != r2;
    }
    !matches!(
        (o1, r1, o2, r2),
        (North, Straight, East, Left)
            | (East, Left, North, Straight)
            | (North, Left, West, Straight)
            | (West, Straight, North, Left)
            | (South, Left, East, Straight)
            | (East, Straight, South, Left)
            | (South, Straight, West, Left)
            | (West, Left, South, Straight)
    )
}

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

    pub fn spawn(&mut self, origin: Direction, route: Route) -> bool {
        let blocked = self
            .vehicles
            .iter()
            .any(|v| v.origin == origin && v.route == route && v.distance_traveled < SAFE_DISTANCE);
        if blocked {
            return false;
        }

        let vehicle = Vehicle::new(self.next_id, origin, route);
        self.next_id += 1;
        self.vehicles.push(vehicle);
        true
    }

    pub fn update(&mut self, dt: f64, stats: &mut Statistics) {
        self.resolve_velocities();

        for vehicle in &mut self.vehicles {
            vehicle.update(dt);
        }

        self.detect_close_calls(stats);
        self.retire_finished_vehicles(stats);
    }

    fn resolve_velocities(&mut self) {
        const STOP_ZONE: f64 = LANE_WIDTH * 0.5 + VEHICLE_HEIGHT;
        const SLOW_ZONE: f64 = LANE_WIDTH;

        let snapshot: Vec<(u64, Direction, Route, f64, VehicleState, f64, f64)> = self
            .vehicles
            .iter()
            .map(|v| (v.id, v.origin, v.route, v.distance_traveled, v.state, v.x, v.y))
            .collect();

        for vehicle in &mut self.vehicles {
            let mut best_gap = f64::INFINITY;
            for (other_id, other_origin, other_route, other_distance, ..) in &snapshot {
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
                Tier::Stop
            } else if best_gap < SAFE_DISTANCE * 1.5 {
                Tier::Slow
            } else if best_gap < SAFE_DISTANCE * 3.0 {
                Tier::Medium
            } else {
                Tier::Fast
            };

            let must_yield_to = |id: u64, o: Direction, r: Route, state: VehicleState, x: f64, y: f64| {
                if id == vehicle.id || !paths_cross(vehicle.origin, vehicle.route, o, r) {
                    return false;
                }
                match state {
                    VehicleState::InIntersection => true,
                    VehicleState::Approaching => {
                        id < vehicle.id && distance_to_box_entry(o, x, y) < STOP_ZONE
                    }
                    VehicleState::Exiting => false,
                }
            };

            let box_tier = if vehicle.state != VehicleState::Approaching
                || !snapshot
                    .iter()
                    .any(|(id, o, r, _, state, x, y)| must_yield_to(*id, *o, *r, *state, *x, *y))
            {
                Tier::Fast
            } else {
                let entry_gap = distance_to_box_entry(vehicle.origin, vehicle.x, vehicle.y);
                if entry_gap < STOP_ZONE {
                    Tier::Stop
                } else if entry_gap < SLOW_ZONE {
                    Tier::Slow
                } else {
                    Tier::Fast
                }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::{Direction, Route};

    fn boxes_overlap(a: &Vehicle, b: &Vehicle) -> bool {
        let (ax, ay, aw, ah) = a.bounding_box();
        let (bx, by, bw, bh) = b.bounding_box();
        ax < bx + bw && bx < ax + aw && ay < by + bh && by < ay + ah
    }

    #[test]
    #[ignore]
    fn generate_conflict_table() {
        let dirs = [Direction::North, Direction::South, Direction::East, Direction::West];
        let routes = [Route::Left, Route::Straight, Route::Right];
        let lanes: Vec<(Direction, Route)> = dirs.iter().flat_map(|&d| routes.iter().map(move |&r| (d, r))).collect();

        let dt = 1.0 / 60.0;
        let run_ticks = 400;

        let closest_approach = |lane_a: (Direction, Route), lane_b: (Direction, Route), offset_ticks: i32| -> f64 {
            let mut a = Vehicle::new(0, lane_a.0, lane_a.1);
            let mut b = Vehicle::new(1, lane_b.0, lane_b.1);
            a.velocity = VELOCITY_FAST;
            b.velocity = VELOCITY_FAST;

            let start = offset_ticks.min(0);
            let end = run_ticks.max(offset_ticks + run_ticks);

            let mut min_dist = f64::INFINITY;
            for global_tick in start..end {
                let a_tick = global_tick;
                let b_tick = global_tick - offset_ticks;
                let a_active = a_tick >= 0 && a_tick < run_ticks;
                let b_active = b_tick >= 0 && b_tick < run_ticks;

                if a_active {
                    a.update(dt);
                }
                if b_active {
                    b.update(dt);
                }
                if a_active && b_active {
                    let dist = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt();
                    if dist < min_dist {
                        min_dist = dist;
                    }
                }
            }
            min_dist
        };

        for i in 0..lanes.len() {
            for j in (i + 1)..lanes.len() {
                let (oa, ra) = lanes[i];
                let (ob, rb) = lanes[j];

                let mut worst = f64::INFINITY;
                for offset_ticks in -300..=300 {
                    let d = closest_approach((oa, ra), (ob, rb), offset_ticks);
                    if d < worst {
                        worst = d;
                    }
                }

                let safe = worst >= SAFE_DISTANCE;
                println!(
                    "({:?},{:?}) vs ({:?},{:?}): closest={:.1}px -> {}",
                    oa, ra, ob, rb, worst, if safe { "SAFE" } else { "conflict" }
                );
            }
        }
    }

    #[test]
    fn no_collisions_under_heavy_random_traffic() {
        let dirs = [Direction::North, Direction::South, Direction::East, Direction::West];
        let routes = [Route::Left, Route::Straight, Route::Right];

        let mut manager = IntersectionManager::new();
        let mut stats = Statistics::new();
        let dt = 1.0 / 60.0;

        let mut rng: u64 = 0x2545F4914F6CDD1D;
        let mut next_roll = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng
        };

        let cooldown_ticks = (SPAWN_COOLDOWN_MS as f64 / 1000.0 / dt) as i64;
        let mut last_spawn_tick = [-cooldown_ticks; 4];

        let total_spawns = 1000;
        let mut spawned = 0;
        let mut tick = 0u32;

        loop {
            if spawned < total_spawns {
                let roll = next_roll();
                let d = (roll as usize) % 4;
                if tick as i64 - last_spawn_tick[d] >= cooldown_ticks {
                    last_spawn_tick[d] = tick as i64;
                    if manager.spawn(dirs[d], routes[(roll as usize / 4) % 3]) {
                        spawned += 1;
                    }
                }
            }

            manager.resolve_velocities();
            for v in &mut manager.vehicles {
                v.update(dt);
            }

            for i in 0..manager.vehicles.len() {
                for j in (i + 1)..manager.vehicles.len() {
                    if boxes_overlap(&manager.vehicles[i], &manager.vehicles[j]) {
                        for v in &manager.vehicles {
                            eprintln!(
                                "id={} origin={:?} route={:?} in_box={} x={:.2} y={:.2} v={:.1} d={:.2}",
                                v.id, v.origin, v.route, v.in_box, v.x, v.y, v.velocity, v.distance_traveled,
                            );
                        }
                        panic!(
                            "collision between vehicles {} and {} at tick {}",
                            manager.vehicles[i].id,
                            manager.vehicles[j].id,
                            tick,
                        );
                    }
                }
            }

            manager.retire_finished_vehicles(&mut stats);

            tick += 1;
            if spawned >= total_spawns && manager.vehicles.is_empty() {
                break;
            }
            if tick >= 150_000 {
                for v in &manager.vehicles {
                    eprintln!(
                        "stuck id={} origin={:?} route={:?} in_box={} x={:.1} y={:.1} v={:.1} d={:.1}",
                        v.id, v.origin, v.route, v.in_box, v.x, v.y, v.velocity, v.distance_traveled,
                    );
                }
                panic!("simulation never drained - possible deadlock");
            }
        }

        assert_eq!(stats.vehicles_passed, total_spawns);
    }
}
