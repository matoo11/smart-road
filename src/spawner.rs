use std::collections::HashMap;
use std::time::{Duration, Instant};

use rand::seq::SliceRandom;

use crate::config::SPAWN_COOLDOWN_MS;
use crate::vehicle::{Direction, Route};

/// Debounces spawn requests per approach so holding/spamming a key
/// doesn't stack vehicles on top of each other, and drives the R
/// (continuous random) mode.
pub struct Spawner {
    last_spawn: HashMap<Direction, Instant>,
    pub random_mode: bool,
}

impl Spawner {
    pub fn new() -> Self {
        Spawner {
            last_spawn: HashMap::new(),
            random_mode: false,
        }
    }

    /// Returns Some(route) if `origin` is off cooldown, picking a
    /// uniformly random route for the new vehicle's lane.
    pub fn try_spawn(&mut self, origin: Direction) -> Option<Route> {
        let now = Instant::now();
        let cooldown = Duration::from_millis(SPAWN_COOLDOWN_MS);

        if let Some(last) = self.last_spawn.get(&origin) {
            if now.duration_since(*last) < cooldown {
                return None;
            }
        }

        self.last_spawn.insert(origin, now);
        Some(random_route())
    }

    /// Called once per tick while `random_mode` is on; internally
    /// respects the same per-approach cooldown as manual spawns.
    pub fn try_random_spawn(&mut self) -> Option<(Direction, Route)> {
        if !self.random_mode {
            return None;
        }
        let origin = random_direction();
        self.try_spawn(origin).map(|route| (origin, route))
    }
}

fn random_direction() -> Direction {
    const DIRECTIONS: [Direction; 4] = [
        Direction::North,
        Direction::South,
        Direction::East,
        Direction::West,
    ];
    *DIRECTIONS.choose(&mut rand::thread_rng()).unwrap()
}

fn random_route() -> Route {
    const ROUTES: [Route; 3] = [Route::Left, Route::Straight, Route::Right];
    *ROUTES.choose(&mut rand::thread_rng()).unwrap()
}
