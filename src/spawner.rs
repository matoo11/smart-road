use std::time::{Duration, Instant};

use rand::seq::SliceRandom;

use crate::config::{RANDOM_SPAWN_INTERVAL_MS, SIM_SPEED};
use crate::vehicle::{Direction, Route};

/// Picks routes for new vehicles. Key presses spawn immediately (the
/// intersection manager rejects a spawn that would land on top of, or too
/// close behind, another vehicle); random mode spawns at a steady pace the
/// intersection can absorb without vehicles having to stop.
pub struct Spawner {
    pub random_mode: bool,
    last_random: Option<Instant>,
}

impl Spawner {
    pub fn new() -> Self {
        Spawner {
            random_mode: false,
            last_random: None,
        }
    }

    pub fn try_spawn(&mut self, _origin: Direction) -> Option<Route> {
        Some(random_route())
    }

    pub fn try_random_spawn(&mut self) -> Option<(Direction, Route)> {
        if !self.random_mode {
            return None;
        }
        let now = Instant::now();
        let interval = Duration::from_millis(RANDOM_SPAWN_INTERVAL_MS / SIM_SPEED as u64);
        if self.last_random.is_some_and(|t| now.duration_since(t) < interval) {
            return None;
        }
        self.last_random = Some(now);
        Some((random_direction(), random_route()))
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
