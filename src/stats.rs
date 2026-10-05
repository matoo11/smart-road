use crate::physics::velocity_from;
use crate::vehicle::Vehicle;

/// How a value should be coloured on the statistics screen.
#[derive(Clone, Copy)]
pub enum Tone {
    Neutral,
    Good,
    Warn,
    Bad,
}

pub struct Statistics {
    pub vehicles_passed: u32,
    pub max_velocity: f64,
    pub min_velocity: f64,
    pub max_time: f64,
    pub min_time: f64,
    pub close_calls: u32,
    pub collisions: u32,
    pub vehicles_stopped: u32,
}

impl Statistics {
    pub fn new() -> Self {
        Statistics {
            vehicles_passed: 0,
            max_velocity: f64::MIN,
            min_velocity: f64::MAX,
            max_time: f64::MIN,
            min_time: f64::MAX,
            close_calls: 0,
            collisions: 0,
            vehicles_stopped: 0,
        }
    }

    pub fn record_exit(&mut self, vehicle: &Vehicle) {
        self.vehicles_passed += 1;
        if vehicle.has_stopped {
            self.vehicles_stopped += 1;
        }

        // Average velocity over the whole trip (distance / time), not the
        // instantaneous tier at the moment the vehicle left the screen.
        let time = vehicle.elapsed_time();
        let velocity = velocity_from(vehicle.distance_traveled, time);
        self.max_velocity = self.max_velocity.max(velocity);
        self.min_velocity = self.min_velocity.min(velocity);

        self.max_time = self.max_time.max(time);
        self.min_time = self.min_time.min(time);
    }

    pub fn record_close_call(&mut self) {
        self.close_calls += 1;
    }

    pub fn record_collision(&mut self) {
        self.collisions += 1;
    }

    /// Statistics grouped for the Esc screen: (section, rows of
    /// (label, value, tone)).
    pub fn sections(&self) -> Vec<(&'static str, Vec<(&'static str, String, Tone)>)> {
        let passed = self.vehicles_passed > 0;
        let or_dash = |v: f64, unit: &str| {
            if passed {
                format!("{:.1} {}", v, unit)
            } else {
                "-".to_string()
            }
        };
        let count = |n: u32, bad: Tone| (n.to_string(), if n == 0 { Tone::Good } else { bad });
        let (close_calls, close_tone) = count(self.close_calls, Tone::Warn);
        let (collisions, collision_tone) = count(self.collisions, Tone::Bad);
        vec![
            ("TRAFFIC", vec![
                ("Vehicles passed", self.vehicles_passed.to_string(), Tone::Neutral),
                ("Had to stop", self.vehicles_stopped.to_string(), Tone::Neutral),
            ]),
            ("VELOCITY", vec![
                ("Max", or_dash(self.max_velocity, "px/s"), Tone::Neutral),
                ("Min", or_dash(self.min_velocity, "px/s"), Tone::Neutral),
            ]),
            ("TIME", vec![
                ("Max", or_dash(self.max_time, "s"), Tone::Neutral),
                ("Min", or_dash(self.min_time, "s"), Tone::Neutral),
            ]),
            ("SAFETY", vec![
                ("Close calls", close_calls, close_tone),
                ("Collisions", collisions, collision_tone),
            ]),
        ]
    }

    /// One line per statistic, for the terminal summary.
    pub fn lines(&self) -> Vec<String> {
        self.sections()
            .into_iter()
            .flat_map(|(section, rows)| {
                rows.into_iter().map(move |(label, value, _)| {
                    let name = format!("{} {}", label, section.to_lowercase());
                    let name = if label == "Max" || label == "Min" { name } else { label.to_string() };
                    format!("{:<18}{}", format!("{}:", name), value)
                })
            })
            .collect()
    }

    pub fn summary(&self) -> String {
        self.lines().join("\n")
    }
}
