use crate::physics::velocity_from;
use crate::vehicle::Vehicle;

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

    /// One line per statistic, shared by the in-game overlay, the Esc
    /// statistics window and the terminal summary.
    pub fn lines(&self) -> Vec<String> {
        let passed = self.vehicles_passed > 0;
        let or_dash = |v: f64, unit: &str| {
            if passed {
                format!("{:.1} {}", v, unit)
            } else {
                "-".to_string()
            }
        };
        vec![
            format!("Vehicles passed:  {}", self.vehicles_passed),
            format!("Had to stop:      {}", self.vehicles_stopped),
            format!("Max velocity:     {}", or_dash(self.max_velocity, "px/s")),
            format!("Min velocity:     {}", or_dash(self.min_velocity, "px/s")),
            format!("Max time:         {}", or_dash(self.max_time, "s")),
            format!("Min time:         {}", or_dash(self.min_time, "s")),
            format!("Close calls:      {}", self.close_calls),
            format!("Collisions:       {}", self.collisions),
        ]
    }

    pub fn summary(&self) -> String {
        self.lines().join("\n")
    }
}
