use crate::vehicle::Vehicle;

/// Accumulates the metrics required by the spec, updated as vehicles
/// exit the map and whenever a safety-distance violation is detected.
pub struct Statistics {
    pub vehicles_passed: u32,
    pub max_velocity: f64,
    pub min_velocity: f64,
    pub max_time: f64,
    pub min_time: f64,
    pub close_calls: u32,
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
        }
    }

    /// Call once when a vehicle leaves the map (its final velocity and
    /// elapsed time both become part of the running max/min).
    pub fn record_exit(&mut self, vehicle: &Vehicle) {
        self.vehicles_passed += 1;

        self.max_velocity = self.max_velocity.max(vehicle.velocity);
        self.min_velocity = self.min_velocity.min(vehicle.velocity);

        let time = vehicle.elapsed_time();
        self.max_time = self.max_time.max(time);
        self.min_time = self.min_time.min(time);
    }

    pub fn record_close_call(&mut self) {
        self.close_calls += 1;
    }

    /// Text summary shown in the end-of-simulation window (Esc key).
    pub fn summary(&self) -> String {
        if self.vehicles_passed == 0 {
            return "No vehicles passed the intersection.".to_string();
        }
        format!(
            "Vehicles passed:   {}\n\
             Max velocity:      {:.1} px/s\n\
             Min velocity:      {:.1} px/s\n\
             Max time in zone:  {:.2} s\n\
             Min time in zone:  {:.2} s\n\
             Close calls:       {}",
            self.vehicles_passed,
            self.max_velocity,
            self.min_velocity,
            self.max_time,
            self.min_time,
            self.close_calls,
        )
    }
}
