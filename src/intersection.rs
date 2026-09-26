use std::collections::HashSet;
use std::sync::OnceLock;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use crate::config::*;
use crate::physics::{conflict_box, rects_within, Rect};
use crate::stats::Statistics;
use crate::vehicle::{path_samples, Direction, Plan, Route, SpeedTier, Vehicle};

const DIRECTIONS: [Direction; 4] = [Direction::North, Direction::South, Direction::East, Direction::West];
const ROUTES: [Route; 3] = [Route::Left, Route::Straight, Route::Right];

fn lane_slot(o: Direction, r: Route) -> usize {
    let d = DIRECTIONS.iter().position(|x| *x == o).unwrap();
    let r = ROUTES.iter().position(|x| *x == r).unwrap();
    d * 3 + r
}

/// Two vehicles closer than this (box to box) count as sharing road space
/// when the conflict zones are worked out. Must stay below the 6px between
/// vehicles in neighbouring lanes, or parallel lanes register as conflicts.
const ZONE_MARGIN: f64 = 4.0;
/// Minimum time between one vehicle leaving a conflict zone and a crossing
/// vehicle entering its side of it.
const WINDOW_BUFFER: f64 = 0.15;
/// A planned vehicle this far behind schedule (before the intersection)
/// gives up its reservation and plans again.
const LATE_TOLERANCE: f64 = 1.0;
/// Speed profiles a booking can use on the approach: (first, second) tier.
const PLAN_PROFILES: [(SpeedTier, SpeedTier); 6] = [
    (SpeedTier::Full, SpeedTier::Full),
    (SpeedTier::Full, SpeedTier::Half),
    (SpeedTier::Full, SpeedTier::Quarter),
    (SpeedTier::Half, SpeedTier::Half),
    (SpeedTier::Half, SpeedTier::Quarter),
    (SpeedTier::Quarter, SpeedTier::Quarter),
];
/// How many places along the approach a two-tier profile may switch.
const SWITCH_POINTS: usize = 8;
/// Distance a follower keeps behind its leader's planned position, so its
/// radar never has to intervene.
const HEADWAY: f64 = SIDE_VIEW_W + HALF_SPEED_GAP + 4.0;
/// Within this much of the headway an unbooked follower matches its
/// leader's speed instead of closing in.
const FOLLOW_BAND: f64 = 30.0;
/// Unbooked vehicles treat their stop line as this many times closer than
/// it is, so they slow down early rather than braking at the last moment.
const UNPLANNED_CAUTION: f64 = 3.0;

struct RouteTables {
    /// zones[i][j]: stretch of route i's path (as path distances) where a
    /// vehicle on it could touch a vehicle on route j.
    zones: [[Option<(f64, f64)>; 12]; 12],
    first_start: [f64; 12],
    last_end: [f64; 12],
}

/// Conflict zones between every pair of routes, worked out once from the
/// paths the vehicles actually drive.
fn tables() -> &'static RouteTables {
    static TABLES: OnceLock<RouteTables> = OnceLock::new();
    TABLES.get_or_init(|| {
        let (bx, by, bw, bh) = conflict_box();
        let pad = SIDE_VIEW_W * 2.0;
        let near_box = (bx - pad, by - pad, bw + 2.0 * pad, bh + 2.0 * pad);

        let fine: Vec<Vec<(f64, Rect)>> = (0..12)
            .map(|k| {
                path_samples(DIRECTIONS[k / 3], ROUTES[k % 3], 1.0)
                    .into_iter()
                    .filter(|(_, b)| rects_within(*b, near_box, 0.0))
                    .collect()
            })
            .collect();

        let mut t = RouteTables {
            zones: [[None; 12]; 12],
            first_start: [f64::INFINITY; 12],
            last_end: [0.0; 12],
        };
        for i in 0..12 {
            for j in 0..12 {
                if i == j {
                    continue;
                }
                let hits = fine[i]
                    .iter()
                    .filter(|(_, a)| fine[j].iter().step_by(2).any(|(_, b)| rects_within(*a, *b, ZONE_MARGIN)));
                let mut zone: Option<(f64, f64)> = None;
                for (s, _) in hits {
                    zone = Some(match zone {
                        None => (*s, *s),
                        Some((lo, hi)) => (lo.min(*s), hi.max(*s)),
                    });
                }
                if let Some((lo, hi)) = zone {
                    let z = (lo - 1.0, hi + 1.0);
                    t.zones[i][j] = Some(z);
                    t.first_start[i] = t.first_start[i].min(z.0);
                    t.last_end[i] = t.last_end[i].max(z.1);
                }
            }
        }
        t
    })
}

#[cfg(test)]
fn paths_cross(o1: Direction, r1: Route, o2: Direction, r2: Route) -> bool {
    tables().zones[lane_slot(o1, r1)][lane_slot(o2, r2)].is_some()
}

fn same_lane(a: &Vehicle, b: &Vehicle) -> bool {
    a.origin == b.origin && a.route == b.route
}

pub struct IntersectionManager {
    pub vehicles: Vec<Vehicle>,
    next_id: u64,
    time: f64,
    rng: StdRng,
    close_call_pairs: HashSet<(u64, u64)>,
    collision_pairs: HashSet<(u64, u64)>,
}

impl IntersectionManager {
    pub fn new() -> Self {
        Self::with_rng(StdRng::from_entropy())
    }

    fn with_rng(rng: StdRng) -> Self {
        IntersectionManager {
            vehicles: Vec::new(),
            next_id: 0,
            time: 0.0,
            rng,
            close_call_pairs: HashSet::new(),
            collision_pairs: HashSet::new(),
        }
    }

    /// Spawn a vehicle unless its lane entrance is still occupied.
    pub fn spawn(&mut self, origin: Direction, route: Route) -> bool {
        let base_speed = self.rng.gen_range(BASE_SPEED_MIN..=BASE_SPEED_MAX);
        let mut vehicle = Vehicle::new(self.next_id, origin, route, base_speed);

        // Not on top of anyone, and far enough behind the previous vehicle in
        // this lane that it can plan a safe crossing straight away.
        let blocked = self.vehicles.iter().any(|v| {
            rects_within(vehicle.bounding_box(), v.bounding_box(), STOP_GAP * 2.0)
                || (same_lane(v, &vehicle) && v.distance_traveled < HEADWAY + 1.0)
        });
        if blocked {
            return false;
        }

        let slot = lane_slot(origin, route);
        vehicle.zone_start = tables().first_start[slot];
        vehicle.zone_end = tables().last_end[slot];

        self.next_id += 1;
        self.vehicles.push(vehicle);
        true
    }

    pub fn update(&mut self, dt: f64, stats: &mut Statistics) {
        let now = self.time;
        self.drop_late_plans(now);
        self.plan_crossings(now);

        self.time += dt;
        self.move_vehicles(dt, stats);
        self.detect_collisions(stats);
        self.retire_finished_vehicles(stats);
    }

    /// A vehicle that fell behind its reservation before reaching the
    /// intersection hands it back; it will slow down and plan again.
    fn drop_late_plans(&mut self, now: f64) {
        for v in &mut self.vehicles {
            if let Some(plan) = v.plan {
                if !v.in_or_past_zone() && v.distance_traveled < plan.distance_at(now) - LATE_TOLERANCE {
                    v.plan = None;
                }
            }
        }
    }

    /// Every vehicle approaching the intersection books the earliest arrival
    /// at which it reaches its conflict zones while no crossing vehicle is in
    /// them, slowing down as needed. Vehicles holding a booking keep trying
    /// for an earlier one. Oldest vehicles plan first.
    fn plan_crossings(&mut self, now: f64) {
        for i in 0..self.vehicles.len() {
            if self.vehicles[i].in_or_past_zone() {
                continue;
            }
            if let Some(plan) = self.find_plan(i, now) {
                self.vehicles[i].plan = Some(plan);
            }
        }
    }

    fn find_plan(&self, i: usize, now: f64) -> Option<Plan> {
        let me = &self.vehicles[i];
        let d = me.distance_traveled;
        if let Some(p) = me.plan {
            if p.arrival() - p.time_at(d) <= (me.zone_start - d) / p.cruise_speed() + 1e-6 {
                return None; // already heading in at full speed
            }
        }

        let leader = self
            .vehicles
            .iter()
            .filter(|o| o.id != me.id && same_lane(o, me) && o.distance_traveled > d)
            .min_by(|a, b| a.distance_traveled.total_cmp(&b.distance_traveled));
        let leader_plan = match leader {
            Some(l) => Some((l, l.plan?)),
            None => None,
        };
        let cruise = leader_plan.map_or(me.base_speed, |(_, lp)| me.base_speed.min(lp.cruise_speed()));

        let mut candidates: Vec<Plan> = Vec::new();
        for pair in PLAN_PROFILES {
            if pair.0 == pair.1 {
                candidates.push(Plan::new(now, d, cruise, me.zone_start, pair, 1.0));
            } else {
                for k in 1..SWITCH_POINTS {
                    let f = k as f64 / SWITCH_POINTS as f64;
                    candidates.push(Plan::new(now, d, cruise, me.zone_start, pair, f));
                }
            }
        }
        candidates.sort_by(|a, b| a.arrival().total_cmp(&b.arrival()));

        candidates.into_iter().find(|plan| {
            let improves = match me.plan {
                None => true,
                Some(old) => plan.arrival() < old.arrival() - 0.05 && never_behind(me, plan, &old),
            };
            improves
                && leader_plan.map_or(true, |(l, lp)| follows_safely(me, plan, l, &lp))
                && !self.clashes(i, plan)
        })
    }

    /// Does this candidate booking overlap, in time, with any crossing
    /// vehicle's booking for the zone they share?
    fn clashes(&self, i: usize, plan: &Plan) -> bool {
        let me = &self.vehicles[i];
        let mi = lane_slot(me.origin, me.route);
        self.vehicles.iter().enumerate().any(|(j, other)| {
            if j == i {
                return false;
            }
            let Some(op) = other.plan else { return false };
            let oj = lane_slot(other.origin, other.route);
            let (Some((x0, x1)), Some((y0, y1))) = (tables().zones[mi][oj], tables().zones[oj][mi]) else {
                return false;
            };
            if other.distance_traveled > y1 {
                return false;
            }
            let (a_in, a_out) = (plan.time_at(x0), plan.time_at(x1));
            let (b_in, b_out) = (op.time_at(y0), op.time_at(y1));
            a_in < b_out + WINDOW_BUFFER && b_in < a_out + WINDOW_BUFFER
        })
    }

    /// Move every vehicle one frame. Planned vehicles follow their booking
    /// exactly; unplanned ones drive by radar and stop at their line. The
    /// radar and the final clearance check stay on as safety nets.
    fn move_vehicles(&mut self, dt: f64, stats: &mut Statistics) {
        let now = self.time;
        let mut boxes: Vec<Rect> = self.vehicles.iter().map(|v| v.bounding_box()).collect();
        let planned: Vec<bool> = self.vehicles.iter().map(|v| v.plan.is_some()).collect();

        for i in 0..self.vehicles.len() {
            let me = &self.vehicles[i];
            let d = me.distance_traveled;
            let before_zone = !me.in_or_past_zone();

            // Between two booked vehicles on different lanes the bookings
            // already keep them apart, so the radar leaves them to it (the
            // clearance check below is still the emergency brake). Everything
            // else the radar watches.
            let radar_free = me.radar_free_distance(|probe, _| {
                boxes.iter().enumerate().any(|(j, other)| {
                    let relevant = !(planned[i] && planned[j]) || same_lane(me, &self.vehicles[j]);
                    j != i && relevant && rects_within(probe, *other, MIN_GAP)
                })
            });

            let (tier, mut step) = match me.plan {
                Some(plan) => {
                    let tier = plan.tier_at(d);
                    let step = (plan.distance_at(now) - d).max(0.0);
                    let cap = SpeedTier::for_free_distance(radar_free);
                    if cap < SpeedTier::Full {
                        (tier.min(cap), step.min(me.base_speed * cap.factor() * dt))
                    } else {
                        (tier, step)
                    }
                }
                None => {
                    // No booking yet: ease off well before the line (more
                    // time for a slot to open, so fewer full stops), and hang
                    // back a full headway behind the vehicle ahead at its
                    // speed so a safe booking stays possible.
                    let mut free = radar_free;
                    if before_zone {
                        free = free.min((me.zone_start - STOP_GAP - d) / UNPLANNED_CAUTION);
                    }
                    let tier = SpeedTier::for_free_distance(free);
                    let mut step = me.base_speed * tier.factor() * dt;
                    if let Some(l) = self
                        .vehicles
                        .iter()
                        .filter(|o| same_lane(o, me) && o.distance_traveled > d)
                        .min_by(|a, b| a.distance_traveled.total_cmp(&b.distance_traveled))
                    {
                        let gap = l.distance_traveled - d;
                        if gap < HEADWAY + FOLLOW_BAND {
                            let catch_up = ((gap - HEADWAY) / FOLLOW_BAND).clamp(0.0, 1.0);
                            step = step.min(l.velocity * dt + catch_up * step);
                        }
                    }
                    if before_zone {
                        // Without a booking a vehicle never enters a zone.
                        step = step.min((me.zone_start - 1.0 - d).max(0.0));
                    }
                    (tier, step)
                }
            };

            if step > 0.0 {
                let candidate = me.box_after(step);
                let blocker = (0..boxes.len()).find(|&j| j != i && rects_within(candidate, boxes[j], MIN_GAP));
                if let Some(j) = blocker {
                    step = 0.0;
                    let (a, b) = (me.id, self.vehicles[j].id);
                    if self.close_call_pairs.insert((a.min(b), a.max(b))) {
                        stats.record_close_call();
                    }
                }
            }

            let v = &mut self.vehicles[i];
            if step > 0.0 {
                v.advance(step);
                boxes[i] = v.bounding_box();
                v.tier = tier;
            } else {
                v.tier = SpeedTier::Stop;
                v.has_stopped = true;
            }
            v.velocity = step / dt;
        }
    }

    /// Independent check that the vehicles really never overlap; counted
    /// once per pair so the statistic stays meaningful.
    fn detect_collisions(&mut self, stats: &mut Statistics) {
        for i in 0..self.vehicles.len() {
            for j in (i + 1)..self.vehicles.len() {
                let (a, b) = (&self.vehicles[i], &self.vehicles[j]);
                if rects_within(a.bounding_box(), b.bounding_box(), 0.0)
                    && self.collision_pairs.insert((a.id.min(b.id), a.id.max(b.id)))
                {
                    stats.record_collision();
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

/// A follower's booking must keep it at least HEADWAY behind where its
/// leader's booking puts the leader, all the way off the screen. Both
/// timelines are piecewise linear, so checking the ends and the points
/// where either changes speed is enough.
fn follows_safely(f: &Vehicle, fp: &Plan, l: &Vehicle, lp: &Plan) -> bool {
    let lo = f.distance_traveled;
    let hi = f.path_length.min(l.path_length - HEADWAY);
    if hi <= lo {
        return true;
    }
    let [a, b] = fp.breakpoints();
    let [c, e] = lp.breakpoints();
    [lo, hi, a, b, c - HEADWAY, e - HEADWAY]
        .into_iter()
        .filter(|s| *s >= lo && *s <= hi)
        .all(|s| fp.time_at(s) >= lp.time_at(s + HEADWAY))
}

/// Switching to `new` must never put the vehicle behind where `old` said it
/// would be, or a follower that planned around `old` could catch it.
fn never_behind(v: &Vehicle, new: &Plan, old: &Plan) -> bool {
    let (lo, hi) = (v.distance_traveled, v.path_length);
    let [a, b] = new.breakpoints();
    let [c, e] = old.breakpoints();
    [lo, hi, a, b, c, e]
        .into_iter()
        .filter(|s| *s >= lo && *s <= hi)
        .all(|s| new.time_at(s) <= old.time_at(s) + 1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn right_turns_only_brush_straight_lanes() {
        // A right turn hugs the corner; the only thing it comes near is a
        // straight lane beside it when the car snaps round.
        for &o in &DIRECTIONS {
            for &o2 in &DIRECTIONS {
                for &r2 in &[Route::Left, Route::Right] {
                    if (o, Route::Right) != (o2, r2) {
                        assert!(!paths_cross(o, Route::Right, o2, r2), "{:?} right vs {:?} {:?}", o, o2, r2);
                    }
                }
            }
        }
    }

    /// Runs `total` random vehicles, trying a spawn every `spawn_every`
    /// ticks, and checks that nothing ever overlaps and everything drains.
    fn run_traffic(seed: u64, spawn_every: i64, total: u32) -> Statistics {
        let mut manager = IntersectionManager::with_rng(StdRng::seed_from_u64(seed));
        let mut stats = Statistics::new();
        let dt = 1.0 / 60.0;
        let mut rng = StdRng::seed_from_u64(seed + 1);

        let mut tiers_seen = HashSet::new();
        let mut spawned = 0;
        let mut tick = 0i64;

        loop {
            if spawned < total
                && tick % spawn_every == 0
                && manager.spawn(DIRECTIONS[rng.gen_range(0..4)], ROUTES[rng.gen_range(0..3)])
            {
                spawned += 1;
            }

            manager.update(dt, &mut stats);

            for v in &manager.vehicles {
                tiers_seen.insert(v.tier);
            }
            for i in 0..manager.vehicles.len() {
                for j in (i + 1)..manager.vehicles.len() {
                    let (a, b) = (&manager.vehicles[i], &manager.vehicles[j]);
                    assert!(
                        !rects_within(a.bounding_box(), b.bounding_box(), 0.0),
                        "collision between {} ({:?} {:?}) and {} ({:?} {:?}) at tick {}",
                        a.id, a.origin, a.route, b.id, b.origin, b.route, tick,
                    );
                }
            }

            tick += 1;
            if spawned >= total && manager.vehicles.is_empty() {
                break;
            }
            if tick >= 300_000 {
                for v in &manager.vehicles {
                    eprintln!(
                        "stuck id={} origin={:?} route={:?} x={:.1} y={:.1} d={:.1} tier={:?} plan={}",
                        v.id, v.origin, v.route, v.x, v.y, v.distance_traveled, v.tier, v.plan.is_some(),
                    );
                }
                panic!("simulation never drained - possible deadlock");
            }
        }

        assert_eq!(stats.vehicles_passed, total);
        assert_eq!(stats.collisions, 0);
        assert_eq!(stats.close_calls, 0, "safety net had to intervene");
        assert!(tiers_seen.len() >= 3, "need at least 3 velocities, saw {:?}", tiers_seen);
        eprintln!(
            "spawn_every={} ticks={} stopped={}/{} tiers={:?}",
            spawn_every, tick, stats.vehicles_stopped, total, tiers_seen
        );
        stats
    }

    #[test]
    fn flood_traffic_never_collides_or_deadlocks() {
        run_traffic(7, 1, 1000);
    }

    /// At the random-mode spawn rate every vehicle should get through by
    /// changing speed alone, without ever coming to a stop.
    #[test]
    fn random_mode_traffic_flows_without_stopping() {
        let every = (RANDOM_SPAWN_INTERVAL_MS as f64 / 1000.0 * 60.0).round() as i64;
        for seed in [11, 23, 37, 41, 53] {
            let stats = run_traffic(seed, every, 500);
            assert_eq!(stats.vehicles_stopped, 0, "seed {}: some vehicles had to stop", seed);
        }
    }
}
