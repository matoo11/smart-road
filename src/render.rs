use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::Canvas;
use sdl2::video::Window;

use crate::config::*;
use crate::vehicle::{Route, Vehicle};

const GRASS_COLOR: Color = Color::RGB(30, 32, 38);
const ROAD_COLOR: Color = Color::RGB(48, 48, 52);
const CONFLICT_ZONE_COLOR: Color = Color::RGB(58, 58, 64);
const CURB_COLOR: Color = Color::RGB(150, 148, 140);
const LANE_DASH_COLOR: Color = Color::RGB(220, 220, 210);
const MEDIAN_COLOR: Color = Color::RGB(224, 178, 62);

const VEHICLE_OUTLINE_COLOR: Color = Color::RGB(15, 15, 18);
const WINDSHIELD_COLOR: Color = Color::RGB(196, 224, 240);

const COLOR_LEFT: Color = Color::RGB(224, 122, 63);
const COLOR_STRAIGHT: Color = Color::RGB(66, 145, 214);
const COLOR_RIGHT: Color = Color::RGB(87, 179, 122);

/// Thin wrapper around the sdl2 canvas. Roads/vehicles are drawn with
/// primitives (rects/lines) so the simulation looks right with zero
/// image assets; swap draw_vehicle's fill_rect calls for texture blits
/// once sprites are added (see assets/README.md).
pub struct Renderer {
    pub canvas: Canvas<Window>,
}

impl Renderer {
    pub fn new(canvas: Canvas<Window>) -> Result<Self, String> {
        Ok(Renderer { canvas })
    }

    pub fn clear(&mut self) {
        self.canvas.set_draw_color(GRASS_COLOR);
        self.canvas.clear();
    }

    pub fn draw_roads(&mut self) {
        let half = INTERSECTION_HALF as i32;

        self.canvas.set_draw_color(ROAD_COLOR);
        self.canvas
            .fill_rect(Rect::new(CENTER_X as i32 - half, 0, (half * 2) as u32, WINDOW_HEIGHT))
            .ok();
        self.canvas
            .fill_rect(Rect::new(0, CENTER_Y as i32 - half, WINDOW_WIDTH, (half * 2) as u32))
            .ok();

        self.draw_curbs(half);
        self.draw_conflict_zone(half);
        self.draw_lane_markings(half);
        self.draw_medians(half);
    }

    /// Light concrete strips along the grass/asphalt boundary so the
    /// road edge reads clearly against the grass.
    fn draw_curbs(&mut self, half: i32) {
        self.canvas.set_draw_color(CURB_COLOR);
        const CURB: u32 = 3;

        for x in [CENTER_X as i32 - half - CURB as i32, CENTER_X as i32 + half] {
            self.canvas.fill_rect(Rect::new(x, 0, CURB, WINDOW_HEIGHT)).ok();
        }
        for y in [CENTER_Y as i32 - half - CURB as i32, CENTER_Y as i32 + half] {
            self.canvas.fill_rect(Rect::new(0, y, WINDOW_WIDTH, CURB)).ok();
        }
    }

    /// Subtly-shaded square marking the shared conflict zone in the
    /// middle of the crossing, where the smart-intersection algorithm
    /// has to negotiate right-of-way instead of a traffic light.
    fn draw_conflict_zone(&mut self, half: i32) {
        self.canvas.set_draw_color(CONFLICT_ZONE_COLOR);
        self.canvas
            .fill_rect(Rect::new(
                CENTER_X as i32 - half,
                CENTER_Y as i32 - half,
                (half * 2) as u32,
                (half * 2) as u32,
            ))
            .ok();
    }

    /// Dashed white lines between same-direction lanes, skipped across
    /// the conflict zone itself. Each approach is a 3-lane half of its
    /// road (North/East vs. South/West sit in opposite halves), so
    /// there are 2 interior dividers per half - 8 in total.
    fn draw_lane_markings(&mut self, half: i32) {
        self.canvas.set_draw_color(LANE_DASH_COLOR);

        for lane in 1..3 {
            let offset = lane * LANE_WIDTH as i32;

            // Vertical dividers: left half = North-origin lanes, right half = South-origin lanes.
            for x in [CENTER_X as i32 - half + offset, CENTER_X as i32 + offset] {
                self.draw_dashed_vertical(x, 0, CENTER_Y as i32 - half);
                self.draw_dashed_vertical(x, CENTER_Y as i32 + half, WINDOW_HEIGHT as i32);
            }

            // Horizontal dividers: top half = East-origin lanes, bottom half = West-origin lanes.
            for y in [CENTER_Y as i32 - half + offset, CENTER_Y as i32 + offset] {
                self.draw_dashed_horizontal(y, 0, CENTER_X as i32 - half);
                self.draw_dashed_horizontal(y, CENTER_X as i32 + half, WINDOW_WIDTH as i32);
            }
        }
    }

    /// Solid yellow median separating the two opposing traffic groups
    /// on each approach (e.g. northbound vs. southbound halves).
    fn draw_medians(&mut self, half: i32) {
        self.canvas.set_draw_color(MEDIAN_COLOR);
        const MEDIAN: u32 = 2;

        self.canvas
            .fill_rect(Rect::new(CENTER_X as i32 - MEDIAN as i32 / 2, 0, MEDIAN, CENTER_Y as u32 - half as u32))
            .ok();
        self.canvas
            .fill_rect(Rect::new(
                CENTER_X as i32 - MEDIAN as i32 / 2,
                CENTER_Y as i32 + half,
                MEDIAN,
                WINDOW_HEIGHT - (CENTER_Y as u32 + half as u32),
            ))
            .ok();

        self.canvas
            .fill_rect(Rect::new(0, CENTER_Y as i32 - MEDIAN as i32 / 2, CENTER_X as u32 - half as u32, MEDIAN))
            .ok();
        self.canvas
            .fill_rect(Rect::new(
                CENTER_X as i32 + half,
                CENTER_Y as i32 - MEDIAN as i32 / 2,
                WINDOW_WIDTH - (CENTER_X as u32 + half as u32),
                MEDIAN,
            ))
            .ok();
    }

    fn draw_dashed_vertical(&mut self, x: i32, y_start: i32, y_end: i32) {
        const DASH: i32 = 14;
        const GAP: i32 = 10;
        let mut y = y_start;
        while y < y_end {
            let len = DASH.min(y_end - y);
            self.canvas.fill_rect(Rect::new(x, y, 2, len as u32)).ok();
            y += DASH + GAP;
        }
    }

    fn draw_dashed_horizontal(&mut self, y: i32, x_start: i32, x_end: i32) {
        const DASH: i32 = 14;
        const GAP: i32 = 10;
        let mut x = x_start;
        while x < x_end {
            let len = DASH.min(x_end - x);
            self.canvas.fill_rect(Rect::new(x, y, len as u32, 2)).ok();
            x += DASH + GAP;
        }
    }

    /// Draws a vehicle as a colored body (color = route, so you can
    /// see left/straight/right turns at a glance) with a dark outline
    /// and a small "windshield" indicating the front/heading.
    pub fn draw_vehicle(&mut self, vehicle: &Vehicle) {
        let (x, y, w, h) = vehicle.bounding_box();
        let rect = Rect::new(x as i32, y as i32, w as u32, h as u32);

        self.canvas.set_draw_color(route_color(vehicle.route));
        self.canvas.fill_rect(rect).ok();
        self.canvas.set_draw_color(VEHICLE_OUTLINE_COLOR);
        self.canvas.draw_rect(rect).ok();

        let (dx, dy) = vehicle.heading_vector();
        let front_offset = VEHICLE_WIDTH.min(VEHICLE_HEIGHT) * 0.28;
        let ws = 10.0;
        let wx = vehicle.x + dx * front_offset - ws / 2.0;
        let wy = vehicle.y + dy * front_offset - ws / 2.0;

        self.canvas.set_draw_color(WINDSHIELD_COLOR);
        self.canvas
            .fill_rect(Rect::new(wx as i32, wy as i32, ws as u32, ws as u32))
            .ok();
    }

    pub fn present(&mut self) {
        self.canvas.present();
    }
}

fn route_color(route: Route) -> Color {
    match route {
        Route::Left => COLOR_LEFT,
        Route::Straight => COLOR_STRAIGHT,
        Route::Right => COLOR_RIGHT,
    }
}
