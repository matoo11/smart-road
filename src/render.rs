use sdl2::image::LoadTexture;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::{BlendMode, Canvas, Texture, TextureCreator};
use sdl2::ttf::{Font, Sdl2TtfContext};
use sdl2::video::{Window, WindowContext};

use crate::config::*;
use crate::physics;
use crate::stats::{Statistics, Tone};
use crate::vehicle::Vehicle;

const GRASS_COLOR: Color = Color::RGB(30, 32, 38);
const ROAD_COLOR: Color = Color::RGB(48, 48, 52);
const CONFLICT_ZONE_COLOR: Color = Color::RGB(58, 58, 64);
const CURB_COLOR: Color = Color::RGB(150, 148, 140);
const LANE_DASH_COLOR: Color = Color::RGB(220, 220, 210);
const MEDIAN_COLOR: Color = Color::RGB(224, 178, 62);
const TEXT_COLOR: Color = Color::RGB(235, 235, 235);
const HUD_COLOR: Color = Color::RGB(255, 90, 80);
const PANEL_COLOR: Color = Color::RGBA(0, 0, 0, 170);
const PANEL_BG_COLOR: Color = Color::RGB(36, 39, 47);
const TILE_COLOR: Color = Color::RGB(46, 50, 60);
const DIVIDER_COLOR: Color = Color::RGB(64, 68, 80);
const LABEL_COLOR: Color = Color::RGB(160, 164, 176);
const MUTED_COLOR: Color = Color::RGB(120, 124, 136);
const GOOD_COLOR: Color = Color::RGB(110, 200, 120);
const WARN_COLOR: Color = Color::RGB(240, 180, 70);
const BAD_COLOR: Color = Color::RGB(255, 90, 80);
const DEBUG_BOX_COLOR: Color = Color::RGBA(0, 255, 0, 80);
const DEBUG_RADAR_COLOR: Color = Color::RGBA(255, 0, 0, 40);
const DEBUG_ZONE_COLOR: Color = Color::RGBA(255, 255, 0, 25);

struct CarSprite {
    src: Rect,
    dst_w: u32,
    dst_h: u32,
}

// Drawn at exactly the vehicle's collision footprint (see config.rs).
fn car_sprite(angle: f64) -> CarSprite {
    let side = (SIDE_VIEW_W as u32, SIDE_VIEW_H as u32);
    let front = (FRONT_VIEW_W as u32, FRONT_VIEW_H as u32);
    let (src, (dst_w, dst_h)) = match (angle / 90.0).round() as i64 & 3 {
        0 => (Rect::new(1, 177, 87, 58), side),
        1 => (Rect::new(1, 15, 78, 74), front),
        2 => (Rect::new(1, 104, 87, 58), side),
        _ => (Rect::new(1, 250, 78, 74), front),
    };
    CarSprite { src, dst_w, dst_h }
}

pub struct Renderer<'a> {
    pub canvas: Canvas<Window>,
    texture_creator: &'a TextureCreator<WindowContext>,
    car_texture: Texture<'a>,
    font: Font<'a, 'static>,
    title_font: Font<'a, 'static>,
}

impl<'a> Renderer<'a> {
    pub fn new(
        mut canvas: Canvas<Window>,
        texture_creator: &'a TextureCreator<WindowContext>,
        ttf: &'a Sdl2TtfContext,
    ) -> Result<Self, String> {
        canvas.set_blend_mode(BlendMode::Blend);
        let car_texture = texture_creator.load_texture(CAR_SPRITE_PATH)?;
        let font = ttf.load_font(FONT_PATH, 16)?;
        let title_font = ttf.load_font(FONT_PATH, 34)?;
        Ok(Renderer {
            canvas,
            texture_creator,
            car_texture,
            font,
            title_font,
        })
    }

    fn text_width(&self, text: &str, title: bool) -> i32 {
        let font = if title { &self.title_font } else { &self.font };
        font.size_of(text).map(|(w, _)| w as i32).unwrap_or(0)
    }

    fn draw_text_centered(&mut self, text: &str, y: i32, color: Color, title: bool) {
        let x = CENTER_X as i32 - self.text_width(text, title) / 2;
        self.draw_text(text, x, y, color, title).ok();
    }

    fn draw_text_right(&mut self, text: &str, right: i32, y: i32, color: Color) {
        let x = right - self.text_width(text, false);
        self.draw_text(text, x, y, color, false).ok();
    }

    fn draw_text(&mut self, text: &str, x: i32, y: i32, color: Color, title: bool) -> Result<(), String> {
        let font = if title { &self.title_font } else { &self.font };
        let surface = font.render(text).blended(color).map_err(|e| e.to_string())?;
        let texture = self
            .texture_creator
            .create_texture_from_surface(&surface)
            .map_err(|e| e.to_string())?;
        let q = texture.query();
        self.canvas.copy(&texture, None, Rect::new(x, y, q.width, q.height))
    }

    /// Controls hint only; statistics are shown on the Esc screen.
    pub fn draw_hud(&mut self, fps: f64, random_mode: bool) {
        let lines = [
            format!("FPS: {:.0}", fps),
            format!("Random (R): {}", if random_mode { "on" } else { "off" }),
            "P pause  D debug  Esc stats".to_string(),
        ];

        self.canvas.set_draw_color(PANEL_COLOR);
        self.canvas.fill_rect(Rect::new(6, 6, 300, lines.len() as u32 * 20 + 10)).ok();
        for (i, line) in lines.iter().enumerate() {
            self.draw_text(line, 14, 12 + i as i32 * 20, HUD_COLOR, false).ok();
        }
    }

    pub fn draw_paused(&mut self) {
        self.draw_text("PAUSED - press P to continue", CENTER_X as i32 - 250, CENTER_Y as i32 - 20, TEXT_COLOR, true)
            .ok();
    }

    /// Collision boxes (green), radar sweep (red) and the conflict zone (yellow).
    pub fn draw_debug(&mut self, vehicles: &[Vehicle]) {
        let to_rect = |r: physics::Rect| Rect::new(r.0 as i32, r.1 as i32, r.2 as u32, r.3 as u32);

        self.canvas.set_draw_color(DEBUG_ZONE_COLOR);
        self.canvas.fill_rect(to_rect(physics::conflict_box())).ok();

        for v in vehicles {
            self.canvas.set_draw_color(DEBUG_RADAR_COLOR);
            for r in v.radar_boxes() {
                self.canvas.fill_rect(to_rect(r)).ok();
            }
            self.canvas.set_draw_color(DEBUG_BOX_COLOR);
            self.canvas.fill_rect(to_rect(v.bounding_box())).ok();
        }
    }

    /// The end-of-simulation statistics window shown after Esc: a centred
    /// panel with one tile per group of statistics.
    pub fn draw_stats_screen(&mut self, stats: &Statistics) {
        const PANEL_W: i32 = 600;
        const PANEL_H: i32 = 470;
        const PAD: i32 = 30;
        const GAP: i32 = 20;
        const TILE_W: i32 = (PANEL_W - PAD * 2 - GAP) / 2;
        const TILE_H: i32 = 130;

        self.canvas.set_draw_color(GRASS_COLOR);
        self.canvas.clear();

        let left = CENTER_X as i32 - PANEL_W / 2;
        let top = CENTER_Y as i32 - PANEL_H / 2;
        self.canvas.set_draw_color(PANEL_BG_COLOR);
        self.canvas.fill_rect(Rect::new(left, top, PANEL_W as u32, PANEL_H as u32)).ok();
        self.canvas.set_draw_color(MEDIAN_COLOR);
        self.canvas.fill_rect(Rect::new(left, top, PANEL_W as u32, 4)).ok();

        self.draw_text_centered("Statistics", top + 22, TEXT_COLOR, true);
        self.draw_text_centered("Simulation ended", top + 66, MUTED_COLOR, false);
        self.canvas.set_draw_color(DIVIDER_COLOR);
        self.canvas.fill_rect(Rect::new(left + PAD, top + 98, (PANEL_W - PAD * 2) as u32, 1)).ok();

        for (i, (section, rows)) in stats.sections().iter().enumerate() {
            let tx = left + PAD + (i as i32 % 2) * (TILE_W + GAP);
            let ty = top + 116 + (i as i32 / 2) * (TILE_H + GAP);

            self.canvas.set_draw_color(TILE_COLOR);
            self.canvas.fill_rect(Rect::new(tx, ty, TILE_W as u32, TILE_H as u32)).ok();
            self.canvas.set_draw_color(MEDIAN_COLOR);
            self.canvas.fill_rect(Rect::new(tx, ty, 3, TILE_H as u32)).ok();

            self.draw_text(section, tx + 18, ty + 14, MEDIAN_COLOR, false).ok();
            for (r, (label, value, tone)) in rows.iter().enumerate() {
                let y = ty + 52 + r as i32 * 36;
                let color = match tone {
                    Tone::Neutral => TEXT_COLOR,
                    Tone::Good => GOOD_COLOR,
                    Tone::Warn => WARN_COLOR,
                    Tone::Bad => BAD_COLOR,
                };
                self.draw_text(label, tx + 18, y, LABEL_COLOR, false).ok();
                self.draw_text_right(value, tx + TILE_W - 18, y, color);
            }
        }

        self.draw_text_centered("Press Esc again to exit", top + PANEL_H - 40, MUTED_COLOR, false);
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

    fn draw_lane_markings(&mut self, half: i32) {
        self.canvas.set_draw_color(LANE_DASH_COLOR);

        for lane in 1..3 {
            let offset = lane * LANE_WIDTH as i32;

            for x in [CENTER_X as i32 - half + offset, CENTER_X as i32 + offset] {
                self.draw_dashed_vertical(x, 0, CENTER_Y as i32 - half);
                self.draw_dashed_vertical(x, CENTER_Y as i32 + half, WINDOW_HEIGHT as i32);
            }

            for y in [CENTER_Y as i32 - half + offset, CENTER_Y as i32 + offset] {
                self.draw_dashed_horizontal(y, 0, CENTER_X as i32 - half);
                self.draw_dashed_horizontal(y, CENTER_X as i32 + half, WINDOW_WIDTH as i32);
            }
        }
    }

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

    pub fn draw_vehicle(&mut self, vehicle: &Vehicle) {
        let sprite = car_sprite(vehicle.angle);
        let dst = Rect::new(
            (vehicle.x - sprite.dst_w as f64 / 2.0) as i32,
            (vehicle.y - sprite.dst_h as f64 / 2.0) as i32,
            sprite.dst_w,
            sprite.dst_h,
        );
        self.canvas.copy(&self.car_texture, sprite.src, dst).ok();
    }

    pub fn present(&mut self) {
        self.canvas.present();
    }
}
