use sdl2::image::LoadTexture;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::{Canvas, Texture, TextureCreator};
use sdl2::video::{Window, WindowContext};

use crate::config::*;
use crate::vehicle::Vehicle;

const GRASS_COLOR: Color = Color::RGB(30, 32, 38);
const ROAD_COLOR: Color = Color::RGB(48, 48, 52);
const CONFLICT_ZONE_COLOR: Color = Color::RGB(58, 58, 64);
const CURB_COLOR: Color = Color::RGB(150, 148, 140);
const LANE_DASH_COLOR: Color = Color::RGB(220, 220, 210);
const MEDIAN_COLOR: Color = Color::RGB(224, 178, 62);

struct CarSprite {
    src: Rect,
    dst_w: u32,
    dst_h: u32,
}

fn car_sprite(angle: f64) -> CarSprite {
    match (angle / 90.0).round() as i64 & 3 {
        0 => CarSprite { src: Rect::new(1, 177, 87, 58), dst_w: 57, dst_h: 38 },
        1 => CarSprite { src: Rect::new(1, 15, 78, 74), dst_w: 51, dst_h: 48 },
        2 => CarSprite { src: Rect::new(1, 104, 87, 58), dst_w: 57, dst_h: 38 },
        _ => CarSprite { src: Rect::new(1, 250, 78, 74), dst_w: 51, dst_h: 48 },
    }
}

pub struct Renderer<'a> {
    pub canvas: Canvas<Window>,
    car_texture: Texture<'a>,
}

impl<'a> Renderer<'a> {
    pub fn new(canvas: Canvas<Window>, texture_creator: &'a TextureCreator<WindowContext>) -> Result<Self, String> {
        let car_texture = texture_creator.load_texture(CAR_SPRITE_PATH)?;
        Ok(Renderer { canvas, car_texture })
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
