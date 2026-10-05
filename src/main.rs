mod config;
mod input;
mod intersection;
mod physics;
mod render;
mod spawner;
mod stats;
mod vehicle;

use std::time::Instant;

use input::Action;
use intersection::IntersectionManager;
use render::Renderer;
use spawner::Spawner;
use stats::Statistics;

fn main() -> Result<(), String> {
    let sdl_context = sdl2::init()?;
    let video = sdl_context.video()?;

    let window = video
        .window("smart-road", config::WINDOW_WIDTH, config::WINDOW_HEIGHT)
        .position_centered()
        .build()
        .map_err(|e| e.to_string())?;

    let _image_context = sdl2::image::init(sdl2::image::InitFlag::PNG)?;
    let ttf_context = sdl2::ttf::init().map_err(|e| e.to_string())?;
    let canvas = window.into_canvas().build().map_err(|e| e.to_string())?;
    let texture_creator = canvas.texture_creator();
    let mut renderer = Renderer::new(canvas, &texture_creator, &ttf_context)?;

    let mut event_pump = sdl_context.event_pump()?;

    let mut manager = IntersectionManager::new();
    let mut spawner = Spawner::new();
    let mut stats = Statistics::new();

    let mut last_frame = Instant::now();
    let mut fps = 0.0;
    let mut paused = false;
    let mut debug = false;
    // First Esc ends the simulation and shows the statistics window; a
    // second Esc (or closing the window) exits.
    let mut finished = false;
    let mut running = true;

    while running {
        for event in event_pump.poll_iter() {
            match input::map_event(&event) {
                Action::Quit => running = false,
                Action::Escape if finished => running = false,
                Action::Escape => finished = true,
                _ if finished => {}
                Action::Spawn(origin) if !paused => {
                    if let Some(route) = spawner.try_spawn(origin) {
                        manager.spawn(origin, route);
                    }
                }
                Action::ToggleRandom => spawner.random_mode = !spawner.random_mode,
                Action::TogglePause => paused = !paused,
                Action::ToggleDebug => debug = !debug,
                _ => {}
            }
        }

        let now = Instant::now();
        // Cap dt so a stalled frame (window drag, etc.) can't teleport vehicles.
        let dt = now.duration_since(last_frame).as_secs_f64().min(config::MAX_DT);
        last_frame = now;
        if dt > 0.0 {
            fps = fps * 0.9 + (1.0 / dt) * 0.1;
        }

        if finished {
            renderer.draw_stats_screen(&stats);
        } else {
            if !paused {
                if let Some((origin, route)) = spawner.try_random_spawn() {
                    manager.spawn(origin, route);
                }
                for _ in 0..config::SIM_SPEED {
                    manager.update(dt, &mut stats);
                }
            }

            renderer.clear();
            renderer.draw_roads();
            for v in &manager.vehicles {
                renderer.draw_vehicle(v);
            }
            if debug {
                renderer.draw_debug(&manager.vehicles);
            }
            renderer.draw_hud(&stats, fps, manager.vehicles.len(), spawner.random_mode);
            if paused {
                renderer.draw_paused();
            }
        }
        renderer.present();

        std::thread::sleep(std::time::Duration::from_millis(
            config::FRAME_TIME_MS as u64,
        ));
    }

    print_end_of_simulation_summary(&stats);

    Ok(())
}

fn print_end_of_simulation_summary(stats: &Statistics) {
    println!("\n===== Simulation Statistics =====");
    println!("{}", stats.summary());
    println!("==================================");
}
