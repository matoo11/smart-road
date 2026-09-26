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

    let canvas = window.into_canvas().build().map_err(|e| e.to_string())?;
    let mut renderer = Renderer::new(canvas)?;

    let mut event_pump = sdl_context.event_pump()?;

    let mut manager = IntersectionManager::new();
    let mut spawner = Spawner::new();
    let mut stats = Statistics::new();

    let mut last_frame = Instant::now();
    let mut running = true;

    while running {
        for event in event_pump.poll_iter() {
            match input::map_event(&event) {
                Action::Spawn(origin) => {
                    if let Some(route) = spawner.try_spawn(origin) {
                        manager.spawn(origin, route);
                    }
                }
                Action::ToggleRandom => spawner.random_mode = !spawner.random_mode,
                Action::Quit => running = false,
                Action::None => {}
            }
        }

        if let Some((origin, route)) = spawner.try_random_spawn() {
            manager.spawn(origin, route);
        }

        let now = Instant::now();
        let dt = now.duration_since(last_frame).as_secs_f64();
        last_frame = now;

        manager.update(dt, &mut stats);

        renderer.clear();
        renderer.draw_roads();
        for v in &manager.vehicles {
            renderer.draw_vehicle(v);
        }
        renderer.present();

        std::thread::sleep(std::time::Duration::from_millis(
            config::FRAME_TIME_MS as u64,
        ));
    }

    print_end_of_simulation_summary(&stats);

    Ok(())
}

/// Stand-in for the "statistics window" required by the spec. TODO:
/// render this with sdl2_ttf in its own window/overlay instead of the
/// terminal, once fonts are added under assets/.
fn print_end_of_simulation_summary(stats: &Statistics) {
    println!("\n===== Simulation Statistics =====");
    println!("{}", stats.summary());
    println!("==================================");
}
