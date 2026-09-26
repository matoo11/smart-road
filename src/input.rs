use sdl2::event::Event;
use sdl2::keyboard::Keycode;

use crate::vehicle::Direction;

pub enum Action {
    Spawn(Direction),
    ToggleRandom,
    TogglePause,
    ToggleDebug,
    Escape,
    Quit,
    None,
}

pub fn map_event(event: &Event) -> Action {
    match event {
        Event::Quit { .. } => Action::Quit,
        Event::KeyDown {
            keycode: Some(keycode),
            repeat: false,
            ..
        } => match keycode {
            Keycode::Up => Action::Spawn(Direction::South),
            Keycode::Down => Action::Spawn(Direction::North),
            Keycode::Right => Action::Spawn(Direction::West),
            Keycode::Left => Action::Spawn(Direction::East),
            Keycode::R => Action::ToggleRandom,
            Keycode::P => Action::TogglePause,
            Keycode::D => Action::ToggleDebug,
            Keycode::Escape => Action::Escape,
            _ => Action::None,
        },
        _ => Action::None,
    }
}
