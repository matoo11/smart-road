use sdl2::event::Event;
use sdl2::keyboard::Keycode;

use crate::vehicle::Direction;

/// Translates a raw SDL event into a game-level action. Keeping this
/// mapping in one place makes it easy to test / rebind independently
/// of the main loop.
pub enum Action {
    Spawn(Direction),
    ToggleRandom,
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
            Keycode::Up => Action::Spawn(Direction::South), // south -> north
            Keycode::Down => Action::Spawn(Direction::North), // north -> south
            Keycode::Right => Action::Spawn(Direction::West), // west -> east
            Keycode::Left => Action::Spawn(Direction::East), // east -> west
            Keycode::R => Action::ToggleRandom,
            Keycode::Escape => Action::Quit,
            _ => Action::None,
        },
        _ => Action::None,
    }
}
