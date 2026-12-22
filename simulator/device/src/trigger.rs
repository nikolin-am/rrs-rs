//! Тригер — логічний елемент зі звуком зміни стану.
//! Порт simulator/device trigger.h/.cpp.

use common_headers::sound_signal::SoundState;

pub const CHANGE_SOUND: usize = 0;
pub const ON_SOUND: usize = 1;
pub const OFF_SOUND: usize = 2;
pub const NUM_SOUNDS: usize = 3;

#[derive(Debug, Clone, Default)]
pub struct Trigger {
    state: bool,
    /// Звук перемикання (з лічильником ввімкнень)
    sound_change_state: SoundState,
}

impl Trigger {
    pub fn new() -> Self {
        Self::default()
    }

    /// Початковий стан без озвучення. `true`, якщо стан змінився.
    pub fn set_init_state(&mut self, state: bool) -> bool {
        if self.state == state {
            return false;
        }
        self.state = state;
        true
    }

    /// Увімкнути. `true`, якщо стан змінився.
    pub fn set(&mut self) -> bool {
        if self.state {
            return false;
        }
        self.state = true;
        self.sound_change_state.play();
        true
    }

    /// Вимкнути. `true`, якщо стан змінився.
    pub fn reset(&mut self) -> bool {
        if !self.state {
            return false;
        }
        self.state = false;
        self.sound_change_state.play();
        true
    }

    pub fn get_state(&self) -> bool {
        self.state
    }

    /// Звук перемикання — лічильник; звуки ввімкнення/вимкнення — за станом
    pub fn sound_state(&self, idx: usize) -> SoundState {
        match idx {
            CHANGE_SOUND => self.sound_change_state,
            ON_SOUND => SoundState::playing(self.state),
            OFF_SOUND => SoundState::playing(!self.state),
            _ => SoundState::default(),
        }
    }

    pub fn sound_signal(&self, idx: usize) -> f32 {
        match idx {
            CHANGE_SOUND => self.sound_change_state.signal(),
            ON_SOUND => SoundState::create_sound_signal(self.state),
            OFF_SOUND => SoundState::create_sound_signal(!self.state),
            _ => SoundState::create_sound_signal(false),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_reset_and_sounds() {
        let mut t = Trigger::new();
        assert!(t.set());
        assert!(!t.set());
        assert_eq!(t.sound_state(CHANGE_SOUND).state, 1);
        assert!(t.sound_signal(ON_SOUND) > 0.0);
        assert!(t.sound_signal(OFF_SOUND) < 0.0);

        assert!(t.reset());
        assert_eq!(t.sound_state(CHANGE_SOUND).state, 2);
        assert!(t.sound_signal(OFF_SOUND) > 0.0);
    }

    #[test]
    fn init_state_is_silent() {
        let mut t = Trigger::new();
        assert!(t.set_init_state(true));
        assert!(t.get_state());
        assert_eq!(t.sound_state(CHANGE_SOUND).state, 0);
    }
}
