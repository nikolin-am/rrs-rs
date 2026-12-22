//! Тригер, керований клавішами. Порт C++ класу `TriggerControl`.
//!
//! Режими визначаються налаштуванням клавіш:
//! - **кнопка**: задана лише клавіша ввімкнення — тригер увімкнений, поки
//!   клавіша натиснута;
//! - **перемикач**: клавіші ввімкнення й вимкнення (та їхні модифікатори)
//!   збігаються — кожне нове натискання перемикає стан;
//! - **дві клавіші**: окремі клавіші ввімкнення й вимкнення.
//!
//! У C++ тригер тримає вказівник на множину клавіш вагона. Тут натиснуті
//! клавіші передаються в `step`.

use std::collections::HashSet;
use std::ops::Deref;

use common_headers::key_symbols::{key_in, modifier_in, KEY_UNDEFINED};

use crate::trigger::Trigger;

#[derive(Debug, Clone)]
pub struct TriggerControl {
    trigger: Trigger,
    key_symbol_on: u16,
    key_modifier_on: u16,
    key_symbol_off: u16,
    key_modifier_off: u16,
    prev_key: bool,
    is_button: bool,
    is_toggle: bool,
}

impl Default for TriggerControl {
    fn default() -> Self {
        Self {
            trigger: Trigger::new(),
            key_symbol_on: KEY_UNDEFINED,
            key_modifier_on: KEY_UNDEFINED,
            key_symbol_off: KEY_UNDEFINED,
            key_modifier_off: KEY_UNDEFINED,
            prev_key: false,
            is_button: false,
            is_toggle: false,
        }
    }
}

/// Усі методи `Trigger` (`get_state`, `sound_state`, ...) доступні напряму
impl Deref for TriggerControl {
    type Target = Trigger;
    fn deref(&self) -> &Trigger {
        &self.trigger
    }
}

impl TriggerControl {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_init_state(&mut self, state: bool) -> bool {
        self.trigger.set_init_state(state)
    }

    pub fn set(&mut self) -> bool {
        self.trigger.set()
    }

    pub fn reset(&mut self) -> bool {
        self.trigger.reset()
    }

    pub fn set_key_symbol_on(&mut self, key: u16) {
        self.key_symbol_on = key;
        self.check_mode_by_keys();
    }

    pub fn set_key_modifier_on(&mut self, key: u16) {
        self.key_modifier_on = key;
        self.check_mode_by_keys();
    }

    pub fn set_key_symbol_off(&mut self, key: u16) {
        self.key_symbol_off = key;
        self.check_mode_by_keys();
    }

    pub fn set_key_modifier_off(&mut self, key: u16) {
        self.key_modifier_off = key;
        self.check_mode_by_keys();
    }

    /// Крок за поточними натиснутими клавішами. `true`, якщо стан змінився.
    pub fn step(&mut self, keys: &HashSet<u16>) -> bool {
        let on = key_in(keys, self.key_symbol_on) && modifier_in(keys, self.key_modifier_on);

        if self.is_button {
            return if on { self.trigger.set() } else { self.trigger.reset() };
        }

        if self.is_toggle {
            if on {
                if !self.prev_key {
                    self.prev_key = true;
                    return if self.trigger.get_state() { self.trigger.reset() } else { self.trigger.set() };
                }
            } else {
                self.prev_key = false;
            }
            return false;
        }

        if self.key_symbol_off == self.key_symbol_on {
            // Однакові клавіші, але різні модифікатори
            if key_in(keys, self.key_symbol_on) {
                if !self.prev_key {
                    if modifier_in(keys, self.key_modifier_off) {
                        self.prev_key = true;
                        return self.trigger.reset();
                    }
                    if modifier_in(keys, self.key_modifier_on) {
                        self.prev_key = true;
                        return self.trigger.set();
                    }
                }
            } else {
                self.prev_key = false;
            }
            return false;
        }

        if key_in(keys, self.key_symbol_off) && modifier_in(keys, self.key_modifier_off) {
            return self.trigger.reset();
        }
        if on {
            return self.trigger.set();
        }
        false
    }

    fn check_mode_by_keys(&mut self) {
        self.prev_key = false;
        self.is_button = self.key_symbol_on != KEY_UNDEFINED && self.key_symbol_off == KEY_UNDEFINED;
        self.is_toggle = self.key_symbol_on != KEY_UNDEFINED
            && self.key_symbol_off == self.key_symbol_on
            && self.key_modifier_off == self.key_modifier_on;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common_headers::key_symbols::{KEY_A, KEY_B, KEY_SHIFT_L, MODIFIER_SHIFT, NO_MODIFIERS};

    fn keys(k: &[u16]) -> HashSet<u16> {
        k.iter().copied().collect()
    }

    #[test]
    fn button_follows_key() {
        let mut t = TriggerControl::new();
        t.set_key_symbol_on(KEY_A);
        assert!(!t.step(&keys(&[])));
        assert!(t.step(&keys(&[KEY_A])));
        assert!(t.get_state());
        assert!(!t.step(&keys(&[KEY_A])), "стан не змінився");
        assert!(t.step(&keys(&[])));
        assert!(!t.get_state());
    }

    #[test]
    fn toggle_flips_once_per_press() {
        let mut t = TriggerControl::new();
        t.set_key_symbol_on(KEY_A);
        t.set_key_symbol_off(KEY_A);
        assert!(t.step(&keys(&[KEY_A])));
        assert!(t.get_state());
        // клавіша утримується — без повторного перемикання
        assert!(!t.step(&keys(&[KEY_A])));
        assert!(t.get_state());
        t.step(&keys(&[]));
        assert!(t.step(&keys(&[KEY_A])));
        assert!(!t.get_state());
    }

    #[test]
    fn two_keys() {
        let mut t = TriggerControl::new();
        t.set_key_symbol_on(KEY_A);
        t.set_key_symbol_off(KEY_B);
        t.step(&keys(&[KEY_A]));
        assert!(t.get_state());
        t.step(&keys(&[]));
        assert!(t.get_state(), "відпускання не вимикає");
        t.step(&keys(&[KEY_B]));
        assert!(!t.get_state());
    }

    #[test]
    fn same_key_different_modifiers() {
        let mut t = TriggerControl::new();
        t.set_key_symbol_on(KEY_A);
        t.set_key_symbol_off(KEY_A);
        t.set_key_modifier_on(NO_MODIFIERS);
        t.set_key_modifier_off(MODIFIER_SHIFT);
        t.step(&keys(&[KEY_A]));
        assert!(t.get_state(), "A вмикає");
        t.step(&keys(&[]));
        t.step(&keys(&[KEY_A, KEY_SHIFT_L]));
        assert!(!t.get_state(), "Shift+A вимикає");
    }

    #[test]
    fn undefined_key_never_triggers() {
        let mut t = TriggerControl::new();
        assert!(!t.step(&keys(&[KEY_A])));
        assert!(!t.get_state());
    }
}
