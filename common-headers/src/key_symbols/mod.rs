//! Коди клавіш і перевірки натискання. Порт common-headers/key-symbols.h.
//!
//! Константи згенеровані з оригінального заголовка (див. key_consts.rs).

use std::cell::RefCell;
use std::collections::HashSet;
use std::rc::Rc;

mod key_consts;
pub use key_consts::*;

/// Аналог `std::set<uint16_t>*` у Device
pub type PressedKeys = Rc<RefCell<HashSet<u16>>>;

/// `getKeyState` для множини клавіш: KEY_Undefined — не натиснуто
pub fn key_in(keys: &HashSet<u16>, key: u16) -> bool {
    key != KEY_UNDEFINED && keys.contains(&key)
}

pub fn shift_in(keys: &HashSet<u16>) -> bool {
    keys.contains(&KEY_SHIFT_L) || keys.contains(&KEY_SHIFT_R)
}

pub fn control_in(keys: &HashSet<u16>) -> bool {
    keys.contains(&KEY_CONTROL_L) || keys.contains(&KEY_CONTROL_R)
}

pub fn alt_in(keys: &HashSet<u16>) -> bool {
    keys.contains(&KEY_ALT_L) || keys.contains(&KEY_ALT_R)
}

/// `isModifier` для множини клавіш (MODIFIER_* або код клавіші)
pub fn modifier_in(keys: &HashSet<u16>, modifier: u16) -> bool {
    let (shift, ctrl, alt) = (shift_in(keys), control_in(keys), alt_in(keys));
    match modifier {
        KEY_UNDEFINED | ANY_MODIFIERS => true,
        NO_MODIFIERS => !(shift || ctrl || alt),
        MODIFIER_SHIFT => shift,
        MODIFIER_CONTROL => ctrl,
        MODIFIER_ALT => alt,
        MODIFIER_ONLYSHIFT => shift && !ctrl && !alt,
        MODIFIER_ONLYCONTROL => ctrl && !shift && !alt,
        MODIFIER_ONLYALT => alt && !shift && !ctrl,
        key => key_in(keys, key),
    }
}

/// `getKeyState`: нема клавіатури або KEY_Undefined — не натиснуто
pub fn key_state(keys: Option<&PressedKeys>, key: u16) -> bool {
    keys.is_some_and(|k| key_in(&k.borrow(), key))
}

pub fn is_shift(keys: Option<&PressedKeys>) -> bool {
    keys.is_some_and(|k| shift_in(&k.borrow()))
}

pub fn is_control(keys: Option<&PressedKeys>) -> bool {
    keys.is_some_and(|k| control_in(&k.borrow()))
}

pub fn is_alt(keys: Option<&PressedKeys>) -> bool {
    keys.is_some_and(|k| alt_in(&k.borrow()))
}

/// `isModifier`; без клавіатури — завжди `false`
pub fn is_modifier(keys: Option<&PressedKeys>, modifier: u16) -> bool {
    keys.is_some_and(|k| modifier_in(&k.borrow(), modifier))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(k: &[u16]) -> PressedKeys {
        Rc::new(RefCell::new(k.iter().copied().collect()))
    }

    #[test]
    fn real_codes() {
        assert_eq!(KEY_1, b'1' as u16);
        assert_eq!(KEY_LEFTBRACKET, 0x5B);
        assert_eq!(KEY_ALT_L, 0xFFE9);
    }

    #[test]
    fn modifiers() {
        let k = keys(&[KEY_ALT_R, KEY_5]);
        assert!(is_modifier(Some(&k), MODIFIER_ONLYALT));
        assert!(!is_modifier(Some(&k), NO_MODIFIERS));

        let k = keys(&[KEY_ALT_L, KEY_CONTROL_L]);
        assert!(!is_modifier(Some(&k), MODIFIER_ONLYALT));
        assert!(is_modifier(Some(&k), MODIFIER_ALT));

        assert!(!is_modifier(None, ANY_MODIFIERS));
        assert!(!key_state(Some(&keys(&[0])), KEY_UNDEFINED));
    }
}
