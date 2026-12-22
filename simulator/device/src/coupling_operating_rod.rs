//! Розчепний важіль автозчепа. Порт C++ класу `OperatingRod`.
//!
//! Стан важеля `y[0]` ∈ [−1, 1]: −1 — розчепити, 0 — нейтраль, 1 — зчепити
//! (штатне положення). Розчепити можна лише при силі в зчепі не вище
//! `MaxOperatingForce`, інакше важіль не йде далі нейтралі.
//!
//! Керування з клавіатури (клавіша `key_symbol`):
//! - проста клавіша: важіль у положенні зчеплення;
//! - Shift: розчепити, якщо сила дозволяє;
//! - Shift+Ctrl: розчепити й зафіксувати (`is_fixed_uncoupling`);
//! - при фіксації наступне натискання (без модифікаторів) знімає фіксацію.

use common_headers::key_symbols::{key_in, modifier_in, KEY_UNDEFINED, MODIFIER_CONTROL, MODIFIER_SHIFT};
use physics::math_funcs::sign;
use physics::Physics;

use crate::device::{ConfigReader, Device, DeviceBase};

pub struct OperatingRod {
    base: DeviceBase,
    key_symbol_operate: u16,
    prev_key: bool,
    is_fixed_uncoupling: bool,
    ref_operating_state: f64,
    coupling_force: f64,
    max_operating_force: f64,
    motion_time: f64,
}

impl Default for OperatingRod {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            key_symbol_operate: KEY_UNDEFINED,
            prev_key: false,
            is_fixed_uncoupling: false,
            ref_operating_state: 1.0,
            coupling_force: 0.0,
            max_operating_force: Physics::ZERO,
            motion_time: 0.1,
        }
    }
}

impl OperatingRod {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_key_symbol(&mut self, key: u16) {
        self.key_symbol_operate = key;
    }

    /// Зовнішнє задавання положення (з кабіни/інтерфейсу), −1..1
    pub fn set_external_state(&mut self, ref_state: f64) {
        let ref_state = ref_state.clamp(-1.0, 1.0);
        let full_uncouple = ref_state <= -1.0 + Physics::ZERO;

        if full_uncouple && self.coupling_force > self.max_operating_force {
            self.ref_operating_state = 0.0_f64.min(self.y(0));
            self.is_fixed_uncoupling = false;
            return;
        }

        self.ref_operating_state = ref_state;

        if full_uncouple {
            if self.y(0) + 1.0 <= Physics::ZERO {
                self.is_fixed_uncoupling = true;
            }
        } else {
            self.is_fixed_uncoupling = false;
        }
    }

    pub fn set_coupling_force(&mut self, force: f64) {
        self.coupling_force = force;
    }

    pub fn operating_state(&self) -> f64 {
        self.y(0)
    }

    pub fn is_fixed_uncoupled(&self) -> bool {
        self.is_fixed_uncoupling
    }
}

impl Device for OperatingRod {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        y[0] = y[0].clamp(-1.0, 1.0);
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[0] = sign(self.ref_operating_state - y[0]) / self.motion_time;
    }

    fn step_keys_control(&mut self, _t: f64, _dt: f64) {
        let Some(keys) = self.base.pressed_keys.as_ref().map(|k| k.borrow().clone()) else {
            return;
        };

        if key_in(&keys, self.key_symbol_operate) {
            let shift = modifier_in(&keys, MODIFIER_SHIFT);
            let control = modifier_in(&keys, MODIFIER_CONTROL);

            if self.is_fixed_uncoupling {
                if !(self.prev_key || shift || control) {
                    self.ref_operating_state = 1.0;
                    self.is_fixed_uncoupling = false;
                } else {
                    self.ref_operating_state = -1.0;
                }
            } else if shift {
                if control {
                    self.ref_operating_state = -1.0;
                    if self.y(0) + 1.0 <= Physics::ZERO {
                        self.is_fixed_uncoupling = true;
                    }
                } else if self.coupling_force <= self.max_operating_force {
                    self.ref_operating_state = -1.0;
                } else {
                    self.ref_operating_state = 0.0_f64.min(self.y(0));
                }
            } else {
                self.ref_operating_state = 1.0;
            }
            self.prev_key = true;
        } else {
            if !self.is_fixed_uncoupling {
                self.ref_operating_state = 1.0;
            }
            self.prev_key = false;
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_double("Device", "MaxOperatingForce") {
            self.max_operating_force = v;
        }
        if let Some(t) = cfg.get_double("Device", "MotionTime").filter(|&t| t > 0.0) {
            self.motion_time = t;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common_headers::key_symbols::{KEY_CONTROL_L, KEY_SHIFT_L};
    use std::cell::RefCell;
    use std::collections::HashSet;
    use std::rc::Rc;

    const KEY: u16 = b'r' as u16;

    fn run(r: &mut OperatingRod, seconds: f64) {
        let dt = 0.001;
        for i in 0..(seconds / dt) as usize {
            r.step(i as f64 * dt, dt);
        }
    }

    fn rod_with_keys() -> (OperatingRod, Rc<RefCell<HashSet<u16>>>) {
        let mut r = OperatingRod::new();
        r.set_key_symbol(KEY);
        r.max_operating_force = 1e-3;
        let keys = Rc::new(RefCell::new(HashSet::new()));
        r.set_control(Some(keys.clone()), None);
        (r, keys)
    }

    #[test]
    fn external_uncoupling_without_load_reaches_minus_one_and_fixes() {
        let mut r = OperatingRod::new();
        r.set_external_state(-1.0);
        run(&mut r, 0.3);
        assert!((r.operating_state() + 1.0).abs() < 0.01);
        // положення досягнуто: повторне задавання фіксує розчеплення
        r.set_external_state(-1.0);
        assert!(r.is_fixed_uncoupled());
        r.set_external_state(1.0);
        assert!(!r.is_fixed_uncoupled());
        run(&mut r, 0.3);
        assert!((r.operating_state() - 1.0).abs() < 0.01);
    }

    #[test]
    fn cannot_uncouple_under_load() {
        let mut r = OperatingRod::new();
        r.set_coupling_force(50_000.0);
        r.set_external_state(-1.0);
        run(&mut r, 0.5);
        assert!(r.operating_state().abs() < 0.2, "важіль застряг біля нейтралі: {}", r.operating_state());
        assert!(!r.is_fixed_uncoupled());
        // навантаження зникло — можна
        r.set_coupling_force(0.0);
        r.set_external_state(-1.0);
        run(&mut r, 0.5);
        assert!((r.operating_state() + 1.0).abs() < 0.01);
    }

    #[test]
    fn range_is_clamped() {
        let mut r = OperatingRod::new();
        r.set_y(0, 5.0);
        r.set_external_state(7.0);
        r.step(0.0, 0.001);
        assert!(r.operating_state() <= 1.0 + 1e-9);
    }

    #[test]
    fn shift_uncouples_and_release_returns() {
        let (mut r, keys) = rod_with_keys();
        run(&mut r, 0.3);
        assert!((r.operating_state() - 1.0).abs() < 0.01, "штатне положення — зчеплення");
        keys.borrow_mut().extend([KEY, KEY_SHIFT_L]);
        run(&mut r, 0.4);
        assert!((r.operating_state() + 1.0).abs() < 0.01);
        assert!(!r.is_fixed_uncoupled());
        keys.borrow_mut().clear();
        run(&mut r, 0.4);
        assert!((r.operating_state() - 1.0).abs() < 0.01);
    }

    #[test]
    fn shift_under_load_stops_at_neutral() {
        let (mut r, keys) = rod_with_keys();
        r.set_coupling_force(1e5);
        run(&mut r, 0.3);
        keys.borrow_mut().extend([KEY, KEY_SHIFT_L]);
        run(&mut r, 0.5);
        assert!(r.operating_state().abs() < 0.2, "{}", r.operating_state());
    }

    #[test]
    fn shift_ctrl_fixes_until_plain_press() {
        let (mut r, keys) = rod_with_keys();
        keys.borrow_mut().extend([KEY, KEY_SHIFT_L, KEY_CONTROL_L]);
        run(&mut r, 0.5);
        assert!(r.is_fixed_uncoupled());
        keys.borrow_mut().clear();
        run(&mut r, 0.5);
        assert!((r.operating_state() + 1.0).abs() < 0.01, "зафіксовано в розчепленні");
        // просте натискання знімає фіксацію
        keys.borrow_mut().insert(KEY);
        run(&mut r, 0.4);
        assert!(!r.is_fixed_uncoupled());
        assert!((r.operating_state() - 1.0).abs() < 0.01);
    }
}
