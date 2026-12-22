//! Концевий кран гальмівної магістралі. Порт C++ класу `PneumoAngleCock`.
//!
//! Рукоятка (`y[0]`) рухається від 0 (закрито) до 1 (відкрито) за
//! `switch_time`. Кран вважається відкритим, коли рукоятка вище 0.05.
//! Відкритий пропускає потік між рукавом і магістраллю; закритий випускає
//! повітря з рукава в атмосферу через отвір (з відповідним звуком).

use common_headers::sound_signal::SoundState;
use physics::math_funcs::sign;

use crate::device::{ConfigReader, Device, DeviceBase};
use crate::trigger_control::TriggerControl;

/// Індекси звуків
pub mod sounds {
    pub const NUM_SOUNDS: usize = 4;
    /// Перемикання
    pub const CHANGE_SOUND: usize = 0;
    /// Відкриття
    pub const OPEN_SOUND: usize = 1;
    /// Закриття
    pub const CLOSE_SOUND: usize = 2;
    /// Випуск повітря з рукава через атмосферний отвір
    pub const DRAIN_FLOW_SOUND: usize = 3;
}

const HANDLE_POS: usize = 0;

pub struct PneumoAngleCock {
    base: DeviceBase,
    switch_time: f64,
    is_opened: bool,
    /// Тиск у магістралі
    p: f64,
    /// Витрата з рукава
    q: f64,
    pipe_volume: f64,
    k_max_by_pipe_volume: f64,
    k_pipe: f64,
    k_atm: f64,
    k_sound: f64,
    ref_state: TriggerControl,
    atm_flow_sound: SoundState,
}

impl Default for PneumoAngleCock {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            switch_time: 0.2,
            is_opened: false,
            p: 0.0,
            q: 0.0,
            pipe_volume: 1.0e8,
            k_max_by_pipe_volume: 0.8,
            k_pipe: 0.8,
            k_atm: 0.1,
            k_sound: 2.5,
            ref_state: TriggerControl::new(),
            atm_flow_sound: SoundState::default(),
        }
    }
}

impl PneumoAngleCock {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_key_symbol_open(&mut self, key: u16) {
        self.ref_state.set_key_symbol_on(key);
    }

    pub fn set_key_modifier_open(&mut self, key: u16) {
        self.ref_state.set_key_modifier_on(key);
    }

    pub fn set_key_symbol_close(&mut self, key: u16) {
        self.ref_state.set_key_symbol_off(key);
    }

    pub fn set_key_modifier_close(&mut self, key: u16) {
        self.ref_state.set_key_modifier_off(key);
    }

    pub fn close(&mut self) {
        self.ref_state.reset();
    }

    pub fn open(&mut self) {
        self.ref_state.set();
    }

    pub fn is_opened(&self) -> bool {
        self.is_opened
    }

    /// Положення рукоятки: 0 — закрито, 1 — відкрито
    pub fn handle_position(&self) -> f64 {
        self.y(HANDLE_POS)
    }

    pub fn set_pipe_volume(&mut self, value: f64) {
        self.pipe_volume = value;
    }

    pub fn set_pipe_pressure(&mut self, value: f64) {
        self.p = value;
    }

    pub fn set_hose_flow(&mut self, value: f64) {
        self.q = value;
    }

    /// Коефіцієнт перетоку для рукава
    pub fn flow_coeff(&self) -> f64 {
        if self.is_opened {
            self.k_max_by_pipe_volume * self.y(0)
        } else {
            self.k_atm
        }
    }

    /// Витрата в магістраль
    pub fn flow_to_pipe(&self) -> f64 {
        if self.is_opened { self.q } else { 0.0 }
    }

    /// Тиск, що передається в рукав
    pub fn pressure_to_hose(&self) -> f64 {
        if self.is_opened { self.p } else { 0.0 }
    }

}

impl Device for PneumoAngleCock {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        if y[HANDLE_POS] < 0.05 {
            self.is_opened = false;
            self.atm_flow_sound.state = 1;
            self.atm_flow_sound.volume = (self.k_sound * self.q.cbrt()) as f32;
        } else {
            self.is_opened = true;
            self.atm_flow_sound.state = 0;
            self.atm_flow_sound.volume = 0.0;
        }
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        let ref_pos = f64::from(u8::from(self.ref_state.get_state()));
        let delta = ref_pos - y[HANDLE_POS];
        dydt[HANDLE_POS] = if delta.abs() > 0.05 {
            sign(delta) / self.switch_time
        } else {
            20.0 * delta / self.switch_time
        };
    }

    fn step_keys_control(&mut self, _t: f64, dt: f64) {
        self.k_max_by_pipe_volume = self.k_pipe.min(0.5 * self.pipe_volume / dt);

        let keys = self.base.pressed_keys.as_ref().map(|k| k.borrow().clone()).unwrap_or_default();
        self.ref_state.step(&keys);
    }

    fn sound_state(&self, idx: usize) -> SoundState {
        if idx == sounds::DRAIN_FLOW_SOUND {
            self.atm_flow_sound
        } else {
            self.ref_state.sound_state(idx)
        }
    }

    fn sound_signal(&self, idx: usize) -> f32 {
        if idx == sounds::DRAIN_FLOW_SOUND {
            self.atm_flow_sound.signal()
        } else {
            self.ref_state.sound_signal(idx)
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        const SEC: &str = "Device";

        let opened = cfg.get_bool(SEC, "IsOpened").or_else(|| cfg.get_int(SEC, "IsOpened").map(|v| v != 0)).unwrap_or(false);
        if opened {
            self.ref_state.set();
        } else {
            self.ref_state.reset();
        }

        if let Some(t) = cfg.get_double(SEC, "SwitchTime").filter(|&t| t > 0.01) {
            self.switch_time = t;
        }
        if let Some(v) = cfg.get_double(SEC, "kPipe") {
            self.k_pipe = v;
        }
        if let Some(v) = cfg.get_double(SEC, "kAtm") {
            self.k_atm = v;
        }
        if let Some(v) = cfg.get_double(SEC, "K_sound") {
            self.k_sound = v;
        }
        self.k_max_by_pipe_volume = self.k_pipe;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common_headers::key_symbols::KEY_A;
    use std::collections::HashSet;
    use std::cell::RefCell;
    use std::rc::Rc;

    fn run(c: &mut PneumoAngleCock, seconds: f64) {
        let dt = 0.001;
        for i in 0..(seconds / dt) as usize {
            c.step(i as f64 * dt, dt);
        }
    }

    #[test]
    fn closed_by_default_vents_to_atmosphere() {
        let mut c = PneumoAngleCock::new();
        c.set_pipe_pressure(0.5);
        c.set_hose_flow(0.01);
        run(&mut c, 0.1);
        assert!(!c.is_opened());
        assert_eq!(c.flow_to_pipe(), 0.0);
        assert_eq!(c.pressure_to_hose(), 0.0);
        assert_eq!(c.flow_coeff(), 0.1);
        // звук випуску грає, і гучність росте з потоком
        assert_eq!(c.sound_state(sounds::DRAIN_FLOW_SOUND).state, 1);
        assert!(c.sound_state(sounds::DRAIN_FLOW_SOUND).volume > 0.0);
    }

    #[test]
    fn opens_in_switch_time() {
        let mut c = PneumoAngleCock::new();
        c.set_pipe_pressure(0.5);
        c.set_hose_flow(0.01);
        c.open();
        run(&mut c, 0.1);
        assert!(c.handle_position() > 0.3 && c.handle_position() < 0.7, "{}", c.handle_position());
        run(&mut c, 0.3);
        assert!((c.handle_position() - 1.0).abs() < 0.01);
        assert!(c.is_opened());
        assert_eq!(c.flow_to_pipe(), 0.01);
        assert_eq!(c.pressure_to_hose(), 0.5);
        assert!((c.flow_coeff() - 0.8).abs() < 0.01);
        assert_eq!(c.sound_state(sounds::DRAIN_FLOW_SOUND).state, 0);
    }

    #[test]
    fn closes_again() {
        let mut c = PneumoAngleCock::new();
        c.open();
        run(&mut c, 0.5);
        assert!(c.is_opened());
        c.close();
        run(&mut c, 0.5);
        assert!(!c.is_opened());
        assert!(c.handle_position() < 0.05);
    }

    #[test]
    fn small_pipe_volume_limits_flow_coeff() {
        let mut c = PneumoAngleCock::new();
        c.open();
        // k ≤ 0.5·V/dt: для V = 1e-4 та dt = 1e-3 → 0.05
        c.set_pipe_volume(1.0e-4);
        run(&mut c, 0.5);
        assert!((c.flow_coeff() - 0.05).abs() < 0.001, "{}", c.flow_coeff());
    }

    #[test]
    fn keys_open_and_close() {
        let mut c = PneumoAngleCock::new();
        c.set_key_symbol_open(KEY_A);
        let keys = Rc::new(RefCell::new(HashSet::new()));
        c.set_control(Some(keys.clone()), None);
        run(&mut c, 0.1);
        assert!(!c.is_opened());
        keys.borrow_mut().insert(KEY_A);
        run(&mut c, 0.5);
        assert!(c.is_opened(), "режим кнопки: відкритий, поки натиснута");
        keys.borrow_mut().clear();
        run(&mut c, 0.5);
        assert!(!c.is_opened());
    }

    #[test]
    fn sounds_follow_trigger() {
        let mut c = PneumoAngleCock::new();
        c.open();
        assert!(c.sound_signal(sounds::OPEN_SOUND) > 0.0);
    }
}
