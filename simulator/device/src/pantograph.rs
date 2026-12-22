//! Струмоприймач пантографного типу. Порт C++ класу `Pantograph`.

use crate::device::{ConfigReader, Device, DeviceBase};
use common_headers::sound_signal::SoundState;
use crate::trigger::Trigger;

const SECTION: &str = "Device";

/// Поріг "піднятий/опущений" у частках max_height.
const LEVEL: f64 = 0.999;

pub struct Pantograph {
    base: DeviceBase,

    /// Напруга в контактній мережі
    u_ks: f64,
    /// Напруга на виході струмоприймача
    u_out: f64,
    /// Максимальна висота підйому (відносна)
    max_height: f64,
    /// Час підйому/опускання
    motion_time: f64,
    /// Рід струму на вході
    current_kind_in: i32,
    /// Рід струму на виході
    current_kind_out: i32,
    /// Струмоприймач піднятий
    is_up: bool,
    /// Струмоприймач опущений
    is_down: bool,
    /// Задане положення (true — підйом, false — опускання)
    ref_state: Trigger,
}

impl Pantograph {
    pub const NUM_SOUNDS: usize = 3;
    pub const CHANGE_SOUND: usize = 0;
    pub const UP_SOUND: usize = 1;
    pub const DOWN_SOUND: usize = 2;

    pub fn new() -> Self {
        Self::default()
    }

    /// Задати стан (підняти / опустити)
    pub fn set_state(&mut self, state: bool) {
        if state {
            self.ref_state.set();
        } else {
            self.ref_state.reset();
        }
    }

    /// Задати напругу в КМ
    pub fn set_uks(&mut self, u_ks: f64) {
        self.u_ks = u_ks;
    }

    /// Задати рід струму на вході
    pub fn set_current_kind_in(&mut self, kind: i32) {
        self.current_kind_in = kind;
    }

    pub fn height(&self) -> f64 {
        self.y(0)
    }

    pub fn u_out(&self) -> f64 {
        self.u_out
    }

    pub fn current_kind_out(&self) -> i32 {
        self.current_kind_out
    }

    pub fn is_up(&self) -> bool {
        self.is_up
    }

    pub fn is_down(&self) -> bool {
        self.is_down
    }
}

impl Default for Pantograph {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            u_ks: 0.0,
            u_out: 0.0,
            max_height: 1.0,
            motion_time: 4.0,
            current_kind_in: 0,
            current_kind_out: 0,
            is_up: false,
            is_down: true,
            ref_state: Trigger::new(),
        }
    }
}

impl Device for Pantograph {
    fn base(&self) -> &DeviceBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        // hs_p(x) == (x > 0), hs_n(x) == (x < 0)
        self.is_up = y[0] - LEVEL * self.max_height > 0.0;
        self.is_down = y[0] - (1.0 - LEVEL) * self.max_height < 0.0;

        let k = f64::from(u8::from(self.is_up));
        self.u_out = self.u_ks * k;
        self.current_kind_out = self.current_kind_in * i32::from(self.is_up);
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        let ref_height = if self.ref_state.get_state() {
            self.max_height
        } else {
            0.0
        };
        dydt[0] = 3.0 * (ref_height - y[0]) / self.motion_time;
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_double(SECTION, "MaxHeight") {
            self.max_height = v;
        }
        if let Some(v) = cfg.get_double(SECTION, "MotionTime") {
            self.motion_time = v;
        }
    }

    fn sound_state(&self, idx: usize) -> SoundState {
        self.ref_state.sound_state(idx)
    }

    fn sound_signal(&self, idx: usize) -> f32 {
        self.ref_state.sound_signal(idx)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raise_and_lower() {
        let mut p = Pantograph::new();
        p.set_uks(3000.0);
        p.set_current_kind_in(1);

        p.set_state(true);
        for i in 0..1000 {
            p.step(i as f64 * 0.01, 0.01);
        }
        assert!(p.is_up() && !p.is_down());
        assert_eq!(p.u_out(), 3000.0);
        assert_eq!(p.current_kind_out(), 1);

        p.set_state(false);
        for i in 0..1000 {
            p.step(i as f64 * 0.01, 0.01);
        }
        assert!(p.is_down() && !p.is_up());
        assert_eq!(p.u_out(), 0.0);
    }
}
