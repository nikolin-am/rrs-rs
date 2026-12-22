//! Гальмівні колодки (ручний башмак). Порт C++ класу `BrakeShoes`.
//!
//! Сила = `fric_coeff · навантаження на вісь`, коли колодка встановлена.

use crate::device::{ConfigReader, Device, DeviceBase};

pub struct BrakeShoes {
    base: DeviceBase,
    fric_coeff: f64,
    axis_load: f64,
    brake_force: f64,
    state: bool,
}

impl Default for BrakeShoes {
    fn default() -> Self {
        Self { base: DeviceBase::new(), fric_coeff: 0.25, axis_load: 0.0, brake_force: 0.0, state: false }
    }
}

impl BrakeShoes {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_axis_load(&mut self, n_axis: f64) {
        self.axis_load = n_axis;
    }

    pub fn set_state(&mut self, state: bool) {
        self.state = state;
    }

    pub fn force(&self) -> f64 {
        self.brake_force
    }
}

impl Device for BrakeShoes {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }
    fn ode_system(&mut self, _y: &[f64], _dydt: &mut [f64], _t: f64) {}

    fn pre_step(&mut self, _y: &mut [f64], _t: f64) {
        self.brake_force = if self.state { self.fric_coeff * self.axis_load } else { 0.0 };
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_double("Device", "FricCoeff") {
            self.fric_coeff = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn force_only_when_set() {
        let mut s = BrakeShoes::new();
        s.set_axis_load(100_000.0);
        s.step(0.0, 0.01);
        assert_eq!(s.force(), 0.0);
        s.set_state(true);
        s.step(0.01, 0.01);
        assert_eq!(s.force(), 25_000.0);
        s.set_state(false);
        s.step(0.02, 0.01);
        assert_eq!(s.force(), 0.0);
    }
}
