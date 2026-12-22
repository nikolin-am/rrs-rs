//! Акумуляторна батарея. Порт C++ класу `Battery`.

use crate::device::{ConfigReader, Device, DeviceBase};

const SECTION: &str = "Device";

/// Аналог `pf()` з math-funcs.h: додатна частина числа.
#[inline]
fn pf(x: f64) -> f64 {
    x.max(0.0)
}

pub struct Battery {
    base: DeviceBase,

    /// Внутрішній опір батареї
    r: f64,
    /// Додатковий опір у колі заряду
    rd: f64,
    /// Струм навантаження
    i_load: f64,
    /// Струм стартера дизеля
    i_starter: f64,
    /// Струм заряду/розряду
    i_bat: f64,
    /// Максимальна ЕРС
    e_max: f64,
    /// Мінімальна ЕРС
    e_min: f64,
    /// Ємність, А·год
    capacity: f64,
    /// Напруга заряду
    u_gen: f64,
}

impl Default for Battery {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            r: 1.0,
            rd: 1.0,
            i_load: 0.0,
            i_starter: 0.0,
            i_bat: 0.0,
            e_max: 96.0,
            e_min: 84.0,
            capacity: 450.0,
            u_gen: 0.0,
        }
    }
}

impl Battery {
    pub fn new() -> Self {
        Self::default()
    }

    /// Задати напругу заряду
    pub fn set_charge_voltage(&mut self, u: f64) {
        self.u_gen = u;
    }

    /// Задати струм навантаження
    pub fn set_load_current(&mut self, i: f64) {
        self.i_load = i;
    }

    /// Задати струм якоря стартера-генератора дизеля
    pub fn set_starter_current(&mut self, i: f64) {
        self.i_starter = i;
    }

    /// Струм заряду/розряду
    pub fn charge_current(&self) -> f64 {
        self.i_bat
    }

    /// Напруга на виході
    pub fn voltage(&self) -> f64 {
        pf(self.y(0) - self.r * self.i_load)
    }
}

impl Device for Battery {
    fn base(&self) -> &DeviceBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        y[0] = y[0].clamp(0.0, self.e_max);

        self.i_bat = if self.u_gen <= y[0] {
            -self.i_load
        } else {
            (self.u_gen - y[0]) / (self.r + self.rd)
        };
    }

    fn ode_system(&mut self, _y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[0] = (self.i_bat - self.i_starter) * (self.e_max - self.e_min)
            / self.capacity
            / 3600.0;
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        let get = |field: &str, dst: &mut f64| {
            if let Some(v) = cfg.get_double(SECTION, field) {
                *dst = v;
            }
        };

        get("Emax", &mut self.e_max);
        get("Emin", &mut self.e_min);
        get("r", &mut self.r);
        get("Rd", &mut self.rd);
        get("Capacity", &mut self.capacity);

        self.set_y(0, self.e_max);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discharges_under_starter_load() {
        let mut b = Battery::new();
        b.set_y(0, 96.0);
        b.set_starter_current(1000.0);

        for i in 0..100 {
            b.step(i as f64 * 0.1, 0.1);
        }

        assert!(b.voltage() < 96.0);
        assert!(b.voltage() > 84.0);
    }

    #[test]
    fn charges_from_generator() {
        let mut b = Battery::new();
        b.set_y(0, 90.0);
        b.set_charge_voltage(100.0);
        b.step(0.0, 0.1);

        assert!(b.charge_current() > 0.0);
        assert!(b.y(0) > 90.0);
    }
}
