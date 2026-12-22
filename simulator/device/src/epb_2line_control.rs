//! Блок керування двопровідним ЕПТ (EPB). Порт C++ класу `EPBControl`.
//!
//! Чистий дискретний автомат: ОДУ немає, `step` перевизначений повністю.
//!
//! Робоча лінія ЕПТ:
//!   відпуск    — змінний струм  (U, f)
//!   перекриша  — постійний, мінус (-U, 0)
//!   гальмування — постійний, плюс (+U, 0)

use crate::device::{Device, DeviceBase};

/// Номінальна напруга лінії ЕПТ, В
const U_NOM: f64 = 50.0;
/// Поріг спрацювання (80% номіналу)
const U_THRESHOLD: f64 = 0.8 * U_NOM;

pub struct EpbControl {
    base: DeviceBase,

    /// Напруга живлення лінії керування
    u: f64,
    /// Частота змінного струму для контролю ліній ЕПТ
    f: f64,
    /// Стан перекриші (від крана машиніста)
    is_hold: bool,
    /// Стан гальмування (від крана машиніста)
    is_brake: bool,

    /// Напруга в робочій лінії ЕПТ
    work_u: f64,
    /// Частота в робочій лінії ЕПТ
    work_f: f64,
    /// Напруга в контрольній лінії ЕПТ
    control_u: f64,
    /// Частота в контрольній лінії ЕПТ (у C++ задається, але не використовується)
    control_f: f64,

    /// Лампа «О» (відпуск)
    lamp_release: bool,
    /// Лампа «П» (перекриша)
    lamp_hold: bool,
    /// Лампа «Т» (гальмування)
    lamp_brake: bool,
}

impl Default for EpbControl {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            u: 0.0,
            f: 625.0,
            is_hold: false,
            is_brake: false,
            work_u: 0.0,
            work_f: 0.0,
            control_u: 0.0,
            control_f: 0.0,
            lamp_release: false,
            lamp_hold: false,
            lamp_brake: false,
        }
    }
}

impl EpbControl {
    pub fn new() -> Self {
        Self::default()
    }

    /// Задати вхідну напругу від перетворювача живлення
    pub fn set_input_voltage(&mut self, value: f64) {
        self.u = value;
    }

    /// Задати частоту змінного струму від перетворювача живлення
    pub fn set_input_frequency(&mut self, value: f64) {
        self.f = value;
    }

    /// Задати стан перекриші
    pub fn set_hold_state(&mut self, state: bool) {
        self.is_hold = state;
    }

    /// Задати стан гальмування
    pub fn set_brake_state(&mut self, state: bool) {
        self.is_brake = state;
    }

    /// Напруга в робочій лінії ЕПТ
    pub fn work_voltage(&self) -> f64 {
        self.work_u
    }

    /// Частота в робочій лінії ЕПТ
    pub fn work_frequency(&self) -> f64 {
        self.work_f
    }

    /// Задати напругу в контрольній лінії ЕПТ
    pub fn set_control_voltage(&mut self, value: f64) {
        self.control_u = value;
    }

    /// Задати частоту в контрольній лінії ЕПТ
    pub fn set_control_frequency(&mut self, value: f64) {
        self.control_f = value;
    }

    pub fn state_release_lamp(&self) -> bool {
        self.lamp_release
    }

    pub fn state_hold_lamp(&self) -> bool {
        self.lamp_hold
    }

    pub fn state_brake_lamp(&self) -> bool {
        self.lamp_brake
    }
}

impl Device for EpbControl {
    fn base(&self) -> &DeviceBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    /// ОДУ немає
    fn ode_system(&mut self, _y: &[f64], _dydt: &mut [f64], _t: f64) {}

    fn step(&mut self, _t: f64, _dt: f64) {
        // Наявність живлення
        if self.u <= U_THRESHOLD {
            self.lamp_release = false;
            self.lamp_hold = false;
            self.lamp_brake = false;
            self.work_u = 0.0;
            self.work_f = 0.0;
            return;
        }

        // Лампи вмикаються від реле, живленого від контрольного кола
        let control_relay = self.control_u.abs() > U_THRESHOLD;
        self.lamp_release = control_relay;
        self.lamp_hold = self.is_hold && control_relay;
        self.lamp_brake = self.is_brake && control_relay;

        (self.work_u, self.work_f) = if self.is_hold {
            // Перекриша — від'ємний постійний струм
            (-self.u, 0.0)
        } else if self.is_brake {
            // Гальмування — додатний постійний струм
            (self.u, 0.0)
        } else {
            // Відпуск — змінний струм
            (self.u, self.f)
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn powered() -> EpbControl {
        let mut c = EpbControl::new();
        c.set_input_voltage(50.0);
        c.set_control_voltage(50.0);
        c
    }

    #[test]
    fn no_power_no_output() {
        let mut c = powered();
        c.set_input_voltage(39.0);
        c.set_brake_state(true);
        c.step(0.0, 0.01);
        assert_eq!((c.work_voltage(), c.work_frequency()), (0.0, 0.0));
        assert!(!c.state_release_lamp() && !c.state_brake_lamp());
    }

    #[test]
    fn release_hold_brake() {
        let mut c = powered();

        c.step(0.0, 0.01);
        assert_eq!((c.work_voltage(), c.work_frequency()), (50.0, 625.0));
        assert!(c.state_release_lamp() && !c.state_hold_lamp() && !c.state_brake_lamp());

        c.set_hold_state(true);
        c.step(0.0, 0.01);
        assert_eq!((c.work_voltage(), c.work_frequency()), (-50.0, 0.0));
        assert!(c.state_hold_lamp());

        c.set_hold_state(false);
        c.set_brake_state(true);
        c.step(0.0, 0.01);
        assert_eq!((c.work_voltage(), c.work_frequency()), (50.0, 0.0));
        assert!(c.state_brake_lamp());
    }

    #[test]
    fn hold_has_priority_over_brake() {
        let mut c = powered();
        c.set_hold_state(true);
        c.set_brake_state(true);
        c.step(0.0, 0.01);
        assert_eq!(c.work_voltage(), -50.0);
    }

    #[test]
    fn broken_control_line_lamps_off_but_works() {
        // Обрив контрольної лінії: лампи гаснуть, робоча лінія живиться
        let mut c = powered();
        c.set_control_voltage(0.0);
        c.set_brake_state(true);
        c.step(0.0, 0.01);
        assert_eq!(c.work_voltage(), 50.0);
        assert!(!c.state_release_lamp() && !c.state_brake_lamp());
    }

    #[test]
    fn negative_control_voltage_counts() {
        // Контрольна лінія в перекриші під мінусом — реле однаково спрацьовує
        let mut c = powered();
        c.set_control_voltage(-50.0);
        c.step(0.0, 0.01);
        assert!(c.state_release_lamp());
    }
}
