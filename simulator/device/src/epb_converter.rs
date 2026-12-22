//! Статичний перетворювач живлення ЕПТ. Порт C++ класу `EPBConverter`.
//!
//! U_out = ks · U_bat − r · |I_out|

use crate::device::{ConfigReader, Device, DeviceBase};

const SECTION: &str = "Device";

pub struct EpbConverter {
    base: DeviceBase,

    /// Напруга живлення перетворювача (акумуляторна батарея)
    u_bat: f64,
    /// Внутрішній опір
    r: f64,
    /// Коефіцієнт передачі
    ks: f64,
    /// Вихідна частота змінного струму в блок керування ЕПТ
    f: f64,
    /// Вихідна напруга в блок керування ЕПТ
    u_out: f64,
    /// Вихідний струм, що споживають прилади гальмування
    i_out: f64,
}

impl Default for EpbConverter {
    fn default() -> Self {
        Self {
            base: DeviceBase::new(),
            u_bat: 0.0,
            r: 1.87,
            ks: 1.145,
            f: 625.0,
            u_out: 0.0,
            i_out: 0.0,
        }
    }
}

impl EpbConverter {
    pub fn new() -> Self {
        Self::default()
    }

    /// Задати вхідну напругу від мережі локомотива
    pub fn set_input_voltage(&mut self, value: f64) {
        self.u_bat = value;
    }

    /// Задати струм, що споживають ЕПТ
    pub fn set_output_current(&mut self, value: f64) {
        self.i_out = value;
    }

    /// Струм, що споживають ЕПТ
    pub fn output_current(&self) -> f64 {
        self.i_out
    }

    /// Вихідна напруга для керування ЕПТ
    pub fn output_voltage(&self) -> f64 {
        self.u_out
    }

    /// Частота змінного струму для керування ЕПТ
    pub fn output_frequency(&self) -> f64 {
        self.f
    }
}

impl Device for EpbConverter {
    fn base(&self) -> &DeviceBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    /// ОДУ немає
    fn ode_system(&mut self, _y: &[f64], _dydt: &mut [f64], _t: f64) {}

    fn step(&mut self, _t: f64, _dt: f64) {
        self.u_out = self.ks * self.u_bat - self.r * self.i_out.abs();
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        let fields: [(&str, &mut f64); 3] = [
            ("r", &mut self.r),
            ("ks", &mut self.ks),
            ("f", &mut self.f),
        ];
        for (key, dst) in fields {
            if let Some(v) = cfg.get_double(SECTION, key) {
                *dst = v;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::epb_2line_control::EpbControl;

    #[test]
    fn idle_voltage() {
        let mut c = EpbConverter::new();
        c.set_input_voltage(50.0);
        c.step(0.0, 0.01);
        assert!((c.output_voltage() - 57.25).abs() < 1e-12);
    }

    #[test]
    fn load_drops_voltage_sign_independent() {
        let mut c = EpbConverter::new();
        c.set_input_voltage(50.0);

        c.set_output_current(1.5);
        c.step(0.0, 0.01);
        let u_pos = c.output_voltage();

        c.set_output_current(-1.5);
        c.step(0.0, 0.01);
        let u_neg = c.output_voltage();

        assert_eq!(u_pos, u_neg);
        assert!((u_pos - (57.25 - 1.87 * 1.5)).abs() < 1e-12);
    }

    /// Ланцюжок як у VL60pk::stepEPB: батарея → перетворювач → блок керування.
    #[test]
    fn converter_feeds_control() {
        let mut conv = EpbConverter::new();
        let mut ctrl = EpbControl::new();

        conv.set_input_voltage(50.0);
        conv.set_output_current(2.0);
        conv.step(0.0, 0.01);

        ctrl.set_input_voltage(conv.output_voltage());
        ctrl.set_control_voltage(conv.output_voltage());
        ctrl.set_brake_state(true);
        ctrl.step(0.0, 0.01);

        assert_eq!(ctrl.work_voltage(), conv.output_voltage());
        assert!(ctrl.state_brake_lamp());

        // Розряджена батарея — ЕПТ знеструмлений
        conv.set_input_voltage(30.0);
        conv.step(0.0, 0.01);
        ctrl.set_input_voltage(conv.output_voltage());
        ctrl.step(0.0, 0.01);
        assert_eq!(ctrl.work_voltage(), 0.0);
    }
}
