//! Авторежим (базовий). Порт C++ класу `BrakeAutoMode`.
//!
//! Ієрархія C++: Device -> BrakeDevice -> BrakeAutoMode -> конкретний авторежим.
//! Тут у проміжного класу з'являються власні поля, тому:
//!   - стан:      `BrakeAutoModeBase { device: DeviceBase, ... }`
//!   - поведінка: `trait BrakeAutoMode: BrakeDevice` з аксесорами до стану
//!     та методами за замовчуванням.

use crate::brake_device::BrakeDevice;
use crate::device::DeviceBase;

/// Тиск у робочій камері авторежиму (індекс у векторі стану)
pub const AUTO_MODE_WORK_PRESSURE: usize = 0;

//------------------------------------------------------------------------------
// Стан (protected-поля C++ класу + стан Device)
//------------------------------------------------------------------------------
#[derive(Default)]
pub struct BrakeAutoModeBase {
    pub device: DeviceBase,

    /// Рівень стиснення штока авторежиму (завантаження вагона), 0..1
    pub payload_coeff: f64,
    /// Тиск у гальмівному циліндрі, МПа
    pub p_bc: f64,
    /// Потік від повітророзподільника для керування ГЦ
    pub q_ad_bc: f64,
    /// Потік у магістраль гальмівних циліндрів
    pub q_bc: f64,
}

impl BrakeAutoModeBase {
    pub fn new() -> Self {
        Self::default()
    }
}

//------------------------------------------------------------------------------
// Поведінка
//------------------------------------------------------------------------------
pub trait BrakeAutoMode: BrakeDevice {
    fn auto_mode(&self) -> &BrakeAutoModeBase;
    fn auto_mode_mut(&mut self) -> &mut BrakeAutoModeBase;

    /// Задати рівень стиснення штока (завантаження вагона), 0..1
    fn set_payload_coeff(&mut self, value: f64) {
        self.auto_mode_mut().payload_coeff = value.clamp(0.0, 1.0);
    }

    /// Задати потік від повітророзподільника
    fn set_air_dist_bc_flow(&mut self, value: f64) {
        self.auto_mode_mut().q_ad_bc = value;
    }

    /// Тиск у робочій камері (імітує тиск у ГЦ для повітророзподільника)
    fn air_dist_bc_pressure(&self) -> f64 {
        self.y(AUTO_MODE_WORK_PRESSURE)
    }

    /// Задати тиск у магістралі ГЦ (або імпульсній магістралі)
    fn set_bc_pressure(&mut self, value: f64) {
        self.auto_mode_mut().p_bc = value;
    }

    /// Потік у магістраль ГЦ (або імпульсну магістраль)
    fn bc_flow(&self) -> f64 {
        self.auto_mode().q_bc
    }
}

//------------------------------------------------------------------------------
// Приклад конкретного авторежиму (умовна модель, лише для перевірки ієрархії)
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Device;

    struct SimpleAutoMode {
        base: BrakeAutoModeBase,
        /// Мінімальне передаточне число (порожній вагон)
        k_min: f64,
        /// Коефіцієнт перетікання в ГЦ
        k_flow: f64,
    }

    impl Device for SimpleAutoMode {
        fn base(&self) -> &DeviceBase {
            &self.base.device
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base.device
        }

        fn pre_step(&mut self, y: &mut [f64], _t: f64) {
            let b = &mut self.base;
            let ratio = self.k_min + (1.0 - self.k_min) * b.payload_coeff;
            b.q_bc = self.k_flow * (ratio * y[AUTO_MODE_WORK_PRESSURE] - b.p_bc);
        }

        fn ode_system(&mut self, _y: &[f64], dydt: &mut [f64], _t: f64) {
            dydt[AUTO_MODE_WORK_PRESSURE] = self.base.q_ad_bc;
        }
    }

    impl BrakeDevice for SimpleAutoMode {}

    impl BrakeAutoMode for SimpleAutoMode {
        fn auto_mode(&self) -> &BrakeAutoModeBase {
            &self.base
        }
        fn auto_mode_mut(&mut self) -> &mut BrakeAutoModeBase {
            &mut self.base
        }
    }

    #[test]
    fn payload_scales_bc_flow() {
        let make = || SimpleAutoMode {
            base: BrakeAutoModeBase::new(),
            k_min: 0.4,
            k_flow: 1.0,
        };

        let mut empty = make();
        let mut loaded = make();
        empty.set_payload_coeff(0.0);
        loaded.set_payload_coeff(5.0); // має обрізатися до 1.0
        assert_eq!(loaded.auto_mode().payload_coeff, 1.0);

        for d in [&mut empty, &mut loaded] {
            d.set_y(AUTO_MODE_WORK_PRESSURE, 0.4);
            d.step(0.0, 0.01);
        }

        assert!(loaded.bc_flow() > empty.bc_flow());
        assert_eq!(empty.air_dist_bc_pressure(), 0.4);
    }

    #[test]
    fn works_as_trait_object() {
        let mut d: Box<dyn BrakeAutoMode> = Box::new(SimpleAutoMode {
            base: BrakeAutoModeBase::new(),
            k_min: 0.4,
            k_flow: 1.0,
        });
        d.init(0.5, 0.9); // BrakeDevice
        d.set_air_dist_bc_flow(1.0); // BrakeAutoMode
        d.step(0.0, 0.1); // Device
        assert!((d.air_dist_bc_pressure() - 0.1).abs() < 1e-12);
    }
}
