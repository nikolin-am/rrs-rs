//! Базовий пристрій гальмівної системи. Порт C++ класу `BrakeDevice`.
//!
//! У C++ це проміжний абстрактний клас `Device -> BrakeDevice -> ...`.
//! У Rust — субтрейт: кожен `BrakeDevice` автоматично є `Device`.
//! Власних полів у класу немає, тож окремий `BrakeDeviceBase` не потрібен.

use crate::device::Device;

pub trait BrakeDevice: Device {
    /// Ініціалізація тиском у гальмівній (pBP) та живильній (pFL) магістралях.
    fn init(&mut self, _p_bp: f64, _p_fl: f64) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::DeviceBase;

    /// Умовний резервуар: тиск у ньому підтягується до тиску ГМ.
    struct Reservoir {
        base: DeviceBase,
        p_bp: f64,
    }

    impl Device for Reservoir {
        fn base(&self) -> &DeviceBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base
        }
        fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
            dydt[0] = (self.p_bp - y[0]) / 0.5;
        }
    }

    impl BrakeDevice for Reservoir {
        fn init(&mut self, p_bp: f64, _p_fl: f64) {
            self.p_bp = p_bp;
            self.set_y(0, p_bp);
        }
    }

    #[test]
    fn works_as_trait_object() {
        let mut devices: Vec<Box<dyn BrakeDevice>> = vec![Box::new(Reservoir {
            base: DeviceBase::new(),
            p_bp: 0.0,
        })];

        for d in devices.iter_mut() {
            d.init(0.5, 0.9); // метод BrakeDevice
            d.step(0.0, 0.01); // метод Device — доступний через супертрейт
        }

        assert_eq!(devices[0].y(0), 0.5);
    }
}
