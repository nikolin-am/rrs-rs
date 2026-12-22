//! Базовий електроповітророзподільник. Порт C++ `ElectroAirDistributor`.
//!
//! Як і `AirDistributor`, власної фізики не має: це стан плюс доступ до
//! сигналів. Конкретний електроповітророзподільник (модуль 305 тощо)
//! реалізує `Device` + `BrakeDevice` + `ElectroAirDistributor`.
//!
//! Від звичайного відрізняється тим, що вентилі керуються по лініях ЕПТ
//! (напруга/частота — вхід, споживаний струм — вихід), а з гальмівними
//! циліндрами й запасним резервуаром він взаємодіє через проміжний
//! повітророзподільник: бачить тиски, які той «показує», і віддає йому потоки.

use crate::brake_device::BrakeDevice;

#[derive(Debug, Clone, Default)]
pub struct ElectroAirDistributorState {
    /// Стан електромагнітних вентилів
    pub valve_state: Vec<bool>,
    /// Напруга, частота й споживаний струм у лініях ЕПТ
    pub voltage: Vec<f64>,
    pub frequency: Vec<f64>,
    pub current: Vec<f64>,
    /// Тиск у магістралі ГЦ (ззовні) і тиск ГЦ, що бачить повітророзподільник
    pub p_bc: f64,
    pub p_airdist_bc: f64,
    /// Тиск у ЗР (ззовні) і тиск ЗР, що бачить повітророзподільник
    pub p_sr: f64,
    pub p_airdist_sr: f64,
    /// Потік із повітророзподільника в ГЦ / ЗР
    pub q_airdist_bc: f64,
    pub q_airdist_sr: f64,
    /// Потік у магістраль ГЦ / ЗР
    pub q_bc: f64,
    pub q_sr: f64,
}

pub trait ElectroAirDistributor: BrakeDevice {
    fn ead(&self) -> &ElectroAirDistributorState;
    fn ead_mut(&mut self) -> &mut ElectroAirDistributorState;

    // ---- електромагнітні вентилі ----

    fn set_valves_number(&mut self, num: usize) {
        self.ead_mut().valve_state = vec![false; num];
    }

    fn valves_number(&self) -> usize {
        self.ead().valve_state.len()
    }

    fn valve_state(&self, idx: usize) -> bool {
        self.ead().valve_state.get(idx).copied().unwrap_or(false)
    }

    // ---- лінії ЕПТ ----

    /// Скинути всі лінії в нуль, як у C++ (`resize` + `fill(0.0)`)
    fn set_control_lines_number(&mut self, num: usize) {
        let s = self.ead_mut();
        s.voltage = vec![0.0; num];
        s.frequency = vec![0.0; num];
        s.current = vec![0.0; num];
    }

    fn control_lines_number(&self) -> usize {
        self.ead().voltage.len()
    }

    fn set_voltage(&mut self, idx: usize, value: f64) {
        if let Some(v) = self.ead_mut().voltage.get_mut(idx) {
            *v = value;
        }
    }

    fn set_frequency(&mut self, idx: usize, value: f64) {
        if let Some(v) = self.ead_mut().frequency.get_mut(idx) {
            *v = value;
        }
    }

    /// Споживаний струм із лінії
    fn current(&self, idx: usize) -> f64 {
        self.ead().current.get(idx).copied().unwrap_or(0.0)
    }

    // ---- магістраль ГЦ ----

    fn set_bc_pressure(&mut self, value: f64) {
        self.ead_mut().p_bc = value;
    }

    fn airdist_bc_pressure(&self) -> f64 {
        self.ead().p_airdist_bc
    }

    fn set_airdist_bc_flow(&mut self, value: f64) {
        self.ead_mut().q_airdist_bc = value;
    }

    fn bc_flow(&self) -> f64 {
        self.ead().q_bc
    }

    // ---- запасний резервуар ----

    fn set_sr_pressure(&mut self, value: f64) {
        self.ead_mut().p_sr = value;
    }

    fn airdist_sr_pressure(&self) -> f64 {
        self.ead().p_airdist_sr
    }

    fn set_airdist_sr_flow(&mut self, value: f64) {
        self.ead_mut().q_airdist_sr = value;
    }

    fn sr_flow(&self) -> f64 {
        self.ead().q_sr
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::{Device, DeviceBase};

    struct Probe {
        base: DeviceBase,
        ead: ElectroAirDistributorState,
    }

    impl Device for Probe {
        fn base(&self) -> &DeviceBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base
        }
        fn ode_system(&mut self, _y: &[f64], _d: &mut [f64], _t: f64) {}
    }
    impl BrakeDevice for Probe {}
    impl ElectroAirDistributor for Probe {
        fn ead(&self) -> &ElectroAirDistributorState {
            &self.ead
        }
        fn ead_mut(&mut self) -> &mut ElectroAirDistributorState {
            &mut self.ead
        }
    }

    fn probe() -> Probe {
        Probe { base: DeviceBase::new(), ead: ElectroAirDistributorState::default() }
    }

    #[test]
    fn valves_and_lines_are_bounds_checked() {
        let mut p = probe();
        assert_eq!(p.valves_number(), 0);
        p.set_valves_number(3);
        assert_eq!(p.valves_number(), 3);
        assert!(!p.valve_state(2) && !p.valve_state(10));

        p.set_control_lines_number(2);
        p.set_voltage(1, 50.0);
        p.set_voltage(5, 1.0); // поза межами — ігнорується
        p.set_frequency(0, 400.0);
        assert_eq!(p.control_lines_number(), 2);
        assert_eq!(p.ead().voltage, vec![0.0, 50.0]);
        assert_eq!(p.ead().frequency, vec![400.0, 0.0]);
        assert_eq!(p.current(1), 0.0);
        assert_eq!(p.current(7), 0.0);
    }

    #[test]
    fn resizing_lines_resets_them() {
        let mut p = probe();
        p.set_control_lines_number(2);
        p.set_voltage(0, 9.0);
        p.set_control_lines_number(2);
        assert_eq!(p.ead().voltage, vec![0.0, 0.0]);
    }

    #[test]
    fn air_interfaces_are_independent() {
        let mut p = probe();
        p.set_bc_pressure(0.3);
        p.set_sr_pressure(0.5);
        p.set_airdist_bc_flow(1.0);
        p.set_airdist_sr_flow(2.0);
        // «що бачить розподільник» і «що йде ззовні» — різні поля
        assert_eq!(p.airdist_bc_pressure(), 0.0);
        assert_eq!(p.airdist_sr_pressure(), 0.0);
        assert_eq!(p.bc_flow(), 0.0);
        assert_eq!(p.ead().p_bc, 0.3);
        assert_eq!(p.ead().q_airdist_sr, 2.0);
    }
}
