//! Тормозна рычажна передача з гальмівним циліндром. Порт C++ класу `BrakeMech`.
//!
//! Тиск у ГЦ: `dp/dt = (Q − k_leak·p) / V`. З тиску виходять:
//! - хід штока (від `p_begin` до `p_end`);
//! - натискання на колодку `K` (тс), лінійно від `p_end` до `p_max`;
//! - гальмівний момент осі: `колодок_на_вісь · K·φ(K, v)·g·1000 · r_еф`,
//!   де `φ` — коефіцієнт тертя колодки залежно від матеріалу та швидкості.

use physics::math_funcs::cut;
use physics::Physics;

use crate::device::{ConfigReader, Device, DeviceBase, ZERO};

/// Матеріал гальмівних колодок
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ShoeType {
    /// Чавун
    Iron,
    /// Фосфористий чавун
    IronPh,
    /// Композит
    Composite,
    /// Невідомий матеріал: коефіцієнт тертя 0, як у C++
    Unknown(String),
}

impl ShoeType {
    pub fn parse(name: &str) -> Self {
        match name {
            "iron" => Self::Iron,
            "iron-ph" => Self::IronPh,
            "composite" => Self::Composite,
            other => Self::Unknown(other.to_owned()),
        }
    }
}

pub struct BrakeMech {
    base: DeviceBase,
    axis_num: usize,
    cyl_num: i32,
    cyl_d: f64,
    s: f64,
    stock_out_max: f64,
    stock_out_coeff: f64,
    stock_out_cur: f64,
    v0: f64,
    v: f64,
    q: f64,
    k_leak: f64,
    p_begin: f64,
    p_end: f64,
    p_max: f64,
    k_max: f64,
    k_hb_max: f64,
    k_coef: f64,
    k: f64,
    shoes_per_axis: i32,
    axis_omega: Vec<f64>,
    wheel_r: f64,
    eff_r: f64,
    brake_torque: Vec<f64>,
    shoe_type: ShoeType,
    hb_level: f64,
}

impl BrakeMech {
    pub fn new(axis_num: usize) -> Self {
        let cyl_d = 0.356;
        let s = Physics::PI * cyl_d * cyl_d / 4.0;
        let stock_out_max = 0.085;
        let v0 = 1.0e-3;
        let mut m = Self {
            base: DeviceBase::new(),
            axis_num: 0,
            cyl_num: 1,
            cyl_d,
            s,
            stock_out_max,
            stock_out_coeff: 0.0,
            stock_out_cur: 0.0,
            v0,
            v: (v0 + s * stock_out_max) * 1.0,
            q: 0.0,
            k_leak: 0.0,
            p_begin: 0.02,
            p_end: 0.04,
            p_max: 0.4,
            k_max: 3.0,
            k_hb_max: 3.0,
            k_coef: 0.0,
            k: 0.0,
            shoes_per_axis: 2,
            axis_omega: Vec::new(),
            wheel_r: 0.475,
            eff_r: 0.475,
            brake_torque: Vec::new(),
            shoe_type: ShoeType::Iron,
            hb_level: 0.0,
        };
        m.set_axis_num(axis_num);
        m
    }

    pub fn set_bc_flow(&mut self, value: f64) {
        self.q = value;
    }

    pub fn set_leak_coeff(&mut self, value: f64) {
        self.k_leak = value;
    }

    /// Тиск у гальмівному циліндрі
    pub fn bc_pressure(&self) -> f64 {
        self.y(0)
    }

    /// Хід штока, частка від максимального (0..1)
    pub fn stock_out_coeff(&self) -> f64 {
        self.stock_out_coeff
    }

    /// Хід штока, м
    pub fn stock_out(&self) -> f64 {
        self.stock_out_cur
    }

    /// Натискання на колодку, тс
    pub fn shoe_force(&self) -> f64 {
        self.k
    }

    /// Натискання як частка від максимального
    pub fn shoe_force_coeff(&self) -> f64 {
        self.k_coef
    }

    pub fn set_axis_num(&mut self, num: usize) {
        self.axis_num = num;
        self.axis_omega = vec![0.0; num];
        self.brake_torque = vec![0.0; num];
    }

    pub fn set_wheel_radius(&mut self, value: f64) {
        self.wheel_r = value;
    }

    pub fn set_eff_fric_radius(&mut self, value: f64) {
        self.eff_r = value;
    }

    pub fn set_angular_velocity(&mut self, idx: usize, value: f64) {
        if let Some(w) = self.axis_omega.get_mut(idx) {
            *w = value;
        }
    }

    pub fn brake_torque(&self, idx: usize) -> f64 {
        self.brake_torque.get(idx).copied().unwrap_or(0.0)
    }

    /// Ручне гальмо: 0..1 від максимального натискання `HandBrakeShoeForceMax`
    pub fn set_hand_brake_force_level(&mut self, level: f64) {
        self.hb_level = cut(level, 0.0, 1.0);
    }

    /// Коефіцієнт тертя колодки; `k` — натискання, тс, `v` — швидкість, м/с
    fn phi(&self, k: f64, v: f64) -> f64 {
        let vk = Physics::KMH * v.abs();
        match self.shoe_type {
            ShoeType::Iron => 0.6 * (16.0 * k + 100.0) * (vk + 100.0) / (80.0 * k + 100.0) / (5.0 * vk + 100.0),
            ShoeType::IronPh => 0.5 * (16.0 * k + 100.0) * (vk + 100.0) / (52.0 * k + 100.0) / (5.0 * vk + 100.0),
            ShoeType::Composite => {
                let c = self.eff_r / self.wheel_r;
                0.44 * (k + 20.0) * (vk * c + 150.0) / (4.0 * k + 20.0) / (2.0 * vk * c + 150.0)
            }
            ShoeType::Unknown(_) => 0.0,
        }
    }
}

impl Device for BrakeMech {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[0] = (self.q - self.k_leak * y[0]) / self.v;
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        let p = y[0];
        self.stock_out_coeff = ((p - self.p_begin) / (self.p_end - self.p_begin)).clamp(0.0, 1.0);
        self.stock_out_cur = self.stock_out_coeff * self.stock_out_max;

        if p - self.p_end > ZERO {
            self.k_coef = (p - self.p_end) / (self.p_max - self.p_end);
            self.k = self.k_coef * self.k_max;
        } else {
            self.k_coef = 0.0;
            self.k = 0.0;
        }

        for i in 0..self.axis_num {
            self.k = self.k.max(self.hb_level * self.k_hb_max);
            let v = self.axis_omega[i] * self.wheel_r;
            let shoe_force = self.k * self.phi(self.k, v) * Physics::G * 1000.0;
            self.brake_torque[i] = f64::from(self.shoes_per_axis) * shoe_force * self.eff_r;
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        const SEC: &str = "Device";

        if let Some(n) = cfg.get_int(SEC, "AxisNum").filter(|&n| n > 0) {
            self.set_axis_num(n as usize);
        }
        if let Some(v) = cfg.get_int(SEC, "CylindersNum") {
            self.cyl_num = v;
        }
        if let Some(v) = cfg.get_double(SEC, "CylindersDiameter") {
            self.cyl_d = v;
        }
        self.s = Physics::PI * self.cyl_d * self.cyl_d / 4.0;

        if let Some(v) = cfg.get_double(SEC, "StockOut") {
            self.stock_out_max = v;
        }
        if let Some(v) = cfg.get_double(SEC, "DeadVolume").filter(|&v| v > 1e-3) {
            self.v0 = v;
        }
        // Об'єм ГЦ. Увага: у конструкторі C++ множник `cyl_num` стоїть на
        // всій сумі, а тут — лише на ході штока; для одного циліндра різниці немає.
        self.v = self.v0 + self.s * self.stock_out_max * f64::from(self.cyl_num);

        if let Some(v) = cfg.get_double(SEC, "kLeak") {
            self.k_leak = v;
        }
        if let Some(v) = cfg.get_double(SEC, "pBegin") {
            self.p_begin = v;
        }
        if let Some(v) = cfg.get_double(SEC, "pEnd") {
            self.p_end = v;
        }
        if let Some(v) = cfg.get_double(SEC, "pMax") {
            self.p_max = v;
        }
        if let Some(v) = cfg.get_double(SEC, "Kmax") {
            self.k_max = v;
        }
        if let Some(v) = cfg.get_int(SEC, "ShoesAxis") {
            self.shoes_per_axis = v;
        }
        if let Some(v) = cfg.get_double(SEC, "EffRadius") {
            self.eff_r = v;
        }
        if let Some(v) = cfg.get_string(SEC, "ShoeType") {
            self.shoe_type = ShoeType::parse(&v);
        }
        // Початковий тиск: за відсутності ключа, як у C++, обнуляє тиск
        let p0 = cfg.get_double(SEC, "InitPressure").unwrap_or(0.0);
        self.set_y(0, p0);

        if let Some(v) = cfg.get_double(SEC, "HandBrakeShoeForceMax") {
            self.k_hb_max = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    use std::path::Path;

    #[derive(Default)]
    struct MapCfg(HashMap<String, String>);

    impl ConfigReader for MapCfg {
        fn load(&mut self, _p: &Path) -> bool {
            true
        }
        fn get_string(&self, _s: &str, f: &str) -> Option<String> {
            self.0.get(f).cloned()
        }
        fn get_int(&self, s: &str, f: &str) -> Option<i32> {
            self.get_string(s, f)?.parse().ok()
        }
        fn get_double(&self, s: &str, f: &str) -> Option<f64> {
            self.get_string(s, f)?.parse().ok()
        }
    }

    /// Конфіг carbrakes-mech-composite.xml
    fn composite() -> MapCfg {
        let items = [
            ("CylindersNum", "1"),
            ("CylindersDiameter", "0.356"),
            ("StockOut", "0.085"),
            ("DeadVolume", "5.0e-3"),
            ("kLeak", "1.0e-6"),
            ("pBegin", "0.02"),
            ("pEnd", "0.04"),
            ("pMax", "0.4"),
            ("Kmax", "1.03"),
            ("ShoesAxis", "4"),
            ("ShoeType", "composite"),
            ("InitPressure", "0.0"),
        ];
        MapCfg(items.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect())
    }

    fn car() -> BrakeMech {
        let mut m = BrakeMech::new(4);
        m.load_config(&composite());
        m
    }

    #[test]
    fn full_pressure_gives_kmax_and_torque() {
        let mut m = car();
        m.set_y(0, 0.4);
        m.step(0.0, 0.01);
        assert!((m.shoe_force() - 1.03).abs() < 1e-12);
        assert_eq!(m.stock_out_coeff(), 1.0);

        // композит, стан спокою: φ = 0.44·(K+20)/(4K+20)
        let phi = 0.44 * (1.03 + 20.0) / (4.0 * 1.03 + 20.0);
        let expected = 4.0 * 1.03 * phi * Physics::G * 1000.0 * 0.475;
        assert!((m.brake_torque(0) - expected).abs() < 1e-6);
        assert_eq!(m.brake_torque(0), m.brake_torque(3));
        assert_eq!(m.brake_torque(9), 0.0, "поза межами");
    }

    #[test]
    fn stock_moves_before_force_builds() {
        let mut m = car();
        m.set_y(0, 0.03); // між pBegin і pEnd
        m.step(0.0, 0.01);
        assert!((m.stock_out_coeff() - 0.5).abs() < 1e-9);
        assert_eq!(m.shoe_force(), 0.0, "колодки ще не притиснуті");
        assert_eq!(m.brake_torque(0), 0.0);
    }

    #[test]
    fn friction_falls_with_speed_for_iron() {
        let mut m = BrakeMech::new(1);
        let mut c = composite();
        c.0.insert("ShoeType".into(), "iron".into());
        m.load_config(&c);
        m.set_y(0, 0.4);
        m.step(0.0, 0.01);
        let still = m.brake_torque(0);
        m.set_angular_velocity(0, 80.0 / 3.6 / 0.475);
        m.step(0.01, 0.01);
        assert!(m.brake_torque(0) < still);
    }

    #[test]
    fn unknown_shoe_type_gives_no_torque() {
        let mut m = BrakeMech::new(1);
        let mut c = composite();
        c.0.insert("ShoeType".into(), "wood".into());
        m.load_config(&c);
        m.set_y(0, 0.4);
        m.step(0.0, 0.01);
        assert_eq!(m.brake_torque(0), 0.0);
    }

    #[test]
    fn hand_brake_applies_force_without_air() {
        let mut m = car();
        m.set_hand_brake_force_level(2.0); // обмежується до 1
        m.step(0.0, 0.01);
        assert_eq!(m.shoe_force(), 3.0, "K_hb_max за замовчуванням");
        assert!(m.brake_torque(0) > 0.0);
        m.set_hand_brake_force_level(0.0);
        m.step(0.01, 0.01);
        assert_eq!(m.shoe_force(), 0.0);
    }

    #[test]
    fn cylinder_fills_from_flow() {
        let mut m = car();
        m.set_bc_flow(1.0e-4);
        for i in 0..1000 {
            m.step(i as f64 * 0.001, 0.001);
        }
        // V = 5e-3 + π·0.356²/4·0.085 ≈ 1.33e-2, Δp ≈ Q·t/V ≈ 7.5 кПа·1e-3 МПа
        let v = 5.0e-3 + Physics::PI * 0.356 * 0.356 / 4.0 * 0.085;
        assert!((m.bc_pressure() - 1.0e-4 / v).abs() / (1.0e-4 / v) < 0.01);
    }

    #[test]
    fn missing_init_pressure_zeroes_cylinder() {
        let mut m = BrakeMech::new(2);
        m.set_y(0, 0.3);
        m.load_config(&MapCfg::default());
        assert_eq!(m.bc_pressure(), 0.0);
    }
}
