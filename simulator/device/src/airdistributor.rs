//! Базовий повітророзподільник. Порт C++ `AirDistributor`.
//!
//! Власний стан — тиски від магістралей, що приходять ззовні, і потоки,
//! що повертаються в них. Конкретні розподільники (vr483, електро-)
//! реалізують `Device` + `BrakeDevice` + `AirDistributor`.

use crate::brake_device::BrakeDevice;

/// Дані, спільні для всіх повітророзподільників (поля C++ `protected`)
#[derive(Debug, Clone, Copy, Default)]
pub struct AirDistributorState {
    /// Тиск у гальмівній магістралі
    pub p_bp: f64,
    /// Тиск у гальмівних циліндрах (або імпульсній магістралі)
    pub p_bc: f64,
    /// Тиск у запасному резервуарі
    pub p_sr: f64,
    pub q_bp: f64,
    pub q_bc: f64,
    pub q_sr: f64,
}

pub trait AirDistributor: BrakeDevice {
    fn ad(&self) -> &AirDistributorState;
    fn ad_mut(&mut self) -> &mut AirDistributorState;

    fn set_bp_pressure(&mut self, value: f64) {
        self.ad_mut().p_bp = value;
    }
    /// Потік у гальмівну магістраль
    fn bp_flow(&self) -> f64 {
        self.ad().q_bp
    }
    fn set_bc_pressure(&mut self, value: f64) {
        self.ad_mut().p_bc = value;
    }
    /// Потік у гальмівні циліндри (або імпульсну магістраль)
    fn bc_flow(&self) -> f64 {
        self.ad().q_bc
    }
    fn set_sr_pressure(&mut self, value: f64) {
        self.ad_mut().p_sr = value;
    }
    /// Потік у запасний резервуар
    fn sr_flow(&self) -> f64 {
        self.ad().q_sr
    }
}
