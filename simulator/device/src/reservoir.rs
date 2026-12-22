//! Резервуар (ємність) постійного об'єму. Порт C++ класу `Reservoir`.
//!
//! `dp/dt = (Q − k_leak·p) / V`, де `Q` — витрата в резервуар, `k_leak` —
//! коефіцієнт витоку.

use crate::brake_device::BrakeDevice;
use crate::device::{Device, DeviceBase};

pub struct Reservoir {
    base: DeviceBase,
    volume: f64,
    flow: f64,
    k_leak: f64,
}

impl Reservoir {
    pub fn new(volume: f64) -> Self {
        Self { base: DeviceBase::new(), volume, flow: 0.0, k_leak: 0.0 }
    }

    pub fn set_flow(&mut self, value: f64) {
        self.flow = value;
    }

    pub fn set_leak_coeff(&mut self, value: f64) {
        self.k_leak = value;
    }

    pub fn pressure(&self) -> f64 {
        self.y(0)
    }
}

impl Device for Reservoir {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }
    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[0] = (self.flow - self.k_leak * y[0]) / self.volume;
    }
}

impl BrakeDevice for Reservoir {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fills_with_constant_flow() {
        let mut r = Reservoir::new(0.1);
        r.set_flow(0.01);
        for i in 0..1000 {
            r.step(i as f64 * 0.001, 0.001);
        }
        // dp = Q·t/V = 0.01·1/0.1
        assert!((r.pressure() - 0.1).abs() < 1e-9);
    }

    #[test]
    fn leaks_exponentially() {
        let mut r = Reservoir::new(0.1);
        r.set_y(0, 0.5);
        r.set_leak_coeff(0.1); // τ = V/k = 1 с
        for i in 0..1000 {
            r.step(i as f64 * 0.001, 0.001);
        }
        assert!((r.pressure() - 0.5 * (-1.0f64).exp()).abs() < 1e-3);
    }

    #[test]
    fn equilibrium_with_flow_and_leak() {
        let mut r = Reservoir::new(0.05);
        r.set_flow(0.02);
        r.set_leak_coeff(0.1);
        for i in 0..20000 {
            r.step(i as f64 * 0.001, 0.001);
        }
        assert!((r.pressure() - 0.2).abs() < 1e-3); // Q/k
    }
}
