//! Класичний метод Рунге-Кутти 4-го порядку. Порт `RK4Solver` RRS.

use solver::{ensure_len, OdeSystem, Solver, SolverError, StepLimits};

#[derive(Debug, Default)]
pub struct Rk4Solver {
    k1: Vec<f64>,
    k2: Vec<f64>,
    k3: Vec<f64>,
    y1: Vec<f64>,
}

impl Solver for Rk4Solver {
    fn step(
        &mut self,
        sys: &mut dyn OdeSystem,
        y: &mut [f64],
        dydt: &mut [f64],
        t: f64,
        dt: &mut f64,
        _limits: StepLimits,
    ) -> Result<f64, SolverError> {
        let h = *dt;
        let n = y.len();
        self.set_ode_size(n);

        sys.calc_derivative(y, dydt, t, h);
        for i in 0..n {
            self.k1[i] = dydt[i];
            self.y1[i] = y[i] + self.k1[i] * h / 2.0;
        }

        sys.calc_derivative(&self.y1, dydt, t + h / 2.0, h);
        for i in 0..n {
            self.k2[i] = dydt[i];
            self.y1[i] = y[i] + self.k2[i] * h / 2.0;
        }

        sys.calc_derivative(&self.y1, dydt, t + h / 2.0, h);
        for i in 0..n {
            self.k3[i] = dydt[i];
            self.y1[i] = y[i] + self.k3[i] * h;
        }

        // k4 не зберігається: він уже лежить у dydt
        sys.calc_derivative(&self.y1, dydt, t + h, h);
        for i in 0..n {
            y[i] += (self.k1[i] + 2.0 * self.k2[i] + 2.0 * self.k3[i] + dydt[i]) * h / 6.0;
        }
        Ok(h)
    }

    fn set_ode_size(&mut self, n: usize) {
        for buf in [&mut self.k1, &mut self.k2, &mut self.k3, &mut self.y1] {
            ensure_len(buf, n);
        }
    }
}

/// Аналог `GET_MODULE(RK4Solver)`
pub fn create() -> Box<dyn Solver> {
    Box::<Rk4Solver>::default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use solver::examples::{integrate, Decay, Oscillator};

    fn err(h: f64) -> f64 {
        let mut sys = Decay { k: 1.0 };
        let mut y = [1.0];
        let mut s = Rk4Solver::default();
        integrate(&mut s, &mut sys, &mut y, 1.0, h, StepLimits::default()).unwrap();
        (y[0] - sys.exact(1.0, 1.0)).abs()
    }

    #[test]
    fn fourth_order() {
        let ratio = err(0.05) / err(0.025);
        assert!((ratio - 16.0).abs() < 0.5, "ratio = {ratio}");
    }

    #[test]
    fn oscillator_keeps_energy() {
        let mut sys = Oscillator { omega: 2.0 * std::f64::consts::PI };
        let mut y = [1.0, 0.0];
        let e0 = sys.energy(&y);
        let mut s = Rk4Solver::default();
        // 10 періодів кроком 3 мс (MaxStep з solver.xml)
        integrate(&mut s, &mut sys, &mut y, 10.0, 0.003, StepLimits::default()).unwrap();
        assert!((y[0] - 1.0).abs() < 1e-6, "x = {}", y[0]);
        assert!((sys.energy(&y) - e0).abs() / e0 < 1e-7);
    }
}
