//! Метод Ейлера з перерахунком (метод Хойна, 2-й порядок).
//! Порт `Euler2Solver` RRS.

use solver::{ensure_len, OdeSystem, Solver, SolverError, StepLimits};

#[derive(Debug, Default)]
pub struct Euler2Solver {
    k1: Vec<f64>,
    y1: Vec<f64>,
}

impl Solver for Euler2Solver {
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
        self.set_ode_size(y.len());

        // Предиктор
        sys.calc_derivative(y, dydt, t, h);
        for i in 0..y.len() {
            self.k1[i] = dydt[i];
            self.y1[i] = y[i] + self.k1[i] * h;
        }

        // Коректор
        sys.calc_derivative(&self.y1, dydt, t + h, h);
        for i in 0..y.len() {
            y[i] += (self.k1[i] + dydt[i]) * h / 2.0;
        }
        Ok(h)
    }

    fn set_ode_size(&mut self, n: usize) {
        ensure_len(&mut self.k1, n);
        ensure_len(&mut self.y1, n);
    }
}

/// Аналог `GET_MODULE(Euler2Solver)`
pub fn create() -> Box<dyn Solver> {
    Box::<Euler2Solver>::default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use solver::examples::{integrate, Decay};

    fn err(h: f64) -> f64 {
        let mut sys = Decay { k: 1.0 };
        let mut y = [1.0];
        let mut s = Euler2Solver::default();
        integrate(&mut s, &mut sys, &mut y, 1.0, h, StepLimits::default()).unwrap();
        (y[0] - sys.exact(1.0, 1.0)).abs()
    }

    #[test]
    fn second_order() {
        let ratio = err(0.01) / err(0.005);
        assert!((ratio - 4.0).abs() < 0.1, "ratio = {ratio}");
    }

    #[test]
    fn adapts_to_size_change() {
        // У C++ без ручного setODEsize тут був би вихід за межі буфера
        let mut s = Euler2Solver::default();
        let mut dt = 0.01;
        let lim = StepLimits::default();
        let mut y1 = [1.0];
        s.step(&mut Decay { k: 1.0 }, &mut y1, &mut [0.0], 0.0, &mut dt, lim).unwrap();
        let mut y3 = [1.0, 2.0, 3.0];
        s.step(&mut Decay { k: 1.0 }, &mut y3, &mut [0.0; 3], 0.0, &mut dt, lim).unwrap();
        assert!(y3[2] < 3.0);
    }
}
