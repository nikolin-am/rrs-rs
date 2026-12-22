//! Явний метод Ейлера (1-й порядок). Порт `EulerSolver` RRS.
//! Метод за замовчуванням у `cfg/solver.xml`.

use solver::{OdeSystem, Solver, SolverError, StepLimits};

#[derive(Debug, Default)]
pub struct EulerSolver;

impl Solver for EulerSolver {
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
        sys.calc_derivative(y, dydt, t, h);
        // Компілятор сам векторизує цикл без `__restrict__`/`#pragma ivdep`:
        // `&mut [f64]` і `&[f64]` гарантовано не перекриваються.
        for (yi, &di) in y.iter_mut().zip(dydt.iter()) {
            *yi += di * h;
        }
        Ok(h)
    }
}

/// Аналог `GET_MODULE(EulerSolver)`
pub fn create() -> Box<dyn Solver> {
    Box::new(EulerSolver)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solver::examples::{integrate, Decay};

    fn err(h: f64) -> f64 {
        let mut sys = Decay { k: 1.0 };
        let mut y = [1.0];
        integrate(&mut EulerSolver, &mut sys, &mut y, 1.0, h, StepLimits::default()).unwrap();
        (y[0] - sys.exact(1.0, 1.0)).abs()
    }

    #[test]
    fn first_order() {
        let ratio = err(0.01) / err(0.005);
        assert!((ratio - 2.0).abs() < 0.05, "ratio = {ratio}");
    }

    #[test]
    fn one_step_matches_formula() {
        let mut y = [2.0];
        let mut dydt = [0.0];
        let mut dt = 0.1;
        let taken = EulerSolver
            .step(&mut Decay { k: 3.0 }, &mut y, &mut dydt, 0.0, &mut dt, StepLimits::default())
            .unwrap();
        assert_eq!(taken, 0.1);
        assert!((y[0] - (2.0 - 3.0 * 2.0 * 0.1)).abs() < 1e-15);
    }
}
