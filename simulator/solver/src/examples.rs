//! Еталонні системи з точним розв'язком — для тестів і порівняння методів.

use crate::OdeSystem;

/// `y' = -k·y`, розв'язок `y0·e^(-k·t)`
#[derive(Debug, Clone, Copy)]
pub struct Decay {
    pub k: f64,
}

impl Decay {
    pub fn exact(&self, y0: f64, t: f64) -> f64 {
        y0 * (-self.k * t).exp()
    }
}

impl OdeSystem for Decay {
    fn calc_derivative(&mut self, y: &[f64], dydt: &mut [f64], _t: f64, _dt: f64) {
        for (d, &v) in dydt.iter_mut().zip(y) {
            *d = -self.k * v;
        }
    }
}

/// Гармонічний осцилятор `x'' = -ω²x` як система `[x, v]`.
/// Розв'язок з `x(0)=1, v(0)=0`: `x = cos ωt`.
#[derive(Debug, Clone, Copy)]
pub struct Oscillator {
    pub omega: f64,
}

impl Oscillator {
    pub fn energy(&self, y: &[f64]) -> f64 {
        0.5 * (y[1] * y[1] + self.omega * self.omega * y[0] * y[0])
    }
}

impl OdeSystem for Oscillator {
    fn calc_derivative(&mut self, y: &[f64], dydt: &mut [f64], _t: f64, _dt: f64) {
        dydt[0] = y[1];
        dydt[1] = -self.omega * self.omega * y[0];
    }
}

/// Проінтегрувати `sys` фіксованим бажаним кроком до `t_end`.
/// Повертає фактичний кінцевий час (адаптивний метод може трохи перескочити).
pub fn integrate(
    solver: &mut dyn crate::Solver,
    sys: &mut dyn OdeSystem,
    y: &mut [f64],
    t_end: f64,
    mut dt: f64,
    limits: crate::StepLimits,
) -> Result<f64, crate::SolverError> {
    let mut dydt = vec![0.0; y.len()];
    let mut t = 0.0;
    while t < t_end - 1e-12 {
        let h = dt.min(t_end - t);
        let mut try_dt = h;
        t += solver.step(sys, y, &mut dydt, t, &mut try_dt, limits)?;
        // зберігаємо рекомендацію адаптивного методу на наступний крок
        if try_dt != h {
            dt = try_dt;
        }
    }
    Ok(t)
}
