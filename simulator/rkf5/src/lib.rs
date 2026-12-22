//! Метод Рунге-Кутти-Фельберга 4(5) з адаптивним кроком.
//! Порт `RKF5Solver` RRS.
//!
//! Береться розв'язок 5-го порядку, оцінка похибки — різниця між 5-м і 4-м
//! порядками (максимум за компонентами). Логіка кроку така ж, як у C++:
//! - похибка `>= local_err` → крок навпіл, повтор;
//! - похибка `<= local_err/32` → прийняти, наступний крок подвоїти
//!   (не більше `max_step`);
//! - між ними → прийняти, крок не змінювати.
//!
//! Виправлено: `step` повертає крок, який реально зроблено. У C++ Train після
//! кроку робив `t += dt`, а `dt` на той момент уже був подвоєний.
//! Час рахувався вдвічі швидше, ніж інтегрувався стан.

use solver::{ensure_len, OdeSystem, Solver, SolverError, StepLimits};

// Коефіцієнти розв'язку 5-го порядку
const C1: f64 = 16.0 / 135.0;
const C3: f64 = 6656.0 / 12825.0;
const C4: f64 = 28561.0 / 56430.0;
const C5: f64 = -9.0 / 50.0;
const C6: f64 = 2.0 / 55.0;

// Таблиця Бутчера
const B21: f64 = 0.25;
const B31: f64 = 3.0 / 32.0;
const B32: f64 = 9.0 / 32.0;
const B41: f64 = 1932.0 / 2197.0;
const B42: f64 = -7200.0 / 2197.0;
const B43: f64 = 7296.0 / 2197.0;
const B51: f64 = 439.0 / 216.0;
const B52: f64 = -8.0;
const B53: f64 = 3680.0 / 513.0;
const B54: f64 = -845.0 / 4104.0;
const B61: f64 = -8.0 / 27.0;
const B62: f64 = 2.0;
const B63: f64 = -3544.0 / 2565.0;
const B64: f64 = 1859.0 / 4104.0;
const B65: f64 = -11.0 / 40.0;

// Коефіцієнти оцінки похибки (5-й мінус 4-й порядок)
const E1: f64 = 1.0 / 360.0;
const E3: f64 = -128.0 / 4275.0;
const E4: f64 = -2197.0 / 75240.0;
const E5: f64 = 1.0 / 50.0;
const E6: f64 = 2.0 / 55.0;

/// Максимальна кількість спроб (`MAX_ITER`; цикл C++ робить до 101 спроби)
pub const MAX_ITER: u32 = 100;

#[derive(Debug, Default)]
pub struct Rkf5Solver {
    k: [Vec<f64>; 6],
    y1: Vec<f64>,
}

impl Rkf5Solver {
    /// Одна спроба кроку `h`: результат у `self.y1`, повертає оцінку похибки
    fn attempt(&mut self, sys: &mut dyn OdeSystem, y: &[f64], dydt: &mut [f64], t: f64, h: f64) -> f64 {
        let n = y.len();
        let [k1, k2, k3, k4, k5, k6] = &mut self.k;
        let y1 = &mut self.y1;

        sys.calc_derivative(y, dydt, t, h);
        for i in 0..n {
            k1[i] = h * dydt[i];
            y1[i] = y[i] + B21 * k1[i];
        }

        sys.calc_derivative(y1, dydt, t + h / 4.0, h);
        for i in 0..n {
            k2[i] = h * dydt[i];
            y1[i] = y[i] + B31 * k1[i] + B32 * k2[i];
        }

        sys.calc_derivative(y1, dydt, t + 3.0 * h / 8.0, h);
        for i in 0..n {
            k3[i] = h * dydt[i];
            y1[i] = y[i] + B41 * k1[i] + B42 * k2[i] + B43 * k3[i];
        }

        sys.calc_derivative(y1, dydt, t + 12.0 * h / 13.0, h);
        for i in 0..n {
            k4[i] = h * dydt[i];
            y1[i] = y[i] + B51 * k1[i] + B52 * k2[i] + B53 * k3[i] + B54 * k4[i];
        }

        sys.calc_derivative(y1, dydt, t + h, h);
        for i in 0..n {
            k5[i] = h * dydt[i];
            y1[i] = y[i] + B61 * k1[i] + B62 * k2[i] + B63 * k3[i] + B64 * k4[i] + B65 * k5[i];
        }

        sys.calc_derivative(y1, dydt, t + h / 2.0, h);
        let mut delta = 0.0_f64;
        for i in 0..n {
            k6[i] = h * dydt[i];
            let eps = (E1 * k1[i] + E3 * k3[i] + E4 * k4[i] + E5 * k5[i] + E6 * k6[i]).abs();
            y1[i] = y[i] + C1 * k1[i] + C3 * k3[i] + C4 * k4[i] + C5 * k5[i] + C6 * k6[i];
            // `if (delta < eps)` з C++: NaN сюди не потрапляє — так само
            if delta < eps {
                delta = eps;
            }
        }
        // ...але NaN у стані треба помітити, інакше крок буде "прийнято"
        if y1.iter().any(|v| !v.is_finite()) {
            return f64::INFINITY;
        }
        delta
    }
}

impl Solver for Rkf5Solver {
    fn step(
        &mut self,
        sys: &mut dyn OdeSystem,
        y: &mut [f64],
        dydt: &mut [f64],
        t: f64,
        dt: &mut f64,
        limits: StepLimits,
    ) -> Result<f64, SolverError> {
        self.set_ode_size(y.len());
        let StepLimits { max_step, local_err } = limits;

        for _ in 0..=MAX_ITER {
            let h = *dt;
            let delta = self.attempt(sys, y, dydt, t, h);

            if delta >= local_err {
                *dt = h / 2.0;
                continue;
            }
            if delta <= local_err / 32.0 {
                *dt = (2.0 * h).min(max_step);
            }
            y.copy_from_slice(&self.y1);
            return Ok(h);
        }

        Err(SolverError::NotConverged { iterations: MAX_ITER + 1, last_dt: *dt })
    }

    fn set_ode_size(&mut self, n: usize) {
        for buf in &mut self.k {
            ensure_len(buf, n);
        }
        ensure_len(&mut self.y1, n);
    }
}

/// Аналог `GET_MODULE(RKF5Solver)`
pub fn create() -> Box<dyn Solver> {
    Box::<Rkf5Solver>::default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use solver::examples::{integrate, Decay};

    #[test]
    fn butcher_rows_are_consistent() {
        // Сума коефіцієнтів рядка = вузол c_i: 1/4, 3/8, 12/13, 1, 1/2
        let rows = [
            (B21, 0.25),
            (B31 + B32, 3.0 / 8.0),
            (B41 + B42 + B43, 12.0 / 13.0),
            (B51 + B52 + B53 + B54, 1.0),
            (B61 + B62 + B63 + B64 + B65, 0.5),
        ];
        for (i, (sum, c)) in rows.iter().enumerate() {
            assert!((sum - c).abs() < 1e-12, "рядок {}: {sum} != {c}", i + 2);
        }
        assert!((C1 + C3 + C4 + C5 + C6 - 1.0).abs() < 1e-12);
    }

    #[test]
    fn accurate_on_decay() {
        let mut sys = Decay { k: 1.0 };
        let mut y = [1.0];
        let lim = StepLimits { max_step: 0.1, local_err: 1e-8 };
        let t = integrate(&mut Rkf5Solver::default(), &mut sys, &mut y, 1.0, 0.1, lim).unwrap();
        assert!((t - 1.0).abs() < 1e-12);
        assert!((y[0] - sys.exact(1.0, 1.0)).abs() < 1e-8, "y = {}", y[0]);
    }

    #[test]
    fn step_grows_up_to_max_step() {
        let mut sys = Decay { k: 1.0 };
        let mut s = Rkf5Solver::default();
        let lim = StepLimits { max_step: 0.05, local_err: 1e-3 };
        let (mut y, mut dydt, mut dt) = ([1.0], [0.0], 0.001);
        let taken = s.step(&mut sys, &mut y, &mut dydt, 0.0, &mut dt, lim).unwrap();
        assert_eq!(taken, 0.001, "зроблено запитаний крок");
        assert_eq!(dt, 0.002, "наступний рекомендовано подвоїти");
        for _ in 0..10 {
            s.step(&mut sys, &mut y, &mut dydt, 0.0, &mut dt, lim).unwrap();
        }
        assert_eq!(dt, 0.05, "обмежено max_step");
    }

    #[test]
    fn rejects_and_halves_large_step() {
        // Жорстка система, великий крок — точність не досягнута
        let mut sys = Decay { k: 50.0 };
        let mut s = Rkf5Solver::default();
        let lim = StepLimits { max_step: 1.0, local_err: 1e-6 };
        let (mut y, mut dydt, mut dt) = ([1.0], [0.0], 1.0);
        let taken = s.step(&mut sys, &mut y, &mut dydt, 0.0, &mut dt, lim).unwrap();
        assert!(taken < 1.0 / 64.0, "крок зменшено: {taken}");
        assert!((y[0] - sys.exact(1.0, taken)).abs() < 1e-6);
    }

    #[test]
    fn nan_is_an_error_and_state_untouched() {
        let mut sys = |_: &[f64], d: &mut [f64], _: f64, _: f64| d[0] = f64::NAN;
        let mut s = Rkf5Solver::default();
        let (mut y, mut dydt, mut dt) = ([1.0], [0.0], 0.01);
        let r = s.step(&mut sys, &mut y, &mut dydt, 0.0, &mut dt, StepLimits::default());
        assert!(matches!(r, Err(SolverError::NotConverged { iterations: 101, .. })));
        assert_eq!(y[0], 1.0);
    }

    /// Демонстрація дрейфу часу в C++ Train: `t += dt` після кроку.
    /// Дрейф накопичується щоразу, коли метод подвоює крок.
    #[test]
    fn cpp_time_drift_demo() {
        let lim = StepLimits { max_step: 0.003, local_err: 0.1 }; // solver.xml
        let mut sys = Decay { k: 1.0 };
        let mut s = Rkf5Solver::default();
        let (mut y, mut dydt) = ([1.0], [0.0]);
        let (mut dt, mut t_cpp, mut t_real) = (1e-5, 0.0, 0.0);
        while t_real < 1.0 {
            let taken = s.step(&mut sys, &mut y, &mut dydt, t_real, &mut dt, lim).unwrap();
            t_real += taken;
            t_cpp += dt;
        }
        let drift = t_cpp - t_real;
        println!("C++ час випереджає реальний на {:.2} мс", drift * 1e3);
        assert!((drift - 0.003).abs() < 1e-4, "дрейф ≈ max_step: {drift}");
    }

    /// У C++ `b54 = -845.0 / 4140` — друкарська помилка, у Фельберга 4104.
    #[test]
    fn cpp_b54_typo() {
        let cpp_b54 = -845.0 / 4140.0;
        let sum = B51 + B52 + B53 + cpp_b54;
        println!("сума рядка 5 з C++ b54: {sum:.6} (має бути 1)");
        assert!((sum - 1.0).abs() > 1e-3);
    }

    #[test]
    fn same_as_cpp_with_nan_free_delta() {
        // Немає NaN — поведінка 1:1 з C++: перша спроба з delta між
        // local_err/32 і local_err приймається без зміни кроку
        let mut sys = Decay { k: 1.0 };
        let mut s = Rkf5Solver::default();
        // підбираємо local_err так, щоб delta потрапила в середню зону
        let (mut y, mut dydt) = ([1.0], [0.0]);
        s.set_ode_size(1);
        let delta = s.attempt(&mut sys, &y, &mut dydt, 0.0, 0.5);
        let lim = StepLimits { max_step: 1.0, local_err: delta * 2.0 };
        let mut dt = 0.5;
        s.step(&mut sys, &mut y, &mut dydt, 0.0, &mut dt, lim).unwrap();
        assert_eq!(dt, 0.5);
    }
}
