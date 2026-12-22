//! Порт абстрактного класу `Solver` (c) maisvendoo, Dmitry Pritykin, 2018.

use std::fmt;

use crate::OdeSystem;

/// Обмеження кроку (у C++ — окремі аргументи `max_step`, `local_err`,
/// значення беруться з `cfg/solver.xml`: `MaxStep`, `LocalError`).
/// Методи з фіксованим кроком їх ігнорують.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepLimits {
    pub max_step: f64,
    pub local_err: f64,
}

impl Default for StepLimits {
    /// Значення з `cfg/solver.xml` RRS
    fn default() -> Self {
        Self { max_step: 0.003, local_err: 0.1 }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum SolverError {
    /// Адаптивний метод не досяг потрібної точності за `iterations` спроб.
    /// Вектор стану не змінено.
    NotConverged { iterations: u32, last_dt: f64 },
}

impl fmt::Display for SolverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotConverged { iterations, last_dt } => {
                write!(f, "solver didn't converge in {iterations} iterations (dt = {last_dt:e})")
            }
        }
    }
}

impl std::error::Error for SolverError {}

/// Розв'язувач ОДУ.
pub trait Solver {
    /// Один крок інтегрування з `t`.
    ///
    /// - `y` — вектор стану, оновлюється на місці;
    /// - `dydt` — робочий буфер похідних (після кроку в ньому похідна
    ///   з останньої стадії методу, як і в C++);
    /// - `dt` — на вході бажаний крок, на виході рекомендований наступний
    ///   (змінює лише адаптивний метод);
    /// - повертає крок, який **реально зроблено**.
    ///
    /// Відмінність від C++: там `step` повертав лише `bool`, а Train робив
    /// `t += dt` уже зі зміненим `dt`. Тому в rkf5 час "забігав" уперед,
    /// коли метод збільшував крок. Тут до `t` треба додавати повернене значення.
    fn step(
        &mut self,
        sys: &mut dyn OdeSystem,
        y: &mut [f64],
        dydt: &mut [f64],
        t: f64,
        dt: &mut f64,
        limits: StepLimits,
    ) -> Result<f64, SolverError>;

    /// Підготувати буфери під систему порядку `n` (`setODEsize`).
    /// Не обов'язково: методи самі підлаштовуються під довжину `y`.
    fn set_ode_size(&mut self, _n: usize) {}
}

/// Привести робочий буфер до довжини `n`.
///
/// У C++ буфери виділялися один раз на першому кроці (`first_step`), а при
/// зміні розміру поїзда Train викликав `setODEsize` вручну. Якщо цього не
/// зробити — вихід за межі масиву. Тут розмір перевіряється на кожному кроці.
pub fn ensure_len(buf: &mut Vec<f64>, n: usize) {
    if buf.len() != n {
        buf.resize(n, 0.0);
    }
}
