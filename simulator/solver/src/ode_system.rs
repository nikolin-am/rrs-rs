//! Порт абстрактного класу `OdeSystem` (c) maisvendoo, Dmitry Pritykin, 2018.
//!
//! У C++ це `QObject` з чисто віртуальним `calcDerivative` і protected-полями
//! `y`/`dydt`, якими базовий клас сам не користується. Тут лишається тільки
//! поведінка: де зберігати стан, вирішує реалізація (наприклад, Train).

/// Система ОДУ `dy/dt = f(t, y)`.
pub trait OdeSystem {
    /// Права частина: записати `f(t, y)` у `dydt`.
    ///
    /// `dt` — поточний крок розв'язувача. Математично він не потрібен,
    /// але Train у RRS використовує його (сили упору, дискретні події).
    fn calc_derivative(&mut self, y: &[f64], dydt: &mut [f64], t: f64, dt: f64);
}

/// Замикання теж можна використати як систему ОДУ — зручно в тестах.
impl<F> OdeSystem for F
where
    F: FnMut(&[f64], &mut [f64], f64, f64),
{
    fn calc_derivative(&mut self, y: &[f64], dydt: &mut [f64], t: f64, dt: f64) {
        self(y, dydt, t, dt)
    }
}
