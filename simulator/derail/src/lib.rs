//! Статична оцінка сходження вагона з рейок («видавлювання» стиском у кривій).
//!
//! Без динаміки тіл і контакту колесо–рейка. Це дешевий критерій поверх
//! одновимірної моделі руху:
//!
//! 1. Поздовжній стиск зчепів `S` у кривій радіуса `R` дає бокову силу
//!    на вагон. Кожен зчеп складає з осьовою лінією вагона кут ≈ `L/(2R)`,
//!    тож `Y = (S_лівий + S_правий) · L / (2R)`, де `L` — база вагона.
//!    Розтяг (від'ємне `S`) не враховується: він тягне вагон до центру
//!    кривої й не видавлює колесо на гребінь.
//! 2. Бокова сила сприймається гребенем одного колеса провідної осі
//!    (консервативно), вертикальне навантаження на колесо — `Q = m·g/(2·осей)`.
//! 3. Критерій Надаля: гребінь не накочується на рейку, поки
//!    `Y/Q ≤ (tan β − μ) / (1 + μ·tan β)`, де `β` — кут нахилу гребеня, `μ` —
//!    коефіцієнт тертя гребеня об рейку.
//!
//! Запас = межа Надаля − `Y/Q`. Додатній — безпечно, ≤ 0 — сходження.
//!
//! Це оцінка «зараз» без урахування короткочасних ударів: різкий поштовх,
//! коротший за крок, вона не побачить. Значення за замовчуванням (`β = 70°`,
//! `μ = 0.25`) типові для гребенів, але їх слід підібрати під вагон.

use physics::Physics;

/// Параметри критерію
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// Кут нахилу гребеня колеса до горизонталі, градуси
    pub flange_angle_deg: f64,
    /// Коефіцієнт тертя гребеня об рейку
    pub friction: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { flange_angle_deg: 70.0, friction: 0.25 }
    }
}

impl Params {
    /// Гранична межа відношення `Y/Q` за Надалем
    pub fn nadal_limit(&self) -> f64 {
        let t = self.flange_angle_deg.to_radians().tan();
        (t - self.friction) / (1.0 + self.friction * t)
    }
}

/// Геометрія й маса вагона
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Car {
    /// База вагона `L`, м
    pub base: f64,
    /// Повна маса, кг
    pub mass: f64,
    /// Кількість осей
    pub axes: usize,
}

/// Бокова сила від стиску зчепів у кривій, Н.
///
/// `curvature` — кривизна `1/R`, 1/м (знак ігнорується, 0 — прямий відрізок).
/// `s_left`, `s_right` — сили в зчепах, Н; стиск додатній.
pub fn lateral_force(s_left: f64, s_right: f64, base: f64, curvature: f64) -> f64 {
    (s_left.max(0.0) + s_right.max(0.0)) * base * curvature.abs() / 2.0
}

/// Відношення `Y/Q` на колесі провідної осі
pub fn y_over_q(s_left: f64, s_right: f64, car: Car, curvature: f64) -> f64 {
    if car.axes == 0 || car.mass <= 0.0 {
        return 0.0;
    }
    let y = lateral_force(s_left, s_right, car.base, curvature);
    let q = car.mass * Physics::G / (2.0 * car.axes as f64);
    y / q
}

/// Запас до сходження: межа Надаля мінус `Y/Q`. `<= 0` — вагон сходить.
pub fn margin(s_left: f64, s_right: f64, car: Car, curvature: f64, params: Params) -> f64 {
    params.nadal_limit() - y_over_q(s_left, s_right, car, curvature)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EMPTY: Car = Car { base: 14.0, mass: 22_000.0, axes: 4 };
    const LOADED: Car = Car { base: 14.0, mass: 90_000.0, axes: 4 };
    const R300: f64 = 1.0 / 300.0;

    fn m(s: f64, car: Car, k: f64) -> f64 {
        margin(s, s, car, k, Params::default())
    }

    #[test]
    fn nadal_limit_matches_formula() {
        let p = Params::default();
        let t = 70f64.to_radians().tan();
        assert!((p.nadal_limit() - (t - 0.25) / (1.0 + 0.25 * t)).abs() < 1e-12);
        assert!((p.nadal_limit() - 1.48).abs() < 0.01);
        // тертя зменшує межу
        assert!(Params { friction: 0.4, ..p }.nadal_limit() < p.nadal_limit());
    }

    #[test]
    fn straight_track_never_derails() {
        let limit = Params::default().nadal_limit();
        assert_eq!(m(5.0e6, EMPTY, 0.0), limit);
        assert_eq!(lateral_force(1e7, 1e7, 14.0, 0.0), 0.0);
    }

    #[test]
    fn more_compression_less_margin() {
        assert!(m(1.0e6, EMPTY, R300) < m(0.5e6, EMPTY, R300));
        assert!(m(0.5e6, EMPTY, R300) < m(0.0, EMPTY, R300));
    }

    #[test]
    fn tighter_curve_less_margin() {
        assert!(m(1.0e6, EMPTY, 1.0 / 200.0) < m(1.0e6, EMPTY, 1.0 / 400.0));
    }

    #[test]
    fn empty_car_is_worse_than_loaded() {
        assert!(m(1.0e6, EMPTY, R300) < m(1.0e6, LOADED, R300));
    }

    #[test]
    fn huge_compression_derails_empty_car() {
        // Y = 3 МН·14/600 = 70 кН; Q = 22000·9.81/8 ≈ 27 кН; Y/Q ≈ 2.6 > 1.48
        assert!(m(1.5e6, EMPTY, R300) < 0.0);
        // той самий стиск навантажений вагон витримує
        assert!(m(1.5e6, LOADED, R300) > 0.0);
    }

    #[test]
    fn tension_and_curve_sign_do_not_matter() {
        let p = Params::default();
        // розтяг у зчепах не видавлює
        assert_eq!(margin(-2.0e6, -2.0e6, EMPTY, R300, p), p.nadal_limit());
        // кривизна ліва чи права — те саме
        assert_eq!(m(1.0e6, EMPTY, R300), m(1.0e6, EMPTY, -R300));
        // один зчеп стиснутий, інший розтягнутий: рахується тільки стиск
        assert_eq!(margin(1.0e6, -1.0e6, EMPTY, R300, p), margin(1.0e6, 0.0, EMPTY, R300, p));
    }

    #[test]
    fn degenerate_cars_are_safe() {
        let p = Params::default();
        let no_axes = Car { axes: 0, ..EMPTY };
        assert_eq!(margin(1e7, 1e7, no_axes, R300, p), p.nadal_limit());
        let massless = Car { mass: 0.0, ..EMPTY };
        assert_eq!(margin(1e7, 1e7, massless, R300, p), p.nadal_limit());
    }
}
