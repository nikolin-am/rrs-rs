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
//! 4. Висота центра мас `h` і рух у кривій. Квазістатичне бокове прискорення
//!    `a = v²·|k| − g·tan(φ)` (`k` — кривизна, `φ` — кут підвищення зовнішньої
//!    рейки; додатне — назовні) переносить навантаження між бортами: відносна
//!    зміна навантаження колеса `δ = 2·a·h / (g·b)`, де `b` — відстань між
//!    колами катання. Гребінь, що накочується (зовнішнє колесо), має
//!    `Q = Q₀·(1 + δ)`: у швидкій кривій воно навантажується, на малій швидкості
//!    при підвищенні — розвантажується, тож `Y/Q` зростає. Висота `h = 0` вимикає
//!    перенос (поведінка без урахування центра мас).
//! 5. Перекидання: внутрішні колеса відриваються від рейки, коли `|δ| ≥ 1`;
//!    `rollover_margin = 1 − |δ|`.
//!
//! Запас = межа Надаля − `Y/Q`. Додатній — безпечно, ≤ 0 — сходження.
//! Сила стиску прикладена на висоті зчепа, а не центра мас: момент від неї
//! (перекидання боковою силою зчепів) тут не враховано.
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
    /// Висота центра мас над головкою рейки, м (0 — без переносу навантаження)
    pub cg_height: f64,
    /// Відстань між колами катання коліс осі, м
    pub track: f64,
}

/// Відстань між колами катання колії 1520 мм, м
pub const DEFAULT_TRACK: f64 = 1.5;

impl Car {
    /// Вагон без урахування центра мас (`cg_height = 0`)
    pub const fn new(base: f64, mass: f64, axes: usize) -> Self {
        Self { base, mass, axes, cg_height: 0.0, track: DEFAULT_TRACK }
    }

    pub fn with_cg_height(mut self, cg_height: f64) -> Self {
        self.cg_height = cg_height;
        self
    }
}

/// Рух у кривій
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Curve {
    /// Кривизна `1/R`, 1/м (знак ігнорується)
    pub curvature: f64,
    /// Кут підвищення зовнішньої рейки, рад (0 — без підвищення)
    pub cant: f64,
    /// Швидкість вагона, м/с (знак ігнорується)
    pub speed: f64,
}

impl Curve {
    /// Нерухомо, без підвищення
    pub fn standstill(curvature: f64) -> Self {
        Self { curvature, ..Self::default() }
    }

    /// Квазістатичне бокове прискорення, м/с²; додатне — назовні
    pub fn lateral_acceleration(&self) -> f64 {
        self.speed * self.speed * self.curvature.abs() - Physics::G * self.cant.tan()
    }
}

/// Відносна зміна навантаження зовнішнього колеса через бокове прискорення
/// (`δ`: `+` — навантажується, `−1` — повністю розвантажене)
pub fn load_transfer(car: Car, curve: Curve) -> f64 {
    if car.track <= 0.0 {
        return 0.0;
    }
    2.0 * curve.lateral_acceleration() * car.cg_height / (Physics::G * car.track)
}

/// Запас від перекидання: `1 − |δ|`; `<= 0` — внутрішні колеса відірвалися
pub fn rollover_margin(car: Car, curve: Curve) -> f64 {
    1.0 - load_transfer(car, curve).abs()
}

/// Бокова сила від стиску зчепів у кривій, Н.
///
/// `curvature` — кривизна `1/R`, 1/м (знак ігнорується, 0 — прямий відрізок).
/// `s_left`, `s_right` — сили в зчепах, Н; стиск додатній.
pub fn lateral_force(s_left: f64, s_right: f64, base: f64, curvature: f64) -> f64 {
    (s_left.max(0.0) + s_right.max(0.0)) * base * curvature.abs() / 2.0
}

/// Відношення `Y/Q` на колесі провідної осі (нерухомий вагон, без підвищення)
pub fn y_over_q(s_left: f64, s_right: f64, car: Car, curvature: f64) -> f64 {
    y_over_q_in(s_left, s_right, car, Curve::standstill(curvature))
}

/// `Y/Q` з урахуванням швидкості, підвищення й висоти центра мас.
/// Якщо колесо розвантажене повністю (`Q <= 0`) при ненульовій `Y` — нескінченність.
pub fn y_over_q_in(s_left: f64, s_right: f64, car: Car, curve: Curve) -> f64 {
    if car.axes == 0 || car.mass <= 0.0 {
        return 0.0;
    }
    let y = lateral_force(s_left, s_right, car.base, curve.curvature);
    if y == 0.0 {
        return 0.0;
    }
    let q = car.mass * Physics::G / (2.0 * car.axes as f64) * (1.0 + load_transfer(car, curve));
    if q <= 0.0 {
        return f64::INFINITY;
    }
    y / q
}

/// Запас до сходження: межа Надаля мінус `Y/Q`. `<= 0` — вагон сходить.
pub fn margin(s_left: f64, s_right: f64, car: Car, curvature: f64, params: Params) -> f64 {
    margin_in(s_left, s_right, car, Curve::standstill(curvature), params)
}

/// Те саме з урахуванням швидкості, підвищення й висоти центра мас
pub fn margin_in(s_left: f64, s_right: f64, car: Car, curve: Curve, params: Params) -> f64 {
    params.nadal_limit() - y_over_q_in(s_left, s_right, car, curve)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EMPTY: Car = Car::new(14.0, 22_000.0, 4);
    const LOADED: Car = Car::new(14.0, 90_000.0, 4);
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

    // ---- центр мас ----

    const G: f64 = Physics::G;

    #[test]
    fn zero_cg_height_keeps_old_behaviour() {
        let c = Curve { curvature: R300, cant: 0.05, speed: 30.0 };
        assert_eq!(load_transfer(EMPTY, c), 0.0);
        assert_eq!(margin_in(1.0e6, 1.0e6, EMPTY, c, Params::default()), m(1.0e6, EMPTY, R300));
    }

    #[test]
    fn lateral_acceleration_and_transfer_formula() {
        // v = 20 м/с, R = 300: a = 400/300; без підвищення
        let c = Curve { curvature: R300, cant: 0.0, speed: 20.0 };
        assert!((c.lateral_acceleration() - 400.0 / 300.0).abs() < 1e-12);
        let car = EMPTY.with_cg_height(2.0);
        let d = load_transfer(car, c);
        assert!((d - 2.0 * (400.0 / 300.0) * 2.0 / (G * 1.5)).abs() < 1e-12);
        // рівноважна швидкість: підвищення компенсує прискорення
        let cant = (400.0f64 / 300.0 / G).atan();
        let eq = Curve { cant, ..c };
        assert!(eq.lateral_acceleration().abs() < 1e-12);
        assert!(load_transfer(car, eq).abs() < 1e-12);
    }

    #[test]
    fn higher_cg_makes_fast_curve_more_dangerous_for_rollover() {
        let c = Curve { curvature: 1.0 / 200.0, cant: 0.0, speed: 30.0 };
        let low = rollover_margin(LOADED.with_cg_height(1.5), c);
        let high = rollover_margin(LOADED.with_cg_height(2.5), c);
        assert!(high < low);
        // a = 4.5 м/с², h = 2.5: δ = 2·4.5·2.5/(9.81·1.5) ≈ 1.53 → перекидання
        assert!(high < 0.0);
        assert!(low > 0.0);
    }

    #[test]
    fn rollover_at_boundary() {
        // |δ| = 1 при a = g·b/(2h)
        let h = 2.0;
        let a = G * 1.5 / (2.0 * h);
        let speed = (a * 300.0).sqrt();
        let car = LOADED.with_cg_height(h);
        let c = Curve { curvature: R300, cant: 0.0, speed };
        assert!(rollover_margin(car, c).abs() < 1e-12);
    }

    #[test]
    fn slow_with_cant_unloads_outer_wheel_and_lowers_margin() {
        // стоїмо в кривій із підвищенням: a < 0, зовнішнє колесо розвантажене
        let car = EMPTY.with_cg_height(1.8);
        let slow = Curve { curvature: R300, cant: 0.1, speed: 0.0 };
        assert!(load_transfer(car, slow) < 0.0);
        let p = Params::default();
        assert!(margin_in(0.8e6, 0.8e6, car, slow, p) < margin_in(0.8e6, 0.8e6, car, Curve::standstill(R300), p));
    }

    #[test]
    fn fast_curve_loads_outer_wheel_and_raises_margin() {
        // у швидкій кривій зовнішнє колесо навантажене сильніше → Y/Q менше
        let car = EMPTY.with_cg_height(1.8);
        let fast = Curve { curvature: R300, cant: 0.0, speed: 15.0 };
        assert!(load_transfer(car, fast) > 0.0);
        let p = Params::default();
        assert!(margin_in(0.8e6, 0.8e6, car, fast, p) > margin_in(0.8e6, 0.8e6, car, Curve::standstill(R300), p));
    }

    #[test]
    fn fully_unloaded_wheel_gives_infinite_ratio() {
        let car = EMPTY.with_cg_height(3.0);
        let c = Curve { curvature: R300, cant: 0.3, speed: 0.0 }; // δ < -1
        assert!(load_transfer(car, c) < -1.0);
        assert_eq!(y_over_q_in(1e5, 1e5, car, c), f64::INFINITY);
        assert!(margin_in(1e5, 1e5, car, c, Params::default()) < 0.0);
        // без бокової сили нескінченності немає
        assert_eq!(y_over_q_in(0.0, 0.0, car, c), 0.0);
    }
}
