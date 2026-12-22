//! Порт math-funcs.h. У C++ — шаблони, тут — для f64.

/// Функція Хевісайда (додатна): x > 0 ? 1 : 0
#[inline]
pub fn hs_p(x: f64) -> f64 {
    if x > 0.0 { 1.0 } else { 0.0 }
}

/// Функція Хевісайда (від'ємна): x < 0 ? 1 : 0
#[inline]
pub fn hs_n(x: f64) -> f64 {
    if x < 0.0 { 1.0 } else { 0.0 }
}

/// Знак: −1, 0 або 1 (на відміну від `f64::signum`, sign(0) = 0)
#[inline]
pub fn sign(x: f64) -> f64 {
    hs_p(x) - hs_n(x)
}

/// Додатна частина: x > 0 ? x : 0
#[inline]
pub fn pf(x: f64) -> f64 {
    hs_p(x) * x
}

/// Модуль від'ємної частини: x < 0 ? −x : 0
#[inline]
pub fn nf(x: f64) -> f64 {
    hs_n(x) * (-x)
}

/// Мертва зона: 0 всередині [min, max], відхилення від межі зовні
#[inline]
pub fn dead_zone(x: f64, min: f64, max: f64) -> f64 {
    if x > max {
        x - max
    } else if x < min {
        x - min
    } else {
        0.0
    }
}

/// Обмеження діапазоном (`cut` у C++)
#[inline]
pub fn cut(x: f64, min: f64, max: f64) -> f64 {
    x.clamp(min, max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parts_and_sign() {
        assert_eq!((pf(2.0), pf(-2.0)), (2.0, 0.0));
        assert_eq!((nf(2.0), nf(-2.0)), (0.0, 2.0));
        assert_eq!((sign(3.0), sign(0.0), sign(-3.0)), (1.0, 0.0, -1.0));
        assert_eq!(dead_zone(0.0, -1.0, 1.0), 0.0);
        assert_eq!(dead_zone(3.0, -1.0, 1.0), 2.0);
    }
}
