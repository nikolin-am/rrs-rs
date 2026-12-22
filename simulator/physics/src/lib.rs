//! Фізичні константи та математичні функції. Порт simulator/physics RRS
//! (physics.h, physics.cpp, math-funcs.h).

pub mod math_funcs;
pub mod vec3;

pub use vec3::Vec3;

/// Фізичні константи та допоміжні функції (клас `Physics` у C++)
pub struct Physics;

impl Physics {
    /// Прискорення вільного падіння
    pub const G: f64 = 9.81;
    /// Нормальний атмосферний тиск, Па
    pub const P_A: f64 = 101325.0;
    /// Коефіцієнт км/год ↔ м/с
    pub const KMH: f64 = 3.6;
    pub const PI: f64 = std::f64::consts::PI;
    /// Коефіцієнт МПа ↔ Па
    pub const MPA: f64 = 1.0e6;
    /// Універсальна газова стала
    pub const R_MU: f64 = 8.31;
    /// Молярна маса повітря
    pub const M_AIR: f64 = 0.029;
    /// Швидкість звуку
    pub const C: f64 = 340.0;
    /// Еквівалент нуля
    pub const ZERO: f64 = 1.0e-10;

    const FRIC_APPROX_COEFF: f64 = 100.0;

    /// Знак: −1, 0 або 1
    pub fn sign(x: f64) -> f64 {
        math_funcs::sign(x)
    }

    /// Сила тертя як активна сила (згладжена tanh)
    pub fn fric_force(f_max: f64, v: f64) -> f64 {
        if v.abs() < Self::ZERO {
            return 0.0;
        }
        f_max * (Self::FRIC_APPROX_COEFF * v).tanh()
    }

    /// Сила пружини з зазором ±lambda
    pub fn gap_force(x: f64, c: f64, lambda: f64) -> f64 {
        c * math_funcs::dead_zone(x, -lambda, lambda)
    }

    /// Переміщення з зазором ±a
    pub fn gap_motion(x: f64, a: f64) -> f64 {
        math_funcs::dead_zone(x, -a, a)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gaps() {
        assert_eq!(Physics::gap_motion(0.5, 1.0), 0.0);
        assert_eq!(Physics::gap_motion(1.5, 1.0), 0.5);
        assert_eq!(Physics::gap_motion(-1.5, 1.0), -0.5);
        assert_eq!(Physics::gap_force(2.0, 10.0, 1.0), 10.0);
    }

    #[test]
    fn friction() {
        assert_eq!(Physics::fric_force(100.0, 0.0), 0.0);
        assert!(Physics::fric_force(100.0, 1.0) > 99.0);
        assert!(Physics::fric_force(100.0, -1.0) < -99.0);
    }
}
