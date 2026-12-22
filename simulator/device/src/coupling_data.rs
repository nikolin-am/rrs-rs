//! Сигнали обміну між пристроєм зчепа (`Coupling`) і з'єднанням зчепів
//! (`JointCoupling*`). Порт coupling-data.h.

/// Розмір масиву вихідних сигналів пристрою
pub const COUPL_SIZE_OF_OUTPUTS: usize = 3;
/// Керування зчепом: 1.0 — з'єднати, −1.0 — роз'єднати, 0.0 — лишити як є
pub const COUPL_OUTPUT_REF_STATE: usize = 0;
/// Координата зчепа на треку, м
pub const COUPL_OUTPUT_COORD: usize = 1;
/// Швидкість зчепа на треку, м/с
pub const COUPL_OUTPUT_VELOCITY: usize = 2;

/// Розмір масиву вхідних сигналів пристрою
pub const COUPL_SIZE_OF_INPUTS: usize = 4;
/// 1.0 — зчеплені, 0.0 — розчеплені
pub const COUPL_INPUT_IS_CONNECTED: usize = 0;
/// Сила в зчепі, Н
pub const COUPL_INPUT_FORCE: usize = 1;
/// Зазор у зчепі в цей момент, м
pub const COUPL_INPUT_DELTA: usize = 2;
/// Зміщення зчепа в цей момент, м
pub const COUPL_INPUT_SHIFT: usize = 3;
