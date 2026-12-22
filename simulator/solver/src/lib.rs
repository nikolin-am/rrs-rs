//! Типи та інтерфейси розв'язувачів ОДУ. Аналог simulator/solver RRS
//! (`ode-system.h`, `solver.h`, `solver-types.h`).
//!
//! Конкретні методи — окремі крейти, як окремі плагіни в RRS:
//! `euler`, `euler2`, `rk4`, `rkf5`. Кожен експортує `create()`
//! (аналог `GET_MODULE`).

mod ode_system;
mod solver;

pub mod examples;

pub use ode_system::OdeSystem;
pub use solver::{ensure_len, Solver, SolverError, StepLimits};

/// Вектор стану системи ОДУ (`state_vector_t`).
/// У C++ це `std::vector` з вирівнюванням на 64 байти під SIMD;
/// тут звичайний `Vec<f64>`.
pub type StateVector = Vec<f64>;
