//! Топологія колії (порт `simulator/topology` RRS) — ядро для руху складу:
//! треки, траєкторії, стрілки, положення вагона, занятість.
//!
//! # Порядок у моделі (як у `Model`)
//! 1. `Train::assemble` → `Topology::add_train(pos, train.vehicles_mut())`
//!    (індекс контролера = `model_idx` вагона) → `train.path_hook = Some(path_hook(topo))`;
//! 2. на кожному інтервалі: `topo.step_vehicles()` (скинути й виставити
//!    занятість, траєкторії, стрілки), далі `Train::step` кожного складу —
//!    хук оновлює координати вагонів і `profile_point`.
//!
//! # Відмінності від C++
//! * Покажчики між траєкторіями й стрілками замінено індексами (`TrajId`,
//!   `SwitchId`); операції через кордон траєкторії — методи `Topology`.
//! * Qt-сигнали (`sigTrajChangeState`) замінено поверненням `BusyChange`.
//! * Не портовано (підзадача 6.6): сигнали, ДЦ-маршрути, станції,
//!   серіалізація, модулі колійного обладнання (`TrajectoryDevice`).
//! * `createFakeTrack`: кінцева точка віртуального треку будується від
//!   початку треку (у C++ — від нуля; значення ніде не використовується).

pub mod switch;
pub mod topology;
pub mod track;
pub mod trajectory;
pub mod types;
pub mod vehicle_controller;

pub use switch::Switch;
pub use topology::{path_hook, Station, StepEvents, Topology, TopologyPos, TrajPos};
pub use vehicle_controller::{NearestVehicle, VehicleController};
pub use track::Track;
pub use trajectory::{BusyChange, Trajectory, TrajectoryError};
pub use types::{Dir, SwitchId, SwitchState, SwitchWay, TrajId};

#[cfg(test)]
mod tests;
