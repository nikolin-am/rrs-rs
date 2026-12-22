//! `VehicleController`: положення одиниці рухомого складу на топології.
//!
//! Контролер — звичайна структура; усі операції, що торкаються траєкторій,
//! приймають `&Topology` (читання) або виконуються через методи `Topology`
//! (`set_path_coord`, `update_controllers`), бо контролери лежать у ній самій.
//! Обладнання вагона, що взаємодіє з колійною інфраструктурою
//! (`device_coord_list_t`, `TrajectoryDevice`), не портовано.

use vehicle::ProfilePoint;

use crate::topology::{Topology, TrajPos};
use crate::types::{Dir, TrajId};

/// Результат пошуку найближчого вагона
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NearestVehicle {
    /// Індекс вагона (`None`, якщо в межах пошуку нікого)
    pub index: Option<usize>,
    /// Відстань до нього, м. Якщо пошук упирається в тупик — від'ємна
    /// (на скільки точка пошуку вийшла за межі колії).
    pub distance: f64,
}

#[derive(Debug, Clone)]
pub struct VehicleController {
    index: usize,
    train_idx: usize,
    length_half: f64,
    /// Остання дугова координата вагона (`y[0]·dir`)
    x_cur: f64,
    /// Виліт за тупик
    x_off: f64,
    /// Координата на поточній траєкторії
    traj_coord: f64,
    orientation: Dir,
    current_traj: Option<TrajId>,
}

impl Default for VehicleController {
    fn default() -> Self {
        Self {
            index: 0,
            train_idx: 0,
            length_half: 10.0,
            x_cur: 0.0,
            x_off: 0.0,
            traj_coord: 0.0,
            orientation: Dir::Fwd,
            current_traj: None,
        }
    }
}

impl VehicleController {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_index(&mut self, idx: usize) {
        self.index = idx;
    }

    pub fn index(&self) -> usize {
        self.index
    }

    pub fn set_train_index(&mut self, idx: usize) {
        self.train_idx = idx;
    }

    pub fn train_index(&self) -> usize {
        self.train_idx
    }

    pub fn set_length(&mut self, len: f64) {
        if len > physics::Physics::ZERO {
            self.length_half = len / 2.0;
        }
    }

    pub fn orientation(&self) -> Dir {
        self.orientation
    }

    pub fn current_traj(&self) -> Option<TrajId> {
        self.current_traj
    }

    pub fn traj_coord(&self) -> f64 {
        self.traj_coord
    }

    /// `setInitPathCoord`
    pub fn set_init_path_coord(&mut self, x: f64) {
        self.x_cur = x;
    }

    /// `setInitCurrentTraj` (без `updateTrajectories`: занятість виставить
    /// `Topology::update_controllers`)
    pub fn set_init_current_traj(&mut self, traj: TrajId, coord: f64, direction: Dir) {
        self.current_traj = Some(traj);
        self.traj_coord = coord;
        self.orientation = direction;
    }

    /// `setPathCoord`: зсув уздовж колії від попередньої дугової координати
    pub fn set_path_coord(&mut self, topo: &Topology, x: f64) {
        let Some(traj) = self.current_traj else {
            return;
        };
        let mut pos = TrajPos {
            traj,
            coord: self.traj_coord + self.orientation.sign() * (x - self.x_cur) + self.x_off,
            orient: self.orientation,
            off: 0.0,
        };
        self.x_cur = x;
        topo.find_trajectory_at_coord(&mut pos);
        self.current_traj = Some(pos.traj);
        self.traj_coord = pos.coord;
        self.orientation = pos.orient;
        self.x_off = pos.off;
    }

    /// `getPosition`
    pub fn position(&self, topo: &Topology) -> Option<ProfilePoint> {
        Some(topo.position(self.current_traj?, self.traj_coord, self.orientation))
    }

    /// `slotGetVehicleTrajPosition`: траєкторія і координата переднього торця
    pub fn traj_position<'a>(&self, topo: &'a Topology) -> Option<(&'a str, f64)> {
        let traj = self.current_traj?;
        let coord = self.traj_coord + self.orientation.sign() * self.length_half;
        Some((topo.trajectory(traj).name(), coord))
    }

    /// `getNearestVehicle`: найближчий вагон у напрямку `direction`
    /// (відносно орієнтації цього вагона)
    pub fn nearest_vehicle(&self, topo: &Topology, search_distance: f64, direction: Dir) -> NearestVehicle {
        let direction = self.orientation * direction;
        let coord = self.traj_coord + self.x_off + self.length_half * direction.sign();
        let Some(traj) = self.current_traj else {
            return NearestVehicle { index: None, distance: 0.0 };
        };
        let mut pos = TrajPos { traj, coord, orient: direction, off: 0.0 };
        if topo.find_trajectory_at_coord(&mut pos) {
            let mut distance = 0.0;
            let index = topo.busy_vehicle(pos.traj, &mut distance, pos.coord, search_distance, pos.orient);
            return NearestVehicle { index, distance };
        }
        NearestVehicle { index: None, distance: if coord < 0.0 { coord } else { -coord } }
    }

    /// `updateTrajectories`: зайняти траєкторії по всій довжині вагона
    pub(crate) fn update_trajectories(&self, topo: &mut Topology) {
        let Some(traj) = self.current_traj else {
            return;
        };
        let begin = self.traj_coord + self.x_off + self.length_half;
        let end = self.traj_coord + self.x_off - self.length_half;
        let len = topo.trajectory(traj).length();
        topo.trajectory_mut(traj).set_busy(self.index, end.max(0.0), begin.min(len));
        topo.mark_busy_beyond(self.index, traj, begin);
        topo.mark_busy_beyond(self.index, traj, end);
    }
}
