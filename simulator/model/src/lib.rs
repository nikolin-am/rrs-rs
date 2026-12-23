//! Модель симуляції (порт `simulator/model` RRS) — поки що ядро: склади на
//! топології й крок моделі.
//!
//! # Що є
//! * [`TrainInitData`] — початкові умови складу (`init_data_t`, розділ
//!   `InitData` у `init-data.xml`);
//! * [`Model::add_train`] — `Model::addTrain`: завантажити склад за конфігом
//!   (`Train::load`), поставити його на траєкторію (`Topology::add_train`),
//!   підключити хук шляху;
//! * [`Model::step`] — один інтервал інтегрування в порядку C++ `Model::process`:
//!   крок топології → відстані до упору/сусідів → крок складів → час.
//!
//! # Чого ще немає
//! Автозчеплення поїздів (`findNearestVehicles`) і розчеплення
//! (`findFarthestVehicles`), сценарії, керування, TCP, потоки. Склади
//! кроюються послідовно в одному потоці.
//!
//! # Відмінності від C++
//! * Індекс вагона в моделі = індекс його контролера в топології, окремого
//!   масиву `vehicles` модель не веде (вагони належать складам);
//! * якщо поставити склад на топологію не вдалося, його пристрої залишаються
//!   в `DeviceRegistry` (звільнення пристроїв вагона — окрема задача).

use std::cell::RefCell;
use std::rc::Rc;

use cfg_reader::ConfigReader;
use common_headers::datetime::SimulatorTime;
use device::DeviceRegistry;
use topology::{path_hook, Dir, Topology, TopologyPos};
use train::{InitData, Train, TrainEnv, VehicleFactories, DISTANCE_TO_COUPLE_TRAINS};

/// Початкові умови складу (`init_data_t`, частина про склад)
#[derive(Debug, Clone, PartialEq)]
pub struct TrainInitData {
    pub route_dir_name: String,
    /// Конфіг складу в `cfg/trains` (без `.xml`)
    pub train_config: String,
    pub trajectory_name: String,
    /// `> 0` — уздовж траєкторії
    pub direction: i32,
    /// Координата голови складу на траєкторії, м
    pub init_coord: f64,
    /// км/год
    pub init_velocity: f64,
    pub coeff_to_wheel_rail_friction: f64,
}

impl Default for TrainInitData {
    /// Значення за замовчуванням з `Model::loadInitData`
    fn default() -> Self {
        Self {
            route_dir_name: "experimental-polygon".into(),
            train_config: "vl60pk-1543".into(),
            trajectory_name: "route1_0001_1".into(),
            direction: 1,
            init_coord: 780.0,
            init_velocity: 0.0,
            coeff_to_wheel_rail_friction: 1.0,
        }
    }
}

impl TrainInitData {
    /// Прочитати розділ `InitData` (`init-data.xml`); відсутні поля — за замовчуванням
    pub fn from_config(cfg: &dyn ConfigReader) -> Self {
        const SEC: &str = "InitData";
        let d = Self::default();
        Self {
            route_dir_name: cfg.get_string(SEC, "RouteDirectory").unwrap_or(d.route_dir_name),
            train_config: cfg.get_string(SEC, "TrainConfig").unwrap_or(d.train_config),
            trajectory_name: cfg.get_string(SEC, "TrajectoryName").unwrap_or(d.trajectory_name),
            direction: cfg.get_int(SEC, "Direction").unwrap_or(d.direction),
            init_coord: cfg.get_double(SEC, "InitCoord").unwrap_or(d.init_coord),
            init_velocity: cfg.get_double(SEC, "InitVelocity").unwrap_or(d.init_velocity),
            coeff_to_wheel_rail_friction: cfg.get_double(SEC, "CoeffToWheelRailFriction").unwrap_or(d.coeff_to_wheel_rail_friction),
        }
    }
}

pub struct Model {
    pub topology: Rc<RefCell<Topology>>,
    pub trains: Vec<Train>,
    pub devs: DeviceRegistry,
    pub time: SimulatorTime,
    /// Інтервал інтегрування, с (C++: `IntegrationTimeInterval` = 15 мс)
    pub integration_time: f64,
    env: Rc<TrainEnv>,
    factories: VehicleFactories,
}

impl Model {
    pub fn new(env: Rc<TrainEnv>, topology: Topology, factories: VehicleFactories) -> Self {
        Self {
            topology: Rc::new(RefCell::new(topology)),
            trains: Vec::new(),
            devs: DeviceRegistry::new(),
            time: SimulatorTime::default(),
            integration_time: 0.015,
            env,
            factories,
        }
    }

    /// `Model::addTrain`: повертає індекс складу. `None` — склад не завантажено
    /// або місце на траєкторії зайняте/недійсне.
    pub fn add_train(&mut self, init: &TrainInitData) -> Option<usize> {
        journal::info("==== Train initialization ====");
        let data = InitData {
            init_velocity: init.init_velocity,
            coeff_to_wheel_rail_friction: init.coeff_to_wheel_rail_friction,
            ..InitData::default()
        };
        let vehicles_count = self.topology.borrow().controllers_number();
        let Some(mut train) = Train::load(
            self.env.clone(),
            &init.train_config,
            &init.route_dir_name,
            &data,
            Some(vehicles_count),
            &self.factories,
            &mut self.devs,
        ) else {
            journal::error("Can't initialize Train");
            return None;
        };

        let pos = TopologyPos { traj_name: init.trajectory_name.clone(), traj_coord: init.init_coord, dir: init.direction };
        if !self.topology.borrow_mut().add_train(&pos, train.vehicles_mut()) {
            journal::error("CAN'T INITIALIZE TRAIN AT TOPOLOGY");
            return None;
        }
        journal::info("Train added to topology successfully");

        let idx = self.trains.len();
        train.set_train_index(idx);
        train.path_hook = Some(path_hook(self.topology.clone()));
        {
            let mut topo = self.topology.borrow_mut();
            for v in train.vehicles() {
                topo.set_controller_train(v.base().model_idx, idx);
            }
        }
        self.trains.push(train);
        Some(idx)
    }

    /// Відстані від голови й хвоста складів до упору чи сусіднього складу
    /// (перша половина `Model::findNearestVehicles`, без зчеплення)
    fn update_distances_to_end(&mut self) {
        let topo = self.topology.borrow();
        for train in &mut self.trains {
            let (Some(first), Some(last)) = (train.vehicles().first(), train.vehicles().last()) else {
                continue;
            };
            let ends = [
                (first.base().model_idx, i32::from(first.base().dir), true),
                (last.base().model_idx, -i32::from(last.base().dir), false),
            ];
            for (idx, dir, is_head) in ends {
                let search_dir = if dir > 0 { Dir::Fwd } else { Dir::Bwd };
                let Some(n) = topo.nearest_vehicle(idx, DISTANCE_TO_COUPLE_TRAINS, search_dir) else {
                    continue;
                };
                let d = if n.index.is_some() { DISTANCE_TO_COUPLE_TRAINS } else { n.distance };
                train.set_distance_to_end_of_trajectory(is_head, d);
            }
        }
    }

    /// Один інтервал інтегрування (`Model::process`)
    pub fn step(&mut self) {
        self.topology.borrow_mut().step_vehicles();
        self.update_distances_to_end();
        for train in &mut self.trains {
            train.step(&self.time, self.integration_time, &mut self.devs);
        }
        self.time.add_time(self.integration_time);
    }
}

#[cfg(test)]
mod tests;
