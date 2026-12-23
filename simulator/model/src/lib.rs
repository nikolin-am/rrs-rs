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
//!   крок топології → пошук сусідів (відстані до упору, автозчеплення) →
//!   розчеплення → крок складів → час.
//!
//! # Чого ще немає
//! Сценарії, керування, TCP, потоки. Склади кроюються послідовно в одному
//! потоці; зчеплення виконуються після обходу всіх складів (у C++ — по
//! ходу), результат той самий.
//!
//! # Відмінності від C++
//! * Індекс вагона в моделі = індекс його контролера в топології, окремого
//!   масиву `vehicles` модель не веде (вагони належать складам);
//! * якщо поставити склад на топологію не вдалося, його пристрої залишаються
//!   в `DeviceRegistry` (звільнення пристроїв вагона — окрема задача).

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use cfg_reader::ConfigReader;
use common_headers::datetime::SimulatorTime;
use device::DeviceRegistry;
use topology::{path_hook, Dir, Topology, TopologyPos};
use train::{InitData, Train, TrainEnv, VehicleFactories, DISTANCE_TO_COUPLE_TRAINS};

/// Розрив складу, коли вагони розійшлися на цю відстань, м (`global-const.h`)
pub const DISTANCE_TO_UNCOUPLE_TRAINS: f64 = 12.0;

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

    /// `Model::findNearestVehicles`: відстані від голови й хвоста складів до
    /// упору чи сусіда; пари кінців складів ближче за `DISTANCE_TO_COUPLE_TRAINS`
    /// зчіплюються в один склад.
    fn find_nearest_vehicles(&mut self) {
        struct Found {
            train: usize,
            from_head: bool,
        }
        // (цільовий склад, зазор, чіпляємо до голови цільового, джерело, джерело підходить головою)
        let mut couplings: Vec<(usize, f64, bool, usize, bool)> = Vec::new();
        {
            let topo = self.topology.borrow();
            let mut pairs: HashMap<(usize, usize), Found> = HashMap::new();
            for train_idx in 0..self.trains.len() {
                let train = &mut self.trains[train_idx];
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
                    let Some(nearest) = n.index else {
                        train.set_distance_to_end_of_trajectory(is_head, n.distance);
                        continue;
                    };
                    train.set_distance_to_end_of_trajectory(is_head, DISTANCE_TO_COUPLE_TRAINS);

                    // кожну пару знаходять двічі: з кожного боку
                    let key = (idx.min(nearest), idx.max(nearest));
                    if let Some(fd) = pairs.remove(&key) {
                        if fd.train == train_idx {
                            break; // склад замкнувся сам на себе
                        }
                        journal::info(&format!(
                            "t = {:10.3}s Connect trains #{} (from {}) and #{} (from {})",
                            self.time.simulation_seconds,
                            fd.train,
                            if fd.from_head { "head" } else { "tail" },
                            train_idx,
                            if is_head { "head" } else { "tail" }
                        ));
                        couplings.push((fd.train, n.distance, fd.from_head, train_idx, is_head));
                        break;
                    }
                    pairs.insert(key, Found { train: train_idx, from_head: is_head });
                }
            }
        }
        if couplings.is_empty() {
            return;
        }

        let mut slots: Vec<Option<Train>> = std::mem::take(&mut self.trains).into_iter().map(Some).collect();
        for (target, distance, to_head, source, other_by_head) in couplings {
            if slots[target].is_none() || slots[source].is_none() {
                continue; // один зі складів уже влито в інший
            }
            let other = slots[source].take().expect("checked");
            slots[target].as_mut().expect("checked").couple(distance, to_head, other_by_head, other, &mut self.devs);
        }
        self.trains = slots.into_iter().flatten().collect();
        self.reindex_trains();
    }

    /// `Model::findFarthestVehicles`: розірвати склади, у яких вагони розійшлися
    /// на `DISTANCE_TO_UNCOUPLE_TRAINS`
    fn find_farthest_vehicles(&mut self) {
        for i in 0..self.trains.len() {
            let Some(mut tail) = self.trains[i].uncouple(DISTANCE_TO_UNCOUPLE_TRAINS, &mut self.devs) else {
                continue;
            };
            let idx = self.trains.len();
            journal::info(&format!("Uncoupled new train #{idx:3}"));
            tail.path_hook = Some(path_hook(self.topology.clone()));
            self.trains.push(tail);
            self.reindex_trains();
        }
    }

    /// Порядкові індекси складів і прив'язка контролерів вагонів до складів
    fn reindex_trains(&mut self) {
        let mut topo = self.topology.borrow_mut();
        for (i, train) in self.trains.iter_mut().enumerate() {
            train.set_train_index(i);
            for v in train.vehicles() {
                topo.set_controller_train(v.base().model_idx, i);
            }
        }
    }

    /// Один інтервал інтегрування (`Model::process`)
    pub fn step(&mut self) {
        self.topology.borrow_mut().step_vehicles();
        self.find_nearest_vehicles();
        self.find_farthest_vehicles();
        for train in &mut self.trains {
            train.step(&self.time, self.integration_time, &mut self.devs);
        }
        self.time.add_time(self.integration_time);
    }
}

#[cfg(test)]
mod tests;
