//! Склад (порт `simulator/train` RRS).
//!
//! # Відмінності від C++
//!
//! * `Train` **володіє** вагонами (`Box<dyn Vehicle>`) і з'єднаннями між ними
//!   (`Box<dyn Joint>`). Спільний `DeviceRegistry` (у ньому живуть усі
//!   пристрої всіх вагонів) належить моделі й передається в методи як
//!   `&mut DeviceRegistry`: склади під час зчеплення/розчеплення обмінюються
//!   вагонами, а реєстр при цьому лишається один.
//! * Qt-сигнал `stepDone` відсутній: `step` повертається, коли крок виконано,
//!   тож модель сама знає, що склад готовий.
//! * Солвер береться з `SolverFactory` (новий склад при розчепленні отримує
//!   власний екземпляр), модулі з'єднань — з `JointFactories` за `ModuleName`
//!   із `joint-<fwd>-<bwd>.xml`. Динамічне завантаження бібліотек (LOAD_MODULE)
//!   і розбір `cfg/trains/*.xml` (`loadTrain`) — справа моделі/завантажувача
//!   модулів: `Train::assemble` отримує вже створені вагони.
//! * `Topology`/`VehicleController` не портовані. Замість них — необов'язковий
//!   `path_hook(model_idx, path_coord) -> ProfilePoint`, який викликається
//!   наприкінці інтервалу інтегрування (як `vc.setPathCoord` + `getPosition`).
//! * `couple` приймає `other: Train` за значенням. Замість ручної збірки
//!   вектора стану з перебором 4 комбінацій «голова/хвіст» чужий склад
//!   спершу розвертається (`reverse`), якщо треба, а потім стикується
//!   єдиною гілкою. Це заодно усуває помилку C++ (при розвороті чужого
//!   складу змінювалась лише координата, а швидкість `y[idx+s]` лишалась
//!   зі старим знаком, тож рухомий склад міг "розвернутись" у русі).
//! * Початкова швидкість: `y[idx+s] = dir·v`, а `ω = v/R` (у C++ — `v` і
//!   `v/R` для всіх вагонів, що для `dir = -1` дає хибний напрямок).
//! * Прапорці `has_prev_vehicle`/`has_next_vehicle` вагонів вираховуються
//!   одним проходом (`update_links`) з порядку вагонів і напрямку кожного,
//!   замість поштучних `setPrevVehicle/setNextVehicle`.

use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;

use cfg_reader::ConfigLoader;
use common_headers::datetime::SimulatorTime;
use device::{ConfigDirs, DeviceId, DeviceRegistry, Joint};
use physics::Physics;
use solver::{Solver, StepLimits};
use vehicle::{ProfilePoint, Vehicle};

mod load;
pub use load::{VehicleCtor, VehicleFactories};

/// `DISTANCE_TO_COUPLE_TRAINS`, м
pub const DISTANCE_TO_COUPLE_TRAINS: f64 = 10.0;

//------------------------------------------------------------------------------
// Налаштування
//------------------------------------------------------------------------------

/// `solver_config_t` без імені методу (метод вибирає `SolverFactory`)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolverConfig {
    pub step: f64,
    pub max_step: f64,
    pub local_error: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self { step: 0.002, max_step: 0.003, local_error: 0.1 }
    }
}

pub type SolverFactory = Rc<dyn Fn() -> Box<dyn Solver>>;
pub type JointCtor = fn() -> Box<dyn Joint>;

/// Модулі з'єднань за `ModuleName`
pub struct JointFactories(HashMap<String, JointCtor>);

impl JointFactories {
    pub fn empty() -> Self {
        Self(HashMap::new())
    }

    pub fn register(&mut self, name: &str, ctor: JointCtor) {
        self.0.insert(name.to_owned(), ctor);
    }

    pub fn create(&self, name: &str) -> Option<Box<dyn Joint>> {
        self.0.get(name).map(|c| c())
    }
}

impl Default for JointFactories {
    /// Модулі, що йдуть з RRS
    fn default() -> Self {
        let mut f = Self::empty();
        f.register("joint-coupling", || Box::new(joint_coupling::JointCoupling::new()));
        f.register("joint-coupling-sa3", || Box::new(joint_coupling_sa3::JointCouplingSa3::new()));
        f.register("joint-pneumo-hose", || Box::new(joint_pneumo_hose::JointPneumoHose::new()));
        f.register("joint-pneumo-hose-epb", || Box::new(joint_pneumo_hose::JointPneumoHose::new_epb()));
        f
    }
}

/// Усе, що складу потрібно ззовні
pub struct TrainEnv {
    /// Каталог конфігів складів (`cfg/trains`)
    pub trains_dir: PathBuf,
    pub solver_factory: SolverFactory,
    pub solver_config: SolverConfig,
    pub dirs: ConfigDirs,
    pub loader: Rc<dyn ConfigLoader>,
    pub joints: JointFactories,
}

/// Початкові умови складу (`init_data_t` + розділ `Common` конфіга поїзда)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InitData {
    /// км/год
    pub init_velocity: f64,
    pub coeff_to_wheel_rail_friction: f64,
    pub charging_pressure: f64,
    pub init_main_res_pressure: f64,
    pub no_air: bool,
}

impl Default for InitData {
    fn default() -> Self {
        Self {
            init_velocity: 0.0,
            coeff_to_wheel_rail_friction: 1.0,
            charging_pressure: 0.5,
            init_main_res_pressure: 0.9,
            no_air: false,
        }
    }
}

pub type PathHook = Box<dyn FnMut(usize, f64) -> Option<ProfilePoint>>;

//------------------------------------------------------------------------------
// Склад
//------------------------------------------------------------------------------
pub struct Train {
    pub name: String,
    pub idx: usize,
    env: Rc<TrainEnv>,
    solver: Box<dyn Solver>,
    vehicles: Vec<Box<dyn Vehicle>>,
    /// `joints[i]` — з'єднання між вагонами `i` (попереду) та `i + 1`
    joints: Vec<Vec<Box<dyn Joint>>>,
    y: Vec<f64>,
    dydt: Vec<f64>,
    mass: f64,
    length: f64,
    pub distance_to_stop_head: f64,
    pub distance_to_stop_tail: f64,
    pub coeff_to_wheel_rail_friction: f64,
    pub charging_pressure: f64,
    pub init_main_res_pressure: f64,
    pub no_air: bool,
    pub path_hook: Option<PathHook>,
}

impl Train {
    fn empty(env: Rc<TrainEnv>) -> Self {
        let solver = (env.solver_factory)();
        let d = InitData::default();
        Self {
            name: String::new(),
            idx: 0,
            env,
            solver,
            vehicles: Vec::new(),
            joints: Vec::new(),
            y: Vec::new(),
            dydt: Vec::new(),
            mass: 0.0,
            length: 0.0,
            distance_to_stop_head: DISTANCE_TO_COUPLE_TRAINS,
            distance_to_stop_tail: DISTANCE_TO_COUPLE_TRAINS,
            coeff_to_wheel_rail_friction: d.coeff_to_wheel_rail_friction,
            charging_pressure: d.charging_pressure,
            init_main_res_pressure: d.init_main_res_pressure,
            no_air: d.no_air,
            path_hook: None,
        }
    }

    /// Зібрати склад із готових (вже `init`-них) вагонів, від голови до хвоста.
    /// Створює з'єднання між сусідами, ставить початкові координати й швидкість,
    /// ініціалізує гальма. `None`, якщо вагонів немає.
    pub fn assemble(
        env: Rc<TrainEnv>,
        vehicles: Vec<Box<dyn Vehicle>>,
        init: &InitData,
        devs: &mut DeviceRegistry,
    ) -> Option<Self> {
        if vehicles.is_empty() {
            journal::error("Train is't loaded");
            return None;
        }
        let mut tr = Self::empty(env);
        tr.coeff_to_wheel_rail_friction = init.coeff_to_wheel_rail_friction;
        tr.charging_pressure = init.charging_pressure;
        tr.init_main_res_pressure = init.init_main_res_pressure;
        tr.no_air = init.no_air;
        tr.vehicles = vehicles;
        tr.rebuild_indices();
        tr.y = vec![0.0; tr.dydt.len()];

        // loadTrainJoints
        for i in 0..tr.vehicles.len() - 1 {
            let joints = tr.joints_between(i, devs);
            if joints.is_empty() {
                journal::warning(&format!("No joints beetween #{i} and #{}. Created empty array of joints.", i + 1));
            }
            tr.joints.push(joints);
        }
        tr.update_links();
        tr.set_init_conditions(init.init_velocity);
        tr.init_vehicles_brakes(devs);
        Some(tr)
    }

    //--------------------------------------------------------------------------
    // Доступ
    //--------------------------------------------------------------------------
    pub fn vehicles(&self) -> &[Box<dyn Vehicle>] {
        &self.vehicles
    }

    pub fn vehicles_mut(&mut self) -> &mut [Box<dyn Vehicle>] {
        &mut self.vehicles
    }

    pub fn vehicles_number(&self) -> usize {
        self.vehicles.len()
    }

    pub fn joints(&self) -> &[Vec<Box<dyn Joint>>] {
        &self.joints
    }

    pub fn joints_mut(&mut self) -> &mut [Vec<Box<dyn Joint>>] {
        &mut self.joints
    }

    pub fn state_vector(&self) -> &[f64] {
        &self.y
    }

    pub fn state_vector_mut(&mut self) -> &mut [f64] {
        &mut self.y
    }

    pub fn mass(&self) -> f64 {
        self.mass
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    /// Фізична швидкість `i`-го вагона (`dir·y[idx+s]`)
    pub fn velocity_of(&self, i: usize) -> f64 {
        match self.vehicles.get(i) {
            Some(v) => {
                let b = v.base();
                f64::from(b.dir) * self.y[b.state_idx + b.s]
            }
            None => 0.0,
        }
    }

    /// Швидкість складу: з двох вагонів — повільніший (швидший, ймовірно,
    /// щойно відчепився), інакше — вагон посередині
    pub fn velocity(&self) -> f64 {
        match self.vehicles.len() {
            0 => 0.0,
            2 => {
                let (v0, v1) = (self.velocity_of(0), self.velocity_of(1));
                if v0.abs() < v1.abs() {
                    v0
                } else {
                    v1
                }
            }
            n => self.velocity_of(n / 2),
        }
    }

    /// Відстань до кінця колії від торця складу. Модель має оновлювати її
    /// перед кожним кроком: `step` рахує координату упору від поточного положення.
    pub fn set_distance_to_end_of_trajectory(&mut self, is_train_head: bool, distance: f64) {
        if is_train_head {
            self.distance_to_stop_head = distance;
        } else {
            self.distance_to_stop_tail = distance;
        }
    }

    pub fn set_train_index(&mut self, idx: usize) {
        self.idx = idx;
        for v in &mut self.vehicles {
            v.base_mut().train_idx = idx;
        }
    }

    //--------------------------------------------------------------------------
    // Службове
    //--------------------------------------------------------------------------

    /// Перерахувати `state_idx`, масу, довжину та розмір `dydt` за поточним
    /// складом вагонів (`y` має лежати в тому самому порядку)
    fn rebuild_indices(&mut self) {
        let mut order = 0;
        self.mass = 0.0;
        self.length = 0.0;
        for v in &mut self.vehicles {
            let b = v.base_mut();
            b.state_idx = order;
            order += 2 * b.s;
            self.mass += b.full_mass;
            self.length += b.length;
        }
        self.dydt.resize(order, 0.0);
        self.solver.set_ode_size(order);
    }

    /// `has_prev/has_next` кожного вагона: сусід з боку голови є, якщо `i > 0`;
    /// для вагона, повернутого назад (`dir < 0`), "prev" і "next" міняються
    fn update_links(&mut self) {
        let n = self.vehicles.len();
        for (i, v) in self.vehicles.iter_mut().enumerate() {
            let (head_side, tail_side) = (i > 0, i + 1 < n);
            let b = v.base_mut();
            if b.dir > 0 {
                b.has_prev_vehicle = head_side;
                b.has_next_vehicle = tail_side;
            } else {
                b.has_prev_vehicle = tail_side;
                b.has_next_vehicle = head_side;
            }
        }
    }

    fn connectors_toward_head(v: &dyn Vehicle) -> Vec<DeviceId> {
        let b = v.base();
        if b.dir > 0 { b.forward_connectors.clone() } else { b.backward_connectors.clone() }
    }

    fn connectors_toward_tail(v: &dyn Vehicle) -> Vec<DeviceId> {
        let b = v.base();
        if b.dir > 0 { b.backward_connectors.clone() } else { b.forward_connectors.clone() }
    }

    /// З'єднання між вагонами `i` та `i + 1` (`loadTrainJoints`, одна пара)
    fn joints_between(&self, i: usize, devs: &mut DeviceRegistry) -> Vec<Box<dyn Joint>> {
        let cons_fwd = Self::connectors_toward_tail(self.vehicles[i].as_ref());
        let cons_bwd = Self::connectors_toward_head(self.vehicles[i + 1].as_ref());
        self.create_joints(&cons_fwd, &cons_bwd, devs)
    }

    fn create_joints(&self, cons_fwd: &[DeviceId], cons_bwd: &[DeviceId], devs: &mut DeviceRegistry) -> Vec<Box<dyn Joint>> {
        let mut joints = Vec::new();
        if cons_fwd.is_empty() || cons_bwd.is_empty() {
            journal::warning("Vehicles have no connectors. Created empty array of joints.");
            return joints;
        }
        let name_of = |devs: &DeviceRegistry, id: DeviceId| devs.get(id).map(|d| d.name().to_owned()).unwrap_or_default();
        let linked = |devs: &DeviceRegistry, id: DeviceId| devs.get(id).is_some_and(|d| d.is_linked());

        // Спершу пари конекторів з однаковими іменами
        for &f in cons_fwd {
            let nf = name_of(devs, f);
            if let Some(&b) = cons_bwd.iter().find(|&&b| name_of(devs, b) == nf) {
                if let Some(j) = self.load_joint_module(f, b, devs) {
                    joints.push(j);
                }
            }
        }
        // Потім будь-які ще не зв'язані
        for &f in cons_fwd {
            if linked(devs, f) {
                continue;
            }
            for &b in cons_bwd {
                if linked(devs, b) {
                    continue;
                }
                if let Some(j) = self.load_joint_module(f, b, devs) {
                    joints.push(j);
                }
                if linked(devs, f) {
                    break;
                }
            }
        }
        joints
    }

    /// `loadJointModule`: конфіг `joint-<fwd>-<bwd>.xml` шукається в каталозі
    /// конектора fwd, потім bwd, потім у каталозі пристроїв
    fn load_joint_module(&self, con_fwd: DeviceId, con_bwd: DeviceId, devs: &mut DeviceRegistry) -> Option<Box<dyn Joint>> {
        let (name_fwd, dir_fwd) = devs.get(con_fwd).map(|d| (d.name().to_owned(), d.custom_config_dir().to_owned()))?;
        let (name_bwd, dir_bwd) = devs.get(con_bwd).map(|d| (d.name().to_owned(), d.custom_config_dir().to_owned()))?;
        let file = format!("joint-{name_fwd}-{name_bwd}.xml");
        let env = &self.env;

        let candidates: [PathBuf; 3] = [
            env.dirs.vehicles.join(&dir_fwd).join(&file),
            env.dirs.vehicles.join(&dir_bwd).join(&file),
            env.dirs.devices.join(&file),
        ];
        let (path, cfg) = candidates.iter().find_map(|p| env.loader.open(p).map(|c| (p.clone(), c)))?;
        journal::info(&format!("Loaded file: {}", path.display()));

        let module = cfg.get_string("Joint", "ModuleName")?;
        let Some(mut joint) = env.joints.create(&module) else {
            journal::error(&format!("Joint module {module} is't found"));
            return None;
        };
        joint.joint_mut().set_link(devs, Some(con_fwd), 0);
        joint.joint_mut().set_link(devs, Some(con_bwd), 1);
        joint.load_config(cfg.as_ref());
        Some(joint)
    }

    /// `setInitConditions`: швидкість, координати вагонів від початку шляху
    fn set_init_conditions(&mut self, velocity_kmh: f64) {
        let v = velocity_kmh / Physics::KMH;
        for veh in &self.vehicles {
            let b = veh.base();
            let (idx, s) = (b.state_idx, b.s);
            self.y[idx + s] = f64::from(b.dir) * v;
            for j in 1..s {
                let r = b.wheel_diameter_at(j - 1) / 2.0;
                self.y[idx + s + j] = v / r;
            }
        }
        let x0 = -self.vehicles[0].base().length / 2.0;
        self.y[0] = x0;
        self.vehicles[0].base_mut().train_coord = x0;
        for i in 1..self.vehicles.len() {
            let (l_prev, idx_prev) = (self.vehicles[i - 1].base().length, self.vehicles[i - 1].base().state_idx);
            let (l, idx) = (self.vehicles[i].base().length, self.vehicles[i].base().state_idx);
            self.y[idx] = self.y[idx_prev] - (l + l_prev) / 2.0;
            self.vehicles[i].base_mut().train_coord = self.y[idx];
        }
    }

    /// `initVehiclesBrakes`
    fn init_vehicles_brakes(&mut self, devs: &mut DeviceRegistry) {
        let (p0, p_fl) = (self.charging_pressure, self.init_main_res_pressure);
        let p_tm = if self.no_air { 0.0 } else { self.charging_pressure };
        for v in &mut self.vehicles {
            v.init_brake_devices(p0, p_tm, p_fl, devs);
        }
    }

    //--------------------------------------------------------------------------
    // Крок
    //--------------------------------------------------------------------------

    /// `slotStep`: проінтегрувати рух складу на `integration_time`
    pub fn step(&mut self, time: &SimulatorTime, integration_time: f64, devs: &mut DeviceRegistry) {
        let n = self.vehicles.len();
        let step = self.env.solver_config.step;
        if n == 0 || step <= 0.0 {
            return;
        }
        let limits = StepLimits { max_step: self.env.solver_config.max_step, local_err: self.env.solver_config.local_error };
        let num_sub_step = (integration_time / step).ceil();
        let num_step = num_sub_step as usize;
        let dt = integration_time / num_sub_step;
        let mut t = time.simulation_seconds;

        let (first_idx, last_idx) = (self.vehicles[0].base().state_idx, self.vehicles[n - 1].base().state_idx);
        let stop_head = DISTANCE_TO_COUPLE_TRAINS - self.distance_to_stop_head > Physics::ZERO;
        let stop_tail = DISTANCE_TO_COUPLE_TRAINS - self.distance_to_stop_tail > Physics::ZERO;
        let head_stop_coord = self.y[first_idx] + self.distance_to_stop_head;
        let tail_stop_coord = self.y[last_idx] - self.distance_to_stop_tail;

        for i in 0..num_step {
            // prestep
            for v in &mut self.vehicles {
                if i == 0 {
                    v.integration_process(time, integration_time, devs);
                }
                v.base_mut().psi_coeff = self.coeff_to_wheel_rail_friction;
                v.integration_pre_step(&self.y, t, devs);
            }

            // step: з'єднання перед своїм (переднім) вагоном
            for (k, v) in self.vehicles.iter_mut().enumerate() {
                if let Some(joints) = self.joints.get_mut(k) {
                    for j in joints.iter_mut() {
                        j.step(t, dt, devs);
                    }
                }
                v.integration_step(t, dt, devs);
            }

            // тупикові упори
            if stop_head {
                let b = self.vehicles[0].base();
                let (distance, velocity, mass, dir) =
                    (head_stop_coord - self.y[b.state_idx], self.y[b.state_idx + b.s], b.full_mass, b.dir);
                let force = calc_stop_force(distance, velocity, mass, dt);
                if force != 0.0 {
                    let b = self.vehicles[0].base_mut();
                    if dir == -1 {
                        b.add_backward_force(-force);
                    } else {
                        b.add_forward_force(-force);
                    }
                }
            }
            if stop_tail {
                let b = self.vehicles[n - 1].base();
                let (distance, velocity, mass, dir) =
                    (self.y[b.state_idx] - tail_stop_coord, self.y[b.state_idx + b.s], b.full_mass, b.dir);
                let force = calc_stop_force(distance, -velocity, mass, dt);
                if force != 0.0 {
                    let b = self.vehicles[n - 1].base_mut();
                    if dir == -1 {
                        b.add_forward_force(-force);
                    } else {
                        b.add_backward_force(-force);
                    }
                }
            }

            // крок солвера
            {
                let vehicles = &mut self.vehicles;
                let mut sys = |y: &[f64], dydt: &mut [f64], t: f64, dt: f64| {
                    for v in vehicles.iter_mut() {
                        let (idx, s) = (v.base().state_idx, v.base().s);
                        v.get_acceleration(y, dydt, t, dt);
                        dydt[idx..idx + s].copy_from_slice(&y[idx + s..idx + 2 * s]);
                    }
                };
                let mut h = dt;
                match self.solver.step(&mut sys, &mut self.y, &mut self.dydt, t, &mut h, limits) {
                    Ok(used) => t += used,
                    Err(e) => {
                        journal::error(&format!("Solver error: {e:?}"));
                        t += dt;
                    }
                }
            }

            // poststep
            let last = i + 1 == num_step;
            for v in &mut self.vehicles {
                v.integration_post_step(t, devs);
                if last {
                    let (model_idx, idx, dir) = (v.base().model_idx, v.base().state_idx, v.base().dir);
                    v.base_mut().train_coord = self.y[idx];
                    if let Some(hook) = self.path_hook.as_mut() {
                        if let Some(p) = hook(model_idx, f64::from(dir) * self.y[idx]) {
                            v.base_mut().profile_point = p;
                        }
                    }
                }
            }
        }
    }

    //--------------------------------------------------------------------------
    // Структурні операції
    //--------------------------------------------------------------------------

    /// `reverse`: розвернути склад (голова ↔ хвіст). Фізична швидкість кожного
    /// вагона зберігається: координата й `y[idx+s]` міняють знак разом із `dir`.
    pub fn reverse(&mut self) {
        let mut new_y = Vec::with_capacity(self.y.len());
        for v in self.vehicles.iter_mut().rev() {
            let (idx, s) = (v.base().state_idx, v.base().s);
            let mut block = self.y[idx..idx + 2 * s].to_vec();
            block[0] = -block[0];
            v.base_mut().reverse_in_train(&mut block);
            new_y.extend_from_slice(&block);
        }
        for joints in &mut self.joints {
            for j in joints.iter_mut() {
                j.joint_mut().swap_devices_links(0, 1);
            }
        }
        self.vehicles.reverse();
        self.joints.reverse();
        self.y = new_y;
        self.rebuild_indices();
        self.update_links();
    }

    /// `uncouple`: розірвати склад у першому проміжку між кузовами,
    /// не меншому за `uncoupling_distance`. Повертає хвостову частину.
    pub fn uncouple(&mut self, uncoupling_distance: f64, devs: &mut DeviceRegistry) -> Option<Train> {
        if self.vehicles.len() < 2 {
            return None;
        }
        let mut prev_coord = self.y[0];
        let mut prev_half = self.vehicles[0].base().length / 2.0;
        let mut split = None;
        for i in 1..self.vehicles.len() {
            let b = self.vehicles[i].base();
            let coord = self.y[b.state_idx];
            let half = b.length / 2.0;
            let distance = (prev_coord - coord).abs() - half - prev_half;
            prev_coord = coord;
            prev_half = half;
            if distance >= uncoupling_distance {
                journal::info(&format!("Train #{} will be uncoupled between vehicles {} and {} at distance {distance:.3} m", self.idx, i - 1, i));
                split = Some(i);
                break;
            }
        }
        let i = split?;

        let idx = self.vehicles[i].base().state_idx;
        let mut tail = Train::empty(self.env.clone());
        tail.name = self.name.clone();
        tail.idx = self.idx;
        tail.coeff_to_wheel_rail_friction = self.coeff_to_wheel_rail_friction;
        tail.charging_pressure = self.charging_pressure;
        tail.init_main_res_pressure = self.init_main_res_pressure;
        tail.no_air = self.no_air;
        tail.path_hook = None;

        tail.vehicles = self.vehicles.split_off(i);
        tail.y = self.y.split_off(idx);
        tail.joints = self.joints.split_off(i);
        if let Some(removed) = self.joints.pop() {
            for mut j in removed {
                j.joint_mut().unlink_all(devs);
            }
        }
        self.y.truncate(idx);
        self.rebuild_indices();
        tail.rebuild_indices();
        self.update_links();
        tail.update_links();
        Some(tail)
    }

    /// `couple`: зчепити `other` до голови/хвоста цього складу.
    ///
    /// * `current_distance` — зазор між торцями крайніх вагонів, м;
    /// * `to_head` — чіпляти до голови (інакше — до хвоста);
    /// * `other_by_head` — чужий склад підходить своєю головою.
    pub fn couple(&mut self, current_distance: f64, to_head: bool, other_by_head: bool, mut other: Train, devs: &mut DeviceRegistry) {
        if other.vehicles.is_empty() {
            return;
        }
        // До голови чужий склад стикується хвостом, до хвоста — головою
        if to_head == other_by_head {
            other.reverse();
        }

        // Відстані між центрами сусідніх вагонів чужого складу
        let other_dists: Vec<f64> = (1..other.vehicles.len())
            .map(|i| (other.y[other.vehicles[i].base().state_idx] - other.y[other.vehicles[i - 1].base().state_idx]).abs())
            .collect();

        let n_other = other.vehicles.len();
        if to_head {
            let own = &self.vehicles[0];
            let gap = current_distance + own.base().length / 2.0 + other.vehicles[n_other - 1].base().length / 2.0;
            let mut coord = self.y[0] + gap;
            for k in (0..n_other).rev() {
                let idx = other.vehicles[k].base().state_idx;
                other.y[idx] = coord;
                if k > 0 {
                    coord += other_dists[k - 1];
                }
            }
        } else {
            let last = self.vehicles.len() - 1;
            let own = self.vehicles[last].base();
            let gap = current_distance + own.length / 2.0 + other.vehicles[0].base().length / 2.0;
            let mut coord = self.y[own.state_idx] - gap;
            for (k, v) in other.vehicles.iter().enumerate() {
                other.y[v.base().state_idx] = coord;
                if let Some(d) = other_dists.get(k) {
                    coord -= d;
                }
            }
        }

        // З'єднання на стику
        let new_joints = if to_head {
            let cons_fwd = Self::connectors_toward_tail(other.vehicles[n_other - 1].as_ref());
            let cons_bwd = Self::connectors_toward_head(self.vehicles[0].as_ref());
            self.create_joints(&cons_fwd, &cons_bwd, devs)
        } else {
            let cons_fwd = Self::connectors_toward_tail(self.vehicles[self.vehicles.len() - 1].as_ref());
            let cons_bwd = Self::connectors_toward_head(other.vehicles[0].as_ref());
            self.create_joints(&cons_fwd, &cons_bwd, devs)
        };

        // Склеюємо
        let (mut vehicles, mut y, mut joints);
        if to_head {
            vehicles = std::mem::take(&mut other.vehicles);
            vehicles.append(&mut self.vehicles);
            y = std::mem::take(&mut other.y);
            y.append(&mut self.y);
            joints = std::mem::take(&mut other.joints);
            joints.push(new_joints);
            joints.append(&mut self.joints);
        } else {
            vehicles = std::mem::take(&mut self.vehicles);
            vehicles.append(&mut other.vehicles);
            y = std::mem::take(&mut self.y);
            y.append(&mut other.y);
            joints = std::mem::take(&mut self.joints);
            joints.push(new_joints);
            joints.append(&mut other.joints);
        }
        self.vehicles = vehicles;
        self.y = y;
        self.joints = joints;
        self.rebuild_indices();
        self.update_links();
        let idx = self.idx;
        self.set_train_index(idx);
    }
}

//------------------------------------------------------------------------------
// Тупиковий упор
//------------------------------------------------------------------------------

/// `calcStopForce`: сила, що гальмує/виштовхує склад біля кінця колії
pub fn calc_stop_force(distance: f64, veh_velocity: f64, veh_mass: f64, dt: f64) -> f64 {
    // Далеко від тупика не втручаємося
    if distance > DISTANCE_TO_COUPLE_TRAINS {
        return 0.0;
    }
    const REVERT_VELOCITY: f64 = 0.25;

    // Наближення до упору
    if distance >= 0.0 {
        let over_velocity = veh_velocity - distance;
        if over_velocity < Physics::ZERO {
            return 0.0;
        }
        let force = veh_mass * (REVERT_VELOCITY + over_velocity) / dt;
        let k = 1.0 - distance / DISTANCE_TO_COUPLE_TRAINS;
        return k * force * 0.25;
    }

    // Проїхали упор: виштовхуємо назад
    let diff_velocity = veh_velocity - (distance * 0.25).tanh() * 4.0;
    let force = veh_mass * (REVERT_VELOCITY + diff_velocity) / dt;
    if diff_velocity < REVERT_VELOCITY {
        force
    } else {
        force * 0.25
    }
}

#[cfg(test)]
mod tests;
