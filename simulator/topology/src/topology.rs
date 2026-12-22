//! Сховище траєкторій і стрілок та операції, що ходять між ними.
//!
//! У C++ траєкторії й стрілки посилаються одна на одну покажчиками; тут вони
//! лежать у `Topology` і посилаються через `TrajId`/`SwitchId`, тому всі
//! операції, що перетинають межу траєкторії, — методи `Topology`.

use std::path::Path;

use cfg_reader::{ConfigLoader, ConfigReader};

use physics::Vec3;
use vehicle::{ProfilePoint, Vehicle};

use crate::switch::{Switch, LOCK_BY_BUSY_DISTANCE};
use crate::track::Track;
use crate::trajectory::{BusyChange, Trajectory, TrajectoryError};
use crate::types::{Dir, SwitchId, SwitchState, SwitchWay, TrajId};
use crate::vehicle_controller::{NearestVehicle, VehicleController};

/// Події кроку топології (замість Qt-сигналів)
#[derive(Debug, Default, PartialEq)]
pub struct StepEvents {
    pub busy: Vec<(TrajId, BusyChange)>,
    /// Стрілки, чий стан змінився
    pub switches: Vec<SwitchId>,
}

/// Положення на топології: траєкторія, координата на ній, орієнтація
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajPos {
    pub traj: TrajId,
    pub coord: f64,
    pub orient: Dir,
    /// Виліт за кінець траєкторії, що лишився після `find_trajectory_at_coord`
    pub off: f64,
}

/// `topology_pos_t`: де поставити склад
#[derive(Debug, Clone, PartialEq)]
pub struct TopologyPos {
    pub traj_name: String,
    pub traj_coord: f64,
    /// `> 0` — уздовж траєкторії, інакше проти
    pub dir: i32,
}

/// Станція з `stations.conf`
#[derive(Debug, Clone, PartialEq)]
pub struct Station {
    pub name: String,
    pub pos: Vec3,
}

#[derive(Debug, Default)]
pub struct Topology {
    trajectories: Vec<Trajectory>,
    switches: Vec<Switch>,
    stations: Vec<Station>,
    route_name: String,
    controllers: Vec<VehicleController>,
}

impl Topology {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Topology::load`: завантажити маршрут із каталогу `route_dir`
    /// (формат RRS/profconv):
    /// * `topology/trajectories/*.traj` — усі траєкторії (за алфавітом);
    /// * `topology/topology.xml` — стрілки;
    /// * `topology/stations.conf` — станції (необов'язково);
    /// * `description.xml` — назва маршруту (необов'язково).
    ///
    /// Помилка, якщо немає жодної траєкторії. Траєкторія, що не
    /// розібралась, пропускається з записом у журнал (у C++ додається
    /// порожня).
    pub fn load_route(route_dir: &Path, solve_errors: bool, loader: &dyn ConfigLoader) -> Result<Self, TrajectoryError> {
        let traj_dir = route_dir.join("topology").join("trajectories");
        journal::info(&format!("Check trajectories at directory {}", traj_dir.display()));
        let mut names: Vec<String> = std::fs::read_dir(&traj_dir)
            .map_err(|e| TrajectoryError::Io(format!("{}: {e}", traj_dir.display())))?
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "traj"))
            .filter_map(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
            .collect();
        names.sort();
        if names.is_empty() {
            journal::error("TRAJECTORIES NOT FOUND!!!");
            return Err(TrajectoryError::NoTracks(traj_dir.display().to_string()));
        }

        let mut topo = Topology::new();
        for name in &names {
            match Trajectory::load(route_dir, name, solve_errors) {
                Ok(t) => {
                    topo.add_trajectory(t);
                }
                Err(e) => journal::error(&format!("Trajectory {name} is not loaded: {e:?}")),
            }
        }
        if topo.trajectories.is_empty() {
            return Err(TrajectoryError::NoTracks(traj_dir.display().to_string()));
        }

        let topology_path = route_dir.join("topology").join("topology.xml");
        match loader.open(&topology_path) {
            Some(cfg) => {
                topo.configure_switches(cfg.as_ref());
            }
            None => journal::error(&format!("File {} not found", topology_path.display())),
        }

        let stations_path = route_dir.join("topology").join("stations.conf");
        if let Ok(text) = std::fs::read_to_string(&stations_path) {
            topo.stations = parse_stations(&text);
        }

        if let Some(cfg) = loader.open(&route_dir.join("description.xml")) {
            if let Some(title) = cfg.get_string("Route", "Title") {
                topo.route_name = title;
            }
        }
        Ok(topo)
    }

    //--------------------------------------------------------------------------
    // Вагони на топології
    //--------------------------------------------------------------------------

    /// `addTrain`: поставити склад на топологію. `vehicles` — від голови до
    /// хвоста; голова стає в точку `pos` і рухається в напрямку `pos.dir`.
    /// Перевіряє, що місце вільне, і по дорозі встановлює стрілки у потрібне
    /// положення. Контролери вагонів додаються в кінець списку; їхній індекс
    /// записується вагону як `model_idx`. При невдачі нічого не змінюється,
    /// окрім положення стрілок, переведених дорогою.
    pub fn add_train(&mut self, pos: &TopologyPos, vehicles: &mut [Box<dyn Vehicle>]) -> bool {
        if vehicles.is_empty() {
            return false;
        }
        let Some(start_traj) = self.trajectory_by_name(&pos.traj_name) else {
            return false;
        };
        let train_length: f64 = vehicles.iter().map(|v| v.base().length).sum();
        let traj_coord = pos.traj_coord.clamp(0.0, self.trajectory(start_traj).length());
        let dir = if pos.dir > 0 { Dir::Fwd } else { Dir::Bwd };

        if !self.check_place_free(start_traj, traj_coord, dir, train_length) {
            return false;
        }

        let initial = self.controllers.len();
        let mut cur = TrajPos { traj: start_traj, coord: traj_coord, orient: dir, off: 0.0 };
        for i in 0..vehicles.len() {
            let l = vehicles[i].base().length;
            cur.coord -= cur.orient.sign() * l / 2.0;
            if i != 0 {
                cur.coord -= cur.orient.sign() * vehicles[i - 1].base().length / 2.0;
            }
            if !self.find_trajectory_at_coord(&mut cur) {
                journal::error(&format!("Fail to place Vehicle #{} at traj: {}", self.controllers.len(), self.trajectory(cur.traj).name()));
                self.controllers.truncate(initial);
                return false;
            }
            let idx = self.controllers.len();
            let v = vehicles[i].base_mut();
            if v.model_idx != idx {
                journal::warning(&format!(
                    "Sizes of vehicles array at model and at topology are different. For vehicle [{}] index from topology vehicle controller [{idx}] will be used.",
                    v.model_idx
                ));
                v.model_idx = idx;
            }
            let veh_dir = cur.orient * Dir::from_sign(f64::from(v.dir));
            let mut vc = VehicleController::new();
            vc.set_index(idx);
            vc.set_length(l);
            vc.set_init_current_traj(cur.traj, cur.coord, veh_dir);
            vc.set_init_path_coord(f64::from(v.dir) * v.train_coord);
            v.profile_point = self.position(cur.traj, cur.coord, veh_dir);
            vc.update_trajectories(self);
            self.controllers.push(vc);
        }
        true
    }

    /// Чи вільне місце під склад довжиною `train_length`, що починається в
    /// `coord` і тягнеться проти `dir`; стрілки на шляху переводяться так,
    /// щоб склад ніде не стояв на «чужій» гілці
    fn check_place_free(&mut self, start: TrajId, coord: f64, dir: Dir, train_length: f64) -> bool {
        let mut traj = start;
        let mut begin = coord;
        let mut end = begin - dir.sign() * train_length;
        loop {
            let (lo, hi) = if begin < end { (begin, end) } else { (end, begin) };
            if self.trajectory(traj).is_busy_in(lo, hi) {
                return false;
            }
            let len = self.trajectory(traj).length();
            let move_dir = if end < 0.0 {
                Dir::Bwd
            } else if end > len {
                end -= len;
                Dir::Fwd
            } else {
                return true;
            };
            let mut new_dir = move_dir;
            let Some(sw_id) = self.next_switch(traj, &mut new_dir) else {
                return false;
            };

            // Вхід на стрілку з боку `new_dir`: гілка, з якої заходимо, має
            // бути в робочому положенні (або стрілку можна перевести)
            let sw = self.switch(sw_id);
            let (way_plus, way_minus, state) = if new_dir == Dir::Fwd {
                (SwitchWay::BwdPlus, SwitchWay::BwdMinus, sw.state_bwd)
            } else {
                (SwitchWay::FwdPlus, SwitchWay::FwdMinus, sw.state_fwd)
            };
            let wanted = if sw.trajectories[way_plus as usize] == Some(traj) {
                if (state as i8) <= 0 { Some(SwitchState::Plus) } else { None }
            } else if sw.trajectories[way_minus as usize] == Some(traj) {
                if (state as i8) >= 0 { Some(SwitchState::Minus) } else { None }
            } else {
                return false;
            };
            if let Some(target) = wanted {
                // перевести можна лише стрілку у вільному протилежному положенні
                let movable = if target == SwitchState::Plus { SwitchState::Minus } else { SwitchState::Plus };
                if state != movable {
                    return false;
                }
                let sw = self.switch_mut(sw_id);
                if new_dir == Dir::Fwd {
                    sw.state_bwd = target;
                    sw.ref_state_bwd = target;
                } else {
                    sw.state_fwd = target;
                    sw.ref_state_fwd = target;
                }
            }

            let Some(next) = self.switch(sw_id).next_traj(&mut new_dir) else {
                return false;
            };
            traj = next;
            if new_dir != move_dir {
                end = -end;
            }
            let next_len = self.trajectory(next).length();
            if new_dir == Dir::Bwd {
                begin = next_len;
                end += next_len;
            } else {
                begin = 0.0;
            }
        }
    }

    pub fn controllers_number(&self) -> usize {
        self.controllers.len()
    }

    pub fn controller(&self, idx: usize) -> Option<&VehicleController> {
        self.controllers.get(idx)
    }

    pub fn set_controller_train(&mut self, vehicle_idx: usize, train_idx: usize) {
        if let Some(vc) = self.controllers.get_mut(vehicle_idx) {
            vc.set_train_index(train_idx);
        }
    }

    /// `vc.setPathCoord(x)` + `vc.getPosition()` для вагона `idx`
    pub fn set_path_coord(&mut self, idx: usize, x: f64) -> Option<ProfilePoint> {
        let mut vc = self.controllers.get(idx)?.clone();
        vc.set_path_coord(self, x);
        let pp = vc.position(self);
        self.controllers[idx] = vc;
        pp
    }

    pub fn nearest_vehicle(&self, idx: usize, search_distance: f64, direction: Dir) -> Option<NearestVehicle> {
        Some(self.controllers.get(idx)?.nearest_vehicle(self, search_distance, direction))
    }

    /// Крок усіх контролерів: зайняти траєкторії під вагонами
    pub fn update_controllers(&mut self) {
        for i in 0..self.controllers.len() {
            let vc = self.controllers[i].clone();
            vc.update_trajectories(self);
        }
    }

    /// Повний крок топології як у C++: скинути занятість, виставити її за
    /// положенням вагонів, потім траєкторії та стрілки
    pub fn step_vehicles(&mut self) -> StepEvents {
        self.step_with(Topology::update_controllers)
    }

    /// `VehicleController::updateTrajectories` (хвіст): позначити зайнятими
    /// траєкторії, на які вагон заходить за межею `coord` поточної
    pub(crate) fn mark_busy_beyond(&mut self, index: usize, start: TrajId, mut coord: f64) {
        let mut cur = start;
        loop {
            let len = self.trajectory(cur).length();
            let move_dir = if coord < 0.0 {
                Dir::Bwd
            } else if coord > len {
                coord -= len;
                Dir::Fwd
            } else {
                return;
            };
            let mut new_dir = move_dir;
            let Some(next) = self.next_traj(cur, &mut new_dir) else {
                return;
            };
            cur = next;
            if new_dir != move_dir {
                coord = -coord;
            }
            let next_len = self.trajectory(cur).length();
            if new_dir == Dir::Bwd {
                coord += next_len;
                self.trajectory_mut(cur).set_busy(index, coord.max(0.0), next_len);
            } else {
                self.trajectory_mut(cur).set_busy(index, 0.0, coord.min(next_len));
            }
        }
    }

    pub fn stations(&self) -> &[Station] {
        &self.stations
    }

    pub fn route_name(&self) -> &str {
        &self.route_name
    }

    pub fn switches(&self) -> &[Switch] {
        &self.switches
    }

    pub fn add_trajectory(&mut self, traj: Trajectory) -> TrajId {
        self.trajectories.push(traj);
        TrajId(self.trajectories.len() - 1)
    }

    /// Завантажити траєкторію з каталогу маршруту й додати
    pub fn load_trajectory(&mut self, route_dir: &Path, name: &str, solve_errors: bool) -> Result<TrajId, TrajectoryError> {
        Ok(self.add_trajectory(Trajectory::load(route_dir, name, solve_errors)?))
    }

    pub fn add_switch(&mut self, sw: Switch) -> SwitchId {
        self.switches.push(sw);
        SwitchId(self.switches.len() - 1)
    }

    pub fn trajectory(&self, id: TrajId) -> &Trajectory {
        &self.trajectories[id.0]
    }

    pub fn trajectory_mut(&mut self, id: TrajId) -> &mut Trajectory {
        &mut self.trajectories[id.0]
    }

    pub fn switch(&self, id: SwitchId) -> &Switch {
        &self.switches[id.0]
    }

    pub fn switch_mut(&mut self, id: SwitchId) -> &mut Switch {
        &mut self.switches[id.0]
    }

    pub fn trajectory_by_name(&self, name: &str) -> Option<TrajId> {
        self.trajectories.iter().position(|t| t.name() == name).map(TrajId)
    }

    pub fn switch_by_name(&self, name: &str) -> Option<SwitchId> {
        self.switches.iter().position(|s| s.name == name).map(SwitchId)
    }

    pub fn trajectories_number(&self) -> usize {
        self.trajectories.len()
    }

    /// Крок топології: траєкторії (занятість), потім стрілки (блокування за
    /// занятістю й перекладання у бажане положення). Події замість сигналів.
    pub fn step(&mut self) -> StepEvents {
        let busy = self
            .trajectories
            .iter_mut()
            .enumerate()
            .filter_map(|(i, t)| t.step().map(|c| (TrajId(i), c)))
            .collect();
        let switches = (0..self.switches.len()).map(SwitchId).filter(|&id| self.step_switch(id)).collect();
        StepEvents { busy, switches }
    }

    /// Повний цикл як у C++: скинути занятість, дати контролерам вагонів
    /// (`f`) знову її виставити, виконати `step`
    pub fn step_with(&mut self, f: impl FnOnce(&mut Topology)) -> StepEvents {
        for t in &mut self.trajectories {
            t.clear_busy();
        }
        f(self);
        self.step()
    }

    /// `Switch::step`: чи зайнята траєкторія гілки ближче за `LOCK_BY_BUSY_DISTANCE`
    fn way_busy(&self, sw: &Switch, way: SwitchWay, from_begin_if_fwd: bool) -> bool {
        let Some(traj) = sw.trajectories[way as usize] else {
            return false;
        };
        let t = self.trajectory(traj);
        let from_begin = (sw.orientations[way as usize] == Dir::Fwd) == from_begin_if_fwd;
        if from_begin {
            t.is_busy_in(0.0, LOCK_BY_BUSY_DISTANCE)
        } else {
            let len = t.length();
            t.is_busy_in(len - LOCK_BY_BUSY_DISTANCE, len)
        }
    }

    /// Крок однієї стрілки; `true`, якщо її стан змінився
    fn step_switch(&mut self, id: SwitchId) -> bool {
        let sw = self.switch(id);
        let (prev_fwd, prev_bwd) = (sw.state_fwd, sw.state_bwd);
        let (mut state_fwd, mut ref_fwd) = (sw.state_fwd, sw.ref_state_fwd);
        let (mut state_bwd, mut ref_bwd) = (sw.state_bwd, sw.ref_state_bwd);

        // Попереду: траєкторія рахується від початку, якщо підключена співнапрямлено
        if sw.has_both(true) {
            if self.way_busy(sw, SwitchWay::FwdPlus, true) {
                state_fwd = SwitchState::BusyPlus;
                ref_fwd = SwitchState::Plus;
            } else if self.way_busy(sw, SwitchWay::FwdMinus, true) {
                state_fwd = SwitchState::BusyMinus;
                ref_fwd = SwitchState::Minus;
            } else {
                state_fwd = ref_fwd;
            }
        }
        // Позаду: навпаки — від початку, якщо підключена зустрічно
        if sw.has_both(false) {
            if self.way_busy(sw, SwitchWay::BwdPlus, false) {
                state_bwd = SwitchState::BusyPlus;
                ref_bwd = SwitchState::Plus;
            } else if self.way_busy(sw, SwitchWay::BwdMinus, false) {
                state_bwd = SwitchState::BusyMinus;
                ref_bwd = SwitchState::Minus;
            } else {
                state_bwd = ref_bwd;
            }
        }

        let sw = self.switch_mut(id);
        sw.state_fwd = state_fwd;
        sw.ref_state_fwd = ref_fwd;
        sw.state_bwd = state_bwd;
        sw.ref_state_bwd = ref_bwd;
        prev_fwd != state_fwd || prev_bwd != state_bwd
    }

    /// `Switch::configure` + додавання: секція `Switch` із `topology.xml`
    /// (формат tools/profconv: `Name`, `fwdPlusTraj`, `fwdMinusTraj`,
    /// `bwdPlusTraj`, `bwdMinusTraj` і варіанти `...Reversed`, `state_fwd`,
    /// `state_bwd`). Траєкторії мають бути завантажені заздалегідь.
    /// Сигнали й модулі-конектори (`SignalLiter*` тощо) не обробляються.
    pub fn configure_switch(&mut self, cfg: &dyn ConfigReader) -> SwitchId {
        let id = SwitchId(self.switches.len());
        let mut sw = Switch::new(&cfg.get_string("Switch", "Name").unwrap_or_default());
        journal::info(&format!("Switch {} will be initialized...", sw.name));

        const KEYS: [(SwitchWay, &str); 4] = [
            (SwitchWay::FwdPlus, "fwdPlusTraj"),
            (SwitchWay::FwdMinus, "fwdMinusTraj"),
            (SwitchWay::BwdPlus, "bwdPlusTraj"),
            (SwitchWay::BwdMinus, "bwdMinusTraj"),
        ];
        for (way, key) in KEYS {
            let find = |k: &str| cfg.get_string("Switch", k).and_then(|n| self.trajectory_by_name(&n));
            if let Some(t) = find(key) {
                sw.connect(way, t, Dir::Fwd);
            } else if let Some(t) = find(&format!("{key}Reversed")) {
                sw.connect(way, t, Dir::Bwd);
            } else {
                journal::info(&format!("{key}: NONE"));
            }
        }

        // Прив'язка траєкторій до кінців, з перевіркою конфліктів
        for way in SwitchWay::ALL {
            let Some(traj) = sw.trajectories[way as usize] else {
                continue;
            };
            let outgoing = matches!(way, SwitchWay::FwdPlus | SwitchWay::FwdMinus);
            let base = if outgoing { Dir::Bwd } else { Dir::Fwd };
            let dir = base * sw.orientations[way as usize];
            let mut probe = dir;
            if let Some(other) = self.next_switch(traj, &mut probe) {
                let kind = if outgoing { "outcoming" } else { "incoming" };
                journal::error(&format!("Switch {} has {kind} trajectory {}", sw.name, self.trajectory(traj).name()));
                journal::error(&format!("but this trajectory already connected to switch {}", self.switch(other).name));
                sw.trajectories[way as usize] = None;
                continue;
            }
            let t = self.trajectory_mut(traj);
            // Вихідні гілки чіпляють свій початок до стрілки (`dir == Bwd` → bwd_switch),
            // вхідні — свій кінець
            let at_bwd_end = if outgoing { dir == Dir::Bwd } else { dir != Dir::Fwd };
            if at_bwd_end {
                t.bwd_switch = Some(id);
            } else {
                t.fwd_switch = Some(id);
            }
        }

        // Початковий стан за наявними гілками
        let ways = |forward: bool| {
            let (p, m) = if forward { (SwitchWay::FwdPlus, SwitchWay::FwdMinus) } else { (SwitchWay::BwdPlus, SwitchWay::BwdMinus) };
            (sw.trajectories[p as usize].is_some(), sw.trajectories[m as usize].is_some())
        };
        let found = [ways(false), ways(true)];
        for (forward, (has_plus, has_minus)) in [(false, found[0]), (true, found[1])] {
            let key = if forward { "state_fwd" } else { "state_bwd" };
            let st = match (has_plus, has_minus) {
                (false, false) => {
                    journal::error(&format!("Switch {} hasn't {} trajectories!!!", sw.name, if forward { "outcoming" } else { "incoming" }));
                    SwitchState::NoPossibleDirection
                }
                (false, true) => SwitchState::OnlyMinus,
                (true, false) => SwitchState::OnlyPlus,
                (true, true) => match cfg.get_int("Switch", key) {
                    Some(v) if v < 0 => SwitchState::Minus,
                    _ => SwitchState::Plus,
                },
            };
            if forward {
                sw.state_fwd = st;
                sw.ref_state_fwd = st;
            } else {
                sw.state_bwd = st;
                sw.ref_state_bwd = st;
            }
        }
        self.add_switch(sw)
    }

    /// Усі секції `Switch` файлу `topology.xml` (`load_topology`)
    pub fn configure_switches(&mut self, cfg: &dyn ConfigReader) -> Vec<SwitchId> {
        cfg.sections("Switch").iter().map(|s| self.configure_switch(s.as_ref())).collect()
    }

    //--------------------------------------------------------------------------
    // Навігація
    //--------------------------------------------------------------------------

    /// `getNextSwitch`: стрілка в кінці траєкторії в напрямку `dir`;
    /// `dir` перераховується в орієнтацію стрілки
    pub fn next_switch(&self, traj: TrajId, dir: &mut Dir) -> Option<SwitchId> {
        let t = self.trajectory(traj);
        let sw = if *dir == Dir::Fwd { t.fwd_switch } else { t.bwd_switch }?;
        *dir = *dir * self.switch(sw).traj_orientation(traj);
        Some(sw)
    }

    /// Траєкторія за стрілкою в кінці `traj`; `dir` — вихід у орієнтації нової
    pub(crate) fn next_traj(&self, traj: TrajId, dir: &mut Dir) -> Option<TrajId> {
        let sw = self.next_switch(traj, dir)?;
        self.switch(sw).next_traj(dir)
    }

    /// `findTrajectoryAtCoord`: привести координату в межі траєкторії,
    /// переходячи через стрілки. `false`, якщо вийшли за тупик (тоді координата
    /// затиснута до кінця траєкторії, а `off` — виліт).
    pub fn find_trajectory_at_coord(&self, pos: &mut TrajPos) -> bool {
        loop {
            let len = self.trajectory(pos.traj).length();
            let move_dir;
            if pos.coord < 0.0 {
                move_dir = Dir::Bwd;
                pos.off = pos.coord;
            } else if pos.coord > len {
                move_dir = Dir::Fwd;
                pos.off = pos.coord - len;
            } else {
                pos.off = 0.0;
                return true;
            }

            let mut new_dir = move_dir;
            let Some(next) = self.next_traj(pos.traj, &mut new_dir) else {
                pos.coord -= pos.off;
                return false;
            };
            pos.traj = next;
            if new_dir != move_dir {
                pos.orient = pos.orient.flip();
                pos.off = -pos.off;
            }
            pos.coord = if new_dir == Dir::Bwd { pos.off + self.trajectory(next).length() } else { pos.off };
        }
    }

    /// `getBusyVehicle`: найближчий вагон у напрямку `direction` у межах
    /// `search_distance`, з переходом на сусідні траєкторії. `distance`
    /// накопичує пройдену відстань.
    pub fn busy_vehicle(&self, traj: TrajId, distance: &mut f64, coord: f64, search_distance: f64, direction: Dir) -> Option<usize> {
        let t = self.trajectory(traj);
        let mut dir = direction;
        if direction == Dir::Bwd {
            let coord_begin = coord - search_distance;
            if let Some((idx, d)) = t.nearest_inside(coord, search_distance, Dir::Bwd) {
                *distance += d;
                return Some(idx);
            }
            if coord_begin < 0.0 {
                *distance += coord;
                let next = self.next_traj(traj, &mut dir)?;
                let c = if dir == Dir::Fwd { 0.0 } else { self.trajectory(next).length() };
                return self.busy_vehicle(next, distance, c, -coord_begin, dir);
            }
        }
        if direction == Dir::Fwd {
            let coord_end = coord + search_distance;
            if let Some((idx, d)) = t.nearest_inside(coord, search_distance, Dir::Fwd) {
                *distance += d;
                return Some(idx);
            }
            if coord_end > t.length() {
                *distance += t.length() - coord;
                let next = self.next_traj(traj, &mut dir)?;
                let c = if dir == Dir::Fwd { 0.0 } else { self.trajectory(next).length() };
                return self.busy_vehicle(next, distance, c, coord_end - t.length(), dir);
            }
        }
        *distance += search_distance;
        None
    }

    //--------------------------------------------------------------------------
    // Положення
    //--------------------------------------------------------------------------

    /// Трек за межами траєкторії: перший/останній трек сусідньої (розвернутий,
    /// якщо орієнтація змінилась) або умовне продовження за тупик
    fn find_next_track(&self, traj: TrajId, cur: &Track, dir: Dir) -> Track {
        let mut new_dir = dir;
        if let Some(next) = self.next_traj(traj, &mut new_dir) {
            let nt = self.trajectory(next);
            if nt.tracks().is_empty() {
                return fake_track(cur, dir);
            }
            let track = if new_dir == Dir::Fwd { *nt.first_track() } else { *nt.last_track() };
            return if new_dir == dir { track } else { reversed_track(&track) };
        }
        fake_track(cur, dir)
    }

    /// `findTracks`: поточний, попередній і наступний треки для координати
    fn find_tracks(&self, traj: TrajId, coord: f64) -> Option<(Track, Track, Track)> {
        let tracks = self.trajectory(traj).tracks();
        let (front, back) = (tracks.first()?, tracks.last()?);
        if coord <= front.len {
            let cur = *front;
            let prev = self.find_next_track(traj, &cur, Dir::Bwd);
            let next = tracks.get(1).copied().unwrap_or_else(|| self.find_next_track(traj, &cur, Dir::Fwd));
            return Some((cur, prev, next));
        }
        if coord >= back.traj_coord {
            let cur = *back;
            let next = self.find_next_track(traj, &cur, Dir::Fwd);
            let prev = if tracks.len() >= 2 { tracks[tracks.len() - 2] } else { self.find_next_track(traj, &cur, Dir::Bwd) };
            return Some((cur, prev, next));
        }
        // останній трек, що починається до `coord`
        let idx = tracks.partition_point(|t| t.traj_coord < coord) - 1;
        Some((tracks[idx], tracks[idx - 1], tracks[idx + 1]))
    }

    /// `getPosition`: точка профілю на траєкторії. `direction` — орієнтація
    /// вагона на траєкторії.
    pub fn position(&self, traj: TrajId, traj_coord: f64, direction: Dir) -> ProfilePoint {
        let Some((cur, prev, next)) = self.find_tracks(traj, traj_coord) else {
            return ProfilePoint::default();
        };
        let dir = direction.sign();
        let mut pp = ProfilePoint {
            position: cur.begin_point + cur.orth * (traj_coord - cur.traj_coord),
            inclination: cur.inclination * dir,
            ..ProfilePoint::default()
        };
        let mut rel_motion = (traj_coord - cur.traj_coord) / cur.len;
        pp.railway_coord = cur.railway_coord0 + rel_motion * (cur.railway_coord1 - cur.railway_coord0);

        if cur.len < 30.0 {
            pp.curvature = (1.0 - rel_motion) * calc_curvature(&prev, &cur) + rel_motion * calc_curvature(&cur, &next);
        } else {
            let track_coord = traj_coord - cur.traj_coord;
            if track_coord < 15.0 {
                rel_motion = track_coord / 30.0;
                let curv = (1.0 - track_coord / 15.0) * calc_curvature(&prev, &cur);
                pp.curvature = if curv > 1e-5 { curv } else { 0.0 };
            } else if track_coord > cur.len - 15.0 {
                rel_motion = 1.0 - (cur.len - track_coord) / 30.0;
                let curv = ((15.0 + track_coord - cur.len) / 15.0) * calc_curvature(&cur, &next);
                pp.curvature = if curv > 1e-5 { curv } else { 0.0 };
            } else {
                pp.curvature = 0.0;
                pp.orth = cur.orth * dir;
                pp.right = cur.trav * dir;
                pp.up = cur.up;
                return pp;
            }
        }

        // Плавний перехід орієнтації на межі треків
        let (other, w_cur, w_other) =
            if rel_motion < 0.5 { (&prev, 0.5 + rel_motion, 0.5 - rel_motion) } else { (&next, 1.5 - rel_motion, rel_motion - 0.5) };
        pp.orth = (cur.orth * w_cur * dir + other.orth * w_other * dir).normalize();
        pp.right = (cur.trav * w_cur * dir + other.trav * w_other * dir).normalize();
        pp.up = (cur.up * w_cur + other.up * w_other).normalize();
        pp
    }
}

/// `createFakeTrack`: умовне продовження за тупик. (У C++ кінцева точка
/// віртуального треку будується від нуля, але вживаються лише орти й довжина.)
fn fake_track(cur: &Track, dir: Dir) -> Track {
    let mut t = Track::default();
    match dir {
        Dir::Fwd => {
            t.begin_point = cur.end_point;
            t.end_point = cur.end_point + cur.orth * cur.len;
        }
        Dir::Bwd => {
            t.begin_point = cur.begin_point - cur.orth * cur.len;
            t.end_point = cur.begin_point;
        }
    }
    t.orth = cur.orth;
    t.trav = cur.trav;
    t.up = cur.up;
    t.len = cur.len;
    t
}

/// `createReversedTrack`
fn reversed_track(track: &Track) -> Track {
    Track {
        begin_point: track.end_point,
        end_point: track.begin_point,
        orth: -track.orth,
        trav: -track.trav,
        up: track.up,
        len: track.len,
        ..Track::default()
    }
}

/// `calc_curvature`: кривизна між двома сусідніми треками (1/R)
fn calc_curvature(t0: &Track, t1: &Track) -> f64 {
    let (a0, b0) = (t0.orth.x, t0.orth.y);
    let (a1, b1) = (t1.orth.x, t1.orth.y);
    let det = a0 * b1 - a1 * b0;
    if det.abs() < 1e-5 {
        return 0.0;
    }
    let s0: Vec3 = -t0.orth * (0.5 * t0.len);
    let d0 = a0 * s0.x + b0 * s0.y;
    let s1: Vec3 = t1.orth * (0.5 * t1.len);
    let d1 = a1 * s1.x + b1 * s1.y;
    let xc = (b0 * d1 - b1 * d0) / det;
    let yc = (a0 * d1 - a1 * d0) / det;
    1.0 / (xc * xc + yc * yc).sqrt()
}

/// `load_stations`: рядки `ім'я<TAB>x<TAB>y<TAB>z`; хибні рядки пропускаються
/// (у C++ вони б вийшли за межі масиву токенів)
fn parse_stations(text: &str) -> Vec<Station> {
    text.lines()
        .filter_map(|line| {
            let t: Vec<&str> = line.trim_end_matches('\r').split('\t').collect();
            if t.len() < 4 {
                return None;
            }
            let v: Vec<f64> = t[1..4].iter().map(|s| s.trim().parse().unwrap_or(0.0)).collect();
            Some(Station { name: t[0].to_owned(), pos: Vec3::new(v[0], v[1], v[2]) })
        })
        .collect()
}

/// Хук для `Train::path_hook`: оновлює координату вагона й повертає точку
/// профілю. Топологія спільна зі складами й кроком топології, тому
/// `Rc<RefCell<..>>`.
pub fn path_hook(topo: std::rc::Rc<std::cell::RefCell<Topology>>) -> Box<dyn FnMut(usize, f64) -> Option<ProfilePoint>> {
    Box::new(move |model_idx, path_coord| topo.borrow_mut().set_path_coord(model_idx, path_coord))
}
