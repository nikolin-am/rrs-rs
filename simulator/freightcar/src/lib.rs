//! Вантажний вагон. Порт `addons/freightcar` (RRS).
//!
//! Обладнання вагона: автозчепи з розчепними важелями, гальмівна магістраль
//! з кінцевими кранами й рукавами (з лініями ЕПТ), повітророзподільник,
//! запасний резервуар, авторежим, гальмівна важільна передача і башмаки.
//!
//! Відмінності від C++:
//! - зчепи й рукава лежать у `DeviceRegistry` (їх зв'язують Joint-и), решта
//!   пристроїв — поля вагона; реєстр передається в хуки `Vehicle`;
//! - модулі вантажаться не з динамічних бібліотек, а з `ModuleFactories`
//!   (потім — WASM); ті самі імена модулів у конфігу;
//! - `vc_inputs` замінено структурою `FreightCarControls` і `set_control(id, v)`;
//! - `prev/next_vehicle` — прапорці `has_prev_vehicle` / `has_next_vehicle`;
//! - реєстратор (`isRegistratorOn`) пише `debug_msg` повітророзподільника у
//!   `../graphs/freightcar_<model_idx>_<мітка>.txt` (каталог — `Registrator::set_output_dir`).
//!
//! Відомі розбіжності й нюанси:
//! - `Order` з XML перевиділяє стан пристрою (`DeviceBase::load_configuration`),
//!   тому рукав і ВР483 у `load_config` самі гарантують потрібну кількість змінних
//!   (6 кутів і 3 камери), навіть якщо в конфізі `Order` немає;
//! - склад слід збирати вже зчепленим: з'єднання рукавів і зчепів мають стартувати
//!   з `set_connected(true)` (`initConnectionState` у конфігу з'єднань). Інакше рукава
//!   спершу вважаються розірваними й випускають ГМ в атмосферу, поки самі
//!   повертаються до з'єднання;
//! - порядок кроку: спочатку пристрої вагонів (виставляють вихідні сигнали),
//!   потім з'єднання (читають їх). Перший крок з нульовими виходами дає
//!   `REF_STATE` 0+0, що вважається згодою на з'єднання (поведінка C++);
//! - `has_prev_vehicle` / `has_next_vehicle` виставляє Train; вони лише вирішують,
//!   де стоять сигнальні диски «Хвіст вантажного поїзда» при ініціалізації;
//! - рукава й кінцеві крани між вагонами визначаються як «пов'язані» за станом
//!   `is_linked` рукава, який виставляє `Joint::set_link`, тому з'єднання потрібно
//!   прив'язати до `init_brake_devices`.

use std::collections::HashMap;
use std::path::Path;
use std::rc::Rc;

use cfg_reader::{ConfigLoader, ConfigReader};
use common_headers::datetime::SimulatorTime;
use common_headers::sound_signal::SoundState;
use device::airdistributor::AirDistributor;
use device::registrator::Registrator;
use device::brake_auto_mode::BrakeAutoMode;
use device::brake_shoes::BrakeShoes;
use device::coupling::Coupling;
use device::coupling_operating_rod::OperatingRod;
use device::electro_airdistributor::ElectroAirDistributor;
use device::pneumo_anglecock::PneumoAngleCock;
use device::pneumo_hose::PneumoHose;
use device::trigger_control::TriggerControl;
use device::{brake_mech::BrakeMech, reservoir::Reservoir, ConfigDirs, Device, DeviceId, DeviceRegistry};
use physics::Physics;
use vehicle::{Vehicle, VehicleBase};
use vr483::AirDist483;

//------------------------------------------------------------------------------
// Сигнали для анімації та звуку (freightcar-signals.h)
//------------------------------------------------------------------------------
pub mod signals {
    /// Початок масиву сигналів колісних пар (1..=8)
    pub const WHEEL_1: usize = 1;
    pub const IS_BRAKE_SHOES: usize = 9;
    pub const DISK_END_OF_TRAIN_FWD: usize = 10;
    pub const DISK_END_OF_TRAIN_BWD: usize = 11;
    pub const HOSE_BP_FWD_ANGLE_SIDE: usize = 12;
    pub const HOSE_BP_FWD_ANGLE_DOWN: usize = 13;
    pub const HOSE_BP_FWD_ANGLE_HEAD_UP: usize = 14;
    pub const ANGLECOCK_BP_FWD_STATE: usize = 15;
    pub const HOSE_BP_BWD_ANGLE_SIDE: usize = 16;
    pub const HOSE_BP_BWD_ANGLE_DOWN: usize = 17;
    pub const HOSE_BP_BWD_ANGLE_HEAD_UP: usize = 18;
    pub const ANGLECOCK_BP_BWD_STATE: usize = 19;
    /// Перестук у русі, за діапазонами швидкості
    pub const SOUND_4_10: usize = 20;
    pub const SOUND_10_20: usize = 21;
    pub const SOUND_20_30: usize = 22;
    pub const SOUND_30_40: usize = 23;
    pub const SOUND_40_50: usize = 24;
    pub const SOUND_50_60: usize = 25;
    pub const SOUND_60_70: usize = 26;
    pub const SOUND_70_80: usize = 27;
    pub const SIGNALS_NUM_TOTAL: usize = 28;
}

/// Ідентифікатори органів керування (freightcar-controls.h)
pub mod controls {
    pub const CTRL_DISK_END_OF_TRAIN_FWD: u32 = 100;
    pub const CTRL_DISK_END_OF_TRAIN_BWD: u32 = 101;
    pub const CTRL_OPER_ROD_FWD: u32 = 102;
    pub const CTRL_OPER_ROD_BWD: u32 = 103;
    /// Фіксація в розчепленому положенні
    pub const CTRL_OPER_ROD_FIX_FWD: u32 = 104;
    pub const CTRL_OPER_ROD_FIX_BWD: u32 = 105;
    pub const CTRL_ANGLECOCK_BP_FWD: u32 = 106;
    pub const CTRL_ANGLECOCK_BP_BWD: u32 = 107;
    /// 0 — закріпити, 1 — нейтраль, 2 — з'єднати
    pub const CTRL_HOSE_BP_FWD: u32 = 108;
    pub const CTRL_HOSE_BP_BWD: u32 = 109;
    pub const CTRL_BRAKE_SHOES: u32 = 110;
}

/// Спільні (у вагона немає кабін) органи керування — замість `vc_inputs`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FreightCarControls {
    pub disk_end_of_train_fwd: bool,
    pub disk_end_of_train_bwd: bool,
    pub oper_rod_fwd: f32,
    pub oper_rod_bwd: f32,
    pub oper_rod_fix_fwd: bool,
    pub oper_rod_fix_bwd: bool,
    pub anglecock_bp_fwd: bool,
    pub anglecock_bp_bwd: bool,
    pub hose_bp_fwd: f32,
    pub hose_bp_bwd: f32,
    pub brake_shoes: bool,
}

impl Default for FreightCarControls {
    fn default() -> Self {
        // Штатне положення розчепного важеля — 1.0 (зчеплення)
        Self {
            disk_end_of_train_fwd: false,
            disk_end_of_train_bwd: false,
            oper_rod_fwd: 1.0,
            oper_rod_bwd: 1.0,
            oper_rod_fix_fwd: false,
            oper_rod_fix_bwd: false,
            anglecock_bp_fwd: false,
            anglecock_bp_bwd: false,
            hose_bp_fwd: 1.0,
            hose_bp_bwd: 1.0,
            brake_shoes: false,
        }
    }
}

impl FreightCarControls {
    /// Задати орган керування за його ідентифікатором (як у `vc_inputs`)
    pub fn set(&mut self, id: u32, value: f32) {
        use controls::*;
        let on = value > 0.5;
        match id {
            CTRL_DISK_END_OF_TRAIN_FWD => self.disk_end_of_train_fwd = on,
            CTRL_DISK_END_OF_TRAIN_BWD => self.disk_end_of_train_bwd = on,
            CTRL_OPER_ROD_FWD => self.oper_rod_fwd = value,
            CTRL_OPER_ROD_BWD => self.oper_rod_bwd = value,
            CTRL_OPER_ROD_FIX_FWD => self.oper_rod_fix_fwd = on,
            CTRL_OPER_ROD_FIX_BWD => self.oper_rod_fix_bwd = on,
            CTRL_ANGLECOCK_BP_FWD => self.anglecock_bp_fwd = on,
            CTRL_ANGLECOCK_BP_BWD => self.anglecock_bp_bwd = on,
            CTRL_HOSE_BP_FWD => self.hose_bp_fwd = value,
            CTRL_HOSE_BP_BWD => self.hose_bp_bwd = value,
            CTRL_BRAKE_SHOES => self.brake_shoes = on,
            _ => {}
        }
    }
}

//------------------------------------------------------------------------------
// Модулі (замість LOAD_MODULE)
//------------------------------------------------------------------------------
type Factory<T> = fn() -> T;

/// Таблиці конструкторів за іменем модуля з конфігу вагона
pub struct ModuleFactories {
    pub air_dist: HashMap<String, Factory<Box<dyn AirDistributor>>>,
    pub electro_air_dist: HashMap<String, Factory<Box<dyn ElectroAirDistributor>>>,
    pub automode: HashMap<String, Factory<Box<dyn BrakeAutoMode>>>,
    pub coupling: HashMap<String, Factory<Coupling>>,
    pub hose: HashMap<String, Factory<PneumoHose>>,
}

impl Default for ModuleFactories {
    /// Модулі, що є в RRS «з коробки»
    fn default() -> Self {
        let mut m = Self {
            air_dist: HashMap::new(),
            electro_air_dist: HashMap::new(),
            automode: HashMap::new(),
            coupling: HashMap::new(),
            hose: HashMap::new(),
        };
        m.air_dist.insert("vr483".into(), || Box::new(AirDist483::new()));
        m.coupling.insert("sa3".into(), Coupling::sa3);
        m.coupling.insert("coupling".into(), || Coupling::new(device::coupling::CouplingKind::Standard));
        m.hose.insert("pneumo-hose-epb".into(), PneumoHose::new_epb);
        m
    }
}

/// Усе, що вагонові потрібно зовні для створення пристроїв
pub struct FreightCarEnv {
    pub dirs: ConfigDirs,
    pub loader: Rc<dyn ConfigLoader>,
    pub modules: ModuleFactories,
}

//------------------------------------------------------------------------------
// Вагон
//------------------------------------------------------------------------------
pub struct FreightCar {
    base: VehicleBase,
    env: FreightCarEnv,
    pub controls: FreightCarControls,

    disk_end_of_train_fwd: TriggerControl,
    disk_end_of_train_bwd: TriggerControl,

    coupling_module_name: String,
    coupling_config_name: String,
    coupling_fwd: Option<DeviceId>,
    coupling_bwd: Option<DeviceId>,
    oper_rod_fwd: OperatingRod,
    oper_rod_bwd: OperatingRod,

    brakepipe: Reservoir,
    bp_leak: f64,
    air_dist: Box<dyn AirDistributor>,
    air_dist_module: String,
    air_dist_config: String,
    electro_air_dist: Option<Box<dyn ElectroAirDistributor>>,
    electro_air_dist_module: String,
    electro_air_dist_config: String,
    supply_reservoir: Reservoir,
    sr_volume: f64,
    sr_leak: f64,
    anglecock_bp_fwd: PneumoAngleCock,
    anglecock_bp_bwd: PneumoAngleCock,
    anglecock_bp_config: String,
    hose_bp_fwd: Option<DeviceId>,
    hose_bp_bwd: Option<DeviceId>,
    hose_bp_module: String,
    hose_bp_config: String,
    automode: Option<Box<dyn BrakeAutoMode>>,
    automode_module: String,
    automode_config: String,
    brake_mech: BrakeMech,
    brake_mech_config: String,
    is_registrator_on: bool,
    registrator: Option<Registrator>,

    brake_shoes: Vec<BrakeShoes>,
    brake_shoes_set: TriggerControl,
    shoes_force: f64,
}

impl FreightCar {
    fn init_registrator(&mut self) {
        let mut reg = Registrator::default();
        reg.set_file_name(&format!("freightcar_{}", self.base.model_idx));
        reg.set_replace_dot_by_comma(true);
        reg.init();
        if self.air_dist_module == "vr483" {
            reg.print(REGISTRATOR_VR483_HEADER, 0.0);
        }
        self.registrator = Some(reg);
    }

    pub fn new(env: FreightCarEnv) -> Self {
        let mut base = VehicleBase::new();
        base.analog_signal = vec![0.0; signals::SIGNALS_NUM_TOTAL];
        Self {
            base,
            env,
            controls: FreightCarControls::default(),
            disk_end_of_train_fwd: TriggerControl::new(),
            disk_end_of_train_bwd: TriggerControl::new(),
            coupling_module_name: "sa3".into(),
            coupling_config_name: "sa3".into(),
            coupling_fwd: None,
            coupling_bwd: None,
            oper_rod_fwd: OperatingRod::new(),
            oper_rod_bwd: OperatingRod::new(),
            brakepipe: Reservoir::new(0.01),
            bp_leak: 0.0,
            air_dist: Box::new(AirDist483::new()),
            air_dist_module: "vr483".into(),
            air_dist_config: "vr483".into(),
            electro_air_dist: None,
            electro_air_dist_module: String::new(),
            electro_air_dist_config: String::new(),
            supply_reservoir: Reservoir::new(0.078),
            sr_volume: 0.078,
            sr_leak: 0.0,
            anglecock_bp_fwd: PneumoAngleCock::new(),
            anglecock_bp_bwd: PneumoAngleCock::new(),
            anglecock_bp_config: "pneumo-anglecock-BP".into(),
            hose_bp_fwd: None,
            hose_bp_bwd: None,
            hose_bp_module: String::new(),
            hose_bp_config: "pneumo-hose-BP".into(),
            automode: None,
            automode_module: String::new(),
            automode_config: String::new(),
            brake_mech: BrakeMech::new(4),
            brake_mech_config: "carbrakes-mech-composite".into(),
            is_registrator_on: false,
            registrator: None,
            brake_shoes: Vec::new(),
            brake_shoes_set: TriggerControl::new(),
            shoes_force: 0.0,
        }
    }

    /// Орган керування за ідентифікатором (замість запису в `vc_inputs`)
    pub fn set_control(&mut self, id: u32, value: f32) {
        self.controls.set(id, value);
    }

    pub fn brake_cylinder_pressure(&self) -> f64 {
        self.brake_mech.bc_pressure()
    }

    pub fn brakepipe_pressure(&self) -> f64 {
        self.brakepipe.pressure()
    }

    pub fn supply_reservoir_pressure(&self) -> f64 {
        self.supply_reservoir.pressure()
    }

    pub fn shoes_force(&self) -> f64 {
        self.shoes_force
    }

    pub fn coupling_ids(&self) -> Option<(DeviceId, DeviceId)> {
        Some((self.coupling_fwd?, self.coupling_bwd?))
    }

    pub fn hose_ids(&self) -> Option<(DeviceId, DeviceId)> {
        Some((self.hose_bp_fwd?, self.hose_bp_bwd?))
    }

    pub fn anglecock_fwd(&self) -> &PneumoAngleCock {
        &self.anglecock_bp_fwd
    }

    pub fn anglecock_bwd(&self) -> &PneumoAngleCock {
        &self.anglecock_bp_bwd
    }

    pub fn is_disk_fwd(&self) -> bool {
        self.disk_end_of_train_fwd.get_state()
    }

    pub fn is_disk_bwd(&self) -> bool {
        self.disk_end_of_train_bwd.get_state()
    }

    // ---------- допоміжне ----------

    fn read_cfg(&self, dev: &mut dyn Device, name: &str) -> bool {
        dev.read_config_with(name, None, &self.env.dirs, self.env.loader.as_ref())
    }

    fn init_couplings(&mut self, devs: &mut DeviceRegistry) {
        let make = |env: &FreightCarEnv, name: &str| -> Coupling {
            match env.modules.coupling.get(name) {
                Some(f) => f(),
                None => {
                    journal::error(&format!("Coupling module '{name}' is unknown, using sa3"));
                    Coupling::sa3()
                }
            }
        };

        let mut fwd = make(&self.env, &self.coupling_module_name);
        self.read_cfg(&mut fwd, &self.coupling_config_name.clone());
        let id = devs.insert(Box::new(fwd));
        self.coupling_fwd = Some(id);
        self.base.add_fwd_connector(id);

        let mut bwd = make(&self.env, &self.coupling_module_name);
        self.read_cfg(&mut bwd, &self.coupling_config_name.clone());
        let id = devs.insert(Box::new(bwd));
        self.coupling_bwd = Some(id);
        self.base.add_bwd_connector(id);

        for rod in [&mut self.oper_rod_fwd, &mut self.oper_rod_bwd] {
            rod.read_config_with("coupling-operating-rod", None, &self.env.dirs, self.env.loader.as_ref());
        }
    }

    fn init_brakes_equipment(&mut self, devs: &mut DeviceRegistry) {
        // Гальмівна магістраль: об'єм труби довжиною з вагон, діаметр 34.3 мм
        let volume_bp = self.base.length * 0.0343 * 0.0343 * Physics::PI / 4.0;
        self.brakepipe = Reservoir::new(volume_bp);
        self.brakepipe.set_leak_coeff(self.bp_leak);

        // Повітророзподільник
        let mut air_dist = match self.env.modules.air_dist.get(&self.air_dist_module) {
            Some(f) => f(),
            None => {
                journal::error(&format!("AirDist module '{}' is unknown, using vr483", self.air_dist_module));
                Box::new(AirDist483::new())
            }
        };
        self.read_cfg(air_dist.as_mut(), &self.air_dist_config.clone());
        self.air_dist = air_dist;

        // Електроповітророзподільник (необов'язковий)
        self.electro_air_dist = self.env.modules.electro_air_dist.get(&self.electro_air_dist_module).map(|f| {
            let mut d = f();
            self.read_cfg(d.as_mut(), &self.electro_air_dist_config);
            d
        });

        // Запасний резервуар
        self.supply_reservoir = Reservoir::new(self.sr_volume);
        self.supply_reservoir.set_leak_coeff(self.sr_leak);

        // Авторежим (необов'язковий)
        self.automode = self.env.modules.automode.get(&self.automode_module).map(|f| {
            let mut d = f();
            self.read_cfg(d.as_mut(), &self.automode_config);
            d
        });

        // Гальмівна важільна передача
        let rk0 = self.base.rk.first().copied().unwrap_or(0.475);
        self.brake_mech = BrakeMech::new(self.base.num_axis);
        self.brake_mech.set_eff_fric_radius(rk0);
        self.brake_mech.set_wheel_radius(rk0);
        let mech_cfg = self.brake_mech_config.clone();
        self.read_cfg_concrete_mech(&mech_cfg);

        // Кінцеві крани
        for cock in [&mut self.anglecock_bp_fwd, &mut self.anglecock_bp_bwd] {
            *cock = PneumoAngleCock::new();
            cock.read_config_with(&self.anglecock_bp_config, None, &self.env.dirs, self.env.loader.as_ref());
            cock.set_pipe_volume(volume_bp);
        }

        // Рукави гальмівної магістралі
        for fwd in [true, false] {
            let mut hose = match self.env.modules.hose.get(&self.hose_bp_module) {
                Some(f) => f(),
                None => PneumoHose::new_epb(),
            };
            hose.set_custom_config_dir(&self.base.config_dir);
            hose.read_config_with(&self.hose_bp_config, None, &self.env.dirs, self.env.loader.as_ref());
            let id = devs.insert(Box::new(hose));
            if fwd {
                self.hose_bp_fwd = Some(id);
                self.base.add_fwd_connector(id);
            } else {
                self.hose_bp_bwd = Some(id);
                self.base.add_bwd_connector(id);
            }
        }
    }

    fn read_cfg_concrete_mech(&mut self, name: &str) {
        self.brake_mech.read_config_with(name, None, &self.env.dirs, self.env.loader.as_ref());
    }

    fn hose_mut(devs: &mut DeviceRegistry, id: Option<DeviceId>) -> Option<&mut PneumoHose> {
        devs.get_as_mut::<PneumoHose>(id?)
    }

    fn hose_ref(devs: &DeviceRegistry, id: Option<DeviceId>) -> Option<&PneumoHose> {
        devs.get_as::<PneumoHose>(id?)
    }

    // ---------- керування ----------

    fn step_controls(&mut self, devs: &mut DeviceRegistry) {
        let c = self.controls;

        for (trig, on) in [
            (&mut self.disk_end_of_train_fwd, c.disk_end_of_train_fwd),
            (&mut self.disk_end_of_train_bwd, c.disk_end_of_train_bwd),
        ] {
            if on { trig.set() } else { trig.reset() };
        }

        // Розчепні важелі
        self.oper_rod_fwd.set_external_state(if c.oper_rod_fix_fwd { -1.0 } else { f64::from(c.oper_rod_fwd) });
        self.oper_rod_bwd.set_external_state(if c.oper_rod_fix_bwd { -1.0 } else { f64::from(c.oper_rod_bwd) });

        // Кінцеві крани
        if c.anglecock_bp_fwd { self.anglecock_bp_fwd.open() } else { self.anglecock_bp_fwd.close() }
        if c.anglecock_bp_bwd { self.anglecock_bp_bwd.open() } else { self.anglecock_bp_bwd.close() }

        // Рукава
        if let Some(h) = Self::hose_mut(devs, self.hose_bp_fwd) {
            h.set_external_state(c.hose_bp_fwd.round() as i32);
        }
        if let Some(h) = Self::hose_mut(devs, self.hose_bp_bwd) {
            h.set_external_state(c.hose_bp_bwd.round() as i32);
        }

        // Башмаки
        if c.brake_shoes { self.brake_shoes_set.set() } else { self.brake_shoes_set.reset() };
    }

    fn pre_step_couplings(&self, devs: &mut DeviceRegistry) {
        let b = &self.base;
        let dir = f64::from(b.dir);
        if let Some(c) = self.coupling_fwd.and_then(|id| devs.get_as_mut::<Coupling>(id)) {
            c.set_coord(b.train_coord + dir * b.length / 2.0);
            c.set_velocity(dir * b.velocity);
        }
        if let Some(c) = self.coupling_bwd.and_then(|id| devs.get_as_mut::<Coupling>(id)) {
            c.set_coord(b.train_coord - dir * b.length / 2.0);
            c.set_velocity(dir * b.velocity);
        }
    }

    fn pre_step_hoses(&self, devs: &mut DeviceRegistry) {
        let p = self.base.profile_point;
        if let Some(h) = Self::hose_mut(devs, self.hose_bp_fwd) {
            h.set_vehicle_position(p.position, p.right, p.orth, p.up);
        }
        if let Some(h) = Self::hose_mut(devs, self.hose_bp_bwd) {
            h.set_vehicle_position(p.position, -p.right, -p.orth, p.up);
        }
    }

    fn step_couplings(&mut self, t: f64, dt: f64, devs: &mut DeviceRegistry) {
        let mut forces = [0.0; 2];
        for (i, (id, rod)) in [
            (self.coupling_fwd, &mut self.oper_rod_fwd),
            (self.coupling_bwd, &mut self.oper_rod_bwd),
        ]
        .into_iter()
        .enumerate()
        {
            let Some(c) = id.and_then(|id| devs.get_as_mut::<Coupling>(id)) else { continue };
            rod.set_coupling_force(c.current_force());
            rod.step(t, dt);
            c.set_coupling_operating_state(rod.operating_state());
            c.step(t, dt);
            forces[i] = c.current_force();
        }
        self.base.f_fwd += forces[0];
        self.base.f_bwd += forces[1];
    }

    fn step_brakes_equipment(&mut self, t: f64, dt: f64, devs: &mut DeviceRegistry) {
        // Тиск ГЦ, який бачить розподільник: від авторежиму або від ГЦ напряму
        let mut bp_flow = self.air_dist.bp_flow();

        let hose_flow = |devs: &DeviceRegistry, id| Self::hose_ref(devs, id).map_or(0.0, PneumoHose::flow);
        self.anglecock_bp_fwd.set_hose_flow(hose_flow(devs, self.hose_bp_fwd));
        bp_flow += self.anglecock_bp_fwd.flow_to_pipe();
        self.anglecock_bp_bwd.set_hose_flow(hose_flow(devs, self.hose_bp_bwd));
        bp_flow += self.anglecock_bp_bwd.flow_to_pipe();

        self.brakepipe.set_flow(bp_flow);
        self.brakepipe.step(t, dt);

        // Підключення розподільника до ГЦ або до авторежиму
        let bc_ad_pressure = match &self.automode {
            Some(a) => a.air_dist_bc_pressure(),
            None => self.brake_mech.bc_pressure(),
        };

        // Повітророзподільник
        self.air_dist.set_bp_pressure(self.brakepipe.pressure());
        let (ad_bc_flow, ad_sr_flow);
        if let Some(e) = &self.electro_air_dist {
            self.air_dist.set_bc_pressure(e.airdist_bc_pressure());
            self.air_dist.set_sr_pressure(e.airdist_sr_pressure());
            ad_bc_flow = e.bc_flow();
            ad_sr_flow = e.sr_flow();
        } else {
            self.air_dist.set_bc_pressure(bc_ad_pressure);
            self.air_dist.set_sr_pressure(self.supply_reservoir.pressure());
            ad_bc_flow = self.air_dist.bc_flow();
            ad_sr_flow = self.air_dist.sr_flow();
        }
        self.air_dist.step(t, dt);

        // Електроповітророзподільник
        if let Some(e) = &mut self.electro_air_dist {
            e.set_airdist_bc_flow(self.air_dist.bc_flow());
            e.set_airdist_sr_flow(self.air_dist.sr_flow());
            e.set_bc_pressure(bc_ad_pressure);
            e.set_sr_pressure(self.supply_reservoir.pressure());
            e.step(t, dt);
        }

        // Запасний резервуар
        self.supply_reservoir.set_flow(ad_sr_flow);
        self.supply_reservoir.step(t, dt);

        // Авторежим
        let mut bc_flow = ad_bc_flow;
        if let Some(a) = &mut self.automode {
            a.set_air_dist_bc_flow(ad_bc_flow);
            a.set_bc_pressure(self.brake_mech.bc_pressure());
            a.set_payload_coeff(self.base.payload_coeff);
            a.step(t, dt);
            bc_flow = a.bc_flow();
        }

        // Гальмівна важільна передача і башмаки
        self.brake_mech.set_bc_flow(bc_flow);
        self.brake_mech.step(t, dt);

        self.shoes_force = 0.0;
        let axis_load = self.base.full_mass * Physics::G / self.base.num_axis as f64;
        let wheel_radius = self.base.wheel_diameter.first().copied().unwrap_or(0.95) / 2.0;
        let shoes_on = self.brake_shoes_set.get_state();
        for i in 0..self.base.num_axis {
            self.brake_mech.set_angular_velocity(i, self.base.wheel_omega[i]);
            if let Some(bs) = self.brake_shoes.get_mut(i) {
                bs.set_axis_load(axis_load);
                bs.set_state(shoes_on);
                bs.step(t, dt);
                self.shoes_force += bs.force();
                self.base.q_r[i + 1] = self.brake_mech.brake_torque(i) + bs.force() * wheel_radius;
            } else {
                self.base.q_r[i + 1] = self.brake_mech.brake_torque(i);
            }
        }
        self.brake_shoes_set.step(&Default::default());

        // Кінцеві крани
        let p_bp = self.brakepipe.pressure();
        self.anglecock_bp_fwd.set_pipe_pressure(p_bp);
        self.anglecock_bp_fwd.step(t, dt);
        self.anglecock_bp_bwd.set_pipe_pressure(p_bp);
        self.anglecock_bp_bwd.step(t, dt);

        // Рукава
        for (id, cock) in [(self.hose_bp_fwd, &self.anglecock_bp_fwd), (self.hose_bp_bwd, &self.anglecock_bp_bwd)] {
            if let Some(h) = Self::hose_mut(devs, id) {
                h.set_pressure(cock.pressure_to_hose());
                h.set_flow_coeff(cock.flow_coeff());
                h.step(t, dt);
            }
        }
    }

    /// Лінії ЕПТ через вагон: робоча (0) і контрольна (1)
    fn step_epb(&mut self, devs: &mut DeviceRegistry) {
        let Some(e) = &mut self.electro_air_dist else { return };
        let (Some(f), Some(b)) = (self.hose_bp_fwd, self.hose_bp_bwd) else { return };

        // Знімок ліній з обох рукавів
        let snap = |devs: &DeviceRegistry, id: DeviceId| -> Option<[(f64, f64, f64); 2]> {
            let h = devs.get_as::<PneumoHose>(id)?;
            Some([
                (h.voltage(0), h.frequency(0), h.current(0)),
                (h.voltage(1), h.frequency(1), h.current(1)),
            ])
        };
        let (Some(sf), Some(sb)) = (snap(devs, f), snap(devs, b)) else { return };

        e.set_voltage(0, sf[0].0 + sb[0].0);
        e.set_frequency(0, sf[0].1 + sb[0].1);
        let evr_current = e.current(0);

        // Те, що приходить з одного рукава, віддається в інший
        if let Some(h) = devs.get_as_mut::<PneumoHose>(f) {
            h.set_voltage(0, sb[0].0);
            h.set_frequency(0, sb[0].1);
            h.set_current(0, sb[0].2 + evr_current);
            h.set_voltage(1, sb[1].0);
            h.set_frequency(1, sb[1].1);
            h.set_current(1, sb[1].2);
        }
        if let Some(h) = devs.get_as_mut::<PneumoHose>(b) {
            h.set_voltage(0, sf[0].0);
            h.set_frequency(0, sf[0].1);
            h.set_current(0, sf[0].2 + evr_current);
            h.set_voltage(1, sf[1].0);
            h.set_frequency(1, sf[1].1);
            h.set_current(1, sf[1].2);
        }
    }

    fn signals_output(&mut self, devs: &DeviceRegistry) {
        use signals::*;
        let b = &mut self.base;
        for (i, angle) in b.wheel_rotation_angle.iter().enumerate() {
            if let Some(s) = b.analog_signal.get_mut(WHEEL_1 + i) {
                *s = (angle / 2.0 / Physics::PI) as f32;
            }
        }
        let s = &mut b.analog_signal;
        s[IS_BRAKE_SHOES] = f32::from(u8::from(self.brake_shoes_set.get_state()));
        s[DISK_END_OF_TRAIN_FWD] = f32::from(u8::from(self.disk_end_of_train_fwd.get_state()));
        s[DISK_END_OF_TRAIN_BWD] = f32::from(u8::from(self.disk_end_of_train_bwd.get_state()));

        if let Some(h) = Self::hose_ref(devs, self.hose_bp_fwd) {
            s[HOSE_BP_FWD_ANGLE_SIDE] = (h.side_angle() + 1.0) as f32;
            s[HOSE_BP_FWD_ANGLE_DOWN] = (h.down_angle() + 1.0) as f32;
            s[HOSE_BP_FWD_ANGLE_HEAD_UP] = (h.head_up_angle() + 1.0) as f32;
        }
        s[ANGLECOCK_BP_FWD_STATE] = self.anglecock_bp_fwd.handle_position() as f32;
        if let Some(h) = Self::hose_ref(devs, self.hose_bp_bwd) {
            s[HOSE_BP_BWD_ANGLE_SIDE] = (h.side_angle() + 1.0) as f32;
            s[HOSE_BP_BWD_ANGLE_DOWN] = (h.down_angle() + 1.0) as f32;
            s[HOSE_BP_BWD_ANGLE_HEAD_UP] = (h.head_up_angle() + 1.0) as f32;
        }
        s[ANGLECOCK_BP_BWD_STATE] = self.anglecock_bp_bwd.handle_position() as f32;
    }

    fn sounds_output(&mut self) {
        use signals::*;
        let v_kmh = self.base.velocity.abs() * Physics::KMH;
        let s = &mut self.base.analog_signal;
        // Перестук 4–10 км/год: тон росте зі швидкістю
        let low = v_kmh > 1.0 && v_kmh <= 10.0;
        s[SOUND_4_10] = SoundState::encode(i8::from(low), 0.999, (v_kmh / 4.0) as f32);
        let bands = [
            (SOUND_10_20, 10.0, 20.0),
            (SOUND_20_30, 20.0, 30.0),
            (SOUND_30_40, 30.0, 40.0),
            (SOUND_40_50, 40.0, 50.0),
            (SOUND_50_60, 50.0, 60.0),
            (SOUND_60_70, 60.0, 70.0),
        ];
        for (idx, lo, hi) in bands {
            s[idx] = SoundState::create_sound_signal(v_kmh > lo && v_kmh <= hi);
        }
        s[SOUND_70_80] = SoundState::create_sound_signal(v_kmh > 70.0);
    }
}

impl Vehicle for FreightCar {
    fn base(&self) -> &VehicleBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut VehicleBase {
        &mut self.base
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader, _cfg_path: &Path) {
        const SEC: &str = "Vehicle";
        let s = |key: &str, field: &mut String| {
            if let Some(v) = cfg.get_string(SEC, key) {
                *field = v;
            }
        };
        if let Some(v) = cfg.get_double(SEC, "BrakepipeLeak") {
            self.bp_leak = v;
        }
        s("CouplingModule", &mut self.coupling_module_name);
        s("CouplingConfig", &mut self.coupling_config_name);
        s("AirDistModule", &mut self.air_dist_module);
        s("AirDistConfig", &mut self.air_dist_config);
        s("ElectroAirDistModule", &mut self.electro_air_dist_module);
        s("ElectroAirDistConfig", &mut self.electro_air_dist_config);
        if let Some(v) = cfg.get_double(SEC, "SupplyReservoirVolume") {
            self.sr_volume = v;
        }
        if let Some(v) = cfg.get_double(SEC, "SupplyReservoirLeak") {
            self.sr_leak = v;
        }
        s("BrakepipeAnglecockConfig", &mut self.anglecock_bp_config);
        s("BrakepipeHoseModule", &mut self.hose_bp_module);
        s("BrakepipeHoseConfig", &mut self.hose_bp_config);
        s("BrakeAutomodeModule", &mut self.automode_module);
        s("BrakeAutomodeConfig", &mut self.automode_config);
        s("BrakeMechConfig", &mut self.brake_mech_config);
        if let Some(v) = cfg.get_bool(SEC, "isRegistratorOn") {
            self.is_registrator_on = v;
        }
    }

    fn initialization(&mut self, devs: &mut DeviceRegistry) {
        self.base.analog_signal.resize(signals::SIGNALS_NUM_TOTAL, 0.0);
        self.init_couplings(devs);
        self.init_brakes_equipment(devs);
        if self.is_registrator_on {
            self.init_registrator();
        }
    }

    fn init_brake_devices(&mut self, _p0: f64, p_bp: f64, p_fl: f64, devs: &mut DeviceRegistry) {
        self.brakepipe.set_y(0, p_bp);
        self.air_dist.init(p_bp, p_fl);
        if let Some(e) = &mut self.electro_air_dist {
            e.init(p_bp, p_fl);
        }
        self.supply_reservoir.set_y(0, p_bp);
        self.anglecock_bp_fwd.set_pipe_pressure(p_bp);
        self.anglecock_bp_bwd.set_pipe_pressure(p_bp);
        for id in [self.hose_bp_fwd, self.hose_bp_bwd] {
            if let Some(h) = Self::hose_mut(devs, id) {
                h.set_pressure(p_bp);
            }
        }

        // Сигнальні диски «Хвіст вантажного поїзда» — на кінцях складу
        let (disk_f, disk_b) = (!self.base.has_prev_vehicle, !self.base.has_next_vehicle);
        self.disk_end_of_train_fwd.set_init_state(disk_f);
        self.disk_end_of_train_bwd.set_init_state(disk_b);
        self.controls.disk_end_of_train_fwd = disk_f;
        self.controls.disk_end_of_train_bwd = disk_b;

        // Рукава й крани: якщо є сусід (рукав пов'язаний із з'єднанням) — з'єднані й відкриті
        let ends = [
            (self.hose_bp_fwd, true),
            (self.hose_bp_bwd, false),
        ];
        for (id, is_fwd) in ends {
            let linked = Self::hose_ref(devs, id).is_some_and(PneumoHose::is_linked);
            let (cock, hose_cmd, cock_cmd) = if is_fwd {
                (&mut self.anglecock_bp_fwd, &mut self.controls.hose_bp_fwd, &mut self.controls.anglecock_bp_fwd)
            } else {
                (&mut self.anglecock_bp_bwd, &mut self.controls.hose_bp_bwd, &mut self.controls.anglecock_bp_bwd)
            };
            let hose = Self::hose_mut(devs, id);
            if linked {
                if let Some(h) = hose {
                    h.connect();
                }
                cock.open();
                *hose_cmd = 2.0;
                *cock_cmd = true;
            } else {
                if let Some(h) = hose {
                    h.fix();
                }
                cock.close();
                *hose_cmd = 0.0;
                *cock_cmd = false;
            }
        }

        // Гальмівні башмаки
        self.brake_shoes.clear();
        for _ in 0..self.base.num_axis {
            let mut bs = BrakeShoes::new();
            bs.read_config_with("brake-shoes", None, &self.env.dirs, self.env.loader.as_ref());
            self.brake_shoes.push(bs);
        }
        self.controls.brake_shoes = self.base.is_brake_shoes;
        if self.base.is_brake_shoes { self.brake_shoes_set.set() } else { self.brake_shoes_set.reset() };
    }

    fn process(&mut self, _t: &SimulatorTime, _dt: f64, devs: &mut DeviceRegistry) {
        self.step_controls(devs);
        let none = Default::default();
        self.disk_end_of_train_fwd.step(&none);
        self.disk_end_of_train_bwd.step(&none);
        self.signals_output(devs);
        self.sounds_output();
    }

    fn pre_step(&mut self, _t: f64, devs: &mut DeviceRegistry) {
        self.pre_step_couplings(devs);
        self.pre_step_hoses(devs);
    }

    fn step(&mut self, t: f64, dt: f64, devs: &mut DeviceRegistry) {
        self.step_couplings(t, dt, devs);
        self.step_brakes_equipment(t, dt, devs);
        self.step_epb(devs);
        if let Some(reg) = self.registrator.as_mut() {
            reg.print(&self.air_dist.debug_msg(), dt);
        }
    }
}

/// Заголовок таблиці реєстратора для ВР483
const REGISTRATOR_VR483_HEADER: &str = "  time  ; pBP   ; pBC   ; pSR   ; pRK   ; pZK   ; pKDR  ; pBCref; BPsr   ; MKzk km; MKzk pl; ZKrk gp; ZKrk pd; MKrk pd; ZKkdr  ; ZKkdr d; MKkdr d; KDRbc  ; KDRatm ; KDRatmd; SRbc f ; SRbc s ; BCatm  ; poz d ; poz gp; poz up";

#[cfg(test)]
mod tests;
