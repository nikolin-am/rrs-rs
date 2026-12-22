//! `Train::init` / `loadTrain`: збірка складу з конфіга `cfg/trains/<name>.xml`.
//!
//! Формат (як у RRS):
//! ```xml
//! <Config>
//!   <Common><ChargingPressure/><InitMainResPressure/><NoAir/></Common>
//!   <Vehicle>
//!     <ModuleConfig/> <ModuleConfigDir/>  <!-- конфіг вагона -->
//!     <Module/> <ModuleDir/>              <!-- запасний варіант модуля -->
//!     <Count/> <IsOrientationForward/> <PayloadCoeff/> <IsBrakeShoes/>
//!   </Vehicle>
//!   ...
//! </Config>
//! ```
//!
//! Відмінності від C++: модулі вагонів беруться з `VehicleFactories` за
//! іменем модуля (`Module`) замість `LOAD_MODULE` з динамічної бібліотеки;
//! каталог модуля (`ModuleDir`) зберігається у вагоні, але для пошуку не
//! використовується. Пошук імені модуля, як і в C++: спершу `Vehicle/Module`
//! у конфігу вагона, потім `Module` у секції складу.

use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;

use device::DeviceRegistry;
use vehicle::Vehicle;

use crate::{InitData, Train, TrainEnv};

pub type VehicleCtor = Box<dyn Fn() -> Box<dyn Vehicle>>;

/// Модулі вагонів за іменем (замість динамічних бібліотек)
#[derive(Default)]
pub struct VehicleFactories(HashMap<String, VehicleCtor>);

impl VehicleFactories {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register(&mut self, module: &str, ctor: impl Fn() -> Box<dyn Vehicle> + 'static) {
        self.0.insert(module.to_owned(), Box::new(ctor));
    }

    pub fn create(&self, module: &str) -> Option<Box<dyn Vehicle>> {
        self.0.get(module).map(|c| c())
    }
}

impl Train {
    /// `Train::init(init_data, model_vehicles_count)`: завантажити склад
    /// `train_config` (без `.xml`).
    ///
    /// * `route_dir` — `init_data.route_dir_name`, записується вагонам;
    /// * `model_vehicles_count` — скільки вагонів у моделі вже є: нові
    ///   отримують наступні `model_idx` (`None` — не призначати).
    ///
    /// Параметри `Common` конфіга (тиск зарядки, тиск ГР, `NoAir`) беруться з
    /// файлу, решта початкових умов — з `init`.
    pub fn load(
        env: Rc<TrainEnv>,
        train_config: &str,
        route_dir: &str,
        init: &InitData,
        model_vehicles_count: Option<usize>,
        factories: &VehicleFactories,
        devs: &mut DeviceRegistry,
    ) -> Option<Train> {
        let cfg_path: PathBuf = env.trains_dir.join(format!("{train_config}.xml"));
        let Some(cfg) = env.loader.open(&cfg_path) else {
            journal::error(&format!("Train config {} is not loaded", cfg_path.display()));
            return None;
        };

        let mut init = *init;
        init.charging_pressure = cfg.get_double("Common", "ChargingPressure").unwrap_or(0.5);
        init.init_main_res_pressure = cfg.get_double("Common", "InitMainResPressure").unwrap_or(0.9);
        init.no_air = cfg.get_bool("Common", "NoAir").unwrap_or(false);

        let sections = cfg.sections("Vehicle");
        if sections.is_empty() {
            journal::error("Section [Vehicle] is not found");
            return None;
        }

        let mut next_model_idx = model_vehicles_count;
        let mut vehicles: Vec<Box<dyn Vehicle>> = Vec::new();
        'groups: for node in &sections {
            let Some(config_name) = node.get_string("Vehicle", "ModuleConfig") else {
                journal::error("Section ModuleConfig is not found");
                break;
            };
            let config_dir = node.get_string("Vehicle", "ModuleConfigDir").unwrap_or_else(|| config_name.clone());
            let rel_config = format!("{config_dir}/{config_name}");
            let config_path = env.dirs.vehicles.join(format!("{rel_config}.xml"));

            // Імя модуля: з конфіга вагона, інакше з секції складу
            let from_vehicle_cfg = env.loader.open(&config_path).and_then(|c| {
                let module = c.get_string("Vehicle", "Module")?;
                Some((module, c.get_string("Vehicle", "ModuleDir")))
            });
            let (module_name, module_dir) = match from_vehicle_cfg {
                Some(m) => m,
                None => {
                    let Some(module) = node.get_string("Vehicle", "Module") else {
                        journal::error("Section with Module library name is not found");
                        break;
                    };
                    let dir = node.get_string("Vehicle", "ModuleDir");
                    (module, dir)
                }
            };
            let module_dir = module_dir.filter(|d| !d.is_empty()).unwrap_or_else(|| module_name.clone());

            let count = node.get_int("Vehicle", "Count").unwrap_or(0).max(0);
            let forward = node.get_bool("Vehicle", "IsOrientationForward").unwrap_or(true);
            let payload_coeff = node.get_double("Vehicle", "PayloadCoeff").unwrap_or(0.0);
            let brake_shoes = node.get_bool("Vehicle", "IsBrakeShoes").unwrap_or(false);

            for _ in 0..count {
                let Some(mut v) = factories.create(&module_name) else {
                    journal::error(&format!("Vehicle module {module_name} is not found"));
                    break 'groups;
                };
                let b = v.base_mut();
                b.module_dir = module_dir.clone();
                b.module_name = module_name.clone();
                b.config_dir = config_dir.clone();
                b.config_name = config_name.clone();
                b.route_dir = route_dir.to_owned();
                if let Some(idx) = next_model_idx.as_mut() {
                    b.model_idx = *idx;
                    *idx += 1;
                }
                b.set_payload_coeff(payload_coeff);
                b.is_brake_shoes = brake_shoes;
                b.set_direction(if forward { 1 } else { -1 });
                v.init(&config_path, env.loader.as_ref(), devs);
                vehicles.push(v);
            }
        }
        if vehicles.is_empty() {
            return None;
        }
        Train::assemble(env, vehicles, &init, devs)
    }
}
