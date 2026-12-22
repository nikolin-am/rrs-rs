//! Базовий "клас" пристрою рухомого складу.
//! Порт C++ класу `Device` (c) maisvendoo, 27/12/2018.
//!
//! Схема: спільний стан живе в `DeviceBase`, поведінка — в трейті `Device`.
//! Конкретний пристрій зберігає `DeviceBase` у полі, реалізує `base()/base_mut()`
//! та `ode_system()`, решту хуків перевизначає за потреби.

use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use crate::signals::{ControlSignals, FeedbackSignals};
pub use cfg_reader::ConfigReader;
use common_headers::key_symbols::PressedKeys;
use common_headers::sound_signal::SoundState;

pub type StateVector = Vec<f64>;

pub const ZERO: f64 = physics::Physics::ZERO;

const DEVICE_SECTION: &str = "Device";

/// Замість синглтона FileSystem — каталоги передаються явно.
#[derive(Debug, Clone)]
pub struct ConfigDirs {
    pub vehicles: PathBuf,
    pub devices: PathBuf,
}

//------------------------------------------------------------------------------
// Спільний стан (protected-поля C++ класу)
//------------------------------------------------------------------------------
pub struct DeviceBase {
    pub name: String,
    pub is_linked: bool,

    pub sub_step_num: usize,
    pub max_step_dt: f64,

    pub input_signals: StateVector,
    pub output_signals: StateVector,

    pub y: StateVector,
    pub dydt: StateVector,

    pub custom_cfg_dir: String,

    pub pressed_keys: Option<PressedKeys>,
    pub control_signals: Option<Rc<RefCell<ControlSignals>>>,
    pub feedback: Option<Rc<RefCell<FeedbackSignals>>>,
}

impl Default for DeviceBase {
    fn default() -> Self {
        Self {
            name: String::new(),
            is_linked: false,
            sub_step_num: 1,
            max_step_dt: 0.0,
            input_signals: Vec::new(),
            output_signals: Vec::new(),
            y: vec![0.0; 1],
            dydt: vec![0.0; 1],
            custom_cfg_dir: String::new(),
            pressed_keys: None,
            control_signals: None,
            feedback: None,
        }
    }
}

impl DeviceBase {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn memory_alloc(&mut self, order: usize) {
        self.y = vec![0.0; order];
        self.dydt = vec![0.0; order];
    }

    /// Читання секції <Device>: Name, Order, SubStepNum, MaxStep.
    pub fn load_configuration(&mut self, cfg: &dyn ConfigReader) {
        if let Some(name) = cfg.get_string(DEVICE_SECTION, "Name") {
            self.name = name;
        }

        let order = cfg
            .get_int(DEVICE_SECTION, "Order")
            .filter(|&o| o > 0)
            .map_or(1, |o| o as usize);
        self.memory_alloc(order);

        self.sub_step_num = cfg
            .get_int(DEVICE_SECTION, "SubStepNum")
            .filter(|&n| n > 0)
            .map_or(1, |n| n as usize);

        if let Some(dt) = cfg
            .get_double(DEVICE_SECTION, "MaxStep")
            .filter(|&dt| dt > ZERO)
        {
            self.max_step_dt = dt;
        }
    }

    /// Кількість підкроків і їхня довжина для кроку `dt`.
    /// На відміну від оригіналу, не перезаписує `sub_step_num`.
    pub fn substeps(&self, dt: f64) -> (usize, f64) {
        let max_n = self.sub_step_num.max(1);
        let n = if self.max_step_dt > ZERO {
            ((dt / self.max_step_dt).ceil() as usize).clamp(1, max_n)
        } else {
            max_n
        };
        (n, dt / n as f64)
    }
}

//------------------------------------------------------------------------------
// Поведінка (virtual-методи C++ класу)
//------------------------------------------------------------------------------
pub trait Device: std::any::Any {
    fn base(&self) -> &DeviceBase;
    fn base_mut(&mut self) -> &mut DeviceBase;

    /// Права частина системи ОДУ. `y`/`dydt` — окремі буфери,
    /// тож `self` (включно з `base().input_signals`) доступний без конфлікту позик.
    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], t: f64);

    // ---- хуки з порожньою реалізацією за замовчуванням ----

    fn load_config(&mut self, _cfg: &dyn ConfigReader) {}
    fn pre_step(&mut self, _y: &mut [f64], _t: f64) {}
    fn post_step(&mut self, _y: &mut [f64], _t: f64) {}
    fn step_keys_control(&mut self, _t: f64, _dt: f64) {}
    fn step_external_control(&mut self, _t: f64, _dt: f64) {}
    fn step_discrete(&mut self, _t: f64, _dt: f64) {}

    fn debug_msg(&self) -> String {
        String::new()
    }

    fn sound_state(&self, _idx: usize) -> SoundState {
        SoundState::default()
    }

    fn sound_signal(&self, _idx: usize) -> f32 {
        SoundState::create_sound_signal(false)
    }

    fn link(&mut self) {
        self.base_mut().is_linked = true;
    }

    fn unlink(&mut self) {
        self.base_mut().is_linked = false;
    }

    // ---- крок інтегрування (явний Ейлер) ----

    fn step(&mut self, t: f64, dt: f64) {
        let mut y = std::mem::take(&mut self.base_mut().y);
        self.pre_step(&mut y, t);
        self.base_mut().y = y;

        self.step_keys_control(t, dt);
        self.step_external_control(t, dt);
        self.step_discrete(t, dt);

        let (n, h) = self.base().substeps(dt);

        // Вектори тимчасово виймаються з base, щоб передати їх у ode_system
        // разом із &mut self.
        let mut y = std::mem::take(&mut self.base_mut().y);
        let mut dydt = std::mem::take(&mut self.base_mut().dydt);

        for i in 0..n {
            self.ode_system(&y, &mut dydt, t + i as f64 * h);
            for (yj, dj) in y.iter_mut().zip(&dydt) {
                *yj += dj * h;
            }
        }

        self.post_step(&mut y, t + dt);

        let base = self.base_mut();
        base.y = y;
        base.dydt = dydt;
    }

    // ---- конфігурація ----

    /// Пошук `<filename>.xml`: `dir_path` → `vehicles/<custom_cfg_dir>` → `devices`.
    /// Повертає `true`, якщо конфіг завантажено.
    fn read_config<R>(&mut self, filename: &str, dir_path: Option<&Path>, dirs: &ConfigDirs) -> bool
    where
        Self: Sized,
        R: ConfigReader + Default,
    {
        let file = format!("{filename}.xml");

        let mut candidates = Vec::with_capacity(3);
        if let Some(dir) = dir_path {
            candidates.push(dir.join(&file));
        }
        let custom = &self.base().custom_cfg_dir;
        if !custom.is_empty() {
            candidates.push(dirs.vehicles.join(custom).join(&file));
        }
        candidates.push(dirs.devices.join(&file));

        for path in candidates {
            let mut cfg = R::default();
            if cfg.load(&path) {
                journal::info(&format!("Loaded file: {}", path.display()));
                self.base_mut().load_configuration(&cfg);
                self.load_config(&cfg);
                return true;
            }
            journal::error(&format!("File {} isn't found", path.display()));
        }
        false
    }

    /// Те саме, що `read_config`, але читач конфігів задається `ConfigLoader`
    /// (працює і для `dyn Device`, коли тип читача невідомий на етапі компіляції)
    fn read_config_with(
        &mut self,
        filename: &str,
        dir_path: Option<&Path>,
        dirs: &ConfigDirs,
        loader: &dyn cfg_reader::ConfigLoader,
    ) -> bool {
        let file = format!("{filename}.xml");

        let mut candidates = Vec::with_capacity(3);
        if let Some(dir) = dir_path {
            candidates.push(dir.join(&file));
        }
        let custom = &self.base().custom_cfg_dir;
        if !custom.is_empty() {
            candidates.push(dirs.vehicles.join(custom).join(&file));
        }
        candidates.push(dirs.devices.join(&file));

        for path in candidates {
            if let Some(cfg) = loader.open(&path) {
                journal::info(&format!("Loaded file: {}", path.display()));
                self.base_mut().load_configuration(cfg.as_ref());
                self.load_config(cfg.as_ref());
                return true;
            }
            journal::error(&format!("File {} isn't found", path.display()));
        }
        false
    }

    // ---- аксесори ----

    fn is_linked(&self) -> bool {
        self.base().is_linked
    }

    fn name(&self) -> &str {
        &self.base().name
    }

    fn set_name(&mut self, value: impl Into<String>)
    where
        Self: Sized,
    {
        self.base_mut().name = value.into();
    }

    fn set_input_signal(&mut self, idx: usize, value: f64) {
        if let Some(s) = self.base_mut().input_signals.get_mut(idx) {
            *s = value;
        }
    }

    fn output_signal(&self, idx: usize) -> f64 {
        self.base().output_signals.get(idx).copied().unwrap_or(0.0)
    }

    fn set_y(&mut self, i: usize, value: f64) {
        if let Some(v) = self.base_mut().y.get_mut(i) {
            *v = value;
        }
    }

    fn y(&self, i: usize) -> f64 {
        self.base().y.get(i).copied().unwrap_or(0.0)
    }

    fn set_control(
        &mut self,
        keys: Option<PressedKeys>,
        control_signals: Option<Rc<RefCell<ControlSignals>>>,
    ) {
        let base = self.base_mut();
        base.pressed_keys = keys;
        base.control_signals = control_signals;
    }

    fn set_feedback(&mut self, feedback: Option<Rc<RefCell<FeedbackSignals>>>) {
        self.base_mut().feedback = feedback;
    }

    fn set_custom_config_dir(&mut self, path: &str) {
        self.base_mut().custom_cfg_dir = path.to_owned();
    }

    fn custom_config_dir(&self) -> &str {
        &self.base().custom_cfg_dir
    }
}

//------------------------------------------------------------------------------
// Приклад: аперіодична ланка T*dy/dt + y = u
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;

    struct Lag {
        base: DeviceBase,
        time_const: f64,
    }

    impl Device for Lag {
        fn base(&self) -> &DeviceBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base
        }
        fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
            dydt[0] = (self.base.input_signals[0] - y[0]) / self.time_const;
        }
    }

    #[test]
    fn lag_converges() {
        let mut d = Lag {
            base: DeviceBase {
                input_signals: vec![1.0],
                ..Default::default()
            },
            time_const: 0.1,
        };
        for i in 0..1000 {
            d.step(i as f64 * 0.01, 0.01);
        }
        assert!((d.y(0) - 1.0).abs() < 1e-6);
    }
}
