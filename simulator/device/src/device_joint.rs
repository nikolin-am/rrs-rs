//! З'єднання пристроїв сусідніх вагонів. Порт C++ класу `Joint`
//! (device-joint.h/.cpp).
//!
//! З'єднання (рукави, автозчепи, лінії ЕПТ) зв'язує пристрої-конектори двох
//! вагонів і на кожному кроці обмінюється з ними сигналами через
//! `output_signal` / `set_input_signal`.
//!
//! У C++ `Joint` тримає сирі `Device*`. Тут — `DeviceId` з `DeviceRegistry`,
//! а реєстр передається в `step`. Звідси дві відмінності:
//!   - `set_link` і `unlink_all` теж приймають реєстр (щоб викликати
//!     `link()` / `unlink()` на пристроях);
//!   - деструктор C++ відв'язує пристрої автоматично, у Rust `Drop` не має
//!     доступу до реєстру, тому перед видаленням з'єднання викликай `unlink_all`.

use std::path::Path;

use crate::device::{ConfigReader, Device};
use crate::device_registry::{DeviceId, DeviceRegistry};

//------------------------------------------------------------------------------
// Стан
//------------------------------------------------------------------------------
#[derive(Debug, Clone, Default)]
pub struct JointBase {
    /// Пов'язані пристрої-конектори (`device_list_t devices`)
    links: Vec<Option<DeviceId>>,
}

impl JointBase {
    /// З'єднання з `n` конекторами (у C++ — `devices.resize(n)` у нащадку)
    pub fn new(n: usize) -> Self {
        Self { links: vec![None; n] }
    }

    pub fn len(&self) -> usize {
        self.links.len()
    }

    pub fn is_empty(&self) -> bool {
        self.links.is_empty()
    }

    /// ID пристрою на конекторі `idx`
    pub fn link(&self, idx: usize) -> Option<DeviceId> {
        self.links.get(idx).copied().flatten()
    }

    /// `setLink`: відв'язати попередній пристрій, прив'язати новий (або нічого)
    pub fn set_link(&mut self, devs: &mut DeviceRegistry, device: Option<DeviceId>, idx: usize) {
        let Some(slot) = self.links.get_mut(idx) else {
            return;
        };
        if let Some(old) = slot.take() {
            if let Some(d) = devs.get_mut(old) {
                d.unlink();
            }
        }
        if let Some(new) = device {
            if let Some(d) = devs.get_mut(new) {
                d.link();
                *slot = Some(new);
            }
        }
    }

    /// `swapDevicesLinks`: поміняти конектори місцями (при зміні орієнтації вагона)
    pub fn swap_devices_links(&mut self, idx1: usize, idx2: usize) {
        if idx1.max(idx2) < self.links.len() {
            self.links.swap(idx1, idx2);
        }
    }

    /// Те, що в C++ робить деструктор `~Joint()`
    pub fn unlink_all(&mut self, devs: &mut DeviceRegistry) {
        for id in self.links.iter_mut().filter_map(Option::take) {
            if let Some(d) = devs.get_mut(id) {
                d.unlink();
            }
        }
    }

    /// Обидва пристрої двоконекторного з'єднання на запис.
    /// `None`, якщо якийсь конектор не прив'язаний або пристрій зник.
    pub fn pair_mut<'a>(
        &self,
        devs: &'a mut DeviceRegistry,
        fwd: usize,
        bwd: usize,
    ) -> Option<(&'a mut (dyn Device + 'static), &'a mut (dyn Device + 'static))> {
        devs.get2_mut(self.link(fwd)?, self.link(bwd)?)
    }
}

//------------------------------------------------------------------------------
// Поведінка
//------------------------------------------------------------------------------
pub trait Joint {
    fn joint(&self) -> &JointBase;
    fn joint_mut(&mut self) -> &mut JointBase;

    /// Крок симуляції (у C++ порожній за замовчуванням)
    fn step(&mut self, _t: f64, _dt: f64, _devs: &mut DeviceRegistry) {}

    /// Завантаження параметрів з'єднання (секція `Joint`)
    fn load_config(&mut self, _cfg: &dyn ConfigReader) {}

    /// Те саме для `dyn Joint` (без generic): конфіг читає заданий завантажувач
    fn read_config_with(&mut self, path: &Path, loader: &dyn cfg_reader::ConfigLoader) -> bool {
        match loader.open(path) {
            Some(cfg) => {
                self.load_config(cfg.as_ref());
                true
            }
            None => false,
        }
    }

    /// `read_config`: завантажити конфіг з'єднання з файлу
    fn read_config<R>(&mut self, path: &Path) -> bool
    where
        Self: Sized,
        R: ConfigReader + Default,
    {
        let mut cfg = R::default();
        if cfg.load(path) {
            self.load_config(&cfg);
            true
        } else {
            false
        }
    }
}

//------------------------------------------------------------------------------
// Тести: умовна пневматична магістраль з рукавом на кожному кінці
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::DeviceBase;

    const FWD: usize = 0;
    const BWD: usize = 1;

    // Сигнали рукава
    const OUT_PRESSURE: usize = 0;
    const IN_FLOW: usize = 0;

    /// Магістраль вагона, видима з'єднанню лише через сигнали
    struct Pipe {
        base: DeviceBase,
        volume: f64,
    }

    impl Pipe {
        fn new(p: f64) -> Self {
            let mut base = DeviceBase::new();
            base.input_signals = vec![0.0; 1];
            base.output_signals = vec![0.0; 1];
            base.y[0] = p;
            Self { base, volume: 0.1 }
        }
    }

    impl Device for Pipe {
        fn base(&self) -> &DeviceBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base
        }
        fn ode_system(&mut self, _y: &[f64], dydt: &mut [f64], _t: f64) {
            dydt[0] = self.base.input_signals[IN_FLOW] / self.volume;
        }
        fn post_step(&mut self, y: &mut [f64], _t: f64) {
            self.base.output_signals[OUT_PRESSURE] = y[0];
        }
    }

    /// Найпростіше з'єднання рукавів: потік пропорційний перепаду тисків
    struct SimpleHose {
        base: JointBase,
        k: f64,
        is_connected: bool,
    }

    impl SimpleHose {
        fn new() -> Self {
            Self { base: JointBase::new(2), k: 0.05, is_connected: true }
        }
    }

    impl Joint for SimpleHose {
        fn joint(&self) -> &JointBase {
            &self.base
        }
        fn joint_mut(&mut self) -> &mut JointBase {
            &mut self.base
        }

        fn step(&mut self, _t: f64, _dt: f64, devs: &mut DeviceRegistry) {
            let Some((fwd, bwd)) = self.base.pair_mut(devs, FWD, BWD) else {
                return;
            };
            let (p_fwd, p_bwd) = (fwd.output_signal(OUT_PRESSURE), bwd.output_signal(OUT_PRESSURE));
            if self.is_connected {
                let q = self.k * (p_fwd - p_bwd);
                fwd.set_input_signal(IN_FLOW, -q);
                bwd.set_input_signal(IN_FLOW, q);
            } else {
                // Роз'єднані рукави — витік в атмосферу
                fwd.set_input_signal(IN_FLOW, -self.k * p_fwd);
                bwd.set_input_signal(IN_FLOW, -self.k * p_bwd);
            }
        }

        fn load_config(&mut self, cfg: &dyn ConfigReader) {
            if let Some(v) = cfg.get_bool("Joint", "initConnectionState") {
                self.is_connected = v;
            }
        }
    }

    fn setup() -> (DeviceRegistry, DeviceId, DeviceId, SimpleHose) {
        let mut devs = DeviceRegistry::new();
        let a = devs.insert(Box::new(Pipe::new(0.5)));
        let b = devs.insert(Box::new(Pipe::new(0.0)));
        let mut hose = SimpleHose::new();
        hose.joint_mut().set_link(&mut devs, Some(a), FWD);
        hose.joint_mut().set_link(&mut devs, Some(b), BWD);
        (devs, a, b, hose)
    }

    fn run(devs: &mut DeviceRegistry, ids: &[DeviceId], hose: &mut SimpleHose, seconds: f64) {
        let dt = 0.01;
        for i in 0..(seconds / dt) as usize {
            let t = i as f64 * dt;
            for &id in ids {
                devs.get_mut(id).unwrap().step(t, dt);
            }
            hose.step(t, dt, devs);
        }
    }

    #[test]
    fn link_and_unlink_flags() {
        let (mut devs, a, b, mut hose) = setup();
        assert!(devs.get(a).unwrap().is_linked());
        assert!(devs.get(b).unwrap().is_linked());

        // Перепривʼязка конектора відвʼязує старий пристрій
        let c = devs.insert(Box::new(Pipe::new(0.0)));
        hose.joint_mut().set_link(&mut devs, Some(c), BWD);
        assert!(!devs.get(b).unwrap().is_linked());
        assert!(devs.get(c).unwrap().is_linked());

        hose.joint_mut().unlink_all(&mut devs);
        assert!(!devs.get(a).unwrap().is_linked());
        assert!(!devs.get(c).unwrap().is_linked());
        assert_eq!(hose.joint().link(FWD), None);
    }

    #[test]
    fn pressures_equalize_through_hose() {
        let (mut devs, a, b, mut hose) = setup();
        run(&mut devs, &[a, b], &mut hose, 20.0);
        let (pa, pb) = (devs.get(a).unwrap().y(0), devs.get(b).unwrap().y(0));
        println!("після 20 с: A = {pa:.4}, B = {pb:.4}");
        assert!((pa - 0.25).abs() < 1e-3 && (pb - 0.25).abs() < 1e-3);
    }

    #[test]
    fn swap_reverses_flow_direction() {
        let (_devs, a, b, mut hose) = setup();
        hose.joint_mut().swap_devices_links(FWD, BWD);
        assert_eq!(hose.joint().link(FWD), Some(b));
        assert_eq!(hose.joint().link(BWD), Some(a));
        // Індекс поза межами — нічого не відбувається
        hose.joint_mut().swap_devices_links(0, 5);
        assert_eq!(hose.joint().link(FWD), Some(b));
    }

    #[test]
    fn removed_device_stops_joint_safely() {
        let (mut devs, a, b, mut hose) = setup();
        devs.remove(b);
        // Слот перевикористано новим пристроєм — старий ID не "оживає"
        let c = devs.insert(Box::new(Pipe::new(0.9)));
        assert_ne!(b, c);
        assert!(hose.joint().pair_mut(&mut devs, FWD, BWD).is_none());
        run(&mut devs, &[a, c], &mut hose, 1.0); // без паніки, просто нічого
        assert_eq!(devs.get(c).unwrap().y(0), 0.9);
    }

    #[test]
    fn registry_get2_mut_rules() {
        let mut devs = DeviceRegistry::new();
        let a = devs.insert(Box::new(Pipe::new(0.1)));
        let b = devs.insert(Box::new(Pipe::new(0.2)));
        assert!(devs.get2_mut(a, a).is_none());
        // Порядок повернення відповідає порядку аргументів
        let (x, y) = devs.get2_mut(b, a).unwrap();
        assert_eq!((x.y(0), y.y(0)), (0.2, 0.1));
        assert_eq!(devs.len(), 2);
    }
}
