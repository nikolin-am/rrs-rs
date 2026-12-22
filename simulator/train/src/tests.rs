use std::cell::Cell;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use cfg_reader::{ConfigLoader, ConfigReader};
use device::pneumo_hose::PneumoHose;
use device::{ConfigDirs, Device, DeviceRegistry};
use freightcar::{FreightCar, FreightCarEnv, ModuleFactories};
use vehicle::Vehicle;

use super::*;

const LEN: f64 = 14.0;

struct MapCfg(HashMap<(String, String), String>);

impl ConfigReader for MapCfg {
    fn load(&mut self, _: &Path) -> bool {
        true
    }
    fn get_string(&self, s: &str, f: &str) -> Option<String> {
        self.0.get(&(s.to_owned(), f.to_owned())).cloned()
    }
    fn get_int(&self, s: &str, f: &str) -> Option<i32> {
        self.get_string(s, f)?.parse().ok()
    }
    fn get_double(&self, s: &str, f: &str) -> Option<f64> {
        self.get_string(s, f)?.parse().ok()
    }
}

fn cfg(items: &[(&str, &str, &str)]) -> Option<Box<dyn ConfigReader>> {
    Some(Box::new(MapCfg(items.iter().map(|(s, f, v)| ((s.to_string(), f.to_string()), v.to_string())).collect())))
}

/// Конфіги в пам'яті. `joints_connected` — `initConnectionState` з'єднань.
fn loader(joints_connected: Rc<Cell<bool>>) -> Rc<dyn ConfigLoader> {
    Rc::new(move |p: &Path| -> Option<Box<dyn ConfigReader>> {
        let name = p.file_name()?.to_str()?;
        let c = if joints_connected.get() { "1" } else { "0" };
        match name {
            "freight.xml" => cfg(&[
                ("Vehicle", "EmptyMass", "22000"),
                ("Vehicle", "PayloadMass", "68000"),
                ("Vehicle", "Length", "14.0"),
                ("Vehicle", "NumAxis", "4"),
                ("Vehicle", "WheelDiameter", "0.95"),
                ("Vehicle", "WheelInertia", "100"),
            ]),
            "pneumo-hose-BP.xml" => cfg(&[("Device", "RootPosition", "0.0 6.5 0.9")]),
            "joint-SA3-SA3.xml" => cfg(&[("Joint", "ModuleName", "joint-coupling-sa3"), ("Joint", "initConnectionState", c)]),
            "joint-BPepb-BPepb.xml" => cfg(&[("Joint", "ModuleName", "joint-pneumo-hose-epb"), ("Joint", "initConnectionState", c)]),
            _ => None,
        }
    })
}

struct Rig {
    env: Rc<TrainEnv>,
    devs: DeviceRegistry,
    connected: Rc<Cell<bool>>,
    next_model_idx: usize,
}

impl Rig {
    fn new(joints_connected: bool) -> Self {
        let connected = Rc::new(Cell::new(joints_connected));
        let env = Rc::new(TrainEnv {
            trains_dir: PathBuf::from("/t"),
            solver_factory: Rc::new(euler::create),
            solver_config: SolverConfig::default(),
            dirs: ConfigDirs { vehicles: PathBuf::from("/v"), devices: PathBuf::from("/d") },
            loader: loader(connected.clone()),
            joints: JointFactories::default(),
        });
        Self { env, devs: DeviceRegistry::new(), connected, next_model_idx: 0 }
    }

    fn cars(&mut self, n: usize) -> Vec<Box<dyn Vehicle>> {
        (0..n)
            .map(|_| {
                let fenv = FreightCarEnv {
                    dirs: self.env.dirs.clone(),
                    loader: self.env.loader.clone(),
                    modules: ModuleFactories::default(),
                };
                let mut car = FreightCar::new(fenv);
                car.base_mut().model_idx = self.next_model_idx;
                self.next_model_idx += 1;
                let loader = self.env.loader.clone();
                car.init(Path::new("/v/freight/freight.xml"), loader.as_ref(), &mut self.devs);
                Box::new(car) as Box<dyn Vehicle>
            })
            .collect()
    }

    fn train(&mut self, n: usize, velocity_kmh: f64) -> Train {
        let cars = self.cars(n);
        let init = InitData { init_velocity: velocity_kmh, ..InitData::default() };
        Train::assemble(self.env.clone(), cars, &init, &mut self.devs).expect("train")
    }

    fn run(&mut self, tr: &mut Train, seconds: f64) {
        let mut t = 0.0;
        while t < seconds {
            tr.step(&SimulatorTime::new(t), 0.02, &mut self.devs);
            t += 0.02;
        }
    }
}

fn coord(tr: &Train, i: usize) -> f64 {
    tr.state_vector()[tr.vehicles()[i].base().state_idx]
}

fn models(tr: &Train) -> Vec<usize> {
    tr.vehicles().iter().map(|v| v.base().model_idx).collect()
}

#[test]
fn assemble_builds_state_joints_and_flags() {
    let mut rig = Rig::new(true);
    let tr = rig.train(3, 0.0);

    let s = tr.vehicles()[0].base().s;
    assert_eq!(s, 5);
    assert_eq!(tr.state_vector().len(), 3 * 2 * s);
    for (i, v) in tr.vehicles().iter().enumerate() {
        assert_eq!(v.base().state_idx, i * 2 * s);
    }
    assert!((tr.mass() - 3.0 * tr.vehicles()[0].base().full_mass).abs() < 1e-9);
    assert!((tr.length() - 3.0 * LEN).abs() < 1e-9);

    // координати: голова на -L/2, далі через довжину вагона
    assert!((coord(&tr, 0) + LEN / 2.0).abs() < 1e-9);
    assert!((coord(&tr, 1) - coord(&tr, 0) + LEN).abs() < 1e-9);

    // по два з'єднання (автозчеп + рукав) між сусідами
    assert_eq!(tr.joints().len(), 2);
    assert!(tr.joints().iter().all(|j| j.len() == 2));

    // прапорці сусідів
    let flags: Vec<_> = tr.vehicles().iter().map(|v| (v.base().has_prev_vehicle, v.base().has_next_vehicle)).collect();
    assert_eq!(flags, vec![(false, true), (true, true), (true, false)]);
}

#[test]
fn init_velocity_sets_speed_and_wheels() {
    let mut rig = Rig::new(true);
    let tr = rig.train(3, 36.0);
    for i in 0..3 {
        assert!((tr.velocity_of(i) - 10.0).abs() < 1e-9);
    }
    let v = &tr.vehicles()[1];
    let (idx, s) = (v.base().state_idx, v.base().s);
    assert!((tr.state_vector()[idx + s + 1] - 10.0 / 0.475).abs() < 1e-9);
    assert!((tr.velocity() - 10.0).abs() < 1e-9);
    assert_eq!(tr.velocity_of(99), 0.0);
}

#[test]
fn coasting_train_moves_together() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(3, 36.0);
    let x0 = coord(&tr, 0);
    rig.run(&mut tr, 3.0);

    // проїхали ~30 м, гальма наповненого складу відпущені
    let dx = coord(&tr, 0) - x0;
    assert!(dx > 25.0 && dx < 31.0, "dx = {dx}");
    let v: Vec<f64> = (0..3).map(|i| tr.velocity_of(i)).collect();
    assert!(v.iter().all(|&x| x > 9.0 && x <= 10.0), "{v:?}");
    assert!((v[0] - v[2]).abs() < 0.05, "{v:?}");
    // інтервали між вагонами майже не змінились
    let gap = coord(&tr, 0) - coord(&tr, 1);
    assert!((gap - LEN).abs() < 0.05, "gap = {gap}");
    for car in tr.vehicles() {
        assert!(car.base().f_fwd.is_finite() && car.base().f_bwd.is_finite());
    }
}

#[test]
fn reverse_keeps_velocity_and_swaps_order() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(3, 18.0);
    rig.run(&mut tr, 0.5);
    let before: Vec<f64> = (0..3).map(|i| tr.velocity_of(i)).collect();
    let order = models(&tr);
    let c0 = coord(&tr, 0);
    let c2 = coord(&tr, 2);

    tr.reverse();

    let mut rev = order.clone();
    rev.reverse();
    assert_eq!(models(&tr), rev);
    assert!(tr.vehicles().iter().all(|v| v.base().dir == -1));
    // координати змінили знак і порядок
    assert!((coord(&tr, 0) + c2).abs() < 1e-9);
    assert!((coord(&tr, 2) + c0).abs() < 1e-9);
    // швидкість уздовж осі вагона не змінилась
    for (i, b) in before.iter().rev().enumerate() {
        assert!((tr.velocity_of(i) - b).abs() < 1e-9);
    }
    // стан узгоджений: індекси послідовні, прапорці міняються місцями
    for (i, v) in tr.vehicles().iter().enumerate() {
        assert_eq!(v.base().state_idx, i * 10);
    }
    let head = tr.vehicles()[0].base();
    assert!(head.has_prev_vehicle && !head.has_next_vehicle, "dir=-1: prev/next міняються місцями");
    // і склад далі їде як єдине ціле
    rig.run(&mut tr, 1.0);
    let v: Vec<f64> = (0..3).map(|i| tr.velocity_of(i)).collect();
    assert!((v[0] - v[2]).abs() < 0.05 && v[0] > 4.0, "{v:?}");
    let gap = coord(&tr, 0) - coord(&tr, 1);
    assert!((gap - LEN).abs() < 0.05, "gap = {gap}");
}

#[test]
fn reverse_twice_restores_train() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(3, 10.0);
    let y0 = tr.state_vector().to_vec();
    let order = models(&tr);
    tr.reverse();
    tr.reverse();
    assert_eq!(models(&tr), order);
    assert_eq!(tr.state_vector(), y0.as_slice());
    assert!(tr.vehicles().iter().all(|v| v.base().dir == 1));
}

#[test]
fn uncouple_splits_at_gap() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(3, 0.0);
    // зазор 3 м між другим і третім
    let idx2 = tr.vehicles()[2].base().state_idx;
    tr.state_vector_mut()[idx2] -= 3.0;

    assert!(tr.uncouple(5.0, &mut rig.devs).is_none(), "зазор менший за поріг");
    assert_eq!(tr.vehicles_number(), 3);

    let tail = tr.uncouple(2.0, &mut rig.devs).expect("розчепили");
    assert_eq!(models(&tr), vec![0, 1]);
    assert_eq!(models(&tail), vec![2]);
    assert_eq!(tr.joints().len(), 1);
    assert_eq!(tail.joints().len(), 0);
    assert_eq!(tr.state_vector().len(), 20);
    assert_eq!(tail.state_vector().len(), 10);
    assert_eq!(tail.vehicles()[0].base().state_idx, 0);
    assert!((tail.state_vector()[0] - (-LEN / 2.0 - 2.0 * LEN - 3.0)).abs() < 1e-9);
    assert!((tr.mass() + tail.mass() - 3.0 * tr.vehicles()[0].base().full_mass).abs() < 1e-9);

    // прапорці сусідів оновились
    assert!(!tr.vehicles()[1].base().has_next_vehicle);
    assert!(!tail.vehicles()[0].base().has_prev_vehicle);

    // рукав на розриві відв'язаний від з'єднання
    let (_, hose_bwd) = tr.vehicles()[1].base().backward_connectors.split_first().map(|(a, b)| (*a, b[0])).unwrap();
    assert!(!rig.devs.get(hose_bwd).unwrap().is_linked());
}

#[test]
fn couple_to_tail_same_direction() {
    let mut rig = Rig::new(true);
    let mut a = rig.train(2, 0.0);
    let b = rig.train(1, 0.0);
    // `b` стоїть у своїй системі координат; чіпляємо з перекриттям 5 мм
    a.couple(-0.005, false, true, b, &mut rig.devs);

    assert_eq!(models(&a), vec![0, 1, 2]);
    assert_eq!(a.state_vector().len(), 30);
    assert_eq!(a.joints().len(), 2);
    assert_eq!(a.joints()[1].len(), 2, "автозчеп і рукав на новому стику");
    let gap = coord(&a, 1) - coord(&a, 2);
    assert!((gap - (LEN - 0.005)).abs() < 1e-9, "gap = {gap}");
    let flags: Vec<_> = a.vehicles().iter().map(|v| (v.base().has_prev_vehicle, v.base().has_next_vehicle)).collect();
    assert_eq!(flags, vec![(false, true), (true, true), (true, false)]);
    assert!((a.mass() - 3.0 * a.vehicles()[0].base().full_mass).abs() < 1e-9);

    rig.run(&mut a, 1.0);
    assert!(a.state_vector().iter().all(|x| x.is_finite()));
}

#[test]
fn couple_to_head_puts_other_ahead() {
    let mut rig = Rig::new(true);
    let mut a = rig.train(2, 0.0);
    let b = rig.train(2, 0.0);
    // b стоїть попереду, чіпляється хвостом до голови a
    a.couple(-0.005, true, false, b, &mut rig.devs);
    assert_eq!(models(&a), vec![2, 3, 0, 1]);
    assert_eq!(a.joints().len(), 3);
    // порядок координат спадний від голови до хвоста, крок = довжина
    for i in 0..3 {
        let gap = coord(&a, i) - coord(&a, i + 1);
        assert!((gap - LEN).abs() < 0.01, "gap {i} = {gap}");
    }
    // власні вагони `a` зберегли свої дані, `state_idx` перераховано
    for (i, v) in a.vehicles().iter().enumerate() {
        assert_eq!(v.base().state_idx, i * 10);
    }
}

#[test]
fn couple_head_to_head_keeps_motion_of_other_train() {
    let mut rig = Rig::new(true);
    let mut a = rig.train(2, 0.0);
    // `b` їде своєю головою вперед 18 км/год і підходить до голови `a`
    let b = rig.train(2, 18.0);
    let wheel_before = {
        let v = &b.vehicles()[0];
        b.state_vector()[v.base().state_idx + v.base().s + 1]
    };
    a.couple(-0.005, true, true, b, &mut rig.devs);

    assert_eq!(models(&a), vec![3, 2, 0, 1], "порядок чужого складу розвернуто");
    for i in 0..2 {
        let v = &a.vehicles()[i];
        assert_eq!(v.base().dir, -1);
        let (idx, s) = (v.base().state_idx, v.base().s);
        // координатна швидкість: у системі `a` чужий склад їде до її голови,
        // тобто в бік спадних координат (раніше C++ лишав тут +5 м/с)
        assert!((a.state_vector()[idx + s] + 5.0).abs() < 1e-9, "vehicle {i}");
        // уздовж своєї осі вагон їде так само, як і до зчеплення
        assert!((a.velocity_of(i) - 5.0).abs() < 1e-9);
        // обертання коліс не змінилось
        assert!((a.state_vector()[idx + s + 1] - wheel_before).abs() < 1e-9);
    }
    // зупинений склад `a` стоїть
    assert_eq!(a.velocity_of(2), 0.0);
    // чужий склад розташовано попереду
    assert!(coord(&a, 1) > coord(&a, 2));
    let gap = coord(&a, 1) - coord(&a, 2);
    assert!((gap - (LEN - 0.005)).abs() < 1e-9, "gap = {gap}");
    // стик створено між головними вагонами
    assert_eq!(a.joints()[1].len(), 2);

    // удар: чужий склад гальмується, а `a` розгойдується вперед
    rig.run(&mut a, 2.0);
    assert!(a.state_vector().iter().all(|x| x.is_finite()));
    assert!(a.vehicles()[2].base().velocity.abs() > 0.0 || a.velocity_of(2) != 0.0, "імпульс передався");
}

#[test]
fn couple_tail_to_tail_reverses_other() {
    let mut rig = Rig::new(true);
    let mut a = rig.train(1, 0.0);
    let b = rig.train(2, 7.2);
    a.couple(-0.005, false, false, b, &mut rig.devs);
    assert_eq!(models(&a), vec![0, 2, 1]);
    // чужий склад їде хвостом уперед: його координатна швидкість у системі `a` від'ємна
    let v1 = &a.vehicles()[1];
    let (idx, s) = (v1.base().state_idx, v1.base().s);
    assert!((a.state_vector()[idx + s] + 2.0).abs() < 1e-9);
    assert!((a.velocity_of(1) - 2.0).abs() < 1e-9);
    assert!(coord(&a, 1) < coord(&a, 0));
}

#[test]
fn couple_then_uncouple_roundtrip() {
    let mut rig = Rig::new(true);
    let mut a = rig.train(2, 0.0);
    let b = rig.train(2, 0.0);
    a.couple(0.0, false, true, b, &mut rig.devs);
    assert_eq!(a.vehicles_number(), 4);
    // розсунули хвостову пару на 4 м
    for i in 2..4 {
        let idx = a.vehicles()[i].base().state_idx;
        a.state_vector_mut()[idx] -= 4.0;
    }
    let tail = a.uncouple(1.0, &mut rig.devs).expect("розчепили");
    assert_eq!(models(&a), vec![0, 1]);
    assert_eq!(models(&tail), vec![2, 3]);
    assert_eq!(a.joints().len(), 1);
    assert_eq!(tail.joints().len(), 1);
    assert_eq!(tail.joints()[0].len(), 2);
}

#[test]
fn couple_far_with_free_joints_stays_finite() {
    // з'єднання створюються розімкненими, склади розійшлися на 0.3 м
    let mut rig = Rig::new(false);
    let mut a = rig.train(2, 0.0);
    let b = rig.train(1, 0.0);
    a.couple(0.3, false, true, b, &mut rig.devs);
    rig.run(&mut a, 1.0);
    assert!(a.state_vector().iter().all(|x| x.is_finite()));
    let _ = rig.connected.get();
}

#[test]
fn joints_link_hoses_of_neighbours() {
    let mut rig = Rig::new(true);
    let tr = rig.train(2, 0.0);
    let hose_fwd = tr.vehicles()[0].base().backward_connectors[1];
    let hose_bwd = tr.vehicles()[1].base().forward_connectors[1];
    assert!(rig.devs.get_as::<PneumoHose>(hose_fwd).unwrap().is_linked());
    assert!(rig.devs.get_as::<PneumoHose>(hose_bwd).unwrap().is_linked());
}

#[test]
fn stop_force_regions() {
    let m = 90_000.0;
    // далеко від упору
    assert_eq!(calc_stop_force(11.0, 5.0, m, 0.002), 0.0);
    // повільніше за "допустиму" швидкість — не втручаємось
    assert_eq!(calc_stop_force(5.0, 2.0, m, 0.002), 0.0);
    // занадто швидко біля упору — гальмуємо, сила росте з наближенням
    let f_far = calc_stop_force(8.0, 12.0, m, 0.002);
    let f_near = calc_stop_force(2.0, 12.0, m, 0.002);
    assert!(f_far > 0.0 && f_near > f_far);
    // проїхали упор — виштовхуємо (сила додатна за швидкості вперед)
    assert!(calc_stop_force(-1.0, 3.0, m, 0.002) > 0.0);
    // уже їдемо назад швидше за виштовхування — сила від'ємна/мала
    assert!(calc_stop_force(-1.0, -10.0, m, 0.002) < 0.0);
}

#[test]
fn dead_end_stops_head() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(2, 18.0);
    let x0 = coord(&tr, 0);
    // як модель: перед кожним кроком оновлює відстань до кінця колії
    let end = x0 + 6.0;
    let mut t = 0.0;
    while t < 15.0 {
        let d = end - coord(&tr, 0);
        tr.set_distance_to_end_of_trajectory(true, d);
        tr.step(&SimulatorTime::new(t), 0.02, &mut rig.devs);
        t += 0.02;
    }
    let head = coord(&tr, 0);
    assert!(head - x0 < 8.0, "голова проїхала {} м", head - x0);
    assert!(tr.velocity().abs() < 1.5, "v = {}", tr.velocity());
    assert!(tr.state_vector().iter().all(|x| x.is_finite()));
}

#[test]
fn path_hook_runs_once_per_interval() {
    let mut rig = Rig::new(true);
    let mut tr = rig.train(2, 10.0);
    let calls = Rc::new(Cell::new(0usize));
    let c = calls.clone();
    tr.path_hook = Some(Box::new(move |model_idx, _coord| {
        c.set(c.get() + 1);
        assert!(model_idx < 2);
        None
    }));
    tr.step(&SimulatorTime::new(0.0), 0.02, &mut rig.devs);
    assert_eq!(calls.get(), 2, "по разу на вагон");
}

//------------------------------------------------------------------------------
// loadTrain
//------------------------------------------------------------------------------
mod load_tests {
    use super::*;

    const TRAIN_XML: &str = r#"<?xml version="1.0"?>
<Config>
  <Common>
    <ChargingPressure>0.45</ChargingPressure>
    <InitMainResPressure>0,8</InitMainResPressure>
    <NoAir>true</NoAir>
  </Common>
  <Vehicle>
    <ModuleConfig>freight</ModuleConfig>
    <ModuleConfigDir>freight-dir</ModuleConfigDir>
    <Count>2</Count>
    <PayloadCoeff>0.5</PayloadCoeff>
    <IsBrakeShoes>true</IsBrakeShoes>
  </Vehicle>
  <Vehicle>
    <ModuleConfig>freight</ModuleConfig>
    <ModuleConfigDir>freight-dir</ModuleConfigDir>
    <Count>1</Count>
    <IsOrientationForward>false</IsOrientationForward>
  </Vehicle>
</Config>"#;

    /// Завантажувач: склад з XML, решта — з пам'яті
    fn xml_loader(rig: &Rig, train: &'static str) -> Rc<dyn ConfigLoader> {
        let inner = rig.env.loader.clone();
        Rc::new(move |p: &Path| -> Option<Box<dyn ConfigReader>> {
            let name = p.file_name()?.to_str()?;
            if name == "test.xml" {
                return Some(Box::new(cfg_xml::XmlConfig::parse(train).ok()?));
            }
            // freight.xml без Module — імя модуля береться з секції складу
            inner.open(p)
        })
    }

    fn factories(rig: &Rig) -> VehicleFactories {
        let (dirs, loader) = (rig.env.dirs.clone(), rig.env.loader.clone());
        let mut f = VehicleFactories::new();
        f.register("freightcar", move || {
            Box::new(FreightCar::new(FreightCarEnv {
                dirs: dirs.clone(),
                loader: loader.clone(),
                modules: ModuleFactories::default(),
            }))
        });
        f
    }

    fn load(train: &'static str, first_model_idx: Option<usize>) -> Option<(Train, DeviceRegistry)> {
        let mut rig = Rig::new(true);
        let base = xml_loader(&rig, train);
        let loader = base;
        let e = &rig.env;
        let env = Rc::new(TrainEnv {
            trains_dir: PathBuf::from("/t"),
            solver_factory: e.solver_factory.clone(),
            solver_config: e.solver_config,
            dirs: e.dirs.clone(),
            loader,
            joints: JointFactories::default(),
        });
        let f = factories(&rig);
        let t = Train::load(env, "test", "route1", &InitData::default(), first_model_idx, &f, &mut rig.devs)?;
        Some((t, rig.devs))
    }

    #[test]
    fn loads_groups_and_params() {
        // freight.xml в тестовому завантажувачі не містить Module → береться
        // з секції складу; додаємо його в XML
        let xml: &'static str = Box::leak(TRAIN_XML.replace("<Count>2", "<Module>freightcar</Module><Count>2")
            .replace("<Count>1", "<Module>freightcar</Module><Count>1")
            .into_boxed_str());
        let (t, _devs) = load(xml, Some(10)).expect("load");
        assert_eq!(t.vehicles().len(), 3);
        let v = t.vehicles();
        assert_eq!(v[0].base().model_idx, 10);
        assert_eq!(v[2].base().model_idx, 12);
        assert_eq!(v[0].base().route_dir, "route1");
        assert_eq!(v[0].base().config_dir, "freight-dir");
        assert_eq!(v[0].base().module_name, "freightcar");
        assert_eq!(v[0].base().module_dir, "freightcar");
        assert!(v[0].base().is_brake_shoes);
        assert!(!v[2].base().is_brake_shoes);
        assert_eq!(v[0].base().dir, 1);
        assert_eq!(v[2].base().dir, -1);
    }

    #[test]
    fn no_model_idx_keeps_default() {
        let xml: &'static str = Box::leak(TRAIN_XML.replace("<Count>", "<Module>freightcar</Module><Count>").into_boxed_str());
        let (t, _) = load(xml, None).expect("load");
        assert_eq!(t.vehicles()[1].base().model_idx, 0);
    }

    #[test]
    fn errors_give_none() {
        // немає ModuleConfig
        let xml = "<Config><Vehicle><Count>1</Count></Vehicle></Config>";
        assert!(load(xml, None).is_none());
        // невідомий модуль
        let xml = "<Config><Vehicle><ModuleConfig>freight</ModuleConfig><Module>nope</Module><Count>1</Count></Vehicle></Config>";
        assert!(load(xml, None).is_none());
        // Count = 0
        let xml = "<Config><Vehicle><ModuleConfig>freight</ModuleConfig><Module>freightcar</Module></Vehicle></Config>";
        assert!(load(xml, None).is_none());
        // немає секцій Vehicle
        assert!(load("<Config/>", None).is_none());
    }
}
