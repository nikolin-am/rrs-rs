use std::collections::HashMap;
use std::path::PathBuf;

use super::controls::*;
use super::signals::*;
use super::*;
use device::coupling_data::*;
use device::Joint;
use joint_coupling_sa3::JointCouplingSa3;
use joint_pneumo_hose::JointPneumoHose;
use physics::Vec3;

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

/// Конфіги в пам'яті: вагон і рукав із точкою кріплення на 0.5 м від торця
fn loader() -> Rc<dyn ConfigLoader> {
    Rc::new(|p: &Path| -> Option<Box<dyn ConfigReader>> {
        let name = p.file_name()?.to_str()?;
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
            _ => None,
        }
    })
}

fn new_car(has_prev: bool, has_next: bool, devs: &mut DeviceRegistry) -> FreightCar {
    let env = FreightCarEnv {
        dirs: ConfigDirs { vehicles: PathBuf::from("/v"), devices: PathBuf::from("/d") },
        loader: loader(),
        modules: ModuleFactories::default(),
    };
    let mut car = FreightCar::new(env);
    car.base_mut().has_prev_vehicle = has_prev;
    car.base_mut().has_next_vehicle = has_next;
    let loader = loader();
    car.init(Path::new("/v/freight/freight.xml"), loader.as_ref(), devs);
    car
}

fn place(car: &mut FreightCar, coord: f64) {
    let b = car.base_mut();
    b.train_coord = coord;
    b.profile_point.position = Vec3::new(0.0, coord, 0.0);
    b.profile_point.orth = Vec3::Y;
    b.profile_point.right = Vec3::X;
    b.profile_point.up = Vec3::Z;
}

/// Два вагони: A попереду (більша координата), B за ним, зчеплені автозчепами
struct Train2 {
    devs: DeviceRegistry,
    a: FreightCar,
    b: FreightCar,
    jc: JointCouplingSa3,
    jh: JointPneumoHose,
    t: f64,
}

impl Train2 {
    fn new() -> Self {
        let mut devs = DeviceRegistry::new();
        let mut a = new_car(false, true, &mut devs);
        let mut b = new_car(true, false, &mut devs);
        place(&mut a, 20.0);
        place(&mut b, 20.0 - LEN + 0.005);

        let (_, a_bwd_c) = a.coupling_ids().unwrap();
        let (b_fwd_c, _) = b.coupling_ids().unwrap();
        let mut jc = JointCouplingSa3::new();
        jc.joint_mut().set_link(&mut devs, Some(a_bwd_c), joint_coupling_sa3::FWD);
        jc.joint_mut().set_link(&mut devs, Some(b_fwd_c), joint_coupling_sa3::BWD);

        let (_, a_bwd_h) = a.hose_ids().unwrap();
        let (b_fwd_h, _) = b.hose_ids().unwrap();
        let mut jh = JointPneumoHose::new_epb();
        jh.joint_mut().set_link(&mut devs, Some(a_bwd_h), joint_pneumo_hose::FWD);
        jh.joint_mut().set_link(&mut devs, Some(b_fwd_h), joint_pneumo_hose::BWD);

        // Склад збирається вже зчепленим (як `initConnectionState` в конфігу
        // з'єднань): без цього рукава спершу випускали б ГМ в атмосферу, поки
        // самі повертаються до з'єднання
        jc.set_connected(true);
        jh.set_connected(true);

        a.init_brake_devices(0.0, 0.5, 0.9, &mut devs);
        b.init_brake_devices(0.0, 0.5, 0.9, &mut devs);
        Self { devs, a, b, jc, jh, t: 0.0 }
    }

    fn run(&mut self, seconds: f64) {
        let dt = 0.002;
        for _ in 0..(seconds / dt) as usize {
            for car in [&mut self.a, &mut self.b] {
                car.process(&SimulatorTime::default(), dt, &mut self.devs);
                car.pre_step(self.t, &mut self.devs);
                car.step(self.t, dt, &mut self.devs);
            }
            self.jc.step(self.t, dt, &mut self.devs);
            self.jh.step(self.t, dt, &mut self.devs);
            self.t += dt;
        }
    }
}

#[test]
fn init_creates_devices_and_connectors() {
    let mut devs = DeviceRegistry::new();
    let car = new_car(false, false, &mut devs);
    // 2 автозчепи + 2 рукава в реєстрі
    assert_eq!(devs.len(), 4);
    assert_eq!(car.base().forward_connectors.len(), 2);
    assert_eq!(car.base().backward_connectors.len(), 2);
    assert_eq!(car.base().analog_signal.len(), SIGNALS_NUM_TOTAL);
    assert_eq!(devs.get_as::<Coupling>(car.coupling_ids().unwrap().0).unwrap().name(), "SA3");
    assert_eq!(devs.get(car.hose_ids().unwrap().0).unwrap().name(), "BPepb");
    // об'єм ГМ: довжина · π d²/4
    assert_eq!(car.base().num_axis, 4);
}

#[test]
fn single_car_has_both_disks_and_closed_cocks() {
    let mut devs = DeviceRegistry::new();
    let mut car = new_car(false, false, &mut devs);
    car.init_brake_devices(0.0, 0.5, 0.9, &mut devs);
    assert!(car.is_disk_fwd() && car.is_disk_bwd());
    assert!(!car.anglecock_fwd().is_opened() && !car.anglecock_bwd().is_opened());
    assert_eq!(car.controls.hose_bp_fwd, 0.0);
    assert_eq!(car.brakepipe_pressure(), 0.5);
    assert_eq!(car.supply_reservoir_pressure(), 0.5);
    let (hf, _) = car.hose_ids().unwrap();
    assert!(devs.get_as::<PneumoHose>(hf).unwrap().is_fixed() || {
        // fix() лише ставить DoFix; до Fixed рукав доходить під час кроків
        devs.get_as::<PneumoHose>(hf).unwrap().state() == device::pneumo_hose::HoseState::DoFix
    });
}

#[test]
fn coupled_train_marks_only_its_ends() {
    let mut tr = Train2::new();
    tr.run(0.1);
    assert!(tr.a.is_disk_fwd() && !tr.a.is_disk_bwd());
    assert!(!tr.b.is_disk_fwd() && tr.b.is_disk_bwd());
    // між вагонами — рукава пов'язані з з'єднанням: крани відкриті, рукава з'єднуються
    assert!(tr.a.anglecock_bwd().is_opened() && tr.b.anglecock_fwd().is_opened());
    assert!(!tr.a.anglecock_fwd().is_opened() && !tr.b.anglecock_bwd().is_opened());
    assert_eq!(tr.a.controls.hose_bp_bwd, 2.0);
    assert_eq!(tr.b.controls.hose_bp_fwd, 2.0);
}

#[test]
fn couplings_get_coordinates_and_pull_together() {
    let mut tr = Train2::new();
    tr.run(0.5);
    let (_, a_bwd) = tr.a.coupling_ids().unwrap();
    let (b_fwd, _) = tr.b.coupling_ids().unwrap();
    assert!((tr.devs.get(a_bwd).unwrap().output_signal(COUPL_OUTPUT_COORD) - 13.0).abs() < 1e-9);
    assert!((tr.devs.get(b_fwd).unwrap().output_signal(COUPL_OUTPUT_COORD) - (20.0 - 14.0 + 0.005 + 7.0)).abs() < 1e-9);
    // СА-3 зчепилися автоматично (ds = −5 мм)
    assert!(tr.jc.is_connected());
    assert!(tr.devs.get_as::<Coupling>(a_bwd).unwrap().is_coupled());
}

#[test]
fn coupling_forces_are_added_to_vehicle() {
    let mut tr = Train2::new();
    // стиснули: B заїхав на 3 см у A
    place(&mut tr.b, 20.0 - LEN + 0.025);
    tr.a.base_mut().f_fwd = 0.0;
    tr.a.base_mut().f_bwd = 0.0;
    tr.b.base_mut().f_fwd = 0.0;
    for _ in 0..3 {
        tr.a.pre_step(0.0, &mut tr.devs);
        tr.b.pre_step(0.0, &mut tr.devs);
        tr.jc.step(0.0, 0.002, &mut tr.devs);
        tr.a.base_mut().f_bwd = 0.0;
        tr.b.base_mut().f_fwd = 0.0;
        tr.a.step(0.0, 0.002, &mut tr.devs);
        tr.b.step(0.0, 0.002, &mut tr.devs);
    }
    let (fa, fb) = (tr.a.base().f_bwd, tr.b.base().f_fwd);
    assert!(fa != 0.0, "є сила в зчепі");
    assert_eq!(fa, fb, "сила однакова з обох боків");
    assert_eq!(tr.a.base().f_fwd, 0.0, "передній зчіп голови не з'єднаний");
}

#[test]
fn charged_train_stays_released() {
    let mut tr = Train2::new();
    tr.run(30.0);
    assert!(tr.jh.is_connected(), "рукава з'єдналися");
    for car in [&tr.a, &tr.b] {
        assert!((car.brakepipe_pressure() - 0.5).abs() < 0.01, "{}", car.brakepipe_pressure());
        assert!(car.brake_cylinder_pressure() < 0.01);
    }
}

#[test]
fn venting_the_tail_applies_brakes_on_both_cars() {
    let mut tr = Train2::new();
    tr.run(10.0);
    // відкрили хвостовий кран: ГМ випускається в атмосферу
    tr.b.set_control(CTRL_ANGLECOCK_BP_BWD, 1.0);
    tr.run(60.0);
    for (n, car) in [("A", &tr.a), ("B", &tr.b)] {
        assert!(car.brakepipe_pressure() < 0.45, "{n}: ГМ {}", car.brakepipe_pressure());
        assert!(car.brake_cylinder_pressure() > 0.05, "{n}: ГЦ {}", car.brake_cylinder_pressure());
        assert!(car.supply_reservoir_pressure() < 0.5, "{n}: ЗР віддав повітря");
    }
    // гальмівний момент на осях пішов в Q_r
    tr.b.base_mut().wheel_omega = vec![10.0; 4];
    tr.run(0.1);
    assert!(tr.b.base().q_r[1] > 0.0, "{}", tr.b.base().q_r[1]);
}

#[test]
fn closing_the_cock_stops_the_vent() {
    let mut tr = Train2::new();
    tr.b.set_control(CTRL_ANGLECOCK_BP_BWD, 1.0);
    tr.run(5.0);
    tr.b.set_control(CTRL_ANGLECOCK_BP_BWD, 0.0);
    tr.run(20.0);
    let p = tr.a.brakepipe_pressure();
    tr.run(10.0);
    assert!((tr.a.brakepipe_pressure() - p).abs() < 0.01, "тиск вирівнявся й не падає");
}

#[test]
fn disconnecting_hose_vents_through_the_cock() {
    let mut tr = Train2::new();
    tr.run(10.0);
    assert!(tr.jh.is_connected());
    tr.a.set_control(CTRL_HOSE_BP_BWD, 0.0); // роз'єднати
    tr.run(1.0);
    assert!(!tr.jh.is_connected());
    // кран відкритий, рукав розірваний — ГМ A випускається
    tr.run(40.0);
    assert!(tr.a.brakepipe_pressure() < 0.4);
}

#[test]
fn signals_follow_state() {
    let mut tr = Train2::new();
    tr.a.base_mut().velocity = 15.0 / 3.6; // 15 км/год
    tr.a.base_mut().wheel_rotation_angle = vec![std::f64::consts::PI; 4];
    tr.run(0.1);
    let s = &tr.a.base().analog_signal;
    assert_eq!(s[DISK_END_OF_TRAIN_FWD], 1.0);
    assert_eq!(s[DISK_END_OF_TRAIN_BWD], 0.0);
    assert!((s[WHEEL_1] - 0.5).abs() < 1e-6);
    assert_eq!(s[ANGLECOCK_BP_FWD_STATE], 0.0);
    assert!(s[ANGLECOCK_BP_BWD_STATE] > 0.0);
    assert!(s[SOUND_10_20] > 0.0, "діапазон 10–20");
    assert!(s[SOUND_20_30] < 0.0 && s[SOUND_4_10] < 0.0 && s[SOUND_70_80] < 0.0);
}

#[test]
fn brake_shoes_follow_control() {
    let mut devs = DeviceRegistry::new();
    let mut car = new_car(false, false, &mut devs);
    car.init_brake_devices(0.0, 0.5, 0.9, &mut devs);
    car.base_mut().wheel_omega = vec![10.0; 4];
    car.set_control(CTRL_BRAKE_SHOES, 1.0);
    for i in 0..50 {
        car.process(&SimulatorTime::default(), 0.01, &mut devs);
        car.step(i as f64 * 0.01, 0.01, &mut devs);
    }
    assert_eq!(car.base().analog_signal[IS_BRAKE_SHOES], 1.0);
    assert!(car.shoes_force() > 0.0);
    assert!(car.base().q_r[1] > 0.0);
    car.set_control(CTRL_BRAKE_SHOES, 0.0);
    car.process(&SimulatorTime::default(), 0.01, &mut devs);
    assert_eq!(car.base().analog_signal[IS_BRAKE_SHOES], 0.0);
}

#[test]
fn controls_ids_map_to_fields() {
    let mut c = FreightCarControls::default();
    c.set(CTRL_OPER_ROD_FIX_FWD, 1.0);
    c.set(CTRL_HOSE_BP_BWD, 2.0);
    c.set(CTRL_ANGLECOCK_BP_FWD, 1.0);
    c.set(CTRL_DISK_END_OF_TRAIN_BWD, 1.0);
    c.set(9999, 1.0); // невідомий id ігнорується
    assert!(c.oper_rod_fix_fwd && c.anglecock_bp_fwd && c.disk_end_of_train_bwd);
    assert_eq!(c.hose_bp_bwd, 2.0);
}

#[test]
fn uncoupling_via_operating_rod() {
    let mut tr = Train2::new();
    tr.run(1.0);
    assert!(tr.jc.is_connected());
    tr.a.set_control(CTRL_OPER_ROD_FIX_BWD, 1.0);
    tr.run(1.0);
    assert!(!tr.jc.is_connected(), "розчепили важелем");
}
