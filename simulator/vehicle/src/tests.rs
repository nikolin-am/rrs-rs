use std::collections::HashMap;
use std::path::Path;

use cfg_reader::ConfigReader;

use super::*;

struct Plain(VehicleBase);

impl Vehicle for Plain {
    fn base(&self) -> &VehicleBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut VehicleBase {
        &mut self.0
    }
}

/// Один вагон у векторі стану: [x, φ1..φn, v, ω1..ωn]
fn state(v: &VehicleBase, speed: f64) -> Vec<f64> {
    let mut y = vec![0.0; 2 * v.s];
    y[v.s] = speed;
    for i in 0..v.num_axis {
        y[v.s + 1 + i] = speed / v.rk[i];
    }
    y
}

/// Явний Ейлер, як у RRS за замовчуванням
fn run(veh: &mut Plain, y: &mut [f64], seconds: f64, dt: f64) {
    let s = veh.0.s;
    let mut dydt = vec![0.0; y.len()];
    for k in 0..(seconds / dt) as usize {
        let t = k as f64 * dt;
        veh.integration_pre_step(y, t, &mut DeviceRegistry::new());
        veh.get_acceleration(y, &mut dydt, t, dt);
        dydt[..s].copy_from_slice(&y[s..2 * s]);
        for (yi, di) in y.iter_mut().zip(&dydt) {
            *yi += di * dt;
        }
    }
}

#[test]
fn free_roll_decelerates_and_stops_without_reversing() {
    let mut veh = Plain(VehicleBase::new());
    let mut y = state(&veh.0, 10.0);
    run(&mut veh, &mut y, 5.0, 0.003);
    let v5 = y[veh.0.s];
    assert!(v5 > 0.0 && v5 < 10.0, "v = {v5}");

    run(&mut veh, &mut y, 3000.0, 0.01);
    assert!(y[veh.0.s].abs() < 1e-3, "v = {}", y[veh.0.s]);
    assert!(y[veh.0.s] >= -1e-9, "вагон не має їхати назад: {}", y[veh.0.s]);
}

#[test]
fn small_force_does_not_move_standing_vehicle() {
    let mut veh = Plain(VehicleBase::new());
    let mut y = state(&veh.0, 0.0);
    // Опір зі стану спокою за замовчуванням ≈ 172 Н (у C++ конструктор
    // рахує W_coef з q0 = m/4, а не з main_resist_coeffs)
    veh.0.f_fwd = 100.0;
    let mut dydt = vec![0.0; y.len()];
    veh.0.get_acceleration(&y, &mut dydt, 0.0);
    assert_eq!(dydt[veh.0.s], 0.0);
    // 2000 Н > опір: рушає
    veh.0.f_fwd = 2000.0;
    veh.0.get_acceleration(&y, &mut dydt, 0.0);
    assert!(dydt[veh.0.s] > 0.0);
    let _ = &mut y;
}

#[test]
fn gradient_rolls_vehicle_down() {
    let mut veh = Plain(VehicleBase::new());
    // 10 ‰: сила тяжіння 2452 Н проти ~172 Н опору, a ≈ 0.09 м/с²
    veh.0.profile_point.inclination = 10.0;
    let mut y = state(&veh.0, 0.0);
    run(&mut veh, &mut y, 5.0, 0.003);
    assert!(y[veh.0.s] < -0.3, "v = {}", y[veh.0.s]);

    // 0.1 ‰: 24.5 Н < 172 Н, стоїть
    let mut veh = Plain(VehicleBase::new());
    veh.0.profile_point.inclination = 0.1;
    let mut y = state(&veh.0, 0.0);
    run(&mut veh, &mut y, 5.0, 0.003);
    assert_eq!(y[veh.0.s], 0.0);
}

#[test]
fn traction_torque_accelerates_via_adhesion() {
    let mut veh = Plain(VehicleBase::new());
    for i in 1..=4 {
        veh.0.set_active_common_force(i, 3000.0);
    }
    let mut y = state(&veh.0, 0.0);
    run(&mut veh, &mut y, 10.0, 0.001);
    let v = y[veh.0.s];
    // 4 осі · 3000 Н·м / 0.475 м ≈ 25 кН тяги проти ~0.2 кН опору
    assert!(v > 5.0, "v = {v}");
    // кутова швидкість осей близька до v/rk (немає буксування)
    let slip = y[veh.0.s + 1] * veh.0.rk[0] - v;
    assert!(slip.abs() < 0.5, "slip = {slip}");
}

#[test]
fn excess_torque_causes_wheel_slip() {
    let mut veh = Plain(VehicleBase::new());
    // момент значно більший за зчеплення: m·g/4·psi·rk ≈ 6.1e4·0.3·0.475 ≈ 8.7 кН·м
    for i in 1..=4 {
        veh.0.set_active_common_force(i, 50_000.0);
    }
    let mut y = state(&veh.0, 0.0);
    run(&mut veh, &mut y, 2.0, 0.001);
    let slip = y[veh.0.s + 1] * veh.0.rk[0] - y[veh.0.s];
    assert!(slip > 5.0, "slip = {slip}");
}

#[test]
fn direction_flips_acceleration_sign() {
    let mut a = Plain(VehicleBase::new());
    let mut b = Plain(VehicleBase::new());
    b.0.set_direction(-1);
    assert_eq!(b.0.dir, -1);
    for v in [&mut a, &mut b] {
        v.0.f_fwd = 5000.0;
    }
    let (mut da, mut db) = (vec![0.0; 10], vec![0.0; 10]);
    let y = state(&a.0, 0.0);
    a.0.get_acceleration(&y, &mut da, 0.0);
    b.0.get_acceleration(&y, &mut db, 0.0);
    assert!(da[5] > 0.0);
    assert!((da[5] + db[5]).abs() < 1e-12);

    b.0.set_direction(0);
    assert_eq!(b.0.dir, 1, "нуль нормується до +1, як у C++");
}

#[test]
fn payload_and_main_resist() {
    let mut v = VehicleBase::new();
    v.payload_mass = 60000.0;
    v.set_payload_coeff(2.0);
    assert_eq!(v.payload_coeff, 1.0);
    assert_eq!(v.full_mass, 85000.0);

    v.main_resist_coeffs();
    // q = 85000/(1000·4) = 21.25
    let w0 = v.main_resist(0.0);
    let expected = 85000.0 * (0.7 + 8.0 / 21.25) * Physics::G / 1000.0;
    assert!((w0 - expected).abs() < 1e-9);
    assert!(v.main_resist(20.0) > w0, "опір росте зі швидкістю");

    v.profile_point.curvature = 1.0 / 300.0;
    assert!(v.main_resist(0.0) > w0, "і в кривій");
}

#[test]
fn wheel_rail_friction_falls_with_speed() {
    let v = VehicleBase::new();
    assert!((v.wheel_rail_friction(0.0) - 0.3).abs() < 1e-12);
    assert!(v.wheel_rail_friction(30.0) < v.wheel_rail_friction(5.0));
    assert!(
        VehicleBase::wheel_rail_friction_reduced_by_slip(0.3, 2.0)
            < VehicleBase::wheel_rail_friction_reduced_by_slip(0.3, 0.0)
    );
}

#[test]
fn keyboard_is_merged_across_cabins() {
    let mut veh = Plain(VehicleBase::new());
    veh.0.pressed_keys_by_cabine = vec![HashSet::new(), HashSet::new()];
    veh.0.set_keyboard_control(0, &[10, 11]);
    veh.0.set_keyboard_control(1, &[12]);
    veh.0.set_keyboard_control(5, &[99]); // немає такої кабіни
    veh.integration_process(&SimulatorTime::default(), 0.1, &mut DeviceRegistry::new());
    assert!(veh.0.key_state(10, -1) && veh.0.key_state(12, -1));
    assert!(veh.0.key_state(12, 1) && !veh.0.key_state(12, 0));
    assert!(!veh.0.key_state(99, -1));
    veh.0.reset_keyboard_control(0);
    veh.integration_process(&SimulatorTime::default(), 0.1, &mut DeviceRegistry::new());
    assert!(!veh.0.key_state(10, -1) && veh.0.key_state(12, -1));
}

#[derive(Default)]
struct MapCfg(HashMap<(String, String), String>);

impl ConfigReader for MapCfg {
    fn load(&mut self, _p: &Path) -> bool {
        true
    }
    fn get_string(&self, s: &str, f: &str) -> Option<String> {
        self.0.get(&(s.into(), f.into())).cloned()
    }
    fn get_int(&self, s: &str, f: &str) -> Option<i32> {
        self.get_string(s, f)?.parse().ok()
    }
    fn get_double(&self, s: &str, f: &str) -> Option<f64> {
        self.get_string(s, f)?.parse().ok()
    }
}

fn cfg(items: &[(&str, &str, &str)]) -> Box<dyn ConfigReader> {
    Box::new(MapCfg(items.iter().map(|(s, f, v)| ((s.to_string(), f.to_string()), v.to_string())).collect()))
}

struct Boxcar {
    base: VehicleBase,
    custom: f64,
}

impl Vehicle for Boxcar {
    fn base(&self) -> &VehicleBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut VehicleBase {
        &mut self.base
    }
    fn load_config(&mut self, cfg: &dyn ConfigReader, _p: &Path) {
        self.custom = cfg.get_double("Vehicle", "Custom").unwrap_or(0.0);
    }
}

#[test]
fn loads_config_and_side_files() {
    let loader = |p: &Path| -> Option<Box<dyn ConfigReader>> {
        match p.to_str()? {
            "/r/vehicles/boxcar/boxcar.xml" => Some(cfg(&[
                ("Vehicle", "EmptyMass", "22000"),
                ("Vehicle", "PayloadMass", "68000"),
                ("Vehicle", "Length", "14.5"),
                ("Vehicle", "NumAxis", "6"),
                ("Vehicle", "WheelDiameter", "1.0"),
                ("Vehicle", "WheelInertia", "120"),
                ("Vehicle", "MainResist", "freight"),
                ("Vehicle", "Custom", "42"),
            ])),
            "/r/main-resist/freight.xml" => Some(cfg(&[
                ("MainResist", "b0", "1.0"),
                ("MainResist", "q0", "20"),
            ])),
            "/r/wheel-rail-friction/default.xml" => Some(cfg(&[("WheelModel", "b", "40")])),
            _ => None,
        }
    };
    let mut car = Boxcar { base: VehicleBase::new(), custom: 0.0 };
    car.base.set_payload_coeff(0.5);
    car.init(Path::new("/r/vehicles/boxcar/boxcar.xml"), &loader, &mut DeviceRegistry::new());

    let b = &car.base;
    assert_eq!(car.custom, 42.0);
    assert_eq!((b.num_axis, b.s), (6, 7));
    assert_eq!((b.q_a.len(), b.q_r.len()), (7, 7));
    assert_eq!(b.full_mass, 22000.0 + 68000.0 * 0.5);
    assert_eq!(b.length, 14.5);
    assert_eq!(b.rk, vec![0.5; 6]);
    assert_eq!(b.b0, 1.0);
    assert_eq!(b.psi_b, 40.0);
    // коефіцієнти опору перераховано
    let q = b.full_mass / 6000.0;
    assert!((b.w_coef - (1.0 + 8.0 / q) * Physics::G / 1000.0).abs() < 1e-12);
}

#[test]
fn missing_config_keeps_defaults() {
    let loader = |_: &Path| -> Option<Box<dyn ConfigReader>> { None };
    let mut car = Boxcar { base: VehicleBase::new(), custom: -1.0 };
    car.init(Path::new("/nope/a/b.xml"), &loader, &mut DeviceRegistry::new());
    assert_eq!(car.base.num_axis, 4);
    assert_eq!(car.custom, -1.0, "load_config не викликається без файлу");
}

#[test]
fn reversing_in_train_keeps_physical_velocity_and_wheel_rotation() {
    let mut veh = Plain(VehicleBase::new());
    let s = veh.0.s;
    let n = veh.0.num_axis;
    let mut y = vec![0.0; 2 * s];
    y[0] = 100.0;
    y[s] = 7.5; // швидкість у поїздній системі
    for i in 0..n {
        y[s + 1 + i] = 15.0;
    }

    veh.0.pre_step_from_state(&y);
    let (v_before, omega_before) = (veh.0.velocity, veh.0.wheel_omega[0]);
    assert!((v_before - 7.5).abs() < 1e-12);

    veh.0.reverse_in_train(&mut y);
    veh.0.pre_step_from_state(&y);
    assert_eq!(veh.0.dir, -1);
    assert!((veh.0.velocity - v_before).abs() < 1e-12, "фізична швидкість не змінилась");
    assert!((veh.0.wheel_omega[0] - omega_before).abs() < 1e-12, "обертання коліс не змінилось");
    assert_eq!(y[0], 100.0, "координату призначає Train");

    // без зміни знака y[s] (як у C++) швидкість інвертувалась би
    let mut y2 = vec![0.0; 2 * s];
    y2[s] = 7.5;
    veh.0.dir = -1;
    veh.0.pre_step_from_state(&y2);
    assert!((veh.0.velocity + 7.5).abs() < 1e-12);
}

#[test]
fn derail_margin_follows_coupler_compression_in_a_curve() {
    let p = derail::Params::default();
    let mut b = VehicleBase::new();
    b.length = 14.0;
    b.full_mass = 22_000.0;
    b.num_axis = 4;

    // пряма ділянка й порожні зчепи: запас дорівнює межі Надаля
    assert!((b.derail_margin(p) - p.nadal_limit()).abs() < 1e-12);

    // крива R = 300 м, стиск 1500 кН з обох боків (сила в зчепі від'ємна)
    b.profile_point.curvature = 1.0 / 300.0;
    b.f_fwd = -1_500_000.0;
    b.f_bwd = -1_500_000.0;
    let squeezed = b.derail_margin(p);
    assert!(squeezed < 0.0, "порожній вагон у крутій кривій сходить: {squeezed}");

    // розтяг у кривій безпечний: бокової сили немає
    b.f_fwd = 1_500_000.0;
    b.f_bwd = 1_500_000.0;
    assert!((b.derail_margin(p) - p.nadal_limit()).abs() < 1e-12);

    // навантажений вагон стійкіший за порожній при тому самому стиску
    b.f_fwd = -1_500_000.0;
    b.f_bwd = -1_500_000.0;
    b.full_mass = 90_000.0;
    assert!(b.derail_margin(p) > squeezed);
}

#[test]
fn derail_margin_depends_on_center_of_mass_in_a_curve() {
    let p = derail::Params::default();
    let mut b = VehicleBase::new();
    b.length = 14.0;
    b.full_mass = 22_000.0;
    b.num_axis = 4;
    b.profile_point.curvature = 1.0 / 300.0;
    b.f_fwd = -0.8e6;
    b.f_bwd = -0.8e6;

    // стоїмо в кривій з підвищенням: зовнішнє колесо розвантажене, тим більше, чим вищий центр мас
    b.profile_point.cant = 0.08;
    b.velocity = 0.0;
    b.cg_height = 1.0;
    let low = b.derail_margin(p);
    b.cg_height = 2.5;
    let high = b.derail_margin(p);
    assert!(high < low, "{high} < {low}");

    // нульова висота — перенос вимкнено, як у стандартному критерії
    b.cg_height = 0.0;
    b.profile_point.cant = 0.0;
    b.velocity = 20.0;
    let plain = derail::margin(0.8e6, 0.8e6, derail::Car::new(14.0, 22_000.0, 4), 1.0 / 300.0, p);
    assert!((b.derail_margin(p) - plain).abs() < 1e-12);
}

#[test]
fn rollover_margin_uses_speed_and_cg_height() {
    let mut b = VehicleBase::new();
    b.profile_point.curvature = 1.0 / 200.0;
    b.cg_height = 2.5;
    b.velocity = 0.0;
    assert_eq!(b.rollover_margin(), 1.0);
    b.velocity = 30.0;
    assert!(b.rollover_margin() < 0.0);
    // швидкість береться за модулем: їзда назад дає те саме
    let fwd = b.rollover_margin();
    b.velocity = -30.0;
    assert_eq!(b.rollover_margin(), fwd);
    b.cg_height = 1.2;
    assert!(b.rollover_margin() > fwd);
}
