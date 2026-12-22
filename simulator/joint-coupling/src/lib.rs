//! З'єднання двох зчепів сусідніх вагонів. Порт C++ `JointCoupling`.
//!
//! Модель: зазор ±δ/2, далі пружина `c` із тертям `f` на ділянці ±2λ,
//! потім жорстка пружина `ck` (кінець ходу поглинача) із тертям `fk`.

use device::{
    coupling_data::*, ConfigReader, DeviceRegistry, Joint, JointBase,
};
use physics::math_funcs::dead_zone;
use physics::Physics;

pub const FWD: usize = 0;
pub const BWD: usize = 1;

pub struct JointCoupling {
    joint: JointBase,
    is_connected: bool,
    /// Повний зазор у зчепі, м
    delta: f64,
    /// Жорсткість поглинального апарата, Н/м
    c: f64,
    /// Коефіцієнт тертя в апараті (C++ не читає з конфігу)
    f: f64,
    /// Хід апарата, м
    lambda: f64,
    /// Тертя на кінці ходу
    fk: f64,
    /// Жорсткість на кінці ходу, Н/м
    ck: f64,
}

impl Default for JointCoupling {
    fn default() -> Self {
        Self {
            joint: JointBase::new(2),
            is_connected: false,
            delta: 0.011,
            c: 2e7,
            f: 0.6,
            lambda: 0.11,
            fk: 0.1,
            ck: 5e8,
        }
    }
}

impl JointCoupling {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_connected(&self) -> bool {
        self.is_connected
    }

    pub fn set_connected(&mut self, v: bool) {
        self.is_connected = v;
    }

    fn calc_force(&self, ds: f64, dv: f64) -> f64 {
        let half = self.delta / 2.0;
        let x = dead_zone(ds, -half, half);

        let x_c = x.clamp(-2.0 * self.lambda, 2.0 * self.lambda);
        let force_c = x_c * self.c;
        let force_f = Physics::fric_force(x_c.abs() * self.c * self.f, dv);

        let x_ck = dead_zone(x_c, -2.0 * self.lambda, 2.0 * self.lambda);
        let force_ck = self.ck * x_ck;
        let force_fk = Physics::fric_force(x.abs() * self.ck * self.fk, dv);

        force_c + force_f + force_ck + force_fk
    }
}

impl Joint for JointCoupling {
    fn joint(&self) -> &JointBase {
        &self.joint
    }
    fn joint_mut(&mut self) -> &mut JointBase {
        &mut self.joint
    }

    fn step(&mut self, _t: f64, _dt: f64, devs: &mut DeviceRegistry) {
        let Some((fwd, bwd)) = self.joint.pair_mut(devs, FWD, BWD) else {
            return;
        };
        let half = self.delta / 2.0;

        let x_f = fwd.output_signal(COUPL_OUTPUT_COORD);
        let x_b = bwd.output_signal(COUPL_OUTPUT_COORD);
        let v_f = fwd.output_signal(COUPL_OUTPUT_VELOCITY);
        let v_b = bwd.output_signal(COUPL_OUTPUT_VELOCITY);
        let ds = x_f - x_b;
        let dv = v_f - v_b;

        let ref_f = fwd.output_signal(COUPL_OUTPUT_REF_STATE);
        let ref_b = bwd.output_signal(COUPL_OUTPUT_REF_STATE);

        if !self.is_connected && (ref_f == 1.0 || ref_b == 1.0) && ds < half {
            self.is_connected = true;
        }
        if ref_f == -1.0 || ref_b == -1.0 {
            self.is_connected = false;
        }

        let (connected, force, delta, shift);
        if self.is_connected {
            connected = 1.0;
            force = self.calc_force(ds, dv);
            delta = ds.clamp(-half, half);
            shift = dead_zone(ds, -half, half);
        } else if ds < 0.0 {
            connected = 0.0;
            force = self.calc_force(ds, dv);
            delta = ds.max(-half);
            shift = (ds + half).min(0.0);
        } else {
            connected = 0.0;
            force = 0.0;
            delta = ds;
            shift = 0.0;
        }

        for d in [fwd, bwd] {
            d.set_input_signal(COUPL_INPUT_IS_CONNECTED, connected);
            d.set_input_signal(COUPL_INPUT_FORCE, force);
            d.set_input_signal(COUPL_INPUT_DELTA, delta);
            d.set_input_signal(COUPL_INPUT_SHIFT, shift / 2.0);
        }
    }

    /// Секція `Joint`; `f` у C++ не читається — зберігаємо поведінку
    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_int("Joint", "initConnectionState") {
            self.is_connected = v != 0;
        }
        if let Some(v) = cfg.get_double("Joint", "delta") {
            self.delta = v;
        }
        if let Some(v) = cfg.get_double("Joint", "c") {
            self.c = v;
        }
        if let Some(v) = cfg.get_double("Joint", "lambda") {
            self.lambda = v;
        }
        if let Some(v) = cfg.get_double("Joint", "fk") {
            self.fk = v;
        }
        if let Some(v) = cfg.get_double("Joint", "ck") {
            self.ck = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::coupling::{Coupling, CouplingKind};

    fn setup() -> (DeviceRegistry, JointCoupling, device::DeviceId, device::DeviceId) {
        let mut devs = DeviceRegistry::new();
        let a = devs.insert(Box::new(Coupling::new(CouplingKind::Standard)));
        let b = devs.insert(Box::new(Coupling::new(CouplingKind::Standard)));
        let mut j = JointCoupling::new();
        j.joint_mut().set_link(&mut devs, Some(a), FWD);
        j.joint_mut().set_link(&mut devs, Some(b), BWD);
        (devs, j, a, b)
    }

    fn place(devs: &mut DeviceRegistry, a: device::DeviceId, b: device::DeviceId, xf: f64, xb: f64, vf: f64, vb: f64) {
        let f = devs.get_as_mut::<Coupling>(a).unwrap();
        f.set_coord(xf);
        f.set_velocity(vf);
        let r = devs.get_as_mut::<Coupling>(b).unwrap();
        r.set_coord(xb);
        r.set_velocity(vb);
    }

    #[test]
    fn open_gap_gives_no_force() {
        let (mut devs, mut j, a, b) = setup();
        place(&mut devs, a, b, 1.0, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let c = devs.get_as::<Coupling>(a).unwrap();
        assert_eq!(c.current_force(), 0.0);
        assert!(!c.is_coupled());
        assert!((c.current_delta() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn couple_command_connects_only_within_gap() {
        let (mut devs, mut j, a, b) = setup();
        place(&mut devs, a, b, 0.5, 0.0, 0.0, 0.0);
        devs.get_as_mut::<Coupling>(a).unwrap().couple();
        j.step(0.0, 0.01, &mut devs);
        assert!(!j.is_connected(), "далеко для зчеплення");
        place(&mut devs, a, b, 0.001, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(j.is_connected());
        assert!(devs.get_as::<Coupling>(b).unwrap().is_coupled());
    }

    #[test]
    fn compression_pushes_both_with_equal_force() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        place(&mut devs, a, b, -0.03, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let fa = devs.get_as::<Coupling>(a).unwrap().current_force();
        let fb = devs.get_as::<Coupling>(b).unwrap().current_force();
        assert_eq!(fa, fb);
        // x = -0.03 + 0.0055 = -0.0245, F = x*c
        assert!((fa - (-0.0245 * 2e7)).abs() < 1.0, "{fa}");
    }

    #[test]
    fn slack_inside_window_has_no_force() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        place(&mut devs, a, b, 0.004, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert_eq!(devs.get_as::<Coupling>(a).unwrap().current_force(), 0.0);
    }

    #[test]
    fn uncouple_command_disconnects() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        devs.get_as_mut::<Coupling>(b).unwrap().uncouple();
        place(&mut devs, a, b, 0.0, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(!j.is_connected());
    }

    #[test]
    fn buffer_contact_without_coupling_pushes() {
        let (mut devs, mut j, a, b) = setup();
        place(&mut devs, a, b, -0.02, 0.0, 0.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(devs.get_as::<Coupling>(a).unwrap().current_force() < 0.0);
    }

    #[test]
    fn friction_depends_on_relative_speed() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        place(&mut devs, a, b, -0.03, 0.0, 1.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let fast = devs.get_as::<Coupling>(a).unwrap().current_force();
        place(&mut devs, a, b, -0.03, 0.0, -1.0, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let slow = devs.get_as::<Coupling>(a).unwrap().current_force();
        assert!((fast - slow).abs() > 1e3);
    }
}
