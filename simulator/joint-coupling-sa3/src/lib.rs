//! З'єднання автозчепів СА-3. Порт C++ `JointCouplingSA3`.
//!
//! Відмінності від `JointCoupling`: зазор працює лише на розтяг
//! (вікно [−δ, 0]), зчеплення — автоматичне при ds < 0, а на початку
//! характеристики є ділянка пружини згладжування `T0` (початкова затяжка).

use device::{coupling_data::*, ConfigReader, DeviceRegistry, Joint, JointBase};
use physics::math_funcs::{dead_zone, nf};
use physics::Physics;

pub const FWD: usize = 0;
pub const BWD: usize = 1;

pub struct JointCouplingSa3 {
    joint: JointBase,
    is_connected: bool,
    delta: f64,
    c: f64,
    f: f64,
    lambda: f64,
    fk: f64,
    ck: f64,
    /// Початкова затяжка, Н
    t0: f64,
    /// Хід початкової затяжки, м (`T0 / ck`)
    dx_t0: f64,
}

impl Default for JointCouplingSa3 {
    fn default() -> Self {
        let ck = 5e8;
        let t0 = 5000.0;
        Self {
            joint: JointBase::new(2),
            is_connected: false,
            delta: 0.011,
            c: 2e7,
            f: 0.6,
            lambda: 0.11,
            fk: 0.1,
            ck,
            t0,
            dx_t0: t0 / ck,
        }
    }
}

impl JointCouplingSa3 {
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
        let x = dead_zone(ds, -self.delta, 0.0);

        let x_t0 = x.clamp(-self.dx_t0, self.dx_t0);
        let force_t0 = x_t0 * self.ck;
        let x = dead_zone(x, -self.dx_t0, self.dx_t0);

        let x_c = x.clamp(-2.0 * self.lambda, 2.0 * self.lambda);
        let force_c = x_c * self.c;
        let force_f = Physics::fric_force(x_c.abs() * self.c * self.f, dv);
        let x = dead_zone(x, -2.0 * self.lambda, 2.0 * self.lambda);

        let force_ck = x * self.ck;
        let force_fk = Physics::fric_force(x.abs() * self.ck * self.fk, dv);

        force_t0 + force_c + force_f + force_ck + force_fk
    }
}

impl Joint for JointCouplingSa3 {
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

        let ds = fwd.output_signal(COUPL_OUTPUT_COORD) - bwd.output_signal(COUPL_OUTPUT_COORD);
        let dv = fwd.output_signal(COUPL_OUTPUT_VELOCITY) - bwd.output_signal(COUPL_OUTPUT_VELOCITY);
        let ref_f = fwd.output_signal(COUPL_OUTPUT_REF_STATE);
        let ref_b = bwd.output_signal(COUPL_OUTPUT_REF_STATE);

        if !self.is_connected && ds < Physics::ZERO {
            self.is_connected = true;
        }
        if -nf(ref_f) - nf(ref_b) + 1.0 <= Physics::ZERO {
            self.is_connected = false;
        }

        let (connected, force, delta, shift);
        if self.is_connected {
            connected = 1.0;
            force = self.calc_force(ds, dv);
            delta = ds.clamp(-self.delta, 0.0);
            shift = dead_zone(ds, -self.delta, 0.0);
        } else if ds < 0.0 {
            connected = 0.0;
            force = self.calc_force(ds, dv);
            delta = ds.max(-self.delta);
            shift = (ds + self.delta).min(0.0);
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
        if let Some(v) = cfg.get_double("Joint", "T0") {
            self.t0 = v;
        }
        if self.ck > Physics::ZERO {
            self.dx_t0 = self.t0 / self.ck;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::coupling::Coupling;
    use device::{Device, DeviceId};

    fn setup() -> (DeviceRegistry, JointCouplingSa3, DeviceId, DeviceId) {
        let mut devs = DeviceRegistry::new();
        let a = devs.insert(Box::new(Coupling::sa3()));
        let b = devs.insert(Box::new(Coupling::sa3()));
        let mut j = JointCouplingSa3::new();
        j.joint_mut().set_link(&mut devs, Some(a), FWD);
        j.joint_mut().set_link(&mut devs, Some(b), BWD);
        (devs, j, a, b)
    }

    fn place(devs: &mut DeviceRegistry, a: DeviceId, b: DeviceId, xf: f64, xb: f64) {
        devs.get_as_mut::<Coupling>(a).unwrap().set_coord(xf);
        devs.get_as_mut::<Coupling>(b).unwrap().set_coord(xb);
    }

    #[test]
    fn couples_automatically_on_contact() {
        let (mut devs, mut j, a, b) = setup();
        place(&mut devs, a, b, 0.5, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(!j.is_connected());
        place(&mut devs, a, b, -0.001, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(j.is_connected());
        assert!(devs.get_as::<Coupling>(a).unwrap().is_coupled());
    }

    #[test]
    fn stays_coupled_and_pulls_when_stretched() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        // всередині вікна [-δ, 0] — вибір зазору, сили немає
        place(&mut devs, a, b, -0.005, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert_eq!(devs.get_as::<Coupling>(a).unwrap().current_force(), 0.0);
        // за межею вікна — тяга; тільки команда розчеплює
        place(&mut devs, a, b, 0.2, 0.0);
        j.step(0.0, 0.01, &mut devs);
        assert!(j.is_connected());
        assert!(devs.get_as::<Coupling>(a).unwrap().current_force() > 0.0);
    }

    #[test]
    fn preload_spring_gives_t0_force_at_small_compression() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        // за межами зазору на 1 нм: у ділянці T0 сила лінійна з ck
        place(&mut devs, a, b, -0.011 - 1e-6, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let f = devs.get_as::<Coupling>(a).unwrap().current_force();
        assert!((f - (-1e-6 * 5e8)).abs() < 1e-6, "{f}");
        // глибше — насичується T0 і далі йде пружина c
        place(&mut devs, a, b, -0.011 - 0.01, 0.0);
        j.step(0.0, 0.01, &mut devs);
        let f2 = devs.get_as::<Coupling>(a).unwrap().current_force();
        assert!(f2 < -5000.0 && f2 > -3e5, "{f2}");
    }

    #[test]
    fn lockkeeper_uncoupling_cycle() {
        let (mut devs, mut j, a, b) = setup();
        j.set_connected(true);
        place(&mut devs, a, b, 0.05, 0.0);
        devs.get_as_mut::<Coupling>(a).unwrap().set_coupling_operating_state(-1.0);
        // крок вагона (замок виставляє ref=-1) і крок з'єднання
        devs.get_as_mut::<Coupling>(a).unwrap().step(0.0, 0.01);
        j.step(0.0, 0.01, &mut devs);
        assert!(!j.is_connected());
        // вагони розійшлися: ds > 0 ⇒ замок відпускає
        place(&mut devs, a, b, 0.5, 0.0);
        j.step(0.01, 0.01, &mut devs);
        devs.get_as_mut::<Coupling>(a).unwrap().step(0.01, 0.01);
        j.step(0.02, 0.01, &mut devs);
        assert_eq!(devs.get_as::<Coupling>(a).unwrap().current_delta(), 0.5);
        assert!(!j.is_connected());
    }

    #[test]
    fn sa3_config_t0_sets_dx() {
        struct Cfg;
        impl ConfigReader for Cfg {
            fn load(&mut self, _: &std::path::Path) -> bool { true }
            fn get_string(&self, _: &str, _: &str) -> Option<String> { None }
            fn get_int(&self, _: &str, _: &str) -> Option<i32> { None }
            fn get_double(&self, _: &str, f: &str) -> Option<f64> {
                match f { "T0" => Some(1e4), "ck" => Some(2e8), _ => None }
            }
        }
        let mut j = JointCouplingSa3::new();
        j.load_config(&Cfg);
        assert!((j.dx_t0 - 5e-5).abs() < 1e-12);
    }
}
