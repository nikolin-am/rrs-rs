//! З'єднання рукавів двох вагонів. Порт C++ `JointPneumoHose` і
//! `JointPneumoHoseEPB` (останнє — той самий тип із `epb = true`).
//!
//! Кожен крок: (1) вирішує, чи з'єднані рукави, і рахує геометрію
//! (трикутник із двох середніх частин рукавів, голівки паралельні лінії
//! між точками кріплення), (2) рахує потоки між магістралями, а для ЕПТ —
//! передає сигнали ліній з'єднаних контактів.

use device::pneumo_hose_data::*;
use device::{ConfigReader, Device, DeviceRegistry, Joint, JointBase};
use physics::{Physics, Vec3};

pub const FWD: usize = 0;
pub const BWD: usize = 1;

pub struct JointPneumoHose {
    joint: JointBase,
    epb: bool,
    ref_connected: bool,
    is_connected: bool,
    /// Запас довжини на невдале вписування в криві, м
    length_reserve: f64,
    coord_fwd: Vec3,
    coord_bwd: Vec3,
    point_fwd: Vec3,
    point_bwd: Vec3,
    fwd_angle: f64,
    bwd_angle: f64,
    epb_connected_num: usize,
}

impl Default for JointPneumoHose {
    fn default() -> Self {
        Self {
            joint: JointBase::new(2),
            epb: false,
            ref_connected: false,
            is_connected: false,
            length_reserve: 0.0,
            coord_fwd: Vec3::ZERO,
            coord_bwd: Vec3::ZERO,
            point_fwd: Vec3::ZERO,
            point_bwd: Vec3::ZERO,
            fwd_angle: 0.0,
            bwd_angle: 0.0,
            epb_connected_num: 0,
        }
    }
}

fn root(d: &dyn Device) -> Vec3 {
    Vec3::new(
        d.output_signal(HOSE_OUTPUT_ROOT_COORD_X),
        d.output_signal(HOSE_OUTPUT_ROOT_COORD_Y),
        d.output_signal(HOSE_OUTPUT_ROOT_COORD_Z),
    )
}

fn set_vec(d: &mut dyn Device, x_idx: usize, v: Vec3) {
    d.set_input_signal(x_idx, v.x);
    d.set_input_signal(x_idx + 1, v.y);
    d.set_input_signal(x_idx + 2, v.z);
}

impl JointPneumoHose {
    pub fn new() -> Self {
        Self::default()
    }

    /// Варіант із лініями ЕПТ
    pub fn new_epb() -> Self {
        Self { epb: true, ..Self::default() }
    }

    pub fn is_connected(&self) -> bool {
        self.is_connected
    }

    pub fn set_connected(&mut self, v: bool) {
        self.is_connected = v;
        self.ref_connected = v;
    }

    pub fn set_length_reserve(&mut self, v: f64) {
        self.length_reserve = v;
    }

    pub fn epb_connected_num(&self) -> usize {
        self.epb_connected_num
    }

    /// Рукави не дотягуються: голівки в середині між точками кріплення
    fn meet_in_middle(&mut self, a: Vec3, b: Vec3) {
        self.point_fwd = (a + b) / 2.0;
        self.point_bwd = self.point_fwd;
        self.fwd_angle = 0.0;
        self.bwd_angle = 0.0;
    }

    fn reset(&mut self, a: Vec3, b: Vec3) {
        self.is_connected = false;
        self.ref_connected = false;
        self.coord_fwd = Vec3::ZERO;
        self.coord_bwd = Vec3::ZERO;
        self.meet_in_middle(a, b);
    }

    fn apply(&self, fwd: &mut dyn Device, bwd: &mut dyn Device) {
        let (c, r) = (f64::from(u8::from(self.is_connected)), f64::from(u8::from(self.ref_connected)));
        for (d, p, ang) in [(fwd, self.point_fwd, self.fwd_angle), (bwd, self.point_bwd, self.bwd_angle)] {
            d.set_input_signal(HOSE_INPUT_IS_CONNECTED, c);
            d.set_input_signal(HOSE_INPUT_REF_CONNECTED, r);
            set_vec(d, HOSE_INPUT_HEAD_ROOT_COORD_X, p);
            d.set_input_signal(HOSE_INPUT_HEAD_ROOT_ANGLE_UP, ang);
        }
    }

    fn connection_check(&mut self, fwd: &mut dyn Device, bwd: &mut dyn Device) {
        let sum_command = fwd.output_signal(HOSE_OUTPUT_REF_STATE) + bwd.output_signal(HOSE_OUTPUT_REF_STATE);
        if sum_command >= 0.0 {
            self.ref_connected = true;
            if sum_command >= 2.0 {
                // Обидва рукави готові — з'єднуємо
                self.is_connected = true;
            }
        } else {
            self.ref_connected = false;
        }

        let (root_f, root_b) = (root(fwd), root(bwd));

        if !self.ref_connected {
            self.reset(root_f, root_b);
            self.apply(fwd, bwd);
            return;
        }

        // Якщо точки кріплення не змінились — кути не перераховуємо
        let (df, db) = (self.coord_fwd - root_f, self.coord_bwd - root_b);
        if df.dot(df) < Physics::ZERO && db.dot(db) < Physics::ZERO {
            self.apply(fwd, bwd);
            return;
        }
        self.coord_fwd = root_f;
        self.coord_bwd = root_b;

        let len_fwd = fwd.output_signal(HOSE_OUTPUT_LENGTH_MIDDLE);
        let len_head_fwd = fwd.output_signal(HOSE_OUTPUT_LENGTH_HEAD);
        let len_bwd = bwd.output_signal(HOSE_OUTPUT_LENGTH_MIDDLE);
        let len_head_bwd = bwd.output_signal(HOSE_OUTPUT_LENGTH_HEAD);

        let delta = self.coord_bwd - self.coord_fwd;
        // Голівки жорстко паралельні лінії через точки кріплення
        let len = delta.length() - len_head_fwd - len_head_bwd;

        // Нерівності трикутника: не дотягуються — роз'єднуємо
        if len_fwd + len_bwd - len < 0.0 || len + len_fwd - len_bwd < 0.0 || len_bwd + len - len_fwd < 0.0 {
            if self.length_reserve + len_fwd + len_bwd - len > 0.0 {
                // Невеликий запас: тягнемо рукави одне до одного, не розз'єднуємо
                self.meet_in_middle(root_f, root_b);
            } else {
                self.reset(root_f, root_b);
            }
            self.apply(fwd, bwd);
            return;
        }

        let v_unit = delta / (len + len_head_fwd + len_head_bwd);
        let v_down = Vec3::new(0.0, 0.0, -1.0);
        // Висота трикутника, напрямок вниз
        let v_h = (v_down - v_unit * v_down.dot(v_unit)).normalize();

        let fwd_proj = (len * len + len_fwd * len_fwd - len_bwd * len_bwd) / (2.0 * len);
        let bwd_proj = (len * len + len_bwd * len_bwd - len_fwd * len_fwd) / (2.0 * len);

        // Кути звисання = кути повороту голівки назад угору
        self.fwd_angle = (fwd_proj / len_fwd).acos();
        self.bwd_angle = (bwd_proj / len_bwd).acos();

        let h = (len_fwd * len_fwd - fwd_proj * fwd_proj).sqrt();
        self.point_fwd = self.coord_fwd + v_unit * fwd_proj + v_h * h;
        self.point_bwd = self.coord_bwd - v_unit * bwd_proj + v_h * h;
        self.apply(fwd, bwd);
    }

    fn flow_calc(&mut self, fwd: &mut dyn Device, bwd: &mut dyn Device) {
        let p_f = fwd.output_signal(HOSE_OUTPUT_PIPE_PRESSURE);
        let p_b = bwd.output_signal(HOSE_OUTPUT_PIPE_PRESSURE);
        let k_f = fwd.output_signal(HOSE_OUTPUT_FLOW_COEFF);
        let k_b = bwd.output_signal(HOSE_OUTPUT_FLOW_COEFF);

        if self.is_connected {
            let flow = k_f.min(k_b) * (p_f - p_b);
            fwd.set_input_signal(HOSE_INPUT_FLOW_TO_PIPE, -flow);
            bwd.set_input_signal(HOSE_INPUT_FLOW_TO_PIPE, flow);
        } else {
            // З роз'єднаних рукавів повітря виходить в атмосферу
            fwd.set_input_signal(HOSE_INPUT_FLOW_TO_PIPE, -k_f * p_f);
            bwd.set_input_signal(HOSE_INPUT_FLOW_TO_PIPE, -k_b * p_b);
        }

        if self.epb {
            self.epb_calc(fwd, bwd);
        }
    }

    fn epb_calc(&mut self, fwd: &mut dyn Device, bwd: &mut dyn Device) {
        let lines_f = fwd.output_signal(HOSE_OUTPUT_EPB_LINES_NUM);
        let lines_b = bwd.output_signal(HOSE_OUTPUT_EPB_LINES_NUM);
        let end = |lines: f64| BEGIN_OF_EPB_LINE_SIGNALS + lines as usize * SIZE_OF_SIGNALS_PER_EPB_LINE;
        let (end_f, end_b) = (end(lines_f), end(lines_b));

        let connected_end = if self.is_connected {
            let num = lines_f.min(lines_b);
            fwd.set_input_signal(HOSE_INPUT_EPB_CONNECTED_NUM, num);
            bwd.set_input_signal(HOSE_INPUT_EPB_CONNECTED_NUM, num);
            self.epb_connected_num = num as usize;
            let e = end(num);
            for i in BEGIN_OF_EPB_LINE_SIGNALS..e {
                fwd.set_input_signal(i, bwd.output_signal(i));
                bwd.set_input_signal(i, fwd.output_signal(i));
            }
            e
        } else {
            fwd.set_input_signal(HOSE_INPUT_EPB_CONNECTED_NUM, 0.0);
            bwd.set_input_signal(HOSE_INPUT_EPB_CONNECTED_NUM, 0.0);
            self.epb_connected_num = 0;
            BEGIN_OF_EPB_LINE_SIGNALS
        };

        // Нез'єднані контакти — нулі
        for i in connected_end..end_f {
            fwd.set_input_signal(i, 0.0);
        }
        for i in connected_end..end_b {
            bwd.set_input_signal(i, 0.0);
        }
    }
}

impl Joint for JointPneumoHose {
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
        self.connection_check(fwd, bwd);
        self.flow_calc(fwd, bwd);
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_bool("Joint", "initConnectionState") {
            self.is_connected = v;
        }
        self.ref_connected = self.is_connected;
        if let Some(v) = cfg.get_double("Joint", "LengthReserve") {
            self.length_reserve = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::pneumo_hose::{HoseState, PneumoHose};
    use device::DeviceId;

    struct Rig {
        devs: DeviceRegistry,
        joint: JointPneumoHose,
        a: DeviceId,
        b: DeviceId,
    }

    /// Два вагони впритул: передній (a) дивиться назад, задній (b) — вперед,
    /// між точками кріплення 1.0 м
    fn rig(joint: JointPneumoHose, epb: bool) -> Rig {
        let mut devs = DeviceRegistry::new();
        let mk = || if epb { PneumoHose::new_epb() } else { PneumoHose::new() };
        let a = devs.insert(Box::new(mk()));
        let b = devs.insert(Box::new(mk()));
        let mut joint = joint;
        joint.joint_mut().set_link(&mut devs, Some(a), FWD);
        joint.joint_mut().set_link(&mut devs, Some(b), BWD);
        // a — рукав задньої частини переднього вагона, b — передньої частини заднього
        devs.get_as_mut::<PneumoHose>(a).unwrap().set_vehicle_position(Vec3::new(0.0, 0.0, 0.0), Vec3::X, Vec3::Y, Vec3::Z);
        devs.get_as_mut::<PneumoHose>(b).unwrap().set_vehicle_position(Vec3::new(0.0, 1.0, 0.0), Vec3::X, Vec3::Y, Vec3::Z);
        Rig { devs, joint, a, b }
    }

    fn step_all(r: &mut Rig, n: usize) {
        let dt = 0.002;
        for i in 0..n {
            let t = i as f64 * dt;
            // спочатку пристрої виставляють виходи, потім з'єднання їх читає
            for id in [r.a, r.b] {
                r.devs.get_mut(id).unwrap().step(t, dt);
            }
            r.joint.step(t, dt, &mut r.devs);
        }
    }

    #[test]
    fn free_hoses_vent_to_atmosphere() {
        let mut r = rig(JointPneumoHose::new(), false);
        r.devs.get_as_mut::<PneumoHose>(r.a).unwrap().set_pressure(0.5);
        r.devs.get_as_mut::<PneumoHose>(r.b).unwrap().set_pressure(0.3);
        step_all(&mut r, 3);
        assert!(!r.joint.is_connected());
        let fa = r.devs.get_as::<PneumoHose>(r.a).unwrap().flow();
        let fb = r.devs.get_as::<PneumoHose>(r.b).unwrap().flow();
        assert!((fa + 0.5).abs() < 1e-9 && (fb + 0.3).abs() < 1e-9);
    }

    #[test]
    fn both_hoses_connect_and_equalize() {
        let mut r = rig(JointPneumoHose::new(), false);
        {
            let h = r.devs.get_as_mut::<PneumoHose>(r.a).unwrap();
            h.set_pressure(0.5);
            h.connect();
        }
        {
            let h = r.devs.get_as_mut::<PneumoHose>(r.b).unwrap();
            h.set_pressure(0.3);
            h.connect();
        }
        step_all(&mut r, 3000);
        assert!(r.joint.is_connected());
        assert!(r.devs.get_as::<PneumoHose>(r.a).unwrap().is_connected());
        assert!(r.devs.get_as::<PneumoHose>(r.b).unwrap().is_connected());
        // потік від високого тиску до низького; суми потоків дорівнюють нулю
        let fa = r.devs.get_as::<PneumoHose>(r.a).unwrap().flow();
        let fb = r.devs.get_as::<PneumoHose>(r.b).unwrap().flow();
        assert!(fa < 0.0 && fb > 0.0);
        assert!((fa + fb).abs() < 1e-12);
    }

    #[test]
    fn one_hose_command_pulls_free_neighbour_along() {
        // Рукав, що дивиться на з'єднання, шле сусідові REF_CONNECTED=1
        // (поки сума команд ≥ 0), і той сам повертається назустріч.
        let mut r = rig(JointPneumoHose::new(), false);
        r.devs.get_as_mut::<PneumoHose>(r.a).unwrap().connect();
        step_all(&mut r, 3000);
        assert!(r.joint.is_connected());
        assert!(r.devs.get_as::<PneumoHose>(r.b).unwrap().is_connected());
    }

    #[test]
    fn fixed_neighbour_is_unfixed_then_connected() {
        let mut r = rig(JointPneumoHose::new(), false);
        r.devs.get_as_mut::<PneumoHose>(r.b).unwrap().fix();
        step_all(&mut r, 3000);
        assert!(r.devs.get_as::<PneumoHose>(r.b).unwrap().is_fixed());
        r.devs.get_as_mut::<PneumoHose>(r.a).unwrap().connect();
        step_all(&mut r, 3000);
        // закріплений рукав спершу знімається з підвісу (state < Free ⇒ unfix),
        // наступним кроком — з'єднується
        assert!(r.joint.is_connected());
        assert!(!r.devs.get_as::<PneumoHose>(r.b).unwrap().is_fixed());
    }

    #[test]
    fn disconnect_command_releases_both() {
        let mut r = rig(JointPneumoHose::new(), false);
        for id in [r.a, r.b] {
            r.devs.get_as_mut::<PneumoHose>(id).unwrap().connect();
        }
        step_all(&mut r, 3000);
        assert!(r.joint.is_connected());
        r.devs.get_as_mut::<PneumoHose>(r.a).unwrap().set_external_state(0);
        step_all(&mut r, 20);
        assert!(!r.joint.is_connected());
        assert_eq!(r.devs.get_as::<PneumoHose>(r.b).unwrap().state(), HoseState::Free);
    }

    #[test]
    fn too_far_apart_cannot_connect_but_reserve_helps() {
        let mut r = rig(JointPneumoHose::new(), false);
        // рознесли на 3 м: 2·0.435 + 2·0.157 = 1.18 м — не дотягуються
        r.devs.get_as_mut::<PneumoHose>(r.b).unwrap().set_vehicle_position(Vec3::new(0.0, 3.0, 0.0), Vec3::X, Vec3::Y, Vec3::Z);
        for id in [r.a, r.b] {
            r.devs.get_as_mut::<PneumoHose>(id).unwrap().connect();
        }
        step_all(&mut r, 3000);
        assert!(!r.joint.is_connected());
        assert_eq!(r.devs.get_as::<PneumoHose>(r.a).unwrap().state(), HoseState::Free);

        // запас 5 м: рукави тягнуться, але не скидаються
        let mut j = JointPneumoHose::new();
        j.set_length_reserve(5.0);
        let mut r = rig(j, false);
        r.devs.get_as_mut::<PneumoHose>(r.b).unwrap().set_vehicle_position(Vec3::new(0.0, 3.0, 0.0), Vec3::X, Vec3::Y, Vec3::Z);
        for id in [r.a, r.b] {
            r.devs.get_as_mut::<PneumoHose>(id).unwrap().connect();
        }
        step_all(&mut r, 3000);
        assert!(r.joint.is_connected());
    }

    #[test]
    fn epb_lines_are_exchanged_only_when_connected() {
        let mut r = rig(JointPneumoHose::new_epb(), true);
        for (id, lines, v) in [(r.a, 2usize, 50.0), (r.b, 3usize, 60.0)] {
            let h = r.devs.get_as_mut::<PneumoHose>(id).unwrap();
            h.set_lines_number(lines);
            for l in 0..lines {
                h.set_voltage(l, v + l as f64);
            }
        }
        step_all(&mut r, 3);
        assert_eq!(r.devs.get_as::<PneumoHose>(r.a).unwrap().voltage(0), 0.0, "рукави роз'єднані");

        for id in [r.a, r.b] {
            r.devs.get_as_mut::<PneumoHose>(id).unwrap().connect();
        }
        step_all(&mut r, 3000);
        assert!(r.joint.is_connected());
        assert_eq!(r.joint.epb_connected_num(), 2, "min(2, 3)");
        let a = r.devs.get_as::<PneumoHose>(r.a).unwrap();
        let b = r.devs.get_as::<PneumoHose>(r.b).unwrap();
        assert_eq!(a.connected_lines_number(), 2);
        assert_eq!(a.voltage(0), 60.0);
        assert_eq!(a.voltage(1), 61.0);
        assert_eq!(b.voltage(0), 50.0);
        assert_eq!(b.voltage(2), 0.0, "третьої лінії в a нема");
    }

    #[test]
    fn plain_hoses_work_without_epb_everywhere() {
        // рукави без ЕПТ + звичайне з'єднання
        let mut r = rig(JointPneumoHose::new(), false);
        // рукави без ЕПТ + EPB-з'єднання: сигналів ліній немає, у C++ це був би
        // вихід за межі масиву, тут — нуль ліній і звичайні потоки
        let mut e = rig(JointPneumoHose::new_epb(), false);
        // змішана пара: EPB-рукав з'єднується зі звичайним
        let mut m = rig(JointPneumoHose::new_epb(), false);
        m.devs.remove(m.a);
        let mut epb = PneumoHose::new_epb();
        epb.set_vehicle_position(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z);
        epb.set_voltage(0, 50.0);
        let a2 = m.devs.insert(Box::new(epb));
        m.a = a2;
        m.joint.joint_mut().set_link(&mut m.devs, Some(a2), FWD);

        for rig in [&mut r, &mut e, &mut m] {
            for id in [rig.a, rig.b] {
                let h = rig.devs.get_as_mut::<PneumoHose>(id).unwrap();
                h.set_pressure(if id == rig.a { 0.5 } else { 0.3 });
                h.connect();
            }
            step_all(rig, 3000);
            assert!(rig.joint.is_connected());
            let fa = rig.devs.get_as::<PneumoHose>(rig.a).unwrap().flow();
            let fb = rig.devs.get_as::<PneumoHose>(rig.b).unwrap().flow();
            assert!(fa < 0.0 && fb > 0.0 && (fa + fb).abs() < 1e-12);
            assert_eq!(rig.joint.epb_connected_num(), 0);
            assert_eq!(rig.devs.get_as::<PneumoHose>(rig.b).unwrap().voltage(0), 0.0);
        }
    }

    #[test]
    fn init_state_from_config() {
        struct Cfg;
        impl ConfigReader for Cfg {
            fn load(&mut self, _: &std::path::Path) -> bool { true }
            fn get_string(&self, _: &str, f: &str) -> Option<String> {
                (f == "initConnectionState").then(|| "true".to_owned())
            }
            fn get_int(&self, _: &str, _: &str) -> Option<i32> { None }
            fn get_double(&self, _: &str, f: &str) -> Option<f64> { (f == "LengthReserve").then_some(0.2) }
        }
        let mut j = JointPneumoHose::new();
        j.load_config(&Cfg);
        assert!(j.is_connected());
        assert_eq!(j.length_reserve, 0.2);
    }
}
