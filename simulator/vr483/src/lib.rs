//! Повітророзподільник ВР483. Порт C++ `AirDist483`.
//!
//! Моделюються три камери: робоча (РК), золотникова (ЗК) і канали
//! додаткової розрядки (КДР); магістральна камера вважається рівною
//! тиску в гальмівній магістралі. Тиски — у МПа, об'єми — у м³.
//! Потоки між камерами рахуються в `pre_step`, ODE лише інтегрує їх.

use device::airdistributor::{AirDistributor, AirDistributorState};
use device::brake_device::BrakeDevice;
use device::{ConfigReader, Device, DeviceBase};
use physics::math_funcs::{hs_n, hs_p, pf};

// Камери (індекси y)
const RK: usize = 0;
const ZK: usize = 1;
const KDR: usize = 2;
const NUM_VOLUMES: usize = 3;

// Коефіцієнти перетоків через калібровані отвори
const K_SR_REFILL: usize = 0;
const K_PLUNGER: usize = 1;
const K_SOFTNESS: usize = 2;
const K_SIDE_HOLE: usize = 3;
const K_RK_PROFILE: usize = 4;
const K_MK_DISCHARGE: usize = 5;
const K_ZK_KDR_EXTRA: usize = 6;
const K_BC_PREFILL: usize = 7;
const K_BC_DISCHARGE: usize = 8;
const K_KDR_EXTRA: usize = 9;
const K_BC_FILL_FAST: usize = 10;
const K_BC_FILL_SLOW: usize = 11;
const K_MK_PLUNGER: usize = 12;
const NUM_COEFFS: usize = 13;

// Тиски, еквівалентні переміщенням мембран, клапанів і зусиллям пружин, МПа
const P_SOFTNESS: usize = 0;
const P_RK_PROFILE: usize = 1;
const P_MK_ZK_PLUNGER: usize = 2;
const P_ZK_RK_PLUNGER: usize = 3;
const P_ZK_DISCHARGE: usize = 4;
const P_MK_DISCHARGE: usize = 5;
const P_KDR_DISCHARGE: usize = 6;
const P_ZK_KDR_EXTRA: usize = 7;
const P_MK_KDR_EXTRA: usize = 8;
const P_KDR_EXTRA: usize = 9;
const P_RK_ZK_SHUTOFF: usize = 10;
const P_BC_FILL_BEGIN: usize = 11;
const P_BC_FILL_SLOW: usize = 12;
const P_BC_FILL_MAX: usize = 13;
const P_SPRING_MAIN_BEGIN: usize = 14;
const P_SPRING_MAIN_MAX: usize = 15;
const P_SPRING_LOAD_BEGIN: usize = 16;
const P_SPRING_LOAD_MAX: usize = 17;
const NUM_PRESSURES: usize = 18;

// Коефіцієнти чутливості для дроселювання потоків
const A_SR_REFILL: usize = 0;
const A_PLUNGER: usize = 1;
const A_SOFTNESS: usize = 2;
const A_ZK_DISCHARGE: usize = 3;
const A_MK_DISCHARGE: usize = 4;
const A_ZK_KDR_EXTRA: usize = 5;
const A_KDR_DISCHARGE: usize = 6;
const A_DIFF_BC_FILL: usize = 7;
const A_DIFF_BC_EMPTY: usize = 8;
const NUM_SENSITIVITY: usize = 9;

pub struct AirDist483 {
    base: DeviceBase,
    ad: AirDistributorState,
    /// Режим профілю колії: 0 — гірський, 1 — рівнинний
    switch_profile: i32,
    /// Завантаженість: 0 — порожній, 1 — середній, 2 — навантажений
    switch_payload: i32,
    v: [f64; NUM_VOLUMES],
    q: [f64; NUM_VOLUMES],
    k: [f64; NUM_COEFFS],
    p: [f64; NUM_PRESSURES],
    a: [f64; NUM_SENSITIVITY],
}

impl Default for AirDist483 {
    fn default() -> Self {
        Self::new()
    }
}

impl AirDist483 {
    pub fn new() -> Self {
        let mut base = DeviceBase::new();
        base.memory_alloc(NUM_VOLUMES);
        Self {
            base,
            ad: AirDistributorState::default(),
            switch_profile: 1,
            switch_payload: 1,
            v: [0.006, 0.0045, 0.0005],
            q: [0.0; NUM_VOLUMES],
            k: [0.00013, 0.00003, 0.00005, 0.00020, 0.00002, 0.004, 0.001, 0.001, 0.001, 0.00004, 0.012, 0.004, 0.0],
            p: [
                0.350, 0.250, 0.009, 0.008, -0.008, -0.009, -0.012, -0.013, 0.200, 0.350, 0.025, 0.030, 0.040, 0.120,
                0.060, 0.180, 0.010, 0.230,
            ],
            a: [50.0, 8.0, 200.0, 200.0, 5.0, 100.0, 100.0, 2.0, 10.0],
        }
    }

    pub fn set_switch_profile(&mut self, v: i32) {
        self.switch_profile = v;
    }

    pub fn set_switch_payload(&mut self, v: i32) {
        self.switch_payload = v;
    }

    /// Тиск у камері: 0 — РК, 1 — ЗК, 2 — КДР
    pub fn chamber_pressure(&self, idx: usize) -> f64 {
        self.y(idx)
    }
}

impl Device for AirDist483 {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    /// Розрахунок перетоків повітря між елементами розподільника
    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        let (k, p, a) = (&self.k, &self.p, &self.a);
        let (p_bp, p_bc, p_sr) = (self.ad.p_bp, self.ad.p_bc, self.ad.p_sr);

        // Положення діафрагми: різниця тисків МК і ЗК
        let poz_d = p_bp - y[ZK];
        // Положення головного поршня: різниця тисків РК і ЗК
        let poz_gp = y[RK] - y[ZK];

        // ---- Зарядка / відпуск ----
        // ГМ → ЗР через зворотний клапан
        let q_bp_sr = (a[A_SR_REFILL] * (p_bp - p_sr)).clamp(0.0, 1.0) * k[K_SR_REFILL];
        // МК ↔ ЗК через плунжер
        let q_mk_zk_pl = hs_p(poz_d - p[P_MK_ZK_PLUNGER])
            * (a[A_PLUNGER] * (p_bp - y[ZK])).clamp(-1.0, 1.0)
            * (k[K_PLUNGER] + k[K_MK_PLUNGER]);
        // МК ↔ ЗК через клапан м'якості
        let q_mk_zk_km = hs_p(y[ZK] - y[KDR] - p[P_SOFTNESS])
            * (a[A_SOFTNESS] * (p_bp - y[ZK])).clamp(-1.0, 1.0)
            * k[K_SOFTNESS];
        // ЗК ↔ РК через корпус головного поршня
        let q_zk_rk_gp = hs_n(poz_gp - p[P_RK_ZK_SHUTOFF]) * (y[ZK] - y[RK]) * k[K_SIDE_HOLE];
        // Діафрагма режиму профілю в рівнинному режимі
        let is_flat = f64::from(self.switch_profile) * hs_p(y[RK] - p[P_RK_PROFILE]);
        // ЗК ↔ РК через плунжер і діафрагму профілю
        let q_zk_rk_pd = is_flat
            * hs_p(poz_d - p[P_ZK_RK_PLUNGER])
            * (a[A_PLUNGER] * (y[ZK] - y[RK])).clamp(-1.0, 1.0)
            * k[K_RK_PROFILE];
        // МК ↔ РК через плунжер і діафрагму профілю
        let q_mk_rk_pd = is_flat
            * hs_p(poz_d - p[P_MK_ZK_PLUNGER])
            * (a[A_PLUNGER] * (p_bp - y[RK])).clamp(-1.0, 1.0)
            * (k[K_RK_PROFILE] + k[K_MK_PLUNGER]);

        // ---- Гальмування ----
        // ЗК → КДР при м'якій розрядці через плунжер
        let q_zk_kdr_pl = (a[A_ZK_DISCHARGE] * (p[P_ZK_DISCHARGE] - poz_d)).clamp(0.0, 1.0) * (y[ZK] - p_bp) * k[K_PLUNGER];
        // МК → КДР при додатковій розрядці
        let q_mk_kdr_dop = hs_p(p[P_MK_DISCHARGE] - poz_d)
            * (a[A_MK_DISCHARGE] * (p_bp - y[KDR] - p[P_MK_KDR_EXTRA])).clamp(0.0, 1.0)
            * (p_bp - y[KDR])
            * k[K_MK_DISCHARGE];
        // ЗК → КДР при додатковій розрядці
        let q_zk_kdr_dop =
            (a[A_ZK_KDR_EXTRA] * (p[P_ZK_KDR_EXTRA] - poz_d)).clamp(0.0, 1.0) * (y[ZK] - y[KDR]) * k[K_ZK_KDR_EXTRA];
        // КДР → ГЦ (попереднє наповнення)
        let q_kdr_bc = hs_p(p[P_BC_FILL_BEGIN] - poz_gp) * (y[KDR] - p_bc) * k[K_BC_PREFILL];
        // КДР → атмосфера через осьовий канал зрівняльного поршня
        let q_kdr_atm = hs_p(p[P_BC_FILL_BEGIN] - poz_gp) * y[KDR] * k[K_BC_DISCHARGE];
        // КДР → атмосфера через атмосферний клапан
        let q_kdr_atm_dop = (a[A_KDR_DISCHARGE] * (pf(p[P_KDR_DISCHARGE] - poz_d) + pf(y[KDR] - p[P_KDR_EXTRA]))).min(1.0)
            * y[KDR]
            * k[K_KDR_EXTRA];

        // ---- Зрівняльний поршень ----
        let poz_up = ((poz_gp - p[P_BC_FILL_BEGIN]) / (p[P_BC_FILL_MAX] - p[P_BC_FILL_BEGIN])).clamp(0.0, 1.0);
        let poz_up_g = pf(poz_up - (1.0 - f64::from(self.switch_payload) / 2.0));
        let p_up = p[P_SPRING_MAIN_BEGIN] + poz_up * (p[P_SPRING_MAIN_MAX] - p[P_SPRING_MAIN_BEGIN]);
        let p_up_g = p[P_SPRING_LOAD_BEGIN] + poz_up_g * (p[P_SPRING_LOAD_MAX] - p[P_SPRING_LOAD_BEGIN]);

        // ---- ГЦ ----
        let d_p_bc = p_up + p_up_g - p_bc;
        let d_p_bc_fill = (a[A_DIFF_BC_FILL] * d_p_bc).clamp(0.0, 1.0);
        let d_p_bc_empty = (-a[A_DIFF_BC_EMPTY] * d_p_bc).clamp(0.0, 1.0);
        let q_bc_atm = d_p_bc_empty.max(hs_n(poz_gp - p[P_BC_FILL_BEGIN])) * p_bc * k[K_BC_DISCHARGE];
        let q_sr_bc_fast = d_p_bc_fill
            * hs_p(poz_gp - p[P_BC_FILL_BEGIN])
            * hs_n(poz_gp - p[P_BC_FILL_SLOW])
            * (p_sr - p_bc)
            * k[K_BC_FILL_FAST];
        let q_sr_bc_slow = d_p_bc_fill * hs_p(poz_gp - p[P_BC_FILL_SLOW]) * (p_sr - p_bc) * k[K_BC_FILL_SLOW];

        self.q[RK] = q_zk_rk_gp + q_zk_rk_pd + q_mk_rk_pd;
        self.q[ZK] = q_mk_zk_pl + q_mk_zk_km - q_zk_rk_gp - q_zk_rk_pd - q_zk_kdr_pl - q_zk_kdr_dop;
        self.q[KDR] = q_zk_kdr_pl + q_mk_kdr_dop + q_zk_kdr_dop - q_kdr_atm - q_kdr_atm_dop - q_kdr_bc;

        self.ad.q_bc = q_kdr_bc + q_sr_bc_fast + q_sr_bc_slow - q_bc_atm;
        self.ad.q_sr = q_bp_sr - q_sr_bc_fast - q_sr_bc_slow;
        self.ad.q_bp = -q_bp_sr - q_mk_zk_pl - q_mk_zk_km - q_mk_rk_pd - q_mk_kdr_dop;
    }

    fn ode_system(&mut self, _y: &[f64], dydt: &mut [f64], _t: f64) {
        for ((d, q), v) in dydt.iter_mut().zip(&self.q).zip(&self.v) {
            *d = q / v;
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        const SEC: &str = "Device";
        // `load_configuration` перевиділяє стан за `Order`; потрібні три камери
        if self.base.y.len() < NUM_VOLUMES {
            self.base.memory_alloc(NUM_VOLUMES);
        }
        if let Some(v) = cfg.get_int(SEC, "switchProfile") {
            self.switch_profile = v;
        }
        if let Some(v) = cfg.get_int(SEC, "switchPayload") {
            self.switch_payload = v;
        }
        for (i, v) in self.v.iter_mut().enumerate() {
            if let Some(x) = cfg.get_double(SEC, &format!("v{i}")).filter(|&x| x > 0.0) {
                *v = x;
            }
        }
        for (i, k) in self.k.iter_mut().enumerate() {
            if let Some(x) = cfg.get_double(SEC, &format!("k{i}")) {
                *k = x;
            }
        }
        for (i, p) in self.p.iter_mut().enumerate() {
            if let Some(x) = cfg.get_double(SEC, &format!("p{i}")) {
                *p = x;
            }
        }
        for (i, a) in self.a.iter_mut().enumerate() {
            if let Some(x) = cfg.get_double(SEC, &format!("A{i}")) {
                *a = x;
            }
        }
    }
}

impl BrakeDevice for AirDist483 {
    fn init(&mut self, p_bp: f64, _p_fl: f64) {
        self.set_y(RK, p_bp);
        self.set_y(ZK, p_bp);
        self.set_y(KDR, 0.0);
    }
}

impl AirDistributor for AirDist483 {
    fn ad(&self) -> &AirDistributorState {
        &self.ad
    }
    fn ad_mut(&mut self) -> &mut AirDistributorState {
        &mut self.ad
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Вагон: ГМ задається ззовні, ЗР і ГЦ — прості ємності
    struct Rig {
        d: AirDist483,
        p_bp: f64,
        p_sr: f64,
        p_bc: f64,
        t: f64,
    }

    const V_SR: f64 = 0.078;
    const V_BC: f64 = 0.0132;

    impl Rig {
        fn new(p: f64) -> Self {
            let mut d = AirDist483::new();
            d.init(p, 0.0);
            Self { d, p_bp: p, p_sr: p, p_bc: 0.0, t: 0.0 }
        }

        fn run(&mut self, seconds: f64, bp_rate: impl Fn(f64) -> f64) {
            let dt = 0.005;
            for _ in 0..(seconds / dt) as usize {
                self.p_bp = bp_rate(self.t);
                self.d.set_bp_pressure(self.p_bp);
                self.d.set_sr_pressure(self.p_sr);
                self.d.set_bc_pressure(self.p_bc);
                self.d.step(self.t, dt);
                self.p_sr += self.d.sr_flow() / V_SR * dt;
                self.p_bc += self.d.bc_flow() / V_BC * dt;
                self.t += dt;
            }
        }
    }

    #[test]
    fn equilibrium_has_no_flows() {
        let mut r = Rig::new(0.5);
        r.run(5.0, |_| 0.5);
        assert!(r.d.bp_flow().abs() < 1e-9, "{}", r.d.bp_flow());
        assert!(r.p_bc.abs() < 1e-6);
        assert!((r.d.chamber_pressure(0) - 0.5).abs() < 1e-4);
    }

    #[test]
    fn service_reduction_fills_brake_cylinder() {
        let mut r = Rig::new(0.5);
        // ступінь гальмування 0.06 МПа за 3 секунди
        r.run(60.0, |t| if t < 3.0 { 0.5 - 0.02 * t } else { 0.44 });
        assert!(r.p_bc > 0.05, "ГЦ має наповнитись: {}", r.p_bc);
        assert!(r.p_bc < 0.3);
        assert!(r.p_sr < 0.5, "ЗР віддає повітря в ГЦ");
    }

    #[test]
    fn release_empties_brake_cylinder() {
        let mut r = Rig::new(0.5);
        r.run(60.0, |t| if t < 3.0 { 0.5 - 0.02 * t } else { 0.44 });
        let braked = r.p_bc;
        let t0 = r.t;
        r.run(120.0, |t| if t - t0 < 3.0 { 0.44 + 0.02 * (t - t0) } else { 0.5 });
        assert!(r.p_bc < braked * 0.1, "відпуск: {} → {}", braked, r.p_bc);
        assert!((r.p_sr - 0.5).abs() < 0.02, "ЗР дозаряджається: {}", r.p_sr);
    }

    #[test]
    fn deeper_reduction_gives_higher_pressure() {
        let go = |dp: f64| {
            let mut r = Rig::new(0.5);
            r.run(80.0, |t| if t < 3.0 { 0.5 - dp / 3.0 * t } else { 0.5 - dp });
            r.p_bc
        };
        assert!(go(0.09) > go(0.05));
    }

    #[test]
    fn payload_switch_raises_pressure() {
        let go = |payload: i32| {
            let mut r = Rig::new(0.5);
            r.d.set_switch_payload(payload);
            r.run(80.0, |t| if t < 3.0 { 0.5 - 0.1 / 3.0 * t } else { 0.4 });
            r.p_bc
        };
        let (empty, loaded) = (go(0), go(2));
        assert!(loaded > empty, "гружений режим дає більший тиск: {empty} < {loaded}");
    }

    #[test]
    fn emergency_drop_of_bp_is_followed_by_max_pressure() {
        let mut r = Rig::new(0.5);
        r.run(5.0, |t| if t < 1.0 { 0.5 * (1.0 - t) } else { 0.0 });
        r.run(60.0, |_| 0.0);
        assert!(r.p_bc > 0.25 && r.p_bc < 0.42, "екстрене на середньому режимі: {}", r.p_bc);
    }

    #[test]
    fn config_overrides() {
        struct Cfg;
        impl ConfigReader for Cfg {
            fn load(&mut self, _: &std::path::Path) -> bool { true }
            fn get_string(&self, _: &str, _: &str) -> Option<String> { None }
            fn get_int(&self, _: &str, f: &str) -> Option<i32> { (f == "switchPayload").then_some(2) }
            fn get_double(&self, _: &str, f: &str) -> Option<f64> {
                match f { "v0" => Some(0.01), "v1" => Some(-1.0), "k5" => Some(0.5), "p17" => Some(0.3), "A8" => Some(7.0), _ => None }
            }
        }
        let mut d = AirDist483::new();
        d.load_config(&Cfg);
        assert_eq!(d.switch_payload, 2);
        assert_eq!(d.v, [0.01, 0.0045, 0.0005], "об'єм ≤ 0 ігнорується");
        assert_eq!(d.k[5], 0.5);
        assert_eq!(d.p[17], 0.3);
        assert_eq!(d.a[8], 7.0);
    }
}
