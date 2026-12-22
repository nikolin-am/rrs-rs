//! Крани машиніста усл. № 394 і № 395. Порт C++ класу `BrakeCrane395`.
//!
//! Пневматично 394 і 395 однакові. 395 відрізняється лише контролером
//! керування ЕПТ («банкою») і ставиться на пасажирські локомотиви, 394 — на
//! вантажні.
//!
//! У RRS контролер ЕПТ представлений лише прапорцями `is_hold` / `is_brake`
//! крана: їх читає блок керування `EPBControl` на локомотиві (див.
//! vl60pk-step-brakes-epb.cpp). Сам ЕПТ (перетворювач, лінії, ЕВР 305)
//! живе поза краном. Тож одна модель обслуговує обидва крани, а локомотив
//! підключає ЕПТ лише якщо `model().has_ept_controller()`.
//!
//! Вектор стану: y[0] — тиск у зрівнювальному резервуарі (ЗР).

use device::brake_crane::{sounds, BrakeCrane, BrakeCraneBase, ER_PRESSURE};
use device::brake_device::BrakeDevice;
use device::device::{ConfigReader, Device, DeviceBase};
use common_headers::key_symbols::*;
use physics::math_funcs::{hs_p, nf, pf};
use common_headers::sound_signal::SoundState;
use device::timer::Timer;

const SECTION: &str = "Device";

//------------------------------------------------------------------------------
// Положення ручки
//------------------------------------------------------------------------------
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Position {
    I = 0,
    II = 1,
    III = 2,
    IV = 3,
    Va = 4,
    V = 5,
    VI = 6,
}

impl Position {
    pub const ALL: [Position; 7] = [
        Position::I,
        Position::II,
        Position::III,
        Position::IV,
        Position::Va,
        Position::V,
        Position::VI,
    ];

    pub fn name(self) -> &'static str {
        ["I", "II", "III", "IV", "Va", "V", "VI"][self as usize]
    }

    pub fn index(self) -> i32 {
        self as i32
    }
}

impl TryFrom<i32> for Position {
    type Error = i32;

    fn try_from(v: i32) -> Result<Self, i32> {
        usize::try_from(v)
            .ok()
            .and_then(|i| Self::ALL.get(i).copied())
            .ok_or(v)
    }
}

//------------------------------------------------------------------------------
// Модель крана
//------------------------------------------------------------------------------
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CraneModel {
    /// Усл. № 394 — вантажний, без контролера ЕПТ
    K394,
    /// Усл. № 395 — пасажирський, з контролером ЕПТ
    K395,
}

impl CraneModel {
    /// Чи є контролер керування ЕПТ
    pub fn has_ept_controller(self) -> bool {
        matches!(self, CraneModel::K395)
    }

    /// Ім'я конфігу за замовчуванням (для read_config)
    pub fn config_name(self) -> &'static str {
        match self {
            CraneModel::K394 => "krm394",
            CraneModel::K395 => "krm395",
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
pub struct BrakeCraneKrm {
    base: BrakeCraneBase,

    model: CraneModel,

    /// Коефіцієнт витоків із ЗР
    k_leak: f64,
    /// Зарядка ЗР з ГР у I та II положеннях
    k_charge: f64,
    /// Витрата з ЗР через стабілізатор у II положенні (ліквідація надзарядки)
    k_stab: f64,
    /// Розрядка ЗР у Va положенні
    k_va: f64,
    /// Розрядка ЗР у V положенні
    k_v: f64,
    /// Розрядка ЗР у VI положенні
    k_vi: f64,

    /// Коефіцієнт до різниці тисків ГМ і ЗР (умовний зрівнювальний поршень)
    a: f64,

    /// Зарядка ГМ з ГР у I положенні
    k_charge_bp: f64,
    /// Коефіцієнт до тиску імпульсної надзарядки при відпуску II положенням
    k_pulse_ii: f64,
    /// Підживлення ГМ з ГР від зрівнювального поршня
    k_feed: f64,
    /// Розрядка ГМ в атмосферу від зрівнювального поршня
    k_atm: f64,
    /// Розрядка ГМ у VI положенні
    k_vi_bp: f64,

    position: Position,

    // Коефіцієнти гучності
    kv_in: f64,
    kv_out: f64,
    kv_2: f64,
    kv_5: f64,

    inc_timer: Timer,
    dec_timer: Timer,
}

impl Default for BrakeCraneKrm {
    fn default() -> Self {
        let pos_delay = 0.3;

        let mut base = BrakeCraneBase::new();
        base.sounds[sounds::CHANGE_POS] = SoundState::default();
        base.sounds[sounds::ER_STAB] = SoundState::new(true, 0.0, 1.0);
        base.sounds[sounds::ER_FILL_FLOW] = SoundState::default();
        base.sounds[sounds::ER_DRAIN_FLOW] = SoundState::new(true, 0.0, 1.0);
        base.sounds[sounds::BP_FILL_FLOW] = SoundState::new(true, 0.0, 1.0);
        base.sounds[sounds::BP_DRAIN_FLOW] = SoundState::new(true, 0.0, 1.0);

        Self {
            base,
            model: CraneModel::K395,
            k_leak: 1.0e-6,
            k_charge: 1.0e-3,
            k_stab: 4.0e-6,
            k_va: 1.0e-4,
            k_v: 1.0e-3,
            k_vi: 1.5e-3,
            a: 0.8,
            k_charge_bp: 1.0e-1,
            k_pulse_ii: 2.0,
            k_feed: 4.0e-2,
            k_atm: 1.5e-2,
            k_vi_bp: 8.0e-2,
            position: Position::II,
            kv_in: 3.0,
            kv_out: 3.0,
            kv_2: 3.0e5,
            kv_5: 2.0,
            inc_timer: Timer::new(pos_delay),
            dec_timer: Timer::new(pos_delay),
        }
    }
}

impl BrakeCraneKrm {
    pub fn new(model: CraneModel) -> Self {
        Self {
            model,
            ..Self::default()
        }
    }

    pub fn model(&self) -> CraneModel {
        self.model
    }

    pub fn position(&self) -> Position {
        self.position
    }

    /// Аналог масиву pos[] з C++: 1.0 для поточного положення, 0.0 для решти.
    fn pos(&self, p: Position) -> f64 {
        if self.position == p { 1.0 } else { 0.0 }
    }

    /// Слот inc()
    fn inc(&mut self) {
        self.set_handle_position(self.position.index() + 1);
    }

    /// Слот dec()
    fn dec(&mut self) {
        self.set_handle_position(self.position.index() - 1);
    }
}

//------------------------------------------------------------------------------
// Device
//------------------------------------------------------------------------------
impl Device for BrakeCraneKrm {
    fn base(&self) -> &DeviceBase {
        &self.base.device
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base.device
    }

    fn pre_step(&mut self, _y: &mut [f64], _t: f64) {
        use Position::*;
        self.base.is_hold = matches!(self.position, III | IV);
        self.base.is_brake = matches!(self.position, Va | V | VI);
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], t: f64) {
        use Position::*;

        let p_er = y[ER_PRESSURE];
        let (p_fl, p_bp, p0) = (self.base.p_fl, self.base.p_bp, self.base.p0);

        // Витоки із ЗР
        let q_leak_er = -self.k_leak * p_er;

        // Зарядка ЗР з ГР у I положенні
        let q_charge_er = self.pos(I) * self.k_charge * (p_fl - p_er);

        // Зарядка ЗР з ГР до зарядного тиску в II положенні
        let q_train_er =
            self.pos(II) * (p0 - p_er).clamp(0.0, self.k_charge) * (p_fl - p_er);

        // Розрядка ЗР через стабілізатор
        let q_stab_er = -self.pos(II) * p_er.clamp(0.0, self.k_stab);

        // Розрядка ЗР у гальмівних положеннях
        let q_brake_er = -self.pos(Va) * self.k_va * p_er
            - self.pos(V) * self.k_v * p_er
            - self.pos(VI) * self.k_vi * p_er;

        // Додатковий тиск імпульсної надзарядки при відпуску II положенням
        let add_pressure = hs_p(p_fl - p0) * self.pos(II) * pf(p0 - p_er) * self.k_pulse_ii;

        // Умовне положення зрівнювального поршня
        let s1 = self.a * (p_er + add_pressure - p_bp);

        // Зарядка ГМ з ГР у I положенні
        let q_charge_bp = self.pos(I) * self.k_charge_bp * (p_fl - p_bp);

        // Керування ГМ від зрівнювального поршня в II, IV, Va та V положеннях
        let is_245a5 = if matches!(self.position, II | IV | Va | V) { 1.0 } else { 0.0 };

        // Підживлення ГМ з ГР від зрівнювального поршня
        let q_train_bp = is_245a5 * s1.clamp(0.0, self.k_feed) * (p_fl - p_bp);

        // Розрядка ГМ від зрівнювального поршня
        let q_brake_bp = is_245a5 * s1.clamp(-self.k_atm, 0.0) * p_bp;

        // Екстрена розрядка ГМ у VI положенні
        let q_emerg_bp = -self.k_vi_bp * p_bp * self.pos(VI);

        let b = &mut self.base;

        // Сумарний потік у живильну магістраль
        b.q_fl = -q_charge_er - q_train_er - q_charge_bp - q_train_bp;

        // Сумарний потік у гальмівну магістраль
        b.q_bp = q_charge_bp + q_train_bp + q_brake_bp + q_emerg_bp;

        // Сумарний потік у ЗР
        b.set_er_flow(q_leak_er + q_charge_er + q_train_er + q_stab_er + q_brake_er);

        let q_bp = b.q_bp;
        b.sounds[sounds::ER_STAB].volume = (self.kv_2 * nf(q_stab_er)) as f32;
        b.sounds[sounds::ER_DRAIN_FLOW].volume = (self.kv_5 * nf(q_brake_er).cbrt()) as f32;
        b.sounds[sounds::BP_FILL_FLOW].volume = (self.kv_in * pf(q_bp).cbrt()) as f32;
        b.sounds[sounds::BP_DRAIN_FLOW].volume = (self.kv_out * nf(q_bp).cbrt()) as f32;

        // BrakeCrane::ode_system
        b.ode_system(y, dydt, t);
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(v) = cfg.get_double(SECTION, "EqReservoirVolume").filter(|&v| v > 0.0) {
            self.base.v_er = v;
        }

        let fields: [(&str, &mut f64); 16] = [
            ("k_leak", &mut self.k_leak),
            ("k_charge", &mut self.k_charge),
            ("k_stab", &mut self.k_stab),
            ("k_Va", &mut self.k_va),
            ("k_V", &mut self.k_v),
            ("k_VI", &mut self.k_vi),
            ("A", &mut self.a),
            ("K_charge", &mut self.k_charge_bp),
            ("K_pulse_II", &mut self.k_pulse_ii),
            ("K_feed", &mut self.k_feed),
            ("K_atm", &mut self.k_atm),
            ("K_VI", &mut self.k_vi_bp),
            ("Kv_in", &mut self.kv_in),
            ("Kv_out", &mut self.kv_out),
            ("Kv_2", &mut self.kv_2),
            ("Kv_5", &mut self.kv_5),
        ];
        for (key, dst) in fields {
            if let Some(v) = cfg.get_double(SECTION, key) {
                *dst = v;
            }
        }
    }

    fn step_keys_control(&mut self, t: f64, dt: f64) {
        // Знімок стану клавіатури: позичання RefCell завершується тут,
        // до того як ми почнемо змінювати self.
        let keys = self.base.device.pressed_keys.as_ref();
        let dec_held = key_state(keys, KEY_SEMICOLON);
        let inc_held = key_state(keys, KEY_QUOTE);
        let direct = if is_only_alt(keys) {
            // C++ перевіряє 1..7 по черзі, тож при кількох натиснутих виграє остання
            [KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7]
                .iter()
                .rposition(|&k| key_state(keys, k))
        } else {
            None
        };

        for (held, timer) in [(dec_held, &mut self.dec_timer), (inc_held, &mut self.inc_timer)] {
            if held {
                if !timer.is_started() {
                    timer.start();
                }
            } else {
                timer.stop();
            }
        }

        // Замість сигналів process() -> слотів inc()/dec()
        if self.inc_timer.step(t, dt) {
            self.inc();
        }
        if self.dec_timer.step(t, dt) {
            self.dec();
        }

        if let Some(i) = direct {
            self.set_handle_position(i as i32);
        }
    }

    fn sound_state(&self, idx: usize) -> SoundState {
        self.base.sound_state(idx)
    }

    fn sound_signal(&self, idx: usize) -> f32 {
        self.base.sound_signal(idx)
    }
}

//------------------------------------------------------------------------------
// BrakeDevice
//------------------------------------------------------------------------------
impl BrakeDevice for BrakeCraneKrm {
    fn init(&mut self, p_bp: f64, _p_fl: f64) {
        self.set_y(ER_PRESSURE, p_bp);
    }
}

//------------------------------------------------------------------------------
// BrakeCrane
//------------------------------------------------------------------------------
impl BrakeCrane for BrakeCraneKrm {
    fn crane(&self) -> &BrakeCraneBase {
        &self.base
    }

    fn crane_mut(&mut self) -> &mut BrakeCraneBase {
        &mut self.base
    }

    /// Поза діапазоном I..VI або те саме положення — ігнорується.
    fn set_handle_position(&mut self, position: i32) {
        let Ok(p) = Position::try_from(position) else {
            return;
        };
        if p == self.position {
            return;
        }
        self.position = p;
        self.base.sounds[sounds::CHANGE_POS].play();
    }

    fn position_name(&self) -> &str {
        self.position.name()
    }

    fn handle_position(&self) -> f64 {
        f64::from(self.position.index())
    }
}

/// Аналог GET_MODULE(BrakeCrane395)
pub fn create() -> Box<dyn BrakeCrane> {
    Box::new(BrakeCraneKrm::new(CraneModel::K395))
}

//------------------------------------------------------------------------------
// Тести
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::HashSet;
    use std::rc::Rc;

    const DT: f64 = 0.01;

    /// Кран + умовна гальмівна магістраль об'ємом v_bp, ГР з постійним тиском.
    struct Rig {
        crane: BrakeCraneKrm,
        p_bp: f64,
        v_bp: f64,
        t: f64,
    }

    impl Rig {
        fn new() -> Self {
            let mut crane = BrakeCraneKrm::new(CraneModel::K395);
            crane.crane_mut().v_er = 0.02;
            crane.set_charge_pressure(0.5);
            crane.set_fl_pressure(0.9);
            Self { crane, p_bp: 0.0, v_bp: 0.1, t: 0.0 }
        }

        fn run(&mut self, seconds: f64) {
            for _ in 0..(seconds / DT).round() as usize {
                self.crane.set_bp_pressure(self.p_bp);
                self.crane.step(self.t, DT);
                self.p_bp += self.crane.bp_flow() / self.v_bp * DT;
                self.t += DT;
            }
        }
    }

    #[test]
    fn position_try_from() {
        assert_eq!(Position::try_from(4), Ok(Position::Va));
        assert_eq!(Position::try_from(7), Err(7));
        assert_eq!(Position::try_from(-1), Err(-1));
    }

    #[test]
    fn out_of_range_ignored() {
        let mut c = BrakeCraneKrm::new(CraneModel::K395);
        c.set_handle_position(42);
        c.set_handle_position(-1);
        assert_eq!(c.position(), Position::II);
        assert_eq!(c.position_name(), "II");
    }

    #[test]
    fn charge_in_ii() {
        let mut r = Rig::new();
        r.run(300.0);

        println!("II: ЗР = {:.4}, ГМ = {:.4}", r.crane.er_pressure(), r.p_bp);
        assert!((r.crane.er_pressure() - 0.5).abs() < 0.01);
        assert!((r.p_bp - r.crane.er_pressure()).abs() < 0.01);
        assert!(!r.crane.is_brake() && !r.crane.is_hold());
    }

    #[test]
    fn service_brake_then_hold() {
        let mut r = Rig::new();
        r.run(300.0);

        r.crane.set_handle_position(Position::V.index());
        r.run(3.0);
        let p_er_after_brake = r.crane.er_pressure();
        assert!(r.crane.is_brake());
        assert!(p_er_after_brake < 0.45);

        r.crane.set_handle_position(Position::IV.index());
        r.run(30.0);
        println!(
            "V 3 с → IV 30 с: ЗР = {:.4}, ГМ = {:.4}",
            r.crane.er_pressure(),
            r.p_bp
        );
        assert!(r.crane.is_hold());
        // У перекриші ЗР тримається (лише витоки)
        assert!((r.crane.er_pressure() - p_er_after_brake).abs() < 1e-3);
        // ГМ підтягується до ЗР зрівнювальним поршнем
        assert!((r.p_bp - r.crane.er_pressure()).abs() < 0.01);
    }

    #[test]
    fn emergency_vi_drains_bp() {
        let mut r = Rig::new();
        r.run(300.0);

        r.crane.set_handle_position(Position::VI.index());
        r.run(5.0);
        println!("VI 5 с: ЗР = {:.4}, ГМ = {:.4}", r.crane.er_pressure(), r.p_bp);
        assert!(r.p_bp < 0.05);
    }

    #[test]
    fn keys_inc_by_timer_and_alt_direct() {
        let keys = Rc::new(RefCell::new(HashSet::new()));
        let mut c = BrakeCraneKrm::new(CraneModel::K395);
        c.set_control(Some(keys.clone()), None);

        // Тримаємо «'» 1 с: спрацювання на 0.3, 0.6, 0.9 → II + 3 = Va
        keys.borrow_mut().insert(KEY_QUOTE);
        for i in 0..100 {
            c.step(i as f64 * DT, DT);
        }
        assert_eq!(c.position(), Position::Va);

        // Відпустили — далі не рухається
        keys.borrow_mut().clear();
        for i in 0..100 {
            c.step(i as f64 * DT, DT);
        }
        assert_eq!(c.position(), Position::Va);

        // Alt+1 → I
        keys.borrow_mut().extend([KEY_ALT, KEY_1]);
        c.step(0.0, DT);
        assert_eq!(c.position(), Position::I);

        // Ctrl+Alt+7 — не "тільки Alt", ігнорується
        keys.borrow_mut().clear();
        keys.borrow_mut().extend([KEY_CTRL, KEY_ALT, KEY_7]);
        c.step(0.0, DT);
        assert_eq!(c.position(), Position::I);
    }

    #[test]
    fn sound_volumes_follow_flows() {
        let mut r = Rig::new();
        r.run(300.0);
        r.crane.set_handle_position(Position::V.index());
        r.run(0.5);

        let er_drain = r.crane.crane().sounds[sounds::ER_DRAIN_FLOW].volume;
        let bp_drain = r.crane.crane().sounds[sounds::BP_DRAIN_FLOW].volume;
        let bp_fill = r.crane.crane().sounds[sounds::BP_FILL_FLOW].volume;
        assert!(er_drain > 0.0);
        assert!(bp_drain > 0.0);
        assert_eq!(bp_fill, 0.0);
    }
}
