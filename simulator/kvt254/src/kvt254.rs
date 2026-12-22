//! Кран допоміжного гальма локомотива усл. № 254. Порт C++ класу `LocoCrane254`.
//!
//! Вектор стану:
//!   y[0] — тиск над перемикальним поршнем (камера V1)
//!   y[1] — тиск у міжпоршневому просторі з камерою 0.3 л (V3)
//!
//! Дві функції крана:
//!   1. Пряме керування: поворот ручки задає тиск у ГЦ локомотива.
//!   2. Повторювач: тиск з імпульсної магістралі (від повітророзподільника)
//!      через перемикальний поршень і камеру 0.3 л теж задає тиск у ГЦ.
//!      Рух ручки в положення відпуску (pos < 0) скидає камеру V1 і відпускає
//!      гальма локомотива при загальмованому поїзді.

use device::brake_device::BrakeDevice;
use device::device::{ConfigReader, Device, DeviceBase};
use common_headers::key_symbols::*;
use device::loco_crane::{sounds, LocoCrane, LocoCraneBase};
use physics::math_funcs::{hs_n, nf, pf};
use common_headers::sound_signal::SoundState;

const SECTION: &str = "Device";

/// Тиск над перемикальним поршнем
const P1_PRESSURE: usize = 0;
/// Тиск у міжпоршневому просторі та камері 0.3 л
const P3_PRESSURE: usize = 1;
/// Порядок системи
const ORDER: usize = 2;

/// Кількість фіксованих положень (канавок)
const NUM_STEPS: usize = 5;

pub struct LocoCrane254 {
    base: LocoCraneBase,

    /// Об'єм камери над перемикальним поршнем
    v1: f64,
    /// Об'єм міжпоршневого простору з камерою 0.3 л
    v3: f64,
    /// Різниця тисків, від якої спрацьовує перемикальний поршень
    p_switch: f64,

    min_pos: f64,
    max_pos: f64,
    /// Швидкість руху ручки від клавіш, 1/с
    pos_duration: f64,
    /// Номер канавки (лише для звуку перемикання)
    pos_num: usize,

    /// Положення канавок ручки
    positions: [f64; NUM_STEPS],
    /// Тиски ступенів у фіксованих положеннях, МПа
    step_pressures: [f64; NUM_STEPS],

    /// Коефіцієнти потоків K1..K5 (індекс 0 не використовується, як у C++)
    k_flow: [f64; 6],
    /// Коефіцієнти k1..k2 (індекс 0 не використовується)
    k_gain: [f64; 3],

    /// Перемикальний поршень відключив камеру V1 від ІМ (після відпуску ручкою)
    switched_off: bool,
    /// Логіка поршня як у C++: відключення від будь-якого перепаду > ps,
    /// зокрема від миттєвого стрибка тиску в ІМ (конфіг: <LegacySwitch>1</LegacySwitch>)
    legacy_switch: bool,
}

impl Default for LocoCrane254 {
    fn default() -> Self {
        let mut base = LocoCraneBase::new();
        // У C++ порядок береться лише з XML (<Order>2</Order>)
        base.device.memory_alloc(ORDER);

        base.sounds[sounds::CHANGE_POS] = SoundState::default();
        base.sounds[sounds::BC_FILL_FLOW] = SoundState::new(true, 0.0, 1.0);
        base.sounds[sounds::BC_DRAIN_FLOW] = SoundState::new(true, 0.0, 1.0);

        let max_pos = 1.0;
        base.pos = max_pos;

        let positions = [0.0, 0.325, 0.5, 0.752, 1.0];

        // Значення за замовчуванням узяті з cfg/devices/kvt254.xml, а не з
        // C++ конструктора: там K і k — нулі (кран без конфігу мертвий),
        // а p_switch = 0.1 замість 0.01, з яким відпуск локомотива не працює.
        // C++ конструктор: V3 = 3.5e-4, p_switch = 0.1, min_pos = -0.05.
        Self {
            base,
            v1: 1e-4,
            v3: 3e-4,
            p_switch: 0.01,
            min_pos: -0.03,
            max_pos,
            pos_duration: 1.0,
            pos_num: position_number(max_pos, &positions),
            positions,
            step_pressures: [0.0, 0.13, 0.20, 0.30, 0.40],
            k_flow: [0.0, 4.0e-3, 6.0e-3, 5.0e-3, 4.0e-4, 1.0e-4],
            k_gain: [0.0, 0.4, 20.0],
            switched_off: false,
            legacy_switch: false,
        }
    }
}

/// Номер канавки за положенням ручки (лише для звуків)
fn position_number(pos: f64, positions: &[f64; NUM_STEPS]) -> usize {
    if pos <= 0.0 {
        return 0;
    }
    if pos >= 1.0 {
        return NUM_STEPS - 1;
    }
    positions
        .windows(2)
        .rposition(|w| pos > w[0] && pos <= w[1])
        .unwrap_or(0)
}

impl LocoCrane254 {
    pub fn new() -> Self {
        Self::default()
    }

    fn step_sound(&mut self) {
        let q_bc = self.base.q_bc;
        self.base.sounds[sounds::BC_FILL_FLOW].volume = (pf(q_bc) * 500.0) as f32;
        self.base.sounds[sounds::BC_DRAIN_FLOW].volume = (nf(q_bc) * 500.0) as f32;
    }
}

//------------------------------------------------------------------------------
// Device
//------------------------------------------------------------------------------
impl Device for LocoCrane254 {
    fn base(&self) -> &DeviceBase {
        &self.base.device
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base.device
    }

    /// Стан перемикального поршня з гістерезисом (якщо не legacy):
    ///   - відключається лише під час відпуску ручкою (або release()),
    ///     коли тиск в ІМ перевищує тиск над поршнем більше ніж на ps;
    ///   - підключається назад, коли перепад падає нижче ps
    ///     (як правило — при відпуску поїзда, коли ІМ спорожнюється).
    /// Так стрибок тиску в ІМ без дій машиніста більше не відключає поршень.
    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        if self.legacy_switch {
            return;
        }

        let dp_1 = self.base.p_il - y[P1_PRESSURE];
        let releasing = hs_n(self.base.pos) + self.base.is_release > 0.0;

        if self.switched_off {
            if dp_1 < self.p_switch {
                self.switched_off = false;
            }
        } else if releasing && dp_1 > self.p_switch {
            self.switched_off = true;
        }
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        let [_, k1, k2] = self.k_gain;
        let [_, kf1, kf2, kf3, kf4, kf5] = self.k_flow;
        let b = &mut self.base;

        // Тиск, що задається поворотом ручки
        let p_handle = k1 * pf(b.pos);

        // Тиск, що задається зрівнювальним органом крана
        let p_ur = p_handle.max(y[P3_PRESSURE]);
        let dp_ur = k2 * (p_ur - b.p_bc);

        // З живильної магістралі в магістраль ГЦ
        let q_fl_bc = kf1 * dp_ur.clamp(0.0, 1.0) * pf(b.p_fl - b.p_bc);
        // Розрядка магістралі ГЦ в атмосферу
        let q_bc_atm = kf2 * (-dp_ur).clamp(0.0, 1.0) * b.p_bc;

        // Повторювальна схема
        let dp_1 = b.p_il - y[P1_PRESSURE];
        let u_switch = if self.legacy_switch {
            hs_n(dp_1 - self.p_switch)
        } else if self.switched_off {
            0.0
        } else {
            1.0
        };
        let u_release = hs_n(b.pos) + b.is_release;

        // Наповнення камери над перемикальним поршнем з ІМ
        let q_il_1 = kf3 * dp_1 * u_switch;
        // Розрядка камери над перемикальним поршнем в атмосферу
        let q_1_atm = kf4 * y[P1_PRESSURE] * u_release;
        // Перетік з камери над поршнем у міжпоршневий простір
        let q_1_3 = kf5 * (y[P1_PRESSURE] - y[P3_PRESSURE]);

        b.q_fl = -q_fl_bc;
        b.q_bc = q_fl_bc - q_bc_atm;
        b.q_il = -q_il_1;

        dydt[P1_PRESSURE] = (q_il_1 - q_1_3 - q_1_atm) / self.v1;
        dydt[P3_PRESSURE] = q_1_3 / self.v3;
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if self.base.device.y.len() < ORDER {
            self.base.device.memory_alloc(ORDER);
        }

        for (i, dst) in self.k_flow.iter_mut().enumerate().skip(1) {
            if let Some(v) = cfg.get_double(SECTION, &format!("K{i}")) {
                *dst = v;
            }
        }
        for (i, dst) in self.k_gain.iter_mut().enumerate().skip(1) {
            if let Some(v) = cfg.get_double(SECTION, &format!("k{i}")) {
                *dst = v;
            }
        }

        let fields: [(&str, &mut f64); 6] = [
            ("V1", &mut self.v1),
            ("Vpz", &mut self.v3),
            ("ps", &mut self.p_switch),
            ("MinPos", &mut self.min_pos),
            ("MaxPos", &mut self.max_pos),
            ("PosDuration", &mut self.pos_duration),
        ];
        for (key, dst) in fields {
            if let Some(v) = cfg.get_double(SECTION, key) {
                *dst = v;
            }
        }

        if let Some(v) = cfg.get_int(SECTION, "LegacySwitch") {
            self.legacy_switch = v != 0;
        }

        // У C++ відсутній чи короткий рядок мовчки дає нулі, а потім
        // ділення на max_step = 0 у step_keys_control. Тут приймаємо лише
        // повний і коректний набір, інакше лишаємо значення за замовчуванням.
        if let Some(s) = cfg.get_string(SECTION, "StepPressures") {
            let parsed: Result<Vec<f64>, _> = s.split_whitespace().map(str::parse).collect();
            match parsed {
                Ok(v) if v.len() == NUM_STEPS && v[NUM_STEPS - 1] > 0.0 => {
                    self.step_pressures.copy_from_slice(&v);
                }
                _ => {
                    log::error!("kvt254: некоректний StepPressures: {s:?}");
                }
            }
        }
    }

    fn step_keys_control(&mut self, _t: f64, dt: f64) {
        let keys = self.base.device.pressed_keys.as_ref();
        let release_held = key_state(keys, KEY_LEFTBRACKET);
        let brake_held = key_state(keys, KEY_RIGHTBRACKET);
        let direct = if is_only_alt(keys) {
            // Як у C++: при кількох натиснутих виграє остання в списку
            [KEY_8, KEY_9, KEY_0, KEY_MINUS, KEY_EQUALS]
                .iter()
                .rposition(|&k| key_state(keys, k))
        } else {
            None
        };

        let pos = self.base.pos;
        let mut new_pos = if release_held {
            // Безперервний рух ручки в бік відпуску
            (pos - self.pos_duration * dt).max(self.min_pos)
        } else if pos < 0.0 && self.base.is_release == 0.0 {
            // Повернення пружиною з відпускного положення
            0.0
        } else if brake_held {
            // Безперервний рух ручки в бік гальмування
            (pos + self.pos_duration * dt).min(self.max_pos)
        } else {
            pos
        };

        // Дискретний рух ручки від клавіш Alt+8..=
        if let Some(i) = direct {
            new_pos = self.step_pressures[i] / self.step_pressures[NUM_STEPS - 1];
        }

        self.set_handle_position(new_pos);
        self.step_sound();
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
impl BrakeDevice for LocoCrane254 {
    /// У C++ порожній. Тут камери повторювача одразу виставляються на тиск ІМ,
    /// щоб старт уже загальмованим не залежав від темпу наповнення камер.
    /// Тиск ІМ треба задати до виклику: `set_il_pressure(p)`, потім `init(..)`.
    fn init(&mut self, _p_bp: f64, _p_fl: f64) {
        let p_il = self.base.p_il;
        self.set_y(P1_PRESSURE, p_il);
        self.set_y(P3_PRESSURE, p_il);
        self.switched_off = false;
    }
}

//------------------------------------------------------------------------------
// LocoCrane
//------------------------------------------------------------------------------
impl LocoCrane for LocoCrane254 {
    fn loco_crane(&self) -> &LocoCraneBase {
        &self.base
    }

    fn loco_crane_mut(&mut self) -> &mut LocoCraneBase {
        &mut self.base
    }

    fn set_handle_position(&mut self, position: f64) {
        self.base.pos = position.clamp(self.min_pos, self.max_pos);

        let new_pos_num = position_number(self.base.pos, &self.positions);
        if new_pos_num != self.pos_num {
            self.pos_num = new_pos_num;
            self.base.sounds[sounds::CHANGE_POS].play();
        }
    }

    fn handle_position(&self) -> f64 {
        self.base.pos.clamp(self.min_pos, self.max_pos)
    }

    fn handle_shift(&self) -> f64 {
        self.base.pos.clamp(0.0, self.max_pos)
    }
}

/// Аналог GET_MODULE(LocoCrane254)
pub fn create() -> Box<dyn LocoCrane> {
    Box::new(LocoCrane254::new())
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
    /// Умовний об'єм магістралі ГЦ локомотива
    const V_BC: f64 = 0.01;

    struct Rig {
        crane: LocoCrane254,
        keys: Rc<RefCell<HashSet<u16>>>,
        p_bc: f64,
        p_il: f64,
        t: f64,
    }

    impl Rig {
        fn new() -> Self {
            let keys = Rc::new(RefCell::new(HashSet::new()));
            let mut crane = LocoCrane254::new();
            crane.set_control(Some(keys.clone()), None);
            crane.set_fl_pressure(0.9);
            Self { crane, keys, p_bc: 0.0, p_il: 0.0, t: 0.0 }
        }

        fn press(&self, k: &[u16]) {
            let mut s = self.keys.borrow_mut();
            s.clear();
            s.extend(k);
        }

        /// `il_rate` — темп зміни тиску в ІМ, МПа/с (як від повітророзподільника)
        fn run(&mut self, seconds: f64, il_target: f64, il_rate: f64) {
            for _ in 0..(seconds / DT).round() as usize {
                let d = (il_target - self.p_il).clamp(-il_rate * DT, il_rate * DT);
                self.p_il += d;

                self.crane.set_bc_pressure(self.p_bc);
                self.crane.set_il_pressure(self.p_il);
                self.crane.step(self.t, DT);
                self.p_bc += self.crane.bc_flow() / V_BC * DT;
                self.t += DT;
            }
        }
    }

    #[test]
    fn groove_numbers() {
        let p = [0.0, 0.325, 0.5, 0.752, 1.0];
        assert_eq!(position_number(-0.03, &p), 0);
        assert_eq!(position_number(0.2, &p), 0);
        assert_eq!(position_number(0.4, &p), 1);
        assert_eq!(position_number(0.6, &p), 2);
        assert_eq!(position_number(0.9, &p), 3);
        assert_eq!(position_number(1.0, &p), 4);
    }

    #[test]
    fn full_brake_by_default() {
        // Після створення ручка в крайньому гальмівному положенні
        let mut r = Rig::new();
        r.run(20.0, 0.0, 1.0);
        println!("ручка 1.0: ГЦ = {:.4}", r.p_bc);
        assert!((r.p_bc - 0.4).abs() < 0.005);
    }

    #[test]
    fn alt_steps_set_pressure() {
        let mut r = Rig::new();
        for (key, p_step) in [(KEY_9, 0.13), (KEY_MINUS, 0.30), (KEY_8, 0.0)] {
            r.press(&[KEY_ALT, key]);
            r.run(20.0, 0.0, 1.0);
            println!("Alt+{}: ГЦ = {:.4}", key as u8 as char, r.p_bc);
            assert!((r.p_bc - p_step).abs() < 0.005);
        }
    }

    #[test]
    fn spring_returns_from_release_position() {
        let mut r = Rig::new();
        r.press(&[KEY_LEFTBRACKET]);
        r.run(2.0, 0.0, 1.0);
        assert_eq!(r.crane.handle_position(), -0.03);
        assert_eq!(r.crane.handle_shift(), 0.0);

        r.press(&[]);
        r.run(DT, 0.0, 1.0);
        assert_eq!(r.crane.handle_position(), 0.0);
    }

    /// Головна функція 254: поїзд загальмований (ІМ під тиском),
    /// машиніст відпускає лише локомотив.
    #[test]
    fn release_loco_while_train_braked() {
        let mut r = Rig::new();
        r.press(&[KEY_ALT, KEY_8]); // ручка в 0 — пряме гальмування вимкнене
        r.run(1.0, 0.0, 1.0);
        r.press(&[]);

        // Поїзне гальмування: ІМ наповнюється до 0.3 темпом 0.1 МПа/с
        r.run(60.0, 0.3, 0.1);
        println!("гальмування поїзда: ІМ = {:.3}, ГЦ = {:.4}", r.p_il, r.p_bc);
        assert!((r.p_bc - 0.3).abs() < 0.01);

        // Короткий відпуск (3 с): камера 0.3 л встигає розрядитися лише
        // частково — ступінчастий відпуск локомотива
        r.press(&[KEY_LEFTBRACKET]);
        r.run(3.0, 0.3, 0.1);
        r.press(&[]);
        r.run(30.0, 0.3, 0.1);
        let partial = r.p_bc;
        println!("відпуск 3 с: ІМ = {:.3}, ГЦ = {:.4}", r.p_il, partial);
        assert!(r.p_il > 0.29); // поїзд досі загальмований
        assert!(partial > 0.05 && partial < 0.25);

        // Ще 15 с у відпускному положенні — повний відпуск локомотива
        r.press(&[KEY_LEFTBRACKET]);
        r.run(15.0, 0.3, 0.1);
        r.press(&[]);
        r.run(30.0, 0.3, 0.1);
        println!("ще 15 с: ІМ = {:.3}, ГЦ = {:.4}", r.p_il, r.p_bc);
        assert!(r.p_il > 0.29);
        assert!(r.p_bc < 0.01);
    }

    /// З p_switch = 0.1 з C++ конструктора відпуск не спрацьовує:
    /// розрядка V1 (K4) і підживлення з ІМ (K3) врівноважуються при
    /// dp ≈ K4/K3 · p_ІМ ≈ 0.024 МПа < 0.1, і поршень не відключається.
    #[test]
    fn release_fails_with_cpp_constructor_ps() {
        let mut r = Rig::new();
        r.crane.p_switch = 0.1;
        r.press(&[KEY_ALT, KEY_8]);
        r.run(1.0, 0.0, 1.0);
        r.press(&[]);
        r.run(60.0, 0.3, 0.1);

        r.press(&[KEY_LEFTBRACKET]);
        r.run(3.0, 0.3, 0.1);
        r.press(&[]);
        r.run(30.0, 0.3, 0.1);
        println!("ps = 0.1, після спроби відпуску: ГЦ = {:.4}", r.p_bc);
        assert!(r.p_bc > 0.29);
    }

    fn handle_to_zero(r: &mut Rig) {
        r.press(&[KEY_ALT, KEY_8]);
        r.run(1.0, 0.0, 1.0);
        r.press(&[]);
    }

    /// Стара поведінка (C++): при миттєвому стрибку тиску в ІМ (більше ps)
    /// перемикальний поршень одразу відключається, і локомотив не гальмує.
    #[test]
    fn legacy_instant_il_jump_is_ignored() {
        let mut r = Rig::new();
        r.crane.legacy_switch = true;
        handle_to_zero(&mut r);

        r.p_il = 0.3; // миттєво
        r.run(30.0, 0.3, 0.0);
        println!("legacy, стрибок ІМ: ГЦ = {:.4}", r.p_bc);
        assert!(r.p_bc < 0.01);
    }

    /// Нова поведінка: без дій машиніста поршень не відключається,
    /// і стрибок тиску в ІМ гальмує локомотив.
    #[test]
    fn instant_il_jump_brakes() {
        let mut r = Rig::new();
        handle_to_zero(&mut r);

        r.p_il = 0.3; // миттєво
        r.run(30.0, 0.3, 0.0);
        println!("стрибок ІМ: ГЦ = {:.4}", r.p_bc);
        assert!((r.p_bc - 0.3).abs() < 0.01);
    }

    /// Старт уже загальмованим: init виставляє камери на тиск ІМ.
    #[test]
    fn init_braked() {
        let mut r = Rig::new();
        handle_to_zero(&mut r);

        r.p_il = 0.3;
        r.crane.set_il_pressure(0.3);
        r.crane.init(0.35, 0.9);
        assert_eq!(r.crane.y(P1_PRESSURE), 0.3);
        assert_eq!(r.crane.y(P3_PRESSURE), 0.3);

        r.run(5.0, 0.3, 0.0);
        println!("init загальмованим, 5 с: ГЦ = {:.4}", r.p_bc);
        assert!((r.p_bc - 0.3).abs() < 0.01);
    }

    /// Повний цикл: відпуск локомотива → відпуск поїзда підключає поршень
    /// назад → наступне гальмування поїзда знову гальмує локомотив.
    #[test]
    fn switch_reconnects_after_train_release() {
        let mut r = Rig::new();
        handle_to_zero(&mut r);
        r.run(60.0, 0.3, 0.1);

        r.press(&[KEY_LEFTBRACKET]);
        r.run(20.0, 0.3, 0.1);
        r.press(&[]);
        r.run(10.0, 0.3, 0.1);
        assert!(r.crane.switched_off);
        assert!(r.p_bc < 0.01);

        // Відпуск поїзда
        r.run(30.0, 0.0, 0.1);
        assert!(!r.crane.switched_off);

        // Нове гальмування поїзда — локомотив знову гальмує
        r.run(60.0, 0.3, 0.1);
        println!("повторне гальмування: ГЦ = {:.4}", r.p_bc);
        assert!((r.p_bc - 0.3).abs() < 0.01);
    }
}
