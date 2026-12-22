//! Авторежим 265. Порт C++ класу `AutoMode265`.
//!
//! Вектор стану:
//!   y[0] — тиск у робочій камері, що наповнюється від повітророзподільника
//!   y[1] — положення демпферного поршня

use device::brake_auto_mode::{BrakeAutoMode, BrakeAutoModeBase, AUTO_MODE_WORK_PRESSURE};
use device::brake_device::BrakeDevice;
use device::device::{ConfigReader, Device, DeviceBase};

const SECTION: &str = "Device";

/// y[1] — положення демпферного поршня
const DEMPFER_LEVEL: usize = 1;
/// Порядок системи
const ORDER: usize = 2;

pub struct AutoMode265 {
    base: BrakeAutoModeBase,

    /// Витрата повітря в камеру
    q_c: f64,
    /// Об'єм внутрішньої камери
    v_c: f64,
    /// Коефіцієнт потоку повітря
    coeff_air_flow: f64,

    /// Час переміщення демпферного поршня на повний хід, с
    motion_time: f64,
    /// Тиск, що блокує переміщення демпферного поршня
    p_lock: f64,

    /// Мінімальне значення коефіцієнта завантаження
    payload_min: f64,
    /// Максимальне значення коефіцієнта завантаження
    payload_max: f64,
    /// Коефіцієнт зменшення тиску в ГЦ при мінімальному завантаженні
    reduction_min: f64,
    /// Коефіцієнт зменшення тиску в ГЦ при максимальному завантаженні
    reduction_max: f64,

    /// Чутливість до різниці поточного та потрібного тиску в ГЦ
    a: f64,

    /// Відтворити поведінку C++, де `abs(delta)` міг розв'язатися в `int abs(int)`
    /// (конфіг: <LegacyIntAbs>1</LegacyIntAbs>)
    legacy_int_abs: bool,
}

/// Поріг переходу з руху зі сталою швидкістю на пропорційне доведення
const DEMPFER_THRESHOLD: f64 = 0.05;

/// Швидкість демпферного поршня, 1/с.
///
/// Далеко від цілі — стала швидкість `1/T` (повний хід за `motion_time`),
/// поблизу — пропорційне доведення `20·delta/T`. Множник 20 = 1/0.05, тож
/// на порозі обидві гілки дають однакову швидкість.
fn dempfer_rate(delta: f64, motion_time: f64, legacy_int_abs: bool) -> f64 {
    let abs_delta = if legacy_int_abs {
        // C++: double -> int з відкиданням дробової частини, потім int abs
        f64::from((delta as i32).abs())
    } else {
        delta.abs()
    };

    if abs_delta > DEMPFER_THRESHOLD {
        delta.signum() / motion_time
    } else {
        delta / (DEMPFER_THRESHOLD * motion_time)
    }
}

impl Default for AutoMode265 {
    fn default() -> Self {
        let mut base = BrakeAutoModeBase::new();
        // У C++ порядок береться лише з XML (<Order>2</Order>).
        // Тут виділяємо одразу, щоб пристрій працював і без конфігу.
        base.device.memory_alloc(ORDER);

        Self {
            base,
            q_c: 0.0,
            v_c: 0.001,
            coeff_air_flow: 0.05,
            motion_time: 60.0,
            p_lock: 0.03,
            payload_min: 0.0,
            payload_max: 0.8,
            reduction_min: 0.4,
            reduction_max: 1.0,
            a: 1.0,
            legacy_int_abs: false,
        }
    }
}

impl AutoMode265 {
    pub fn new() -> Self {
        Self::default()
    }

    /// Положення демпферного поршня
    pub fn dempfer_level(&self) -> f64 {
        self.y(DEMPFER_LEVEL)
    }
}

impl Device for AutoMode265 {
    fn base(&self) -> &DeviceBase {
        &self.base.device
    }

    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base.device
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        let p_work = y[AUTO_MODE_WORK_PRESSURE];
        let p_bc = self.base.p_bc;

        let (q_to_bc, q_from_bc) = if p_work > self.p_lock {
            // Положення демпферного поршня відносно меж чутливості
            let poz = ((y[DEMPFER_LEVEL] - self.payload_min)
                / (self.payload_max - self.payload_min))
                .clamp(0.0, 1.0);
            // Коефіцієнт зменшення тиску в ГЦ
            let red_coeff = self.reduction_min + (self.reduction_max - self.reduction_min) * poz;
            // Потрібний тиск у ГЦ
            let bc_ref = self.p_lock + red_coeff * (p_work - self.p_lock);
            // Різниця потрібного та поточного тиску в ГЦ
            let bc_diff = self.a * (bc_ref - p_bc);

            (
                // з камери в ГЦ
                (bc_diff - 0.001).clamp(0.0, self.coeff_air_flow) * (p_work - p_bc),
                // з ГЦ в атмосферу
                (-bc_diff).clamp(0.0, self.coeff_air_flow) * p_bc,
            )
        } else {
            (self.coeff_air_flow * (p_work - p_bc), 0.0)
        };

        self.base.q_bc = q_to_bc - q_from_bc;
        self.q_c = self.base.q_ad_bc - q_to_bc;
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[AUTO_MODE_WORK_PRESSURE] = self.q_c / self.v_c;

        dydt[DEMPFER_LEVEL] = if y[AUTO_MODE_WORK_PRESSURE] > self.p_lock {
            // Під тиском поршень заблокований
            0.0
        } else {
            let delta = self.base.payload_coeff - y[DEMPFER_LEVEL];
            dempfer_rate(delta, self.motion_time, self.legacy_int_abs)
        };
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        // load_configuration вже перевиділив y під <Order>.
        // Якщо в XML порядок не вказано (стане 1), y[1] вийде за межі — страхуємось.
        if self.base.device.y.len() < ORDER {
            self.base.device.memory_alloc(ORDER);
        }

        let fields: [(&str, &mut f64); 8] = [
            ("Vc", &mut self.v_c),
            ("coeffAirFlow", &mut self.coeff_air_flow),
            ("motion_time", &mut self.motion_time),
            ("p_lock", &mut self.p_lock),
            ("payload_min", &mut self.payload_min),
            ("payload_max", &mut self.payload_max),
            ("reduction_min", &mut self.reduction_min),
            ("reduction_max", &mut self.reduction_max),
        ];
        for (key, dst) in fields {
            if let Some(v) = cfg.get_double(SECTION, key) {
                *dst = v;
            }
        }

        if let Some(v) = cfg.get_int(SECTION, "LegacyIntAbs") {
            self.legacy_int_abs = v != 0;
        }
    }
}

impl BrakeDevice for AutoMode265 {}

impl BrakeAutoMode for AutoMode265 {
    fn auto_mode(&self) -> &BrakeAutoModeBase {
        &self.base
    }

    fn auto_mode_mut(&mut self) -> &mut BrakeAutoModeBase {
        &mut self.base
    }
}

/// Аналог GET_MODULE(AutoMode265): фабрика для реєстру пристроїв.
pub fn create() -> Box<dyn BrakeAutoMode> {
    Box::new(AutoMode265::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(d: &mut AutoMode265, seconds: f64) {
        let dt = 0.01;
        for i in 0..(seconds / dt) as usize {
            d.step(i as f64 * dt, dt);
        }
    }

    #[test]
    fn dempfer_follows_payload_when_released() {
        let mut d = AutoMode265::new();
        d.set_payload_coeff(0.6);
        run(&mut d, 120.0);
        assert!((d.dempfer_level() - 0.6).abs() < 1e-3);
    }

    #[test]
    fn dempfer_locked_under_pressure() {
        let mut d = AutoMode265::new();
        d.set_y(AUTO_MODE_WORK_PRESSURE, 0.4);
        d.set_bc_pressure(0.4);
        d.set_payload_coeff(1.0);
        run(&mut d, 1.0);
        assert_eq!(d.dempfer_level(), 0.0);
    }

    #[test]
    fn empty_car_releases_loaded_car_fills() {
        // Однаковий тиск у камері (0.4) і в ГЦ (0.2), різне положення демпфера
        let mut empty = AutoMode265::new();
        let mut loaded = AutoMode265::new();
        loaded.set_y(DEMPFER_LEVEL, 0.8);

        for d in [&mut empty, &mut loaded] {
            d.set_y(AUTO_MODE_WORK_PRESSURE, 0.4);
            d.set_bc_pressure(0.2);
            d.step(0.0, 0.001);
        }

        // Порожній: потрібно ~0.18 МПа → скидає з ГЦ
        assert!(empty.bc_flow() < 0.0);
        // Завантажений: потрібно 0.4 МПа → наповнює ГЦ
        assert!(loaded.bc_flow() > 0.0);
    }

    //--------------------------------------------------------------------------
    // Дійсний abs vs C++ int abs
    //--------------------------------------------------------------------------

    /// Аргумент 1: на порозі гілки стикуються — швидкість не стрибає.
    #[test]
    fn branches_meet_at_threshold() {
        let t = 60.0;
        let fast = 1.0 / t;
        let slow = DEMPFER_THRESHOLD / (DEMPFER_THRESHOLD * t);
        assert!((fast - slow).abs() < 1e-15);

        // Трохи вище й трохи нижче порогу — майже однакова швидкість
        let above = dempfer_rate(DEMPFER_THRESHOLD + 1e-9, t, false);
        let below = dempfer_rate(DEMPFER_THRESHOLD - 1e-9, t, false);
        assert!((above - below).abs() < 1e-9);
    }

    /// Аргумент 2: з int abs швидка гілка мертва на всьому робочому діапазоні.
    #[test]
    fn int_abs_kills_fast_branch() {
        let t = 60.0;
        let mut fast_hits_float = 0;
        let mut fast_hits_int = 0;

        // delta ∈ (-1, 1) — увесь можливий діапазон, бо payload і поршень у 0..1
        for i in -999..=999 {
            let delta = i as f64 / 1000.0;
            let fast = delta.signum() / t;
            if dempfer_rate(delta, t, false) == fast && delta.abs() > DEMPFER_THRESHOLD {
                fast_hits_float += 1;
            }
            if dempfer_rate(delta, t, true) == fast && delta.abs() > DEMPFER_THRESHOLD {
                fast_hits_int += 1;
            }
        }

        println!("швидка гілка: float abs — {fast_hits_float} точок, int abs — {fast_hits_int}");
        assert!(fast_hits_float > 1800);
        assert_eq!(fast_hits_int, 0);
    }

    /// Час, за який поршень проходить 95% ходу від 0 до 1.
    fn stroke_time_95(legacy_int_abs: bool) -> f64 {
        let mut d = AutoMode265::new();
        d.legacy_int_abs = legacy_int_abs;
        d.set_payload_coeff(1.0);

        let dt = 0.01;
        let mut t = 0.0;
        while d.dempfer_level() < 0.95 {
            d.step(t, dt);
            t += dt;
            assert!(t < 600.0, "поршень не дійшов за 10 хв");
        }
        t
    }

    /// Аргумент 3: motion_time = 60 с означає «повний хід за ~60 с» лише з float abs.
    #[test]
    fn stroke_time_float_vs_int_abs() {
        let t_float = stroke_time_95(false);
        let t_int = stroke_time_95(true);

        println!("95% ходу: float abs — {t_float:.2} с, int abs — {t_int:.2} с");

        // float: 0.95 ходу зі сталою швидкістю 1/60 → 57 с
        assert!((t_float - 57.0).abs() < 0.1);
        // int: експонента з τ = T/20 = 3 с → 3·ln(20) ≈ 8.99 с
        assert!((t_int - 3.0 * 20f64.ln()).abs() < 0.1);
    }
}
