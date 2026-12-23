//! Порт базового класу `Vehicle` (c) maisvendoo, Dmitry Pritykin, 2018.
//!
//! Схема та сама, що й у `device`: спільний стан у `VehicleBase`, поведінка
//! в трейті `Vehicle` з методами за замовчуванням. Конкретний вагон або
//! локомотив зберігає `VehicleBase` у полі, віддає його через `base()` /
//! `base_mut()` і перевизначає потрібні хуки.
//!
//! Що змінено проти C++:
//! - немає `QObject`, сигналів та `std::mutex`: клавіші передаються через
//!   `&mut self`, синхронізацію робить той, хто володіє вагоном;
//! - сусідні вагони (`prev/next_vehicle`) не зберігаються: Train володіє
//!   вагонами й знає їхній порядок; у C++ ці вказівники читав лише Model;
//! - конектори пристроїв — `DeviceId` з `DeviceRegistry`;
//! - конфіги читаються через `ConfigLoader`, а не через синглтон `FileSystem`;
//! - ще не перенесено: `vc_inputs` (сигнали кабіни), `Autopilot`,
//!   `initClientInputSignal` / `replayInitSignals`.

use std::collections::HashSet;
use std::path::Path;

use cfg_reader::{ConfigLoader, ConfigReader};
use common_headers::datetime::SimulatorTime;
use device::{DeviceId, DeviceRegistry};
use physics::math_funcs::{pf, sign};
use physics::{Physics, Vec3};

/// `profile_point_t`: точка профілю колії під вагоном
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfilePoint {
    pub railway_coord: f64,
    /// Ухил, ‰
    pub inclination: f64,
    /// Кривизна, 1/м
    pub curvature: f64,
    /// Кут підвищення зовнішньої рейки в кривій, рад (топологія поки не задає: 0)
    pub cant: f64,
    pub position: Vec3,
    pub orth: Vec3,
    pub right: Vec3,
    pub up: Vec3,
}

impl Default for ProfilePoint {
    fn default() -> Self {
        Self {
            railway_coord: 0.0,
            inclination: 0.0,
            curvature: 0.0,
            cant: 0.0,
            position: Vec3::ZERO,
            orth: Vec3::Y,
            right: Vec3::X,
            up: Vec3::Z,
        }
    }
}

/// `device_coord_t`: пристрій-конектор із координатою вздовж вагона
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviceCoord {
    pub device: DeviceId,
    pub coord: f64,
}

/// Спільний стан вагона (protected-поля C++ класу)
#[derive(Debug, Clone)]
pub struct VehicleBase {
    pub module_dir: String,
    pub module_name: String,
    pub config_dir: String,
    pub config_name: String,
    pub route_dir: String,

    pub model_idx: usize,
    pub train_idx: usize,
    /// Індекс початку блоку цього вагона у векторі стану поїзда
    pub state_idx: usize,

    pub empty_mass: f64,
    pub payload_mass: f64,
    pub payload_coeff: f64,
    pub full_mass: f64,
    /// Висота центра мас над головкою рейки, м (ключ `CenterOfMassHeight`)
    pub cg_height: f64,
    pub length: f64,

    // Основний опір руху: w = b0 + (b1 + b2·V + b3·V²)/q
    pub b0: f64,
    pub b1: f64,
    pub b2: f64,
    pub b3: f64,
    pub q0: f64,
    pub w_coef: f64,
    pub w_coef_v: f64,
    pub w_coef_v2: f64,
    pub w_coef_curv: f64,

    // Зчеплення колеса з рейкою: psi = a + b/(c + d·V) + e·V
    pub psi_a: f64,
    pub psi_b: f64,
    pub psi_c: f64,
    pub psi_d: f64,
    pub psi_e: f64,

    pub num_axis: usize,
    pub wheel_rotation_angle: Vec<f64>,
    pub wheel_omega: Vec<f64>,
    pub wheel_diameter: Vec<f64>,
    /// Радіуси коліс
    pub rk: Vec<f64>,
    pub j_axis: Vec<f64>,
    pub axis_load: Vec<f64>,
    pub psi: Vec<f64>,
    pub psi_coeff: f64,

    pub f_fwd: f64,
    pub f_bwd: f64,
    pub f_g: f64,

    /// Ступенів свободи: 1 (кузов) + осі
    pub s: usize,

    pub train_coord: f64,
    pub velocity: f64,
    pub profile_point: ProfilePoint,
    /// Орієнтація вагона в поїзді: ±1
    pub dir: i8,
    /// Є вагон попереду / позаду в складі (замість C++ `prev_vehicle`/`next_vehicle`,
    /// з яких пристрої читають лише «чи не нуль»). Виставляє Train.
    pub has_prev_vehicle: bool,
    pub has_next_vehicle: bool,

    pub is_brake_shoes: bool,
    pub auto_start_autopilot: bool,
    pub need_debug_msg: bool,
    pub debug_msg: String,

    /// Напруга контактної мережі, В
    pub uks: f64,
    pub current_kind: i32,

    /// Активні узагальнені сили: [0] — на кузов, [1..] — моменти на осях
    pub q_a: Vec<f64>,
    /// Реактивні узагальнені сили
    pub q_r: Vec<f64>,

    /// Клавіші по кабінах; кабіна 0, 1, ...
    pub pressed_keys_by_cabine: Vec<HashSet<u16>>,
    /// Об'єднання клавіш усіх кабін (оновлюється в `integration_process`)
    pub pressed_keys: HashSet<u16>,

    pub analog_signal: Vec<f32>,

    pub forward_connectors: Vec<DeviceId>,
    pub backward_connectors: Vec<DeviceId>,
    pub railway_connectors: Vec<DeviceCoord>,
}

impl Default for VehicleBase {
    fn default() -> Self {
        let full_mass = 25000.0;
        let q0 = full_mass / 4.0;
        let g = Physics::G;
        let kmh = Physics::KMH;
        let (psi_a, psi_b, psi_c) = (0.0, 30.0, 100.0);
        let (b0, b1, b2, b3) = (0.7, 8.0, 0.08, 0.002);
        Self {
            module_dir: String::new(),
            module_name: String::new(),
            config_dir: String::new(),
            config_name: String::new(),
            route_dir: String::new(),
            model_idx: 0,
            train_idx: 0,
            state_idx: 0,
            empty_mass: full_mass,
            payload_mass: 65000.0,
            payload_coeff: 0.0,
            full_mass,
            cg_height: 1.8,
            length: 13.92,
            b0,
            b1,
            b2,
            b3,
            q0,
            w_coef: (b0 + b1 / q0) * g / 1000.0,
            w_coef_v: (b2 / q0) * g * kmh / 1000.0,
            w_coef_v2: (b3 / q0) * g * kmh * kmh / 1000.0,
            w_coef_curv: 700.0 * g / 1000.0,
            psi_a,
            psi_b,
            psi_c,
            psi_d: 1.0,
            psi_e: 0.0,
            num_axis: 4,
            wheel_rotation_angle: vec![0.0; 4],
            wheel_omega: vec![0.0; 4],
            wheel_diameter: vec![0.95; 4],
            rk: vec![0.475; 4],
            j_axis: vec![100.0; 4],
            axis_load: vec![full_mass / 4.0; 4],
            psi: vec![psi_a + psi_b / psi_c; 4],
            psi_coeff: 1.0,
            f_fwd: 0.0,
            f_bwd: 0.0,
            f_g: 0.0,
            s: 5,
            train_coord: 0.0,
            velocity: 0.0,
            profile_point: ProfilePoint::default(),
            dir: 1,
            has_prev_vehicle: false,
            has_next_vehicle: false,
            is_brake_shoes: false,
            auto_start_autopilot: false,
            need_debug_msg: false,
            debug_msg: String::new(),
            uks: 25000.0,
            current_kind: 1,
            q_a: vec![0.0; 5],
            q_r: vec![0.0; 5],
            pressed_keys_by_cabine: vec![HashSet::new()],
            pressed_keys: HashSet::new(),
            analog_signal: Vec::new(),
            forward_connectors: Vec::new(),
            backward_connectors: Vec::new(),
            railway_connectors: Vec::new(),
        }
    }
}

impl VehicleBase {
    pub fn new() -> Self {
        Self::default()
    }

    // ---- сетери / гетери ----

    pub fn set_payload_coeff(&mut self, coeff: f64) {
        self.payload_coeff = coeff.clamp(0.0, 1.0);
        self.full_mass = self.empty_mass + self.payload_mass * self.payload_coeff;
    }

    pub fn set_direction(&mut self, dir: i8) {
        self.dir = if dir < 0 { -1 } else { 1 };
    }

    pub fn add_forward_force(&mut self, value: f64) {
        self.f_fwd += value;
    }

    pub fn add_backward_force(&mut self, value: f64) {
        self.f_bwd += value;
    }

    pub fn set_active_common_force(&mut self, idx: usize, value: f64) {
        if let Some(q) = self.q_a.get_mut(idx) {
            *q = value;
        }
    }

    pub fn set_reactive_common_force(&mut self, idx: usize, value: f64) {
        if let Some(q) = self.q_r.get_mut(idx) {
            *q = value;
        }
    }

    pub fn wheel_diameter_at(&self, i: usize) -> f64 {
        self.wheel_diameter.get(i).copied().unwrap_or(0.0)
    }

    pub fn wheel_angle(&self, i: usize) -> f64 {
        self.wheel_rotation_angle.get(i).copied().unwrap_or(0.0)
    }

    pub fn wheel_omega_at(&self, i: usize) -> f64 {
        self.wheel_omega.get(i).copied().unwrap_or(0.0)
    }

    pub fn analog(&self, i: usize) -> f32 {
        self.analog_signal.get(i).copied().unwrap_or(0.0)
    }

    pub fn add_fwd_connector(&mut self, device: DeviceId) {
        self.forward_connectors.push(device);
    }

    pub fn add_bwd_connector(&mut self, device: DeviceId) {
        self.backward_connectors.push(device);
    }

    pub fn add_railway_connector(&mut self, device: DeviceId, distance_from_center: f64) {
        let half = self.length / 2.0;
        self.railway_connectors.push(DeviceCoord {
            device,
            coord: distance_from_center.clamp(-half, half),
        });
    }

    // ---- клавіатура ----

    /// `setKeyboardControl`: додати натиснуті клавіші в кабіні
    pub fn set_keyboard_control(&mut self, cab_num: usize, keys: &[u16]) {
        if let Some(set) = self.pressed_keys_by_cabine.get_mut(cab_num) {
            set.extend(keys.iter().copied());
        }
    }

    pub fn reset_keyboard_control(&mut self, cab_num: usize) {
        if let Some(set) = self.pressed_keys_by_cabine.get_mut(cab_num) {
            set.clear();
        }
    }

    /// `getKeyState`: `cab_num < 0` — у будь-якій кабіні
    pub fn key_state(&self, key: u16, cab_num: i32) -> bool {
        if cab_num < 0 {
            return self.pressed_keys.contains(&key);
        }
        self.pressed_keys_by_cabine
            .get(cab_num as usize)
            .is_some_and(|set| set.contains(&key))
    }

    // ---- модель руху ----

    /// `mainResistCoeffs`: перерахунок коефіцієнтів опору руху
    pub fn main_resist_coeffs(&mut self) {
        let mut q = 1.0;
        if self.q0 > 1.0 && self.num_axis > 0 {
            q = self.full_mass / (1000.0 * self.num_axis as f64);
        }
        let (g, kmh) = (Physics::G, Physics::KMH);
        self.w_coef = (self.b0 + self.b1 / q) * g / 1000.0;
        self.w_coef_v = (self.b2 / q) * g * kmh / 1000.0;
        self.w_coef_v2 = (self.b3 / q) * g * kmh * kmh / 1000.0;
        self.w_coef_curv = 700.0 * g / 1000.0;
    }

    /// Сила основного опору руху, Н
    pub fn main_resist(&self, velocity: f64) -> f64 {
        self.full_mass
            * (self.w_coef
                + self.w_coef_v * velocity.abs()
                + self.w_coef_v2 * velocity * velocity
                + self.w_coef_curv * self.profile_point.curvature.abs())
    }

    /// Коефіцієнт зчеплення залежно від швидкості
    pub fn wheel_rail_friction(&self, velocity: f64) -> f64 {
        let v = velocity.abs() * Physics::KMH;
        self.psi_a + self.psi_b / (self.psi_c + self.psi_d * v) + self.psi_e * v
    }

    /// Коефіцієнт зчеплення, зменшений ковзанням
    pub fn wheel_rail_friction_reduced_by_slip(psi: f64, slip_velocity: f64) -> f64 {
        psi / (1.0 + slip_velocity.tanh())
    }

    /// Права частина рівнянь руху вагона (`getAcceleration`).
    ///
    /// `y`/`dydt` — вектори всього поїзда; блок вагона починається з
    /// `state_idx`: `s` координат (кузов, кути осей), потім `s` швидкостей.
    /// Записує в `dydt` лише похідні швидкостей (прискорення); похідні
    /// координат, тобто швидкості, копіює Train.
    pub fn get_acceleration(&self, y: &[f64], dydt: &mut [f64], dt: f64) {
        let (si, s) = (self.state_idx, self.s);
        let v = f64::from(self.dir) * y[si + s];
        let abs_v = v.abs();

        let mut f_wheels = 0.0;
        let mut r_wheels_fwd = 0.0;
        let mut r_wheels_bwd = 0.0;

        for i in 0..self.num_axis {
            let w = y[si + s + 1 + i];
            let abs_w = w.abs();
            let slip = w * self.rk[i] - v;
            let abs_slip = slip.abs();

            let wheel_a = self.q_a[i + 1];

            // Реактивний момент (опір обертанню) з урахуванням того,
            // що він не може розвернути вісь за один крок
            let mut potential_r = pf(self.q_r[i + 1]);
            let mut wheel_r = 0.0;
            if abs_w > Physics::ZERO {
                let dw_max = (potential_r / self.j_axis[i]) * dt;
                if abs_w >= dw_max {
                    wheel_r = potential_r * sign(w);
                    potential_r = 0.0;
                } else {
                    let e = abs_w / dw_max;
                    wheel_r = e * potential_r * sign(w);
                    potential_r *= 1.0 - e;
                }
            }

            // Момент сили зчеплення
            let mut potential_f = Self::wheel_rail_friction_reduced_by_slip(self.psi[i], abs_slip)
                * self.axis_load[i]
                * self.rk[i];
            let mut wheel_f = 0.0;
            if abs_slip > Physics::ZERO {
                let dslip_max = (potential_f / self.j_axis[i]) * dt;
                if abs_slip >= dslip_max {
                    wheel_f = potential_f * sign(slip);
                    potential_f = 0.0;
                } else {
                    let e = abs_slip / dslip_max;
                    wheel_f = e * potential_f * sign(slip);
                    potential_f *= 1.0 - e;
                }
            }

            let tmp_r = (wheel_a - wheel_f).abs().min(potential_r) * sign(wheel_a - wheel_f);
            wheel_r += tmp_r;
            let tmp_f = (wheel_a - wheel_r).abs().min(potential_f) * sign(wheel_a - wheel_r);
            wheel_f += tmp_f;

            f_wheels += wheel_f / self.rk[i];
            r_wheels_fwd += (potential_r - tmp_r).min(potential_f - tmp_f) / self.rk[i];
            r_wheels_bwd += (potential_r + tmp_r).min(potential_f + tmp_f) / self.rk[i];

            dydt[si + s + 1 + i] = (wheel_a - wheel_r - wheel_f) / self.j_axis[i];
        }

        let w_resist = self.main_resist(v);
        let force_a = self.q_a[0] + f_wheels + self.f_fwd - self.f_bwd - self.f_g;
        let potential_fwd = w_resist + pf(self.q_r[0]) + r_wheels_fwd;
        let potential_bwd = w_resist + pf(self.q_r[0]) + r_wheels_bwd;

        let mut force_r = 0.0;
        if abs_v < Physics::ZERO {
            // Стоїмо: опір не більший за прикладену силу
            if force_a > 0.0 {
                force_r = force_a.min(potential_fwd);
            }
            if force_a < 0.0 {
                force_r = force_a.max(-potential_bwd);
            }
        } else {
            force_r = if v > 0.0 { potential_fwd } else { -potential_bwd };

            // Опір не повинен розвернути вагон за один крок
            let dv = ((force_a - force_r) / self.full_mass) * dt;
            if sign(v) != sign(v + dv) {
                let e = (v / dv).abs();
                force_r *= e;
                if force_a > 0.0 {
                    force_r += (1.0 - e) * force_a.min(potential_fwd);
                }
                if force_a < 0.0 {
                    force_r += (1.0 - e) * force_a.max(-potential_bwd);
                }
            }
        }

        dydt[si + s] = f64::from(self.dir) * (force_a - force_r) / self.full_mass;
    }

    /// Розвернути вагон у складі (при зчепленні з іншим складом «головою до
    /// голови» або «хвостом до хвоста» Train міняє порядок вагонів і напрям
    /// поїздної координати).
    ///
    /// `block` — блок стану цього вагона (`2·s` значень: координата й кути
    /// колісних пар, потім швидкість і кутові швидкості).
    ///
    /// Фізична швидкість вагона — `dir · y[s]`, тож разом зі знаком `dir`
    /// треба змінити знак `y[s]`: тоді вагон їде з тією самою швидкістю.
    /// Кутові швидкості коліс (`y[s+1..]`) відлічуються у власній системі вагона
    /// й не змінюються. У C++ `Train::couple` міняє лише `direction`, тож
    /// рухомий склад після розвороту отримує протилежну швидкість.
    pub fn reverse_in_train(&mut self, block: &mut [f64]) {
        self.dir = -self.dir;
        block[self.s] = -block[self.s];
    }

    /// Запас до сходження з рейок від поздовжнього стиску в кривій
    /// (статичний критерій Надаля, крейт `derail`). `<= 0` — вагон сходить.
    ///
    /// Сили зчепів беруться з поточного кроку (`f_fwd`, `f_bwd`): стиск дає
    /// від'ємну силу в зчепі, а критерій чекає стиск додатнім. Викликати після
    /// того, як усі зчепи вагона додали свої сили (тобто після `step`).
    ///
    /// Враховуються висота центра мас (`cg_height`), швидкість і підвищення
    /// рейки в кривій: перенос навантаження між бортами змінює `Q` колеса.
    pub fn derail_margin(&self, params: derail::Params) -> f64 {
        derail::margin_in(-self.f_fwd, -self.f_bwd, self.derail_car(), self.derail_curve(), params)
    }

    /// Запас від перекидання в кривій (`1 − |δ|`, `<= 0` — внутрішні колеса відірвалися)
    pub fn rollover_margin(&self) -> f64 {
        derail::rollover_margin(self.derail_car(), self.derail_curve())
    }

    fn derail_car(&self) -> derail::Car {
        derail::Car::new(self.length, self.full_mass, self.num_axis).with_cg_height(self.cg_height)
    }

    fn derail_curve(&self) -> derail::Curve {
        derail::Curve { curvature: self.profile_point.curvature, cant: self.profile_point.cant, speed: self.velocity.abs() }
    }

    /// `integrationPreStep`: зняти стан з вектора, підготувати сили
    pub fn pre_step_from_state(&mut self, y: &[f64]) {
        let (si, s) = (self.state_idx, self.s);
        self.train_coord = y[si];
        self.velocity = f64::from(self.dir) * y[si + s];

        let weight = self.full_mass * Physics::G;
        self.f_g = weight * self.profile_point.inclination / 1000.0;
        self.f_fwd = 0.0;
        self.f_bwd = 0.0;

        if self.num_axis > 0 {
            let psi_v = self.psi_coeff * self.wheel_rail_friction(self.velocity);
            for i in 0..self.num_axis {
                self.wheel_rotation_angle[i] = y[si + 1 + i];
                self.wheel_omega[i] = y[si + s + 1 + i];
                self.psi[i] = psi_v;
                self.axis_load[i] = weight / self.num_axis as f64;
            }
        }
    }

    /// Основний конфіг вагона (`loadConfiguration`). Повертає `false`, якщо
    /// файл не знайдено. Опір руху й зчеплення беруться з каталогів
    /// `main-resist` і `wheel-rail-friction` на два рівні вище конфіга.
    pub fn load_configuration(&mut self, cfg_path: &Path, loader: &dyn ConfigLoader) -> Option<Box<dyn ConfigReader>> {
        let Some(cfg) = loader.open(cfg_path) else {
            journal::error(&format!("File {} is't found", cfg_path.display()));
            return None;
        };
        journal::info(&format!("Loaded config file: {}", cfg_path.display()));
        const SEC: &str = "Vehicle";

        if let Some(v) = cfg.get_double(SEC, "EmptyMass") {
            self.empty_mass = v;
        }
        if let Some(v) = cfg.get_double(SEC, "PayloadMass") {
            self.payload_mass = v;
        }
        if let Some(v) = cfg.get_double(SEC, "Length") {
            self.length = v;
        }
        if let Some(v) = cfg.get_double(SEC, "CenterOfMassHeight") {
            self.cg_height = v;
        }
        let axis = cfg.get_int(SEC, "NumAxis").unwrap_or(0);
        let diameter = cfg.get_double(SEC, "WheelDiameter").unwrap_or(0.0);
        let inertia = cfg.get_double(SEC, "WheelInertia").unwrap_or(0.0);

        self.full_mass = self.empty_mass + self.payload_mass * self.payload_coeff;

        if axis > 0 {
            let n = axis as usize;
            self.num_axis = n;
            self.wheel_rotation_angle = vec![0.0; n];
            self.wheel_omega = vec![0.0; n];
            self.wheel_diameter = vec![diameter; n];
            self.rk = vec![diameter / 2.0; n];
            self.j_axis = vec![inertia; n];
            self.axis_load = vec![self.full_mass * Physics::G / n as f64; n];
            self.psi = vec![0.30; n];
        } else {
            self.num_axis = 0;
            journal::warning("NumAxis is zero. Wheel's model will't used");
        }

        let base_dir = cfg_path.parent().and_then(Path::parent).and_then(Path::parent);

        let resist_name = cfg.get_string(SEC, "MainResist").unwrap_or_default();
        self.load_main_resist(base_dir, &resist_name, loader);

        let wheel_name = cfg.get_string(SEC, "WheelRailFriction").unwrap_or_else(|| "default".into());
        self.load_wheel_rail_friction(base_dir, &wheel_name, loader);

        self.s = 1 + self.num_axis;
        self.q_a = vec![0.0; self.s];
        self.q_r = vec![0.0; self.s];
        Some(cfg)
    }

    fn load_main_resist(&mut self, base: Option<&Path>, name: &str, loader: &dyn ConfigLoader) {
        let path = base.map(|b| b.join("main-resist").join(format!("{name}.xml")));
        match path.as_deref().and_then(|p| loader.open(p)) {
            Some(cfg) => {
                for (key, field) in [("b0", &mut self.b0), ("b1", &mut self.b1), ("b2", &mut self.b2), ("b3", &mut self.b3), ("q0", &mut self.q0)] {
                    if let Some(v) = cfg.get_double("MainResist", key) {
                        *field = v;
                    }
                }
                self.main_resist_coeffs();
            }
            None => journal::error(&format!("File {path:?} is't found")),
        }
    }

    fn load_wheel_rail_friction(&mut self, base: Option<&Path>, name: &str, loader: &dyn ConfigLoader) {
        let path = base.map(|b| b.join("wheel-rail-friction").join(format!("{name}.xml")));
        match path.as_deref().and_then(|p| loader.open(p)) {
            Some(cfg) => {
                for (key, field) in [("a", &mut self.psi_a), ("b", &mut self.psi_b), ("c", &mut self.psi_c), ("d", &mut self.psi_d), ("e", &mut self.psi_e)] {
                    if let Some(v) = cfg.get_double("WheelModel", key) {
                        *field = v;
                    }
                }
            }
            None => journal::error(&format!("File {path:?} is't found")),
        }
    }
}

/// Поведінка вагона (virtual-методи C++ класу)
pub trait Vehicle {
    fn base(&self) -> &VehicleBase;
    fn base_mut(&mut self) -> &mut VehicleBase;

    // ---- хуки для конкретних вагонів ----

    /// Читання власних параметрів вагона (`loadConfig`)
    fn load_config(&mut self, _cfg: &dyn ConfigReader, _cfg_path: &Path) {}
    /// Ініціалізація після завантаження конфіга (`initialization`)
    fn initialization(&mut self, _devs: &mut DeviceRegistry) {}
    /// Раз на інтервал інтегрування (`process`)
    fn process(&mut self, _t: &SimulatorTime, _dt: f64, _devs: &mut DeviceRegistry) {}
    fn pre_step(&mut self, _t: f64, _devs: &mut DeviceRegistry) {}
    fn step(&mut self, _t: f64, _dt: f64, _devs: &mut DeviceRegistry) {}
    fn post_step(&mut self, _t: f64, _devs: &mut DeviceRegistry) {}
    /// `initBrakeDevices(p0, pTM, pFL)`
    fn init_brake_devices(&mut self, _p0: f64, _p_tm: f64, _p_fl: f64, _devs: &mut DeviceRegistry) {}

    // ---- модель руху (можна перевизначити, як у C++) ----

    fn main_resist(&self, velocity: f64) -> f64 {
        self.base().main_resist(velocity)
    }

    fn get_acceleration(&mut self, y: &[f64], dydt: &mut [f64], _t: f64, dt: f64) {
        self.base().get_acceleration(y, dydt, dt);
    }

    // ---- цикл інтегрування (викликає Train) ----

    fn init(&mut self, cfg_path: &Path, loader: &dyn ConfigLoader, devs: &mut DeviceRegistry) {
        journal::info("Started base class Vehicle initialization...");
        if let Some(cfg) = self.base_mut().load_configuration(cfg_path, loader) {
            self.load_config(cfg.as_ref(), cfg_path);
        }
        journal::info("Base class initialization finished");
        self.initialization(devs);
        journal::info("Custom initialization finished");
    }

    fn integration_process(&mut self, t: &SimulatorTime, dt: f64, devs: &mut DeviceRegistry) {
        let base = self.base_mut();
        let merged: HashSet<u16> = base.pressed_keys_by_cabine.iter().flatten().copied().collect();
        base.pressed_keys = merged;
        self.process(t, dt, devs);
    }

    fn integration_pre_step(&mut self, y: &[f64], t: f64, devs: &mut DeviceRegistry) {
        self.base_mut().pre_step_from_state(y);
        self.pre_step(t, devs);
    }

    fn integration_step(&mut self, t: f64, dt: f64, devs: &mut DeviceRegistry) {
        self.step(t, dt, devs);
    }

    fn integration_post_step(&mut self, t: f64, devs: &mut DeviceRegistry) {
        self.post_step(t, devs);
    }
}

#[cfg(test)]
mod tests;
