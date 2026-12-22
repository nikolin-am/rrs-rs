//! Рукав пневматичної магістралі (з необов'язковими лініями ЕПТ).
//! Порт C++ `PneumoHose` і `PneumoHoseEPB`.
//!
//! Рукав — автомат зі станами `DoFix → Fixed → Free → Connected ↔ DoConnect`
//! і шістьма кутами `y[0..6]` (бічний, вниз, вигин голівки + швидкості,
//! нахил для підвісу). З'єднання (`JointPneumoHose`) вирішує геометрію
//! й повідомляє точку, куди має дотягнутися голівка.
//!
//! Особливість порту: в C++ `ode_system` і `preStep` пишуть у стан через
//! `setY`. Тут вектор `y` на час кроку вийнятий із `DeviceBase`, тому
//! записи в `ode_system` збираються в `snap` і застосовуються в `post_step`
//! (разом з `dydt = 0` це еквівалентно миттєвій фіксації), а `pre_step`
//! працює безпосередньо зі слайсом `y`.

use common_headers::key_symbols::{is_modifier, key_state, KEY_UNDEFINED};
use common_headers::sound_signal::SoundState;
use physics::{Physics, Vec3};

use crate::device::{ConfigReader, Device, DeviceBase};
use crate::pneumo_hose_data::*;

pub mod sounds {
    pub const PIPE_DRAIN_FLOW_SOUND: usize = 0;
    pub const CONNECT_SOUND: usize = 1;
    pub const DISCONNECT_SOUND: usize = 2;
    pub const NUM_SOUNDS: usize = 3;
}

const SIDE_ANGLE: usize = 0;
const DOWN_ANGLE: usize = 1;
const HEAD_UP_ANGLE: usize = 2;
const DOWN_ANGLE_VELOCITY: usize = 3;
const HEAD_UP_ANGLE_VELOCITY: usize = 4;
const SIDE_SLOPE: usize = 5;
const NUM_ANGLES: usize = 6;

/// Порядок важливий: `state > Free` ⇒ «з'єднується або з'єднаний»
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum HoseState {
    /// Повертається до підвісу
    DoFix = 0,
    /// Закріплений на підвісі
    Fixed,
    /// Висить вільно
    Free,
    /// З'єднаний із сусіднім
    Connected,
    /// Повертається для з'єднання
    DoConnect,
}

pub struct PneumoHose {
    base: DeviceBase,
    state: HoseState,
    epb: bool,
    lines_num: usize,

    key_symbol_inc: u16,
    key_modifier_inc: u16,
    key_symbol_dec: u16,
    key_modifier_dec: u16,

    k_sound: f64,
    atm_flow_sound: SoundState,

    is_side_slope_needed_to_fix: bool,
    command_disconnect_fix: bool,
    prev_command_disconnect_fix: bool,
    command_unfix_connect: bool,
    prev_command_unfix_connect: bool,

    v_hose: Vec3,
    v_right: Vec3,
    v_orth: Vec3,
    v_up: Vec3,
    root_pos: Vec3,

    existing_side_angle: f64,
    free_side_angle: f64,
    fixed_side_angle: f64,
    side_gap: f64,
    existing_down_angle: f64,
    free_down_angle: f64,
    fixed_down_angle: f64,
    existing_head_up_angle: f64,
    free_head_up_angle: f64,
    fixed_head_up_angle: f64,
    ready_to_connect_head_up_angle: f64,
    angle_omega: f64,
    free_angle_omega: f64,
    free_angle_beta: f64,

    /// Відкладене «примусове» значення кутів (див. опис модуля)
    snap: Option<[f64; NUM_ANGLES]>,
}

fn deg(v: f64) -> f64 {
    v / 180.0 * Physics::PI
}

impl PneumoHose {
    pub fn new() -> Self {
        let mut base = DeviceBase::new();
        base.name = "BP".to_owned();
        base.memory_alloc(NUM_ANGLES);
        base.input_signals = vec![0.0; HOSE_SIZE_OF_INPUTS];
        base.output_signals = vec![0.0, 0.0, 1.0, 0.435, 0.157, 0.0, 0.0, 0.0];
        Self {
            base,
            state: HoseState::Free,
            epb: false,
            lines_num: 1,
            key_symbol_inc: KEY_UNDEFINED,
            key_modifier_inc: KEY_UNDEFINED,
            key_symbol_dec: KEY_UNDEFINED,
            key_modifier_dec: KEY_UNDEFINED,
            k_sound: 1.5,
            atm_flow_sound: SoundState::default(),
            is_side_slope_needed_to_fix: false,
            command_disconnect_fix: false,
            prev_command_disconnect_fix: false,
            command_unfix_connect: false,
            prev_command_unfix_connect: false,
            v_hose: Vec3::ZERO,
            v_right: Vec3::X,
            v_orth: Vec3::Y,
            v_up: Vec3::Z,
            root_pos: Vec3::ZERO,
            existing_side_angle: 0.0,
            free_side_angle: 0.0,
            fixed_side_angle: 0.0,
            side_gap: -0.01,
            existing_down_angle: deg(-45.0),
            free_down_angle: deg(-60.0),
            fixed_down_angle: deg(-60.0),
            existing_head_up_angle: deg(24.0),
            free_head_up_angle: deg(12.0),
            fixed_head_up_angle: deg(24.0),
            ready_to_connect_head_up_angle: deg(36.0),
            angle_omega: 8.0,
            free_angle_omega: 8.0,
            free_angle_beta: 1.0,
            snap: None,
        }
    }

    /// `PneumoHoseEPB`: рукав з лініями ЕПТ (за замовчуванням одна)
    pub fn new_epb() -> Self {
        let mut h = Self::new();
        h.epb = true;
        h.base.name = "BPepb".to_owned();
        h.set_lines_number(1);
        h
    }

    // ---------- керування ----------

    pub fn connect(&mut self) {
        if self.state == HoseState::Free {
            self.state = HoseState::DoConnect;
        }
    }

    /// Розз'єднати. Працює зі станом пристрою поза кроком (з вектором `y` у base).
    pub fn disconnect(&mut self) {
        let mut y = std::mem::take(&mut self.base.y);
        self.disconnect_on(&mut y);
        self.base.y = y;
    }

    fn disconnect_on(&mut self, y: &mut [f64]) {
        if self.state > HoseState::Free {
            if self.state == HoseState::Connected {
                // Для розз'єднання голівки треба повернути вгору + імпульс
                y[HEAD_UP_ANGLE] += self.ready_to_connect_head_up_angle;
                y[DOWN_ANGLE_VELOCITY] = 0.25;
                y[HEAD_UP_ANGLE_VELOCITY] = 0.5;
            }
            self.state = HoseState::Free;
        }
    }

    pub fn fix(&mut self) {
        if self.state == HoseState::Free {
            self.state = HoseState::DoFix;
        }
    }

    pub fn unfix(&mut self) {
        if self.state < HoseState::Free {
            self.state = HoseState::Free;
        }
    }

    /// 0 — роз'єднати (або закріпити), 1 — нейтраль, 2 — з'єднати (або зняти з підвісу)
    pub fn set_external_state(&mut self, mut command: i32) {
        // Legacy: пряме керування з клавіатури
        if let Some(k) = &self.base.pressed_keys {
            if !k.borrow().is_empty() {
                let keys = Some(k);
                if key_state(keys, self.key_symbol_dec) && is_modifier(keys, self.key_modifier_dec) {
                    command = 0;
                } else if key_state(keys, self.key_symbol_inc) && is_modifier(keys, self.key_modifier_inc) {
                    command = 2;
                }
            }
        }
        match command {
            0 => {
                self.command_disconnect_fix = true;
                self.command_unfix_connect = false;
                self.prev_command_unfix_connect = false;
            }
            2 => {
                self.command_unfix_connect = true;
                self.command_disconnect_fix = false;
                self.prev_command_disconnect_fix = false;
            }
            _ => {
                self.prev_command_disconnect_fix = false;
                self.prev_command_unfix_connect = false;
            }
        }
    }

    pub fn set_key_connect(&mut self, symbol: u16, modifier: u16) {
        self.key_symbol_inc = symbol;
        self.key_modifier_inc = modifier;
    }

    pub fn set_key_disconnect(&mut self, symbol: u16, modifier: u16) {
        self.key_symbol_dec = symbol;
        self.key_modifier_dec = modifier;
    }

    // ---------- стан ----------

    pub fn state(&self) -> HoseState {
        self.state
    }

    pub fn is_connected(&self) -> bool {
        self.state == HoseState::Connected
    }

    pub fn is_fixed(&self) -> bool {
        self.state == HoseState::Fixed
    }

    // ---------- налаштування від вагона ----------

    pub fn set_pressure(&mut self, v: f64) {
        self.base.output_signals[HOSE_OUTPUT_PIPE_PRESSURE] = v;
    }

    pub fn set_flow_coeff(&mut self, v: f64) {
        self.base.output_signals[HOSE_OUTPUT_FLOW_COEFF] = v;
    }

    pub fn set_middle_length(&mut self, v: f64) {
        self.base.output_signals[HOSE_OUTPUT_LENGTH_MIDDLE] = v;
    }

    pub fn set_head_length(&mut self, v: f64) {
        self.base.output_signals[HOSE_OUTPUT_LENGTH_HEAD] = v;
    }

    pub fn set_root_position(&mut self, p: Vec3) {
        self.root_pos = p;
    }

    pub fn root_position(&self) -> Vec3 {
        self.root_pos
    }

    pub fn set_side_angles(&mut self, existing: f64, free: f64, fixed: f64) {
        self.existing_side_angle = existing;
        self.free_side_angle = free;
        self.fixed_side_angle = fixed;
    }

    pub fn set_down_angles(&mut self, existing: f64, free: f64, fixed: f64) {
        self.existing_down_angle = existing;
        self.free_down_angle = free;
        self.fixed_down_angle = fixed;
    }

    pub fn set_head_up_angles(&mut self, existing: f64, free: f64, fixed: f64, ready_to_connect: f64) {
        self.existing_head_up_angle = existing;
        self.free_head_up_angle = free;
        self.fixed_head_up_angle = fixed;
        self.ready_to_connect_head_up_angle = ready_to_connect;
    }

    pub fn set_slope_state(&mut self, side_slope_needed: bool) {
        self.is_side_slope_needed_to_fix = side_slope_needed;
    }

    /// Положення рухомої одиниці та її локальні осі у світі
    /// (для рукава ззаду — осі вліво й назад, тобто `right` і `orth` зі знаком мінус)
    pub fn set_vehicle_position(&mut self, position: Vec3, right: Vec3, orth: Vec3, up: Vec3) {
        self.v_right = right;
        self.v_orth = orth;
        self.v_up = up;
        let p = position + right * self.root_pos.x + orth * self.root_pos.y + up * self.root_pos.z;
        self.base.output_signals[HOSE_OUTPUT_ROOT_COORD_X] = p.x;
        self.base.output_signals[HOSE_OUTPUT_ROOT_COORD_Y] = p.y;
        self.base.output_signals[HOSE_OUTPUT_ROOT_COORD_Z] = p.z;
    }

    // ---------- читання ----------

    /// Потік через рукав у магістраль; без сусіда — витік в атмосферу
    pub fn flow(&self) -> f64 {
        if self.base.is_linked {
            self.base.input_signals[HOSE_INPUT_FLOW_TO_PIPE]
        } else {
            -(self.base.output_signals[HOSE_OUTPUT_FLOW_COEFF] * self.base.output_signals[HOSE_OUTPUT_PIPE_PRESSURE])
        }
    }

    /// Кути для анімації: за вирахуванням конструктивних
    pub fn side_angle(&self) -> f64 {
        self.y(SIDE_ANGLE) - self.existing_side_angle
    }

    pub fn down_angle(&self) -> f64 {
        self.y(DOWN_ANGLE) - self.existing_down_angle
    }

    pub fn head_up_angle(&self) -> f64 {
        self.y(HEAD_UP_ANGLE) - self.existing_head_up_angle
    }

    pub fn slope_state(&self) -> f64 {
        self.y(SIDE_SLOPE)
    }

    pub fn connection_point(&self) -> Vec3 {
        self.v_hose
    }

    // ---------- лінії ЕПТ ----------

    pub fn set_lines_number(&mut self, num: usize) {
        self.lines_num = num;
        let size = BEGIN_OF_EPB_LINE_SIGNALS + num * SIZE_OF_SIGNALS_PER_EPB_LINE;
        self.base.input_signals.resize(size, 0.0);
        self.base.output_signals.resize(size, 0.0);
        self.base.output_signals[HOSE_OUTPUT_EPB_LINES_NUM] = num as f64;
    }

    pub fn lines_number(&self) -> usize {
        self.lines_num
    }

    pub fn connected_lines_number(&self) -> usize {
        self.base.input_signals.get(HOSE_INPUT_EPB_CONNECTED_NUM).copied().unwrap_or(0.0) as usize
    }

    fn line_idx(idx: usize, field: usize) -> usize {
        BEGIN_OF_EPB_LINE_SIGNALS + idx * SIZE_OF_SIGNALS_PER_EPB_LINE + field
    }

    fn set_line_out(&mut self, idx: usize, field: usize, v: f64) {
        if let Some(s) = self.base.output_signals.get_mut(Self::line_idx(idx, field)) {
            *s = v;
        }
    }

    fn line_in(&self, idx: usize, field: usize) -> f64 {
        self.base.input_signals.get(Self::line_idx(idx, field)).copied().unwrap_or(0.0)
    }

    pub fn set_voltage(&mut self, idx: usize, v: f64) {
        self.set_line_out(idx, EPB_LINE_VOLTAGE, v);
    }

    pub fn set_frequency(&mut self, idx: usize, v: f64) {
        self.set_line_out(idx, EPB_LINE_FREQUENCY, v);
    }

    pub fn set_current(&mut self, idx: usize, v: f64) {
        self.set_line_out(idx, EPB_LINE_CURRENT, v);
    }

    pub fn voltage(&self, idx: usize) -> f64 {
        self.line_in(idx, EPB_LINE_VOLTAGE)
    }

    pub fn frequency(&self, idx: usize) -> f64 {
        self.line_in(idx, EPB_LINE_FREQUENCY)
    }

    pub fn current(&self, idx: usize) -> f64 {
        self.line_in(idx, EPB_LINE_CURRENT)
    }

    // ---------- внутрішнє ----------

    fn angles_ready(y: &[f64], side: f64, down: f64, head_up: f64, slope: f64) -> bool {
        (side - y[SIDE_ANGLE]).abs() < 0.01
            && (down - y[DOWN_ANGLE]).abs() < 0.01
            && (head_up - y[HEAD_UP_ANGLE]).abs() < 0.01
            && (slope - y[SIDE_SLOPE]).abs() < 0.01
    }

    fn set_snap(&mut self, side: f64, down: f64, head_up: f64, slope: f64, dydt: &mut [f64]) {
        self.snap = Some([side, down, head_up, 0.0, 0.0, slope]);
        dydt[..NUM_ANGLES].fill(0.0);
    }
}

impl Default for PneumoHose {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for PneumoHose {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }

    fn sound_state(&self, idx: usize) -> SoundState {
        match idx {
            sounds::PIPE_DRAIN_FLOW_SOUND => self.atm_flow_sound,
            sounds::CONNECT_SOUND => SoundState::playing(self.is_connected()),
            sounds::DISCONNECT_SOUND => SoundState::playing(!self.is_connected()),
            _ => SoundState::default(),
        }
    }

    fn sound_signal(&self, idx: usize) -> f32 {
        match idx {
            sounds::PIPE_DRAIN_FLOW_SOUND => self.atm_flow_sound.signal(),
            sounds::CONNECT_SOUND => SoundState::create_sound_signal(self.is_connected()),
            sounds::DISCONNECT_SOUND => SoundState::create_sound_signal(!self.is_connected()),
            _ => SoundState::create_sound_signal(false),
        }
    }

    fn pre_step(&mut self, y: &mut [f64], _t: f64) {
        let ref_connected = self.base.input_signals[HOSE_INPUT_REF_CONNECTED];
        let ref_state = self.base.output_signals[HOSE_OUTPUT_REF_STATE];

        if ref_connected == 0.0 && self.state == HoseState::Connected {
            // Модуль з'єднання наказав розійтись
            self.disconnect_on(y);
        }
        if ref_connected == 0.0 && self.state == HoseState::DoConnect && ref_state == 1.0 {
            // Модуль з'єднання не підтвердив зчеплення — скасовуємо
            self.disconnect_on(y);
        }

        if self.command_disconnect_fix {
            if !self.prev_command_disconnect_fix {
                self.prev_command_disconnect_fix = true;
                if self.state > HoseState::Free {
                    self.disconnect_on(y);
                } else {
                    self.fix();
                }
            }
        } else if ref_connected == 1.0 || (self.command_unfix_connect && !self.prev_command_unfix_connect) {
            self.prev_command_unfix_connect = true;
            if self.state < HoseState::Free {
                self.unfix();
            } else {
                self.connect();
            }
        }

        self.command_disconnect_fix = false;
        self.command_unfix_connect = false;
    }

    fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], _t: f64) {
        if self.state <= HoseState::Free {
            self.base.output_signals[HOSE_OUTPUT_REF_STATE] = -1.0;
            self.atm_flow_sound.state = 1;
            self.atm_flow_sound.volume = (self.k_sound * self.flow().cbrt()) as f32;

            match self.state {
                HoseState::Free => {
                    // Кути прямують до вільних, звисання — із інерцією (розгойдування)
                    dydt[SIDE_ANGLE] = (self.free_side_angle - y[SIDE_ANGLE]) * self.angle_omega;
                    dydt[DOWN_ANGLE] = y[DOWN_ANGLE_VELOCITY];
                    dydt[HEAD_UP_ANGLE] = y[HEAD_UP_ANGLE_VELOCITY];
                    dydt[DOWN_ANGLE_VELOCITY] = self.free_angle_omega * (self.free_down_angle - y[DOWN_ANGLE])
                        - self.free_angle_beta * y[DOWN_ANGLE_VELOCITY];
                    dydt[HEAD_UP_ANGLE_VELOCITY] = self.free_angle_omega * (self.free_head_up_angle - y[HEAD_UP_ANGLE])
                        - self.free_angle_beta * y[HEAD_UP_ANGLE_VELOCITY];
                    dydt[SIDE_SLOPE] = -y[SIDE_SLOPE] * self.angle_omega;
                }
                HoseState::DoFix => {
                    let slope = f64::from(u8::from(self.is_side_slope_needed_to_fix));
                    if Self::angles_ready(y, self.fixed_side_angle, self.fixed_down_angle, self.fixed_head_up_angle, slope) {
                        self.state = HoseState::Fixed;
                        self.set_snap(self.fixed_side_angle, self.fixed_down_angle, self.fixed_head_up_angle, slope, dydt);
                    } else {
                        dydt[SIDE_ANGLE] = (self.fixed_side_angle - y[SIDE_ANGLE]) * self.angle_omega;
                        dydt[DOWN_ANGLE] = (self.fixed_down_angle - y[DOWN_ANGLE]) * self.angle_omega;
                        dydt[HEAD_UP_ANGLE] = (self.fixed_head_up_angle - y[HEAD_UP_ANGLE]) * self.angle_omega;
                        dydt[DOWN_ANGLE_VELOCITY] = 0.0;
                        dydt[HEAD_UP_ANGLE_VELOCITY] = 0.0;
                        dydt[SIDE_SLOPE] = (slope - y[SIDE_SLOPE]) * self.angle_omega;
                    }
                }
                _ => {} // Fixed: кути не змінюються
            }
            return;
        }

        // Connected / DoConnect: кути до точки з'єднання
        let sig = &self.base.input_signals;
        let out = &self.base.output_signals;
        if self.base.is_linked {
            let v = Vec3::new(
                sig[HOSE_INPUT_HEAD_ROOT_COORD_X] - out[HOSE_OUTPUT_ROOT_COORD_X],
                sig[HOSE_INPUT_HEAD_ROOT_COORD_Y] - out[HOSE_OUTPUT_ROOT_COORD_Y],
                sig[HOSE_INPUT_HEAD_ROOT_COORD_Z] - out[HOSE_OUTPUT_ROOT_COORD_Z],
            );
            // у локальні осі рухомої одиниці
            self.v_hose = Vec3::new(self.v_right.dot(v), self.v_orth.dot(v), self.v_up.dot(v));
        } else {
            // Команда «з'єднати» без сусіда: піднімаємо в горизонталь, потім скине
            let m = out[HOSE_OUTPUT_LENGTH_MIDDLE];
            self.v_hose = Vec3::new(m * self.existing_side_angle.sin(), m * self.existing_side_angle.cos(), 0.0);
        }

        let v_unit = self.v_hose.normalize();
        let mut ref_head_up = self.base.input_signals[HOSE_INPUT_HEAD_ROOT_ANGLE_UP];
        let mid = self.base.output_signals[HOSE_OUTPUT_LENGTH_MIDDLE];
        let head = self.base.output_signals[HOSE_OUTPUT_LENGTH_HEAD];

        // Голівки змикаються не по осі рукава — трохи розводимо
        let len_mid = ref_head_up.cos() * mid;
        let gap_angle = (self.side_gap / (len_mid + head)).asin();
        let ref_side = gap_angle
            + if v_unit.y < 0.0 {
                Physics::PI + v_unit.x.atan2(v_unit.y)
            } else {
                v_unit.x.atan2(v_unit.y)
            };
        let ref_down = if v_unit.y < 0.0 { -Physics::PI - v_unit.z.asin() } else { v_unit.z.asin() };

        if self.state == HoseState::DoConnect {
            if self.base.input_signals[HOSE_INPUT_IS_CONNECTED] == 1.0 {
                self.state = HoseState::Connected;
                self.base.output_signals[HOSE_OUTPUT_REF_STATE] = 0.0;
            } else {
                // Голівки треба повернути вгору, щоб з'єднати
                ref_head_up += self.ready_to_connect_head_up_angle;
                if Self::angles_ready(y, ref_side, ref_down, ref_head_up, 0.0) {
                    self.base.output_signals[HOSE_OUTPUT_REF_STATE] = 1.0;
                } else {
                    dydt[SIDE_ANGLE] = (ref_side - y[SIDE_ANGLE]) * self.angle_omega;
                    dydt[DOWN_ANGLE] = (ref_down - y[DOWN_ANGLE]) * self.angle_omega;
                    dydt[HEAD_UP_ANGLE] = (ref_head_up - y[HEAD_UP_ANGLE]) * self.angle_omega;
                    dydt[DOWN_ANGLE_VELOCITY] = 0.0;
                    dydt[HEAD_UP_ANGLE_VELOCITY] = 0.0;
                    dydt[SIDE_SLOPE] = -y[SIDE_SLOPE] * self.angle_omega;
                    return;
                }
            }
        }

        // Рукав стежить за точкою з'єднання
        self.set_snap(ref_side, ref_down, ref_head_up, 0.0, dydt);
    }

    fn post_step(&mut self, y: &mut [f64], _t: f64) {
        if let Some(s) = self.snap.take() {
            y[..NUM_ANGLES].copy_from_slice(&s);
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        const SEC: &str = "Device";
        // `load_configuration` перевиділяє стан за `Order` (за замовчуванням 1);
        // рукаву завжди потрібно шість кутів, навіть якщо в XML немає `Order`
        if self.base.y.len() < NUM_ANGLES {
            self.base.memory_alloc(NUM_ANGLES);
        }
        if self.epb {
            if let Some(n) = cfg.get_int(SEC, "LinesNum").filter(|&n| n > 0) {
                self.set_lines_number(n as usize);
            }
        }
        if let Some(n) = cfg.get_string(SEC, "Name") {
            self.base.name = n;
        }
        if let Some(v) = cfg.get_double(SEC, "K_sound") {
            self.k_sound = v;
        }
        if let Some(pos) = cfg.get_string(SEC, "RootPosition") {
            let v: Vec<f64> = pos.split_whitespace().filter_map(|s| s.parse().ok()).collect();
            if let [x, y, z, ..] = v[..] {
                self.root_pos = Vec3::new(x, y, z);
            }
        }
        if let Some(v) = cfg.get_double(SEC, "MiddleLength") {
            self.set_middle_length(v);
        }
        if let Some(v) = cfg.get_double(SEC, "HeadLength") {
            self.set_head_length(v);
        }
        let angles: [(&str, &mut f64); 10] = [
            ("ExistingSideAngle", &mut self.existing_side_angle),
            ("FreeSideAngle", &mut self.free_side_angle),
            ("FixedSideAngle", &mut self.fixed_side_angle),
            ("ExistingDownAngle", &mut self.existing_down_angle),
            ("FreeDownAngle", &mut self.free_down_angle),
            ("FixedDownAngle", &mut self.fixed_down_angle),
            ("ExistingHeadUpAngle", &mut self.existing_head_up_angle),
            ("FreeHeadUpAngle", &mut self.free_head_up_angle),
            ("FixedHeadUpAngle", &mut self.fixed_head_up_angle),
            ("ReadyToConnectHeadUpAngle", &mut self.ready_to_connect_head_up_angle),
        ];
        // Кути в конфігу — у градусах
        for (key, field) in angles {
            if let Some(v) = cfg.get_double(SEC, key) {
                *field = deg(v);
            }
        }
        if let Some(v) = cfg.get_double(SEC, "SideGap") {
            self.side_gap = v;
        }
        if let Some(v) = cfg.get_bool(SEC, "SideSlope") {
            self.is_side_slope_needed_to_fix = v;
        }
        if let Some(v) = cfg.get_double(SEC, "AngleOmega") {
            self.angle_omega = v;
        }
        if let Some(v) = cfg.get_double(SEC, "FreeAngleOmega") {
            self.free_angle_omega = v;
        }
        if let Some(v) = cfg.get_double(SEC, "FreeAngleBeta") {
            self.free_angle_beta = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(h: &mut PneumoHose, seconds: f64) {
        let dt = 0.002;
        for i in 0..(seconds / dt) as usize {
            h.step(i as f64 * dt, dt);
        }
    }

    #[test]
    fn free_hose_settles_to_free_angles_and_vents() {
        let mut h = PneumoHose::new();
        h.set_pressure(0.5);
        run(&mut h, 20.0);
        assert!((h.y(DOWN_ANGLE) - deg(-60.0)).abs() < 0.01);
        assert!((h.y(HEAD_UP_ANGLE) - deg(12.0)).abs() < 0.01);
        assert_eq!(h.output_signal(HOSE_OUTPUT_REF_STATE), -1.0);
        assert_eq!(h.sound_state(sounds::PIPE_DRAIN_FLOW_SOUND).state, 1);
        // без сусіда — витік в атмосферу
        assert!((h.flow() + 0.5).abs() < 1e-12);
    }

    #[test]
    fn fix_then_unfix() {
        let mut h = PneumoHose::new();
        h.set_slope_state(true);
        h.fix();
        assert_eq!(h.state(), HoseState::DoFix);
        run(&mut h, 3.0);
        assert!(h.is_fixed());
        assert!((h.slope_state() - 1.0).abs() < 1e-9);
        assert!((h.y(DOWN_ANGLE) - deg(-60.0)).abs() < 1e-9, "кути зафіксовано точно");
        h.unfix();
        assert_eq!(h.state(), HoseState::Free);
        // fix/unfix у невідповідних станах нічого не роблять
        h.unfix();
        assert_eq!(h.state(), HoseState::Free);
    }

    #[test]
    fn external_command_toggles_fix_and_connect() {
        let mut h = PneumoHose::new();
        h.set_external_state(0);
        run(&mut h, 0.01);
        assert_eq!(h.state(), HoseState::DoFix, "вільний рукав: 0 = закріпити");
        run(&mut h, 3.0);
        assert!(h.is_fixed());
        h.set_external_state(2);
        run(&mut h, 0.01);
        assert_eq!(h.state(), HoseState::Free, "закріплений: 2 = зняти з підвісу");
        // утримання команди спрацьовує один раз, поки не буде нейтралі
        h.set_external_state(2);
        run(&mut h, 0.01);
        assert_eq!(h.state(), HoseState::Free);
        h.set_external_state(1);
        h.set_external_state(2);
        run(&mut h, 0.01);
        assert_eq!(h.state(), HoseState::DoConnect);
    }

    #[test]
    fn connect_without_neighbour_is_cancelled_by_joint_silence() {
        let mut h = PneumoHose::new();
        h.connect();
        assert_eq!(h.state(), HoseState::DoConnect);
        // кути дотягнуться, рукав видасть REF_STATE=1, а HOSE_INPUT_REF_CONNECTED=0
        // (з'єднання не підтвердило) скасує команду на наступному кроці
        run(&mut h, 4.0);
        assert_eq!(h.state(), HoseState::Free);
    }

    #[test]
    fn full_connection_with_joint_signals() {
        let mut h = PneumoHose::new();
        h.link();
        h.set_vehicle_position(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z);
        h.connect();
        // З'єднання «погоджується»: ref_connected=1, точка голівки попереду
        h.set_input_signal(HOSE_INPUT_REF_CONNECTED, 1.0);
        h.set_input_signal(HOSE_INPUT_HEAD_ROOT_COORD_Y, 0.6);
        h.set_input_signal(HOSE_INPUT_HEAD_ROOT_COORD_Z, -0.1);
        h.set_input_signal(HOSE_INPUT_HEAD_ROOT_ANGLE_UP, deg(10.0));
        let mut ready = false;
        for i in 0..2000 {
            h.step(i as f64 * 0.002, 0.002);
            if h.output_signal(HOSE_OUTPUT_REF_STATE) == 1.0 {
                ready = true;
                h.set_input_signal(HOSE_INPUT_IS_CONNECTED, 1.0);
            }
        }
        assert!(ready, "рукав мусить подати команду «з'єднати»");
        assert!(h.is_connected());
        assert_eq!(h.output_signal(HOSE_OUTPUT_REF_STATE), 0.0);
        assert!(h.sound_signal(sounds::CONNECT_SOUND) > 0.0);
        // Потік береться зі входу з'єднання
        h.set_input_signal(HOSE_INPUT_FLOW_TO_PIPE, 0.25);
        assert_eq!(h.flow(), 0.25);

        // З'єднання скасувало ref_connected: рукав падає, голівка отримує імпульс вгору
        h.set_input_signal(HOSE_INPUT_REF_CONNECTED, 0.0);
        h.set_input_signal(HOSE_INPUT_IS_CONNECTED, 0.0);
        h.step(10.0, 0.002);
        assert_eq!(h.state(), HoseState::Free);
        assert!(h.y(HEAD_UP_ANGLE_VELOCITY) > 0.0);
    }

    #[test]
    fn disconnect_outside_step_uses_base_state() {
        let mut h = PneumoHose::new();
        h.state = HoseState::Connected;
        h.disconnect();
        assert_eq!(h.state(), HoseState::Free);
        assert_eq!(h.y(DOWN_ANGLE_VELOCITY), 0.25);
        assert!((h.y(HEAD_UP_ANGLE) - deg(36.0)).abs() < 1e-12);
    }

    #[test]
    fn root_in_world_follows_vehicle() {
        let mut h = PneumoHose::new();
        h.set_root_position(Vec3::new(0.5, 2.0, 0.8));
        // рукав ззаду: осі вліво й назад
        h.set_vehicle_position(Vec3::new(10.0, 20.0, 0.0), -Vec3::X, -Vec3::Y, Vec3::Z);
        assert!((h.output_signal(HOSE_OUTPUT_ROOT_COORD_X) - 9.5).abs() < 1e-12);
        assert!((h.output_signal(HOSE_OUTPUT_ROOT_COORD_Y) - 18.0).abs() < 1e-12);
        assert!((h.output_signal(HOSE_OUTPUT_ROOT_COORD_Z) - 0.8).abs() < 1e-12);
    }

    #[test]
    fn epb_lines_signals() {
        let mut h = PneumoHose::new_epb();
        assert_eq!(h.name(), "BPepb");
        h.set_lines_number(2);
        assert_eq!(h.output_signal(HOSE_OUTPUT_EPB_LINES_NUM), 2.0);
        assert_eq!(h.base().input_signals.len(), BEGIN_OF_EPB_LINE_SIGNALS + 6);
        h.set_voltage(1, 50.0);
        h.set_current(1, 2.0);
        let base = BEGIN_OF_EPB_LINE_SIGNALS + 3;
        assert_eq!(h.output_signal(base + EPB_LINE_VOLTAGE), 50.0);
        assert_eq!(h.output_signal(base + EPB_LINE_CURRENT), 2.0);
        // за межами — тихо ігнорується
        h.set_voltage(9, 1.0);
        assert_eq!(h.voltage(9), 0.0);
        h.set_input_signal(base + EPB_LINE_VOLTAGE, 40.0);
        assert_eq!(h.voltage(1), 40.0);
        h.set_input_signal(HOSE_INPUT_EPB_CONNECTED_NUM, 2.0);
        assert_eq!(h.connected_lines_number(), 2);
    }
}
