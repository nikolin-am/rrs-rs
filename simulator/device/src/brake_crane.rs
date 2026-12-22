//! Кран машиніста (базовий). Порт C++ класу `BrakeCrane`.
//!
//! Ієрархія C++: Device -> BrakeDevice -> BrakeCrane -> конкретний кран.
//!
//! Особливість: `BrakeCrane` у C++ сам перевизначає віртуальні методи `Device`
//! (`ode_system`, `getSoundState`, `getSoundSignal`). Субтрейт у Rust не може
//! дати реалізацію за замовчуванням для методу супертрейту, тому ця логіка
//! живе в `BrakeCraneBase`, а конкретний кран явно делегує до неї в `impl Device`
//! — так само, як у C++ нащадок викликав би `BrakeCrane::ode_system(...)`.

use crate::brake_device::BrakeDevice;
use crate::device::DeviceBase;
use common_headers::sound_signal::SoundState;

/// Тиск у зрівнювальному резервуарі (індекс у векторі стану)
pub const ER_PRESSURE: usize = 0;

/// Індекси звуків крана
pub mod sounds {
    pub const NUM_SOUNDS: usize = 6;
    /// Перемикання позиції
    pub const CHANGE_POS: usize = 0;
    /// Стабілізатор зрівнювального резервуара
    pub const ER_STAB: usize = 1;
    /// Наповнення зрівнювального резервуара
    pub const ER_FILL_FLOW: usize = 2;
    /// Спорожнення зрівнювального резервуара
    pub const ER_DRAIN_FLOW: usize = 3;
    /// Наповнення гальмівної магістралі
    pub const BP_FILL_FLOW: usize = 4;
    /// Спорожнення гальмівної магістралі
    pub const BP_DRAIN_FLOW: usize = 5;
}

//------------------------------------------------------------------------------
// Стан
//------------------------------------------------------------------------------
pub struct BrakeCraneBase {
    pub device: DeviceBase,

    /// Положення перекриші
    pub is_hold: bool,
    /// Положення гальмування
    pub is_brake: bool,
    /// Зарядний тиск
    pub p0: f64,
    /// Об'єм зрівнювального резервуара
    pub v_er: f64,

    /// Тиск у живильній магістралі
    pub p_fl: f64,
    /// Тиск у гальмівній магістралі
    pub p_bp: f64,
    /// Потік у живильну магістраль
    pub q_fl: f64,
    /// Потік у гальмівну магістраль
    pub q_bp: f64,

    /// Стан звуків
    pub sounds: [SoundState; sounds::NUM_SOUNDS],

    /// Потік у зрівнювальний резервуар (private у C++ — лише через сетер)
    q_er: f64,
}

impl Default for BrakeCraneBase {
    fn default() -> Self {
        Self {
            device: DeviceBase::new(),
            is_hold: false,
            is_brake: false,
            p0: 0.5,
            v_er: 1.0,
            p_fl: 0.0,
            p_bp: 0.0,
            q_fl: 0.0,
            q_bp: 0.0,
            sounds: Default::default(),
            q_er: 0.0,
        }
    }
}

impl BrakeCraneBase {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_er_flow(&mut self, value: f64) {
        self.q_er = value;
    }

    /// `BrakeCrane::ode_system` з C++ — викликай з `impl Device` конкретного крана.
    pub fn ode_system(&self, _y: &[f64], dydt: &mut [f64], _t: f64) {
        dydt[ER_PRESSURE] = self.q_er / self.v_er;
    }

    /// `BrakeCrane::getSoundState` з C++
    pub fn sound_state(&self, idx: usize) -> SoundState {
        self.sounds.get(idx).cloned().unwrap_or_default()
    }

    /// `BrakeCrane::getSoundSignal` з C++
    pub fn sound_signal(&self, idx: usize) -> f32 {
        self.sounds
            .get(idx)
            .map_or_else(|| SoundState::create_sound_signal(false), SoundState::signal)
    }
}

//------------------------------------------------------------------------------
// Поведінка
//------------------------------------------------------------------------------
pub trait BrakeCrane: BrakeDevice {
    fn crane(&self) -> &BrakeCraneBase;
    fn crane_mut(&mut self) -> &mut BrakeCraneBase;

    // ---- чисто віртуальні в C++ ----

    /// Задати позицію крана
    fn set_handle_position(&mut self, position: i32);
    /// Назва поточної позиції
    fn position_name(&self) -> &str;
    /// Положення рукоятки
    fn handle_position(&self) -> f64;

    // ---- з реалізацією ----

    fn is_hold(&self) -> bool {
        self.crane().is_hold
    }

    fn is_brake(&self) -> bool {
        self.crane().is_brake
    }

    /// Задати зарядний тиск
    fn set_charge_pressure(&mut self, value: f64) {
        self.crane_mut().p0 = value;
    }

    /// Задати тиск у живильній магістралі
    fn set_fl_pressure(&mut self, value: f64) {
        self.crane_mut().p_fl = value;
    }

    /// Потік у живильну магістраль
    fn fl_flow(&self) -> f64 {
        self.crane().q_fl
    }

    /// Задати тиск у гальмівній магістралі
    fn set_bp_pressure(&mut self, value: f64) {
        self.crane_mut().p_bp = value;
    }

    /// Потік у гальмівну магістраль
    fn bp_flow(&self) -> f64 {
        self.crane().q_bp
    }

    /// Задати потік у зрівнювальний резервуар
    fn set_er_flow(&mut self, value: f64) {
        self.crane_mut().set_er_flow(value);
    }

    /// Тиск у зрівнювальному резервуарі
    fn er_pressure(&self) -> f64 {
        self.y(ER_PRESSURE)
    }
}

//------------------------------------------------------------------------------
// Приклад: умовний двопозиційний кран (відпуск / гальмування)
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Device;

    struct TwoPosCrane {
        base: BrakeCraneBase,
        position: i32,
    }

    impl TwoPosCrane {
        fn new() -> Self {
            Self {
                base: BrakeCraneBase::new(),
                position: 0,
            }
        }
    }

    impl Device for TwoPosCrane {
        fn base(&self) -> &DeviceBase {
            &self.base.device
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base.device
        }

        fn pre_step(&mut self, y: &mut [f64], _t: f64) {
            let b = &mut self.base;
            let target = if self.position == 0 { b.p0 } else { 0.0 };
            b.set_er_flow(0.5 * (target - y[ER_PRESSURE]));
            b.q_bp = 0.1 * (y[ER_PRESSURE] - b.p_bp);
            b.is_brake = self.position == 1;
        }

        // Явне делегування до "батьківської" реалізації
        fn ode_system(&mut self, y: &[f64], dydt: &mut [f64], t: f64) {
            self.base.ode_system(y, dydt, t);
        }
        fn sound_state(&self, idx: usize) -> SoundState {
            self.base.sound_state(idx)
        }
        fn sound_signal(&self, idx: usize) -> f32 {
            self.base.sound_signal(idx)
        }
    }

    impl BrakeDevice for TwoPosCrane {}

    impl BrakeCrane for TwoPosCrane {
        fn crane(&self) -> &BrakeCraneBase {
            &self.base
        }
        fn crane_mut(&mut self) -> &mut BrakeCraneBase {
            &mut self.base
        }

        fn set_handle_position(&mut self, position: i32) {
            if position != self.position {
                self.base.sounds[sounds::CHANGE_POS].play();
            }
            self.position = position.clamp(0, 1);
        }
        fn position_name(&self) -> &str {
            ["Відпуск", "Гальмування"][self.position as usize]
        }
        fn handle_position(&self) -> f64 {
            f64::from(self.position)
        }
    }

    #[test]
    fn er_charges_then_drains() {
        let mut c = TwoPosCrane::new();
        c.set_charge_pressure(0.5);

        for i in 0..2000 {
            c.step(i as f64 * 0.01, 0.01);
        }
        assert!((c.er_pressure() - 0.5).abs() < 1e-3);
        assert!(c.bp_flow() > 0.0);

        c.set_handle_position(1);
        for i in 0..2000 {
            c.step(i as f64 * 0.01, 0.01);
        }
        assert!(c.er_pressure() < 1e-3);
        assert!(c.is_brake());
        assert_eq!(c.position_name(), "Гальмування");
    }

    #[test]
    fn works_as_trait_object() {
        let mut cranes: Vec<Box<dyn BrakeCrane>> = vec![Box::new(TwoPosCrane::new())];
        for c in cranes.iter_mut() {
            c.init(0.5, 0.9); // BrakeDevice
            c.set_handle_position(1); // BrakeCrane
            c.step(0.0, 0.01); // Device
            let _ = c.sound_signal(sounds::CHANGE_POS); // Device, делеговано в base
            let _ = c.sound_signal(100); // поза межами — дефолт
        }
        assert_eq!(cranes[0].handle_position(), 1.0);
    }
}
