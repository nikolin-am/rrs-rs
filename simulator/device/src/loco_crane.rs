//! Кран допоміжного (локомотивного) гальма. Порт C++ класу `LocoCrane`.
//!
//! Гальмує лише локомотив: керує магістраллю гальмівних циліндрів (ГЦ)
//! та імпульсною магістраллю (ІМ) від повітророзподільника.
//!
//! Ієрархія C++: Device -> BrakeDevice -> LocoCrane -> конкретний кран (254 тощо).
//! Схема та сама, що з `BrakeCrane`: стан у `LocoCraneBase`, поведінка в трейті,
//! а перевизначення методів `Device` (звуки) — через явне делегування до base.

use crate::brake_device::BrakeDevice;
use crate::device::DeviceBase;
use common_headers::sound_signal::SoundState;

/// Індекси звуків крана
pub mod sounds {
    pub const NUM_SOUNDS: usize = 3;
    /// Перемикання положення
    pub const CHANGE_POS: usize = 0;
    /// Наповнення магістралі ГЦ
    pub const BC_FILL_FLOW: usize = 1;
    /// Спорожнення магістралі ГЦ
    pub const BC_DRAIN_FLOW: usize = 2;
}

//------------------------------------------------------------------------------
// Стан
//------------------------------------------------------------------------------
pub struct LocoCraneBase {
    pub device: DeviceBase,

    /// Положення рукоятки
    pub pos: f64,
    /// Ознака відпуску гальм локомотива (0.0 / 1.0 — йде множником у формули)
    pub is_release: f64,

    /// Тиск у живильній магістралі
    pub p_fl: f64,
    /// Тиск у магістралі ГЦ
    pub p_bc: f64,
    /// Тиск в імпульсній магістралі
    pub p_il: f64,

    /// Потік у живильну магістраль
    pub q_fl: f64,
    /// Потік у магістраль ГЦ
    pub q_bc: f64,
    /// Потік в імпульсну магістраль
    pub q_il: f64,

    /// Стан звуків
    pub sounds: [SoundState; sounds::NUM_SOUNDS],
}

impl Default for LocoCraneBase {
    fn default() -> Self {
        Self {
            device: DeviceBase::new(),
            pos: 0.0,
            is_release: 0.0,
            p_fl: 0.0,
            p_bc: 0.0,
            p_il: 0.0,
            q_fl: 0.0,
            q_bc: 0.0,
            q_il: 0.0,
            sounds: Default::default(),
        }
    }
}

impl LocoCraneBase {
    pub fn new() -> Self {
        Self::default()
    }

    /// `LocoCrane::getSoundState` з C++
    pub fn sound_state(&self, idx: usize) -> SoundState {
        self.sounds.get(idx).cloned().unwrap_or_default()
    }

    /// `LocoCrane::getSoundSignal` з C++
    pub fn sound_signal(&self, idx: usize) -> f32 {
        self.sounds
            .get(idx)
            .map_or_else(|| SoundState::create_sound_signal(false), SoundState::signal)
    }
}

//------------------------------------------------------------------------------
// Поведінка
//------------------------------------------------------------------------------
pub trait LocoCrane: BrakeDevice {
    fn loco_crane(&self) -> &LocoCraneBase;
    fn loco_crane_mut(&mut self) -> &mut LocoCraneBase;

    // ---- чисто віртуальні в C++ ----

    /// Положення рукоятки (обертання)
    fn handle_position(&self) -> f64;
    /// Положення рукоятки (підйом по вертикальній осі)
    fn handle_shift(&self) -> f64;

    // ---- віртуальні з реалізацією ----

    /// Задати положення крана. У C++ віртуальний — конкретний кран може
    /// перевизначити (наприклад, обмежити діапазон чи додати звук).
    fn set_handle_position(&mut self, position: f64) {
        self.loco_crane_mut().pos = position;
    }

    // ---- звичайні ----

    /// Задати відпуск гальм локомотива
    fn release(&mut self, is_release: bool) {
        self.loco_crane_mut().is_release = if is_release { 1.0 } else { 0.0 };
    }

    /// Задати тиск у живильній магістралі
    fn set_fl_pressure(&mut self, value: f64) {
        self.loco_crane_mut().p_fl = value;
    }

    /// Потік у живильну магістраль
    fn fl_flow(&self) -> f64 {
        self.loco_crane().q_fl
    }

    /// Задати тиск у магістралі ГЦ
    fn set_bc_pressure(&mut self, value: f64) {
        self.loco_crane_mut().p_bc = value;
    }

    /// Потік у магістраль ГЦ
    fn bc_flow(&self) -> f64 {
        self.loco_crane().q_bc
    }

    /// Задати тиск в імпульсній магістралі (від повітророзподільника)
    fn set_il_pressure(&mut self, value: f64) {
        self.loco_crane_mut().p_il = value;
    }

    /// Потік в імпульсну магістраль
    fn il_flow(&self) -> f64 {
        self.loco_crane().q_il
    }
}

//------------------------------------------------------------------------------
// Приклад: умовний кран, що тримає в ГЦ тиск, пропорційний положенню ручки
//------------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Device;

    struct ProportionalCrane {
        base: LocoCraneBase,
        /// Максимальний тиск у ГЦ
        p_max: f64,
        k: f64,
    }

    impl ProportionalCrane {
        fn new() -> Self {
            Self {
                base: LocoCraneBase::new(),
                p_max: 0.4,
                k: 0.1,
            }
        }
    }

    impl Device for ProportionalCrane {
        fn base(&self) -> &DeviceBase {
            &self.base.device
        }
        fn base_mut(&mut self) -> &mut DeviceBase {
            &mut self.base.device
        }

        fn pre_step(&mut self, _y: &mut [f64], _t: f64) {
            let b = &mut self.base;
            // Відпуск скидає гальма локомотива, навіть якщо ІМ під тиском
            let p_ref = (b.pos * self.p_max).max(b.p_il * (1.0 - b.is_release));
            b.q_bc = self.k * (p_ref - b.p_bc);
            b.q_fl = -b.q_bc.max(0.0);
        }

        fn ode_system(&mut self, _y: &[f64], _dydt: &mut [f64], _t: f64) {}

        fn sound_state(&self, idx: usize) -> SoundState {
            self.base.sound_state(idx)
        }
        fn sound_signal(&self, idx: usize) -> f32 {
            self.base.sound_signal(idx)
        }
    }

    impl BrakeDevice for ProportionalCrane {}

    impl LocoCrane for ProportionalCrane {
        fn loco_crane(&self) -> &LocoCraneBase {
            &self.base
        }
        fn loco_crane_mut(&mut self) -> &mut LocoCraneBase {
            &mut self.base
        }
        fn handle_position(&self) -> f64 {
            self.base.pos
        }
        fn handle_shift(&self) -> f64 {
            self.base.is_release
        }
        // Перевизначаємо "віртуальний" сетер: обмежуємо діапазон 0..1
        fn set_handle_position(&mut self, position: f64) {
            self.base.pos = position.clamp(0.0, 1.0);
        }
    }

    fn run(c: &mut dyn LocoCrane, p_bc: &mut f64, seconds: f64) {
        let dt = 0.01;
        for i in 0..(seconds / dt) as usize {
            c.set_bc_pressure(*p_bc);
            c.step(i as f64 * dt, dt);
            *p_bc += c.bc_flow() * dt / 0.01;
        }
    }

    #[test]
    fn handle_controls_bc() {
        let mut c = ProportionalCrane::new();
        let mut p_bc = 0.0;

        c.set_handle_position(5.0); // обріжеться до 1.0
        assert_eq!(c.handle_position(), 1.0);
        run(&mut c, &mut p_bc, 10.0);
        assert!((p_bc - 0.4).abs() < 1e-3);
        assert!(c.fl_flow() <= 0.0);
    }

    #[test]
    fn release_overrides_impulse_line() {
        let mut c = ProportionalCrane::new();
        let mut p_bc = 0.0;

        // Поїзне гальмування через ІМ — локомотив гальмує
        c.set_il_pressure(0.3);
        run(&mut c, &mut p_bc, 10.0);
        assert!((p_bc - 0.3).abs() < 1e-3);

        // Відпуск гальм локомотива при загальмованому поїзді
        c.release(true);
        run(&mut c, &mut p_bc, 10.0);
        assert!(p_bc < 1e-3);
        assert_eq!(c.handle_shift(), 1.0);
    }

    #[test]
    fn works_as_trait_object() {
        let mut c: Box<dyn LocoCrane> = Box::new(ProportionalCrane::new());
        c.init(0.5, 0.9); // BrakeDevice
        c.set_handle_position(0.5); // LocoCrane — викликається перевизначена версія
        c.step(0.0, 0.01); // Device
        let _ = c.sound_signal(sounds::BC_FILL_FLOW);
        assert_eq!(c.handle_position(), 0.5);
    }
}
