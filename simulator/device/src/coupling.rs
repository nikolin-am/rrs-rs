//! Зчіпний пристрій вагона. Порт C++ класів `Coupling` та `CouplingSA3`.
//!
//! У C++ `CouplingSA3` — окремий модуль-нащадок, що перевизначає чотири
//! віртуальні методи. Тут це один тип із варіантом `CouplingKind`: пристрій
//! лежить у `DeviceRegistry` разом з іншими конекторами, і вагон звертається
//! до нього через `get_as_mut::<Coupling>()`, без `dyn`.

use physics::Physics;

use crate::coupling_data::*;
use crate::device::{ConfigReader, Device, DeviceBase};

/// Різновид зчепа
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CouplingKind {
    /// Базовий `Coupling`
    Standard,
    /// Автозчеп СА-3 із замком-тримачем (`CouplingSA3`)
    Sa3,
}

pub struct Coupling {
    base: DeviceBase,
    kind: CouplingKind,
    is_ref_state_command: bool,
    /// Тільки SA-3: замок-тримач утримує розчеплений стан
    is_lockkeeper_working: bool,
}

impl Coupling {
    pub fn new(kind: CouplingKind) -> Self {
        let mut base = DeviceBase::new();
        base.name = match kind {
            CouplingKind::Standard => "Coupling",
            CouplingKind::Sa3 => "SA3",
        }
        .to_owned();
        base.input_signals = vec![0.0; COUPL_SIZE_OF_INPUTS];
        base.output_signals = vec![0.0; COUPL_SIZE_OF_OUTPUTS];
        Self { base, kind, is_ref_state_command: false, is_lockkeeper_working: false }
    }

    /// Аналог `GET_MODULE(CouplingSA3)`
    pub fn sa3() -> Self {
        Self::new(CouplingKind::Sa3)
    }

    pub fn kind(&self) -> CouplingKind {
        self.kind
    }

    pub fn couple(&mut self) {
        match self.kind {
            CouplingKind::Standard => {
                self.base.output_signals[COUPL_OUTPUT_REF_STATE] = 1.0;
                self.is_ref_state_command = true;
            }
            CouplingKind::Sa3 => {
                self.is_lockkeeper_working = false;
                self.base.output_signals[COUPL_OUTPUT_REF_STATE] = 0.0;
            }
        }
    }

    pub fn uncouple(&mut self) {
        match self.kind {
            CouplingKind::Standard => {
                self.base.output_signals[COUPL_OUTPUT_REF_STATE] = -1.0;
                self.is_ref_state_command = true;
            }
            CouplingKind::Sa3 => self.is_lockkeeper_working = true,
        }
    }

    /// Стан розчепного важеля: `< 0` — розчепити, `> 0` — зчепити
    pub fn set_coupling_operating_state(&mut self, state: f64) {
        match self.kind {
            CouplingKind::Standard => {
                if state < -Physics::ZERO {
                    self.uncouple();
                } else if state > Physics::ZERO {
                    self.couple();
                }
            }
            CouplingKind::Sa3 => {
                self.base.output_signals[COUPL_OUTPUT_REF_STATE] = state.min(0.0);
                if state == -1.0 {
                    self.is_lockkeeper_working = true;
                }
            }
        }
    }

    pub fn is_coupled(&self) -> bool {
        self.base.is_linked && self.base.input_signals[COUPL_INPUT_IS_CONNECTED] == 1.0
    }

    pub fn set_coord(&mut self, value: f64) {
        self.base.output_signals[COUPL_OUTPUT_COORD] = value;
    }

    pub fn set_velocity(&mut self, value: f64) {
        self.base.output_signals[COUPL_OUTPUT_VELOCITY] = value;
    }

    /// Сила в зчепі, Н (0, якщо зчіп не підключений до з'єднання)
    pub fn current_force(&self) -> f64 {
        self.linked_input(COUPL_INPUT_FORCE)
    }

    pub fn current_delta(&self) -> f64 {
        self.linked_input(COUPL_INPUT_DELTA)
    }

    pub fn current_shift(&self) -> f64 {
        self.linked_input(COUPL_INPUT_SHIFT)
    }

    fn linked_input(&self, idx: usize) -> f64 {
        if self.base.is_linked { self.base.input_signals[idx] } else { 0.0 }
    }
}

impl Device for Coupling {
    fn base(&self) -> &DeviceBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut DeviceBase {
        &mut self.base
    }
    fn ode_system(&mut self, _y: &[f64], _dydt: &mut [f64], _t: f64) {}

    /// Команда живе один крок: після нього `REF_STATE` скидається в 0.
    /// У C++ це перша дія `Coupling::step`; тут — `step_discrete`, що в
    /// `Device::step` іде перед інтегруванням, тож порядок той самий.
    fn step_discrete(&mut self, _t: f64, _dt: f64) {
        if self.kind != CouplingKind::Standard {
            return;
        }
        if self.is_ref_state_command {
            self.is_ref_state_command = false;
        } else {
            self.base.output_signals[COUPL_OUTPUT_REF_STATE] = 0.0;
        }
    }

    /// SA-3 перевизначає `step` повністю й не викликає `Device::step`
    fn step(&mut self, t: f64, dt: f64) {
        match self.kind {
            CouplingKind::Standard => {
                // Те саме, що й типовий `Device::step`
                self.step_discrete(t, dt);
            }
            CouplingKind::Sa3 => {
                if self.is_lockkeeper_working {
                    if !self.base.is_linked || self.base.input_signals[COUPL_INPUT_DELTA] > Physics::ZERO {
                        self.base.output_signals[COUPL_OUTPUT_REF_STATE] = 0.0;
                        self.is_lockkeeper_working = false;
                    } else {
                        self.base.output_signals[COUPL_OUTPUT_REF_STATE] = -1.0;
                    }
                }
            }
        }
    }

    fn load_config(&mut self, cfg: &dyn ConfigReader) {
        if let Some(name) = cfg.get_string("Device", "Name") {
            self.base.name = name;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn linked(kind: CouplingKind) -> Coupling {
        let mut c = Coupling::new(kind);
        c.link();
        c
    }

    #[test]
    fn standard_command_lasts_one_step() {
        let mut c = linked(CouplingKind::Standard);
        c.couple();
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 1.0);
        c.step(0.0, 0.01); // команду бачить з'єднання між кроками
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 1.0);
        c.step(0.01, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);

        c.uncouple();
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), -1.0);
    }

    #[test]
    fn standard_operating_state_dead_zone() {
        let mut c = linked(CouplingKind::Standard);
        c.set_coupling_operating_state(1e-12);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
        c.set_coupling_operating_state(0.5);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 1.0);
        c.set_coupling_operating_state(-0.5);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), -1.0);
    }

    #[test]
    fn force_is_zero_without_link() {
        let mut c = Coupling::sa3();
        c.base_mut().input_signals[COUPL_INPUT_FORCE] = 5000.0;
        c.base_mut().input_signals[COUPL_INPUT_IS_CONNECTED] = 1.0;
        assert_eq!(c.current_force(), 0.0);
        assert!(!c.is_coupled());
        c.link();
        assert_eq!(c.current_force(), 5000.0);
        assert!(c.is_coupled());
    }

    #[test]
    fn sa3_lockkeeper_holds_uncoupled_until_gap_opens() {
        let mut c = linked(CouplingKind::Sa3);
        assert_eq!(c.name(), "SA3");
        // повний хід важеля на розчеплення вмикає замок-тримач
        c.set_coupling_operating_state(-1.0);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), -1.0);
        // важіль відпущено: команда не знімається, поки зчепи не розійшлися
        c.set_coupling_operating_state(0.3);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
        c.step(0.0, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), -1.0);
        c.step(0.01, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), -1.0);
        // зазор відкрився: замок відпускає
        c.base_mut().input_signals[COUPL_INPUT_DELTA] = 0.05;
        c.step(0.02, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
        c.step(0.03, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
    }

    #[test]
    fn sa3_lockkeeper_releases_when_unlinked() {
        let mut c = linked(CouplingKind::Sa3);
        c.uncouple();
        c.unlink();
        c.step(0.0, 0.01);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
    }

    #[test]
    fn sa3_never_commands_coupling() {
        let mut c = linked(CouplingKind::Sa3);
        c.set_coupling_operating_state(1.0);
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0, "СА-3 зчіплюється сама");
        c.couple();
        assert_eq!(c.output_signal(COUPL_OUTPUT_REF_STATE), 0.0);
    }

    #[test]
    fn registry_gives_typed_access() {
        use crate::device_registry::DeviceRegistry;
        let mut devs = DeviceRegistry::new();
        let id = devs.insert(Box::new(Coupling::sa3()));
        devs.get_as_mut::<Coupling>(id).unwrap().set_coord(12.5);
        assert_eq!(devs.get(id).unwrap().output_signal(COUPL_OUTPUT_COORD), 12.5);
        assert_eq!(devs.get_as::<Coupling>(id).unwrap().kind(), CouplingKind::Sa3);
        assert!(devs.get_as::<crate::reservoir::Reservoir>(id).is_none(), "інший тип");
    }
}
