//! Зовнішні сигнали керування та зворотного зв'язку.
//! Порт external-signal.h, control-signals.h, feedback-signals.h.

/// Аналоговий сигнал (`signal_t`)
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Signal {
    pub cur_value: f32,
    pub prev_value: f32,
    pub is_active: bool,
}

impl Signal {
    pub fn set_value(&mut self, value: f32) {
        self.prev_value = self.cur_value;
        self.cur_value = value;
    }

    /// Чи змінилося значення більше ніж на 0.01.
    ///
    /// У C++ `isChanged()` повертає `abs(prev - cur) < eps`, тобто навпаки
    /// («не змінилося»), і `abs` там без `std::` у заголовку без `<cmath>`.
    /// Метод у RRS ніде не викликається, тож тут — виправлена семантика.
    pub fn is_changed(&self) -> bool {
        (self.prev_value - self.cur_value).abs() >= 0.01
    }
}

pub const MAX_CONTROL_SIGNALS: usize = 1000;
pub const MAX_FEEDBACK_SIGNALS: usize = 1000;

// Індекси сигналів керування
pub const CS_READY: usize = 0;
pub const CS_RBS: usize = 1;
pub const CS_BRAKE_CRANE: usize = 2;
pub const CS_LOCO_CRANE: usize = 3;
pub const CS_RELEASE_VALVE: usize = 4;

/// `control_signals_t`
#[derive(Debug, Clone)]
pub struct ControlSignals {
    pub analog_signal: Vec<Signal>,
}

impl Default for ControlSignals {
    fn default() -> Self {
        Self {
            analog_signal: vec![Signal::default(); MAX_CONTROL_SIGNALS],
        }
    }
}

/// `feedback_signals_t`
#[derive(Debug, Clone)]
pub struct FeedbackSignals {
    pub analog_signal: Vec<Signal>,
}

impl Default for FeedbackSignals {
    fn default() -> Self {
        Self {
            analog_signal: vec![Signal::default(); MAX_FEEDBACK_SIGNALS],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signal_change() {
        let mut s = Signal::default();
        s.set_value(0.5);
        assert!(s.is_changed());
        s.set_value(0.505);
        assert!(!s.is_changed());
    }
}
