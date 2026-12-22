//! Час симуляції. Скорочений порт datetime.h: поки що лише час від старту.
//! Календарні дата/час сервера (`server_date_t`, `server_time_t`)
//! додамо, коли дійдемо до розкладу та моделі.

/// `simulator_time_t`
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SimulatorTime {
    /// Час від початку симуляції, с
    pub simulation_seconds: f64,
}

impl SimulatorTime {
    pub fn new(simulation_seconds: f64) -> Self {
        Self { simulation_seconds }
    }

    /// `addTime`
    pub fn add_time(&mut self, add_sec: f64) {
        self.simulation_seconds += add_sec;
    }
}
