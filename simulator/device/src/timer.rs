//! Таймер для періодичних дій синхронно з розв'язанням ОДУ.
//! Порт simulator/device timer.h/.cpp (c) maisvendoo, 09/05/2019.
//!
//! Замість Qt-сигналу `process()` метод `step` повертає `true`,
//! і власник сам викликає потрібну дію.

#[derive(Debug, Clone)]
pub struct Timer {
    /// Лічильник часу
    tau: f64,
    timeout: f64,
    /// Спрацювати одразу на першому кроці після старту
    first_process: bool,
    fprocess_prev: bool,
    is_started: bool,
}

impl Default for Timer {
    fn default() -> Self {
        Self::new(0.1, true)
    }
}

impl Timer {
    pub fn new(timeout: f64, first_process: bool) -> Self {
        Self {
            tau: 0.0,
            timeout,
            first_process,
            fprocess_prev: first_process,
            is_started: false,
        }
    }

    /// Крок. `true` — таймер спрацював (аналог сигналу `process()`).
    pub fn step(&mut self, _t: f64, dt: f64) -> bool {
        if !self.is_started {
            return false;
        }
        if self.first_process || self.tau >= self.timeout {
            self.tau = 0.0;
            self.first_process = false;
            return true;
        }
        self.tau += dt;
        false
    }

    /// Запустити (якщо вже запущений — нічого не робить)
    pub fn start(&mut self) {
        if self.is_started {
            return;
        }
        self.is_started = true;
        self.reset();
    }

    pub fn stop(&mut self) {
        self.is_started = false;
        self.reset();
    }

    pub fn reset(&mut self) {
        self.first_process = self.fprocess_prev;
        self.tau = 0.0;
    }

    pub fn is_started(&self) -> bool {
        self.is_started
    }

    pub fn set_timeout(&mut self, timeout: f64) {
        self.timeout = timeout;
    }

    /// Час від останнього спрацювання
    pub fn time(&self) -> f64 {
        self.tau
    }

    /// Час до спрацювання (`getTimeout` у C++)
    pub fn time_left(&self) -> f64 {
        self.timeout - self.tau
    }

    pub fn set_first_process(&mut self, first_process: bool) {
        self.first_process = first_process;
        self.fprocess_prev = first_process;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fires(t: &mut Timer, steps: usize, dt: f64) -> Vec<usize> {
        (0..steps).filter(|_| t.step(0.0, dt)).collect::<Vec<_>>()
            .into_iter().collect()
    }

    #[test]
    fn first_process_fires_immediately() {
        let mut t = Timer::new(0.3, true);
        t.start();
        let mut hits = Vec::new();
        for i in 0..100 {
            if t.step(0.0, 0.01) {
                hits.push(i);
            }
        }
        assert_eq!(hits.len(), 4);
        assert_eq!(hits[0], 0);
    }

    #[test]
    fn without_first_process() {
        let mut t = Timer::new(0.3, false);
        t.start();
        assert_eq!(fires(&mut t, 100, 0.01).len(), 3);
    }

    #[test]
    fn not_started_never_fires() {
        let mut t = Timer::new(0.1, true);
        assert!(fires(&mut t, 100, 0.01).is_empty());
    }
}
