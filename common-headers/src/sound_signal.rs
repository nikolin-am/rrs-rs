//! Стан звуку та кодування float-сигналу керування звуком.
//! Порт common-headers/sound-signal.h.
//!
//! У float-сигналі:
//!   знак          — увімкнути (+) / вимкнути (−);
//!   ціла частина  — швидкість відтворення у відсотках, 50..200
//!                   (+300 за кожне повторне ввімкнення);
//!   дробова       — гучність у частках одиниці, 0.0..0.999.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoundState {
    /// Лічильник ввімкнень: 0 — вимкнено, 1..3 — увімкнено
    /// (зміна значення означає повторне ввімкнення)
    pub state: i8,
    /// Гучність, 0.0..1.0
    pub volume: f32,
    /// Швидкість відтворення, 0.5..2.0
    pub pitch: f32,
}

impl Default for SoundState {
    fn default() -> Self {
        Self::new(false, 0.999, 1.0)
    }
}

impl SoundState {
    pub fn new(play: bool, volume: f32, pitch: f32) -> Self {
        Self {
            state: i8::from(play),
            volume,
            pitch,
        }
    }

    /// Увімкнений звук з гучністю й швидкістю за замовчуванням
    pub fn playing(play: bool) -> Self {
        Self::new(play, 0.999, 1.0)
    }

    /// Увімкнути (зокрема повторно). Лічильник зациклений 1..3.
    pub fn play(&mut self) {
        self.state = if self.state >= 3 { 1 } else { self.state + 1 };
    }

    /// Вимкнути
    pub fn stop(&mut self) {
        self.state = 0;
    }

    /// `play(bool)` з C++
    pub fn set_play(&mut self, is_play: bool) {
        if is_play {
            self.play();
        } else {
            self.stop();
        }
    }

    /// Сигнал увімкнути/вимкнути з максимальною гучністю й звичайною швидкістю
    pub fn create_sound_signal(is_play: bool) -> f32 {
        if is_play { 100.999 } else { -100.999 }
    }

    /// Сигнал за довільним станом
    pub fn encode(state: i8, volume: f32, pitch: f32) -> f32 {
        let v = volume.clamp(0.0, 0.999);
        // Нижче 0.5 звук вимикається сигналом швидкості 49%
        let p = pitch.clamp(0.49, 2.0);
        let signal = (100.0 * p).floor() + v;

        match state {
            s if s <= 0 => -signal,
            1 => signal,
            s => signal + f32::from(s - 1) * 300.0,
        }
    }

    /// Сигнал стану цього звуку
    pub fn signal(&self) -> f32 {
        Self::encode(self.state, self.volume, self.pitch)
    }

    /// Розшифрування сигналу в стан звуку
    pub fn from_signal(signal: f32) -> Self {
        let (state, mut tmp) = if signal < 0.0 {
            (0, -signal)
        } else {
            let mut state = 1;
            let mut tmp = signal;
            while tmp >= 300.0 {
                tmp -= 300.0;
                state += 1;
            }
            (state, tmp)
        };
        let pitch_pct = tmp.floor();
        tmp -= pitch_pct;
        Self {
            state,
            volume: tmp,
            pitch: pitch_pct / 100.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn play_counter_cycles() {
        let mut s = SoundState::default();
        let states: Vec<i8> = (0..5).map(|_| { s.play(); s.state }).collect();
        assert_eq!(states, [1, 2, 3, 1, 2]);
        s.stop();
        assert_eq!(s.state, 0);
    }

    #[test]
    fn encode_decode_roundtrip() {
        for state in 0..=3 {
            let s = SoundState { state, volume: 0.5, pitch: 1.25 };
            let d = SoundState::from_signal(s.signal());
            assert_eq!(d.state, state);
            assert!((d.volume - 0.5).abs() < 1e-3);
            assert!((d.pitch - 1.25).abs() < 1e-6);
        }
    }

    #[test]
    fn simple_signals() {
        assert_eq!(SoundState::create_sound_signal(true), 100.999);
        assert_eq!(SoundState::create_sound_signal(false), -100.999);
    }
}
