//! Стрілка (`switch.h`). Тут лише те, що потрібно руху складу: підключення
//! траєкторій, орієнтації та вибір наступної траєкторії за станом.
//! Конфігурація, керування станом і блокування — окрема підзадача.

use crate::types::{Dir, SwitchState, SwitchWay, TrajId};

#[derive(Debug, Clone)]
pub struct Switch {
    pub name: String,
    /// Траєкторії, підключені до стрілки, за `SwitchWay`
    pub trajectories: [Option<TrajId>; 4],
    /// Орієнтація підключення кожної траєкторії (`Fwd` — збігається зі стрілкою)
    pub orientations: [Dir; 4],
    pub state_fwd: SwitchState,
    pub state_bwd: SwitchState,
    pub ref_state_fwd: SwitchState,
    pub ref_state_bwd: SwitchState,
}

/// Стрілка блокується в бік траєкторії, зайнятої ближче за цю відстань, м
pub const LOCK_BY_BUSY_DISTANCE: f64 = 40.0;

impl Switch {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_owned(),
            trajectories: [None; 4],
            orientations: [Dir::Fwd; 4],
            state_fwd: SwitchState::NoPossibleDirection,
            state_bwd: SwitchState::NoPossibleDirection,
            ref_state_fwd: SwitchState::NoPossibleDirection,
            ref_state_bwd: SwitchState::NoPossibleDirection,
        }
    }

    /// Підключити траєкторію до гілки стрілки
    pub fn connect(&mut self, way: SwitchWay, traj: TrajId, orientation: Dir) {
        self.trajectories[way as usize] = Some(traj);
        self.orientations[way as usize] = orientation;
    }

    /// `getTrajOrientation`: орієнтація підключення траєкторії (`Fwd`, якщо її тут немає)
    pub fn traj_orientation(&self, traj: TrajId) -> Dir {
        SwitchWay::ALL
            .iter()
            .find(|&&w| self.trajectories[w as usize] == Some(traj))
            .map_or(Dir::Fwd, |&w| self.orientations[w as usize])
    }

    /// `getNextTraj`: наступна траєкторія в напрямку `dir`; `dir` стає напрямком
    /// руху щодо орієнтації знайденої траєкторії
    pub fn next_traj(&self, dir: &mut Dir) -> Option<TrajId> {
        let state = if *dir == Dir::Fwd { self.state_fwd } else { self.state_bwd };
        let way = match (*dir, state.sign()) {
            (Dir::Fwd, s) if s > 0 => SwitchWay::FwdPlus,
            (Dir::Fwd, s) if s < 0 => SwitchWay::FwdMinus,
            (Dir::Bwd, s) if s > 0 => SwitchWay::BwdPlus,
            (Dir::Bwd, s) if s < 0 => SwitchWay::BwdMinus,
            _ => return None,
        };
        *dir = *dir * self.orientations[way as usize];
        self.trajectories[way as usize]
    }
}

impl Switch {
    /// Стан стрілки спереду / ззаду
    pub fn state(&self, dir: Dir) -> SwitchState {
        if dir == Dir::Fwd { self.state_fwd } else { self.state_bwd }
    }

    /// `setRefStateFwd`: бажане положення спереду (застосується в `step`)
    pub fn set_ref_state_fwd(&mut self, state: SwitchState) {
        self.ref_state_fwd = state;
    }

    pub fn set_ref_state_bwd(&mut self, state: SwitchState) {
        self.ref_state_bwd = state;
    }

    pub fn has_both(&self, forward: bool) -> bool {
        let (p, m) = if forward { (SwitchWay::FwdPlus, SwitchWay::FwdMinus) } else { (SwitchWay::BwdPlus, SwitchWay::BwdMinus) };
        self.trajectories[p as usize].is_some() && self.trajectories[m as usize].is_some()
    }
}
