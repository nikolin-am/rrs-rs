//! `topology-defines.h`

use std::ops::Mul;

/// `dir_t`: напрям руху щодо орієнтації траєкторії/стрілки
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dir {
    /// Збігається з орієнтацією
    Fwd,
    /// Протилежний орієнтації
    Bwd,
}

impl Dir {
    pub fn sign(self) -> f64 {
        match self {
            Dir::Fwd => 1.0,
            Dir::Bwd => -1.0,
        }
    }

    /// З знака (`<0` → `Bwd`)
    pub fn from_sign(s: f64) -> Self {
        if s < 0.0 { Dir::Bwd } else { Dir::Fwd }
    }

    pub fn flip(self) -> Self {
        match self {
            Dir::Fwd => Dir::Bwd,
            Dir::Bwd => Dir::Fwd,
        }
    }
}

/// Композиція орієнтацій: `Fwd·x = x`, `Bwd·Bwd = Fwd`
impl Mul for Dir {
    type Output = Dir;
    fn mul(self, rhs: Dir) -> Dir {
        if self == rhs { Dir::Fwd } else { Dir::Bwd }
    }
}

/// Індекс траєкторії в `Topology`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TrajId(pub usize);

/// Індекс стрілки в `Topology`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SwitchId(pub usize);

/// `Switch_way_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwitchWay {
    FwdPlus = 0,
    FwdMinus = 1,
    BwdPlus = 2,
    BwdMinus = 3,
}

impl SwitchWay {
    pub const ALL: [SwitchWay; 4] = [SwitchWay::FwdPlus, SwitchWay::FwdMinus, SwitchWay::BwdPlus, SwitchWay::BwdMinus];
}

/// `Switch_state_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwitchState {
    OnlyMinus = -1,
    OnlyPlus = 1,
    Minus = -2,
    Plus = 2,
    BusyMinus = -3,
    BusyPlus = 3,
    InRouteMinus = -4,
    InRoutePlus = 4,
    NoPossibleDirection = 0,
}

impl SwitchState {
    /// Знак стану: `>0` — плюсове положення, `<0` — мінусове
    pub fn sign(self) -> i8 {
        (self as i8).signum()
    }
}
