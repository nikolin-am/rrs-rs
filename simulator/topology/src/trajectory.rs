//! Траєкторія (`trajectory.h`): ламана з треків, занятість рухомим складом.
//! Модулі колійного обладнання (`TrajectoryDevice`), ДЦ-маршрути й
//! серіалізація не портовані (див. підзадачу 6.6).

use std::collections::BTreeMap;
use std::path::Path;

use physics::Vec3;

use crate::track::Track;
use crate::types::{Dir, SwitchId};

#[derive(Debug)]
pub enum TrajectoryError {
    Io(String),
    NoTracks(String),
    Parse(String),
}

/// Зміна стану занятості, замість сигналу `sigTrajChangeState`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BusyChange {
    /// Індекс вагона, що зайняв / останнім звільнив траєкторію
    pub vehicle_idx: usize,
    pub is_busy: bool,
}

#[derive(Debug, Clone, Default)]
pub struct Trajectory {
    name: String,
    len: f64,
    tracks: Vec<Track>,
    pub fwd_switch: Option<SwitchId>,
    pub bwd_switch: Option<SwitchId>,
    /// модельний індекс вагона → інтервал координат
    vehicles_coords: BTreeMap<usize, [f64; 2]>,
    is_busy: bool,
    prev_is_busy: bool,
    in_route: bool,
    last_busy_index: usize,
}

impl Trajectory {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn length(&self) -> f64 {
        self.len
    }

    pub fn tracks(&self) -> &[Track] {
        &self.tracks
    }

    pub fn first_track(&self) -> &Track {
        &self.tracks[0]
    }

    pub fn last_track(&self) -> &Track {
        &self.tracks[self.tracks.len() - 1]
    }

    /// Розібрати вміст `.traj`: рядки `x y z railway_coord`
    pub fn parse(name: &str, text: &str, solve_errors: bool) -> Result<Self, TrajectoryError> {
        let lines: Vec<&str> = text.lines().filter(|l| !l.is_empty() && *l != "\r").collect();
        if lines.len() < 2 {
            journal::error(&format!("TOPOLOGY WARNING: No tracks in trajectory {name}"));
            if solve_errors {
                return Err(TrajectoryError::NoTracks(name.to_owned()));
            }
        }
        let point = |line: &str| -> Result<(Vec3, f64), TrajectoryError> {
            let v: Vec<f64> = line
                .split_whitespace()
                .take(4)
                .map(|s| s.parse::<f64>().map_err(|_| TrajectoryError::Parse(format!("{name}: '{line}'"))))
                .collect::<Result<_, _>>()?;
            if v.len() < 4 {
                return Err(TrajectoryError::Parse(format!("{name}: '{line}'")));
            }
            Ok((Vec3::new(v[0], v[1], v[2]), v[3]))
        };

        let mut traj = Trajectory { name: name.to_owned(), ..Default::default() };
        let Some(first) = lines.first() else {
            return Ok(traj);
        };
        let (mut p0, mut rc0) = point(first)?;
        for (i, line) in lines.iter().enumerate().skip(1) {
            let (p1, rc1) = point(line)?;
            if solve_errors && (p1 - p0).length() <= 0.01 {
                journal::error(&format!("TOPOLOGY WARNING: Points {:4} and {i:4} match in trajectory {name}", i - 1));
                p0 = p1;
                rc0 = rc1;
                continue;
            }
            let mut track = Track::new(p0, p1);
            track.railway_coord0 = rc0;
            track.railway_coord1 = rc1;
            track.traj_coord = traj.len;
            traj.len += track.len;
            traj.tracks.push(track);
            p0 = p1;
            rc0 = rc1;
        }
        Ok(traj)
    }

    /// `load`: `<route_dir>/topology/trajectories/<name>.traj`
    pub fn load(route_dir: &Path, name: &str, solve_errors: bool) -> Result<Self, TrajectoryError> {
        let path = route_dir.join("topology").join("trajectories").join(format!("{name}.traj"));
        let text = std::fs::read_to_string(&path).map_err(|e| {
            journal::error(&format!("File {} not found", path.display()));
            TrajectoryError::Io(e.to_string())
        })?;
        Self::parse(name, &text, solve_errors)
    }

    //--------------------------------------------------------------------------
    // Занятість
    //--------------------------------------------------------------------------

    /// `setBusy`: інтервал, зайнятий вагоном `idx` (порожній/зовнішній — прибирає)
    pub fn set_busy(&mut self, idx: usize, coord_begin: f64, coord_end: f64) {
        if coord_begin < self.len && coord_end > 0.0 && coord_begin < coord_end {
            self.vehicles_coords.insert(idx, [coord_begin, coord_end]);
        } else {
            self.vehicles_coords.remove(&idx);
        }
    }

    pub fn clear_busy(&mut self) {
        self.vehicles_coords.clear();
    }

    pub fn set_busy_state(&mut self, busy: bool) {
        self.is_busy = busy;
    }

    pub fn is_busy(&self) -> bool {
        self.is_busy
    }

    /// Чи є вагони в інтервалі координат
    pub fn is_busy_in(&self, coord_begin: f64, coord_end: f64) -> bool {
        self.vehicles_coords.values().any(|c| c[1] >= coord_begin && c[0] <= coord_end)
    }

    pub fn vehicles_coords(&self) -> &BTreeMap<usize, [f64; 2]> {
        &self.vehicles_coords
    }

    /// Інтервал, зайнятий складом; для порожньої траєкторії `(len, 0)`
    pub fn busy_coords(&self) -> (f64, f64) {
        let (mut begin, mut end) = (self.len, 0.0_f64);
        if self.is_busy {
            for c in self.vehicles_coords.values() {
                begin = begin.min(c[0]);
                end = end.max(c[1]);
            }
        }
        (begin, end)
    }

    pub fn set_in_route(&mut self, in_route: bool) {
        self.in_route = in_route;
    }

    pub fn is_in_route(&self) -> bool {
        self.in_route
    }

    /// Вагон найближчий у напрямку `direction` усередині цієї траєкторії
    /// (без переходу на сусідні: його робить `Topology::busy_vehicle`).
    /// Повертає `(індекс, відстань)`.
    pub(crate) fn nearest_inside(&self, coord: f64, search_distance: f64, direction: Dir) -> Option<(usize, f64)> {
        if !self.is_busy {
            return None;
        }
        let mut best: Option<(usize, f64)> = None;
        for (&idx, c) in &self.vehicles_coords {
            let (hit, d) = match direction {
                Dir::Bwd => (c[1] >= coord - search_distance && c[1] <= coord, coord - c[1]),
                Dir::Fwd => (c[0] >= coord && c[0] <= coord + search_distance, c[0] - coord),
            };
            if hit && best.is_none_or(|(_, m)| d < m) && d < search_distance {
                best = Some((idx, d));
            }
        }
        best
    }

    /// `step` (занятість): оновити прапорець за складом і повернути зміну стану.
    /// Зайнята траєкторія виключається з маршруту ДЦ.
    pub fn step(&mut self) -> Option<BusyChange> {
        if self.is_busy == self.vehicles_coords.is_empty() {
            self.prev_is_busy = self.is_busy;
            self.is_busy = !self.vehicles_coords.is_empty();
            if self.is_busy {
                self.in_route = false;
                self.last_busy_index = self.vehicles_coords.keys().next().copied().unwrap_or(0);
            }
        }
        if self.is_busy != self.prev_is_busy {
            self.prev_is_busy = self.is_busy;
            let vehicle_idx = if self.is_busy {
                self.vehicles_coords.keys().next().copied().unwrap_or(0)
            } else {
                self.last_busy_index
            };
            return Some(BusyChange { vehicle_idx, is_busy: self.is_busy });
        }
        None
    }
}
