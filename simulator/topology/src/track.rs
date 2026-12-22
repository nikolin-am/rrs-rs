//! `track_t`: прямолінійний відрізок траєкторії

use physics::Vec3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Track {
    pub begin_point: Vec3,
    pub end_point: Vec3,
    /// Одиничний вектор уздовж треку
    pub orth: Vec3,
    /// Траверса — перпендикуляр у плані
    pub trav: Vec3,
    /// Перпендикуляр у вертикальній площині
    pub up: Vec3,
    pub len: f64,
    /// Ухил, ‰
    pub inclination: f64,
    pub curvature: f64,
    /// Координата на траєкторії, що відповідає початку треку
    pub traj_coord: f64,
    /// Залізничний пікетаж на початку / в кінці треку
    pub railway_coord0: f64,
    pub railway_coord1: f64,
}

impl Default for Track {
    fn default() -> Self {
        Self {
            begin_point: Vec3::ZERO,
            end_point: Vec3::ZERO,
            orth: Vec3::ZERO,
            trav: Vec3::ZERO,
            up: Vec3::ZERO,
            len: 0.0,
            inclination: 0.0,
            curvature: 0.0,
            traj_coord: 0.0,
            railway_coord0: 0.0,
            railway_coord1: 0.0,
        }
    }
}

impl Track {
    pub fn new(p0: Vec3, p1: Vec3) -> Self {
        let mut t = Self { begin_point: p0, end_point: p1, ..Self::default() };
        t.calc_parameters();
        t
    }

    fn calc_parameters(&mut self) {
        let t = self.end_point - self.begin_point;
        self.len = t.length();
        self.orth = t.normalize();
        self.inclination = self.orth.z * 1000.0;
        self.trav = Vec3::new(t.y, -t.x, 0.0).normalize();
        self.up = self.trav.cross(t).normalize();
    }
}
