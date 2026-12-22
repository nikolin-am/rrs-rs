//! Кран машиніста усл. № 394.
//!
//! У C++ коді RRS його немає. Пневматично він такий самий, як 395: той самий
//! зрівнювальний поршень, стабілізатор, редуктор і ті самі сім положень
//! (I, II, III, IV, Va, V, VI). Від 395 він відрізняється лише відсутністю
//! контролера ЕПТ. Тому 394 — це спільна модель `BrakeCraneKrm` з
//! `CraneModel::K394`, а коефіцієнти задаються окремим конфігом `krm394.xml`.
//!
//! До речі, вантажний ВЛ60к у RRS уже фактично їздить з "394": модуль у
//! нього krm395, але ЕПТ не підключений (сигнали ЕПТ примусово 0).

use device::brake_crane::BrakeCrane;
use crate::krm395::{BrakeCraneKrm, CraneModel};

/// Новий кран 394
pub fn new() -> BrakeCraneKrm {
    BrakeCraneKrm::new(CraneModel::K394)
}

/// Аналог GET_MODULE для 394
pub fn create() -> Box<dyn BrakeCrane> {
    Box::new(new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::brake_crane::BrakeCrane;
    use device::device::Device;
    use crate::krm395::Position;

    /// Прогін крана на умовній ГМ (0.1 м³) від ГР 0.9 МПа.
    /// Повертає (ЗР, ГМ) після зарядки в II, 3 с у V і 30 с у IV.
    fn scenario(mut c: BrakeCraneKrm) -> (f64, f64) {
        let dt = 0.01;
        let mut p_bp = 0.0;
        c.crane_mut().v_er = 0.02;
        c.set_charge_pressure(0.5);
        c.set_fl_pressure(0.9);

        let mut run = |c: &mut BrakeCraneKrm, seconds: f64| {
            for i in 0..(seconds / dt).round() as usize {
                c.set_bp_pressure(p_bp);
                c.step(i as f64 * dt, dt);
                p_bp += c.bp_flow() / 0.1 * dt;
            }
        };

        run(&mut c, 300.0);
        c.set_handle_position(Position::V.index());
        run(&mut c, 3.0);
        c.set_handle_position(Position::IV.index());
        run(&mut c, 30.0);

        (c.er_pressure(), p_bp)
    }

    #[test]
    fn pneumatics_same_as_395() {
        let k394 = scenario(new());
        let k395 = scenario(BrakeCraneKrm::new(CraneModel::K395));
        println!("394: ЗР = {:.4}, ГМ = {:.4}", k394.0, k394.1);
        println!("395: ЗР = {:.4}, ГМ = {:.4}", k395.0, k395.1);
        assert_eq!(k394, k395);
    }

    #[test]
    fn model_differences() {
        let k394 = new();
        assert_eq!(k394.model(), CraneModel::K394);
        assert!(!k394.model().has_ept_controller());
        assert_eq!(k394.model().config_name(), "krm394");
        assert!(CraneModel::K395.has_ept_controller());
    }

    #[test]
    fn has_all_seven_positions() {
        let mut c = create();
        for p in Position::ALL {
            c.set_handle_position(p.index());
            assert_eq!(c.position_name(), p.name());
        }
    }
}
