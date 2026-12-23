use std::path::{Path, PathBuf};

use cfg_reader::{ConfigLoader, ConfigReader};
use cfg_xml::XmlConfig;
use device::ConfigDirs;
use freightcar::{FreightCar, FreightCarEnv, ModuleFactories};
use topology::Trajectory;
use train::{JointFactories, SolverConfig};

use super::*;

const TRAIN: &str = r#"<Config>
  <Vehicle><ModuleConfig>freight</ModuleConfig><Module>freightcar</Module><Count>2</Count></Vehicle>
</Config>"#;

const FREIGHT: &str = r#"<Config><Vehicle>
  <EmptyMass>22000</EmptyMass><PayloadMass>68000</PayloadMass><Length>14.0</Length>
  <NumAxis>4</NumAxis><WheelDiameter>0.95</WheelDiameter><WheelInertia>100</WheelInertia>
</Vehicle></Config>"#;

fn xml(name: &str) -> Option<&'static str> {
    Some(match name {
        "test-train.xml" => TRAIN,
        "freight.xml" => FREIGHT,
        "pneumo-hose-BP.xml" => "<Config><Device><RootPosition>0.0 6.5 0.9</RootPosition></Device></Config>",
        "joint-SA3-SA3.xml" => "<Config><Joint><ModuleName>joint-coupling-sa3</ModuleName><initConnectionState>1</initConnectionState></Joint></Config>",
        "joint-BPepb-BPepb.xml" => "<Config><Joint><ModuleName>joint-pneumo-hose-epb</ModuleName><initConnectionState>1</initConnectionState></Joint></Config>",
        _ => return None,
    })
}

fn loader() -> Rc<dyn ConfigLoader> {
    Rc::new(|p: &Path| -> Option<Box<dyn ConfigReader>> {
        let text = xml(p.file_name()?.to_str()?)?;
        Some(Box::new(XmlConfig::parse(text).ok()?))
    })
}

fn env() -> Rc<TrainEnv> {
    Rc::new(TrainEnv {
        trains_dir: PathBuf::from("/t"),
        solver_factory: Rc::new(euler::create),
        solver_config: SolverConfig::default(),
        dirs: ConfigDirs { vehicles: PathBuf::from("/v"), devices: PathBuf::from("/d") },
        loader: loader(),
        joints: JointFactories::default(),
    })
}

fn factories(env: &Rc<TrainEnv>) -> VehicleFactories {
    let (dirs, loader) = (env.dirs.clone(), env.loader.clone());
    let mut f = VehicleFactories::new();
    f.register("freightcar", move || {
        Box::new(FreightCar::new(FreightCarEnv { dirs: dirs.clone(), loader: loader.clone(), modules: ModuleFactories::default() }))
    });
    f
}

/// Пряма колія "T" завдовжки `len` метрів (по осі Y)
fn model(len: f64) -> Model {
    let mut topo = Topology::new();
    topo.add_trajectory(Trajectory::parse("T", &format!("0 0 0 0\n0 {len} 0 {len}\n"), true).unwrap());
    let env = env();
    let f = factories(&env);
    Model::new(env, topo, f)
}

fn init(coord: f64, velocity: f64, direction: i32) -> TrainInitData {
    TrainInitData {
        route_dir_name: "r".into(),
        train_config: "test-train".into(),
        trajectory_name: "T".into(),
        direction,
        init_coord: coord,
        init_velocity: velocity,
        coeff_to_wheel_rail_friction: 1.0,
    }
}

#[test]
fn init_data_defaults_and_config() {
    let d = TrainInitData::default();
    assert_eq!((d.direction, d.init_coord, d.coeff_to_wheel_rail_friction), (1, 780.0, 1.0));
    let cfg = XmlConfig::parse(
        "<Config><InitData><RouteDirectory>x</RouteDirectory><Direction>-1</Direction><InitCoord>12,5</InitCoord></InitData></Config>",
    )
    .unwrap();
    let d = TrainInitData::from_config(&cfg);
    assert_eq!(d.route_dir_name, "x");
    assert_eq!(d.direction, -1);
    assert_eq!(d.init_coord, 12.5);
    assert_eq!(d.train_config, "vl60pk-1543");
}

#[test]
fn add_train_places_vehicles_on_topology() {
    let mut m = model(500.0);
    assert_eq!(m.add_train(&init(100.0, 0.0, 1)), Some(0));
    let t = &m.trains[0];
    assert_eq!(t.vehicles_number(), 2);
    assert_eq!(t.vehicles()[0].base().model_idx, 0);
    assert_eq!(t.vehicles()[1].base().model_idx, 1);
    assert_eq!(t.vehicles()[1].base().train_idx, 0);
    let topo = m.topology.borrow();
    assert_eq!(topo.controllers_number(), 2);
    // голова: центр першого вагона на 100 - 7
    let c0 = topo.controller(0).unwrap().traj_coord();
    let c1 = topo.controller(1).unwrap().traj_coord();
    assert!((c0 - 93.0).abs() < 1e-6 && (c1 - 79.0).abs() < 1e-6, "{c0} {c1}");
}

#[test]
fn second_train_gets_next_indices_and_busy_place_is_refused() {
    let mut m = model(500.0);
    assert_eq!(m.add_train(&init(100.0, 0.0, 1)), Some(0));
    m.topology.borrow_mut().step_vehicles();
    assert_eq!(m.add_train(&init(300.0, 0.0, 1)), Some(1));
    assert_eq!(m.trains[1].vehicles()[0].base().model_idx, 2);
    assert_eq!(m.trains[1].vehicles()[0].base().train_idx, 1);
    m.topology.borrow_mut().step_vehicles();
    // місце зайняте першим складом
    assert_eq!(m.add_train(&init(100.0, 0.0, 1)), None);
    assert_eq!(m.trains.len(), 2);
    assert_eq!(m.topology.borrow().controllers_number(), 4);
}

#[test]
fn unknown_trajectory_or_config_fails() {
    let mut m = model(500.0);
    let mut d = init(100.0, 0.0, 1);
    d.trajectory_name = "nope".into();
    assert_eq!(m.add_train(&d), None);
    let mut d = init(100.0, 0.0, 1);
    d.train_config = "nope".into();
    assert_eq!(m.add_train(&d), None);
    assert!(m.trains.is_empty());
}

#[test]
fn step_moves_train_along_track() {
    let mut m = model(2000.0);
    m.add_train(&init(100.0, 36.0, 1)).unwrap();
    for _ in 0..200 {
        m.step();
    }
    assert!((m.time.simulation_seconds - 3.0).abs() < 1e-9);
    let c0 = m.topology.borrow().controller(0).unwrap().traj_coord();
    // 10 м/с · 3 с ≈ 30 м (трохи менше через опір)
    assert!(c0 > 93.0 + 25.0 && c0 < 93.0 + 31.0, "c0 = {c0}");
}

#[test]
fn train_stops_at_dead_end() {
    let mut m = model(150.0);
    m.add_train(&init(100.0, 36.0, 1)).unwrap();
    for _ in 0..(20.0 / 0.015) as usize {
        m.step();
    }
    let v = m.trains[0].velocity();
    let c0 = m.topology.borrow().controller(0).unwrap().traj_coord();
    assert!(v.abs() < 0.5, "v = {v}");
    assert!(c0 <= 150.0 + 1.0, "c0 = {c0}");
}

#[test]
fn approaching_trains_are_coupled() {
    let mut m = model(1000.0);
    m.add_train(&init(300.0, 0.0, 1)).unwrap(); // попереду, стоїть
    m.topology.borrow_mut().step_vehicles();
    m.add_train(&init(200.0, 18.0, 1)).unwrap(); // позаду, їде 5 м/с
    assert_eq!(m.trains.len(), 2);
    for _ in 0..(30.0 / 0.015) as usize {
        m.step();
        if m.trains.len() == 1 {
            break;
        }
    }
    assert_eq!(m.trains.len(), 1, "склади мають зчепитися");
    let t = &m.trains[0];
    assert_eq!(t.vehicles_number(), 4);
    let mut idx: Vec<usize> = t.vehicles().iter().map(|v| v.base().model_idx).collect();
    idx.sort_unstable();
    assert_eq!(idx, [0, 1, 2, 3]);
    assert!(t.vehicles().iter().all(|v| v.base().train_idx == 0));
    let topo = m.topology.borrow();
    assert!((0..4).all(|i| topo.controller(i).is_some()));
    // передній склад (вагони 0,1) — попереду заднього (2,3) за координатою
    assert!(topo.controller(0).unwrap().traj_coord() > topo.controller(3).unwrap().traj_coord());
}

#[test]
fn far_apart_trains_are_not_coupled() {
    let mut m = model(1000.0);
    m.add_train(&init(300.0, 0.0, 1)).unwrap();
    m.topology.borrow_mut().step_vehicles();
    m.add_train(&init(100.0, 0.0, 1)).unwrap();
    for _ in 0..50 {
        m.step();
    }
    assert_eq!(m.trains.len(), 2);
}

#[test]
fn stretched_train_is_uncoupled() {
    let mut m = model(1000.0);
    m.add_train(&init(300.0, 0.0, 1)).unwrap();
    // розвести другий вагон на 20 м назад (координата в векторі стану)
    let idx = m.trains[0].vehicles()[1].base().state_idx;
    m.trains[0].state_vector_mut()[idx] -= 20.0;
    m.step();
    assert_eq!(m.trains.len(), 2);
    assert_eq!(m.trains[0].vehicles_number(), 1);
    assert_eq!(m.trains[1].vehicles_number(), 1);
    assert_eq!(m.trains[1].vehicles()[0].base().model_idx, 1);
    assert_eq!(m.trains[1].vehicles()[0].base().train_idx, 1);
    assert!(m.trains[1].path_hook.is_some());
    // обидва кроки далі працюють
    for _ in 0..20 {
        m.step();
    }
    assert_eq!(m.trains.len(), 2);
}
