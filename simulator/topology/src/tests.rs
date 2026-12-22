use super::*;
use physics::Vec3;

fn straight(name: &str, y0: f64, y1: f64, z1: f64) -> Trajectory {
    let text = format!("0 {y0} 0 {y0}\n0 {y1} {z1} {y1}\n");
    Trajectory::parse(name, &text, true).unwrap()
}

/// A (0..100) —S— B (100..150), стрілка в плюсі, B підключена співнапрямлено
fn line_ab() -> (Topology, TrajId, TrajId, SwitchId) {
    let mut t = Topology::new();
    let a = t.add_trajectory(straight("A", 0.0, 100.0, 0.0));
    let b = t.add_trajectory(straight("B", 100.0, 150.0, 0.0));
    let mut s = Switch::new("S");
    s.connect(SwitchWay::BwdPlus, a, Dir::Fwd);
    s.connect(SwitchWay::FwdPlus, b, Dir::Fwd);
    s.state_fwd = SwitchState::Plus;
    s.state_bwd = SwitchState::Plus;
    let sid = t.add_switch(s);
    t.trajectory_mut(a).fwd_switch = Some(sid);
    t.trajectory_mut(b).bwd_switch = Some(sid);
    (t, a, b, sid)
}

fn pos(traj: TrajId, coord: f64) -> TrajPos {
    TrajPos { traj, coord, orient: Dir::Fwd, off: 0.0 }
}

#[test]
fn track_geometry() {
    let tr = Track::new(Vec3::ZERO, Vec3::new(0.0, 100.0, 1.0));
    assert!((tr.len - (100.0f64 * 100.0 + 1.0).sqrt()).abs() < 1e-9);
    assert!((tr.inclination - 1000.0 / tr.len).abs() < 1e-9);
    assert!((tr.trav.x - 1.0).abs() < 1e-9 && tr.trav.y.abs() < 1e-9);
    assert!(tr.up.z > 0.99);
    assert!((tr.orth.length() - 1.0).abs() < 1e-12);
}

#[test]
fn parse_trajectory() {
    let t = Trajectory::parse("T", "0 0 0 10.0\n0 50 0 10.05\n\n0 80 0 10.08\n", true).unwrap();
    assert_eq!(t.tracks().len(), 2);
    assert!((t.length() - 80.0).abs() < 1e-9);
    assert!((t.tracks()[1].traj_coord - 50.0).abs() < 1e-9);
    assert_eq!(t.tracks()[1].railway_coord0, 10.05);
    assert_eq!(t.name(), "T");
}

#[test]
fn parse_skips_duplicate_points_and_rejects_empty() {
    let t = Trajectory::parse("T", "0 0 0 0\n0 0 0 0\n0 10 0 1\n", true).unwrap();
    assert_eq!(t.tracks().len(), 1);
    assert!((t.length() - 10.0).abs() < 1e-9);
    assert!(matches!(Trajectory::parse("T", "0 0 0 0\n", true), Err(TrajectoryError::NoTracks(_))));
    assert!(matches!(Trajectory::parse("T", "0 0 x 0\n0 1 0 0\n", true), Err(TrajectoryError::Parse(_))));
}

#[test]
fn load_from_route_dir() {
    let dir = std::env::temp_dir().join(format!("rrs-topo-{}", std::process::id()));
    let tdir = dir.join("topology").join("trajectories");
    std::fs::create_dir_all(&tdir).unwrap();
    std::fs::write(tdir.join("main.traj"), "0 0 0 0\n0 25 0 0.025\n").unwrap();
    let mut topo = Topology::new();
    let id = topo.load_trajectory(&dir, "main", true).unwrap();
    assert_eq!(topo.trajectory_by_name("main"), Some(id));
    assert!((topo.trajectory(id).length() - 25.0).abs() < 1e-9);
    assert!(topo.load_trajectory(&dir, "nope", true).is_err());
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn position_on_straight_track() {
    let (topo, a, _, _) = line_ab();
    let p = topo.position(a, 40.0, Dir::Fwd);
    assert!((p.position.y - 40.0).abs() < 1e-9);
    assert!((p.orth.y - 1.0).abs() < 1e-9 && (p.right.x - 1.0).abs() < 1e-9 && (p.up.z - 1.0).abs() < 1e-9);
    assert_eq!(p.curvature, 0.0);
    assert!((p.railway_coord - 40.0).abs() < 1e-9);
    // вагон повернутий проти траєкторії: орт і траверса міняють знак
    let q = topo.position(a, 40.0, Dir::Bwd);
    assert!((q.orth.y + 1.0).abs() < 1e-9 && (q.right.x + 1.0).abs() < 1e-9 && (q.up.z - 1.0).abs() < 1e-9);
}

#[test]
fn inclination_follows_direction() {
    let mut t = Topology::new();
    let id = t.add_trajectory(straight("U", 0.0, 100.0, 1.0));
    let up = t.position(id, 50.0, Dir::Fwd).inclination;
    let down = t.position(id, 50.0, Dir::Bwd).inclination;
    assert!(up > 9.9 && up < 10.1, "up = {up}");
    assert!((up + down).abs() < 1e-9);
}

#[test]
fn curvature_on_arc() {
    // Чверть кола R = 100 м ламаною з кроком 2 м
    let r = 100.0f64;
    let n = 80;
    let mut text = String::new();
    for i in 0..=n {
        let a = std::f64::consts::FRAC_PI_2 * f64::from(i) / f64::from(n);
        text += &format!("{} {} 0 {}\n", r * (1.0 - a.cos()), r * a.sin(), r * a);
    }
    let mut t = Topology::new();
    let id = t.add_trajectory(Trajectory::parse("arc", &text, true).unwrap());
    let c = t.position(id, 60.0, Dir::Fwd).curvature;
    assert!((c - 0.01).abs() < 0.0015, "кривизна {c}");
    // прямий відрізок — нуль
    let (topo, a, _, _) = line_ab();
    assert_eq!(topo.position(a, 10.0, Dir::Fwd).curvature, 0.0);
}

#[test]
fn position_blends_orientation_at_a_bend() {
    // два довгі прямі під 90°
    let mut t = Topology::new();
    let id = t.add_trajectory(Trajectory::parse("L", "0 0 0 0\n0 100 0 100\n100 100 0 200\n", true).unwrap());
    let before = t.position(id, 70.0, Dir::Fwd);
    let near = t.position(id, 95.0, Dir::Fwd);
    let at = t.position(id, 100.0, Dir::Fwd);
    let after = t.position(id, 130.0, Dir::Fwd);
    assert!(before.orth.y > 0.999);
    assert!(near.orth.y > 0.7 && near.orth.x > 0.1, "плавний вхід у поворот: {:?}", near.orth);
    assert!((at.orth.x - at.orth.y).abs() < 0.05, "на вершині орт посередині: {:?}", at.orth);
    assert!(after.orth.x > 0.9);
    assert!(at.curvature > 0.0);
}

#[test]
fn find_trajectory_through_switch() {
    let (topo, a, b, _) = line_ab();
    let mut p = pos(a, 120.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, b);
    assert!((p.coord - 20.0).abs() < 1e-9 && p.orient == Dir::Fwd && p.off == 0.0);
    // назад
    let mut p = pos(b, -10.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, a);
    assert!((p.coord - 90.0).abs() < 1e-9);
}

#[test]
fn find_trajectory_off_dead_end() {
    let (topo, a, b, _) = line_ab();
    let mut p = pos(a, -5.0);
    assert!(!topo.find_trajectory_at_coord(&mut p));
    assert_eq!((p.traj, p.coord, p.off), (a, 0.0, -5.0));
    let mut p = pos(b, 52.0);
    assert!(!topo.find_trajectory_at_coord(&mut p));
    assert!((p.coord - 50.0).abs() < 1e-9 && (p.off - 2.0).abs() < 1e-9);
}

#[test]
fn find_trajectory_through_reversed_connection() {
    // B' підключена кінцем до кінця A: орієнтація змінюється
    let mut t = Topology::new();
    let a = t.add_trajectory(straight("A", 0.0, 100.0, 0.0));
    let b = t.add_trajectory(straight("B", 150.0, 100.0, 0.0));
    let mut s = Switch::new("S");
    s.connect(SwitchWay::BwdPlus, a, Dir::Fwd);
    s.connect(SwitchWay::FwdPlus, b, Dir::Bwd);
    s.state_fwd = SwitchState::Plus;
    s.state_bwd = SwitchState::Plus;
    let sid = t.add_switch(s);
    t.trajectory_mut(a).fwd_switch = Some(sid);
    t.trajectory_mut(b).fwd_switch = Some(sid);

    let mut p = pos(a, 120.0);
    assert!(t.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, b);
    assert_eq!(p.orient, Dir::Bwd, "орієнтація розвернулась");
    assert!((p.coord - 30.0).abs() < 1e-9, "coord = {}", p.coord); // 50 − 20
}

#[test]
fn switch_state_selects_branch() {
    let (mut topo, a, b, sid) = line_ab();
    let c = topo.add_trajectory(straight("C", 100.0, 130.0, 0.0));
    topo.switch_mut(sid).connect(SwitchWay::FwdMinus, c, Dir::Fwd);
    topo.switch_mut(sid).state_fwd = SwitchState::Minus;
    let mut p = pos(a, 110.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, c);
    topo.switch_mut(sid).state_fwd = SwitchState::Plus;
    let mut p = pos(a, 110.0);
    topo.find_trajectory_at_coord(&mut p);
    assert_eq!(p.traj, b);
    // стрілка без напрямку — тупик
    topo.switch_mut(sid).state_fwd = SwitchState::NoPossibleDirection;
    let mut p = pos(a, 110.0);
    assert!(!topo.find_trajectory_at_coord(&mut p));
}

#[test]
fn busy_bookkeeping_and_events() {
    let (mut topo, a, _, _) = line_ab();
    let t = topo.trajectory_mut(a);
    t.set_busy(3, 10.0, 24.0);
    t.set_busy(5, 40.0, 54.0);
    assert!(t.is_busy_in(20.0, 30.0) && !t.is_busy_in(26.0, 38.0));
    // за межами траєкторії — прибирає
    t.set_busy(5, 120.0, 130.0);
    assert!(!t.is_busy_in(40.0, 54.0));
    let events = topo.step().busy;
    assert_eq!(events, vec![(a, BusyChange { vehicle_idx: 3, is_busy: true })]);
    assert!(topo.step().busy.is_empty(), "стан не змінився");
    assert_eq!(topo.trajectory(a).busy_coords(), (10.0, 24.0));
    topo.trajectory_mut(a).clear_busy();
    let events = topo.step().busy;
    assert_eq!(events, vec![(a, BusyChange { vehicle_idx: 3, is_busy: false })]);
    assert_eq!(topo.trajectory(a).busy_coords(), (100.0, 0.0));
}

#[test]
fn busy_removes_route_inclusion() {
    let (mut topo, a, _, _) = line_ab();
    topo.trajectory_mut(a).set_in_route(true);
    topo.trajectory_mut(a).set_busy(0, 1.0, 5.0);
    topo.step();
    assert!(!topo.trajectory(a).is_in_route());
}

#[test]
fn nearest_vehicle_search_crosses_switch() {
    let (mut topo, a, b, _) = line_ab();
    topo.trajectory_mut(b).set_busy(7, 10.0, 24.0);
    topo.trajectory_mut(a).set_busy(2, 20.0, 34.0);
    topo.step();

    // вперед від A:90 — вагон 7 за стрілкою, 10 м до кінця A + 10 м на B
    let mut d = 0.0;
    assert_eq!(topo.busy_vehicle(a, &mut d, 90.0, 50.0, Dir::Fwd), Some(7));
    assert!((d - 20.0).abs() < 1e-9, "d = {d}");

    // назад від B:5 — вагон 2 на A (його кінець 34): 5 + 66
    let mut d = 0.0;
    assert_eq!(topo.busy_vehicle(b, &mut d, 5.0, 100.0, Dir::Bwd), Some(2));
    assert!((d - 71.0).abs() < 1e-9, "d = {d}");

    // у межах траєкторії
    let mut d = 0.0;
    assert_eq!(topo.busy_vehicle(a, &mut d, 5.0, 30.0, Dir::Fwd), Some(2));
    assert!((d - 15.0).abs() < 1e-9);

    // далеко — нікого
    let mut d = 0.0;
    assert_eq!(topo.busy_vehicle(a, &mut d, 40.0, 10.0, Dir::Fwd), None);
    assert!((d - 10.0).abs() < 1e-9);

    // за тупик
    let mut d = 0.0;
    assert_eq!(topo.busy_vehicle(a, &mut d, 10.0, 50.0, Dir::Bwd), None);
}

#[test]
fn switch_orientation_lookup() {
    let (topo, a, b, sid) = line_ab();
    let s = topo.switch(sid);
    assert_eq!(s.traj_orientation(a), Dir::Fwd);
    assert_eq!(s.traj_orientation(b), Dir::Fwd);
    assert_eq!(s.traj_orientation(TrajId(99)), Dir::Fwd);
    assert_eq!(topo.switch_by_name("S"), Some(sid));
    assert_eq!(SwitchState::Minus.sign(), -1);
    assert_eq!(Dir::Bwd * Dir::Bwd, Dir::Fwd);
}

#[test]
fn parses_profconv_output_from_zds_routes() {
    // формат tools/profconv: x \t y \t z \t пікетаж(ціле) \t траєкторна координата
    let text = "10.5\t20.0\t-1.25\t12345\t0\r\n10.5\t60.0\t-1.25\t12385\t40\r\n10.5\t100.0\t0.75\t12425\t80.02\r\n";
    let t = Trajectory::parse("00001", text, true).unwrap();
    assert_eq!(t.tracks().len(), 2);
    assert!((t.length() - (40.0 + (40.0f64.powi(2) + 2.0f64.powi(2)).sqrt())).abs() < 1e-9);
    assert_eq!(t.tracks()[0].railway_coord0, 12345.0);
    assert_eq!(t.tracks()[1].railway_coord1, 12425.0);
    assert!(t.tracks()[1].inclination > 0.0);
}

// ---- стрілки з topology.xml (формат profconv) ----

use cfg_reader::ConfigReader;
use std::collections::HashMap;
use std::path::Path;

#[derive(Default, Clone)]
struct Node(HashMap<String, String>);

impl Node {
    fn new(items: &[(&str, &str)]) -> Self {
        Node(items.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect())
    }
}

impl ConfigReader for Node {
    fn load(&mut self, _: &Path) -> bool {
        true
    }
    fn get_string(&self, _: &str, f: &str) -> Option<String> {
        self.0.get(f).cloned()
    }
    fn get_int(&self, s: &str, f: &str) -> Option<i32> {
        self.get_string(s, f)?.parse().ok()
    }
    fn get_double(&self, s: &str, f: &str) -> Option<f64> {
        self.get_string(s, f)?.parse().ok()
    }
}

struct Doc(Vec<Node>);

impl ConfigReader for Doc {
    fn load(&mut self, _: &Path) -> bool {
        true
    }
    fn get_string(&self, _: &str, _: &str) -> Option<String> {
        None
    }
    fn get_int(&self, _: &str, _: &str) -> Option<i32> {
        None
    }
    fn get_double(&self, _: &str, _: &str) -> Option<f64> {
        None
    }
    fn sections(&self, name: &str) -> Vec<Box<dyn ConfigReader>> {
        if name == "Switch" {
            self.0.iter().map(|n| Box::new(n.clone()) as Box<dyn ConfigReader>).collect()
        } else {
            Vec::new()
        }
    }
}

/// T1 —S— (T2 прямо | T3 на відгалуження)
fn fork() -> (Topology, TrajId, TrajId, TrajId, SwitchId) {
    let mut t = Topology::new();
    let t1 = t.add_trajectory(straight("T1", 0.0, 100.0, 0.0));
    let t2 = t.add_trajectory(straight("T2", 100.0, 200.0, 0.0));
    let t3 = t.add_trajectory(Trajectory::parse("T3", "0 100 0 100\n20 160 0 160\n", true).unwrap());
    let sw = t.configure_switch(&Node::new(&[
        ("Name", "00001"),
        ("bwdPlusTraj", "T1"),
        ("fwdPlusTraj", "T2"),
        ("fwdMinusTraj", "T3"),
        ("state_fwd", "-1"),
    ]));
    (t, t1, t2, t3, sw)
}

#[test]
fn configure_switch_from_profconv_node() {
    let (topo, t1, t2, t3, sw) = fork();
    let s = topo.switch(sw);
    assert_eq!(s.name, "00001");
    assert_eq!(s.state_fwd, SwitchState::Minus);
    assert_eq!(s.state_bwd, SwitchState::OnlyPlus);
    assert_eq!(topo.trajectory(t1).fwd_switch, Some(sw));
    assert_eq!(topo.trajectory(t2).bwd_switch, Some(sw));
    assert_eq!(topo.trajectory(t3).bwd_switch, Some(sw));
    // стрілка в мінусі: T1 → T3
    let mut p = pos(t1, 110.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, t3);
    // назад з T2 у T1, з T3 теж у T1
    let mut p = pos(t3, -5.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(p.traj, t1);
    assert_eq!(topo.switch_by_name("00001"), Some(sw));
}

#[test]
fn configure_switch_defaults_to_plus_and_reads_reversed() {
    let mut t = Topology::new();
    let a = t.add_trajectory(straight("A", 0.0, 100.0, 0.0));
    let b = t.add_trajectory(straight("B", 200.0, 100.0, 0.0));
    let c = t.add_trajectory(straight("C", 100.0, 150.0, 0.0));
    let sw = t.configure_switch(&Node::new(&[
        ("Name", "x"),
        ("bwdPlusTraj", "A"),
        ("fwdPlusTrajReversed", "B"),
        ("fwdMinusTraj", "C"),
    ]));
    let s = t.switch(sw);
    assert_eq!(s.state_fwd, SwitchState::Plus, "без state_fwd — плюс");
    assert_eq!(s.orientations[SwitchWay::FwdPlus as usize], Dir::Bwd);
    // B підключена кінцем: уся траєкторія B ззаду має fwd_switch
    assert_eq!(t.trajectory(b).fwd_switch, Some(sw));
    assert_eq!(t.trajectory(b).bwd_switch, None);
    assert_eq!(t.trajectory(c).bwd_switch, Some(sw));
    assert_eq!(t.trajectory(a).fwd_switch, Some(sw));
}

#[test]
fn configure_switch_rejects_conflicts_and_missing() {
    let (mut topo, _, t2, _, first) = fork();
    // друга стрілка теж хоче T2 вихідною гілкою
    let t4 = topo.add_trajectory(straight("T4", 0.0, 50.0, 0.0));
    let second = topo.configure_switch(&Node::new(&[("Name", "bad"), ("bwdPlusTraj", "T4"), ("fwdPlusTraj", "T2")]));
    assert_eq!(topo.switch(second).trajectories[SwitchWay::FwdPlus as usize], None);
    assert_eq!(topo.switch(second).state_fwd, SwitchState::NoPossibleDirection);
    assert_eq!(topo.trajectory(t2).bwd_switch, Some(first), "T2 лишилась при першій");
    assert_eq!(topo.trajectory(t4).fwd_switch, Some(second));
    // порожня стрілка
    let empty = topo.configure_switch(&Node::new(&[("Name", "none")]));
    assert_eq!(topo.switch(empty).state_bwd, SwitchState::NoPossibleDirection);
}

#[test]
fn configure_switches_reads_all_sections() {
    let mut t = Topology::new();
    t.add_trajectory(straight("A", 0.0, 100.0, 0.0));
    t.add_trajectory(straight("B", 100.0, 200.0, 0.0));
    t.add_trajectory(straight("C", 200.0, 300.0, 0.0));
    let doc = Doc(vec![
        Node::new(&[("Name", "s1"), ("bwdPlusTraj", "A"), ("fwdPlusTraj", "B")]),
        Node::new(&[("Name", "s2"), ("bwdPlusTraj", "B"), ("fwdPlusTraj", "C")]),
    ]);
    let ids = t.configure_switches(&doc);
    assert_eq!(ids.len(), 2);
    let mut p = pos(t.trajectory_by_name("A").unwrap(), 250.0);
    assert!(t.find_trajectory_at_coord(&mut p));
    assert_eq!(t.trajectory(p.traj).name(), "C");
    assert!((p.coord - 50.0).abs() < 1e-9);
}

#[test]
fn switch_locks_under_vehicle() {
    let (mut topo, t1, t2, t3, sw) = fork();
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::Minus);

    // вагон на T2 за 10 м від стрілки: перекласти під ним не можна
    let ev = topo.step_with(|t| t.trajectory_mut(t2).set_busy(1, 5.0, 19.0));
    assert_eq!(ev.switches, vec![sw]);
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::BusyPlus);
    let mut p = pos(t1, 110.0);
    topo.find_trajectory_at_coord(&mut p);
    assert_eq!(p.traj, t2, "стрілка стала в бік зайнятої траєкторії");

    // вагон поїхав: бажане положення (плюс, зафіксоване блокуванням) діє
    topo.step_with(|_| {});
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::Plus);
    // диспетчер просить мінус — стрілка слухається
    topo.switch_mut(sw).set_ref_state_fwd(SwitchState::Minus);
    let ev = topo.step_with(|_| {});
    assert_eq!(ev.switches, vec![sw]);
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::Minus);
    let _ = t3;

    // вагон далі 40 м від стрілки не блокує
    topo.step_with(|t| t.trajectory_mut(t2).set_busy(1, 60.0, 74.0));
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::Minus);
    // а на відгалуженні — блокує в мінус
    topo.switch_mut(sw).set_ref_state_fwd(SwitchState::Plus);
    topo.step_with(|t| t.trajectory_mut(t3).set_busy(2, 0.0, 10.0));
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::BusyMinus);
}

#[test]
fn switch_lock_checks_far_end_of_reversed_branch() {
    let mut t = Topology::new();
    t.add_trajectory(straight("A", 0.0, 100.0, 0.0));
    let b = t.add_trajectory(straight("B", 200.0, 100.0, 0.0));
    let c = t.add_trajectory(straight("C", 100.0, 150.0, 0.0));
    let sw = t.configure_switch(&Node::new(&[
        ("Name", "x"),
        ("bwdPlusTraj", "A"),
        ("fwdPlusTrajReversed", "B"),
        ("fwdMinusTraj", "C"),
        ("state_fwd", "-1"),
    ]));
    // B підключена кінцем, тож біля стрілки її хвіст (координати ~90..100)
    t.step_with(|t| t.trajectory_mut(b).set_busy(0, 90.0, 99.0));
    assert_eq!(t.switch(sw).state_fwd, SwitchState::BusyPlus);
    // а початок B (за 100 м від стрілки) не заважає
    t.step_with(|_| {});
    assert_eq!(t.switch(sw).state_fwd, SwitchState::Plus);
    t.switch_mut(sw).set_ref_state_fwd(SwitchState::Minus);
    t.step_with(|t| t.trajectory_mut(b).set_busy(0, 1.0, 10.0));
    assert_eq!(t.switch(sw).state_fwd, SwitchState::Minus);
    let _ = c;
}

// ---- завантаження маршруту ----

fn temp_route(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("rrs-route-{tag}-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("topology").join("trajectories")).unwrap();
    dir
}

use std::path::PathBuf;

#[test]
fn load_route_from_directory() {
    let dir = temp_route("small");
    let tr = dir.join("topology").join("trajectories");
    std::fs::write(tr.join("b.traj"), "0\t100\t0\t100\t0\n0\t200\t0\t200\t100\n").unwrap();
    std::fs::write(tr.join("a.traj"), "0\t0\t0\t0\t0\n0\t100\t0\t100\t100\n").unwrap();
    std::fs::write(tr.join("readme.txt"), "ignored").unwrap();
    std::fs::write(
        dir.join("topology").join("topology.xml"),
        "<?xml version=\"1.0\"?><Config><Switch><Name>1</Name><bwdPlusTraj>a</bwdPlusTraj><fwdPlusTraj>b</fwdPlusTraj></Switch></Config>",
    )
    .unwrap();
    std::fs::write(dir.join("topology").join("stations.conf"), "Ст-А\t0.0\t10.5\t0.0\nbroken line\nСт-Б\t1\t2\t3\r\n").unwrap();
    std::fs::write(dir.join("description.xml"), "<Config><Route><Title>Тест</Title></Route></Config>").unwrap();

    let topo = Topology::load_route(&dir, true, &cfg_xml::FileLoader).unwrap();
    assert_eq!(topo.trajectories_number(), 2);
    assert_eq!(topo.trajectory_by_name("a"), Some(TrajId(0)), "за алфавітом");
    assert_eq!(topo.switches().len(), 1);
    assert_eq!(topo.route_name(), "Тест");
    assert_eq!(topo.stations().len(), 2);
    assert_eq!(topo.stations()[0].name, "Ст-А");
    assert_eq!(topo.stations()[1].pos, Vec3::new(1.0, 2.0, 3.0));
    // стрілка зв'язала траєкторії
    let mut p = pos(TrajId(0), 130.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_eq!(topo.trajectory(p.traj).name(), "b");
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn load_route_errors() {
    let dir = temp_route("empty");
    assert!(Topology::load_route(&dir, true, &cfg_xml::FileLoader).is_err(), "немає траєкторій");
    assert!(Topology::load_route(&dir.join("missing"), true, &cfg_xml::FileLoader).is_err());
    // без topology.xml, stations.conf і description.xml — лише траєкторії
    std::fs::write(dir.join("topology").join("trajectories").join("x.traj"), "0 0 0 0\n0 10 0 10\n").unwrap();
    let topo = Topology::load_route(&dir, true, &cfg_xml::FileLoader).unwrap();
    assert!(topo.switches().is_empty() && topo.stations().is_empty() && topo.route_name().is_empty());
    std::fs::remove_dir_all(dir).unwrap();
}

/// Справжній маршрут RRS (зі структурою, яку пише profconv для ZDS):
/// перевіряється, якщо репозиторій RRS лежить поруч
#[test]
fn load_real_rrs_route_if_available() {
    let dir = Path::new("/home/claude/maisvendoo/rrs/routes/experimental-polygon");
    if !dir.join("topology").is_dir() {
        eprintln!("route is not available, skipped");
        return;
    }
    let topo = Topology::load_route(dir, false, &cfg_xml::FileLoader).unwrap();
    assert!(topo.trajectories_number() > 50);
    assert!(!topo.switches().is_empty());
    assert!(topo.stations().len() >= 3);
    assert!(!topo.route_name().is_empty());

    // кожна підключена гілка стрілки має мати зворотне посилання з траєкторії
    let mut linked = 0;
    for (i, sw) in topo.switches().iter().enumerate() {
        for way in SwitchWay::ALL {
            if let Some(t) = sw.trajectories[way as usize] {
                let tr = topo.trajectory(t);
                let id = Some(SwitchId(i));
                assert!(tr.fwd_switch == id || tr.bwd_switch == id, "{} → {}", sw.name, tr.name());
                linked += 1;
            }
        }
    }
    assert!(linked > 20, "linked = {linked}");

    // проїзд головним ходом: від початку першої головної колії крізь стрілки
    let first = topo.trajectory_by_name("route1_0001_1").expect("головна колія");
    let mut p = pos(first, topo.trajectory(first).length() + 5.0);
    assert!(topo.find_trajectory_at_coord(&mut p));
    assert_ne!(p.traj, first);
    assert!((p.coord - 5.0).abs() < 1e-6 || p.orient == Dir::Bwd);

    // положення в середині траєкторії дає одиничні орти
    let pp = topo.position(first, topo.trajectory(first).length() / 2.0, Dir::Fwd);
    assert!((pp.orth.length() - 1.0).abs() < 1e-6);
}

// ---- вагони на топології ----

use std::cell::RefCell;
use std::rc::Rc;
use vehicle::{Vehicle, VehicleBase};

struct Plain(VehicleBase);

impl Vehicle for Plain {
    fn base(&self) -> &VehicleBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut VehicleBase {
        &mut self.0
    }
}

fn plain(len: f64) -> Box<dyn Vehicle> {
    let mut v = Plain(VehicleBase::new());
    v.0.length = len;
    Box::new(v)
}

fn tpos(name: &str, coord: f64, dir: i32) -> TopologyPos {
    TopologyPos { traj_name: name.to_owned(), traj_coord: coord, dir }
}

#[test]
fn add_train_places_vehicles_and_marks_busy() {
    let (mut topo, a, _, _) = line_ab();
    let mut cars = vec![plain(14.0), plain(14.0)];
    assert!(topo.add_train(&tpos("A", 60.0, 1), &mut cars));
    assert_eq!(topo.controllers_number(), 2);
    assert_eq!(cars[1].base().model_idx, 1);
    // центри на 53 і 39, профіль уже під вагонами
    assert!((cars[0].base().profile_point.position.y - 53.0).abs() < 1e-9);
    assert!((cars[1].base().profile_point.position.y - 39.0).abs() < 1e-9);
    assert_eq!(topo.controller(0).unwrap().orientation(), Dir::Fwd);

    topo.step_vehicles();
    assert_eq!(topo.trajectory(a).vehicles_coords()[&0], [46.0, 60.0]);
    assert_eq!(topo.trajectory(a).vehicles_coords()[&1], [32.0, 46.0]);
    assert_eq!(topo.trajectory(a).busy_coords(), (32.0, 60.0));
}

#[test]
fn add_train_rejects_busy_place_and_bad_input() {
    let (mut topo, _, _, _) = line_ab();
    let mut first = vec![plain(14.0)];
    assert!(topo.add_train(&tpos("A", 60.0, 1), &mut first));
    topo.step_vehicles();
    let mut second = vec![plain(14.0)];
    assert!(!topo.add_train(&tpos("A", 70.0, 1), &mut second), "перекривається з першим");
    assert_eq!(topo.controllers_number(), 1, "нічого не додано");
    assert!(topo.add_train(&tpos("A", 30.0, 1), &mut second));
    assert!(!topo.add_train(&tpos("nope", 0.0, 1), &mut [plain(10.0)]));
    assert!(!topo.add_train(&tpos("A", 0.0, 1), &mut []));
    // поза колією: хвіст вилазить за тупик
    let mut long = vec![plain(14.0)];
    assert!(!topo.add_train(&tpos("A", 5.0, 1), &mut long));
}

#[test]
fn add_train_backwards() {
    let (mut topo, _, _, _) = line_ab();
    let mut cars = vec![plain(10.0), plain(10.0)];
    // голова дивиться проти траєкторії: хвіст — далі за координатою
    assert!(topo.add_train(&tpos("A", 40.0, -1), &mut cars));
    assert!((cars[0].base().profile_point.position.y - 45.0).abs() < 1e-9);
    assert!((cars[1].base().profile_point.position.y - 55.0).abs() < 1e-9);
    assert_eq!(topo.controller(0).unwrap().orientation(), Dir::Bwd);
}

#[test]
fn add_train_throws_switch_under_tail() {
    let (mut topo, _t1, _t2, t3, sw) = fork();
    // стрілка стоїть у плюсі, а склад стоїть головою на відгалуженні
    topo.switch_mut(sw).state_fwd = SwitchState::Plus;
    topo.switch_mut(sw).ref_state_fwd = SwitchState::Plus;
    let mut cars = vec![plain(14.0), plain(14.0)];
    assert!(topo.add_train(&tpos(topo.trajectory(t3).name().to_owned().as_str(), 10.0, 1), &mut cars));
    assert_eq!(topo.switch(sw).state_fwd, SwitchState::Minus, "стрілку переведено під склад");
    assert_eq!(topo.switch(sw).ref_state_fwd, SwitchState::Minus);
    // хвіст другого вагона вийшов за стрілку на T1
    topo.step_vehicles();
    assert!(topo.trajectory(TrajId(0)).is_busy());
}

#[test]
fn add_train_cannot_throw_locked_switch() {
    let (mut topo, _, _, t3, sw) = fork();
    topo.switch_mut(sw).state_fwd = SwitchState::BusyPlus;
    let mut cars = vec![plain(14.0), plain(14.0)];
    assert!(!topo.add_train(&tpos("T3", 10.0, 1), &mut cars));
    assert_eq!(topo.controllers_number(), 0);
    let _ = t3;
}

#[test]
fn path_coord_moves_through_switch() {
    let (mut topo, _, b, _) = line_ab();
    let mut cars = vec![plain(14.0)];
    cars[0].base_mut().train_coord = 0.0;
    assert!(topo.add_train(&tpos("A", 60.0, 1), &mut cars));
    // центр 53; проїхали 60 м вздовж колії → B:13
    let pp = topo.set_path_coord(0, 60.0).unwrap();
    let vc = topo.controller(0).unwrap();
    assert_eq!(vc.current_traj(), Some(b));
    assert!((vc.traj_coord() - 13.0).abs() < 1e-9);
    assert!((pp.position.y - 113.0).abs() < 1e-9);
    // сусідні траєкторії зайняті, поки вагон на стику
    topo.set_path_coord(0, 47.0);
    topo.step_vehicles();
    assert!(topo.trajectory(TrajId(0)).is_busy() && topo.trajectory(b).is_busy());
    assert_eq!(topo.trajectory(b).busy_coords(), (0.0, 7.0));
    assert_eq!(topo.trajectory(TrajId(0)).busy_coords(), (93.0, 100.0));
}

#[test]
fn path_coord_clamps_at_dead_end_and_comes_back() {
    let (mut topo, _, b, _) = line_ab();
    let mut cars = vec![plain(14.0)];
    cars[0].base_mut().train_coord = 0.0;
    assert!(topo.add_train(&tpos("B", 40.0, 1), &mut cars));
    // B має 50 м, центр 33; 30 м вперед → 63: упираємось у тупик
    topo.set_path_coord(0, 30.0);
    let vc = topo.controller(0).unwrap();
    assert_eq!(vc.current_traj(), Some(b));
    assert!((vc.traj_coord() - 50.0).abs() < 1e-9, "затиснуто до кінця: {}", vc.traj_coord());
    // виліт запам'ятовано: назад на 5 м — ще за тупиком (віртуально 58 з 50)
    topo.set_path_coord(0, 25.0);
    assert!((topo.controller(0).unwrap().traj_coord() - 50.0).abs() < 1e-9);
    // а на 20 м назад від крайньої точки (63 → 43) вагон уже на колії
    topo.set_path_coord(0, 10.0);
    assert!((topo.controller(0).unwrap().traj_coord() - 43.0).abs() < 1e-9);
}

#[test]
fn nearest_vehicle_by_controller() {
    let (mut topo, _, _, _) = line_ab();
    let mut one = vec![plain(14.0)];
    let mut two = vec![plain(14.0)];
    assert!(topo.add_train(&tpos("A", 80.0, 1), &mut one)); // [66, 80], idx 0
    assert!(topo.add_train(&tpos("A", 40.0, 1), &mut two)); // [26, 40], idx 1
    // другий вагон бачить перший попереду: 66 − 40 = 26 м
    topo.step_vehicles();
    let n = topo.nearest_vehicle(1, 100.0, Dir::Fwd).unwrap();
    assert_eq!(n.index, Some(0));
    assert!((n.distance - 26.0).abs() < 1e-9, "{n:?}");
    // і перший — другого позаду
    let n = topo.nearest_vehicle(0, 100.0, Dir::Bwd).unwrap();
    assert_eq!(n.index, Some(1));
    assert!((n.distance - 26.0).abs() < 1e-9);
    // пошук коротший за відстань — нікого
    assert_eq!(topo.nearest_vehicle(1, 20.0, Dir::Fwd).unwrap().index, None);
    // позаду другого — тупик
    let n = topo.nearest_vehicle(1, 100.0, Dir::Bwd).unwrap();
    assert_eq!(n.index, None);
    assert!(topo.nearest_vehicle(7, 1.0, Dir::Fwd).is_none());
}

#[test]
fn nearest_vehicle_across_switch() {
    let (mut topo, _, _, _) = line_ab();
    let mut one = vec![plain(14.0)];
    let mut two = vec![plain(14.0)];
    assert!(topo.add_train(&tpos("A", 80.0, 1), &mut one));
    assert!(topo.add_train(&tpos("B", 27.0, 1), &mut two)); // B [13, 27]
    topo.step_vehicles();
    let n = topo.nearest_vehicle(0, 100.0, Dir::Fwd).unwrap();
    assert_eq!(n.index, Some(1));
    assert!((n.distance - 33.0).abs() < 1e-9, "20 до кінця A + 13: {n:?}");
}

#[test]
fn nearest_vehicle_dead_end_reports_overshoot() {
    let (mut topo, _, _, _) = line_ab();
    let mut one = vec![plain(14.0)];
    one[0].base_mut().train_coord = 0.0;
    assert!(topo.add_train(&tpos("A", 14.0, 1), &mut one)); // центр 7
    // виїхали на 10 м назад: центр віртуально на -3, задня точка пошуку на -10
    topo.set_path_coord(0, -10.0);
    let n = topo.nearest_vehicle(0, 50.0, Dir::Bwd).unwrap();
    assert_eq!(n.index, None);
    assert!((n.distance + 10.0).abs() < 1e-9, "{n:?}");
}

#[test]
fn train_runs_along_topology() {
    use common_headers::datetime::SimulatorTime;
    use device::{ConfigDirs, DeviceRegistry};
    use train::{InitData, JointFactories, SolverConfig, Train, TrainEnv};

    let (topo, _a, b, _) = line_ab();
    let topo = Rc::new(RefCell::new(topo));
    let env = Rc::new(TrainEnv {
        trains_dir: "/t".into(),
        solver_factory: Rc::new(euler::create),
        solver_config: SolverConfig::default(),
        dirs: ConfigDirs { vehicles: "/v".into(), devices: "/d".into() },
        loader: Rc::new(cfg_xml::FileLoader),
        joints: JointFactories::default(),
    });
    let mut devs = DeviceRegistry::new();
    let init = InitData { init_velocity: 36.0, ..InitData::default() };
    let mut tr = Train::assemble(env, vec![plain(14.0), plain(14.0)], &init, &mut devs).unwrap();
    // як у Model: склад зібрано, потім ставимо на топологію
    assert!(topo.borrow_mut().add_train(&tpos("A", 60.0, 1), tr.vehicles_mut()));
    tr.path_hook = Some(path_hook(topo.clone()));

    let mut t = 0.0;
    while t < 5.0 {
        tr.step(&SimulatorTime::new(t), 0.02, &mut devs);
        topo.borrow_mut().step_vehicles();
        t += 0.02;
    }
    // їде ~10 м/с: голова проїхала ~48 м (A:53 → ~101..103) і перейшла на B
    let topo = topo.borrow();
    let head = topo.controller(0).unwrap();
    assert_eq!(head.current_traj(), Some(b), "голова на B");
    assert!(head.traj_coord() > 0.0 && head.traj_coord() < 10.0, "coord = {}", head.traj_coord());
    // другий вагон ще на A, але вже близько до стрілки
    let second = topo.controller(1).unwrap();
    assert_eq!(second.current_traj(), Some(TrajId(0)));
    // профіль під головним вагоном — на B
    let y = tr.vehicles()[0].base().profile_point.position.y;
    assert!(y > 100.0 && y < 110.0, "y = {y}");
    // обидві траєкторії зайняті складом
    assert!(topo.trajectory(TrajId(0)).is_busy() && topo.trajectory(b).is_busy());
}
