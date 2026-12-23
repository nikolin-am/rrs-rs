use std::cell::RefCell;
use std::io::Write;
use std::path::Path;
use std::rc::Rc;

use cfg_reader::{ConfigLoader, ConfigReader};

use super::*;

#[derive(Clone, Default)]
struct Buf(Rc<RefCell<Vec<u8>>>);

impl Write for Buf {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Buf {
    fn text(&self) -> String {
        String::from_utf8(self.0.borrow().clone()).unwrap()
    }
}

fn reg(interval: f64) -> (Registrator, Buf) {
    let buf = Buf::default();
    let mut r = Registrator::new(interval);
    r.init_with_sink(Box::new(buf.clone()));
    (r, buf)
}

#[test]
fn first_line_is_written_immediately() {
    let (mut r, buf) = reg(1.0);
    r.print("a", 0.1);
    assert_eq!(buf.text(), "a\n");
}

#[test]
fn lines_respect_interval() {
    let (mut r, buf) = reg(0.5);
    for i in 0..12 {
        r.print(&format!("l{i}"), 0.1);
    }
    // записи на викликах 0, 6 (tau накопичується до >= 0.5)
    assert_eq!(buf.text(), "l0\nl5\nl10\n");
}

#[test]
fn zero_interval_writes_every_call() {
    let (mut r, buf) = reg(0.0);
    r.print("x", 0.01);
    r.print("y", 0.01);
    assert_eq!(buf.text(), "x\ny\n");
}

#[test]
fn replaces_dot_by_comma() {
    let (mut r, buf) = reg(0.0);
    r.set_replace_dot_by_comma(true);
    r.print("1.5 ; 2.25", 0.0);
    assert_eq!(buf.text(), "1,5 ; 2,25\n");
}

#[test]
fn without_sink_print_is_noop() {
    let mut r = Registrator::new(0.0);
    r.print("x", 0.1); // не панікує
    assert!(r.path().is_none());
}

#[test]
fn timestamp_format() {
    assert_eq!(timestamp_utc(0), "_01-01-1970_00-00-00");
    // 2026-12-23 11:21:05 UTC
    assert_eq!(timestamp_utc(1_798_024_865), "_23-12-2026_11-21-05");
    // 29 лютого 2024 23:59:59
    assert_eq!(timestamp_utc(1_709_251_199), "_29-02-2024_23-59-59");
}

struct Cfg;
impl ConfigReader for Cfg {
    fn load(&mut self, _: &Path) -> bool {
        true
    }
    fn get_string(&self, s: &str, f: &str) -> Option<String> {
        match (s, f) {
            ("Device", "Interval") => Some("0.25".into()),
            ("Device", "FileName") => Some("custom".into()),
            ("Device", "ReplaceDotByComma") => Some("true".into()),
            _ => None,
        }
    }
    fn get_int(&self, _: &str, _: &str) -> Option<i32> {
        None
    }
    fn get_double(&self, s: &str, f: &str) -> Option<f64> {
        self.get_string(s, f)?.parse().ok()
    }
}

#[test]
fn read_config_search_order_and_values() {
    let seen = Rc::new(RefCell::new(Vec::<String>::new()));
    let s2 = seen.clone();
    let loader = move |p: &Path| -> Option<Box<dyn ConfigReader>> {
        s2.borrow_mut().push(p.to_string_lossy().into_owned());
        p.starts_with("/d").then(|| Box::new(Cfg) as Box<dyn ConfigReader>)
    };
    let loader: &dyn ConfigLoader = &loader;
    let dirs = ConfigDirs { vehicles: "/v".into(), devices: "/d".into() };

    let mut r = Registrator::default();
    r.set_custom_config_dir("car");
    assert!(r.read_config("reg", Some(Path::new("/x")), &dirs, loader));
    assert_eq!(*seen.borrow(), ["/x/reg.xml", "/v/car/reg.xml", "/d/reg.xml"]);

    // Interval=0.25, ReplaceDotByComma=true, tau = interval → перший запис одразу
    let buf = Buf::default();
    r.init_with_sink(Box::new(buf.clone()));
    r.print("1.5", 0.1);
    assert_eq!(buf.text(), "1,5\n");
    assert!(!r.read_config("none", None, &ConfigDirs { vehicles: "/q".into(), devices: "/q".into() }, loader));
}

#[test]
fn init_creates_file_in_output_dir() {
    let dir = std::env::temp_dir().join(format!("rrs-registrator-{}", std::process::id()));
    let mut r = Registrator::new(0.0);
    r.set_output_dir(&dir);
    r.set_file_name("car_7");
    r.init_with_stamp("_01-02-2026_03-04-05");
    r.print("hello", 0.0);
    let path = r.path().unwrap().to_owned();
    assert_eq!(path.file_name().unwrap(), "car_7_01-02-2026_03-04-05.txt");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "hello\n");
    std::fs::remove_dir_all(&dir).unwrap();
}
