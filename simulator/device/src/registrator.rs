//! Реєстратор: періодичний запис рядків налагодження у текстовий файл.
//! Порт simulator/device registrator.h/.cpp.
//!
//! Відмінності від C++:
//! * приймач даних — будь-який `Write` (файл, буфер у тестах); файл
//!   відкривається один раз, кожен рядок записується й скидається одразу;
//! * мітка часу в імені файлу — UTC (без залежності від часових поясів),
//!   формат `_dd-MM-yyyy_hh-mm-ss`, як у C++;
//! * каталог виводу задається (`set_output_dir`), за замовчуванням `../graphs`.

use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use cfg_reader::{ConfigLoader, ConfigReader};

use crate::device::ConfigDirs;

pub struct Registrator {
    tau: f64,
    interval: f64,
    file_name: String,
    output_dir: PathBuf,
    path: Option<PathBuf>,
    sink: Option<Box<dyn Write>>,
    replace_dot_by_comma: bool,
    custom_cfg_dir: String,
}

impl Default for Registrator {
    fn default() -> Self {
        Self::new(0.0)
    }
}

impl Registrator {
    pub fn new(interval: f64) -> Self {
        Self {
            tau: interval,
            interval,
            file_name: "data".into(),
            output_dir: PathBuf::from("../graphs"),
            path: None,
            sink: None,
            replace_dot_by_comma: false,
            custom_cfg_dir: String::new(),
        }
    }

    pub fn set_custom_config_dir(&mut self, dir: &str) {
        self.custom_cfg_dir = dir.to_owned();
    }

    pub fn set_file_name(&mut self, name: &str) {
        self.file_name = name.to_owned();
    }

    pub fn set_interval(&mut self, interval: f64) {
        self.interval = interval;
        self.tau = interval;
    }

    pub fn set_output_dir(&mut self, dir: impl Into<PathBuf>) {
        self.output_dir = dir.into();
    }

    /// Автоматично міняти крапки на коми (для російськомовного Excel)
    pub fn set_replace_dot_by_comma(&mut self, value: bool) {
        self.replace_dot_by_comma = value;
    }

    /// Шлях створеного файлу (після `init`)
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// Прочитати `<filename>.xml`: `dir_path` → `vehicles/<custom_cfg_dir>` → `devices`
    /// (як `Device::read_config`). `true`, якщо конфіг завантажено.
    pub fn read_config(&mut self, filename: &str, dir_path: Option<&Path>, dirs: &ConfigDirs, loader: &dyn ConfigLoader) -> bool {
        let file = format!("{filename}.xml");
        let mut candidates = Vec::with_capacity(3);
        if let Some(dir) = dir_path {
            candidates.push(dir.join(&file));
        }
        if !self.custom_cfg_dir.is_empty() {
            candidates.push(dirs.vehicles.join(&self.custom_cfg_dir).join(&file));
        }
        candidates.push(dirs.devices.join(&file));

        for path in candidates {
            if let Some(cfg) = loader.open(&path) {
                journal::info(&format!("Loaded file: {}", path.display()));
                self.load_configuration(cfg.as_ref());
                return true;
            }
            journal::error(&format!("File {} isn't found", path.display()));
        }
        false
    }

    fn load_configuration(&mut self, cfg: &dyn ConfigReader) {
        const SEC: &str = "Device";
        if let Some(v) = cfg.get_double(SEC, "Interval") {
            self.interval = v;
        }
        self.tau = self.interval;
        if let Some(v) = cfg.get_string(SEC, "FileName") {
            self.file_name = v;
        }
        if let Some(v) = cfg.get_bool(SEC, "ReplaceDotByComma") {
            self.replace_dot_by_comma = v;
        }
    }

    /// Створити файл `<output_dir>/<file_name>_dd-MM-yyyy_hh-mm-ss.txt`
    pub fn init(&mut self) {
        let secs = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
        self.init_with_stamp(&timestamp_utc(secs));
    }

    /// `init` із заданою міткою часу (для відтворюваності)
    pub fn init_with_stamp(&mut self, stamp: &str) {
        let path = self.output_dir.join(format!("{}{}.txt", self.file_name, stamp));
        if let Err(e) = fs::create_dir_all(&self.output_dir) {
            journal::error(&format!("Registrator: cannot create {}: {e}", self.output_dir.display()));
        }
        match File::create(&path) {
            Ok(f) => {
                self.sink = Some(Box::new(f));
                self.path = Some(path);
            }
            Err(e) => journal::error(&format!("Registrator: cannot create {}: {e}", path.display())),
        }
    }

    /// Підставити власний приймач замість файлу
    pub fn init_with_sink(&mut self, sink: Box<dyn Write>) {
        self.sink = Some(sink);
    }

    /// Записати рядок, якщо від попереднього запису минув `interval`.
    /// Лічильник `tau` росте на `dt` при кожному виклику (як у C++).
    pub fn print(&mut self, line: &str, dt: f64) {
        if self.tau >= self.interval {
            if let Some(sink) = self.sink.as_mut() {
                let res = if self.replace_dot_by_comma {
                    writeln!(sink, "{}", line.replace('.', ","))
                } else {
                    writeln!(sink, "{line}")
                };
                if let Err(e) = res.and_then(|_| sink.flush()) {
                    journal::error(&format!("Registrator: write failed: {e}"));
                }
                self.tau = 0.0;
            }
        }
        self.tau += dt;
    }
}

/// `_dd-MM-yyyy_hh-mm-ss` за UNIX-часом (UTC)
pub fn timestamp_utc(secs: u64) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    // цивільна дата за днями від 1970-01-01 (алгоритм Говарда Хіннанта)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let mut y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    if m <= 2 {
        y += 1;
    }
    format!("_{d:02}-{m:02}-{y:04}_{:02}-{:02}-{:02}", rem / 3600, rem % 3600 / 60, rem % 60)
}

#[cfg(test)]
#[path = "registrator_tests.rs"]
mod tests;
