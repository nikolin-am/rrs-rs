//! Інтерфейс читання конфігів пристроїв. Аналог `CfgReader` RRS.
//! Реалізація (XML-парсер) підключається окремо.

use std::path::Path;

pub trait ConfigReader {
    fn load(&mut self, path: &Path) -> bool;
    fn get_string(&self, section: &str, field: &str) -> Option<String>;
    fn get_int(&self, section: &str, field: &str) -> Option<i32>;
    fn get_double(&self, section: &str, field: &str) -> Option<f64>;

    /// Усі секції з іменем `section` (`getFirstSection`/`getNextSection`).
    /// Кожен повернений читач відповідає за поля однієї секції, ім'я секції в
    /// його `get_*` не враховується. За замовчуванням секцій немає.
    fn sections(&self, _section: &str) -> Vec<Box<dyn ConfigReader>> {
        Vec::new()
    }

    /// `getBool`: "true"/"1" → true, "false"/"0" → false
    fn get_bool(&self, section: &str, field: &str) -> Option<bool> {
        match self.get_string(section, field)?.trim().to_ascii_lowercase().as_str() {
            "true" | "1" => Some(true),
            "false" | "0" => Some(false),
            _ => None,
        }
    }
}

/// Відкриває конфіги за шляхом. Потрібен там, де об'єкт читає кілька файлів
/// і працює через `dyn` (Vehicle: основний конфіг, опір руху, зчеплення).
/// У C++ це просто `CfgReader cfg; cfg.load(path)` у кожному місці.
pub trait ConfigLoader {
    fn open(&self, path: &Path) -> Option<Box<dyn ConfigReader>>;
}

/// Завантажувач для будь-якого `ConfigReader + Default`
pub struct ReaderLoader<R>(std::marker::PhantomData<R>);

impl<R> Default for ReaderLoader<R> {
    fn default() -> Self {
        Self(std::marker::PhantomData)
    }
}

impl<R: ConfigReader + Default + 'static> ConfigLoader for ReaderLoader<R> {
    fn open(&self, path: &Path) -> Option<Box<dyn ConfigReader>> {
        let mut cfg = R::default();
        cfg.load(path).then(|| Box::new(cfg) as Box<dyn ConfigReader>)
    }
}

/// Замикання як завантажувач (зручно для тестів із конфігами в пам'яті)
impl<F> ConfigLoader for F
where
    F: Fn(&Path) -> Option<Box<dyn ConfigReader>>,
{
    fn open(&self, path: &Path) -> Option<Box<dyn ConfigReader>> {
        self(path)
    }
}
