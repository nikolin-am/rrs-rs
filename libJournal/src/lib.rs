//! Мінімальний журнал повідомлень. Аналог `Journal::instance()->info/error`
//! з libJournal RRS. Пише в stderr; за потреби заміни на свій бекенд.

pub fn info(msg: &str) {
    eprintln!("[INFO] {msg}");
}

pub fn warning(msg: &str) {
    eprintln!("[WARN] {msg}");
}

pub fn error(msg: &str) {
    eprintln!("[ERROR] {msg}");
}
