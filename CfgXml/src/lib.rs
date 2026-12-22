//! Читач XML-конфігів RRS: `<Config><Section><field>текст</field></Section></Config>`.
//!
//! Це не повноцінний XML-парсер: підтримано те, що є в конфігах RRS —
//! prolog, коментарі, CDATA, атрибути (ігноруються), самозакриті теги й
//! п'ять стандартних сутностей. Семантика збігається з `CfgReader`:
//! корінь має бути `Config`, `get_*(section, field)` бере перший
//! збіг секції й у ній перше поле.

use std::path::Path;

use cfg_reader::{ConfigLoader, ConfigReader};

#[derive(Debug, Clone, Default, PartialEq)]
struct Element {
    name: String,
    text: String,
    children: Vec<Element>,
}

impl Element {
    fn child(&self, name: &str) -> Option<&Element> {
        self.children.iter().find(|c| c.name == name)
    }
}

/// Прочитаний конфіг. `Default` — порожній (нічого не знайде).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct XmlConfig {
    root: Element,
    /// Читач однієї секції (результат `sections()`): ім'я секції не враховується
    is_section: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub struct XmlError(pub String);

impl XmlConfig {
    pub fn parse(text: &str) -> Result<Self, XmlError> {
        let root = Parser { s: text.as_bytes(), src: text, pos: 0 }.document()?;
        if root.name != "Config" {
            return Err(XmlError(format!("root element is <{}>, expected <Config>", root.name)));
        }
        Ok(Self { root, is_section: false })
    }

    fn field(&self, section: &str, field: &str) -> Option<&Element> {
        if self.is_section {
            self.root.child(field)
        } else {
            self.root.child(section)?.child(field)
        }
    }
}

impl ConfigReader for XmlConfig {
    fn load(&mut self, path: &Path) -> bool {
        match std::fs::read_to_string(path).map_err(|e| XmlError(e.to_string())).and_then(|t| Self::parse(&t)) {
            Ok(cfg) => {
                *self = cfg;
                true
            }
            Err(_) => false,
        }
    }

    fn get_string(&self, section: &str, field: &str) -> Option<String> {
        self.field(section, field).map(|e| e.text.clone())
    }

    fn get_int(&self, section: &str, field: &str) -> Option<i32> {
        let t = self.field(section, field)?.text.trim().to_owned();
        t.parse::<i32>().ok().or_else(|| t.parse::<f64>().ok().map(|v| v as i32))
    }

    fn get_double(&self, section: &str, field: &str) -> Option<f64> {
        // RRS допускає і крапку, і кому в дробах
        self.field(section, field)?.text.trim().replace(',', ".").parse().ok()
    }

    fn sections(&self, section: &str) -> Vec<Box<dyn ConfigReader>> {
        if self.is_section {
            return Vec::new();
        }
        self.root
            .children
            .iter()
            .filter(|c| c.name == section)
            .map(|c| Box::new(XmlConfig { root: c.clone(), is_section: true }) as Box<dyn ConfigReader>)
            .collect()
    }
}

/// Завантажувач файлів з диска
#[derive(Debug, Default, Clone, Copy)]
pub struct FileLoader;

impl ConfigLoader for FileLoader {
    fn open(&self, path: &Path) -> Option<Box<dyn ConfigReader>> {
        let mut cfg = XmlConfig::default();
        cfg.load(path).then(|| Box::new(cfg) as Box<dyn ConfigReader>)
    }
}

//------------------------------------------------------------------------------
// Розбір
//------------------------------------------------------------------------------
struct Parser<'a> {
    s: &'a [u8],
    src: &'a str,
    pos: usize,
}

type Res<T> = Result<T, XmlError>;

impl Parser<'_> {
    fn err<T>(&self, msg: &str) -> Res<T> {
        Err(XmlError(format!("{msg} at byte {}", self.pos)))
    }

    fn rest(&self) -> &str {
        &self.src[self.pos..]
    }

    fn skip_ws(&mut self) {
        while self.pos < self.s.len() && self.s[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    /// Пропустити prolog, коментарі та інструкції до наступного тегу
    fn skip_misc(&mut self) -> Res<()> {
        loop {
            self.skip_ws();
            let r = self.rest();
            if r.starts_with("<?") {
                match r.find("?>") {
                    Some(i) => self.pos += i + 2,
                    None => return self.err("unterminated <? ?>"),
                }
            } else if r.starts_with("<!--") {
                match r.find("-->") {
                    Some(i) => self.pos += i + 3,
                    None => return self.err("unterminated comment"),
                }
            } else if r.starts_with("<!") && !r.starts_with("<![CDATA[") {
                match r.find('>') {
                    Some(i) => self.pos += i + 1,
                    None => return self.err("unterminated <!"),
                }
            } else {
                return Ok(());
            }
        }
    }

    fn document(mut self) -> Res<Element> {
        // BOM
        if self.rest().starts_with('\u{feff}') {
            self.pos += 3;
        }
        self.skip_misc()?;
        let root = self.element()?;
        self.skip_misc()?;
        if self.pos < self.s.len() {
            return self.err("content after root element");
        }
        Ok(root)
    }

    fn name(&mut self) -> Res<String> {
        let start = self.pos;
        while self.pos < self.s.len() {
            let c = self.s[self.pos];
            if c.is_ascii_whitespace() || matches!(c, b'>' | b'/' | b'=') {
                break;
            }
            self.pos += 1;
        }
        if start == self.pos {
            return self.err("empty name");
        }
        Ok(self.src[start..self.pos].to_owned())
    }

    fn element(&mut self) -> Res<Element> {
        if self.s.get(self.pos) != Some(&b'<') {
            return self.err("expected '<'");
        }
        self.pos += 1;
        let mut el = Element { name: self.name()?, ..Element::default() };
        // атрибути (ігноруються)
        loop {
            self.skip_ws();
            match self.s.get(self.pos) {
                Some(b'/') => {
                    if self.s.get(self.pos + 1) != Some(&b'>') {
                        return self.err("expected '/>'");
                    }
                    self.pos += 2;
                    return Ok(el);
                }
                Some(b'>') => {
                    self.pos += 1;
                    break;
                }
                Some(_) => {
                    self.name()?;
                    self.skip_ws();
                    if self.s.get(self.pos) == Some(&b'=') {
                        self.pos += 1;
                        self.skip_ws();
                        let Some(&q) = self.s.get(self.pos).filter(|c| matches!(c, b'"' | b'\'')) else {
                            return self.err("expected quote");
                        };
                        self.pos += 1;
                        match self.s[self.pos..].iter().position(|&c| c == q) {
                            Some(i) => self.pos += i + 1,
                            None => return self.err("unterminated attribute"),
                        }
                    }
                }
                None => return self.err("unexpected end in tag"),
            }
        }
        // вміст
        loop {
            let r = self.rest();
            if r.is_empty() {
                return self.err("unexpected end, missing </>");
            }
            if r.starts_with("</") {
                self.pos += 2;
                let close = self.name()?;
                self.skip_ws();
                if self.s.get(self.pos) != Some(&b'>') {
                    return self.err("expected '>'");
                }
                self.pos += 1;
                if close != el.name {
                    return self.err(&format!("</{close}> closes <{}>", el.name));
                }
                return Ok(el);
            } else if r.starts_with("<!--") {
                match r.find("-->") {
                    Some(i) => self.pos += i + 3,
                    None => return self.err("unterminated comment"),
                }
            } else if r.starts_with("<![CDATA[") {
                match r.find("]]>") {
                    Some(i) => {
                        el.text.push_str(&r[9..i]);
                        self.pos += i + 3;
                    }
                    None => return self.err("unterminated CDATA"),
                }
            } else if r.starts_with('<') {
                let child = self.element()?;
                el.children.push(child);
            } else {
                let end = r.find('<').unwrap_or(r.len());
                el.text.push_str(&decode_entities(&r[..end]));
                self.pos += end;
            }
        }
    }
}

fn decode_entities(s: &str) -> String {
    if !s.contains('&') {
        return s.to_owned();
    }
    s.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&")
}

#[cfg(test)]
mod tests;
