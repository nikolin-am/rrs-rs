use super::*;

const DOC: &str = "\u{feff}<?xml version=\"1.0\" encoding=\"UTF-8\"?>
<!-- коментар -->
<Config>
\t<Vehicle>
\t\t<Length>13.92</Length>
\t\t<NumAxis> 4 </NumAxis>
\t\t<Name>Wagon &amp; Co</Name>
\t\t<Flag>true</Flag>
\t\t<Empty/>
\t\t<Comma>0,5</Comma>
\t\t<Raw><![CDATA[a<b]]></Raw>
\t</Vehicle>
\t<Switch id=\"1\"><Name>00001</Name><bwdPlusTraj>A</bwdPlusTraj></Switch>
\t<Switch><Name>00002</Name><!-- x --><state_fwd>-1</state_fwd></Switch>
</Config>";

#[test]
fn reads_fields_like_cfgreader() {
    let c = XmlConfig::parse(DOC).unwrap();
    assert_eq!(c.get_double("Vehicle", "Length"), Some(13.92));
    assert_eq!(c.get_int("Vehicle", "NumAxis"), Some(4));
    assert_eq!(c.get_string("Vehicle", "Name").as_deref(), Some("Wagon & Co"));
    assert_eq!(c.get_bool("Vehicle", "Flag"), Some(true));
    assert_eq!(c.get_double("Vehicle", "Comma"), Some(0.5));
    assert_eq!(c.get_string("Vehicle", "Empty").as_deref(), Some(""));
    assert_eq!(c.get_string("Vehicle", "Raw").as_deref(), Some("a<b"));
    assert_eq!(c.get_string("Vehicle", "Missing"), None);
    assert_eq!(c.get_string("Nope", "Length"), None);
    assert_eq!(c.get_double("Vehicle", "Name"), None);
}

#[test]
fn first_section_wins_and_sections_lists_all() {
    let c = XmlConfig::parse(DOC).unwrap();
    assert_eq!(c.get_string("Switch", "Name").as_deref(), Some("00001"));
    let sw = c.sections("Switch");
    assert_eq!(sw.len(), 2);
    assert_eq!(sw[1].get_string("Switch", "Name").as_deref(), Some("00002"));
    assert_eq!(sw[1].get_int("anything", "state_fwd"), Some(-1));
    assert_eq!(sw[0].get_string("Switch", "state_fwd"), None);
    assert!(c.sections("Missing").is_empty());
    assert!(sw[0].sections("Switch").is_empty());
}

#[test]
fn rejects_malformed_documents() {
    assert!(XmlConfig::parse("<Config><A></B></Config>").is_err());
    assert!(XmlConfig::parse("<Config><A>").is_err());
    assert!(XmlConfig::parse("<Other/>").is_err());
    assert!(XmlConfig::parse("<Config/><Config/>").is_err());
    assert!(XmlConfig::parse("").is_err());
    assert!(XmlConfig::parse("<Config a=1></Config>").is_err());
}

#[test]
fn loads_files_and_missing_is_false() {
    let path = std::env::temp_dir().join(format!("cfg-xml-{}.xml", std::process::id()));
    std::fs::write(&path, DOC).unwrap();
    let mut c = XmlConfig::default();
    assert!(c.load(&path));
    assert_eq!(c.get_int("Vehicle", "NumAxis"), Some(4));
    assert!(FileLoader.open(&path).is_some());
    std::fs::remove_file(&path).unwrap();
    assert!(!c.load(&path));
    assert!(FileLoader.open(&path).is_none());
}
