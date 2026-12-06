use super::*;

#[test]
fn every_mapped_name_is_a_key() {
    for (_, name) in MAP {
        assert!(tab::key(name).is_some(), "{name}");
    }
}
