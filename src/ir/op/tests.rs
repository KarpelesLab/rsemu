use super::*;

#[test]
fn opcodes_name_themselves() {
    assert_eq!(Opcode::ADDC.name(), "addc");
    assert_eq!(Opcode::LOOKUP_AND_GOTO.name(), "lookup_and_goto");
    // An op from outside the defined set is not a panic: the whole point
    // of the extensible-enum pattern is that a later frontend can carry
    // one through code that predates it.
    assert_eq!(Opcode(0xfff).name(), "unknown");
}

#[test]
fn terminators_and_effects_are_disjoint_from_pure_arithmetic() {
    assert!(Opcode::EXIT_TB.is_terminator());
    assert!(!Opcode::ADD.is_terminator());
    assert!(!Opcode::ADD.has_side_effect());
    assert!(Opcode::ST.has_side_effect());
    assert!(Opcode::CHARGE.has_side_effect());
    assert!(Opcode::INSN_START.has_side_effect());
    // Every atomic read-modify-write, by range rather than one at a time.
    for op in [
        Opcode::FETCH_ADD,
        Opcode::FETCH_XOR,
        Opcode::FETCH_SMIN,
        Opcode::FETCH_UMAX,
    ] {
        assert!(op.has_side_effect(), "{op} must not be eliminable");
    }
    // A plain load is eliminable; a volatile one is the MemOp's business.
    assert!(!Opcode::LD.has_side_effect());
}

#[test]
fn every_condition_has_its_negation_in_the_set() {
    // A side exit branches over itself on the *negation* of the guest's
    // branch, so a condition whose negation were missing would force a
    // frontend to swap the operands and get the signedness wrong.
    for cond in [
        Cond::Eq,
        Cond::Ne,
        Cond::LtS,
        Cond::LeS,
        Cond::GtS,
        Cond::GeS,
        Cond::LtU,
        Cond::LeU,
        Cond::GtU,
        Cond::GeU,
    ] {
        assert_ne!(cond.invert(), cond);
        assert_eq!(cond.invert().invert(), cond);
    }
    assert_eq!(Cond::LtS.invert(), Cond::GeS);
    assert_eq!(Cond::GtU.invert(), Cond::LeU);
}

#[test]
fn a_store_descriptor_differs_from_a_load_only_in_kind() {
    let ld = MemOp::load(Width::U16);
    let st = MemOp::store(Width::U16);
    assert_eq!(ld.kind, AccessKind::Load);
    assert_eq!(st.kind, AccessKind::Store);
    assert_eq!(ld.size, st.size);
    assert!(!ld.volatile);
}
