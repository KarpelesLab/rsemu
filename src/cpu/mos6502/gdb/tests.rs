use super::*;

#[test]
fn the_6502_g_packet_is_seven_bytes() {
    assert_eq!(MOS6502.packet_len(), 7);
    assert_eq!(MOS6502.chunk_reach(), 15);
}

/// One single-feature description, pinned whole.
///
/// [`Arch::features`] replaced a single `feature: &str`, and the thing that
/// change could have broken without any other test noticing is the *shape*
/// of the document a one-feature core emits — every core but ARMv7-M. So
/// one of them is written out here in full: byte for byte what the stub
/// sent before the split existed.
#[test]
fn a_single_feature_description_is_the_document_it_always_was() {
    assert_eq!(
        MOS6502.target_xml(),
        "<?xml version=\"1.0\"?>\n\
             <!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n\
             <target version=\"1.0\">\n  \
               <feature name=\"org.rsemu.mos6502\">\n    \
                 <reg name=\"a\" bitsize=\"8\" type=\"int\" regnum=\"0\"/>\n    \
                 <reg name=\"x\" bitsize=\"8\" type=\"int\" regnum=\"1\"/>\n    \
                 <reg name=\"y\" bitsize=\"8\" type=\"int\" regnum=\"2\"/>\n    \
                 <reg name=\"sp\" bitsize=\"8\" type=\"data_ptr\" regnum=\"3\"/>\n    \
                 <reg name=\"p\" bitsize=\"8\" type=\"int\" regnum=\"4\"/>\n    \
                 <reg name=\"pc\" bitsize=\"16\" type=\"code_ptr\" regnum=\"5\"/>\n  \
               </feature>\n\
             </target>\n"
    );
}
