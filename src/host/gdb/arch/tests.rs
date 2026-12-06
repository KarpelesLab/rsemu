use super::*;

#[test]
fn every_map_still_matches_the_class_it_describes() {
    for arch in all() {
        assert!(
            arch.check(),
            "{}: the register map was written against state version {} but the class \
                 is at version {}. Re-read that core's `save` and move the offsets.",
            arch.class.name,
            arch.verified_version,
            arch.class.version
        );
    }
}

#[test]
fn no_map_has_a_duplicate_name_or_an_out_of_range_pc() {
    for arch in all() {
        assert!(arch.pc < arch.regs.len(), "{}", arch.class.name);
        assert_eq!(
            arch.regs[arch.pc].ty,
            RegType::CodePtr,
            "{}: the register named as the pc is not typed as one",
            arch.class.name
        );
        for (i, reg) in arch.regs.iter().enumerate() {
            assert!(
                !arch.regs[..i].iter().any(|other| other.name == reg.name),
                "{}: two registers named `{}`",
                arch.class.name,
                reg.name
            );
            assert!(
                // Ten is the x87 extended-precision width, which gdb's
                // `i387_ext` is and nothing else in the tree is.
                matches!(reg.bytes, 1 | 2 | 4 | 8 | 10),
                "{}: `{}` is {} bytes wide",
                arch.class.name,
                reg.name,
                reg.bytes
            );
        }
    }
}

/// A feature span that does not start where the last one ended, or that
/// starts past the end of the map, silently drops registers out of the
/// description: `target_xml` walks `first..next.first`, so a gap is
/// registers no feature declares and GDB never sees.
#[test]
fn every_feature_span_covers_the_map_exactly_once() {
    for arch in all() {
        let (first, rest) = arch
            .features
            .split_first()
            .unwrap_or_else(|| panic!("{}: no features at all", arch.class.name));
        assert_eq!(
            first.first, 0,
            "{}: the first feature starts at register {}",
            arch.class.name, first.first
        );
        let mut previous = first.first;
        for feature in rest {
            assert!(
                feature.first > previous,
                "{}: `{}` starts at {}, which is not past the feature before it",
                arch.class.name,
                feature.name,
                feature.first
            );
            previous = feature.first;
        }
        assert!(
            previous < arch.regs.len(),
            "{}: a feature starts at {previous}, past the {} registers there are",
            arch.class.name,
            arch.regs.len()
        );
        // And every register is in exactly one of them.
        for (i, reg) in arch.regs.iter().enumerate() {
            assert!(
                arch.feature_of(i).is_some(),
                "{}: `{}` is in no feature",
                arch.class.name,
                reg.name
            );
        }
    }
}

#[test]
fn the_generated_description_names_every_register_once() {
    for arch in all() {
        let xml = arch.target_xml();
        assert!(xml.starts_with("<?xml"), "{}", arch.class.name);
        for feature in arch.features {
            assert!(
                xml.contains(&format!("<feature name=\"{}\">", feature.name)),
                "{}: no `{}` element",
                arch.class.name,
                feature.name
            );
        }
        for (i, reg) in arch.regs.iter().enumerate() {
            let expect = format!(
                "<reg name=\"{}\" bitsize=\"{}\" type=\"{}\" regnum=\"{}\"/>",
                reg.name,
                reg.bytes * 8,
                reg.ty.as_str(),
                i
            );
            assert!(
                xml.contains(&expect),
                "{}: missing {expect}",
                arch.class.name
            );
        }
    }
}

/// The sentinel and the hook have to agree about which registers are
/// which.
///
/// `MachineTarget::write_registers` reads the sentinel to decide what to
/// defer and the hook to decide what to write, so a register marked one
/// way and answered the other would be written twice or not at all. This
/// is the only place the two are compared, and it is cheap.
#[test]
fn the_computed_marker_and_the_hook_name_the_same_registers() {
    for arch in all() {
        let Some(hook) = arch.computed else {
            for reg in arch.regs {
                assert_ne!(
                    reg.offset,
                    RegDesc::COMPUTED,
                    "{}: `{}` is marked computed but the map has no hook",
                    arch.class.name,
                    reg.name
                );
            }
            continue;
        };
        // A chunk of the minimum length, all zeroes: enough for the hooks
        // to decide whether a register is theirs, which is all this asks.
        let chunk = vec![0u8; hook.reach];
        for (i, reg) in arch.regs.iter().enumerate() {
            let mut out = Vec::new();
            let owned = (hook.read)(&chunk, i, &mut out) != Access::Slice;
            assert_eq!(
                owned,
                reg.offset == RegDesc::COMPUTED,
                "{}: `{}` is marked {} but the hook says {}",
                arch.class.name,
                reg.name,
                if reg.offset == RegDesc::COMPUTED {
                    "computed"
                } else {
                    "a plain slice"
                },
                if owned { "it owns it" } else { "it does not" }
            );
            if owned {
                assert_eq!(out.len(), reg.bytes, "{}: `{}`", arch.class.name, reg.name);
            }
        }
        for index in hook.selects {
            assert!(
                arch.regs
                    .get(*index)
                    .is_some_and(|r| r.offset == RegDesc::COMPUTED),
                "{}: `selects` names register {index}, which is not a computed one",
                arch.class.name
            );
        }
    }
}

#[cfg(feature = "cpu-arm-a64")]
#[test]
fn the_aarch64_g_packet_is_gdbs_own_layout() {
    // 31 * 8 + sp + pc + a four-byte cpsr, which is what GDB's AArch64
    // gdbarch expects of `org.gnu.gdb.aarch64.core`.
    assert_eq!(A64.packet_len(), 268);
    assert_eq!(A64.regs[31].name, "sp");
    assert_eq!(A64.regs[A64.pc].name, "pc");
    assert_eq!(A64.regs[33].name, "cpsr");
    // The chunk has to be long enough for the fields behind the exclusive
    // monitor even when the monitor is disarmed and they are at their
    // lowest offsets.
    assert_eq!(A64.chunk_reach(), a64_layout::MIN_REACH);
}

#[cfg(feature = "cpu-w65c816")]
#[test]
fn the_65816_map_reads_its_own_snapshot() {
    use crate::core::device::Device;
    use crate::core::state::{MachineShape, Migrations, Source, StateReader, StateWriter};
    use crate::cpu::w65c816::{CLASS, Regs, W65c816};

    assert_eq!(W65C816.packet_len(), 18);
    assert!(W65C816.check());
    let cpu = W65c816::new();
    cpu.set_regs(Regs {
        a: 0x1122,
        x: 0x3344,
        y: 0x5566,
        s: 0x7788,
        d: 0x99aa,
        pc: 0xbbcc,
        pbr: 0xdd,
        dbr: 0xee,
        p: 0x0f,
        e: false,
    });
    let mut shape = MachineShape::new();
    shape.add_device("cpu", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    cpu.save(&mut w.chunk("cpu", CLASS.name, CLASS.version).unwrap())
        .unwrap();
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cpu", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    let mut rd = chunk.reader();
    let n = rd.remaining();
    let raw = rd.take(n).unwrap();
    let reg = |i: usize| {
        let r = &W65C816.regs[i];
        let bytes = match W65C816.read_computed(raw, i) {
            Some(v) => v.expect("readable"),
            None => raw[r.offset..r.offset + r.bytes].to_vec(),
        };
        let mut v = 0u64;
        for (k, b) in bytes.iter().enumerate() {
            v |= u64::from(*b) << (8 * k);
        }
        v
    };
    assert_eq!(
        (0..10).map(reg).collect::<Vec<_>>(),
        [
            0x1122, 0x3344, 0x5566, 0x7788, 0x99aa, 0xddbbcc, 0xdd, 0xee, 0x0f, 0
        ]
    );
    let mut patched = raw.to_vec();
    assert_eq!(
        W65C816.write_computed(&mut patched, 5, &[0x34, 0x12, 0x7e, 0]),
        Some(true)
    );
    assert_eq!(&patched[10..13], &[0x34, 0x12, 0x7e]);
    assert_eq!(
        W65C816.write_computed(&mut patched, 5, &[0, 0, 0, 1]),
        Some(false),
        "no 65C816 address has a fourth byte"
    );
}

#[cfg(feature = "cpu-mos6502")]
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
#[cfg(feature = "cpu-mos6502")]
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

/// The split description, which is the whole point of [`Feature`].
#[cfg(feature = "cpu-arm-v7m")]
#[test]
fn the_m_profile_description_has_two_features_and_keeps_one_numbering() {
    let xml = V7M.target_xml();
    let profile = xml
        .find("<feature name=\"org.gnu.gdb.arm.m-profile\">")
        .expect("the core feature");
    let system = xml
        .find("<feature name=\"org.gnu.gdb.arm.m-system\">")
        .expect("the system feature");
    assert!(profile < system, "the core feature comes first");
    // `xpsr` is the last register of the core feature and `msp` the first
    // of the system one, and the numbering runs straight through: GDB
    // numbers by `regnum`, not by feature.
    assert!(xml.contains("<reg name=\"xpsr\" bitsize=\"32\" type=\"int\" regnum=\"16\"/>"));
    assert!(xml.contains("<reg name=\"msp\" bitsize=\"32\" type=\"data_ptr\" regnum=\"17\"/>"));
    assert!(xml.contains("<reg name=\"control\" bitsize=\"32\" type=\"int\" regnum=\"22\"/>"));
    assert_eq!(V7M.feature_of(16), Some("org.gnu.gdb.arm.m-profile"));
    assert_eq!(V7M.feature_of(17), Some("org.gnu.gdb.arm.m-system"));
    assert_eq!(V7M.feature_of(23), None);
    // Twenty-three words: seventeen in the core feature and six in the
    // system one, which is what the `g` packet is once the description
    // declares them.
    assert_eq!(V7M.packet_len(), 92);
}
