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

/// The umbrella's list and the composed catalog's hooks are the same set, in
/// the same order per class — so a stub handed either serves the same maps.
#[test]
fn the_composed_catalog_registers_every_map_this_list_has() {
    let catalog = crate::machine::catalog::compose().expect("the catalog composes");
    let registered = catalog.hooks().gdb_arches();
    assert_eq!(registered.len(), all().len());
    for arch in all() {
        assert!(
            registered.iter().any(|r| core::ptr::eq(*r, *arch)),
            "{} is not registered by its core",
            arch.class.name
        );
        assert!(core::ptr::eq(
            crate::core::debug::for_class(registered, arch.class.name).unwrap(),
            for_class(arch.class.name).unwrap()
        ));
        for bits in [
            None,
            Some(16),
            Some(20),
            Some(32),
            Some(33),
            Some(48),
            Some(64),
        ] {
            assert!(core::ptr::eq(
                crate::core::debug::for_cpu(registered, arch.class.name, bits).unwrap(),
                for_cpu(arch.class.name, bits).unwrap()
            ));
        }
    }
}

/// `cpu.x86`'s two views, chosen by the width of the space as they always
/// were: the 64-bit one only past thirty-two bits.
#[cfg(feature = "cpu-x86")]
#[test]
fn the_x86_view_follows_the_address_space() {
    for bits in [None, Some(16), Some(20), Some(32)] {
        assert!(
            core::ptr::eq(for_cpu("cpu.x86", bits).unwrap(), &I386),
            "{bits:?}"
        );
    }
    for bits in [Some(33), Some(36), Some(48), Some(64)] {
        assert!(
            core::ptr::eq(for_cpu("cpu.x86", bits).unwrap(), &AMD64),
            "{bits:?}"
        );
    }
    assert!(core::ptr::eq(for_class("cpu.x86").unwrap(), &I386));
}
