use super::*;

#[test]
fn a_real_mode_reset_segment_survives_the_round_trip() {
    // The one that matters most: a 386 resets with a `CS` *selector* of
    // f000 and a cached *base* of ffff0000, which is not expressible as
    // `selector << 4` and is exactly what a naive translation loses.
    let sys = Sys::reset();
    let sregs = sys_to_sregs(&sys);
    assert_eq!(sregs.cs.selector, 0xf000);
    assert_eq!(sregs.cs.base, 0xffff_0000);
    assert_eq!(sregs.cs.limit, 0xffff);
    assert_eq!(sregs.cs.present, 1);
    assert_eq!(sregs.cs.unusable, 0);
    assert_eq!(sregs.cs.s, 1);

    let back = sregs_to_sys(&sregs, &Sys::reset());
    assert_eq!(back.segs[seg::CS as usize], sys.segs[seg::CS as usize]);
    assert_eq!(back.idtr, sys.idtr);
    assert_eq!(back.gdtr, sys.gdtr);
    assert_eq!(back.cr0, sys.cr0);
}

#[test]
fn a_protected_mode_descriptor_round_trips_bit_for_bit() {
    let reg = SegReg {
        selector: 0x0008,
        base: 0x1234_5678_9abc_0000,
        limit: 0xffff_ffff,
        ar: ar::PRESENT
            | ar::S
            | ar::CODE
            | ar::RW
            | ar::ACCESSED
            | ar::DB
            | ar::GRANULAR
            | ar::AVL
            | (2 << ar::DPL_SHIFT),
    };
    let kvm = seg_to_kvm(&reg);
    assert_eq!(kvm.dpl, 2);
    assert_eq!(kvm.g, 1);
    assert_eq!(kvm.db, 1);
    assert_eq!(kvm.avl, 1);
    // Type 0xb: code, readable, accessed.
    assert_eq!(kvm.kind, 0b1011);
    assert_eq!(seg_from_kvm(&kvm), reg);
}

#[test]
fn a_long_mode_code_segment_keeps_its_l_bit() {
    let reg = SegReg {
        selector: 0x0010,
        base: 0,
        limit: 0xffff_ffff,
        ar: ar::PRESENT | ar::S | ar::CODE | ar::RW | ar::ACCESSED | ar::L | ar::GRANULAR,
    };
    let kvm = seg_to_kvm(&reg);
    assert_eq!(kvm.l, 1);
    assert_eq!(kvm.db, 0);
    assert_eq!(seg_from_kvm(&kvm), reg);
}

#[test]
fn a_null_selector_comes_back_unusable() {
    let reg = SegReg::null();
    let kvm = seg_to_kvm(&reg);
    assert_eq!(kvm.present, 0);
    assert_eq!(kvm.unusable, 1);
    assert_eq!(seg_from_kvm(&kvm).ar & ar::PRESENT, 0);
}

#[test]
fn the_general_purpose_file_round_trips() {
    let mut regs = Regs::new();
    regs.rax = 0x0123_4567_89ab_cdef;
    regs.rbx = 2;
    regs.rcx = 3;
    regs.rdx = 4;
    regs.rsi = 5;
    regs.rdi = 6;
    regs.rsp = 7;
    regs.rbp = 8;
    regs.r = [9, 10, 11, 12, 13, 14, 15, 16];
    regs.rip = 0xfff0;
    regs.eflags = 0x0246;

    let kvm = regs_to_kvm(&regs);
    // The UAPI order is rax, rbx, rcx, rdx — not the ModRM one. A
    // transposition here is the classic way to make a guest run garbage,
    // so it is asserted rather than assumed.
    assert_eq!(kvm.rbx, 2);
    assert_eq!(kvm.rcx, 3);
    assert_eq!(kvm.rflags, 0x0246);
    // The selectors come from `kvm_sregs`, so build one that agrees with
    // `regs` and assert the whole struct rather than the numeric half.
    let mut sys = Sys::reset();
    for (i, sel) in [regs.es, regs.cs, regs.ss, regs.ds, regs.fs, regs.gs]
        .into_iter()
        .enumerate()
    {
        sys.segs[i].selector = sel;
    }
    assert_eq!(regs_from_kvm(&kvm, &sys_to_sregs(&sys)), regs);
}

#[test]
fn a_restore_leaves_the_two_copies_of_a_selector_agreeing() {
    // rsemu keeps `CS` in `Regs::cs` *and* in `Sys::segs[CS].selector`, and
    // `X86::set_regs` recomputes the real-mode base from the first. A
    // restore that filled only the second left the core fetching from
    // wherever it had last been reset to — which is the bug this test was
    // written for.
    let mut sys = Sys::reset();
    sys.segs[seg::CS as usize] = SegReg::real_code(0x0000);
    sys.segs[seg::DS as usize] = SegReg::real_data(0x1234);
    let sregs = sys_to_sregs(&sys);
    let regs = regs_from_kvm(&KvmRegs::default(), &sregs);
    assert_eq!(regs.cs, 0x0000, "Regs::cs must follow kvm_sregs.cs");
    assert_eq!(regs.ds, 0x1234);
    assert_eq!(regs.cs, sregs.cs.selector);
    assert_eq!(regs.ds, sregs.ds.selector);
}

#[test]
fn the_segment_registers_are_not_transposed() {
    // Six registers with six distinguishable selectors: a swapped pair
    // here would be invisible in any test that used a uniform state.
    let mut sys = Sys::reset();
    for (i, sel) in [0x10u16, 0x20, 0x30, 0x40, 0x50, 0x60]
        .into_iter()
        .enumerate()
    {
        sys.segs[i] = SegReg::real_data(sel);
    }
    let sregs = sys_to_sregs(&sys);
    assert_eq!(sregs.es.selector, 0x10);
    assert_eq!(sregs.cs.selector, 0x20);
    assert_eq!(sregs.ss.selector, 0x30);
    assert_eq!(sregs.ds.selector, 0x40);
    assert_eq!(sregs.fs.selector, 0x50);
    assert_eq!(sregs.gs.selector, 0x60);
    let back = sregs_to_sys(&sregs, &Sys::reset());
    assert_eq!(back.segs, sys.segs);
}

#[test]
fn the_fs_and_gs_bases_travel_with_their_segments() {
    let mut sys = Sys::reset();
    sys.segs[seg::FS as usize].base = 0x7fff_0000_0000;
    sys.segs[seg::GS as usize].base = 0x7fff_0000_1000;
    let back = sregs_to_sys(&sys_to_sregs(&sys), &Sys::reset());
    assert_eq!(back.fs_base, 0x7fff_0000_0000);
    assert_eq!(back.gs_base, 0x7fff_0000_1000);
}

#[test]
fn the_carried_msrs_round_trip() {
    // The four `SYSCALL` registers plus `KERNEL_GS_BASE`: the set a 64-bit
    // guest loses across an engine switch if this does not work, with the
    // symptom being a kernel entry that jumps to zero. And, since the set
    // widened, every memory-type range too.
    let mut sys = Sys::reset();
    sys.star = 0x0023_0010_0000_0000;
    sys.lstar = 0xffff_8000_0010_0000;
    sys.cstar = 0xffff_8000_0010_1000;
    sys.sfmask = 0x0000_0000_0004_7700;
    sys.kernel_gs_base = 0xffff_8880_0000_0000;
    sys.mtrr_def_type = mtrr::DEF_E | mtrr::DEF_FE | 6;
    // Every register distinguishable from every other, so a transposition
    // in the address arithmetic shows up as a wrong value rather than
    // hiding behind a uniform state.
    for (i, slot) in sys.mtrr_fix.iter_mut().enumerate() {
        *slot = 0x0f00_0000_0000_0000 | i as u64;
    }
    for (i, slot) in sys.mtrr_var.iter_mut().enumerate() {
        *slot = 0x0e00_0000_0000_0000 | i as u64;
    }

    let pairs = msrs_to_kvm(&sys);
    assert_eq!(
        pairs.map(|(index, _)| index),
        CARRIED_MSRS,
        "the order the two functions agree on is the array's"
    );
    let mut back = Sys::reset();
    msrs_from_kvm(&pairs.map(|(_, data)| data), &mut back);
    assert_eq!(back.star, sys.star);
    assert_eq!(back.lstar, sys.lstar);
    assert_eq!(back.cstar, sys.cstar);
    assert_eq!(back.sfmask, sys.sfmask);
    assert_eq!(back.kernel_gs_base, sys.kernel_gs_base);
    assert_eq!(back.mtrr_def_type, sys.mtrr_def_type);
    assert_eq!(back.mtrr_fix, sys.mtrr_fix);
    assert_eq!(back.mtrr_var, sys.mtrr_var);
}

#[test]
fn the_carried_msr_addresses_are_the_ones_the_sdm_names() {
    // The table is generated rather than typed, so what a test can add is
    // that the generator agrees with *Intel SDM* volume 4 Table 2-2. A
    // wrong address here is a `#GP` from the kernel at best and a silently
    // transferred neighbour at worst.
    assert_eq!(MSR_COUNT, 34, "5 syscall + 2 + 11 fixed + 16 variable");
    assert_eq!(
        &CARRIED_MSRS[..7],
        &[
            0xc000_0081,
            0xc000_0082,
            0xc000_0083,
            0xc000_0084,
            0xc000_0102,
            0x1a0,
            0x2ff
        ]
    );
    // The eleven fixed ranges: one 64 KiB, two 16 KiB, eight 4 KiB.
    assert_eq!(
        &CARRIED_MSRS[FIXED_AT..VAR_AT],
        &[
            0x250, 0x258, 0x259, 0x268, 0x269, 0x26a, 0x26b, 0x26c, 0x26d, 0x26e, 0x26f
        ]
    );
    // The eight variable ranges as base/mask pairs at consecutive
    // addresses, which is why `Sys::mtrr_var` is one flat array.
    assert_eq!(CARRIED_MSRS[VAR_AT], 0x200);
    assert_eq!(CARRIED_MSRS[MSR_COUNT - 1], 0x20f);
    // And the read list is the write list plus the counter, in that order,
    // so `carried_of` can take a prefix.
    assert_eq!(&READ_MSRS[..MSR_COUNT], &CARRIED_MSRS);
    assert_eq!(READ_MSRS[TSC_AT], msr::TSC);
}

#[test]
fn misc_enable_carries_what_a_guest_wrote_and_not_what_the_part_is() {
    // The asymmetry `msrs_from_kvm` argues for. A host kernel reports
    // `0x1800` out of reset — bits 11 and 12, *no branch-trace store, no
    // precise event-based sampling* — and this core reports `0x1`. Those
    // describe two different processors, so copying the host's answer in
    // would change what the emulated part claims about itself.
    let mut sys = Sys::reset();
    assert_eq!(sys.misc_enable, misc_enable::RESET);

    // What a hypervisor might hand back: the host's capability bits, plus
    // the one bit a guest really did write (Linux clears the execute-disable
    // lock before it looks for `NX`, and firmware sets it).
    let mut from_hardware = [0u64; MSR_COUNT];
    from_hardware[MISC_AT] = 0x1800 | misc_enable::XD_DISABLE;
    msrs_from_kvm(&from_hardware, &mut sys);
    assert_eq!(
        sys.misc_enable & misc_enable::XD_DISABLE,
        misc_enable::XD_DISABLE,
        "the guest's write crossed"
    );
    assert_eq!(
        sys.misc_enable & 0x1800,
        0,
        "and the host's statement about its own silicon did not"
    );
    assert_eq!(
        sys.misc_enable & misc_enable::FAST_STRINGS,
        0,
        "a writable bit the hypervisor reported clear is cleared here too"
    );

    // The other direction is *not* masked: the accelerator is being told
    // what part it is impersonating.
    let mut ours = Sys::reset();
    ours.misc_enable = misc_enable::RESET | misc_enable::XD_DISABLE;
    assert_eq!(msrs_to_kvm(&ours)[MISC_AT].1, ours.misc_enable);
}

#[test]
fn an_arch_state_carries_the_counter_as_a_value() {
    // `CLAUDE.md`: derived state is never serialized. A hypervisor's TSC
    // *offset* is derived from the value and the host's own counter, so it
    // is meaningless anywhere else; the value is meaningful everywhere.
    // This asserts the type stores the second one — a `u64`, unconditional,
    // rather than an `Option` that says "the other engine cannot use this".
    let cpu = X86::new(crate::cpu::x86::Config::X86_64);
    cpu.set_cycles(0x0000_4200_0000_0000);
    let state = ArchState::from_interpreter(&cpu);
    assert_eq!(state.tsc, 0x0000_4200_0000_0000);

    let far = X86::new(crate::cpu::x86::Config::X86_64);
    state.into_interpreter(&far);
    assert_eq!(
        far.tsc(),
        0x0000_4200_0000_0000,
        "and it lands where this core's RDTSC reads from"
    );
}

#[test]
fn the_debug_registers_round_trip_and_dr4_dr5_are_not_invented() {
    let mut sys = Sys::reset();
    sys.dr = [
        0x1000,
        0x2000,
        0x3000,
        0x4000,
        0,
        0,
        0xffff_0ff0,
        0x0000_0405,
    ];
    let kvm = dregs_to_kvm(&sys);
    assert_eq!(kvm.db, [0x1000, 0x2000, 0x3000, 0x4000]);
    assert_eq!(kvm.dr6, 0xffff_0ff0);
    assert_eq!(kvm.dr7, 0x0000_0405);
    assert_eq!(kvm.flags, 0);

    let mut back = Sys::reset();
    back.dr[4] = 0xdead;
    back.dr[5] = 0xbeef;
    dregs_from_kvm(&kvm, &mut back);
    assert_eq!(back.dr[0..4], sys.dr[0..4]);
    assert_eq!(back.dr[6], sys.dr[6]);
    assert_eq!(back.dr[7], sys.dr[7]);
    // `DR4`/`DR5` are aliases and have no field in `kvm_debugregs`, so a
    // restore must leave whatever was there rather than zeroing it.
    assert_eq!(back.dr[4], 0xdead);
    assert_eq!(back.dr[5], 0xbeef);
}

#[test]
fn the_x87_and_sse_files_round_trip() {
    let mut x87 = X87::new();
    // 2.0 in the extended format: biased exponent 0x4000, integer bit set.
    x87.regs[0] = F80::new(0x4000, 1 << 63);
    x87.regs[1] = F80::ZERO;
    // Registers 0 and 1 hold values; the other six are empty (0b11).
    x87.tag = Tag::Valid.bits() | (Tag::Zero.bits() << 2) | 0xfff0;
    x87.control = 0x027f;
    x87.status = 0x3800;
    x87.last_ip = 0x0000_1234_5678_9abc;
    x87.last_dp = 0x0000_0000_dead_beef;
    x87.last_op = 0x1d9;
    x87.last_cs = 0x0008;
    x87.last_ds = 0x0010;

    let mut sse = Sse::new();
    for (i, reg) in sse.xmm.iter_mut().enumerate() {
        *reg = [
            0x0101_0101_0101_0100 + i as u64,
            0x0202_0202_0202_0200 + i as u64,
        ];
    }
    sse.mxcsr = 0x1f80;

    let kvm = fpu_to_kvm(&x87, &sse);
    assert_eq!(kvm.ftwx & 1, 1, "register 0 holds a value");
    assert_eq!(kvm.ftwx & 2, 2, "and so does register 1, which holds zero");
    assert_eq!(kvm.ftwx & 0xfc, 0, "the other six are empty");

    let (back87, backsse) = fpu_from_kvm(&kvm, &x87);
    assert_eq!(back87.regs, x87.regs);
    assert_eq!(
        back87.tag, x87.tag,
        "the abridged word rebuilds the full one"
    );
    assert_eq!(back87.control, x87.control);
    assert_eq!(back87.status, x87.status);
    assert_eq!(back87.last_ip, x87.last_ip);
    assert_eq!(back87.last_dp, x87.last_dp);
    assert_eq!(back87.last_op, x87.last_op);
    assert_eq!(backsse, sse);
}

#[test]
fn a_tag_that_disagrees_with_its_register_is_corrected_the_way_fxrstor_does() {
    // The one place the translation is deliberately lossy: `FXSAVE` keeps
    // one bit per register, so *valid* against *zero* against *special* is
    // recomputed from the encoding rather than carried. A tag word that
    // lied about its register comes back telling the truth — which is what
    // the hardware does, and worth a test because it looks like a bug.
    let mut x87 = X87::new();
    x87.regs[0] = F80::ZERO;
    x87.tag = Tag::Valid.bits(); // claims a normal number, holds zero
    let (back, _) = fpu_from_kvm(&fpu_to_kvm(&x87, &Sse::new()), &x87);
    assert_eq!(Tag::from_bits(back.tag), Tag::Zero);
}

#[test]
fn an_empty_register_keeps_its_bits() {
    // An empty x87 register still holds an encoding, and `FXSAVE` writes
    // it. Zeroing it on the way back would be visible to a guest that
    // pops a register and then reloads the file.
    let mut x87 = X87::new();
    x87.regs[3] = F80::new(0x4000, 1 << 63);
    x87.tag = 0xffff; // every register empty
    let (back, _) = fpu_from_kvm(&fpu_to_kvm(&x87, &Sse::new()), &x87);
    assert_eq!(back.tag, 0xffff);
    assert_eq!(back.regs[3], x87.regs[3]);
}

#[test]
fn cr8_reaches_a_local_apic_the_only_way_a_device_can_be_reached() {
    // The structural gap, closed as far as it can be: `CR8` is the local
    // APIC's task-priority register, the APIC is a device, and a device is
    // reached through the address space its registers are mapped into.
    use crate::core::space::{
        AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region,
    };
    use crate::core::sync::Mutex;
    use alloc::sync::Arc;

    #[derive(Debug, Default)]
    struct FakeApic {
        tpr: Mutex<u32>,
    }
    impl MemOps for FakeApic {
        fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
            let value = if offset == APIC_TPR {
                *self.tpr.lock()
            } else {
                0
            };
            for (i, b) in dst.iter_mut().enumerate() {
                *b = (value >> (8 * i)) as u8;
            }
            Ok(())
        }
        fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
            if offset == APIC_TPR {
                let mut value = 0u32;
                for (i, b) in src.iter().enumerate() {
                    value |= u32::from(*b) << (8 * i);
                }
                *self.tpr.lock() = value;
            }
            Ok(())
        }
        fn constraints(&self) -> AccessConstraints {
            AccessConstraints::ANY
        }
    }

    let apic = Arc::new(FakeApic::default());
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(
            Arc::new(Region::io(
                "lapic",
                0x1000,
                Arc::clone(&apic) as Arc<dyn MemOps>,
            )),
            0xfee0_0000,
        )
        .expect("map the APIC page");

    tpr_through_space(&space, 0xfee0_0000, 0x0b).expect("write TPR");
    assert_eq!(*apic.tpr.lock(), 0xb0, "CR8 is the top nibble of the TPR");
    assert_eq!(tpr_from_space(&space, 0xfee0_0000).expect("read TPR"), 0x0b);
}

#[test]
fn an_overlay_of_the_events_keeps_what_the_kernel_owns() {
    // The shape of the bug this guards: a wholesale write would replace
    // the pending exception and the blocked `NMI` with zeros, because the
    // interpreter has no field for either. What the flags field says is
    // *take these members from me*, so the three the kernel keeps live are
    // expressed by clearing their bits rather than by copying values.
    let mut ev = KvmVcpuEvents {
        flags: events::VCPUEVENT_VALID_SHADOW
            | events::VCPUEVENT_VALID_NMI_PENDING
            | events::VCPUEVENT_VALID_SMM
            | events::VCPUEVENT_VALID_PAYLOAD,
        ..Default::default()
    };
    ev.nmi.pending = 1;
    ev.nmi.masked = 1;
    ev.exception.injected = 1;
    ev.exception.nr = 14;
    ev.smi.smm = 1;

    overlay_events(true, &mut ev);
    assert_eq!(ev.interrupt.shadow, SHADOW_INTO_HARDWARE);
    assert!(ev.shadow_valid(), "the shadow is what this transfer is for");
    assert_eq!(
        ev.flags & events::VCPUEVENT_VALID_NMI_PENDING,
        0,
        "an emulated core has no pending-NMI field, so the kernel keeps its own"
    );
    assert_eq!(ev.flags & events::VCPUEVENT_VALID_SMM, 0);
    assert_ne!(
        ev.flags & events::VCPUEVENT_VALID_PAYLOAD,
        0,
        "the payload flag came from the kernel and goes back to it"
    );
    assert_eq!(ev.nmi.masked, 1, "and the values themselves are untouched");
    assert_eq!(ev.exception.nr, 14);

    overlay_events(false, &mut ev);
    assert_eq!(ev.interrupt.shadow, 0);
}

#[test]
fn a_host_that_does_not_report_the_shadow_is_not_told_one() {
    // No `KVM_CAP_INTR_SHADOW` means the kernel leaves the valid bit clear
    // on the way out, and writing the field back would be writing a byte
    // it has said it does not read.
    let mut ev = KvmVcpuEvents::default();
    overlay_events(true, &mut ev);
    assert_eq!(ev.interrupt.shadow, 0);
    assert!(!ev.interrupt_shadow());
}

#[test]
fn the_msrs_kvm_does_not_report_are_kept_from_the_base() {
    // The documented gap: `LSTAR` and friends are MSRs and are not in
    // `kvm_sregs`, so a restore must not zero them.
    let mut base = Sys::reset();
    base.lstar = 0xffff_8000_0010_0000;
    base.dr[7] = 0x400;
    let restored = sregs_to_sys(&sys_to_sregs(&Sys::reset()), &base);
    assert_eq!(restored.lstar, 0xffff_8000_0010_0000);
    assert_eq!(restored.dr[7], 0x400);
}
