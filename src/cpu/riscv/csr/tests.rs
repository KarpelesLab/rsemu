use super::*;

fn csrs() -> Csrs {
    Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES)
}

#[test]
fn reset_starts_in_machine_mode_with_a_64_bit_misa() {
    let c = csrs();
    assert_eq!(c.priv_mode, Priv::Machine);
    assert_eq!(c.misa() >> 62, 2, "MXL must say 64-bit");
    // "imafdcsu"
    for letter in ['i', 'm', 'a', 'f', 'd', 'c', 's', 'u'] {
        let bit = 1u64 << (letter as u32 - 'a' as u32);
        assert_ne!(c.misa() & bit, 0, "misa is missing {letter}");
    }
}

#[test]
fn read_only_csrs_reject_writes() {
    let mut c = csrs();
    assert!(c.read(num::MHARTID, 0).is_some());
    assert!(c.write(num::MHARTID, 1).is_none());
    assert!(c.read(num::CYCLE, 0).is_some());
    assert!(c.write(num::CYCLE, 1).is_none());
}

#[test]
fn privilege_gates_the_machine_registers() {
    let mut c = csrs();
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(num::MSTATUS, 0).is_none());
    assert!(c.write(num::MSTATUS, 0).is_none());
    assert!(c.read(num::SSTATUS, 0).is_some());
    c.priv_mode = Priv::User;
    assert!(c.read(num::SSTATUS, 0).is_none());
}

#[test]
fn sstatus_is_a_masked_view_of_mstatus() {
    let mut c = csrs();
    c.write(num::MSTATUS, status::MIE | status::SIE | status::MPP)
        .unwrap();
    let s = c.read(num::SSTATUS, 0).unwrap();
    assert_ne!(s & status::SIE, 0);
    assert_eq!(s & status::MIE, 0, "MIE is not visible in sstatus");
    assert_eq!(s & status::MPP, 0, "MPP is not visible in sstatus");
    // Writing sstatus must not disturb the machine-only fields.
    c.write(num::SSTATUS, 0).unwrap();
    assert_ne!(c.mstatus & status::MIE, 0);
    assert_eq!(c.mstatus & status::SIE, 0);
}

#[test]
fn sie_and_sip_are_filtered_through_mideleg() {
    let mut c = csrs();
    c.write(num::MIDELEG, irq::SSI | irq::STI).unwrap();
    c.write(num::MIE, irq::ALL).unwrap();
    let sie = c.read(num::SIE, 0).unwrap();
    assert_eq!(sie, irq::SSI | irq::STI);
    // A supervisor write can only reach the delegated bits.
    c.priv_mode = Priv::Supervisor;
    c.write(num::SIE, 0).unwrap();
    assert_eq!(c.mie & (irq::SSI | irq::STI), 0);
    assert_ne!(c.mie & irq::MEI, 0, "the machine bits survive");
}

#[test]
fn mip_writes_reach_the_lines_not_the_csr_file() {
    let mut c = csrs();
    let out = c.write(num::MIP, irq::SSI | irq::MEI).unwrap().unwrap();
    // Only the supervisor bits are writable; MEIP belongs to the platform.
    assert_eq!(out.mask, irq::S_MASK);
    let lines = Lines::default();
    lines.write(out);
    assert_eq!(lines.pending(), irq::SSI);
}

/// The controller's supervisor line and the software `SEIP` bit are two
/// pieces of state, and a snapshot carries both — as does one taken
/// before they were told apart, whose single bit restores as the
/// software half.
#[test]
fn the_seip_line_and_the_software_bit_survive_a_snapshot_separately() {
    let lines = Lines::default();
    lines.set_pending(irq::SEI | irq::MTI, true);
    assert_eq!(lines.pending(), irq::SEI | irq::MTI);
    assert_eq!(lines.software(), irq::MTI, "the line is not software's");
    let restored = Lines::default();
    restored.set_all_pending(lines.raw());
    assert_eq!(restored.raw(), lines.raw());
    // The line can still be lowered by whoever drives it.
    restored.set_pending(irq::SEI, false);
    assert_eq!(restored.pending(), irq::MTI);

    // The old encoding: `SEIP` itself, with nothing above it.
    let old = Lines::default();
    old.set_all_pending(irq::SEI);
    assert_eq!(old.pending(), irq::SEI);
    assert_eq!(old.software(), irq::SEI);
}

#[test]
fn a_mip_write_keeps_a_machine_bit_raised_since_the_instruction_read_it() {
    // The interleaving a parallel machine produces: this hart's `csrw sip`
    // has read `mip` and decided what to write, and before it writes, a
    // sibling's store to the CLINT raises this hart's MSIP. The write owns
    // SSIP alone, so MSIP has to survive it.
    let mut c = csrs();
    c.write(num::MIDELEG, irq::S_MASK).unwrap();
    c.priv_mode = Priv::Supervisor;
    let lines = Lines::default();
    lines.set_pending(irq::SSI, true);
    let write = c.write(num::SIP, 0).unwrap().unwrap();
    lines.set_pending(irq::MSI, true);
    lines.set_pending(irq::SEI, true);
    lines.write(write);
    assert_eq!(
        lines.pending(),
        irq::MSI | irq::SEI,
        "SSIP is cleared and nothing else is touched"
    );
    // And the machine register's own write owns the three supervisor bits.
    c.priv_mode = Priv::Machine;
    let write = c.write(num::MIP, irq::STI).unwrap().unwrap();
    lines.set_pending(irq::MTI, true);
    lines.write(write);
    // `SEIP` was raised by `set_pending`, which is the controller's
    // line: the write cleared the software half of that bit, which was
    // already clear, and the line is not a CSR write's to lower.
    assert_eq!(lines.pending(), irq::MSI | irq::MTI | irq::STI | irq::SEI);
    assert_eq!(lines.software(), irq::MSI | irq::MTI | irq::STI);
}

#[test]
fn medeleg_cannot_delegate_a_machine_ecall() {
    let mut c = csrs();
    c.write(num::MEDELEG, u64::MAX).unwrap();
    assert_eq!(c.medeleg & (1 << cause::ECALL_M), 0);
}

/// Volume II, "Privilege and Global Interrupt-Enable Stack in mstatus
/// register": "xPP fields are WARL fields that can hold only privilege
/// mode x and any implemented privilege mode lower than x."
/// The `mstatus` fields that only mean something to a mode the hart does
/// not have are read-only zero.
///
/// Volume II (20240411), "Machine Status Registers (mstatus and
/// mstatush)", field by field: "MPRV is read-only 0 if U-mode is not
/// supported."; "MXR is read-only 0 if S-mode is not supported."; "SUM is
/// read-only 0 if S-mode is not supported or if satp.MODE is read-only
/// 0."; "If U-mode is not supported, UBE is read-only 0."; "TVM is
/// read-only 0 when S-mode is not supported."; "TW is read-only 0 when
/// there are no modes less privileged than M."; "TSR is read-only 0 when
/// S-mode is not supported."; and "If neither the F extension nor S-mode
/// is implemented, then FS is read-only zero."
///
/// They were all writable, so M-mode software probing what the hart has
/// by writing ones and reading back was told it had every one of them.
#[test]
fn mstatus_fields_of_an_absent_mode_are_read_only_zero() {
    let all = status::M_WRITABLE;
    let probe = |ext: Extensions| {
        let mut c = Csrs::new(Xlen::Rv64, ext, 0, 0);
        c.write(num::MSTATUS, all).unwrap();
        c.read(num::MSTATUS, 0).unwrap()
    };
    let s_only = status::SUM | status::MXR | status::TVM | status::TSR;
    let s_only = s_only | status::SIE | status::SPIE | status::SPP;
    let u_only = status::MPRV | status::TW | status::UBE;

    // Machine mode alone, no F: nothing but MIE, MPIE and MPP.
    let v = probe(Extensions::I);
    assert_eq!(v & (s_only | u_only | status::FS), 0, "{v:#x}");
    assert_eq!(v & (status::MIE | status::MPIE), status::MIE | status::MPIE);

    // M and U: the U-mode fields appear, the S-mode ones do not, and FS
    // is still nobody's.
    let mut mu = Extensions::I;
    mu.u = true;
    let v = probe(mu);
    assert_eq!(v & u_only, u_only, "{v:#x}");
    assert_eq!(v & (s_only | status::FS), 0, "{v:#x}");

    // F without S: FS "shall not be read-only zero".
    let mut mf = Extensions::I;
    mf.f = true;
    assert_eq!(probe(mf) & status::FS, status::FS);

    // Everything: every field is there.
    let v = probe(Extensions::GC);
    assert_eq!(
        v & (s_only | u_only | status::FS),
        s_only | u_only | status::FS
    );
}

#[test]
fn mpp_holds_only_a_privilege_mode_the_hart_implements() {
    let mpp = |c: &Csrs| (c.read(num::MSTATUS, 0).unwrap() & status::MPP) >> status::MPP_SHIFT;

    // Machine mode only: M is the one mode there is, from reset onwards.
    let mut c = Csrs::new(Xlen::Rv64, Extensions::I, 0, 0);
    assert_eq!(mpp(&c), 3, "reset must not name a mode that does not exist");
    c.write(num::MSTATUS, 0).unwrap();
    assert_eq!(mpp(&c), 3, "U is not implemented");
    c.write(num::MSTATUS, 1 << status::MPP_SHIFT).unwrap();
    assert_eq!(mpp(&c), 3, "S is not implemented");

    // M and U: the probe the specification describes — "M-mode software
    // can determine whether a privilege mode is implemented by writing
    // that mode to MPP then reading it back" — has to say no to S.
    let mut mu = Extensions::I;
    mu.u = true;
    let mut c = Csrs::new(Xlen::Rv64, mu, 0, 0);
    assert_eq!(mpp(&c), 0);
    c.write(num::MSTATUS, 1 << status::MPP_SHIFT).unwrap();
    assert_ne!(mpp(&c), 1, "S is not implemented");
    c.write(num::MSTATUS, 0).unwrap();
    assert_eq!(mpp(&c), 0, "U is");

    // And a full hart holds all three.
    let mut c = csrs();
    for mode in [0, 1, 3] {
        c.write(num::MSTATUS, mode << status::MPP_SHIFT).unwrap();
        assert_eq!(mpp(&c), mode);
    }
}

/// Volume II, "Base ISA Control in mstatus Register": "When MXLEN=64, if
/// U-mode is not supported, then UXL is read-only zero."
#[test]
fn uxl_is_zero_on_a_hart_with_no_user_mode() {
    let c = Csrs::new(Xlen::Rv64, Extensions::I, 0, 0);
    assert_eq!(
        (c.read(num::MSTATUS, 0).unwrap() >> status::UXL_SHIFT) & 3,
        0
    );
    assert_eq!(
        (csrs().read(num::MSTATUS, 0).unwrap() >> status::UXL_SHIFT) & 3,
        2
    );
}

#[test]
fn satp_rejects_a_mode_this_core_cannot_walk() {
    let mut c = csrs();
    // Sv48 is mode 9, which this core does not implement.
    c.write(num::SATP, 9 << 60).unwrap();
    assert_eq!(c.satp, 0, "an unsupported mode leaves satp unchanged");
    c.write(num::SATP, 8 << 60 | 0x1234).unwrap();
    assert_eq!(c.satp >> 60, 8);
}

#[test]
fn epc_is_forced_to_an_aligned_address() {
    let mut c = csrs();
    c.write(num::MEPC, 0x1003).unwrap();
    assert_eq!(c.mepc, 0x1002, "C is present, so bit 1 survives");
    let mut c = Csrs::new(Xlen::Rv64, Extensions::I, 0, PMP_ENTRIES);
    c.write(num::MEPC, 0x1003).unwrap();
    assert_eq!(c.mepc, 0x1000, "without C the low two bits are zero");
}

#[test]
fn floating_point_csrs_need_fs_on() {
    let mut c = csrs();
    assert_eq!(c.fs(), status::FS_OFF);
    assert!(c.read(num::FCSR, 0).is_none());
    c.write(num::MSTATUS, 1 << status::FS_SHIFT).unwrap();
    assert!(c.read(num::FCSR, 0).is_some());
    c.write(num::FRM, 3).unwrap();
    assert_eq!(c.read(num::FRM, 0).unwrap(), 3);
    assert_eq!(c.read(num::FCSR, 0).unwrap(), 3 << 5);
    assert_eq!(c.fs(), status::FS_DIRTY, "an FP write dirties the state");
    // SD summarises FS being dirty.
    assert_ne!(c.read_mstatus() >> 63, 0);
}

#[test]
fn counters_are_gated_by_mcounteren() {
    let mut c = csrs();
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(num::CYCLE, 0).is_none());
    c.priv_mode = Priv::Machine;
    c.write(num::MCOUNTEREN, 1).unwrap();
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(num::CYCLE, 0).is_some());
    assert!(c.read(num::TIME, 0).is_none());
}

/// Volume II, "Machine Counter-Enable Register": "When the CY, TM, IR, or
/// HPMn bit in the mcounteren register is clear, attempts to read the
/// cycle, time, instret, or hpmcountern register while executing in S-mode
/// or U-mode will cause an illegal-instruction exception."
#[test]
fn the_hpm_counter_shadows_are_gated_like_the_other_counters() {
    const HPMCOUNTER3: u32 = 0xc03;
    const HPMCOUNTER31: u32 = 0xc1f;
    let mut c = csrs();
    assert_eq!(c.read(HPMCOUNTER3, 0), Some(0), "M-mode is never gated");
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(HPMCOUNTER3, 0).is_none(), "HPM3 is clear");
    c.priv_mode = Priv::Machine;
    c.write(num::MCOUNTEREN, 1 << 3).unwrap();
    c.priv_mode = Priv::Supervisor;
    assert_eq!(c.read(HPMCOUNTER3, 0), Some(0));
    assert!(c.read(HPMCOUNTER31, 0).is_none(), "one bit per counter");
    // And U-mode needs scounteren as well.
    c.priv_mode = Priv::User;
    assert!(c.read(HPMCOUNTER3, 0).is_none());
    c.priv_mode = Priv::Supervisor;
    c.write(num::SCOUNTEREN, 1 << 3).unwrap();
    c.priv_mode = Priv::User;
    assert_eq!(c.read(HPMCOUNTER3, 0), Some(0));
    // The high halves are RV32 registers.
    c.priv_mode = Priv::Machine;
    assert!(c.read(0xc83, 0).is_none());
    assert!(c.read(0xb83, 0).is_none());
    let mut c = Csrs::new(Xlen::Rv32, Extensions::GC, 0, 0);
    assert_eq!(c.read(0xb83, 0), Some(0));
    assert_eq!(c.read(0xc83, 0), Some(0));
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(0xc83, 0).is_none(), "and gated the same way");
}

/// Volume II, "Machine Counter-Enable Register": "When one of these bits
/// is set, access to the corresponding register is permitted in the next
/// implemented privilege mode (S-mode if implemented, otherwise U-mode)."
#[test]
fn mcounteren_alone_gates_user_mode_on_a_hart_with_no_supervisor() {
    let mut mu = Extensions::I;
    mu.u = true;
    let mut c = Csrs::new(Xlen::Rv64, mu, 0, 0);
    c.priv_mode = Priv::User;
    assert!(c.read(num::CYCLE, 0).is_none());
    assert!(c.read(num::TIME, 0).is_none());
    c.priv_mode = Priv::Machine;
    // There is no scounteren to set: the register does not exist here.
    assert!(c.write(num::SCOUNTEREN, 7).is_none());
    c.write(num::MCOUNTEREN, 0b011).unwrap();
    c.priv_mode = Priv::User;
    assert!(c.read(num::CYCLE, 0).is_some());
    assert!(c.read(num::TIME, 0).is_some());
    assert!(c.read(num::INSTRET, 0).is_none(), "IR is still clear");
}

#[test]
fn pmp_configuration_packs_eight_entries_per_register_on_rv64() {
    let mut c = csrs();
    c.write(num::PMPCFG0, 0x0f0f_0f0f_0f0f_0f0f).unwrap();
    assert_eq!(c.pmpcfg[0], 0x0f);
    assert_eq!(c.pmpcfg[7], 0x0f);
    assert_eq!(c.read(num::PMPCFG0, 0).unwrap(), 0x0f0f_0f0f_0f0f_0f0f);
    // The odd-numbered registers do not exist on RV64.
    assert!(c.read(num::PMPCFG0 + 1, 0).is_none());
    // A locked entry ignores further writes.
    c.write(num::PMPCFG0 + 2, 0x8f).unwrap();
    assert_eq!(c.pmpcfg[8], 0x8f);
    c.write(num::PMPCFG0 + 2, 0x00).unwrap();
    assert_eq!(c.pmpcfg[8], 0x8f);
}

#[test]
fn every_named_csr_has_a_name() {
    // The one guard against `num` and `csr_name` drifting apart.
    for (number, expected) in [
        (num::MSTATUS, "mstatus"),
        (num::SATP, "satp"),
        (num::MHARTID, "mhartid"),
        (num::FCSR, "fcsr"),
        (num::PMPADDR0, "pmpaddr0"),
    ] {
        assert_eq!(csr_name(number), Some(expected));
    }
    assert_eq!(csr_name(0x7ff), None);
    // Every register the access path knows must also have a name, or the
    // monitor prints a bare number for something this core implements.
    let c = csrs();
    for number in 0u32..0x1000 {
        // The counters and the performance monitors are deliberately
        // nameless past the first few, and the PMP banks past entry zero.
        let banked = (num::PMPCFG0..=num::PMPADDR63).contains(&number)
            || (0xb03..=0xc9f).contains(&number)
            || (0x323..=0x33f).contains(&number);
        if c.read(number, 0).is_some() && !banked {
            assert!(csr_name(number).is_some(), "csr {number:#x} has no name");
        }
    }
}

#[test]
fn unknown_csrs_are_illegal() {
    let c = csrs();
    assert!(c.read(0x7ff, 0).is_none());
    assert!(c.read(0x200, 0).is_none());
}

#[test]
fn interrupt_lines_are_atomic_and_outside_the_lock() {
    let lines = Lines::default();
    lines.set_pending(irq::MTI, true);
    assert_eq!(lines.pending(), irq::MTI);
    lines.set_pending(irq::MEI, true);
    assert_eq!(lines.pending(), irq::MTI | irq::MEI);
    lines.set_pending(irq::MTI, false);
    assert_eq!(lines.pending(), irq::MEI);
    assert!(!lines.take_reset_request());
    lines.request_reset();
    assert!(lines.take_reset_request());
    assert!(!lines.take_reset_request());
}
