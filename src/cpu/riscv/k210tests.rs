//! `part = "k210"`: the privileged specification 1.9.1 differences, as a
//! program running on the hart sees them.
//!
//! Each test names the 1.9.1 rule it checks (*The RISC-V Instruction Set
//! Manual, Volume II: Privileged Architecture, Version 1.9.1*), and the
//! register numbers are the Kendryte standalone SDK's `encoding.h`
//! (Apache-2.0) as well as the specification's.

use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, Value};
use crate::core::space::{AddressSpace, RamStore, Region};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

use super::csr::{Csrs, Extensions, Part, Priv, cause, num, status};
use super::isa::Xlen;
use super::mmu::pte;
use super::{CLASS, Config, Hart, disasm};

const BASE: u64 = 0x2000_0000;
const RAM_SIZE: u64 = 0x40_0000;

const A0: u32 = 10;
const A1: u32 = 11;
const A2: u32 = 12;
const A3: u32 = 13;
const A4: u32 = 14;

const MRET: u32 = 0x3020_0073;
const ECALL: u32 = 0x0000_0073;
/// `sfence.vm x0` and `sfence.vma x0, x0`.
const SFENCE_VM: u32 = 0x1040_0073;
const SFENCE_VMA: u32 = 0x1200_0073;

const fn i(opcode: u32, funct3: u32, rd: u32, rs1: u32, imm: u32) -> u32 {
    (imm << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode
}
const fn csrw(csr: u32, rs1: u32) -> u32 {
    i(0x73, 1, 0, rs1, csr)
}
const fn csrr(rd: u32, csr: u32) -> u32 {
    i(0x73, 2, rd, 0, csr)
}
const fn csrs(csr: u32, rs1: u32) -> u32 {
    i(0x73, 2, 0, rs1, csr)
}
const fn ld(rd: u32, rs1: u32, imm: u32) -> u32 {
    i(0x03, 3, rd, rs1, imm)
}
const fn lw(rd: u32, rs1: u32, imm: u32) -> u32 {
    i(0x03, 2, rd, rs1, imm)
}

struct K210 {
    hart: Hart,
    ram: Arc<RamStore>,
}

impl K210 {
    fn new(program: &[u32]) -> K210 {
        let ram = Arc::new(RamStore::new(RAM_SIZE));
        for (n, word) in program.iter().enumerate() {
            ram.write_at(n as u64 * 4, &word.to_le_bytes()).unwrap();
        }
        let space = AddressSpace::new("mem", 64);
        space
            .topology()
            .map(Region::ram("ram", Arc::clone(&ram)), BASE)
            .unwrap();
        let hart = Hart::new(Config::k210().with_reset_vector(BASE));
        hart.attach_space(Arc::new(space));
        K210 { hart, ram }
    }

    fn put_u64(&self, addr: u64, value: u64) {
        self.ram
            .write_at(addr - BASE, &value.to_le_bytes())
            .unwrap();
    }

    fn steps(&self, n: usize) {
        for _ in 0..n {
            self.hart.step();
        }
    }

    /// Page tables for an Sv39 walk: the first gigabyte identity-mapped by
    /// one leaf, so the code stays where it is, and virtual `0x4000_1000`
    /// reached through a three-level walk to a page holding `0xdead_beef`.
    /// `leaf` is extra permission bits for that last page.
    fn tables(&self, leaf: u64) -> u64 {
        let rw = pte::R | pte::W;
        let ad = pte::A | pte::D;
        let root = BASE + 0x1000;
        self.put_u64(root, pte::V | rw | pte::X | ad);
        self.put_u64(root + 8, (((BASE + 0x2000) >> 12) << 10) | pte::V);
        self.put_u64(BASE + 0x2000, (((BASE + 0x3000) >> 12) << 10) | pte::V);
        self.put_u64(
            BASE + 0x3000 + 8,
            (((BASE + 0x4000) >> 12) << 10) | pte::V | rw | ad | leaf,
        );
        self.put_u64(BASE + 0x4000, 0xdead_beef);
        root
    }
}

fn k210_csrs() -> Csrs {
    Csrs::for_part(Part::K210, Xlen::Rv64, Extensions::GC, 0, 0)
}

#[test]
fn the_part_is_a_whole_configuration() {
    let props = Props::new().with("part", Value::Str(String::from("k210")));
    let hart = Hart::from_props(&props).unwrap();
    assert_eq!(hart.config(), Config::k210());
    assert_eq!(hart.pc(), 0x8800_0000, "the boot ROM's base");
    assert_eq!(hart.config().isa_string(), "rv64imafdc");
    for fixed in ["xlen", "isa", "pmp", "misaligned"] {
        let props = props.clone().with(fixed, Value::Str(String::from("x")));
        assert!(Hart::from_props(&props).is_err(), "{fixed} with a part");
    }
}

#[test]
fn reset_state_has_no_xlen_fields_and_no_pmp() {
    let c = k210_csrs();
    // misa: RV64, I M A F D C, S and U (1.9.1 moved `misa` to 0x301).
    let misa = c.read(num::MISA, 0).unwrap();
    assert_eq!(misa >> 62, 2);
    for letter in ['a', 'c', 'd', 'f', 'i', 'm', 's', 'u'] {
        assert_ne!(misa & (1 << (letter as u32 - 'a' as u32)), 0, "{letter}");
    }
    // `UXL`/`SXL` are WPRI in 1.9.1, and read zero.
    assert_eq!(c.read(num::MSTATUS, 0).unwrap() >> 32, 0);
    // No PMP, no environment configuration, no `mconfigptr`.
    for absent in [
        num::PMPCFG0,
        num::PMPADDR0,
        num::MENVCFG,
        num::SENVCFG,
        num::MCONFIGPTR,
        num::MCOUNTEREN,
        num::SCOUNTEREN,
    ] {
        assert_eq!(
            c.read(absent, 0),
            None,
            "{absent:#x} exists only after 1.9.1"
        );
        assert_eq!(c.clone().write(absent, 1), None, "{absent:#x}");
    }
}

#[test]
fn sptbr_holds_a_page_number_and_mstatus_vm_picks_the_scheme() {
    let mut c = k210_csrs();
    // `sptbr` keeps PPN[37:0]; there is no `MODE` and no `ASID` to write.
    c.write(num::SATP, u64::MAX).unwrap();
    assert_eq!(c.read(num::SATP, 0), Some((1 << 38) - 1));
    assert_eq!(c.satp >> 60, 0, "Mbare: translation stays off");

    // VM = Sv39 (9) turns it on; the internal `satp` is what the walker reads.
    c.write(num::MSTATUS, status::VM_SV39 << status::VM_SHIFT)
        .unwrap();
    assert_eq!(c.satp >> 60, 8);
    let mstatus = c.read(num::MSTATUS, 0).unwrap();
    assert_eq!((mstatus & status::VM) >> status::VM_SHIFT, 9);

    // VM is WARL: Sv48 (10) and the base-and-bound schemes (1, 2) are not
    // walked here, so the field keeps Sv39.
    for unsupported in [1u64, 2, 8, 10] {
        c.write(num::MSTATUS, unsupported << status::VM_SHIFT)
            .unwrap();
        assert_eq!(
            (c.read(num::MSTATUS, 0).unwrap() & status::VM) >> status::VM_SHIFT,
            9,
            "VM = {unsupported}"
        );
    }
    c.write(num::MSTATUS, 0).unwrap();
    assert_eq!(c.satp >> 60, 0, "back to Mbare");
    assert_eq!(c.read(num::SATP, 0), Some((1 << 38) - 1), "the root stays");
}

#[test]
fn mstatus_has_no_tvm_tw_tsr_or_ube() {
    let mut c = k210_csrs();
    c.write(num::MSTATUS, u64::MAX).unwrap();
    let v = c.read(num::MSTATUS, 0).unwrap();
    for gone in [status::TVM, status::TW, status::TSR, status::UBE] {
        assert_eq!(v & gone, 0, "{gone:#x}");
    }
    for kept in [
        status::MPRV,
        status::PUM,
        status::MXR,
        status::FS,
        status::MPP,
    ] {
        assert_eq!(v & kept, kept, "{kept:#x}");
    }
    // VM kept its old value: all ones (31) is not a scheme.
    assert_eq!(v & status::VM, 0);
}

#[test]
fn mtvec_has_no_vectored_mode() {
    let mut c = k210_csrs();
    c.write(num::MTVEC, BASE | 1).unwrap();
    assert_eq!(c.read(num::MTVEC, 0), Some(BASE));
}

#[test]
fn the_counter_enables_are_per_mode_and_independent() {
    let mut c = k210_csrs();
    // 0x320 is `mucounteren`, not `mcountinhibit`: writing CY gates U-mode
    // and does not stop the counter.
    c.write(num::MUCOUNTEREN, 1).unwrap();
    assert_eq!(c.mcountinhibit, 0);
    assert_eq!(c.read(num::MUCOUNTEREN, 0), Some(1));
    assert_eq!(c.read(num::MSCOUNTEREN, 0), Some(0));

    c.priv_mode = Priv::User;
    assert!(c.read(num::CYCLE, 0).is_some(), "mucounteren.CY");
    assert_eq!(c.read(num::INSTRET, 0), None);
    // Unlike `mcounteren`/`scounteren`, the user gate does not need the
    // supervisor's too.
    c.priv_mode = Priv::Supervisor;
    assert_eq!(c.read(num::CYCLE, 0), None, "mscounteren.CY is clear");
    c.priv_mode = Priv::Machine;
    c.write(num::MSCOUNTEREN, 0b100).unwrap();
    c.priv_mode = Priv::Supervisor;
    assert!(c.read(num::INSTRET, 0).is_some());
}

#[test]
fn an_sv39_walk_is_turned_on_by_sptbr_and_mstatus_vm() {
    // M-mode firmware the 1.9.1 way: the root into `sptbr`, Sv39 into
    // `mstatus.VM`, `MPP` = S, and an `mret` into the translated load.
    let program = [
        csrw(num::SATP, A2),
        csrs(num::MSTATUS, A3),
        csrw(num::MEPC, A4),
        MRET,
        ld(A0, A1, 0),
        csrr(A2, num::SATP),
    ];
    let h = K210::new(&program);
    let root = h.tables(0);
    h.hart.set_x(A1, 0x4000_1000);
    h.hart.set_x(A2, root >> 12);
    h.hart.set_x(
        A3,
        (status::VM_SV39 << status::VM_SHIFT) | (1 << status::MPP_SHIFT),
    );
    h.hart.set_x(A4, BASE + 16);
    h.steps(6);
    assert_eq!(h.hart.priv_mode(), Priv::Supervisor);
    assert_eq!(h.hart.x(A0), 0xdead_beef);
    // S-mode reads `sptbr` back as the page number alone.
    assert_eq!(h.hart.x(A2), root >> 12);
    assert_ne!(h.hart.csrs().satp >> 60, 0);
}

#[test]
fn pum_set_forbids_a_supervisor_load_from_a_user_page() {
    // `PUM` is `SUM`'s bit with the opposite sense: clear, S-mode may read
    // a `U` page; set, it faults (1.9.1, "Memory Privilege in mstatus").
    for (pum, faults) in [(false, false), (true, true)] {
        let h = K210::new(&[ld(A0, A1, 0)]);
        let root = h.tables(pte::U);
        h.hart.set_x(A1, 0x4000_1000);
        let mut c = h.hart.csrs();
        c.write(num::SATP, root >> 12).unwrap();
        let mut mstatus = status::VM_SV39 << status::VM_SHIFT;
        if pum {
            mstatus |= status::PUM;
        }
        c.write(num::MSTATUS, mstatus).unwrap();
        c.mtvec = BASE + 0x800;
        c.priv_mode = Priv::Supervisor;
        h.hart.set_csrs(c);
        h.steps(1);
        let c = h.hart.csrs();
        if faults {
            assert_eq!(c.mcause, cause::LOAD_PAGE_FAULT, "PUM = 1");
            assert_eq!(c.mtval, 0x4000_1000);
        } else {
            assert_eq!(h.hart.x(A0), 0xdead_beef, "PUM = 0");
        }
    }
}

#[test]
fn sfence_vm_is_the_fence_and_sfence_vma_is_unassigned() {
    // On the K210: `sfence.vm` retires, `sfence.vma` is illegal.
    let h = K210::new(&[SFENCE_VM, SFENCE_VMA]);
    let mut c = h.hart.csrs();
    c.mtvec = BASE + 0x800;
    h.hart.set_csrs(c);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 4);
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN);
    assert_eq!(h.hart.csrs().mepc, BASE + 4);

    // And the other way round on a current hart.
    let ram = Arc::new(RamStore::new(RAM_SIZE));
    ram.write_at(0, &SFENCE_VM.to_le_bytes()).unwrap();
    let space = AddressSpace::new("mem", 64);
    space.topology().map(Region::ram("ram", ram), BASE).unwrap();
    let mut cfg = Config::rv64gc();
    cfg.pmp_count = 0;
    let generic = Hart::new(cfg.with_reset_vector(BASE));
    generic.attach_space(Arc::new(space));
    generic.step();
    assert_eq!(generic.csrs().mcause, cause::ILLEGAL_INSN);

    // From U-mode it is illegal on the K210 too.
    let h = K210::new(&[SFENCE_VM]);
    let mut c = h.hart.csrs();
    c.mtvec = BASE + 0x800;
    c.priv_mode = Priv::User;
    h.hart.set_csrs(c);
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN);
}

#[test]
fn sfence_vm_disassembles_with_its_one_operand() {
    let listing = disasm::format_word(0x1040_0073 | (A1 << 15), BASE, Xlen::Rv64);
    assert_eq!(listing, "sfence.vm a1");
}

#[test]
fn a_misaligned_load_traps_for_the_sdk_to_emulate() {
    let h = K210::new(&[lw(A0, A1, 0), ECALL]);
    h.hart.set_x(A1, BASE + 0x101);
    let mut c = h.hart.csrs();
    c.mtvec = BASE + 0x800;
    h.hart.set_csrs(c);
    h.steps(1);
    let c = h.hart.csrs();
    assert_eq!(c.mcause, cause::LOAD_MISALIGNED);
    assert_eq!(c.mtval, BASE + 0x101);
}

#[test]
fn the_1_9_1_state_round_trips_through_a_snapshot() -> Result<()> {
    let h = K210::new(&[]);
    let mut c = h.hart.csrs();
    c.write(num::SATP, 0x1234).unwrap();
    c.write(
        num::MSTATUS,
        (status::VM_SV39 << status::VM_SHIFT) | status::PUM,
    )
    .unwrap();
    c.write(num::MUCOUNTEREN, 0b101).unwrap();
    c.write(num::MSCOUNTEREN, 0b011).unwrap();
    h.hart.set_csrs(c);

    let snapshot = |hart: &Hart| -> Result<Vec<u8>> {
        let mut shape = MachineShape::new();
        shape.add_device("hart", CLASS.name)?;
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("hart", CLASS.name, CLASS.version)?;
            hart.save(&mut chunk)?;
        }
        w.to_vec()
    };
    let bytes = snapshot(&h.hart)?;
    let other = K210::new(&[]);
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("hart", CLASS.name, CLASS.version, &Migrations::new())?;
    let mut cr = chunk.reader();
    other.hart.load(&mut cr)?;
    cr.end()?;
    assert_eq!(snapshot(&other.hart)?, bytes, "a fixed point");
    let c = other.hart.csrs();
    assert_eq!(c.read(num::SATP, 0), Some(0x1234));
    assert_eq!(c.satp >> 60, 8);
    assert_eq!(c.read(num::MUCOUNTEREN, 0), Some(0b101));
    assert_eq!(c.read(num::MSCOUNTEREN, 0), Some(0b011));

    other.hart.reset(ResetKind::Cold);
    let c = other.hart.csrs();
    assert_eq!(c.satp, 0);
    assert_eq!(c.mstatus & status::VM, 0);
    Ok(())
}
