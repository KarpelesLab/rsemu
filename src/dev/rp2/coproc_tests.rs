//! The RP2350's coprocessors on two Cortex-M33 cores.
//!
//! The RCP (CP7) and DCP (CP4) are this family's devices, driven through the
//! Armv8-M core's coprocessor port. These tests lived with the core's v8-M
//! tests (`cpu/arm/v7m/v8mtests.rs`) until the split (`docs/split/design.md`
//! §2.5): `dev-rp2` depends on `cpu-arm`, so a test in the core naming the
//! RP2350's devices would close a cycle. The harness below is the part of
//! that file's harness these tests use. Every encoding was checked against a
//! real assembler (`arm-none-eabi-as -mcpu=cortex-m33`, run as a black box).

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, Export, ResetKind};
use crate::core::props::Props;
use crate::core::space::{AddressSpace, RamStore, Region, RequesterId, UnassignedPolicy};
use crate::cpu::arm::v7m::coproc::{COPROCESSOR, Coprocessor, CoprocessorPort};
use crate::cpu::arm::v7m::sys::{Exception, fsr, shcsr};
use crate::cpu::arm::v7m::{ArmV7m, Config, Idau, Security};
use crate::dev::rp2::dcp::Dcp;
use crate::dev::rp2::rcp::{self, Rcp};

// ---------------------------------------------------------------------------
// Harness
// ---------------------------------------------------------------------------

const ENTRY: u32 = 0x200;
const HANDLER: u32 = 0x300;
const STACK: u32 = 0x1000;
const RAM: u64 = 0x4000;

/// `B .`
const PARK: u16 = 0xe7fe;

/// The coprocessor access control register.
const CPACR: u32 = 0xe000_ed88;

/// The RP2350's Cortex-M33, as its board configures it.
const RP2350_M33: Config = Config::CORTEX_M33
    .with_security(Security::SecureOnly)
    .with_sau_regions(8)
    .with_idau(Idau::RP2350);

struct Harness {
    cpu: Arc<ArmV7m>,
    ram: Arc<RamStore>,
}

impl Harness {
    fn new(cfg: Config, code: &[u16]) -> Harness {
        let ram = Arc::new(RamStore::new(RAM));
        ram.write_at(0, &STACK.to_le_bytes()).unwrap();
        ram.write_at(4, &(ENTRY | 1).to_le_bytes()).unwrap();
        ram.write_at(u64::from(HANDLER), &PARK.to_le_bytes())
            .unwrap();
        for n in 2..48u64 {
            ram.write_at(n * 4, &(HANDLER | 1).to_le_bytes()).unwrap();
        }
        for (i, half) in code.iter().enumerate() {
            ram.write_at(u64::from(ENTRY) + (i as u64) * 2, &half.to_le_bytes())
                .unwrap();
        }
        let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
        space
            .topology()
            .map(Region::ram("ram", Arc::clone(&ram)), 0)
            .unwrap();
        let cpu = Arc::new(ArmV7m::new(cfg));
        cpu.attach_space(Arc::new(space));
        cpu.step();
        Harness { cpu, ram }
    }

    fn handler(&self, code: &[u16]) {
        for (i, half) in code.iter().enumerate() {
            self.ram
                .write_at(u64::from(HANDLER) + (i as u64) * 2, &half.to_le_bytes())
                .unwrap();
        }
    }

    fn enable_faults(&self) {
        self.cpu.with_sys(|s| {
            s.shcsr |= shcsr::USGFAULTENA | shcsr::MEMFAULTENA | shcsr::BUSFAULTENA;
        });
    }

    /// Write a system-block register the way a debugger would.
    fn ppb_write(&self, addr: u32, value: u32) {
        assert!(self.cpu.with_sys(|s| s.write_word(addr, value)));
    }

    fn ppb_read(&self, addr: u32) -> u32 {
        self.cpu.with_sys(|s| s.read_word(addr, true).unwrap())
    }

    fn cfsr(&self) -> u32 {
        self.cpu.with_sys(|s| s.cfsr)
    }

    fn steps(&self, n: usize) {
        for _ in 0..n {
            self.cpu.step();
        }
    }
}

/// Split a thirty-two-bit encoding into the two halfwords a fetch sees.
const fn wide(encoding: u32) -> [u16; 2] {
    [(encoding >> 16) as u16, encoding as u16]
}

fn code(encodings: &[u32]) -> Vec<u16> {
    let mut out = Vec::new();
    for &e in encodings {
        if e > 0xffff {
            out.extend_from_slice(&wide(e));
        } else {
            out.push(e as u16);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The coprocessors
// ---------------------------------------------------------------------------

/// `rcp_canary_status` to the flags (`mrc2 p7, #1, APSR_nzcv, c0, c0, #0`).
const STATUS_FLAGS: u32 = 0xfe30_f710;
/// `rcp_salt_core0 r0, r1`
const SALT_CORE0: u32 = 0xfc41_0780;
/// `rcp_salt_core1 r2, r3`
const SALT_CORE1: u32 = 0xfc43_2781;
/// `rcp_count_set 0x48`
const COUNT_SET: u32 = 0xfe84_0718;
/// `rcp_count_check 0x48`
const COUNT_CHECK: u32 = 0xfea4_0738;
/// `rcp_canary_get r3, 0x6c`
const CANARY_GET: u32 = 0xfe16_373c;
/// `rcp_canary_check r2, 0x6c`
const CANARY_CHECK: u32 = 0xfe06_273c;
/// `rcp_iequal r2, r3`
const IEQUAL: u32 = 0xfc43_2770;
/// `rcp_random_byte r3`
const RANDOM_BYTE: u32 = 0xfe50_3710;
/// `rcp_panic`
const PANIC: u32 = 0xee00_0720;

fn port(dev: &dyn Device) -> Arc<dyn Coprocessor> {
    let Some(Export::Opaque(handle)) = dev.export(COPROCESSOR) else {
        panic!("a coprocessor port");
    };
    Arc::clone(&handle.downcast::<CoprocessorPort>().unwrap().0)
}

/// One RP2350 core: `requester` is how the RCP tells the two apart.
fn core(rcp: &Rcp, n: usize, encodings: &[u32]) -> Harness {
    let requester = RequesterId(10 + n as u32);
    let cfg = RP2350_M33
        .with_coprocessors((1 << 7) | (1 << 4))
        .with_requester(requester);
    let h = Harness::new(cfg, &code(encodings));
    assert!(rcp.attach_processor(n, requester));
    assert!(h.cpu.attach_coprocessor(7, port(rcp)));
    let dcp = Dcp::new(&Props::new()).unwrap();
    assert!(h.cpu.attach_coprocessor(4, port(&dcp)));
    h.enable_faults();
    // What the boot ROM writes: CP7, full access.
    h.ppb_write(CPACR, 0x0000_c000);
    h
}

fn rcp() -> Rcp {
    Rcp::new(&Props::new()).unwrap()
}

fn nzcv(h: &Harness) -> u32 {
    h.cpu.xpsr() >> 28
}

#[test]
fn core_0_salts_both_and_core_1_sees_its_own_arrive() {
    let dev = rcp();
    let core0 = core(
        &dev,
        0,
        &[STATUS_FLAGS, SALT_CORE0, SALT_CORE1, STATUS_FLAGS],
    );
    // Core 1 polls: status to the flags, `BPL` back while N is clear.
    let core1 = core(&dev, 1, &[STATUS_FLAGS, 0xd5fc, PARK as u32]);
    core0.cpu.set_xpsr(core0.cpu.xpsr() | 0xf000_0000);
    core0.cpu.step();
    assert_eq!(nzcv(&core0), 0, "invalid: every flag clear, V included");
    core1.steps(4);
    assert_eq!(core1.cpu.pc(), ENTRY, "still polling");
    for (r, v) in [
        (0, 0x89ab_cdef),
        (1, 0x0123_4567),
        (2, 0x1111_2222),
        (3, 0x3333_4444),
    ] {
        core0.cpu.set_reg(r, v);
    }
    core0.cpu.step();
    assert!(dev.salted(0) && !dev.salted(1));
    core1.steps(2);
    assert_eq!(core1.cpu.pc(), ENTRY, "core 0's salt is not core 1's");
    core0.steps(2);
    assert_eq!(nzcv(&core0), 0b1010, "valid: N and C");
    assert!(dev.salted(1));
    core1.steps(2);
    assert_eq!(nzcv(&core1), 0b1010);
    assert_eq!(core1.cpu.pc(), ENTRY + 6, "through the branch");
    assert!(dev.fault().is_none());
    assert_eq!((core0.cfsr(), core1.cfsr()), (0, 0));
}

#[test]
fn a_function_prologue_and_epilogue_run_on_the_rcp() {
    let dev = rcp();
    // count_set ; canary_get r3 ; mov r2, r3 ; canary_check r2 ;
    // iequal r2, r3 ; count_check ; random_byte r3
    let h = core(
        &dev,
        0,
        &[
            COUNT_SET,
            CANARY_GET,
            0x461a,
            CANARY_CHECK,
            IEQUAL,
            COUNT_CHECK,
            RANDOM_BYTE,
        ],
    );
    dev.execute(0, rcp_salt(0), false, 0x0123_4567_89ab_cdef, true, 0);
    h.steps(2);
    assert_eq!(h.cpu.reg(3), rcp::canary(0x0123_4567_89ab_cdef, 0x6c));
    h.steps(5);
    assert!(h.cpu.reg(3) <= 0xff);
    assert_eq!(h.cfsr(), 0);
    assert!(dev.fault().is_none());
    assert_eq!(h.cpu.pc(), ENTRY + 26);
}

const fn rcp_salt(core: u8) -> rcp::Encoding {
    rcp::Encoding {
        form: rcp::Form::Mcrr,
        opc1: 8,
        opc2: 0,
        crn: 0,
        crm: core,
        crd: 0,
    }
}

/// `rcp.nmi<n> -> cpu.nmi`.
fn wire_nmi(dev: &Rcp, n: usize, to: &Harness) -> Arc<crate::core::wire::Wire> {
    use crate::core::wire::{Wire, WireIdAllocator, WireSource};
    let id = WireIdAllocator::new().alloc();
    let pin = Device::sink(to.cpu.as_ref(), "nmi", &[id]).expect("an nmi pin");
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    let port = if n == 0 { "nmi0" } else { "nmi1" };
    Device::connect(dev, port, WireSource::new(Arc::clone(&wire), id)).unwrap();
    wire
}

#[test]
fn a_failed_check_takes_both_cores_to_nmi_and_names_the_instruction() {
    let dev = rcp();
    // mov r2, #1 ; mov r3, #2 ; iequal r2, r3 ; nop
    let core0 = core(&dev, 0, &[0x2201, 0x2302, IEQUAL, 0xbf00, PARK as u32]);
    let core1 = core(&dev, 1, &[0xbf00, 0xbf00, STATUS_FLAGS, PARK as u32]);
    let _w0 = wire_nmi(&dev, 0, &core0);
    let _w1 = wire_nmi(&dev, 1, &core1);
    dev.execute(0, rcp_salt(0), false, 1, true, 0);
    dev.execute(0, rcp_salt(1), false, 2, true, 0);
    core0.steps(3);
    let fault = dev.fault().expect("a fault");
    assert_eq!((fault.core, fault.pc), (0, ENTRY + 4));
    assert_eq!(
        alloc::format!("{fault}"),
        "RCP fault on core 0 at pc 0x00000204: rcp_iequal failed, \
         Rt=0x00000001 Rt2=0x00000002"
    );
    // The instruction completed; the NMI is taken before the next one.
    assert_eq!(core0.cpu.pc(), ENTRY + 8);
    core0.cpu.step();
    assert_eq!(core0.cpu.current_exception(), Exception::NMI);
    // Core 1 did nothing wrong and is in NMI as well.
    assert!(core1.cpu.nmi_asserted());
    core1.cpu.step();
    assert_eq!(core1.cpu.current_exception(), Exception::NMI);
    // A reset of the coprocessor lets both lines go.
    Device::reset(&dev, ResetKind::Warm);
    assert!(!core0.cpu.nmi_asserted() && !core1.cpu.nmi_asserted());
}

#[test]
fn rcp_panic_never_completes_and_the_core_ends_in_the_boot_roms_dead_loop() {
    let dev = rcp();
    let h = core(&dev, 0, &[PANIC, 0xbf00]);
    let _w = wire_nmi(&dev, 0, &h);
    // The boot ROM's NMI and HardFault vectors: `BKPT ; rcp_panic`.
    h.handler(&code(&[0xbe00, PANIC, PANIC]));
    dev.execute(0, rcp_salt(0), false, 1, true, 0);
    h.cpu.step();
    assert_eq!(h.cpu.pc(), ENTRY, "the panic does not complete");
    assert_eq!(dev.fault().unwrap().cause, rcp::Cause::Panic);
    assert_eq!(dev.fault().unwrap().pc, ENTRY);
    h.cpu.step();
    assert_eq!(h.cpu.current_exception(), Exception::NMI);
    assert_eq!(h.cpu.pc(), HANDLER);
    // From there it never comes back: the `BKPT` in the handler would
    // escalate to a HardFault that cannot preempt the NMI, so the core
    // locks up (DDI 0553A.d B3.30.1), and the instruction after the
    // panic is never reached.
    h.cpu.step();
    assert!(
        h.cpu.is_locked_up(),
        "at the BKPT, not after the stack ran out"
    );
    h.steps(400);
    assert!(h.cpu.is_locked_up());
    assert_ne!(h.cpu.current_exception(), Exception::THREAD);
    assert_eq!(dev.fault().unwrap().pc, ENTRY, "the first fault is kept");
}

#[test]
fn an_unwired_fault_spins_on_the_next_rcp_instruction() {
    let dev = rcp();
    let h = core(&dev, 0, &[COUNT_CHECK, 0xbf00, COUNT_SET, PARK as u32]);
    dev.execute(0, rcp_salt(0), false, 1, true, 0);
    h.steps(8);
    assert!(dev.fault().is_some(), "the counter was never 0x48");
    assert_eq!(h.cpu.pc(), ENTRY + 6, "held at count_set");
    assert_eq!(h.cfsr(), 0);
}

#[test]
fn the_rcp_is_nocp_until_cpacr_enables_it() {
    let dev = rcp();
    let h = core(&dev, 0, &[STATUS_FLAGS]);
    h.ppb_write(CPACR, 0);
    h.cpu.step();
    assert_eq!(h.cfsr(), fsr::UF_NOCP);
}

#[test]
fn the_dcp_answers_the_sdks_start_up_instruction() {
    let dev = rcp();
    // mrc p4, #0, r0, c0, c0, #1 ; its `2` twin ; cdp p4, #0, c0, c0, c2, #0
    let h = core(&dev, 0, &[0xee10_0430, 0xfe10_0430, 0xee00_0402]);
    // pico-sdk's `runtime_init_per_core_enable_coprocessors` ORs in
    // CP10, CP4 and CP0; this part has CP4 and CP7 (and no FPU here).
    h.ppb_write(CPACR, h.ppb_read(CPACR) | 0x0030_0303);
    assert_eq!(h.ppb_read(CPACR), 0x0000_c300);
    // `RCMP` on a coprocessor nothing has used: not engaged, and the
    // comparison of nothing with nothing.
    h.cpu.set_reg(0, 0xdead_beef);
    h.cpu.step();
    assert_eq!((h.cfsr(), h.cpu.reg(0)), (0, 0));
    h.cpu.set_reg(0, 0xdead_beef);
    h.cpu.step();
    assert_eq!((h.cfsr(), h.cpu.reg(0)), (0, 0));
    h.cpu.step();
    assert_eq!(h.cfsr(), fsr::UF_UNDEFINSTR, "not a DCP instruction");
}

#[test]
fn a_double_addition_and_a_comparison_run_on_the_dcp() {
    let dev = rcp();
    // The datasheet's table 117, then `dcp_dcmp_m apsr_nzcv, ...`:
    //   mcrr p4, #1, r0, r1, c0     WXUP r0, r1
    //   mcrr p4, #1, r2, r3, c1     WYUP r2, r3
    //   cdp  p4, #0, c0, c0, c1, #0 ADD0
    //   cdp  p4, #1, c0, c0, c1, #0 ADD1
    //   cdp  p4, #8, c0, c0, c0, #1 NRDD
    //   mrrc p4, #1, r0, r1, c0     RDDA r0, r1
    //   mcrr p4, #1, r0, r1, c0     WXUP r0, r1
    //   cdp  p4, #0, c0, c0, c1, #0 ADD0
    //   mrc2 p4, #0, r4, c0, c0, #1 PCMP r4
    //   mrc  p4, #0, APSR_nzcv, c0, c0, #1
    let h = core(
        &dev,
        0,
        &[
            0xec41_0410,
            0xec43_2411,
            0xee00_0401,
            0xee10_0401,
            0xee80_0420,
            0xec51_0410,
            0xec41_0410,
            0xee00_0401,
            0xfe10_4430,
            0xee10_f430,
        ],
    );
    h.ppb_write(CPACR, h.ppb_read(CPACR) | 0x0000_0300);
    let (x, y) = (0.1f64.to_bits(), 0.2f64.to_bits());
    h.cpu.set_reg(0, x as u32);
    h.cpu.set_reg(1, (x >> 32) as u32);
    h.cpu.set_reg(2, y as u32);
    h.cpu.set_reg(3, (y >> 32) as u32);
    for _ in 0..6 {
        h.cpu.step();
    }
    assert_eq!(h.cfsr(), 0);
    let sum = u64::from(h.cpu.reg(0)) | u64::from(h.cpu.reg(1)) << 32;
    assert_eq!(sum, 0x3fd3_3333_3333_3334, "0.1 + 0.2, correctly rounded");
    // 0.30000000000000004 against 0.2: engaged, and greater.
    for _ in 0..3 {
        h.cpu.step();
    }
    assert_eq!(h.cpu.reg(4), 0xa000_0000, "N: engaged; C: X >= Y");
    h.cpu.step();
    assert_eq!(nzcv(&h), 0b1010);
    assert_eq!(h.cfsr(), 0);
}
