//! What the firewall does, judged through a real address space.
//!
//! Every test drives a filter region rather than the device's methods, because
//! the peripheral's whole behaviour is a function of the accesses that pass
//! through it — including the ones that land nowhere near a protected segment,
//! which is how it learns the processor has left the code. `bus` is the
//! processor's window and `dma` a master's; which one an access came through is
//! how the firewall knows whose rules to apply.

use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::space::{
    AccessCache, AccessPurpose, Mapping, MonitorSlot, Perms, RamStore, ReadCache, RequesterId,
};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

/// Where the rig puts its flash.
const FLASH: u64 = 0x0800_0000;
/// Where the rig puts its SRAM.
const SRAM: u64 = 0x2000_0000;
/// Where an L4's SRAM2 lives: a memory the firewall does not snoop
/// (RM0351 §4.3.1, Figure 7).
const SRAM2: u64 = 0x1000_0000;
/// Where the rig puts the firewall's own registers.
const FW: u64 = 0x4001_1c00;
/// `FW_CSSA`, which is the block's first register.
const FW_CSSA: u64 = FW;

/// The code segment: 0x08001000, 0x400 bytes.
const CSSA: u32 = 0x0000_1000;
/// Its length.
const CSL: u32 = 0x0000_0400;
/// The non-volatile data segment: 0x08002000, 0x200 bytes.
const NVDSSA: u32 = 0x0000_2000;
/// Its length.
const NVDSL: u32 = 0x0000_0200;
/// The volatile data segment: 0x20001000, 0x80 bytes.
const VDSSA: u32 = 0x0000_1000;
/// Its length.
const VDSL: u32 = 0x0000_0080;

/// Counts rising edges on the reset line.
#[derive(Debug, Default)]
struct ResetProbe {
    pulses: AtomicU32,
}

impl WireSink for ResetProbe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.pulses.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// A firewall in front of a flash and an SRAM, with its reset line watched.
struct Rig {
    fw: Arc<Firewall>,
    /// The map the filter fences, and what the registers are mapped into.
    ///
    /// Held here because **the rig is this device's machine**, and the machine
    /// is what owns an address space. The filter itself keeps only a `Weak` to
    /// it — a strong one would be a reference cycle, since this space maps the
    /// register block that owns the filter — so if nothing here held it, it
    /// would be dropped at the end of `Rig::new` and every access through
    /// `cpu` would find an empty map.
    mem: Arc<AddressSpace>,
    /// What the processor sees: nothing but the filter.
    cpu: Arc<AddressSpace>,
    /// What a bus master sees — the *other* filter, because a master is not
    /// judged by the processor's rules (RM0351 §4.3.4).
    dma: Arc<AddressSpace>,
    resets: Arc<ResetProbe>,
}

impl Rig {
    fn new() -> Rig {
        let fw = Arc::new(Firewall::build(FLASH, SRAM, 1 << 32));
        let mem = Arc::new(AddressSpace::new("mem", 32));
        {
            let mut topo = mem.topology();
            topo.map(
                Arc::new(Region::ram("flash", Arc::new(RamStore::new(0x1_0000)))) as RegionRef,
                FLASH,
            )
            .expect("flash");
            topo.map(
                Arc::new(Region::ram("sram", Arc::new(RamStore::new(0x4000)))) as RegionRef,
                SRAM,
            )
            .expect("sram");
            topo.map(
                Arc::new(Region::ram("sram2", Arc::new(RamStore::new(0x1000)))) as RegionRef,
                SRAM2,
            )
            .expect("sram2");
            topo.map(Device::region(fw.as_ref(), "regs").expect("regs"), FW)
                .expect("the registers");
        }
        fw.attach_bus(&mem);

        let cpu = AddressSpace::new("cpubus", 32).into_shared();
        {
            let mut topo = cpu.topology();
            topo.map_with(
                Mapping::new(Device::region(fw.as_ref(), "bus").expect("bus"), 0)
                    .with_perms(Perms::RWX),
            )
            .expect("the filter covers everything the core can address");
        }

        let dma = AddressSpace::new("dmabus", 32).into_shared();
        {
            let mut topo = dma.topology();
            topo.map_with(
                Mapping::new(Device::region(fw.as_ref(), "dma").expect("dma"), 0)
                    .with_perms(Perms::RWX),
            )
            .expect("a master gets a window of its own");
        }

        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let resets = Arc::new(ResetProbe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&resets) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(fw.as_ref(), "reset", WireSource::new(wire, id)).expect("reset");

        Rig {
            fw,
            mem,
            cpu,
            dma,
            resets,
        }
    }

    /// Program the three segments and switch the firewall on.
    fn arm(&self) {
        self.poke(FW_CSSA, CSSA);
        self.poke(FW + 0x04, CSL);
        self.poke(FW + 0x08, NVDSSA);
        self.poke(FW + 0x0c, NVDSL);
        self.poke(FW + 0x10, VDSSA);
        self.poke(FW + 0x14, VDSL);
        self.fw.set_fwdis(false);
    }

    /// An ordinary store, through the filter.
    fn poke(&self, addr: u64, value: u32) {
        self.cpu
            .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
            .expect("a legal store");
    }

    /// An ordinary load, through the filter.
    fn read(&self, addr: u64) -> MemResult<u64> {
        self.cpu.read(addr, Width::U32, MemAttrs::DEFAULT)
    }

    /// A store, through the filter, whose verdict is the caller's business.
    fn write(&self, addr: u64, value: u32) -> MemResult {
        self.cpu
            .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
    }

    /// An instruction fetch at `addr`.
    fn fetch(&self, addr: u64) -> MemResult<u64> {
        self.cpu.read(
            addr,
            Width::U32,
            MemAttrs {
                purpose: AccessPurpose::FETCH,
                ..MemAttrs::DEFAULT
            },
        )
    }

    /// Walk the call gate: `CSSA + 4` then `CSSA + 8`, back to back.
    ///
    /// Two fetches and not one, because that is what the sequence is; a helper
    /// hides the tedium without hiding the rule, which
    /// `the_call_gate_is_the_second_word_and_the_first_is_always_closed`
    /// asserts in the open.
    fn enter(&self) {
        assert!(self.fetch(GATE).is_ok(), "the gate's second word");
        assert!(self.fetch(GATE_3RD).is_ok(), "and its third");
        assert!(self.fw.is_open(), "the sequence did not open the firewall");
    }

    /// How many times the reset line has been pulsed.
    fn resets(&self) -> u32 {
        self.resets.pulses.load(Ordering::Relaxed)
    }
}

/// The code segment's base: the call gate's **dummy first word**, which
/// RM0351 §4.3.6 calls "always closed" and which exists to catch a prefetch
/// buffer that ran ahead of a branch to the real entry.
const CODE: u64 = FLASH + CSSA as u64;
/// The call gate's entry — the *second* word of the segment, `CSSA + 4`.
const GATE: u64 = CODE + 4;
/// Its third word, which has to be the very next fetch.
const GATE_3RD: u64 = CODE + 8;
/// Somewhere in the middle of the code segment, well past the gate.
const INSIDE_CODE: u64 = CODE + 0x20;
/// Unprotected flash, where the caller lives.
const OUTSIDE: u64 = FLASH + 0x100;
/// Where the rig keeps its vector table — unprotected flash, because RM0351
/// §4.3.2 says so: if the page holding the reset vector is inside the code
/// segment "the NVIC vector should be reprogrammed outside the protected
/// segment".
const VECTORS: u64 = FLASH + 0x40;
/// An interrupt handler: ordinary unprotected code, like every handler on a
/// part whose protected routine is not supposed to be interruptible.
const HANDLER: u64 = FLASH + 0x200;
/// The first word of the non-volatile data segment.
const NVDS: u64 = FLASH + NVDSSA as u64;
/// The first word of the volatile data segment.
const VDS: u64 = SRAM + VDSSA as u64;

#[test]
fn nothing_is_checked_until_fwdis_is_cleared() {
    // Reset value: `FWDIS` high, so the firewall is idle and the segments —
    // which are all zero-length anyway — fence nothing.
    let rig = Rig::new();
    assert!(rig.fw.disabled());
    rig.poke(FW_CSSA, CSSA);
    rig.poke(FW + 0x04, CSL);
    assert!(rig.fetch(INSIDE_CODE).is_ok());
    assert_eq!(rig.resets(), 0);
}

#[test]
fn a_jump_into_the_code_segment_that_is_not_the_call_gate_resets_the_machine() {
    // The failure the peripheral exists for: untrusted code branching past the
    // gate into the middle of the protected routine.
    let rig = Rig::new();
    rig.arm();
    assert_eq!(rig.fetch(INSIDE_CODE), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1, "an illegal entry is a reset, not a fault");
    assert!(!rig.fw.is_open());
}

#[test]
fn entering_through_the_call_gate_opens_the_firewall() {
    // Walking the gate is what makes the protected data reachable; where the
    // gate is and how many fetches it takes is the next test's business.
    let rig = Rig::new();
    rig.poke(NVDS, 0xc0ff_ee00);
    rig.poke(VDS, 0x5eed_0001);
    rig.arm();

    assert_eq!(rig.read(NVDS), Err(BusError::Protected), "closed");
    assert_eq!(rig.resets(), 1);

    rig.enter();
    assert_eq!(rig.read(NVDS).ok(), Some(0xc0ff_ee00));
    assert_eq!(rig.read(VDS).ok(), Some(0x5eed_0001));
    assert!(rig.fetch(INSIDE_CODE).is_ok(), "and the code runs");
    assert_eq!(rig.resets(), 1, "nothing else reset the machine");
}

#[test]
fn the_call_gate_is_the_second_word_and_the_first_is_always_closed() {
    // RM0351 §4.3.6: the gate "is composed of 3 words located on the first
    // three 32-bit addresses of the base address of the code segment" — a
    // dummy first word "always closed in order to protect the call gate opening
    // from an access due to a prefetch buffer", then the two that are the gate.
    // "To open the Firewall, the code currently executed must jump to the 2nd
    // word of the call gate and execute the code from this point."
    let rig = Rig::new();
    rig.arm();

    assert_eq!(
        rig.fetch(CODE),
        Err(BusError::Protected),
        "the dummy word is not an entry point"
    );
    assert_eq!(rig.resets(), 1);
    assert!(!rig.fw.is_open());

    assert!(rig.fetch(GATE).is_ok(), "the entry is CSSA + 4");
    assert!(!rig.fw.is_open(), "one word is not the sequence");
    assert!(rig.fetch(GATE_3RD).is_ok());
    assert!(rig.fw.is_open(), "and the second word of the gate opens it");
    assert_eq!(rig.resets(), 1);
}

#[test]
fn an_intermediate_fetch_throws_the_gate_sequence_away() {
    // §4.3.6 again: "The 2nd word and 3rd word execution must not be
    // interrupted by any intermediate instruction fetch; otherwise, the
    // Firewall is not considered open and comes back to a close state. Then,
    // executing the 3rd word after receiving the intermediate instruction fetch
    // would generate a system reset as a consequence."
    let rig = Rig::new();
    rig.arm();
    assert!(rig.fetch(GATE).is_ok());
    assert!(rig.fetch(OUTSIDE).is_ok(), "something else got a cycle");
    assert!(!rig.fw.is_open());
    assert_eq!(rig.fetch(GATE_3RD), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
    assert!(!rig.fw.is_open());

    // And the sequence is startable again from the top, which is what a caller
    // that simply branched to the gate a second time would do.
    rig.enter();
}

#[test]
fn a_core_that_fetches_by_the_halfword_walks_the_gate_by_the_word() {
    // The gate is three *words* on a bus that fetches words. A core model that
    // asks for `+4`, `+6`, `+8`, `+10` — two Thumb instructions per word — is
    // making the same two bus fetches, and `+6` is not an intermediate one.
    let half = |rig: &Rig, addr: u64| {
        rig.cpu.read(
            addr,
            Width::U16,
            MemAttrs {
                purpose: AccessPurpose::FETCH,
                ..MemAttrs::DEFAULT
            },
        )
    };
    let rig = Rig::new();
    rig.arm();
    assert!(half(&rig, GATE).is_ok());
    assert!(
        half(&rig, GATE + 2).is_ok(),
        "the rest of the gate's second word"
    );
    assert!(!rig.fw.is_open());
    assert!(half(&rig, GATE_3RD).is_ok());
    assert!(rig.fw.is_open());
    assert!(half(&rig, GATE_3RD + 2).is_ok());
    assert_eq!(rig.resets(), 0);

    // And the word is the unit both ways: the second half of the *dummy*
    // word is the dummy word, and a reset.
    let rig = Rig::new();
    rig.arm();
    assert_eq!(half(&rig, CODE + 2), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
}

#[test]
fn the_third_gate_word_on_its_own_is_a_reset() {
    // The half-sequence attack: jump straight at the word that opens the
    // firewall and skip the one that arms it.
    let rig = Rig::new();
    rig.arm();
    assert_eq!(rig.fetch(GATE_3RD), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
    assert!(!rig.fw.is_open());
}

#[test]
fn the_gate_words_are_open_to_fetches_and_not_to_loads() {
    // "Always opened" in §4.3.6 is about execution. Unprotected code that
    // *loads* from the gate is reading the protected flash, which is the thing
    // the peripheral exists to stop — and reading the gate is how you would
    // find out what the protected routine does.
    let rig = Rig::new();
    rig.arm();
    assert_eq!(rig.read(GATE), Err(BusError::Protected));
    assert_eq!(rig.read(GATE_3RD), Err(BusError::Protected));
    assert_eq!(rig.resets(), 2);
    assert!(!rig.fw.is_open());
}

#[test]
fn the_volatile_segment_has_a_call_gate_when_it_is_executable_and_unshared() {
    // §4.3.6: the same three words, "of the code segment *and* of the Volatile
    // data segment if it is declared as not shared (VDS = 0) and executable
    // (VDE = 1)" — which is how a routine that has to run from RAM is entered.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW + 0x20, CR_VDE);

    assert_eq!(rig.fetch(VDS), Err(BusError::Protected), "the dummy word");
    assert_eq!(rig.resets(), 1);
    assert!(rig.fetch(VDS + 4).is_ok());
    assert!(rig.fetch(VDS + 8).is_ok());
    assert!(rig.fw.is_open());
    assert!(
        rig.read(NVDS).is_ok(),
        "and it is the same firewall, so the flash data is reachable too"
    );
    assert_eq!(rig.resets(), 1);
}

#[test]
fn a_shared_volatile_segment_has_no_gate_to_walk() {
    // With `VDS` set the segment is not fenced, so `VDSSA + 4` is just memory:
    // fetching it neither opens anything nor resets anything.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW + 0x20, CR_VDS | CR_VDE);
    assert!(rig.fetch(VDS + 4).is_ok());
    assert!(rig.fetch(VDS + 8).is_ok());
    assert!(!rig.fw.is_open(), "a shared segment opened the firewall");
    assert_eq!(rig.resets(), 0);
    assert_eq!(rig.read(NVDS), Err(BusError::Protected), "still closed");
}

#[test]
fn an_interrupt_taken_while_open_closes_it() {
    // The case this device exists to get right, and the one the issue names.
    //
    // RM0351 §4.3.2: "if an interrupt comes while the protected code is
    // executed (Firewall opened), the Firewall will be closed as soon as the
    // interrupt subroutine is executed. When the code returns back to the
    // protected code area, a Firewall alarm will raise since the call gate
    // sequence will not be applied and a reset will be generated."
    //
    // AN4730 §2.2 makes the precondition explicit: this is the shape where the
    // call gate "does not manage the bit FPA (keeping the bit at 1)". The
    // firewall has no idea an exception was taken — it sees a fetch outside the
    // code segment with `FPA` set, which is the documented exit, so it closes.
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    rig.poke(FW + 0x20, CR_FPA);

    // Exception entry on a Cortex-M: the core reads the vector, then fetches
    // the handler. The vector read is a *data* access and leaves nothing.
    assert!(rig.read(VECTORS).is_ok());
    assert!(rig.fw.is_open(), "reading a vector is not leaving");

    assert!(rig.fetch(HANDLER).is_ok(), "the handler runs, unprotected");
    assert!(!rig.fw.is_open(), "and the firewall closed behind it");
    assert_eq!(rig.resets(), 0, "no reset on the way in");
    assert_eq!(
        rig.read(FW + 0x20).ok(),
        Some(0),
        "the hardware cleared FPA as it closed"
    );
    assert_eq!(
        rig.read(NVDS),
        Err(BusError::Protected),
        "the handler cannot reach the protected data"
    );
    assert_eq!(rig.resets(), 1);
}

#[test]
fn returning_from_that_interrupt_into_the_protected_code_resets() {
    // The other half of §4.3.2's sentence, and the reason the closing is not a
    // reprieve: `BX LR` lands in the middle of the protected routine, which is
    // the illegal entry — "the call gate sequence will not be applied".
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    rig.poke(FW + 0x20, CR_FPA);
    assert!(rig.fetch(HANDLER).is_ok());
    assert!(!rig.fw.is_open());

    assert_eq!(rig.fetch(INSIDE_CODE), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
}

#[test]
fn an_interrupt_taken_with_the_pre_arm_clear_resets_at_once() {
    // The other `FPA` case, and the one a call gate written to AN4730's own
    // Figure 4 produces — that gate clears `FPA` on entry and only sets it
    // again after cleaning the context. AN4730 §2.2: "If the Call gate function
    // coding is managing the FPA bit as in Figure 4, the reset is generated by
    // the FIREWALL as soon as the interrupt is served."
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    assert!(rig.read(VECTORS).is_ok());
    assert_eq!(rig.fetch(HANDLER), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
    // What the open/closed bit reads as afterwards is not this device's answer
    // to give: the pulse is a *system* reset, and on a board it comes back
    // through `Device::reset` and takes the whole state machine to idle. The
    // rig has no machine behind the wire, which is exactly why it can count
    // pulses.
}

#[test]
fn the_firewall_cannot_tell_an_exception_from_a_branch() {
    // Which is the whole finding, stated as a test: the two sequences above are
    // byte-for-byte the ordinary exit, so nothing in this device asks the core
    // whether an exception was taken. If that ever stops being true, this fails.
    let by_branch = Rig::new();
    by_branch.arm();
    by_branch.enter();
    by_branch.poke(FW + 0x20, CR_FPA);
    assert!(by_branch.fetch(HANDLER).is_ok());

    let by_exception = Rig::new();
    by_exception.arm();
    by_exception.enter();
    by_exception.poke(FW + 0x20, CR_FPA);
    assert!(by_exception.read(VECTORS).is_ok());
    assert!(by_exception.fetch(HANDLER).is_ok());

    assert_eq!(by_branch.fw.is_open(), by_exception.fw.is_open());
    assert_eq!(by_branch.resets(), by_exception.resets());
    assert_eq!(
        by_branch.read(FW + 0x20).ok(),
        by_exception.read(FW + 0x20).ok()
    );
}

#[test]
fn reading_the_nvds_from_outside_while_closed_resets() {
    let rig = Rig::new();
    rig.arm();
    assert_eq!(rig.read(NVDS), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
    // A *write* is no better, and neither is a fetch: the segment is fenced in
    // every direction.
    assert_eq!(rig.write(NVDS, 1), Err(BusError::Protected));
    assert_eq!(rig.fetch(NVDS), Err(BusError::Protected));
    assert_eq!(rig.resets(), 3);
}

#[test]
fn an_illegal_read_does_not_hand_over_the_bytes() {
    // The reset is the headline, but the byte is the point: a model that
    // completed the access and *then* reset would have published the secret.
    let rig = Rig::new();
    rig.poke(NVDS, 0xdead_beef);
    rig.arm();
    assert!(rig.read(NVDS).is_err());
}

#[test]
fn leaving_the_code_segment_without_fpa_resets_and_with_it_closes() {
    // RM0351 §4.4.7, and ST's own HAL: "when FPA bit is set, any code executed
    // outside the protected segment will close the Firewall"; when it is
    // clear, that same fetch "will generate a system reset".
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    assert_eq!(rig.fetch(OUTSIDE), Err(BusError::Protected), "no pre-arm");
    assert_eq!(rig.resets(), 1);

    // Again, this time through the documented exit.
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    rig.poke(FW + 0x20, CR_FPA);
    assert!(rig.fetch(OUTSIDE).is_ok(), "the pre-armed exit");
    assert_eq!(rig.resets(), 0);
    assert!(!rig.fw.is_open(), "and it closed behind itself");
    assert_eq!(
        rig.read(FW + 0x20).ok(),
        Some(0),
        "the hardware clears FPA as it closes, so the next exit needs its own"
    );
    // Which it does: the protected data is out of reach again.
    assert_eq!(rig.read(NVDS), Err(BusError::Protected));
}

#[test]
fn returning_from_the_code_segment_closes_the_firewall_again() {
    // The whole call-and-return, twice, which is what a trusted-firmware
    // service looks like from the caller's side.
    let rig = Rig::new();
    rig.poke(NVDS, 0x1234_5678);
    rig.arm();
    for _ in 0..2 {
        rig.enter();
        assert_eq!(rig.read(NVDS).ok(), Some(0x1234_5678));
        rig.poke(FW + 0x20, CR_FPA);
        assert!(rig.fetch(OUTSIDE).is_ok());
        assert!(!rig.fw.is_open());
        assert_eq!(rig.read(NVDS), Err(BusError::Protected));
    }
    assert_eq!(rig.resets(), 2, "one per attempt from outside, and no more");
}

#[test]
fn a_data_access_outside_the_segments_does_not_close_an_open_firewall() {
    // Only a *fetch* moves the state machine. Protected code that loads from
    // an unprotected buffer is doing exactly what it is there for.
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    assert!(rig.read(OUTSIDE).is_ok());
    assert!(rig.write(OUTSIDE, 7).is_ok());
    assert!(rig.fw.is_open(), "a load closed the firewall");
    assert_eq!(rig.resets(), 0);
}

#[test]
fn the_vds_is_readable_from_outside_when_vds_is_set_and_not_otherwise() {
    let rig = Rig::new();
    rig.poke(VDS, 0xabcd_0123);
    rig.arm();
    assert_eq!(rig.read(VDS), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);

    // `FW_CR.VDS`: the volatile data segment is shared with non-protected code.
    // RM0351 §4.3.4, Table 18: "Read/write/execute accesses allowed if VDS = 1
    // (whatever VDE bit value)", because "the VDS bit gets priority over the
    // VDE bit, this last bit value being ignored in such a case".
    rig.poke(FW + 0x20, CR_VDS);
    assert_eq!(rig.read(VDS).ok(), Some(0xabcd_0123));
    assert!(rig.write(VDS, 4).is_ok());
    assert!(rig.fetch(VDS).is_ok(), "shared, so `VDE` is not consulted");
    assert_eq!(rig.resets(), 1);
}

#[test]
fn a_shared_volatile_segment_is_outside_the_protected_code() {
    // The other half of `VDS` outranking `VDE`, and the half that is not about
    // permissions: shared memory is ordinary memory, so running out of it is
    // *leaving* the protected code and needs the pre-arm like any other exit.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW + 0x20, CR_VDS | CR_VDE);
    rig.enter();
    assert_eq!(rig.fetch(VDS), Err(BusError::Protected), "no pre-arm");
    assert_eq!(rig.resets(), 1);
}

#[test]
fn vde_makes_the_volatile_segment_part_of_the_protected_code() {
    // With `VDE` set, a fetch in the volatile data segment has not left the
    // protected code, so the firewall stays open — which is the point of
    // running a routine out of RAM.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW + 0x20, CR_VDE);
    rig.enter();
    assert!(rig.fetch(VDS).is_ok());
    assert!(rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
    // And leaving *that* still needs the pre-arm.
    assert_eq!(rig.fetch(OUTSIDE), Err(BusError::Protected));
}

#[test]
fn a_dma_write_into_a_closed_vds_resets_the_machine() {
    // A master is judged by address alone and gets the `dma` window, not the
    // processor's: RM0351 §4.3.4, "All DMA accesses to the protected segments
    // are forbidden, whatever the Firewall state, and generate a system reset."
    let rig = Rig::new();
    rig.arm();
    let attrs = MemAttrs {
        requester: RequesterId::ANONYMOUS,
        ..MemAttrs::DEFAULT
    };
    assert_eq!(
        rig.dma.write(VDS, Width::U32, 0x99, attrs),
        Err(BusError::Protected)
    );
    assert_eq!(rig.resets(), 1);
}

#[test]
fn a_master_is_refused_every_segment_in_every_state() {
    // "Whatever the Firewall state" is the whole reason a master cannot be
    // handed the window the core gets: while the firewall is open the code
    // segment is readable by the processor and still a reset for DMA. Nor does
    // `VDS` help — sharing is a rule about the processor.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW + 0x20, CR_VDS);
    rig.enter();
    let attrs = MemAttrs {
        requester: RequesterId::ANONYMOUS,
        ..MemAttrs::DEFAULT
    };
    let mut expected = 0;
    for addr in [CODE, GATE, NVDS, VDS] {
        assert_eq!(
            rig.dma.read(addr, Width::U32, attrs),
            Err(BusError::Protected),
            "a master reached {addr:#x}"
        );
        expected += 1;
        assert_eq!(rig.resets(), expected);
    }
    assert!(rig.fw.is_open(), "and none of it moved the state machine");
    // Unprotected memory is still a master's to use, which is where a design
    // that wants DMA puts its buffers.
    assert!(rig.dma.read(OUTSIDE, Width::U32, attrs).is_ok());
    assert_eq!(rig.resets(), expected);
}

#[test]
fn segment_registers_are_read_only_once_fwdis_is_cleared() {
    // RM0351 §4.4: the segment registers are writable only while the firewall
    // is disabled. `FW_CR` is not one of them — `FPA` has to be settable from
    // inside the protected code.
    let rig = Rig::new();
    rig.arm();
    rig.poke(FW_CSSA, 0x0000_4000);
    assert_eq!(rig.read(FW_CSSA).ok(), Some(u64::from(CSSA)), "CSSA moved");
    rig.poke(FW + 0x14, 0x0000_ffc0);
    assert_eq!(rig.read(FW + 0x14).ok(), Some(u64::from(VDSL)));
    rig.poke(FW + 0x20, CR_FPA);
    assert_eq!(
        rig.read(FW + 0x20).ok(),
        Some(u64::from(CR_FPA)),
        "CR is not"
    );
}

#[test]
fn the_register_fields_are_granular_and_the_reserved_bits_read_zero() {
    // 256 bytes for the two flash segments, 64 for the volatile one, and the
    // bits above the field belong to nobody (RM0351 §4.4.1–§4.4.6).
    let rig = Rig::new();
    rig.poke(FW_CSSA, 0xffff_ffff);
    assert_eq!(rig.read(FW_CSSA).ok(), Some(u64::from(SSA_MASK)));
    rig.poke(FW + 0x04, 0xffff_ffff);
    assert_eq!(rig.read(FW + 0x04).ok(), Some(u64::from(SL_MASK)));
    rig.poke(FW + 0x10, 0xffff_ffff);
    // `FW_VDSSA_ADD_Msk` in `stm32l476xx.h`: `ADD[16:6]`, bit 17 being
    // "reserved for STM32L47x/L48x devices" (RM0351 Rev 11 §4.4.5).
    assert_eq!(rig.read(FW + 0x10).ok(), Some(0x0001_ffc0));
    rig.poke(FW + 0x20, 0xffff_ffff);
    assert_eq!(rig.read(FW + 0x20).ok(), Some(u64::from(CR_MASK)));
}

#[test]
fn an_l49x_or_l4plus_volatile_segment_has_bit_seventeen() {
    // `FW_VDSSA_ADD_Msk` and `FW_VDSL_LENG_Msk` are `0x0003FFC0` in
    // `stm32l496xx.h` and `stm32l4s5xx.h`: SRAM1 is 256 KiB on an L49x and
    // 192 KiB on an L4+, past what seventeen bits reach.
    let fw = Firewall::new(&Props::new().with("vds-bits", Value::from(18u64))).unwrap();
    let regs = Registers {
        shared: Arc::clone(&fw.shared),
    };
    for offset in [0x10, 0x14] {
        regs.write(offset, &u32::MAX.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        let mut word = [0u8; 4];
        regs.read(offset, &mut word, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(word), 0x0003_ffc0, "at {offset:#x}");
    }
    assert!(
        Firewall::new(&Props::new().with("vds-bits", Value::from(19u64))).is_err(),
        "no L4 has a nineteenth bit"
    );
}

#[test]
fn a_zero_length_segment_is_disabled() {
    // Which is why the reset state protects nothing: every length is zero.
    let rig = Rig::new();
    rig.poke(FW_CSSA, CSSA);
    rig.poke(FW + 0x08, NVDSSA);
    rig.fw.set_fwdis(false);
    assert!(rig.fetch(INSIDE_CODE).is_ok());
    assert!(rig.read(NVDS).is_ok());
    assert_eq!(rig.resets(), 0);
}

// The only test here that needs a *second* device. `syscfg` lives behind
// `dev-stm32-exti`, so without this gate a build of `dev-stm32-firewall` alone
// fails to compile its tests — which `cargo build` does not notice and the
// feature sweep's `cargo test` does.
#[cfg(feature = "dev-stm32-exti")]
#[test]
fn fwdis_from_a_real_syscfg_is_what_switches_the_firewall_on() {
    // The seam the issue is about: `SYSCFG_CFGR1.FWDIS` had no reader, so
    // clearing it enabled no protection. Two real devices and a real wire.
    use crate::dev::stm32::syscfg::{self, Syscfg};

    let rig = Rig::new();
    rig.poke(FW_CSSA, CSSA);
    rig.poke(FW + 0x04, CSL);

    let syscfg = Syscfg::build(syscfg::Variant::L4, 8, 0);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(rig.fw.as_ref(), "fwdis", &[id]).expect("the firewall has one");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    Device::connect(&syscfg, "fwdis", WireSource::new(wire, id)).expect("SYSCFG drives it");

    // `FWDIS` resets high, and connecting published that, so the firewall is
    // still idle.
    assert!(rig.fw.disabled());
    assert!(rig.fetch(INSIDE_CODE).is_ok());

    // Clearing it — the one write a trusted bootloader makes — arms the fence.
    let sys = Arc::new(AddressSpace::new("apb2", 32));
    sys.topology()
        .map(Device::region(&syscfg, "regs").expect("regs"), 0x4001_0000)
        .expect("SYSCFG maps");
    sys.write(0x4001_0004, Width::U32, 0, MemAttrs::DEFAULT)
        .expect("CFGR1");
    assert!(!rig.fw.disabled());
    assert_eq!(rig.fetch(INSIDE_CODE), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);

    // And only a system reset puts it back, which is `FWDIS`'s own latch.
    Device::reset(&syscfg, ResetKind::Cold);
    assert!(rig.fw.disabled());
}

#[test]
fn a_debug_access_neither_resets_nor_moves_the_state_machine() {
    // `ROADMAP.md` §15, invariant 5. A debugger that rebooted the machine by
    // looking at the protected flash would be unusable, and one whose read
    // counted as a call-gate entry would be worse.
    let rig = Rig::new();
    rig.poke(NVDS, 0x0bad_c0de);
    rig.arm();
    assert_eq!(
        rig.cpu.read(NVDS, Width::U32, MemAttrs::DEBUG).ok(),
        Some(0x0bad_c0de)
    );
    assert_eq!(rig.resets(), 0);
    assert!(!rig.fw.is_open());

    let peek = MemAttrs {
        purpose: AccessPurpose::FETCH,
        ..MemAttrs::DEBUG
    };
    // Both gate words, in order: a disassembly view walking the entry point is
    // precisely AN4730 §2.4.3's scenario, and it must not count as the
    // sequence. Nor may it leave the sequence half-armed for the guest's next
    // real fetch.
    assert!(rig.cpu.read(GATE, Width::U32, peek).is_ok());
    assert!(rig.cpu.read(GATE_3RD, Width::U32, peek).is_ok());
    assert!(!rig.fw.is_open(), "a debugger's peek opened the firewall");
    assert_eq!(rig.resets(), 0);
    assert_eq!(
        rig.fetch(GATE_3RD),
        Err(BusError::Protected),
        "the debugger armed the gate for the guest"
    );

    // And a debug *write* to the registers is refused outright rather than
    // silently moving the fence.
    assert!(
        rig.cpu
            .write(FW + 0x20, Width::U32, 1, MemAttrs::DEBUG)
            .is_err()
    );
}

/// What the filter tells `core::idle`, in each state: steady where the access
/// would pass and change nothing, and the memory behind agrees.
#[test]
fn the_filter_calls_an_access_steady_only_where_it_passes_unchanged() {
    use crate::core::idle::StoreKind;
    let rig = Rig::new();
    let steady = |addr| rig.cpu.steady_read(addr, Width::U32);
    let fetch = |addr| rig.cpu.steady_fetch(addr, Width::U16);
    let store = |addr| rig.cpu.store_kind(addr, Width::U32);

    // Disabled: nothing is judged, so it is the memory's answer — RAM is
    // steady and its stores plain, the register block is neither.
    assert!(steady(SRAM) && steady(NVDS) && fetch(INSIDE_CODE) && fetch(GATE));
    assert_eq!(store(SRAM), StoreKind::Register);
    assert!(!steady(FW_CSSA));
    assert_eq!(store(FW_CSSA), StoreKind::Other);

    // Closed: outside the segments as before; inside them a reset, and the
    // gate's words move the sequence.
    rig.arm();
    assert!(steady(SRAM) && steady(OUTSIDE) && fetch(OUTSIDE));
    assert_eq!(store(SRAM), StoreKind::Register);
    assert!(!steady(NVDS) && !steady(VDS) && !steady(INSIDE_CODE));
    assert!(!fetch(INSIDE_CODE) && !fetch(GATE) && !fetch(GATE_3RD));
    assert_eq!(store(VDS), StoreKind::Other);

    // Half way through the gate: every fetch but the gate's own word throws
    // the sequence away. Data is not judged by the sequence.
    assert!(rig.fetch(GATE).is_ok());
    assert!(!fetch(OUTSIDE) && !fetch(GATE));
    assert!(steady(SRAM));
    assert!(rig.fetch(GATE_3RD).is_ok());
    assert!(rig.fw.is_open());

    // Open: data anywhere, fetches inside the protected code — but never the
    // gate's words, which would pass again once the sequence were armed.
    assert!(steady(NVDS) && steady(SRAM) && steady(OUTSIDE));
    assert_eq!(store(NVDS), StoreKind::Register);
    assert!(fetch(INSIDE_CODE));
    assert!(!fetch(OUTSIDE) && !fetch(GATE) && !fetch(GATE_3RD));

    // And asking moved nothing.
    assert!(rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
    assert!(rig.fetch(INSIDE_CODE).is_ok());

    // A master's window: steady outside the segments, in every state.
    let dma = |addr| rig.dma.steady_read(addr, Width::U32);
    assert!(dma(SRAM) && !dma(NVDS) && !dma(INSIDE_CODE));
}

#[test]
fn an_unbound_filter_answers_rather_than_panicking() {
    // Constructed and mapped but never bound: the region has no memory behind
    // it and says so.
    let fw = Firewall::build(FLASH, SRAM, 1 << 32);
    let space = Arc::new(AddressSpace::new("cpubus", 32));
    space
        .topology()
        .map(Device::region(&fw, "bus").expect("bus"), 0)
        .expect("maps");
    assert_eq!(
        space.read(FLASH, Width::U32, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );
}

#[test]
fn only_a_full_word_is_a_legal_register_access() {
    let fw = Firewall::build(FLASH, SRAM, 1 << 32);
    let space = Arc::new(AddressSpace::new("apb2", 32));
    space
        .topology()
        .map(Device::region(&fw, "regs").expect("regs"), FW)
        .expect("maps");
    assert_eq!(
        space.read(FW, Width::U8, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert!(space.read(FW, Width::U32, MemAttrs::DEFAULT).is_ok());
}

#[test]
fn a_reset_takes_it_back_to_idle() {
    let rig = Rig::new();
    rig.arm();
    rig.enter();
    Device::reset(rig.fw.as_ref(), ResetKind::Warm);
    assert!(rig.fw.disabled(), "FWDIS is high again");
    assert!(!rig.fw.is_open());
    assert_eq!(rig.read(FW_CSSA).ok(), Some(0), "and the segments are gone");
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Rig::new();
    saved.arm();
    saved.poke(FW + 0x20, CR_VDS | CR_VDE);
    saved.enter();

    let restored = Rig::new();
    round_trip(saved.fw.as_ref(), restored.fw.as_ref());

    for offset in [0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x20] {
        assert_eq!(
            restored.read(FW + offset).ok(),
            saved.read(FW + offset).ok(),
            "register {offset:#x}"
        );
    }
    // The two bits with no register came across too: the firewall is still on
    // and still open, so the protected data is still reachable and the next
    // exit still needs a pre-arm.
    assert!(!restored.fw.disabled());
    assert!(restored.fw.is_open());
    assert!(restored.read(NVDS).is_ok());
    assert_eq!(restored.fetch(OUTSIDE), Err(BusError::Protected));
}

/// Save `from`'s chunk and load it into `to`.
fn round_trip(from: &Firewall, to: &Firewall) {
    let mut shape = MachineShape::new();
    shape.add_device("fw", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fw", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(from, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("fw", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(to, &mut chunk.reader()).unwrap();
}

#[test]
fn an_unclocked_register_block_hears_nothing() {
    // Step 1 of §4.3.5's initialization procedure is "configure the RCC to
    // enable the clock to the Firewall module", and §6.4.16 puts that in
    // `RCC_APB2ENR.FWEN`. A firmware that skipped it writes its segments into a
    // block that is not listening, which is a much better failure than a
    // firewall that quietly worked without its clock.
    let rig = Rig::new();
    assert!(rig.fw.clocked(), "an unwired `clken` leaves it clocked");

    rig.fw.set_clken(false);
    rig.poke(FW_CSSA, CSSA);
    rig.poke(FW + 0x04, CSL);
    assert_eq!(rig.read(FW_CSSA).ok(), Some(0), "the write went nowhere");
    assert_eq!(rig.read(FW + 0x04).ok(), Some(0));

    rig.fw.set_clken(true);
    rig.poke(FW_CSSA, CSSA);
    assert_eq!(rig.read(FW_CSSA).ok(), Some(u64::from(CSSA)));
}

#[test]
fn clken_comes_from_a_wire_like_fwdis_does() {
    // On a board this is `wire rcc.apb2en7 -> fw.clken`, and `FWEN` is "set by
    // software, reset by hardware. Software can only write 1" (§6.4.16) — so in
    // practice the level only ever rises. The pin is an ordinary level input
    // all the same: enforcing the RCC's write-once rule is the RCC's business,
    // and a firewall that quietly ignored a low would hide the day it does not.
    let rig = Rig::new();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(rig.fw.as_ref(), "clken", &[id]).expect("the firewall has one");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    let source = WireSource::new(wire, id);

    assert!(source.raise(), "software sets FWEN");
    assert!(rig.fw.clocked());
    rig.poke(FW_CSSA, CSSA);
    assert_eq!(rig.read(FW_CSSA).ok(), Some(u64::from(CSSA)));

    assert!(source.lower());
    assert!(!rig.fw.clocked());
    rig.poke(FW + 0x04, CSL);
    assert_eq!(rig.read(FW + 0x04).ok(), Some(0), "deaf again");
}

#[test]
fn a_snapshot_carries_a_half_finished_call_gate() {
    // The gate's two fetches have no register between them, so a snapshot taken
    // in the middle of the sequence has to remember it. Drop it and the
    // restored machine resets on the very next instruction of a routine that
    // was doing nothing wrong.
    let saved = Rig::new();
    saved.arm();
    assert!(saved.fetch(GATE).is_ok(), "the second word, and no more");
    assert!(!saved.fw.is_open());

    let restored = Rig::new();
    round_trip(saved.fw.as_ref(), restored.fw.as_ref());

    assert!(restored.fetch(GATE_3RD).is_ok(), "the sequence survived");
    assert!(restored.fw.is_open());
    assert_eq!(restored.resets(), 0);
}

#[test]
fn a_snapshot_of_a_differently_placed_firewall_is_refused() {
    let saved = Firewall::build(FLASH, SRAM, 1 << 32);
    let mut shape = MachineShape::new();
    shape.add_device("fw", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fw", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("fw", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let other = Firewall::build(0x0801_0000, SRAM, 1 << 32);
    assert!(Device::load(&other, &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    assert!(Firewall::new(&Props::new()).is_ok());
    assert!(
        Firewall::new(&Props::new().with("flash_base", Value::from(0x0800_0000u64))).is_err(),
        "an underscore is not a hyphen"
    );
    assert!(Firewall::new(&Props::new().with("bus-size", Value::from(0u64))).is_err());
}

#[test]
fn the_class_is_registrable_and_constructs_through_the_registry() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
}

#[test]
fn the_schema_and_the_device_agree_about_pins_and_regions() {
    let fw = Firewall::build(FLASH, SRAM, 1 << 32);
    let schema = schema();
    assert!(schema.port_named("reset").is_some());
    assert!(schema.port_named("fwdis").is_some());
    assert!(schema.port_named("clken").is_some());
    // §4.3.2: "There is no interrupt generated by the Firewall."
    assert!(schema.port_named("irq").is_none());
    assert!(Device::sink(&fw, "fwdis", &[WireId::new(1)]).is_some());
    assert!(Device::sink(&fw, "clken", &[WireId::new(1)]).is_some());
    assert!(Device::sink(&fw, "reset", &[WireId::new(1)]).is_none());
    for name in ["", "regs", "bus", "dma"] {
        assert!(Device::region(&fw, name).is_some(), "{name}");
    }
    assert!(Device::region(&fw, "code").is_none());
}

/// The cycle `virtio.mmio` was found to have, in the shape this file had it.
///
/// A cycle is invisible to `Drop` — nothing runs, which is the defect — but it
/// is exactly visible as a `Weak` that still upgrades after the last strong
/// handle is gone. Both halves are already in the rig: the register block is
/// mapped into `mem`, because the processor reaches it only through the
/// filter, and the filter forwards to `mem`.
#[test]
fn the_filter_does_not_keep_the_map_it_fences_alive() {
    let rig = Rig::new();
    rig.arm();
    // The rig is this device's machine, so its handle must be the only strong
    // one: the filter, the register block and both windows are all reachable
    // from the map, and none of them may own it back.
    let mem = rig.mem;
    assert_eq!(
        Arc::strong_count(&mem),
        1,
        "something else holds the fenced map: the filter keeps it strongly"
    );
    let watch = Arc::downgrade(&mem);
    drop(mem);
    assert!(
        watch.upgrade().is_none(),
        "the fenced map outlived its last owner"
    );
    // And the filter is still a filter: a map that has gone answers nothing
    // rather than panicking or inventing a value.
    assert!(
        rig.cpu.read(SRAM, Width::U32, MemAttrs::DEFAULT).is_err(),
        "a filter with no downstream must refuse"
    );
}

// ---------------------------------------------------------------------------
// The fast path
// ---------------------------------------------------------------------------

/// Addresses a random walk picks from: every segment's edges, the gate
/// words and the halfwords inside them, and ordinary memory on both sides.
const PROBES: &[u64] = &[
    SRAM2,
    SRAM2 + 0x40,
    CODE - 4,
    CODE - 2,
    CODE,
    GATE,
    GATE + 2,
    GATE_3RD,
    GATE_3RD + 2,
    INSIDE_CODE,
    CODE + CSL as u64 - 2,
    CODE + CSL as u64,
    CODE + 0x100,
    OUTSIDE,
    VECTORS,
    HANDLER,
    NVDS - 2,
    NVDS,
    NVDS + NVDSL as u64 - 2,
    NVDS + NVDSL as u64,
    VDS - 4,
    VDS,
    VDS + 4,
    VDS + 6,
    VDS + 8,
    VDS + 0x40,
    VDS + VDSL as u64,
    SRAM,
    SRAM + 0x3000,
];

/// One step of a walk, applied to a rig; what it answered.
fn step(rig: &Rig, op: u64, at: u64, len: u64, value: u32) -> MemResult<u64> {
    let width = if len == 2 { Width::U16 } else { Width::U32 };
    let fetch = MemAttrs {
        purpose: AccessPurpose::FETCH,
        ..MemAttrs::DEFAULT
    };
    match op {
        0..=39 => rig.cpu.read(at, width, fetch),
        40..=59 => rig.cpu.read(at, width, MemAttrs::DEFAULT),
        60..=69 => rig
            .cpu
            .write(at, width, u64::from(value), MemAttrs::DEFAULT)
            .map(|()| 0),
        70..=79 => rig.dma.read(at, width, MemAttrs::DEFAULT),
        80..=83 => {
            // Walk the gate whole, so the walk spends time open.
            let second = rig.cpu.read(GATE, Width::U32, fetch);
            let third = rig.cpu.read(GATE_3RD, Width::U32, fetch);
            second.and(third)
        }
        // `FW_CR`: `FPA`, `VDS` and `VDE` in every combination.
        84..=87 => rig.write(FW + 0x20, value & CR_MASK).map(|()| 0),
        88..=91 => {
            // A segment register, which takes the write only while disabled.
            let reg = [0x00, 0x04, 0x08, 0x0c, 0x10, 0x14][(value % 6) as usize];
            let v = [CSSA, CSL, NVDSSA, NVDSL, VDSSA, VDSL, 0, 0x100, 0x40][(value % 9) as usize];
            rig.write(FW + reg, v).map(|()| 0)
        }
        92..=95 => {
            rig.fw.set_fwdis(value & 1 != 0);
            Ok(0)
        }
        96..=97 => {
            Device::reset(rig.fw.as_ref(), ResetKind::Cold);
            Ok(0)
        }
        _ => {
            rig.arm();
            Ok(0)
        }
    }
}

#[test]
fn the_fast_path_decides_exactly_what_the_lock_does() {
    // The fast path is derived state and only ever a subset of the slow one
    // (`Fast`): wherever it answers, the lock would have said `Allow` and
    // moved nothing. So a firewall with it and one without, handed the same
    // accesses, must give the same answers, pulse reset the same number of
    // times, and stand in the same state after every one of them.
    let fast = Rig::new();
    let slow = Rig::new();
    slow.fw.shared.fast.off.store(true, Ordering::Relaxed);
    for rig in [&fast, &slow] {
        rig.arm();
    }
    let mut seed: u64 = 0x9e37_79b9_7f4a_7c15;
    let mut next = || {
        // A 64-bit LCG (Knuth's MMIX constants): deterministic, and enough to
        // stir a walk.
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        seed >> 33
    };
    let (mut answered, mut open) = (0u32, 0u32);
    for n in 0..20_000 {
        let op = next() % 100;
        let at = PROBES[(next() % PROBES.len() as u64) as usize];
        let len = if next() % 2 == 0 { 2 } else { 4 };
        let value = next() as u32;
        let state = *fast.fw.shared.state.lock();
        let kind = match op {
            0..=39 => Some(Kind::Fetch),
            40..=69 => Some(Kind::Data),
            70..=79 => Some(Kind::Master),
            _ => None,
        };
        if kind.is_some_and(|k| fast.fw.shared.fast.allows(at, len, k)) {
            answered += 1;
        }
        // What `core::idle` is told: the fast path only ever answers first,
        // so the answers are the lock's.
        for (master, fetch) in [
            (Master::Cpu, true),
            (Master::Cpu, false),
            (Master::Dma, false),
        ] {
            assert_eq!(
                fast.fw.shared.passes(master, at, len, fetch),
                slow.fw.shared.passes(master, at, len, fetch),
                "step {n}: passes({master:?}, {at:#x}/{len}, fetch {fetch}), from {state:?}"
            );
        }
        let a = step(&fast, op, at, len, value);
        let b = step(&slow, op, at, len, value);
        assert_eq!(a, b, "step {n}: op {op} at {at:#x}/{len}, from {state:?}");
        assert_eq!(fast.resets(), slow.resets(), "step {n}: reset pulses");
        // One state lock at a time: the two rigs' locks share a rank, and
        // `core::sync` refuses to nest them.
        let after_fast = *fast.fw.shared.state.lock();
        let after_slow = *slow.fw.shared.state.lock();
        assert_eq!(
            after_fast, after_slow,
            "step {n}: op {op} at {at:#x}/{len}, from {state:?}"
        );
        if fast.fw.is_open() {
            open += 1;
        }
    }
    // Not vacuous: the fast path answered a good share of the walk, which
    // reached the open state and pulsed reset along the way.
    assert!(answered > 2_000, "the fast path answered {answered} times");
    assert!(open > 100, "open after only {open} steps");
    assert!(fast.resets() > 100, "{} resets", fast.resets());
}

#[test]
fn the_fast_path_answers_what_each_state_lets_it() {
    let rig = Rig::new();
    let fast = &rig.fw.shared.fast;
    // Disabled: everything.
    assert!(fast.allows(CODE, 4, Kind::Fetch));
    assert!(fast.allows(NVDS, 4, Kind::Master));
    rig.arm();
    // Closed: anything that touches no segment, by anyone.
    for kind in [Kind::Fetch, Kind::Data, Kind::Master] {
        assert!(fast.allows(OUTSIDE, 4, kind), "{kind:?}");
        assert!(!fast.allows(GATE, 4, kind), "{kind:?} at the gate");
        assert!(!fast.allows(CODE - 2, 4, kind), "{kind:?} straddling in");
        assert!(
            !fast.allows(VDS + VDSL as u64 - 1, 1, kind),
            "{kind:?} at the end"
        );
        assert!(
            fast.allows(VDS + VDSL as u64, 1, kind),
            "{kind:?} past the end"
        );
    }
    // Half way through the gate: a fetch anywhere may move the sequence.
    assert!(rig.fetch(GATE).is_ok());
    assert!(!fast.allows(OUTSIDE, 4, Kind::Fetch));
    assert!(!fast.allows(OUTSIDE, 4, Kind::Data));
    assert!(fast.allows(OUTSIDE, 4, Kind::Master));
    // Open: data anywhere, a fetch nowhere (it may be the one that leaves).
    assert!(rig.fetch(GATE_3RD).is_ok());
    assert!(rig.fw.is_open());
    assert!(fast.allows(NVDS, 4, Kind::Data));
    assert!(!fast.allows(OUTSIDE, 4, Kind::Fetch));
    assert!(!fast.allows(NVDS, 4, Kind::Master));
    // A reset withdraws all of it: disabled again.
    Device::reset(rig.fw.as_ref(), ResetKind::Cold);
    assert!(fast.allows(NVDS, 4, Kind::Master));
}

#[test]
fn the_filter_answers_for_steady_reads_and_plain_writes_it_lets_through() {
    use crate::core::idle::StoreKind;
    // Issue #87: behind `fw.bus`, `core::idle` asks the filter whether a load
    // is steady and a store plain, and the filter used to answer no to both
    // — so no poll loop was ever confirmed. It answers what is behind it,
    // wherever it would let the access through without moving.
    let rig = Rig::new();
    let steady = |addr| rig.cpu.steady_read(addr, Width::U32);
    let plain = |addr| rig.cpu.store_kind(addr, Width::U32) == StoreKind::Register;
    let dma_steady = |addr| rig.dma.steady_read(addr, Width::U32);
    // Disabled: what the memory says.
    assert!(steady(SRAM) && plain(SRAM) && steady(CODE));
    // The firewall's own registers answer no for themselves.
    assert!(!steady(FW));
    rig.arm();
    assert!(steady(OUTSIDE) && plain(SRAM) && dma_steady(SRAM));
    for inside in [CODE, GATE, INSIDE_CODE, NVDS, VDS] {
        assert!(!steady(inside), "{inside:#x}");
        assert!(!plain(inside), "{inside:#x}");
        assert!(!dma_steady(inside), "{inside:#x}");
    }
    // Asking moved nothing.
    assert!(!rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
    // Open: a load or a store goes through anywhere untouched. A fetch is
    // asked about separately (`steady_fetch`), and outside the protected
    // code it is the one that leaves.
    rig.enter();
    assert!(plain(NVDS) && plain(SRAM));
    assert!(steady(SRAM) && steady(NVDS));
    assert!(!rig.cpu.steady_fetch(SRAM, Width::U16));
    assert!(rig.fw.is_open());
}

// ---------------------------------------------------------------------------
// The pass-through
// ---------------------------------------------------------------------------

/// A core's and a master's own ways to memory, as `cpu-arm-v7m` keeps them:
/// what the pass-through is for, since only a cache skips the filter.
#[derive(Default)]
struct Caches {
    data: AccessCache,
    code: AccessCache,
    pages: ReadCache,
    dma: AccessCache,
    /// The software TLB a translated core's generated code serves plain
    /// memory from, which resolves a page through the filter where the
    /// whole page is clear (`jit::Tlb`), and is emptied when the core's
    /// space's generation moves — as the v7-M engine's is, at every block
    /// boundary and after every access.
    #[cfg(feature = "jit")]
    tlb: Option<crate::jit::Tlb>,
}

/// The access a TLB makes for `kind`: a hit served from the memory behind
/// the filter, anything else through the space (and the filter), after
/// resynchronising to the space's generation as its owner does.
#[cfg(feature = "jit")]
fn through_tlb(
    rig: &Rig,
    caches: &mut Caches,
    kind: crate::ir::AccessKind,
    at: u64,
    width: Width,
    value: u32,
) -> MemResult<u64> {
    use crate::jit::{Context, Epoch, Tlb};
    let world = Context {
        level: 0,
        translating: false,
    };
    let tlb = caches
        .tlb
        .get_or_insert_with(|| Tlb::with_entries(Arc::clone(&rig.cpu), 64));
    tlb.sync(Epoch {
        topology: rig.cpu.generation(),
        translation: 0,
    });
    match kind {
        crate::ir::AccessKind::Store => tlb
            .write(at, at, width, u64::from(value), world, MemAttrs::DEFAULT)
            .map(|()| 0),
        crate::ir::AccessKind::Fetch => tlb.read(
            kind,
            at,
            at,
            width,
            world,
            MemAttrs {
                purpose: AccessPurpose::FETCH,
                ..MemAttrs::DEFAULT
            },
        ),
        crate::ir::AccessKind::Load => tlb.read(kind, at, at, width, world, MemAttrs::DEFAULT),
    }
}

/// [`step`], with every access the walk makes through `caches` — so wherever
/// the firewall publishes a range clear, through the memory behind it and
/// not through the filter. Fetches go through the page cache or an access
/// cache by turns, as the core's two paths do.
fn step_cached(
    rig: &Rig,
    caches: &mut Caches,
    op: u64,
    at: u64,
    len: u64,
    value: u32,
) -> MemResult<u64> {
    let width = if len == 2 { Width::U16 } else { Width::U32 };
    let fetch = MemAttrs {
        purpose: AccessPurpose::FETCH,
        ..MemAttrs::DEFAULT
    };
    let fetch_at = |caches: &mut Caches, at: u64, width: Width| {
        if value & 1 == 0 {
            caches.pages.read(&rig.cpu, at, width, fetch)
        } else {
            caches.code.fetch(&rig.cpu, at, width, fetch)
        }
    };
    // A third of the loads, stores and fetches go through the software TLB.
    #[cfg(feature = "jit")]
    if value.is_multiple_of(3) {
        use crate::ir::AccessKind;
        let kind = match op {
            0..=39 => Some(AccessKind::Fetch),
            40..=59 => Some(AccessKind::Load),
            60..=69 => Some(AccessKind::Store),
            _ => None,
        };
        if let Some(kind) = kind {
            return through_tlb(rig, caches, kind, at, width, value);
        }
    }
    match op {
        0..=39 => fetch_at(caches, at, width),
        40..=59 => caches.data.load(&rig.cpu, at, width, MemAttrs::DEFAULT),
        60..=69 => caches
            .data
            .write(&rig.cpu, at, width, u64::from(value), MemAttrs::DEFAULT)
            .map(|()| 0),
        70..=79 => caches.dma.read(&rig.dma, at, width, MemAttrs::DEFAULT),
        80..=83 => {
            let second = fetch_at(caches, GATE, Width::U32);
            let third = fetch_at(caches, GATE_3RD, Width::U32);
            second.and(third)
        }
        84..=87 => caches
            .data
            .write(
                &rig.cpu,
                FW + 0x20,
                Width::U32,
                u64::from(value & CR_MASK),
                MemAttrs::DEFAULT,
            )
            .map(|()| 0),
        _ => step(rig, op, at, len, value),
    }
}

#[test]
fn the_pass_through_decides_exactly_what_the_filter_does() {
    // The transparency is derived state, and the contract is that skipping
    // the filter where it publishes a range clear is unobservable. So a rig
    // whose accesses go through caches — which take the memory behind the
    // filter wherever it is clear — and a rig with no fast path and nothing
    // published, handed the same walk, must answer the same, pulse reset the
    // same number of times, stand in the same state after every step, and
    // hold the same bytes at the end.
    let fast = Rig::new();
    let slow = Rig::new();
    slow.fw.shared.fast.off.store(true, Ordering::Relaxed);
    slow.fw.shared.publish(&slow.fw.shared.state.lock());
    assert!(slow.fw.shared.cpu_clear.clear().is_empty());
    for rig in [&fast, &slow] {
        rig.arm();
    }
    let mut caches = Caches::default();
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut next = || {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        seed >> 33
    };
    let (mut clear, mut open) = (0u32, 0u32);
    for n in 0..40_000 {
        let op = next() % 100;
        let at = PROBES[(next() % PROBES.len() as u64) as usize];
        let len = if next() % 2 == 0 { 2 } else { 4 };
        let value = next() as u32;
        let state = *fast.fw.shared.state.lock();
        let need = match op {
            0..=39 => Perms::EXEC,
            40..=59 => Perms::READ,
            60..=69 => Perms::WRITE,
            _ => Perms::NONE,
        };
        if !need.is_none() && fast.fw.shared.cpu_clear.grants(at, len).contains(need) {
            clear += 1;
        }
        let a = step_cached(&fast, &mut caches, op, at, len, value);
        let b = step(&slow, op, at, len, value);
        assert_eq!(a, b, "step {n}: op {op} at {at:#x}/{len}, from {state:?}");
        assert_eq!(fast.resets(), slow.resets(), "step {n}: reset pulses");
        let after_fast = *fast.fw.shared.state.lock();
        let after_slow = *slow.fw.shared.state.lock();
        assert_eq!(
            after_fast, after_slow,
            "step {n}: op {op} at {at:#x}/{len}, from {state:?}"
        );
        if fast.fw.is_open() {
            open += 1;
        }
    }
    for at in PROBES {
        let word = |rig: &Rig| rig.mem.read(*at & !3, Width::U32, MemAttrs::DEBUG);
        assert_eq!(word(&fast), word(&slow), "the bytes at {at:#x}");
    }
    // Not vacuous: a good share of the walk was clear, and it reached the open
    // state and pulsed reset along the way.
    assert!(clear > 4_000, "only {clear} accesses were clear");
    assert!(open > 100, "open after only {open} steps");
    assert!(fast.resets() > 100, "{} resets", fast.resets());
    // And the software TLB served a good share of its accesses from the
    // memory behind the filter.
    #[cfg(feature = "jit")]
    {
        let stats = caches.tlb.as_ref().expect("the walk used it").stats();
        assert!(stats.hits > 1_000, "{stats:?}");
    }
}

#[test]
fn a_cache_reaches_the_memory_behind_the_filter_where_it_is_clear() {
    let rig = Rig::new();
    let span = |addr, need| rig.cpu.direct_span(addr, 4, need).is_some();
    // Disabled: everything, the segments included.
    assert!(span(OUTSIDE, Perms::EXEC) && span(CODE, Perms::EXEC) && span(SRAM, Perms::READ));
    // The firewall's own registers are a device, filter or no filter.
    assert!(!span(FW, Perms::READ));
    rig.arm();
    assert!(span(OUTSIDE, Perms::EXEC) && span(SRAM, Perms::READ));
    for inside in [CODE, GATE, INSIDE_CODE, NVDS, VDS] {
        assert!(!span(inside, Perms::READ), "{inside:#x}");
        assert!(!span(inside, Perms::EXEC), "{inside:#x}");
    }
    // Half way through the gate, no fetch is clear anywhere.
    assert!(rig.fetch(GATE).is_ok());
    assert!(!span(OUTSIDE, Perms::EXEC));
    assert!(span(SRAM, Perms::READ));
    // Open: data anywhere, a fetch only inside the protected code.
    assert!(rig.fetch(GATE_3RD).is_ok());
    assert!(span(NVDS, Perms::READ) && span(INSIDE_CODE, Perms::EXEC));
    assert!(!span(OUTSIDE, Perms::EXEC));
    // A master is fenced out of every segment in every state.
    let dma = |addr| rig.dma.direct_span(addr, 4, Perms::READ).is_some();
    assert!(dma(SRAM) && !dma(CODE) && !dma(VDS));
    // And a reset takes it all back to disabled.
    Device::reset(rig.fw.as_ref(), ResetKind::Cold);
    assert!(span(CODE, Perms::EXEC) && dma(CODE));
    // The caches really do go round the filter: with its forwarding cut,
    // the filter refuses, and a cache that has the memory still reads it.
    let mut data = AccessCache::new();
    let mut pages = ReadCache::new();
    let fetch = MemAttrs {
        purpose: AccessPurpose::FETCH,
        ..MemAttrs::DEFAULT
    };
    assert!(
        data.load(&rig.cpu, SRAM, Width::U32, MemAttrs::DEFAULT)
            .is_ok()
    );
    assert!(pages.read(&rig.cpu, OUTSIDE, Width::U16, fetch).is_ok());
    *rig.fw.shared.downstream.lock() = None;
    assert!(rig.cpu.read(SRAM, Width::U32, MemAttrs::DEFAULT).is_err());
    assert!(
        data.load(&rig.cpu, SRAM, Width::U32, MemAttrs::DEFAULT)
            .is_ok()
    );
    assert!(
        data.load(&rig.cpu, CODE, Width::U32, MemAttrs::DEFAULT)
            .is_ok()
    );
    assert!(pages.read(&rig.cpu, OUTSIDE, Width::U16, fetch).is_ok());
}

#[test]
fn a_kept_span_goes_stale_when_the_firewall_or_the_memory_moves() {
    let rig = Rig::new();
    let mut data = AccessCache::new();
    rig.poke(SRAM, 0x1234_5678);
    assert_eq!(
        data.load(&rig.cpu, SRAM, Width::U32, MemAttrs::DEFAULT),
        Ok(0x1234_5678)
    );
    let kept = rig.cpu.direct_span(CODE, 4, Perms::EXEC).expect("clear");
    // Switching the firewall on moves the generation the span was taken at.
    rig.arm();
    assert_ne!(kept.generation(), rig.cpu.generation());
    // Remapping the memory behind the filter does too: the cache now reads
    // the new store, as the filter would.
    let other = Arc::new(RamStore::new(0x4000));
    other.write_u8(0, 0xa5).unwrap();
    let before = rig.cpu.generation();
    {
        let mut topo = rig.mem.topology();
        topo.map_with(
            Mapping::new(
                Arc::new(Region::ram("other", Arc::clone(&other))) as RegionRef,
                SRAM,
            )
            .with_priority(1),
        )
        .expect("an overlay");
    }
    assert_ne!(rig.cpu.generation(), before);
    assert_eq!(
        data.load(&rig.cpu, SRAM, Width::U8, MemAttrs::DEFAULT),
        Ok(0xa5)
    );
    // A store through the cache lands where the filter would put it.
    data.write(&rig.cpu, SRAM + 4, Width::U32, 7, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(other.read_u8(4), Ok(7));
    // Once somebody is registered in the memory's monitor, a store goes
    // round by the filter, whose forwarded write tells it.
    let before = rig.cpu.generation();
    let slot = MonitorSlot::new(Arc::clone(&rig.mem), 3).expect("a slot");
    assert_ne!(rig.cpu.generation(), before);
    slot.reserve(SRAM + 8);
    data.write(&rig.cpu, SRAM + 8, Width::U32, 9, MemAttrs::DEFAULT)
        .unwrap();
    assert!(!slot.holds(), "the store broke the reservation");
}

// ---------------------------------------------------------------------------
// #165: the firewall snoops the flash and SRAM1, and nothing else
// ---------------------------------------------------------------------------

#[test]
fn protected_code_may_run_a_routine_from_sram2_and_come_back() {
    // RM0351 §4.3.1 and Figure 7: the firewall is in front of the flash and
    // SRAM1 only. A fetch from SRAM2 is not one it sees, so it is not the
    // protected code leaving, whatever FPA says.
    let rig = Rig::new();
    rig.poke(NVDS, 0x1234_5678);
    rig.arm();
    rig.enter();
    assert!(rig.fetch(SRAM2).is_ok(), "the SRAM2 routine");
    assert!(rig.fetch(SRAM2 + 4).is_ok());
    assert!(rig.read(SRAM2 + 0x40).is_ok());
    assert_eq!(rig.resets(), 0, "no pre-arm, and no reset either");
    assert!(rig.fw.is_open(), "the firewall never saw it leave");
    // Back into the protected code, not through the gate, and still open.
    assert!(rig.fetch(INSIDE_CODE).is_ok());
    assert_eq!(rig.read(NVDS).ok(), Some(0x1234_5678));
    // With FPA set, SRAM2 leaves it set: the exit is a snooped fetch.
    rig.poke(FW + 0x20, CR_FPA);
    assert!(rig.fetch(SRAM2).is_ok());
    assert!(rig.fw.is_open());
    assert_eq!(rig.read(FW + 0x20).ok(), Some(u64::from(CR_FPA)));
    assert!(
        rig.fetch(OUTSIDE).is_ok(),
        "the pre-armed exit, in the flash"
    );
    assert!(!rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
    // A fetch from SRAM1 outside the segments is snooped, and leaves.
    rig.enter();
    assert_eq!(rig.fetch(SRAM + 0x100), Err(BusError::Protected));
    assert_eq!(rig.resets(), 1);
}

#[test]
fn an_sram2_fetch_is_no_intermediate_fetch_in_the_call_gate() {
    // §4.3.6's "intermediate instruction fetch" is one the firewall sees.
    let rig = Rig::new();
    rig.arm();
    assert!(rig.fetch(GATE).is_ok());
    assert!(rig.fetch(SRAM2).is_ok());
    assert!(rig.fetch(GATE_3RD).is_ok());
    assert!(rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
}

#[test]
fn the_fast_and_cached_paths_see_through_to_sram2_in_every_state() {
    let rig = Rig::new();
    let fast = &rig.fw.shared.fast;
    let span = |addr, need| rig.cpu.direct_span(addr, 4, need).is_some();
    rig.arm();
    // Closed, half way through a gate, open: SRAM2 is clear for fetches and
    // data, and the fast path answers it, because the firewall cannot see it.
    for step in 0..3 {
        match step {
            1 => assert!(rig.fetch(GATE).is_ok()),
            2 => assert!(rig.fetch(GATE_3RD).is_ok() && rig.fw.is_open()),
            _ => {}
        }
        for kind in [Kind::Fetch, Kind::Data, Kind::Master] {
            assert!(fast.allows(SRAM2, 4, kind), "step {step}, {kind:?}");
        }
        assert!(span(SRAM2, Perms::EXEC), "step {step}");
        assert!(span(SRAM2, Perms::READ), "step {step}");
        assert!(rig.fw.shared.passes(Master::Cpu, SRAM2, 4, true));
        assert!(rig.dma.direct_span(SRAM2, 4, Perms::READ).is_some());
    }
    // Open, a fetch from SRAM1 outside the protected code is still the exit.
    assert!(!span(SRAM + 0x100, Perms::EXEC));
    assert!(!fast.allows(SRAM + 0x100, 4, Kind::Fetch));
    // A cached fetch from SRAM2 reaches the memory and leaves the firewall
    // open, as the filter itself does.
    let mut pages = ReadCache::new();
    let fetch = MemAttrs {
        purpose: AccessPurpose::FETCH,
        ..MemAttrs::DEFAULT
    };
    assert!(pages.read(&rig.cpu, SRAM2, Width::U16, fetch).is_ok());
    assert!(rig.fw.is_open());
    assert_eq!(rig.resets(), 0);
}
