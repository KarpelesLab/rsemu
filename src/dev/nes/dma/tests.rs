use super::*;
use crate::core::space::{RamStore, Region};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec::Vec;

/// A CPU bus with 2 KiB of work RAM mirrored over `$0000-$1FFF`, a fake
/// `$2004` that records what is written to it, and the unit at `$4014`.
struct Bus {
    space: Arc<AddressSpace>,
    dma: OamDma,
    oam: Arc<Oam2004>,
}

/// Stands in for the PPU's `OAMDATA`: appends every byte written.
#[derive(Debug, Default)]
struct Oam2004 {
    written: Mutex<Vec<u8>>,
}

impl MemOps for Oam2004 {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        for byte in dst.iter_mut() {
            *byte = 0;
        }
        Ok(())
    }

    fn write(&self, _offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        self.written.lock().extend_from_slice(src);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

fn bus() -> Bus {
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    let ram = Arc::new(RamStore::new(0x800));
    let oam = Arc::new(Oam2004::default());
    let dma = OamDma::default();
    {
        let mut topo = space.topology();
        topo.map(
            Arc::new(
                Region::mirror("wram", Arc::new(Region::ram("ram", ram)), 0x2000).expect("mirrors"),
            ),
            0,
        )
        .expect("maps");
        // Eight registers, mirrored the way the PPU's block is, so a write
        // to $2004 lands on the recorder.
        topo.map(
            Arc::new(MmioRegion::io(
                "oamdata",
                0x2000,
                Arc::clone(&oam) as Arc<dyn MemOps>,
            )),
            0x2000,
        )
        .expect("maps");
        topo.map(dma.region(PORT).expect("port"), 0x4014)
            .expect("maps");
    }
    dma.attach_bus(&space, RequesterId::ANONYMOUS);
    Bus { space, dma, oam }
}

fn wr(space: &AddressSpace, addr: u64, value: u8) {
    space
        .write(addr, Width::U8, u64::from(value), MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#06x}: {e}"));
}

/// Run the arbiter the way a halted core would, from `from` onwards, and
/// report what happened to each cycle.
///
/// A `Hold` is the core's own read at `held` repeating on the bus.
fn drive(dma: &OamDma, from: u64, held: u64) -> Vec<Arbitration> {
    let gate = dma.gate();
    let mut out = Vec::new();
    let mut cycle = from;
    loop {
        let a = gate.arbitrate(cycle, held, 0x40, false);
        out.push(a);
        cycle += 1;
        if a == Arbitration::Release {
            return out;
        }
        assert!(out.len() < 1024, "the arbiter never released the core");
    }
}

#[test]
fn a_write_copies_two_hundred_and_fifty_six_bytes_through_2004() {
    let b = bus();
    for i in 0..256u64 {
        wr(&b.space, 0x0200 + i, (i as u8) ^ 0x5a);
    }
    // The write only arms the copy; the cycles the arbiter steals perform it.
    wr(&b.space, 0x4014, 0x02);
    assert!(b.oam.written.lock().is_empty(), "nothing moves yet");
    drive(&b.dma, 1, 0x8000);

    let written = b.oam.written.lock().clone();
    assert_eq!(written.len(), 256);
    for (i, byte) in written.iter().enumerate() {
        assert_eq!(*byte, (i as u8) ^ 0x5a, "byte {i}");
    }
    assert_eq!(b.dma.page(), 0x02);
    assert_eq!(b.dma.transfers(), 1);
}

#[test]
fn the_source_page_is_the_written_byte_shifted_up() {
    let b = bus();
    wr(&b.space, 0x0700, 0xc3);
    wr(&b.space, 0x4014, 0x07);
    drive(&b.dma, 1, 0x8000);
    assert_eq!(b.oam.written.lock()[0], 0xc3);
}

#[test]
fn a_copy_costs_513_cycles_from_a_get_and_514_from_a_put() {
    // With phase 0, odd cycles are gets. The `$4014` write on cycle `w` is
    // followed by the halt cycle on `w + 1`; the first get is `w + 2` when
    // `w` was a get, and `w + 3` — one alignment cycle later — when it was
    // a put.
    for (write_cycle, expected, holds) in [(1u64, 513usize, 0usize), (2, 514, 1)] {
        let b = bus();
        wr(&b.space, 0x4014, 0x02);
        let acts = drive(&b.dma, write_cycle + 1, 0x8000);
        // The halt cycle is the core's own read, which the core then has
        // to make again once the line comes back up — so the cycles it
        // loses are exactly the acts, closing `Release` included.
        assert_eq!(acts.len(), expected, "write on cycle {write_cycle}");
        assert_eq!(
            acts.iter().filter(|a| **a == Arbitration::Hold).count(),
            holds,
            "an alignment cycle only when the first get is a cycle further off"
        );
    }
}

#[test]
fn a_fetch_withdrawn_just_before_its_halt_costs_exactly_one_cycle() {
    // Playback stopped in the APU cycle before a reload would have been
    // scheduled: "the DMA starts, but is aborted after a single cycle"
    // (NESdev, "DMA"). One cycle, not three — and not none, which is what a
    // model that simply deletes the request produces.
    let (b, apu) = dmc_bus();
    apu.write(0x10, 0x4f); // loop, fastest rate
    apu.write(0x12, 0xb5);
    apu.write(0x13, 0x00); // one byte
    apu.write(0x15, 0x10);

    // The load fetch and the first reload, so the cadence is established.
    let acts = poll_loop(&b, &apu, apu.ticks() + 1, 500);
    let first_reload = acts
        .iter()
        .map(|(c, _)| *c)
        .nth(2)
        .expect("a load and then a reload");

    // Stop playback two cycles before the next reload's halt, which lands
    // one sample period later.
    let gate = b.dma.gate();
    let next = first_reload + 432;
    let mut out = Vec::new();
    for cycle in acts.last().expect("acts").0 + 1..next + 8 {
        apu.advance_to(cycle);
        if cycle == next - 2 {
            apu.write(0x15, 0x00);
        }
        let a = gate.arbitrate(cycle, 0x8000, 0x40, false);
        if a != Arbitration::Release {
            out.push((cycle, a));
        }
    }
    assert_eq!(
        out.len(),
        1,
        "one cycle and no more, at {:?}",
        out.iter().map(|(c, _)| *c).collect::<Vec<_>>()
    );
    assert_eq!(out[0].1, Arbitration::Halted);
}

#[test]
fn a_write_cycle_cannot_be_halted() {
    let b = bus();
    wr(&b.space, 0x4014, 0x02);
    let gate = b.dma.gate();
    // Three write cycles in a row — an RMW then a push, say. The unit waits.
    for cycle in 1..=3 {
        assert_eq!(
            gate.arbitrate(cycle, 0x8000, 0x40, true),
            Arbitration::Release,
            "cycle {cycle}"
        );
        assert!(!b.dma.halted());
    }
    // And takes the first read cycle it is offered.
    assert_ne!(gate.arbitrate(4, 0x8000, 0x40, false), Arbitration::Release);
    assert!(b.dma.halted());
}

#[test]
fn a_debug_write_moves_nothing() {
    let b = bus();
    b.space
        .write(0x4014, Width::U8, 0x02, MemAttrs::DEBUG)
        .expect("accepted");
    assert!(b.oam.written.lock().is_empty());
    assert_eq!(b.dma.transfers(), 0);
    assert_eq!(
        b.dma.gate().arbitrate(1, 0x8000, 0x40, false),
        Arbitration::Release,
        "and arms nothing"
    );
}

#[test]
fn the_register_reads_as_open_bus() {
    let b = bus();
    // Whatever the master last drove — for `LDA $4014` that is `$40`, the
    // high byte of its own operand.
    let value = b
        .space
        .read(0x4014, Width::U8, MemAttrs::DEFAULT.with_bus(0x40))
        .expect("answered");
    assert_eq!(value, 0x40, "$4014 is write-only");
    let value = b
        .space
        .read(0x4014, Width::U8, MemAttrs::DEFAULT.with_bus(0xa5))
        .expect("answered");
    assert_eq!(value, 0xa5, "and it really is the bus, not a constant");
}

#[test]
fn an_idle_unit_never_holds_the_core() {
    let b = bus();
    let gate = b.dma.gate();
    for cycle in 1..=8 {
        assert_eq!(
            gate.arbitrate(cycle, 0x8000, 0x40, false),
            Arbitration::Release
        );
    }
}

#[test]
fn the_device_does_not_keep_its_own_space_alive() {
    // The unit is inside the space it masters, so a strong reference would
    // be a cycle the machine could never drop.
    let b = bus();
    let weak = Arc::downgrade(&b.space);
    let Bus { space, dma, oam } = b;
    drop(space);
    drop(oam);
    assert!(weak.upgrade().is_none(), "the space leaked");
    assert!(dma.shared.master().is_none());
}

#[test]
fn state_round_trips() {
    let b = bus();
    wr(&b.space, 0x4014, 0x03);
    // Stopped half way through, which v1 of this chunk could not represent.
    let gate = b.dma.gate();
    for cycle in 1..=40 {
        gate.arbitrate(cycle, 0x8000, 0x40, false);
    }

    let mut shape = MachineShape::new();
    shape.add_device("dma", CLASS_NAME).expect("unique path");
    let mut writer = StateWriter::new(shape);
    let mut chunk = writer
        .chunk("dma", CLASS_NAME, STATE_VERSION)
        .expect("one chunk");
    b.dma.save(&mut chunk).expect("saves");
    let bytes = writer.to_vec().expect("encodes");

    let other = OamDma::default();
    let reader = StateReader::new(&bytes).expect("decodes");
    let chunk = reader
        .load("dma", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("finds the chunk");
    other.load(&mut chunk.reader()).expect("loads");
    assert_eq!(other.page(), b.dma.page());
    assert_eq!(other.transfers(), b.dma.transfers());
    assert_eq!(other.halted(), b.dma.halted());
    // Copied out one at a time: two `DEVICE`-ranked locks at once is the
    // order violation `core::sync` exists to catch.
    let restored = other.shared.state.lock().oam;
    let original = b.dma.shared.state.lock().oam;
    assert_eq!(restored, original, "a half-finished copy survives");
}

#[test]
fn a_reset_clears_the_unit() {
    let b = bus();
    wr(&b.space, 0x4014, 0x03);
    b.dma.reset(ResetKind::Cold);
    assert_eq!(b.dma.page(), 0);
    assert!(!b.dma.halted());
    // The bus handle is wiring, not state: it survives, so the next write
    // still copies.
    wr(&b.space, 0x4014, 0x00);
    drive(&b.dma, 1, 0x8000);
    assert_eq!(b.dma.transfers(), 1);
}

/// A bus with the APU on it and a DMC whose sample lives in "ROM".
fn dmc_bus() -> (Bus, Arc<crate::dev::apu::Apu>) {
    let b = bus();
    let apu =
        Arc::new(crate::dev::apu::Apu::new(&Props::new().with("region", "ntsc")).expect("an APU"));
    // The sample: one byte of $05 at $ED40, which is what `$4012 = $B5`
    // points at ($C000 + 0xB5 * 64).
    let rom = Arc::new(RamStore::new(0x8000));
    rom.write_at(0x6d40, &[0x05]).expect("in range");
    {
        let mut topo = b.space.topology();
        topo.map(Arc::new(Region::ram("prg", rom)), 0x8000)
            .expect("maps");
        topo.map(apu.region("channels").expect("channels"), 0x4000)
            .expect("maps");
        topo.map(apu.region("status").expect("status"), 0x4015)
            .expect("maps");
    }
    let fetch = apu
        .export(ExportId::DMC_FETCH)
        .and_then(|e| e.opaque().cloned())
        .and_then(|h| h.downcast::<DmcFetch>().ok())
        .expect("the APU offers its DMC");
    b.dma.attach_dmc(fetch);
    (b, apu)
}

/// Run `cycles` CPU cycles of nothing but reads, the way a poll loop does,
/// and report the arbiter's answers.
///
/// Each answer is what happens to the cycle *after* the one it is keyed by,
/// so a run of `n` answers is `n` stolen cycles plus the halt cycle that
/// started them — `n + 1` cycles the core lost.
///
/// The APU is advanced by hand because there is no scheduler here; on a
/// machine the arbiter's own `DmcFetch::sync` does it.
fn poll_loop(
    b: &Bus,
    apu: &crate::dev::apu::Apu,
    from: u64,
    cycles: u64,
) -> Vec<(u64, Arbitration)> {
    let gate = b.dma.gate();
    let mut out = Vec::new();
    for cycle in from..from + cycles {
        apu.advance_to(cycle);
        let a = gate.arbitrate(cycle, 0x8000, 0x40, false);
        if a != Arbitration::Release {
            out.push((cycle, a));
        }
    }
    out
}

#[test]
fn a_dmc_fetch_inside_a_sprite_copy_costs_it_only_two_cycles() {
    // "No-operation cycles are allowed to overlap with each other and with
    // access cycles, allowing cycles to be saved" (NESdev, DMA). A DMC
    // fetch's halt and dummy do nothing on the bus, so a sprite copy runs
    // straight through them; what it loses is the get the DMC takes and the
    // alignment cycle it then needs to get back on its own phase.
    // AccuracyCoin's "DMC DMA + OAM DMA" sweeps the two across each other a
    // cycle at a time and its answer key is full of twos.
    let run = |with_dmc: bool| -> u64 {
        let (b, apu) = dmc_bus();
        apu.write(0x10, 0x0f); // no looping, fastest rate
        apu.write(0x12, 0xb5); // the sample at $ED40
        apu.write(0x13, 0x00); // one byte, so there is exactly one fetch
        wr(&b.space, 0x4014, 0x00);
        let gate = b.dma.gate();
        let from = apu.ticks();
        let mut cycle = from;
        while b.dma.transfers() == 0 {
            if with_dmc && cycle == from + 100 {
                apu.advance_to(cycle);
                apu.write(0x15, 0x10);
            }
            apu.advance_to(cycle);
            gate.arbitrate(cycle, 0x8000, 0x40, false);
            cycle += 1;
            assert!(cycle < from + 1000, "the sprite copy never finished");
        }
        cycle - from
    };
    assert_eq!(
        run(true) - run(false),
        2,
        "a fetch inside a copy costs two cycles, not its own four"
    );
}

#[test]
fn a_dmc_fetch_halts_the_core_for_three_cycles_or_four() {
    // NESdev "DMA": a *load* fetch — one a `$4015` write scheduled — starts
    // trying to halt on the get cycle of the second APU cycle after that
    // write, and costs three cycles; a *reload*, scheduled when the output
    // unit empties the buffer, starts on a put and costs four. Getting this
    // wrong is not a rounding error: AccuracyCoin's DMA sync routines step
    // the fetch through a poll loop by exactly the DMA's own cost, and one
    // that is always three never visits two thirds of the loop.
    let (b, apu) = dmc_bus();
    apu.write(0x10, 0x4f); // loop, fastest rate
    apu.write(0x12, 0xb5); // sample at $ED40
    apu.write(0x13, 0x00); // one byte long
    apu.write(0x15, 0x10); // and go
    let scheduled = apu.ticks();

    let acts = poll_loop(&b, &apu, scheduled + 1, 16);
    let load: Vec<u64> = acts.iter().map(|(c, _)| *c).collect();
    assert_eq!(
        load.len() + 1,
        3,
        "a load fetch costs three cycles; answers at {load:?}"
    );
    assert!(
        matches!(acts.last(), Some((_, Arbitration::Steal(0x05)))),
        "and the last of them is the get, leaving the sample byte on the bus"
    );
    // Consecutive: a halt is not something the core can escape.
    assert_eq!(load[1], load[0] + 1);

    // Now the reload, when the output unit empties the buffer again — and
    // the one after it, 432 CPU cycles later, which is the fastest rate's
    // eight bits.
    let after = load[1] + 2;
    let acts = poll_loop(&b, &apu, after, 900);
    let all: Vec<u64> = acts.iter().map(|(c, _)| *c).collect();
    assert_eq!(all.len(), 6, "two reloads in the window: {all:?}");
    assert_eq!(
        all[3] - all[0],
        432,
        "the fastest rate is 432 cycles a byte"
    );
    let reload = &all[..3];
    assert_eq!(
        reload.len() + 1,
        4,
        "a reload fetch costs four cycles; answers at {reload:?}"
    );
    assert!(matches!(acts.last(), Some((_, Arbitration::Steal(0x05)))));
    // A reload halts on a put, which is exactly what costs it the extra
    // cycle a load does not spend.
    assert!(!is_get(reload[0], 0), "a reload halts on a put");
    for pair in reload.windows(2) {
        assert_eq!(pair[1], pair[0] + 1, "consecutive: {reload:?}");
    }
}

#[test]
fn an_unknown_property_is_refused() {
    let e = OamDma::new(&Props::new().with("page", 3u64)).expect_err("no such property");
    assert!(alloc::format!("{e}").contains("page"), "{e}");
}
