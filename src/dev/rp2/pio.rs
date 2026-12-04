//! The RP2350's programmable IO blocks (`PIO0`, `PIO1`, `PIO2`; datasheet
//! chapter 11).
//!
//! Each block is 32 words of instruction memory and four state machines that
//! execute from it: a program counter, the `X` and `Y` scratch registers, the
//! input and output shift registers with their counters, a 16.8 fractional
//! clock divider, and a pair of four-word FIFOs to the system. All nine
//! instructions are implemented with the RP2350's additions (PIO version 1):
//! `MOV` to and from the RX FIFO's storage, `MOV PINDIRS`, `WAIT JMPPIN`, the
//! `PREV`/`NEXT` IRQ index modes, `STATUS_SEL` = IRQ, `IN_COUNT`, the
//! `FJOIN_RX_GET`/`FJOIN_RX_PUT` FIFO modes and the `CTRL.NEXT_PIO_MASK`/
//! `PREV_PIO_MASK` operations on the neighbouring blocks.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x000` | `CTRL` | `SM_ENABLE`; the self-clearing `SM_RESTART`, `CLKDIV_RESTART` and `NEXTPREV_*` strobes |
//! | `0x004`–`0x00c` | `FSTAT`, `FDEBUG`, `FLEVEL` | FIFO flags; the sticky stall/overflow/underflow bits (write one to clear); levels |
//! | `0x010`… | `TXF0`–`TXF3` | a write pushes; on a full FIFO it sets `TXOVER` |
//! | `0x020`… | `RXF0`–`RXF3` | a read pops; on an empty FIFO it sets `RXUNDER` |
//! | `0x030`, `0x034` | `IRQ`, `IRQ_FORCE` | the eight flags: write one to clear, write one to set |
//! | `0x038` | `INPUT_SYNC_BYPASS` | per GPIO, read the pin around its synchroniser |
//! | `0x03c`, `0x040` | `DBG_PADOUT`, `DBG_PADOE` | what the block drives to the pads |
//! | `0x044` | `DBG_CFGINFO` | version 1, 32 instructions, 4 state machines, FIFO depth 4 |
//! | `0x048`… | `INSTR_MEM0`–`31` | write-only |
//! | `0x0c8 + 0x18n` | `SMn_CLKDIV`, `EXECCTRL`, `SHIFTCTRL`, `ADDR`, `INSTR`, `PINCTRL` | a write to `INSTR` executes it at once |
//! | `0x128`… | `RXFn_PUTGET0`–`3` | the RX FIFO's storage, in the random-access modes |
//! | `0x168` | `GPIOBASE` | storage: bit 4 only, and the pin window stays at GPIO 0 (RP2350A) |
//! | `0x16c`–`0x184` | `INTR`, `IRQ0_INTE/INTF/INTS`, `IRQ1_*` | flags 15:8, TX-not-full 7:4, RX-not-empty 3:0 |
//!
//! Outputs: `irq0` and `irq1`; `tx-dreq0`…`3` (TX FIFO not full) and
//! `rx-dreq0`…`3` (RX FIFO not empty), as levels.
//!
//! # Three devices, one machine
//!
//! The three blocks are one piece of synchronous logic: an `IRQ` instruction
//! in one can name a flag of its neighbour, "observable to all state machines
//! on the next cycle", and one `CTRL` write can start state machines in all
//! three on the same cycle. So the blocks of a chip share one [`Group`], which
//! holds all twelve state machines behind one lock and advances them
//! together. Each `rp.pio` object is the register window of one block.
//!
//! ```text
//! object pio0 "rp.pio" { clock = clk_sys, io = io_bank0, index = 0 }
//! object pio1 "rp.pio" { index = 1, group = pio0 }
//! object pio2 "rp.pio" { index = 2, group = pio0 }
//! map mem 0x50200000 size 0x4000 = pio0      # 0x50300000, 0x50400000
//! wire pio0.irq0 -> nvic.irq15               # PIO0_IRQ_0; irq1 is 16;
//! wire pio0.irq1 -> nvic.irq16               # PIO1 takes 17/18, PIO2 19/20
//! ```
//!
//! The object without `group` owns the group: it is the one on the clock
//! domain and the one the scheduler advances. `io` names the `rp.io-bank0`
//! whose pins the group drives and reads. `index` is the block's number: its
//! place in the ring of neighbours, and its pin function (`FUNCSEL` 6, 7, 8).
//! A slot of the ring with no object behind it is a disconnected neighbour:
//! its flags read zero and writes to it go nowhere.
//!
//! # Time, and what it costs
//!
//! One tick of the clock domain is one `clk_sys` cycle, and execution is
//! exact in those: one instruction per enable pulse of the state machine's
//! divider, delays, stalls and all. The device is lazily advanced, and built
//! so that it costs in proportion to what it does:
//!
//! * **A block with no state machine enabled costs nothing.** Its dividers
//!   are kept as "the tick of the next enable pulse", so idle time is not
//!   visited at all.
//! * **A stalled state machine costs nothing.** One blocked on an empty TX
//!   FIFO, a full RX FIFO, an IRQ flag or a pin is not looked at again until
//!   a register access, a flag another state machine moved, or a pin edge
//!   (the bank tells the group: [`PinClient`]) could have changed its mind.
//!   Delay cycles and the idle cycles of a divided clock are skipped in
//!   closed form.
//! * **A running state machine is simulated once.** After anything that
//!   could change the future, the group runs a *copy* of itself ahead until
//!   the first thing the rest of the machine can see — an interrupt line or a
//!   connected DREQ changing, or a pad changing on a pin that is muxed to
//!   the block — and publishes that tick as its next event. When the
//!   scheduler gets there the copy *becomes* the state: nothing is executed
//!   twice unless somebody looked in between (a register read re-runs the
//!   real state up to the read, which is the cycles that actually elapsed).
//!   The look-ahead is bounded: it starts at [`LOOKAHEAD_MIN`] executed
//!   cycles and quadruples each time it is used up undisturbed, to
//!   [`LOOKAHEAD_MAX`]; when the bound is reached with nothing to show, that
//!   tick is published as a plain wake-up. So a program that runs flat out
//!   and shows nothing costs one pass over its cycles plus one scheduler
//!   wake-up per 16384 of them, and firmware that pokes the block every few
//!   cycles pays at most 64 cycles of look-ahead per poke. One executed
//!   cycle is about 60 ns of host time (measured on the catalog board, one
//!   state machine at a divisor of 1), so a state machine that never stalls
//!   at `clk_sys` = 150 MHz is roughly nine host seconds a guest second; a
//!   divided or stalling one costs in proportion to the instructions it
//!   actually executes.
//! * **The worst case** is a state machine toggling a muxed pin on every
//!   cycle: every cycle is an event, so every `clk_sys` tick ends the
//!   processors' round, runs one cycle here, and drives a wire — about
//!   1.4 µs of host time an edge, measured the same way. That is the price
//!   of each edge arriving on its own tick, and it is paid only while the
//!   pin is muxed to the block: toggling a pin nobody selected is the
//!   previous case.
//!
//! # The look-ahead is in the snapshot
//!
//! The copy run ahead is derived from the state — but *how far* it was run
//! is not, and decides things a snapshot has to reproduce. The bound a
//! look-ahead is given depends on how many came before it undisturbed, and
//! the tick it stops on is published as the group's next event: the
//! scheduler ends the processors' round there and brings the group up to it,
//! so both where the group stands at a given instant (which its chunk
//! records) and how the machine's time is cut into rounds follow from a
//! number that is in no register.
//!
//! For a while a restored group started over — no copy, the smallest bound,
//! every stalled state machine looked at again — and went on correctly and
//! *differently*: a board restored while PIO was running stood 10 752 ticks
//! further on than the board that was never stopped, 100 µs later, at an
//! instant when both were otherwise identical. So each block's chunk carries
//! the bound, and how many executed cycles the copy stands beyond the state
//! (if there is a copy); and each state machine's carries whether it is
//! parked on a stall, because looking at it again is a cycle of the bound.
//! The copy itself is then run again from the restored state for exactly
//! those cycles, which stops where it stopped before for the reason it
//! stopped — once every block of the group and the pins are back
//! ([`Device::after_load`]), since the group's state arrives in as many
//! chunks as it has blocks.
//!
//! # Two processors on one crystal
//!
//! A register access is answered with the group advanced to the tick the
//! accessing processor stands on, so a polling loop sees a FIFO drain at the
//! rate it drains and a forced instruction lands on the cycle it was written
//! in. On an RP2350 that takes a deliberate step outside the scheduler's
//! usual rule for a device on a crystal two processors share — see
//! `Group::sync` for the reasoning — and its price is that the *other* core
//! can see a block's state, or take its interrupt, up to one scheduling
//! round ahead of its own position. A pin edge that does not come from a
//! register access to this device (the SIO moving a pin a state machine
//! waits on) is applied where the group stands, which on such a crystal is
//! where the round began.
//!
//! # Pins
//!
//! The group claims pin functions 6–8 on its bank ([`PinBank::function`]) and
//! drives each block's pad output and output enable through them, so
//! `gpio_set_function(pin, GPIO_FUNC_PIO0)` is what puts a block on a pin. The
//! pad registers are the per-GPIO result of §11.5.6.1: the write of the
//! highest-numbered state machine, side-set over `OUT`/`SET` within one, and
//! `OUT_STICKY`/`INLINE_OUT_EN` as described there. What cycle *t* drives
//! reaches the `gpioN` wire with the device standing on tick *t* + 1.
//!
//! All GPIO inputs are read whatever function is selected, after `INOVER`.
//! The two-flipflop synchroniser is modelled: a level that changes before
//! cycle *t* is first seen by the instruction of cycle *t* + 2, or of cycle
//! *t* with the pin's `INPUT_SYNC_BYPASS` bit set. A state machine's own
//! output therefore comes back three cycles later, one with the bypass.
//!
//! # Readings of the datasheet
//!
//! Where the text leaves a choice, this is the one made:
//!
//! * **The divider.** "Counts down from n, and emits an enable pulse when it
//!   reaches 1", with the fractional carry lengthening "the next division
//!   period": after `CLKDIV_RESTART` at tick *t* the pulses are at
//!   *t* + `INT` − 1 and then every `INT` or `INT` + 1 cycles, the *k*-th
//!   period being one longer when `k × FRAC` carries out of eight bits. A
//!   write to `CLKDIV` takes effect when the running period ends. The
//!   dividers free-run from tick 0 at their reset value of 1.
//! * **A stalled instruction changes nothing.** An `IN` whose autopush finds
//!   the RX FIFO full has not shifted; it runs again, whole, and samples the
//!   pins then.
//! * **Background autopull** (§11.5.4.2, "on non-OUT cycles") happens on
//!   every clock-enabled cycle of an enabled state machine, delay cycles
//!   included.
//! * **An instruction written to `SMx_INSTR`** executes inside the write, on
//!   the cycle the write lands in, instead of whatever the state machine
//!   would have run then. If it stalls it is retried on every `clk_sys`
//!   cycle, enabled or not (`EXEC_STALLED`). Its side-set is applied, like
//!   any instruction's. Its pin and flag writes are applied at once rather
//!   than collated with the other state machines' writes of that cycle.
//! * **Self-clearing strobes** fire for a one written through the plain, SET
//!   or XOR alias. **Write-one-to-clear** fields (`FDEBUG`, `IRQ`) clear the
//!   ones written, whichever alias carried them.
//! * A read of an empty RX FIFO returns the stale word at its head.
//!
//! # Not modelled
//!
//! * `GPIOBASE` = 16: the register stores bit 4 and the window stays at
//!   GPIO 0–31, which is all an RP2350A has.
//! * The Non-secure restrictions are §10.6.2.2's, read from the pin bank
//!   that `rp.accessctrl` tells: a block Non-secure code reaches (its
//!   `NSP` bit) and one it does not neither see nor set each other's IRQ
//!   flags, nor start, stop or restart each other's state machines through
//!   `CTRL`; and a block Non-secure code reaches reads the pins not granted
//!   to Non-secure code (`GPIO_NSMASK0`) as low. Out of reset no block is
//!   Non-secure, so every block sees every GPIO and its neighbours.
//! * DREQ as a handshake: `tx-dreq`/`rx-dreq` are the levels "not full" and
//!   "not empty".
//! * Which pins a program samples is read off its instructions
//!   (`Core::sampled_pins`): those are the pins on which another
//!   peripheral's waveform — a PWM output, a UART's TX — is delivered edge
//!   by edge, each on its own clk_sys cycle, while a state machine is
//!   enabled ([`PinClient::observed`]). An instruction that is not in the
//!   memory sees a waveform on its own cycle all the same: a program with
//!   an `OUT EXEC` or `MOV EXEC` is taken to sample every pin, an
//!   instruction held in a state machine's latch samples what it names,
//!   and one written to `SMx_INSTR` reads the waveforms nobody observes at
//!   the instant it executes, through the synchronisers.
//! * A net that resolves itself and has no wire back into the pin
//!   ([`pins`](super::pins)): the bank learns of its level only when asked,
//!   so a state machine waiting on such a pin is not woken by it.
//!
//! # The `RESETS` line
//!
//! Each block has a `reset` input for its own bit of `RESETS.RESET` (`PIO0`
//! 11, `PIO1` 12, `PIO2` 13; [`resetin`]). Its rising edge
//! is made after the group has caught up, and then puts **that block alone**
//! back to power-on: its four state machines stopped and cleared, its
//! instruction memory zeroed, its FIFOs emptied, its IRQ flags, `CTRL`,
//! `FDEBUG`, `INPUT_SYNC_BYPASS`, `GPIOBASE` and interrupt enables at their
//! reset values. Its pad outputs go to nothing driven, its interrupts and
//! DMA requests to what an empty block presents. The other two blocks of the
//! group run on untouched. A held block reads zero and drops writes. The
//! group's cursor in its domain and the pins' levels are not the block's.
//!
//! Sources: the RP2350 datasheet chapter 11 (§11.2 the programmer's model,
//! §11.4 the instruction set, §11.5 functional details, §11.7 the registers);
//! pico-sdk `hardware/regs/pio.h`, `hardware_pio/pio.c` and
//! `hardware/pio.h` (BSD-3-Clause) for offsets, masks, reset values and the
//! sequences firmware performs. No emulator source of any licence was
//! consulted.

mod engine;
#[cfg(test)]
mod tests;

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::any::Any;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::dev::rp2::pins::{PIN_BANK, PinBank, PinClient, PinFunction};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};
use crate::machine::{BindCtx, Instance};

use engine::{
    BLOCKS, Block, Core, LINE_IRQ, LINE_RX_DREQ, LINE_TX_DREQ, NEVER, Outputs, RXF0_PUTGET0,
    SM_INSTR, SM_STRIDE, SM0_CLKDIV, SMS, Stop, TXF0,
};

const CLASS_NAME: &str = "rp.pio";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)), and carries the
/// look-ahead: its bound and how far the copy stands beyond the state, after
/// the group's tick and pins, and each state machine's `blocked` flag at its
/// end. See the module documentation, "The look-ahead is in the snapshot".
const STATE_VERSION: u32 = 2;

/// The handle a block publishes for its neighbours to join: its [`Group`],
/// as an [`Export::Opaque`]. An id of this module's own, outside the range
/// `core` allocates from.
pub const PIO_GROUP: ExportId = ExportId(0x5211);

/// `FUNCSEL` for PIO0; PIO1 and PIO2 follow.
pub const FUNCSEL_PIO0: u32 = 6;

/// The fewest cycles a look-ahead executes before it gives up and publishes
/// a wake-up: the bound right after a register access or a pin edge.
pub const LOOKAHEAD_MIN: u32 = 64;
/// The most. See the module documentation, "Time, and what it costs".
pub const LOOKAHEAD_MAX: u32 = 16384;

/// The interrupt outputs.
pub const IRQ_PINS: [&str; 2] = ["irq0", "irq1"];
/// The DMA request outputs for the TX FIFOs: `tx-dreq0`…`tx-dreq3`.
pub const TX_DREQ_PREFIX: &str = "tx-dreq";
/// The DMA request outputs for the RX FIFOs: `rx-dreq0`…`rx-dreq3`.
pub const RX_DREQ_PREFIX: &str = "rx-dreq";

/// How many output lines a block has besides its pads.
const LINES: usize = 2 + 2 * SMS;

/// The group run ahead of itself, to the first thing anybody could see.
#[derive(Debug)]
struct Ahead {
    core: Core,
    /// Whether the tick it stands on is one to wake up at: an event, or the
    /// end of the look-ahead's budget. Otherwise it ran until nothing was
    /// left to do.
    wake: bool,
    /// Whether the budget ran out.
    spent: bool,
    /// How many cycles the copy has executed that `Guarded::core` has not:
    /// what it would take to run the one to the other again, and so all a
    /// snapshot needs of the copy.
    beyond: u32,
}

/// The look-ahead as a snapshot has it.
#[derive(Debug, Clone, Copy)]
struct Lookahead {
    /// `Guarded::budget`.
    budget: u32,
    /// `Ahead::beyond`, if there was a copy.
    beyond: Option<u32>,
}

/// What the group's lock guards.
#[derive(Debug)]
struct Guarded {
    core: Core,
    /// Derived: where `core` gets to if nothing disturbs it. Dropped by
    /// anything that could.
    ahead: Option<Box<Ahead>>,
    /// How many cycles the next look-ahead may execute.
    budget: u32,
    /// The look-ahead a snapshot was taken with, from [`Device::load`] until
    /// [`Device::after_load`] rebuilds `ahead` from it; nothing looks ahead
    /// in between.
    restoring: Option<Lookahead>,
    /// What each block's outputs were last told; `None` forces a drive.
    driven: [Option<Outputs>; BLOCKS],
    /// Each block's pin function, for the pins that select it.
    ports: [Option<Arc<PinFunction>>; BLOCKS],
}

impl Guarded {
    fn invalidate(&mut self) {
        self.ahead = None;
        self.budget = LOOKAHEAD_MIN;
    }
}

/// The wires out of the group, and the bank its pins are in.
#[derive(Debug, Default)]
struct Io {
    bank: Option<Arc<PinBank>>,
    ports: [Option<Arc<PinFunction>>; BLOCKS],
    lines: [[Option<WireSource>; LINES]; BLOCKS],
}

/// The PIO blocks of one chip: all their state machines, advanced together.
/// See the module documentation.
pub struct Group {
    state: Mutex<Guarded>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// At [`LockRank::LEAF`]: held to clone a handle out, never across a
    /// drive.
    io: Mutex<Io>,
    /// The pins the enabled programs sample (`Core::sampled_pins`), as last
    /// worked out. Derived.
    sampled: AtomicU64,
}

impl fmt::Debug for Group {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Group");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Group {
    fn new() -> Arc<Group> {
        Arc::new(Group {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                Guarded {
                    core: Core::new(),
                    ahead: None,
                    budget: LOOKAHEAD_MIN,
                    restoring: None,
                    driven: [None; BLOCKS],
                    ports: [const { None }; BLOCKS],
                },
            ),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            io: Mutex::with_rank(LockRank::LEAF, Io::default()),
            sampled: AtomicU64::new(0),
        })
    }

    fn current_tick(&self) -> u64 {
        self.tick.load(Ordering::Relaxed)
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Work out again which pins the enabled programs sample. Returns
    /// whether that changed: the bank is then owed a
    /// [`PinBank::observation_changed`], once the lock is released.
    fn resample(&self, g: &Guarded) -> bool {
        let sampled = u64::from(g.core.sampled_pins());
        self.sampled.swap(sampled, Ordering::AcqRel) != sampled
    }

    /// Tell the bank the sampled pins changed. Called with **no lock held**.
    fn reobserve(&self) {
        let bank = self.io.lock().bank.clone();
        if let Some(bank) = bank {
            bank.observation_changed();
        }
    }

    /// Republish what the lock-free lazy surface reads, running the group
    /// ahead of itself first if nothing says where it is going.
    fn republish(&self, g: &mut Guarded) {
        self.tick.store(g.core.tick, Ordering::Relaxed);
        if g.restoring.is_none() && g.ahead.is_none() && g.core.next_action() != NEVER {
            let budget = g.budget;
            g.ahead = Some(Group::look(g, budget));
        }
        let next = match &g.ahead {
            Some(ahead) if ahead.wake => ahead.core.tick,
            _ => NEVER,
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// A copy of the group run ahead of itself for at most `budget` executed
    /// cycles.
    fn look(g: &mut Guarded, budget: u32) -> Box<Ahead> {
        for b in 0..BLOCKS {
            g.core.visible[b] = g.ports[b].as_ref().map_or(0, |p| p.selected() as u32);
        }
        let mut ahead = Box::new(Ahead {
            core: g.core.clone(),
            wake: true,
            spent: false,
            beyond: 0,
        });
        let mut left = budget;
        match ahead.core.run(NEVER, &mut left) {
            Stop::Idle => ahead.wake = false,
            Stop::Budget => ahead.spent = true,
            Stop::Event | Stop::Reached => {}
        }
        ahead.beyond = budget - left;
        ahead
    }

    /// The machine around the group is restored ([`Device::after_load`]):
    /// put the look-ahead back as the snapshot had it. Every block of the
    /// group calls this and the first does the work. See the module
    /// documentation, "The look-ahead is in the snapshot".
    fn after_load(&self) {
        {
            let mut g = self.state.lock();
            // Derived from ACCESSCTRL through the bank, which a restore has
            // put back by now: before the look-ahead, which runs under it.
            self.take_security(&mut g);
            let Some(saved) = g.restoring.take() else {
                return;
            };
            g.budget = saved.budget.clamp(LOOKAHEAD_MIN, LOOKAHEAD_MAX);
            // The same cycles from the same state stop in the same place for
            // the same reason: the copy the saved machine was holding.
            g.ahead = saved
                .beyond
                .map(|beyond| Group::look(&mut g, beyond.min(LOOKAHEAD_MAX)));
            self.republish(&mut g);
        }
        self.deliver();
    }

    /// Simulate to `tick`, driving every output change on the tick it
    /// happens at. Called with **no lock held**.
    fn advance_to(&self, tick: u64) {
        loop {
            {
                let mut g = self.state.lock();
                if g.core.tick >= tick {
                    self.republish(&mut g);
                    return;
                }
                self.republish(&mut g);
                match g.ahead.take() {
                    // Nothing is running: only time passes.
                    None => g.core.tick = tick,
                    // The future already computed is not past the target:
                    // it becomes the present.
                    Some(ahead) if ahead.core.tick <= tick => {
                        let (wake, spent) = (ahead.wake, ahead.spent);
                        g.core = ahead.core;
                        if !wake {
                            g.core.tick = tick;
                        }
                        if spent {
                            g.budget = (g.budget * 4).min(LOOKAHEAD_MAX);
                        }
                    }
                    // Somebody is looking in the middle: run the real state
                    // up to where they are looking. Nothing visible happens
                    // on the way, or the look-ahead would have stopped there.
                    Some(mut ahead) => {
                        let mut unbounded = u32::MAX;
                        if g.core.run(tick, &mut unbounded) == Stop::Idle {
                            g.core.tick = tick;
                        }
                        // Cycles the copy is no longer ahead by.
                        ahead.beyond = ahead.beyond.saturating_sub(u32::MAX - unbounded);
                        g.ahead = Some(ahead);
                    }
                }
                self.tick.store(g.core.tick, Ordering::Relaxed);
            }
            self.deliver();
        }
    }

    /// Drive whatever differs from what was last driven. Called with **no
    /// lock held**, with the group standing on the tick of the change.
    fn deliver(&self) {
        let mut todo: [Option<(Outputs, bool, u16)>; BLOCKS] = [None; BLOCKS];
        {
            let mut g = self.state.lock();
            for (b, slot) in todo.iter_mut().enumerate() {
                if !g.core.blocks[b].present {
                    continue;
                }
                let out = g.core.outputs(b);
                let (pads, lines) = match g.driven[b] {
                    Some(was) if was == out => continue,
                    Some(was) => (
                        was.pad_out != out.pad_out || was.pad_oe != out.pad_oe,
                        was.lines ^ out.lines,
                    ),
                    None => (true, u16::MAX),
                };
                g.driven[b] = Some(out);
                *slot = Some((out, pads, lines));
            }
        }
        for (b, item) in todo.into_iter().enumerate() {
            let Some((out, pads, lines)) = item else {
                continue;
            };
            let (bank, port, wires) = {
                let io = self.io.lock();
                let wires: [Option<WireSource>; LINES] = core::array::from_fn(|i| {
                    if (lines >> i) & 1 != 0 {
                        io.lines[b][i].clone()
                    } else {
                        None
                    }
                });
                (io.bank.clone(), io.ports[b].clone(), wires)
            };
            if pads && let (Some(bank), Some(port)) = (bank, port) {
                bank.drive_function(
                    &port,
                    u64::from(u32::MAX),
                    u64::from(out.pad_out),
                    u64::from(out.pad_oe),
                );
            }
            for (i, wire) in wires.iter().enumerate() {
                if let Some(wire) = wire {
                    wire.set(Level::from_bool((out.lines >> i) & 1 != 0));
                }
            }
        }
    }

    /// Catch up before a guest access, to where the processor making it
    /// stands.
    ///
    /// The link's catch-up does that by itself for a processor that has its
    /// crystal to itself. On a crystal two processors share it stops where
    /// the round began (`core::sched`, "Not on a shared crystal"), and the
    /// scheduler's advice to a device there is to keep its tick and fold the
    /// writer's position into its arithmetic. A PIO block has no arithmetic
    /// to fold it into: what a state machine does between two FIFO writes a
    /// microsecond apart is a program, and leaving it unrun until the round
    /// closes overflows FIFOs that the hardware drains. So this device does
    /// advance to the accessing processor ([`LazyHandle::writer_tick`]),
    /// which is exact for that processor, and accepts what the scheduler
    /// warns of for the other one: it may see this block's state, and an
    /// interrupt from it, up to one round ahead of its own position.
    fn sync(&self, attrs: MemAttrs) {
        self.lazy.sync(self.current_tick());
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        if let Some(at) = writer {
            self.advance_to(at);
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn read(&self, b: usize, offset: u64, attrs: MemAttrs) -> u32 {
        if attrs.debug {
            return self.state.lock().core.read(b, offset, false).0;
        }
        self.sync(attrs);
        let (value, moved) = {
            let mut g = self.state.lock();
            let (value, moved) = g.core.read(b, offset, true);
            if moved {
                // A word left an RX FIFO: whoever was stalled on it may go.
                g.core.wake_all();
                g.invalidate();
                self.republish(&mut g);
            }
            (value, moved)
        };
        if moved {
            self.deliver();
        }
        self.settle();
        value
    }

    fn write(&self, b: usize, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) {
        self.sync(attrs);
        if (SM0_CLKDIV..RXF0_PUTGET0).contains(&offset)
            && (offset - SM0_CLKDIV) % SM_STRIDE == SM_INSTR
        {
            self.view_for_exec(b, ((offset - SM0_CLKDIV) / SM_STRIDE) as usize, offset, wdata, op);
        }
        let resampled = {
            let mut g = self.state.lock();
            g.core.write(b, offset, wdata, op);
            g.invalidate();
            self.republish(&mut g);
            // A FIFO push changes no program; everything else might.
            !(TXF0..TXF0 + 4 * SMS as u64).contains(&offset) && self.resample(&g)
        };
        self.deliver();
        if resampled {
            self.reobserve();
        }
        self.settle();
    }

    /// An instruction is about to be forced into state machine `n` of block
    /// `b` through `SMx_INSTR`, on the cycle the group stands on: the pins
    /// it samples that carry a waveform nobody observes are read at that
    /// instant — two cycles back through the synchronisers, or on the cycle
    /// itself for a bypassed pin (§11.5.6.3) — since the bank tells no one
    /// their edges. Called with **no lock held**.
    fn view_for_exec(&self, b: usize, n: usize, offset: u64, wdata: u32, op: AliasOp) {
        let Some(bank) = self.io.lock().bank.clone() else {
            return;
        };
        let lazy = bank.lazy_pins() as u32;
        if lazy == 0 {
            return;
        }
        let (tick, wanted, bypass) = {
            let mut g = self.state.lock();
            let instr = match op {
                AliasOp::Write => wdata,
                _ => op.apply(g.core.read(b, offset, false).0, wdata),
            };
            (
                g.core.tick,
                g.core.instr_samples(b, n, instr & 0xffff) & lazy,
                g.core.bypass(b),
            )
        };
        if wanted == 0 {
            return;
        }
        let (mut seen, mut levels) = (0u32, 0u32);
        for (at, mask) in [
            (tick.saturating_sub(2), wanted & !bypass),
            (tick, wanted & bypass),
        ] {
            if mask != 0
                && let Some((pins, high)) = bank.lazy_inputs_at(at, u64::from(mask))
            {
                seen |= pins as u32;
                levels |= high as u32;
            }
        }
        self.state.lock().core.see_for_exec(seen, levels);
    }

    /// Put a block in slot `b`, with whatever wires `from` already has for
    /// it.
    fn attach_block(&self, b: usize, from: Option<&Group>) -> bool {
        if self.state.lock().core.blocks[b].present {
            return false;
        }
        // One leaf lock at a time, and none across a call into the bank.
        let lines = from.map(|from| core::mem::take(&mut from.io.lock().lines[b]));
        let bank = self.io.lock().bank.clone();
        let claimed = bank.map(|bank| bank.function(FUNCSEL_PIO0 + b as u32));
        let port = {
            let mut io = self.io.lock();
            if let Some(lines) = lines {
                io.lines[b] = lines;
            }
            if io.ports[b].is_none() {
                io.ports[b] = claimed;
            }
            io.ports[b].clone()
        };
        let mut g = self.state.lock();
        g.core.reset_block(b);
        g.core.watched[b] = self.watched(b);
        g.ports[b] = port;
        g.driven[b] = None;
        g.invalidate();
        self.republish(&mut g);
        true
    }

    /// Which of block `b`'s lines somebody is connected to. The interrupt
    /// lines always count: they are what the block is for.
    fn watched(&self, b: usize) -> u16 {
        let io = self.io.lock();
        let mut watched = 0b11 << LINE_IRQ;
        for (i, wire) in io.lines[b].iter().enumerate() {
            if wire.is_some() {
                watched |= 1 << i;
            }
        }
        watched
    }

    /// Read §10.6.2.2's view off the bank into the core: which blocks
    /// Non-secure code reaches, and which pins it is granted. Returns
    /// whether that changed anything. Takes the bank's leaf lock under the
    /// group's.
    fn take_security(&self, g: &mut Guarded) -> bool {
        let Some(bank) = self.io.lock().bank.clone() else {
            return false;
        };
        let ns = [0, 1, 2].map(|b| bank.ns_reachable(FUNCSEL_PIO0 + b as u32));
        let pins = bank.ns_mask() as u32;
        let moved = g.core.ns != ns || g.core.ns_pins != pins;
        g.core.ns = ns;
        g.core.ns_pins = pins;
        moved
    }

    /// Make `bank`'s pins the group's. `false` if it already has another's.
    fn set_bank(self: &Arc<Self>, bank: &Arc<PinBank>) -> bool {
        let mut ports: [Option<Arc<PinFunction>>; BLOCKS] = [const { None }; BLOCKS];
        {
            let mut io = self.io.lock();
            match &io.bank {
                Some(held) if Arc::ptr_eq(held, bank) => return true,
                Some(_) => return false,
                None => {}
            }
            io.bank = Some(Arc::clone(bank));
        }
        let present = {
            let g = self.state.lock();
            [0, 1, 2].map(|b| g.core.blocks[b].present)
        };
        for b in 0..BLOCKS {
            if present[b] {
                ports[b] = Some(bank.function(FUNCSEL_PIO0 + b as u32));
            }
        }
        self.io.lock().ports = ports.clone();
        let inputs = bank.inputs_now() as u32;
        {
            let mut g = self.state.lock();
            g.ports = ports;
            g.core.set_inputs_settled(inputs);
            self.take_security(&mut g);
            g.driven = [None; BLOCKS];
            g.invalidate();
            self.republish(&mut g);
        }
        let client: Weak<dyn PinClient> = Arc::downgrade(self) as Weak<dyn PinClient>;
        bank.watch(client, u64::from(u32::MAX));
        self.deliver();
        true
    }
}

impl PinClient for Group {
    fn inputs_changed(&self, _inputs: u64, _changed: u64) {
        // The argument is what one sample saw. This can be reached again
        // from inside itself — catching up drives a pin, which is a sample —
        // so each call reads the pins as they are now, and the last to run
        // is never the one with the oldest news.
        let Some(bank) = self.io.lock().bank.clone() else {
            return;
        };
        self.lazy.sync_marked(self.current_tick());
        let inputs = bank.inputs_now() as u32;
        let mut g = self.state.lock();
        if g.core.set_inputs(inputs) {
            g.invalidate();
        }
        self.republish(&mut g);
    }

    fn before_mux_change(&self) {
        // The pad registers must be current at the instant a pin starts
        // listening to them.
        self.lazy.sync_marked(self.current_tick());
        self.deliver();
    }

    fn after_mux_change(&self) {
        // Which pad changes are visible has changed, and with it what the
        // next event is.
        let mut g = self.state.lock();
        g.invalidate();
        self.republish(&mut g);
    }

    fn security_changed(&self) {
        // Up to this instant the blocks saw what they saw.
        self.lazy.sync_marked(self.current_tick());
        let mut g = self.state.lock();
        if self.take_security(&mut g) {
            g.core.wake_all();
            g.invalidate();
        }
        self.republish(&mut g);
    }

    fn observed(&self) -> u64 {
        self.sampled.load(Ordering::Acquire)
    }
}

/// One block's register window onto whichever group it is in.
struct Window {
    group: Mutex<Arc<Group>>,
    index: usize,
    /// This block's `RESETS` line.
    reset: ResetInput,
}

impl fmt::Debug for Window {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Window")
            .field("index", &self.index)
            .finish_non_exhaustive()
    }
}

impl Window {
    fn group(&self) -> Arc<Group> {
        Arc::clone(&self.group.lock())
    }
}

impl Window {
    /// Put this block back to power-on, for a machine reset or its `RESETS`
    /// line. Called with no lock held.
    fn reset_block(&self) {
        // The tick is the group's cursor in its domain, the pin levels are
        // the outside world's, and both stay.
        let group = self.group();
        let resampled = {
            let mut g = group.state.lock();
            g.core.reset_block(self.index);
            g.invalidate();
            group.republish(&mut g);
            group.resample(&g)
        };
        group.deliver();
        if resampled {
            group.reobserve();
        }
    }
}

impl Resettable for Window {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // What the state machines did up to this instant, they did, and
        // the pads show it.
        let group = self.group();
        group.lazy.sync_marked(group.current_tick());
        group.deliver();
    }

    fn line_reset(&self) {
        self.reset_block();
    }
}

impl RegBlock for Window {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.group().read(self.index, offset, attrs))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would push a FIFO or run an instruction; refused
            // rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.group().write(self.index, offset, wdata, op, attrs);
        Ok(())
    }
}

/// An RP2350 PIO block.
#[derive(Debug)]
pub struct Pio {
    /// The group this block was built with. If it never joins another this
    /// is the one the scheduler advances, and the lazy surface reads it
    /// without the window's lock.
    own: Arc<Group>,
    window: Arc<Window>,
    region: RegionRef,
    /// The machine-file path of the IO block whose pins this drives.
    io: Option<String>,
    /// The machine-file path of the block whose group this one joins.
    join: Option<String>,
}

impl Pio {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an `index` above 2 or a property this class
    /// does not know.
    pub fn new(props: &Props) -> Result<Pio> {
        let mut r = props.reader();
        let index = r.or_range("index", 0u64, 0..=(BLOCKS as u64 - 1))?;
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let join = r.optional_link("group")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        let mut pio = Pio::with_index(index as usize);
        pio.io = io;
        pio.join = join;
        Ok(pio)
    }

    /// Build block `index` in a group of its own.
    ///
    /// # Panics
    ///
    /// If `index` is not 0, 1 or 2.
    #[must_use]
    pub fn with_index(index: usize) -> Pio {
        assert!(index < BLOCKS, "an RP2350 has PIO0, PIO1 and PIO2");
        let group = Group::new();
        group.attach_block(index, None);
        let window = Arc::new(Window {
            group: Mutex::with_rank(LockRank::LEAF, Arc::clone(&group)),
            index,
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "pio",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&window))),
        ));
        Pio {
            own: group,
            window,
            region,
            io: None,
            join: None,
        }
    }

    /// The group this block is in, for a neighbour built by hand to
    /// [`join`](Pio::join).
    #[must_use]
    pub fn group(&self) -> Arc<Group> {
        self.window.group()
    }

    /// Leave this block's own group for `group`. `false`, changing nothing,
    /// if `group` already has a block with this index.
    pub fn join(&self, group: &Arc<Group>) -> bool {
        let own = self.window.group();
        if Arc::ptr_eq(&own, group) {
            return true;
        }
        if !group.attach_block(self.window.index, Some(&own)) {
            return false;
        }
        *self.window.group.lock() = Arc::clone(group);
        group.deliver();
        true
    }

    /// Drive and read the pins of `bank`. `false` if the group already has
    /// another bank.
    pub fn attach(&self, bank: &Arc<PinBank>) -> bool {
        self.window.group().set_bank(bank)
    }

    fn line(port: &str) -> Option<usize> {
        if let Some(i) = IRQ_PINS.iter().position(|p| *p == port) {
            return Some(LINE_IRQ as usize + i);
        }
        if let Some(n) = port_index(port, TX_DREQ_PREFIX, SMS as u32) {
            return Some((LINE_TX_DREQ + n) as usize);
        }
        port_index(port, RX_DREQ_PREFIX, SMS as u32).map(|n| (LINE_RX_DREQ + n) as usize)
    }
}

impl Device for Pio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Every kind.
        self.window.reset_block();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.window.reset.save(w)?;
        let group = self.window.group();
        let g = group.state.lock();
        // The tick, the pins and the look-ahead are the group's, and every
        // block saves them: load order is nobody's to depend on.
        g.core.save_shared(w)?;
        let look = g.restoring.unwrap_or(Lookahead {
            budget: g.budget,
            beyond: g.ahead.as_ref().map(|ahead| ahead.beyond),
        });
        w.write_u32(look.budget)?;
        w.write_bool(look.beyond.is_some())?;
        w.write_u32(look.beyond.unwrap_or(0))?;
        g.core.blocks[self.window.index].save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.window.reset.load(r)?;
        let group = self.window.group();
        let b = self.window.index;
        {
            let mut g = group.state.lock();
            g.core.load_shared(r)?;
            let budget = r.read_u32()?;
            let ahead = r.read_bool()?;
            let beyond = r.read_u32()?;
            g.core.blocks[b] = Block::load(r)?;
            g.driven[b] = None;
            // No look-ahead until the whole group and its pins are back
            // (`after_load`): one made now would be of a group whose other
            // blocks are still the old machine's.
            g.ahead = None;
            g.restoring = Some(Lookahead {
                budget,
                beyond: ahead.then_some(beyond),
            });
            group.republish(&mut g);
            // Derived, and asked for by the bank once every block is back.
            let _ = group.resample(&g);
        }
        group.deliver();
        Ok(())
    }

    fn after_load(&self) {
        self.window.group().after_load();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.window, port, sources)
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == PIO_GROUP)
            .then(|| Export::Opaque(self.window.group() as Arc<dyn Any + Send + Sync>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(line) = Pio::line(port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!(
                    "a PIO block drives {}, `{TX_DREQ_PREFIX}0`…`3` and `{RX_DREQ_PREFIX}0`…`3`",
                    IRQ_PINS.join(", ")
                ),
            });
        };
        let group = self.window.group();
        let b = self.window.index;
        group.io.lock().lines[b][line] = Some(source);
        let watched = group.watched(b);
        {
            let mut g = group.state.lock();
            g.core.watched[b] = watched;
            g.driven[b] = None;
            g.invalidate();
            group.republish(&mut g);
        }
        group.deliver();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if Pio::line(port).is_some() {
            let group = self.window.group();
            group.state.lock().driven[self.window.index] = None;
            group.deliver();
        }
    }

    // Only the block that owns the group is on a clock and is advanced; the
    // ones that joined it are reached through it.

    fn is_lazy(&self) -> bool {
        self.join.is_none()
    }

    fn current_tick(&self) -> u64 {
        self.own.current_tick()
    }

    fn advance_to(&self, tick: u64) {
        self.own.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.own.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed at the processor that makes it
        // (`Group::sync`).
        handle.read_at_readers();
        self.own.lazy.attach(handle);
    }
}

impl Instance for Pio {
    /// Join the group `group` names, and take the pins of the IO block `io`
    /// names.
    ///
    /// # Errors
    ///
    /// If either names something that does not publish the handle, if the
    /// group already has a block with this `index`, or if `io` is not the
    /// bank the group already drives.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.join {
            let group = ctx.export_as::<Group>(path, PIO_GROUP)?;
            if !self.join(&group) {
                return Err(Error::Config {
                    at: String::from(ctx.path()),
                    message: format!(
                        "`group` names `{path}`, whose group already has a PIO{}",
                        self.window.index
                    ),
                });
            }
        }
        if let Some(path) = &self.io {
            let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            if !self.attach(&bank) {
                return Err(Error::Config {
                    at: String::from(ctx.path()),
                    message: format!(
                        "`io` names `{path}`, but this block's group already drives another bank"
                    ),
                });
            }
        }
        Ok(())
    }
}

/// The `rp.pio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 PIO block: four cycle-exact state machines, their FIFOs, IRQ flags and pins",
    properties: &[
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: false,
            summary: "which block: 0 (default), 1 or 2 — its pin function and its place among its neighbours",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins the block drives and reads",
        },
        PropertySpec {
            name: "group",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.pio object this block runs together with; the one without it needs a clock",
        },
    ],
    construct: |props| Ok(Box::new(Pio::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pio::new(props)?)))
}

/// What the validator should know about `rp.pio`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("index", ValueKind::Uint).range(0, BLOCKS as u64 - 1))
        .prop(PropSchema::new("io", ValueKind::Link))
        .prop(PropSchema::new("group", ValueKind::Link))
        .region("")
        .region("regs")
        .port_bank(TX_DREQ_PREFIX, PortDir::Out, SMS as u32)
        .port_bank(RX_DREQ_PREFIX, PortDir::Out, SMS as u32)
        .port(resetin::RESET_PIN, PortDir::In);
    for pin in IRQ_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    vec![schema]
}
