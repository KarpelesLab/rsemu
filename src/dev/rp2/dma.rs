//! The RP2350 DMA controller (`DMA`, datasheet §12.6).
//!
//! Sixteen channels, each a read address, a write address, a transfer count
//! and a control word, moving 8-, 16- or 32-bit items across the bus the
//! controller masters.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x40 × n + 0x00`… | `CHn_READ_ADDR`, `WRITE_ADDR`, `TRANS_COUNT`, `CTRL_TRIG` | alias 0; the last of each four is the trigger |
//! | `… + 0x10`… | `AL1_CTRL`, `AL1_READ_ADDR`, `AL1_WRITE_ADDR`, `AL1_TRANS_COUNT_TRIG` | the same four registers, reordered |
//! | `… + 0x20`… | `AL2_CTRL`, `AL2_TRANS_COUNT`, `AL2_READ_ADDR`, `AL2_WRITE_ADDR_TRIG` | |
//! | `… + 0x30`… | `AL3_CTRL`, `AL3_WRITE_ADDR`, `AL3_TRANS_COUNT`, `AL3_READ_ADDR_TRIG` | |
//! | `0x400` | `INTR` | one raw flag per channel; write one to clear |
//! | `0x404 + 0x10 × k`… | `INTEk`, `INTFk`, `INTSk` | the four interrupt outputs; `INTSk` is also write-one-to-clear |
//! | `0x440`… | `TIMER0`…`TIMER3` | the pacing timers, `X` over `Y` |
//! | `0x450` | `MULTI_CHAN_TRIGGER` | trigger every channel written as one |
//! | `0x454`, `0x458` | `SNIFF_CTRL`, `SNIFF_DATA` | the checksum sniffer |
//! | `0x460` | `FIFO_LEVELS` | reads zero: nothing is ever in flight between accesses |
//! | `0x464` | `CHAN_ABORT` | stop the channels written as one; reads zero at once |
//! | `0x468` | `N_CHANNELS` | 16 |
//! | `0x480`… | `SECCFG_CHn`, `SECCFG_IRQk`, `SECCFG_MISC` | storage, see below |
//! | `0x500`… | `MPU_CTRL`, `MPU_BARn`, `MPU_LARn` | storage, see below |
//! | `0x800 + 0x40 × n` | `CHn_DBG_CTDREQ`, `CHn_DBG_TCR` | the request counter and the `TRANS_COUNT` reload value |
//!
//! # A transfer takes time
//!
//! §12.6: "the DMA can perform one read access and one write access, up to
//! 32 bits in size, every clock cycle". So **one tick of the controller's
//! clock domain — one cycle of `clk_sys` — is one transfer**, across all
//! channels:
//!
//! ```text
//! object dma "rp.dma" { clock = clk_sys, space = mem, tied-high = [54] }
//! map mem 0x50000000 size 0x4000 = dma
//! wire dma.irq0 -> cpu0.irq10        # DMA_IRQ_0 … irq3 -> 13
//! wire uart0.tx-dreq -> dma.dreq28   # DREQ_UART0_TX
//! ```
//!
//! A copy never happens inside the store that triggered it and never
//! recursively: firmware that starts a channel and polls `BUSY`, or reads
//! `TRANS_COUNT` while it does something else, sees a count that goes down
//! at a word a cycle, and a 64-word copy is done 64 cycles after its
//! trigger.
//!
//! ## Lazily advanced, and not a runnable
//!
//! The tree's other DMA controller (`dev::stm32::dma`) is a *runnable*: the
//! scheduler hands it a budget of ticks each round, beside the processor.
//! This one is a **lazily advanced device** instead — the transfers of the
//! cycles that have passed are made when it is caught up, which the
//! scheduler does at the close of every round and before every access to
//! its registers — and the reason is what a round is. Runnables take turns,
//! each for the whole round, so one that has had its turn stands at the
//! round's planned end and can be given no more time until the others reach
//! it. Measured on `rp2350a` with this controller as a runnable: a channel
//! triggered in the middle of a round whose turn had already passed made
//! its first transfer at the next millisecond boundary; firmware that armed
//! a capture channel and then started the ADC at 100 kS/s found the
//! controller most of a millisecond ahead of it, and some ninety
//! conversions were made into an eight-entry FIFO before the controller's
//! next turn. A lazily advanced device is never
//! ahead of anybody, and it does not count as a second runnable on the
//! processor's crystal, which is what costs a board its live view of every
//! other timer (`Scheduler::shared_crystals`).
//!
//! What makes the rounds end where the controller needs them to is its
//! *next event*, recomputed whenever it is caught up or written:
//!
//! * **A trigger** starts counting cycles from the instruction that made
//!   it — the writer's own position (`LazyHandle::writer_tick`), where a
//!   processor without a live view would otherwise have its write placed at
//!   the start of the round — and the first transfer is made on the next
//!   cycle.
//! * **A completion** is an event: the cycle a channel on the permanent
//!   request, on a pacing timer, or on a peripheral request that is
//!   standing would reach a count of zero if it had the bus to itself. The
//!   round closes on the last transfer, so the completion interrupt rises on
//!   its cycle. With several channels sharing the bus the estimate is early,
//!   and is simply made again from where they then stand.
//! * **A request that has just risen** is answered on the next cycle: that
//!   is an event too. A request that has not risen is not one, and needs
//!   none — the peripheral that will raise it does so at an event of its
//!   own (a conversion completing) or inside an access, and every lazily
//!   advanced device is caught up at the close of each round.
//! * No two events are more than [`MAX_BEATS_PER_CALL`] cycles apart while a
//!   channel can move, so one catch-up never has more transfers to make than
//!   that. Should it be asked to cover more cycles anyway, it makes that
//!   many transfers and lets the rest of the cycles pass: a saturated
//!   endless channel may run slower than silicon, never unboundedly long.
//!
//! With several channels requesting, each tick goes to one of them:
//! round-robin, the `HIGH_PRIORITY` channels first, and one low-priority
//! channel after each full pass over those (the `HIGH_PRIORITY` field's
//! description).
//!
//! # Pacing: `TREQ_SEL`
//!
//! * `0x3f`, **permanent**: every tick.
//! * `0x3b`…`0x3e`, the **pacing timers**: timer *k* adds `X` to an
//!   accumulator each cycle and requests when it reaches `Y`, subtracting
//!   it — `X/Y` requests per cycle, exactly, and one per cycle at most. A
//!   request increments the channel's saturating six-bit request counter
//!   (§12.6.4.2), a transfer decrements it. The timers are computed in bulk
//!   between requests, not stepped per cycle.
//! * `0x00`…`0x3a`, a **peripheral DREQ**: input pin `dreq0`…`dreq58`,
//!   numbered as §12.6.4.1's table and pico-sdk's `dreq.h`. See below.
//!
//! # The DREQ seam
//!
//! On the silicon a peripheral pulses its request once per item it can take
//! or give, and the controller counts the pulses as credits. Between two
//! devices that are both exact about their FIFOs, that is equivalent to a
//! level, and the level is what this model's seam carries:
//!
//! **`dreqN` high means "one more transfer to or from me is good now".** A
//! transmitter holds it high while its FIFO has room and its DMA enable is
//! set; a receiver, while its FIFO has data. The controller samples the
//! level before each transfer and the transfer itself — an ordinary bus
//! access to the peripheral's data register — is what makes the peripheral
//! drop the line, synchronously, inside that access. So a FIFO can neither
//! overflow nor underflow, which is the guarantee the credit scheme exists
//! to give. Several drivers on one pin are a wired OR.
//!
//! Nothing outward happens when a pin changes: the level is one atomic, and
//! the transfer it asks for happens when the controller is next caught up.
//! A peripheral may therefore drive its request from inside its own
//! register handler.
//!
//! `tied-high` lists request numbers that are always asserted, for a
//! peripheral that is always ready and exports no pin — `DREQ_SHA256` (54)
//! on an RP2350, whose accelerator here hashes inside the write.
//!
//! **The PWM's requests are pulses.** `DREQ_PWM_WRAP0`…`11` (32–43) pulse
//! once per wrap and no transfer to the slice ends the pulse, so no level
//! could stand for them. For those twelve the pin is counted as the silicon
//! counts every request (§12.6.4.2, "Each 1-clock pulse on the dreq signal
//! increments this counter"): each rising edge adds one to the request
//! counter of every active channel that selects it, saturating at 63, and a
//! transfer spends one. `DBG_CTDREQ` reads that counter. A wrap is not an
//! event of the PWM's unless somebody needs it, so the controller publishes
//! which pulsed requests an active channel waits on ([`PulseDemand`], the
//! export [`PULSE_DEMAND`]); `rp.pwm` reads it (`dma = dma`) and makes those
//! wraps its events. A channel's credit arrives in the pass that delivered
//! the wrap when the PWM is caught up before the controller, which is why
//! the machine file declares it first.
//!
//! **Disconnection** (§10.6.2.2): "DMA channels below the least-set
//! effective permission bit (ignoring SU when SP is clear, and ignoring NSU
//! when NSP is clear) are disconnected from that peripheral's DREQ
//! signals." `rp.accessctrl` keeps [`DreqSecurity`] (the export
//! [`DREQ_SECURITY`]) in line with its bus access registers: a channel
//! whose `SECCFG_CHn` level is below the least one its peripheral's
//! register admits sees that request low, and no pulse of it. Until
//! ACCESSCTRL says otherwise every channel is connected; with the
//! registers' reset values every channel at its reset level (`SP`) is.
//!
//! **How soon a request is answered.** On the cycle after the controller
//! is next caught up with the line high: at the close of the round the
//! request rose in, or of the next one when the peripheral was caught up
//! after the controller in that pass. A lazily advanced peripheral raises
//! its request at an event of its own, which is where a round ends, so a
//! free-running ADC's sample is out of its FIFO before the next is in.
//!
//! | Pin | Request | Driven by |
//! | --- | --- | --- |
//! | `dreq24`…`dreq27` | `SPI0_TX`, `SPI0_RX`, `SPI1_TX`, `SPI1_RX` | an SPI's `tx-dreq` / `rx-dreq` |
//! | `dreq28`…`dreq31` | `UART0_TX`, `UART0_RX`, `UART1_TX`, `UART1_RX` | [`rp.uart`](super::uart)'s `tx-dreq` / `rx-dreq` |
//! | `dreq32`…`dreq43` | `PWM_WRAP0`…`11` | [`rp.pwm`](super::pwm)'s `dreq0`…`dreq11`, pulsed (above) |
//! | `dreq44`…`dreq47` | `I2C0_TX`, `I2C0_RX`, `I2C1_TX`, `I2C1_RX` | an I2C's `tx-dreq` / `rx-dreq` |
//! | `dreq48` | `ADC` | [`rp.adc`](super::adc)'s `dreq` |
//! | `dreq49`…`dreq51` | `XIP_STREAM`, `XIP_QMITX`, `XIP_QMIRX` | [`rp.qmi`](super::qmi)'s `stream-dreq`, `qmitx-dreq`, `qmirx-dreq` |
//! | `dreq54` | `SHA256` | `tied-high` |
//!
//! # Triggers, chaining, completion
//!
//! A write to the last register of an alias group, a set bit in
//! `MULTI_CHAN_TRIGGER`, or the completion of a channel whose `CHAIN_TO`
//! names this one starts a channel that is enabled, not busy and holds no
//! error flag: `BUSY` sets and the live count reloads from the value last
//! written to `TRANS_COUNT`. Writing zero to a trigger register is a *null
//! trigger*: it starts nothing and, with `IRQ_QUIET` set, raises the
//! channel's interrupt (§12.6.3.3).
//!
//! When the count reaches zero the channel clears `BUSY`, raises its
//! interrupt unless `IRQ_QUIET`, triggers its `CHAIN_TO` channel unless that
//! is itself, and in `MODE` 1 (`TRIGGER_SELF`) triggers itself again. `MODE`
//! `0xf` (`ENDLESS`) never decrements. A channel triggered with a count of
//! zero completes on the spot (and an endless or self-triggering one just
//! halts, without the completion actions, rather than spin).
//!
//! A bus error on either access sets `READ_ERROR` or `WRITE_ERROR`, stops
//! the channel, raises its interrupt, and suppresses `CHAIN_TO` (§12.6.7).
//! Both addresses have advanced past the faulting item, as the datasheet
//! says they do.
//!
//! # The sniffer
//!
//! Every item read by the channel `SNIFF_CTRL.DMACH` selects, while that
//! channel's `SNIFF_EN` and the sniffer's `EN` are set, updates
//! `SNIFF_DATA`: CRC-32 (IEEE 802.3, `0x04c11db7`) or CRC-16-CCITT
//! (`0x1021`), each most-significant-bit first or "with bit reversed data";
//! even parity; or a 32-bit sum. The CRC is a left-shifting register in both
//! bit orders, which is why zlib's CRC-32 needs `OUT_REV` as well as the
//! reversed mode — pico-examples' `sniff_crc` sets exactly that. `OUT_REV`
//! and `OUT_INV` transform the value on its way to a read and nothing else.
//!
//! # A bus master, and the re-entrancy contract
//!
//! The register state is one mutex at [`LockRank::DEVICE`], taken to *plan*
//! a transfer and released, then taken again to *commit* it. **It is never
//! held across a bus access or a wire change.** That is what lets a channel
//! write another channel's registers — the control-block idiom of
//! §12.6.9.2, trigger and all — through the same bus as everything else.
//!
//! # Not modelled, and assumptions
//!
//! * **Security.** `SECCFG_*` and `MPU_*` hold what is written (with
//!   `SECCFG_CHn.LOCK` setting on the first write to the channel, and
//!   freezing the register). One thing is acted on: **a channel's transfers
//!   carry its `SECCFG_CHn` level on the bus** (§12.6.6.1 — `S` and `P`,
//!   both set out of reset), as `MemAttrs::secure` and `privileged`, so that
//!   a bus filter such as ACCESSCTRL's sees a DMA access for what it is and
//!   a refused one is the channel's bus error; and the level decides which
//!   requests the channel is connected to (§10.6.2.2, above). Nothing else
//!   is enforced: who may write a channel's registers, the interrupt and
//!   miscellaneous levels, and the built-in MPU that is checked *before*
//!   the bus.
//! * **The pipeline.** A transfer's read and write happen together, so
//!   `FIFO_LEVELS` reads zero, `CHAN_ABORT` reads zero at once, and after a
//!   bus error both addresses are exactly one item past the fault.
//! * **Sniffer bit order for wide items** is an inference. A byte is
//!   unambiguous. A halfword or word is shifted in from its top bit down
//!   in the MSB-first modes and from bit 0 up in the reversed ones, after
//!   `SNIFF_CTRL.BSWAP`; the CRC-16 keeps to the low half of `SNIFF_DATA`
//!   and clears the high half.
//! * **`TRANS_COUNT` reads the live counter**, which a write does not
//!   change until the next trigger; `DBG_TCR` is the reload value.
//! * A pacing timer's accumulator moves only while some channel is busy;
//!   a timer with `X >= Y` (which includes `Y = 0` with `X` non-zero)
//!   requests every cycle.
//! * A channel's request counter is cleared when it is triggered, and
//!   counts timer requests and PWM wraps only while the channel is busy and
//!   enabled. For a level DREQ, `DBG_CTDREQ` reads the level, as 0 or 1.
//! * `DATA_SIZE` 3 is reserved and moves words.
//! * Unaligned addresses are passed to the bus as they are.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.DMA` (bit 2;
//! [`resetin`]). Its rising edge is made after the
//! controller has caught up — a transfer due before that instant is made —
//! and then stops every channel where it is and puts every register back to
//! its reset value: the channels, the interrupt registers, the pacing
//! timers, the sniffer and the MPU. The interrupts drop. A held controller
//! reads zero, drops writes and, having no busy channel, masters nothing.
//! The request *levels* are the peripherals' to drive and are not touched,
//! nor is the bus the controller masters.
//!
//! Sources: the RP2350 datasheet §12.6; pico-sdk `hardware/regs/dma.h`,
//! `hardware/regs/dreq.h` and `hardware_dma` (BSD-3-Clause). The plan /
//! bus access / commit shape of a bus master is this tree's own
//! `dev::stm32::dma`. No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AddressSpace, MemAttrs, MemResult, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::Width;
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{self, ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.dma";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// How many channels the RP2350's controller has.
pub const CHANNELS: usize = 16;
/// How many interrupt outputs.
pub const IRQS: usize = 4;
/// How many peripheral request inputs `TREQ_SEL` can select: `0x00`…`0x3a`.
pub const DREQS: u32 = 59;

/// The interrupt outputs (`DMA_IRQ_0`…`DMA_IRQ_3`).
pub const IRQ_PINS: [&str; IRQS] = ["irq0", "irq1", "irq2", "irq3"];
/// The prefix of the request inputs, `dreq0`…`dreq58`.
pub const DREQ_PREFIX: &str = "dreq";

/// Transfers one catch-up will make however many cycles it covers, and the
/// most cycles between two of the controller's events while a channel can
/// move — so that, as a rule, no catch-up is asked for more.
pub const MAX_BEATS_PER_CALL: u64 = 4096;

/// How far a chain of zero-length channels is followed inside one
/// completion before it is left where it stands.
const MAX_CHAIN_DEPTH: u32 = 2 * CHANNELS as u32;

/// "No event": nothing a round has to end on.
const NO_EVENT: u64 = u64::MAX;

const CHANNEL_BYTES: u64 = 0x40;
const CHANNELS_END: u64 = CHANNEL_BYTES * CHANNELS as u64;

const INTR: u64 = 0x400;
const IRQ_BLOCK_END: u64 = 0x440;
const TIMER0: u64 = 0x440;
const TIMER3: u64 = 0x44c;
const MULTI_CHAN_TRIGGER: u64 = 0x450;
const SNIFF_CTRL: u64 = 0x454;
const SNIFF_DATA: u64 = 0x458;
const FIFO_LEVELS: u64 = 0x460;
const CHAN_ABORT: u64 = 0x464;
const N_CHANNELS: u64 = 0x468;
const SECCFG_CH0: u64 = 0x480;
const SECCFG_CH15: u64 = 0x4bc;
const SECCFG_IRQ0: u64 = 0x4c0;
const SECCFG_IRQ3: u64 = 0x4cc;
const SECCFG_MISC: u64 = 0x4d0;
const MPU_CTRL: u64 = 0x500;
const MPU_BAR0: u64 = 0x504;
const MPU_END: u64 = 0x544;
const DBG_BASE: u64 = 0x800;
const DBG_END: u64 = DBG_BASE + CHANNELS_END;

const CTRL_EN: u32 = 1 << 0;
const CTRL_HIGH_PRIORITY: u32 = 1 << 1;
const CTRL_INCR_READ: u32 = 1 << 4;
const CTRL_INCR_READ_REV: u32 = 1 << 5;
const CTRL_INCR_WRITE: u32 = 1 << 6;
const CTRL_INCR_WRITE_REV: u32 = 1 << 7;
const CTRL_RING_SEL: u32 = 1 << 12;
const CTRL_IRQ_QUIET: u32 = 1 << 23;
const CTRL_BSWAP: u32 = 1 << 24;
const CTRL_SNIFF_EN: u32 = 1 << 25;
const CTRL_BUSY: u32 = 1 << 26;
const CTRL_WRITE_ERROR: u32 = 1 << 29;
const CTRL_READ_ERROR: u32 = 1 << 30;
const CTRL_AHB_ERROR: u32 = 1 << 31;
/// The plain read/write fields of `CTRL`: bits 25:0.
const CTRL_RW: u32 = 0x03ff_ffff;

const COUNT_MASK: u32 = 0x0fff_ffff;
const MODE_TRIGGER_SELF: u32 = 0x1;
const MODE_ENDLESS: u32 = 0xf;

const TREQ_TIMER0: u32 = 0x3b;
/// `DREQ_PWM_WRAP0`…`11`: the requests that are pulses, one a wrap, rather
/// than levels. See "The DREQ seam".
const PULSED: u64 = 0xfff << 32;

/// Whether request `treq` is counted pulse by pulse ([`PULSED`]).
#[inline]
fn pulsed(treq: u32) -> bool {
    treq < 64 && PULSED & (1 << treq) != 0
}

/// The export an `rp.dma` publishes its [`PulseDemand`] under.
pub const PULSE_DEMAND: ExportId = ExportId(0x5213);
/// The export an `rp.dma` publishes its [`DreqSecurity`] under.
pub const DREQ_SECURITY: ExportId = ExportId(0x5214);
const TREQ_PERMANENT: u32 = 0x3f;
/// The request counter saturates at six bits (§12.6.4.2).
const CREDIT_MAX: u8 = 63;

const CHANNEL_MASK: u32 = 0xffff;
const SNIFF_CTRL_MASK: u32 = 0xfff;
const SNIFF_EN: u32 = 1 << 0;
const SNIFF_BSWAP: u32 = 1 << 9;
const SNIFF_OUT_REV: u32 = 1 << 10;
const SNIFF_OUT_INV: u32 = 1 << 11;

const SECCFG_CH_RESET: u32 = 0x3;
const SECCFG_CH_LOCK: u32 = 0x4;
/// `SECCFG_CHn.S`: the channel is Secure.
const SECCFG_CH_S: u32 = 0x2;
/// `SECCFG_CHn.P`: the channel is privileged.
const SECCFG_CH_P: u32 = 0x1;
const SECCFG_IRQ_RESET: u32 = 0x3;
const SECCFG_MISC_RESET: u32 = 0x3ff;
const MPU_CTRL_MASK: u32 = 0xe;
const MPU_BAR_MASK: u32 = 0xffff_ffe0;
const MPU_LAR_MASK: u32 = 0xffff_ffe7;
const MPU_REGIONS: usize = 8;

/// One of a channel's four registers, as an alias group orders them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Reg {
    Read,
    Write,
    Count,
    Ctrl,
}

/// §12.6.3.1's table: sixteen words, four orders of the same four
/// registers. The last of each row is the trigger.
const ALIASES: [Reg; 16] = [
    Reg::Read,
    Reg::Write,
    Reg::Count,
    Reg::Ctrl,
    Reg::Ctrl,
    Reg::Read,
    Reg::Write,
    Reg::Count,
    Reg::Ctrl,
    Reg::Count,
    Reg::Read,
    Reg::Write,
    Reg::Ctrl,
    Reg::Write,
    Reg::Count,
    Reg::Read,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Channel {
    read_addr: u32,
    write_addr: u32,
    /// The live transfer counter.
    count: u32,
    /// `TRANS_COUNT` as last written: `MODE` and the reload value.
    reload: u32,
    /// The read/write fields of `CTRL`.
    ctrl: u32,
    busy: bool,
    read_error: bool,
    write_error: bool,
    /// The request counter, for a channel paced by a timer or a pulsed
    /// request ([`PULSED`]).
    credit: u8,
}

impl Channel {
    const RESET: Channel = Channel {
        read_addr: 0,
        write_addr: 0,
        count: 0,
        reload: 0,
        ctrl: 0,
        busy: false,
        read_error: false,
        write_error: false,
        credit: 0,
    };

    fn treq(&self) -> u32 {
        (self.ctrl >> 17) & 0x3f
    }

    fn chain_to(&self) -> usize {
        ((self.ctrl >> 13) & 0xf) as usize
    }

    fn mode(&self) -> u32 {
        self.reload >> 28
    }

    /// Bytes per item.
    fn size(&self) -> u32 {
        match (self.ctrl >> 2) & 3 {
            0 => 1,
            1 => 2,
            _ => 4,
        }
    }

    /// Scheduling transfers: triggered, not paused, not faulted.
    fn active(&self) -> bool {
        self.busy && self.ctrl & CTRL_EN != 0 && !self.read_error && !self.write_error
    }

    /// Whether the request counter paces this channel: a timer or a
    /// pulsed request. A level request is sampled instead.
    fn counted(&self) -> bool {
        self.timer().is_some() || pulsed(self.treq())
    }

    /// The timer this channel is paced by, if it is.
    fn timer(&self) -> Option<usize> {
        let treq = self.treq();
        (TREQ_TIMER0..TREQ_PERMANENT)
            .contains(&treq)
            .then(|| (treq - TREQ_TIMER0) as usize)
    }

    fn ctrl_read(&self) -> u32 {
        let mut v = self.ctrl;
        if self.busy {
            v |= CTRL_BUSY;
        }
        if self.write_error {
            v |= CTRL_WRITE_ERROR | CTRL_AHB_ERROR;
        }
        if self.read_error {
            v |= CTRL_READ_ERROR | CTRL_AHB_ERROR;
        }
        v
    }

    /// Step one address after an item: by the item size times −1, 0, 1 or
    /// 2, within the ring if it has one (§12.6.2.1).
    fn step(addr: u32, size: u32, incr: bool, rev: bool, ring_bits: u32) -> u32 {
        let next = match (incr, rev) {
            (true, false) => addr.wrapping_add(size),
            (true, true) => addr.wrapping_sub(size),
            (false, true) => addr.wrapping_add(2 * size),
            (false, false) => addr,
        };
        if ring_bits == 0 {
            next
        } else {
            let mask = (1u32 << ring_bits) - 1;
            (addr & !mask) | (next & mask)
        }
    }

    /// Both addresses move on by one item.
    fn advance_addresses(&mut self) {
        let size = self.size();
        let ring = (self.ctrl >> 8) & 0xf;
        let ring_write = self.ctrl & CTRL_RING_SEL != 0;
        self.read_addr = Channel::step(
            self.read_addr,
            size,
            self.ctrl & CTRL_INCR_READ != 0,
            self.ctrl & CTRL_INCR_READ_REV != 0,
            if ring_write { 0 } else { ring },
        );
        self.write_addr = Channel::step(
            self.write_addr,
            size,
            self.ctrl & CTRL_INCR_WRITE != 0,
            self.ctrl & CTRL_INCR_WRITE_REV != 0,
            if ring_write { ring } else { 0 },
        );
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ch: [Channel; CHANNELS],
    intr: u32,
    inte: [u32; IRQS],
    intf: [u32; IRQS],
    timer: [u32; 4],
    /// Each pacing timer's accumulator, below its `Y`.
    timer_acc: [u32; 4],
    sniff_ctrl: u32,
    sniff_data: u32,
    seccfg_ch: [u32; CHANNELS],
    seccfg_irq: [u32; IRQS],
    seccfg_misc: u32,
    mpu_ctrl: u32,
    mpu_bar: [u32; MPU_REGIONS],
    mpu_lar: [u32; MPU_REGIONS],
    /// The channel served last, per priority class: where round-robin
    /// resumes.
    last: [u8; 2],
    /// High-priority transfers since a low-priority channel was last
    /// considered.
    high_run: u8,
}

impl State {
    const RESET: State = State {
        ch: [Channel::RESET; CHANNELS],
        intr: 0,
        inte: [0; IRQS],
        intf: [0; IRQS],
        timer: [0; 4],
        timer_acc: [0; 4],
        sniff_ctrl: 0,
        sniff_data: 0,
        seccfg_ch: [SECCFG_CH_RESET; CHANNELS],
        seccfg_irq: [SECCFG_IRQ_RESET; IRQS],
        seccfg_misc: SECCFG_MISC_RESET,
        mpu_ctrl: 0,
        mpu_bar: [0; MPU_REGIONS],
        mpu_lar: [0; MPU_REGIONS],
        last: [CHANNELS as u8 - 1; 2],
        high_run: 0,
    };

    fn ints(&self, k: usize) -> u32 {
        (self.intr | self.intf[k]) & self.inte[k]
    }

    /// No channel busy: nothing moves until a register write.
    fn idle(&self) -> bool {
        self.ch.iter().all(|c| !c.busy)
    }

    /// Cycles until timer `k` has made `needed` more requests (`needed`
    /// not zero); `None` if it never will.
    fn timer_cycles(&self, k: usize, needed: u64) -> Option<u64> {
        let (x, y) = (
            u64::from(self.timer[k] >> 16),
            u64::from(self.timer[k] & 0xffff),
        );
        match x {
            0 => None,
            _ if x >= y => Some(needed),
            _ => Some((needed * y - u64::from(self.timer_acc[k])).div_ceil(x)),
        }
    }

    /// Trigger channel `n`: start it if it is enabled, idle and unfaulted.
    fn trigger(&mut self, n: usize, depth: u32) {
        let c = &mut self.ch[n];
        if c.ctrl & CTRL_EN == 0 || c.busy || c.read_error || c.write_error {
            return;
        }
        c.count = c.reload & COUNT_MASK;
        c.credit = 0;
        c.busy = true;
        if c.count == 0 {
            c.busy = false;
            // Nothing to do. A normal channel has completed; one that would
            // restart itself, or never count down, just halts.
            if c.mode() == 0 {
                self.complete(n, depth);
            }
        }
    }

    /// Channel `n`'s count reached zero: the end-of-sequence actions.
    fn complete(&mut self, n: usize, depth: u32) {
        let c = &mut self.ch[n];
        c.busy = false;
        let (quiet, chain, again) = (
            c.ctrl & CTRL_IRQ_QUIET != 0,
            c.chain_to(),
            c.mode() == MODE_TRIGGER_SELF,
        );
        if !quiet {
            self.intr |= 1 << n;
        }
        if depth >= MAX_CHAIN_DEPTH {
            return;
        }
        if chain != n {
            self.trigger(chain, depth + 1);
        }
        if again {
            self.trigger(n, depth + 1);
        }
    }

    /// Let `ticks` cycles pass on the pacing timers, crediting the channels
    /// they pace.
    fn tick_timers(&mut self, ticks: u64) {
        let mut pulses = [0u64; 4];
        for (k, pulses) in pulses.iter_mut().enumerate() {
            let (x, y) = (
                u64::from(self.timer[k] >> 16),
                u64::from(self.timer[k] & 0xffff),
            );
            if x == 0 {
                continue;
            }
            if x >= y {
                self.timer_acc[k] = 0;
                *pulses = ticks;
            } else {
                let total = u64::from(self.timer_acc[k]) + ticks * x;
                *pulses = total / y;
                self.timer_acc[k] = (total % y) as u32;
            }
        }
        for c in &mut self.ch {
            if let Some(k) = c.timer()
                && c.active()
            {
                c.credit = (u64::from(c.credit) + pulses[k]).min(u64::from(CREDIT_MAX)) as u8;
            }
        }
    }

    /// Cycles until timer `k` next requests, never zero; `None` if it never
    /// will.
    fn timer_due(&self, k: usize) -> Option<u64> {
        let (x, y) = (
            u64::from(self.timer[k] >> 16),
            u64::from(self.timer[k] & 0xffff),
        );
        match x {
            0 => None,
            _ if x >= y => Some(1),
            _ => Some((y - u64::from(self.timer_acc[k])).div_ceil(x)),
        }
    }

    /// Cycles until a timer could make an active channel eligible; `None`
    /// if no active channel is waiting on one.
    fn next_timer_request(&self) -> Option<u64> {
        self.ch
            .iter()
            .filter(|c| c.active())
            .filter_map(|c| self.timer_due(c.timer()?))
            .min()
    }
}

/// One transfer, planned under the lock and carried out without it.
#[derive(Debug, Clone, Copy)]
struct Beat {
    channel: usize,
    src: u64,
    dst: u64,
    width: Width,
    bswap: bool,
    /// `SECCFG_CHn`'s `S` and `P`: the level the transfer is made at.
    level: u32,
}

/// How a transfer ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Outcome {
    Moved(u32),
    ReadFault,
    WriteFault,
}

/// Feed one item to the sniffer (§12.6.8.2). `bytes` is the item's size.
fn sniff(calc: u32, acc: u32, value: u32, bytes: u32) -> u32 {
    let bits = bytes * 8;
    let crc = |acc: u32, top: u32, poly: u32, reversed: bool| {
        let mut acc = acc;
        for i in 0..bits {
            let bit = if reversed { i } else { bits - 1 - i };
            let feedback = ((acc >> top) ^ (value >> bit)) & 1;
            acc <<= 1;
            if feedback != 0 {
                acc ^= poly;
            }
        }
        acc
    };
    match calc {
        0x0 => crc(acc, 31, 0x04c1_1db7, false),
        0x1 => crc(acc, 31, 0x04c1_1db7, true),
        0x2 => crc(acc & 0xffff, 15, 0x1021, false) & 0xffff,
        0x3 => crc(acc & 0xffff, 15, 0x1021, true) & 0xffff,
        0xe => acc ^ (value.count_ones() & 1),
        0xf => acc.wrapping_add(value),
        _ => acc,
    }
}

/// Reverse the bytes of an item of `bytes` bytes.
fn bswap(value: u32, bytes: u32) -> u32 {
    match bytes {
        2 => u32::from((value as u16).swap_bytes()),
        4 => value.swap_bytes(),
        _ => value,
    }
}

/// Which pulsed requests (`DREQ_PWM_WRAP0`…`11`) some channel is waiting
/// on: active, selecting the request, and connected to it
/// ([`DreqSecurity`]). What a
/// peripheral that pulses its request reads to decide whether an instant
/// it would otherwise pass by in silence — a PWM wrap — has to be an event
/// of its own. Derived from the channels, never saved.
#[derive(Debug)]
pub struct PulseDemand {
    /// One bit per request number.
    mask: AtomicU64,
    /// Told when a bit is set that was clear.
    wakers: Mutex<Vec<Weak<dyn PulseWaker>>>,
}

/// A peripheral that pulses a request, told when a channel starts waiting
/// on one of them.
pub trait PulseWaker: fmt::Debug + Send + Sync {
    /// A bit of [`PulseDemand::mask`] has been set. Called with no lock of
    /// the controller's held; the peripheral republishes its next event.
    fn demand_rose(&self);
}

impl PulseDemand {
    fn new() -> PulseDemand {
        PulseDemand {
            mask: AtomicU64::new(0),
            wakers: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// The requests waited on, one bit per request number.
    #[inline]
    #[must_use]
    pub fn mask(&self) -> u64 {
        self.mask.load(Ordering::Relaxed)
    }

    /// Be told when a channel starts waiting on a request. Held weakly.
    pub fn watch(&self, waker: Weak<dyn PulseWaker>) {
        self.wakers.lock().push(waker);
    }

    /// Tell every watcher. Called with no lock held.
    fn wake(&self) {
        let wakers = self.wakers.lock().clone();
        for waker in wakers.iter().filter_map(Weak::upgrade) {
            waker.demand_rose();
        }
    }
}

/// Which channels each request reaches (§10.6.2.2): "DMA channels below
/// the least-set effective permission bit (ignoring SU when SP is clear,
/// and ignoring NSU when NSP is clear) are disconnected from that
/// peripheral's DREQ signals". `rp.accessctrl` keeps it in line with its
/// bus access registers; until it says otherwise every channel is
/// connected. Derived, never saved.
#[derive(Debug)]
pub struct DreqSecurity {
    /// Per channel security level (`SECCFG_CHn` bits 1:0 — NSU 0, NSP 1,
    /// SU 2, SP 3), the requests a channel at that level does not see.
    below: [AtomicU64; 4],
}

impl Default for DreqSecurity {
    fn default() -> DreqSecurity {
        DreqSecurity::open()
    }
}

impl DreqSecurity {
    /// Every channel connected to every request.
    #[must_use]
    pub fn open() -> DreqSecurity {
        DreqSecurity {
            below: core::array::from_fn(|_| AtomicU64::new(0)),
        }
    }

    /// Set, per level, the requests a channel at that level is disconnected
    /// from, one bit per request number.
    pub fn set(&self, below: [u64; 4]) {
        for (slot, mask) in self.below.iter().zip(below) {
            slot.store(mask, Ordering::Relaxed);
        }
    }

    /// Whether a channel whose `SECCFG_CHn` is `seccfg` sees request `treq`.
    #[inline]
    #[must_use]
    pub fn connected(&self, seccfg: u32, treq: u32) -> bool {
        treq >= 64 || self.below[(seccfg & 3) as usize].load(Ordering::Relaxed) & (1 << treq) == 0
    }
}

struct Shared {
    state: Mutex<State>,
    /// Each request pin's resolved level. Atomics, so that the inbound wire
    /// path takes no lock and can run inside a peripheral's own critical
    /// section.
    dreq: [AtomicBool; DREQS as usize],
    /// Requests that are always asserted (`tied-high`), one bit each.
    tied: u64,
    irqs: Mutex<[Option<WireSource>; IRQS]>,
    /// The space this controller masters, weakly: the machine owns it.
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    /// The tick of its own domain the controller has been caught up to.
    tick: AtomicU64,
    /// The tick of the trigger that last woke an idle controller: cycles up
    /// to it are not transfer opportunities.
    hold: AtomicU64,
    /// Channels found with a peripheral request standing when the next
    /// event was last worked out, one bit each. Derived.
    standing: AtomicU64,
    /// The next cycle a round has to end on. Derived.
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The pulsed requests a channel waits on, for whoever pulses them.
    demand: Arc<PulseDemand>,
    /// A pulsed request became demanded under the state lock, and the
    /// peripheral has not been told.
    demand_rose: AtomicBool,
    /// The channels each request is connected to.
    security: Arc<DreqSecurity>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("tied", &self.tied);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Shared {
    fn new(tied: u64) -> Shared {
        Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            dreq: core::array::from_fn(|_| AtomicBool::new(false)),
            tied,
            irqs: Mutex::with_rank(LockRank::WIRE, [const { None }; IRQS]),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            hold: AtomicU64::new(0),
            standing: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            demand: Arc::new(PulseDemand::new()),
            demand_rose: AtomicBool::new(false),
            security: Arc::new(DreqSecurity::open()),
        }
    }

    /// Tell a pulsing peripheral that a channel has started waiting on it,
    /// if one has. Called with no lock held, at the end of every entry
    /// point that can trigger a channel.
    #[inline]
    fn wake(&self) {
        if self.demand_rose.load(Ordering::Relaxed) && self.demand_rose.swap(false, Ordering::AcqRel)
        {
            self.demand.wake();
        }
    }

    /// A pulse on request `n` (§12.6.4.2: "Each 1-clock pulse on the dreq
    /// signal increments this counter"): credit every active channel that
    /// selects it and is connected to it, at the instant the controller is
    /// caught up to. Called from the request pin's sink, with no lock held.
    fn pulse(&self, n: u32) {
        // The pulse is now: the cycles before it are not its to pace.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let credited = {
            let mut state = self.state.lock();
            let seccfg = state.seccfg_ch;
            let mut credited = false;
            for (k, c) in state.ch.iter_mut().enumerate() {
                if c.active() && c.treq() == n && self.security.connected(seccfg[k], n) {
                    c.credit = (c.credit + 1).min(CREDIT_MAX);
                    credited = true;
                }
            }
            if credited {
                self.republish(&state, self.tick.load(Ordering::Relaxed));
            }
            credited
        };
        if credited && let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
        self.wake();
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Work out and publish the next cycle a round has to end on, for a
    /// controller caught up to `here`. See the module docs.
    fn republish(&self, state: &State, here: u64) {
        let base = here.max(self.hold.load(Ordering::Relaxed));
        let was = self.standing.load(Ordering::Relaxed);
        let (mut next, mut standing, mut demand) = (NO_EVENT, 0u64, 0u64);
        for (n, c) in state.ch.iter().enumerate() {
            if !c.active() {
                continue;
            }
            // Transfers left; an endless channel has no last one.
            let left = (c.mode() != MODE_ENDLESS).then_some(u64::from(c.count));
            let cycles = match (c.treq(), c.timer()) {
                (TREQ_PERMANENT, _) => left,
                (treq, None) if pulsed(treq) => {
                    if !self.security.connected(state.seccfg_ch[n], treq) {
                        continue;
                    }
                    demand |= 1 << treq;
                    // The credit in hand, then nothing until the next pulse:
                    // the peripheral's event, not this controller's.
                    match c.credit {
                        0 => continue,
                        credit => Some(left.map_or(u64::from(credit), |l| l.min(credit.into()))),
                    }
                }
                (_, Some(k)) => match left {
                    Some(left) => match left.saturating_sub(u64::from(c.credit)) {
                        0 => Some(left),
                        needed => match state.timer_cycles(k, needed) {
                            Some(cycles) => Some(cycles),
                            // A timer that is off: nothing will happen.
                            None => continue,
                        },
                    },
                    None if state.timer[k] >> 16 == 0 => continue,
                    None => None,
                },
                (treq, None) => {
                    if !self.requested(state.seccfg_ch[n], treq) {
                        continue;
                    }
                    standing |= 1 << n;
                    // A request that has just risen is answered next cycle.
                    if was & (1 << n) == 0 { Some(1) } else { left }
                }
            };
            let cycles = cycles.map_or(MAX_BEATS_PER_CALL, |c| c.clamp(1, MAX_BEATS_PER_CALL));
            next = next.min(base.saturating_add(cycles));
        }
        self.standing.store(standing, Ordering::Relaxed);
        self.next_event.store(next, Ordering::Relaxed);
        let old = self.demand.mask.swap(demand, Ordering::Relaxed);
        if demand & !old != 0 {
            self.demand_rose.store(true, Ordering::Release);
        }
    }

    /// Catch up to `tick`: make the transfers of the cycles since.
    fn advance_to(&self, tick: u64) {
        let from = self.tick.load(Ordering::Relaxed);
        if tick <= from {
            return;
        }
        self.tick.store(tick, Ordering::Relaxed);
        if self.state.lock().idle() {
            return;
        }
        let start = from.max(self.hold.load(Ordering::Relaxed));
        if tick > start {
            self.pump(tick - start);
        }
        self.republish(&self.state.lock(), tick);
        self.wake();
    }

    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    /// Whether peripheral request `n` is asserted.
    fn requesting(&self, n: u32) -> bool {
        self.tied & (1 << n) != 0 || self.dreq[n as usize].load(Ordering::Relaxed)
    }

    /// Whether a channel whose `SECCFG_CHn` is `seccfg` sees request `n`
    /// asserted: asserted, and the channel connected to it (§10.6.2.2).
    fn requested(&self, seccfg: u32, n: u32) -> bool {
        self.requesting(n) && self.security.connected(seccfg, n)
    }

    /// Whether `c`, whose `SECCFG_CHn` is `seccfg`, has a transfer request
    /// standing.
    fn eligible(&self, c: &Channel, seccfg: u32) -> bool {
        if !c.active() {
            return false;
        }
        match c.treq() {
            TREQ_PERMANENT => true,
            _ if c.counted() => c.credit > 0,
            treq => self.requested(seccfg, treq),
        }
    }

    /// Choose this cycle's channel and plan its transfer. Lock held, nothing
    /// called outward.
    fn plan(&self, state: &mut State) -> Option<Beat> {
        let pick = |state: &State, high: bool| {
            let after = usize::from(state.last[usize::from(high)]);
            (1..=CHANNELS)
                .map(|i| (after + i) % CHANNELS)
                .find(|&n| {
                    let c = &state.ch[n];
                    (c.ctrl & CTRL_HIGH_PRIORITY != 0) == high
                        && self.eligible(c, state.seccfg_ch[n])
                })
        };
        let highs = state
            .ch
            .iter()
            .zip(state.seccfg_ch)
            .filter(|(c, seccfg)| c.ctrl & CTRL_HIGH_PRIORITY != 0 && self.eligible(c, *seccfg))
            .count() as u8;
        // All the high-priority channels, then one low-priority one.
        let low_turn = state.high_run >= highs;
        let (n, high) = match (low_turn.then(|| pick(state, false)).flatten(), pick(state, true)) {
            (Some(n), _) => (n, false),
            (None, Some(n)) => (n, true),
            (None, None) => (pick(state, false)?, false),
        };
        state.last[usize::from(high)] = n as u8;
        state.high_run = if high { state.high_run.saturating_add(1) } else { 0 };
        let c = &mut state.ch[n];
        if c.counted() {
            c.credit -= 1;
        }
        Some(Beat {
            channel: n,
            src: u64::from(c.read_addr),
            dst: u64::from(c.write_addr),
            width: match c.size() {
                1 => Width::U8,
                2 => Width::U16,
                _ => Width::U32,
            },
            bswap: c.ctrl & CTRL_BSWAP != 0,
            level: state.seccfg_ch[n],
        })
    }

    /// Account for a transfer that has happened. Returns whether an
    /// interrupt flag was raised.
    fn commit(&self, beat: &Beat, outcome: Outcome) -> bool {
        let mut state = self.state.lock();
        let n = beat.channel;
        let intr = state.intr;
        if !state.ch[n].busy {
            // Aborted, or reset, by the very access this transfer made.
            return false;
        }
        let sniffed = state.sniff_ctrl & SNIFF_EN != 0
            && ((state.sniff_ctrl >> 1) & 0xf) as usize == n
            && state.ch[n].ctrl & CTRL_SNIFF_EN != 0;
        let c = &mut state.ch[n];
        let size = c.size();
        c.advance_addresses();
        match outcome {
            Outcome::ReadFault | Outcome::WriteFault => {
                // §12.6.7.1: halt, flag, interrupt, and no CHAIN_TO.
                if outcome == Outcome::ReadFault {
                    c.read_error = true;
                } else {
                    c.write_error = true;
                }
                c.busy = false;
                state.intr |= 1 << n;
            }
            Outcome::Moved(value) => {
                let endless = c.mode() == MODE_ENDLESS;
                if !endless {
                    c.count = c.count.saturating_sub(1);
                }
                let done = !endless && c.count == 0;
                if sniffed {
                    let seen = if state.sniff_ctrl & SNIFF_BSWAP != 0 {
                        bswap(value, size)
                    } else {
                        value
                    };
                    let calc = (state.sniff_ctrl >> 5) & 0xf;
                    state.sniff_data = sniff(calc, state.sniff_data, seen, size);
                }
                if done {
                    state.complete(n, 0);
                }
            }
        }
        state.intr != intr
    }

    /// One cycle's transfer, if any channel wants one. The re-entrancy
    /// contract written out: plan under the lock, release, touch the bus,
    /// retake the lock to commit, release, and only then drive a wire.
    fn step(&self, bus: &AddressSpace, attrs: MemAttrs) -> bool {
        let planned = {
            let mut state = self.state.lock();
            self.plan(&mut state)
        };
        let Some(beat) = planned else {
            return false;
        };
        let attrs = attrs
            .with_secure(beat.level & SECCFG_CH_S != 0)
            .with_privileged(beat.level & SECCFG_CH_P != 0);
        let outcome = match bus.read(beat.src, beat.width, attrs) {
            Err(_) => Outcome::ReadFault,
            Ok(value) => {
                let bytes = beat.width.bytes() as u32;
                let value = value as u32;
                let value = if beat.bswap { bswap(value, bytes) } else { value };
                match bus.write(beat.dst, beat.width, u64::from(value), attrs) {
                    Ok(()) => Outcome::Moved(value),
                    Err(_) => Outcome::WriteFault,
                }
            }
        };
        if self.commit(&beat, outcome) {
            self.refresh_irq();
        }
        true
    }

    /// Let `ticks` cycles pass, making their transfers. Returns how many
    /// cycles were worked through: all of them unless the transfer cap was
    /// reached first.
    fn pump(&self, ticks: u64) -> u64 {
        let Some((bus, requester)) = self.bus() else {
            return ticks;
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        let (mut left, mut beats) = (ticks, 0);
        while left > 0 && beats < MAX_BEATS_PER_CALL {
            self.state.lock().tick_timers(1);
            left -= 1;
            if self.step(&bus, attrs) {
                beats += 1;
                continue;
            }
            // Nothing could move this cycle. The only thing that changes
            // that without a register write or a wire is a pacing timer:
            // go to the cycle before its next request, or to the end.
            let mut state = self.state.lock();
            let skip = match state.next_timer_request() {
                Some(due) => (due - 1).min(left),
                None => left,
            };
            state.tick_timers(skip);
            left -= skip;
        }
        ticks - left
    }

    /// Drive the four outputs. Called with **no lock held**.
    fn refresh_irq(&self) {
        let ints: [u32; IRQS] = {
            let state = self.state.lock();
            core::array::from_fn(|k| state.ints(k))
        };
        let irqs = self.irqs.lock().clone();
        for (irq, ints) in irqs.iter().zip(ints) {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(ints != 0));
            }
        }
    }

    fn read_channel(&self, state: &State, offset: u64) -> u32 {
        let c = &state.ch[(offset / CHANNEL_BYTES) as usize];
        match ALIASES[((offset % CHANNEL_BYTES) / 4) as usize] {
            Reg::Read => c.read_addr,
            Reg::Write => c.write_addr,
            Reg::Count => (c.reload & !COUNT_MASK) | c.count,
            Reg::Ctrl => c.ctrl_read(),
        }
    }

    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            _ if offset < CHANNELS_END => self.read_channel(&state, offset),
            INTR => state.intr,
            _ if (INTR..IRQ_BLOCK_END).contains(&offset) => {
                let k = ((offset - INTR) / 0x10) as usize;
                match (offset - INTR) % 0x10 {
                    0x4 => state.inte[k],
                    0x8 => state.intf[k],
                    0xc => state.ints(k),
                    _ => 0,
                }
            }
            TIMER0..=TIMER3 => state.timer[((offset - TIMER0) / 4) as usize],
            SNIFF_CTRL => state.sniff_ctrl,
            SNIFF_DATA => {
                let mut v = state.sniff_data;
                if state.sniff_ctrl & SNIFF_OUT_REV != 0 {
                    v = v.reverse_bits();
                }
                if state.sniff_ctrl & SNIFF_OUT_INV != 0 {
                    v = !v;
                }
                v
            }
            // `MULTI_CHAN_TRIGGER` and `CHAN_ABORT` are self-clearing, and
            // nothing is ever in flight between two accesses.
            MULTI_CHAN_TRIGGER | FIFO_LEVELS | CHAN_ABORT => 0,
            N_CHANNELS => CHANNELS as u32,
            SECCFG_CH0..=SECCFG_CH15 => state.seccfg_ch[((offset - SECCFG_CH0) / 4) as usize],
            SECCFG_IRQ0..=SECCFG_IRQ3 => state.seccfg_irq[((offset - SECCFG_IRQ0) / 4) as usize],
            SECCFG_MISC => state.seccfg_misc,
            MPU_CTRL => state.mpu_ctrl,
            _ if (MPU_BAR0..MPU_END).contains(&offset) => {
                let i = ((offset - MPU_BAR0) / 8) as usize;
                if (offset - MPU_BAR0).is_multiple_of(8) {
                    state.mpu_bar[i]
                } else {
                    state.mpu_lar[i]
                }
            }
            _ if (DBG_BASE..DBG_END).contains(&offset) => {
                let k = ((offset - DBG_BASE) / CHANNEL_BYTES) as usize;
                let c = &state.ch[k];
                match (offset - DBG_BASE) % CHANNEL_BYTES {
                    0x0 => match c.treq() {
                        TREQ_PERMANENT => 0,
                        _ if c.counted() => u32::from(c.credit),
                        treq => u32::from(self.requested(state.seccfg_ch[k], treq)),
                    },
                    0x4 => c.reload,
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    fn write_channel(state: &mut State, offset: u64, wdata: u32, op: AliasOp) {
        let n = (offset / CHANNEL_BYTES) as usize;
        let word = ((offset % CHANNEL_BYTES) / 4) as usize;
        // "LOCK is set to 1 automatically upon a successful write to this
        // channel's control registers."
        state.seccfg_ch[n] |= SECCFG_CH_LOCK;
        let c = &mut state.ch[n];
        let value = match ALIASES[word] {
            Reg::Read => {
                c.read_addr = op.apply(c.read_addr, wdata);
                c.read_addr
            }
            Reg::Write => {
                c.write_addr = op.apply(c.write_addr, wdata);
                c.write_addr
            }
            Reg::Count => {
                c.reload = op.apply(c.reload, wdata);
                c.reload
            }
            Reg::Ctrl => {
                c.ctrl = op.apply(c.ctrl, wdata) & CTRL_RW;
                // Write-one-to-clear: the written ones themselves.
                if wdata & CTRL_READ_ERROR != 0 {
                    c.read_error = false;
                }
                if wdata & CTRL_WRITE_ERROR != 0 {
                    c.write_error = false;
                }
                c.ctrl
            }
        };
        if word % 4 != 3 {
            return;
        }
        if value != 0 {
            state.trigger(n, 0);
        } else if state.ch[n].ctrl & CTRL_IRQ_QUIET != 0 {
            // A null trigger: the end of a control-block chain (§12.6.3.3).
            state.intr |= 1 << n;
        }
    }

    /// `here` is where the write happens in this controller's domain.
    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, here: u64) {
        // Until the lock is taken: the transfers of the cycles before the
        // write have been made (`RegBlock::write_reg` caught up first).
        let mut state = self.state.lock();
        let was_idle = state.idle();
        // A self-clearing strobe is the written ones themselves, and a
        // write through the CLR alias is not a request.
        let strobe = if op == AliasOp::Clear { 0 } else { wdata & CHANNEL_MASK };
        match offset {
            _ if offset < CHANNELS_END => Shared::write_channel(&mut state, offset, wdata, op),
            // Write-one-to-clear: the written ones themselves.
            INTR => state.intr &= !(wdata & CHANNEL_MASK),
            _ if (INTR..IRQ_BLOCK_END).contains(&offset) => {
                let k = ((offset - INTR) / 0x10) as usize;
                match (offset - INTR) % 0x10 {
                    0x4 => state.inte[k] = op.apply(state.inte[k], wdata) & CHANNEL_MASK,
                    0x8 => state.intf[k] = op.apply(state.intf[k], wdata) & CHANNEL_MASK,
                    0xc => state.intr &= !(wdata & CHANNEL_MASK),
                    _ => {}
                }
            }
            TIMER0..=TIMER3 => {
                let k = ((offset - TIMER0) / 4) as usize;
                state.timer[k] = op.apply(state.timer[k], wdata);
                let y = state.timer[k] & 0xffff;
                state.timer_acc[k] = state.timer_acc[k].min(y.saturating_sub(1));
            }
            MULTI_CHAN_TRIGGER => {
                for n in 0..CHANNELS {
                    if strobe & (1 << n) != 0 {
                        state.trigger(n, 0);
                    }
                }
            }
            SNIFF_CTRL => state.sniff_ctrl = op.apply(state.sniff_ctrl, wdata) & SNIFF_CTRL_MASK,
            SNIFF_DATA => state.sniff_data = op.apply(state.sniff_data, wdata),
            CHAN_ABORT => {
                for (n, ch) in state.ch.iter_mut().enumerate() {
                    if strobe & (1 << n) != 0 {
                        // "This clears the transfer counter and forces the
                        // channel into an inactive state."
                        ch.busy = false;
                        ch.count = 0;
                        ch.credit = 0;
                    }
                }
            }
            SECCFG_CH0..=SECCFG_CH15 => {
                let n = ((offset - SECCFG_CH0) / 4) as usize;
                if state.seccfg_ch[n] & SECCFG_CH_LOCK == 0 {
                    state.seccfg_ch[n] = op.apply(state.seccfg_ch[n], wdata) & 0x7;
                }
            }
            SECCFG_IRQ0..=SECCFG_IRQ3 => {
                let k = ((offset - SECCFG_IRQ0) / 4) as usize;
                state.seccfg_irq[k] = op.apply(state.seccfg_irq[k], wdata) & 0x3;
            }
            SECCFG_MISC => state.seccfg_misc = op.apply(state.seccfg_misc, wdata) & 0x3ff,
            MPU_CTRL => state.mpu_ctrl = op.apply(state.mpu_ctrl, wdata) & MPU_CTRL_MASK,
            _ if (MPU_BAR0..MPU_END).contains(&offset) => {
                let i = ((offset - MPU_BAR0) / 8) as usize;
                if (offset - MPU_BAR0).is_multiple_of(8) {
                    state.mpu_bar[i] = op.apply(state.mpu_bar[i], wdata) & MPU_BAR_MASK;
                } else {
                    state.mpu_lar[i] = op.apply(state.mpu_lar[i], wdata) & MPU_LAR_MASK;
                }
            }
            // `DBG_CTDREQ`: "write any value: clears the counter".
            _ if (DBG_BASE..DBG_END).contains(&offset)
                && (offset - DBG_BASE).is_multiple_of(CHANNEL_BYTES) =>
            {
                state.ch[((offset - DBG_BASE) / CHANNEL_BYTES) as usize].credit = 0;
            }
            _ => {}
        }
        if was_idle && !state.idle() {
            // Cycles are counted from the trigger: the first transfer is
            // made on the one after it.
            self.hold.store(here, Ordering::Relaxed);
        }
        self.republish(&state, here);
    }
}

impl Shared {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    fn reset_registers(&self) {
        // The request levels are the peripherals' to drive, and stay.
        // So is the tick: the controller's place in its domain.
        *self.state.lock() = State::RESET;
        self.hold.store(0, Ordering::Relaxed);
        self.standing.store(0, Ordering::Relaxed);
        self.next_event.store(NO_EVENT, Ordering::Relaxed);
        self.demand.mask.store(0, Ordering::Relaxed);
        self.refresh_irq();
    }
}

impl Resettable for Shared {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

impl RegBlock for Shared {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        // No read here has a side effect; a debugger's just does not catch
        // the controller up first.
        if attrs.debug {
            return Ok(self.read_register(offset));
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let value = self.read_register(offset);
        self.lazy.settle(self.next_event_tick());
        self.wake();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would start a transfer or acknowledge an
            // interrupt; refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        // Where the writer stands, when catch-up could not bring this
        // device there: a trigger counts its cycles from the instruction
        // that made it.
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        let tick = self.tick.load(Ordering::Relaxed);
        self.write_register(offset, wdata, op, writer.map_or(tick, |w| w.max(tick)));
        self.refresh_irq();
        self.lazy.settle(self.next_event_tick());
        self.wake();
        Ok(())
    }
}

/// One request pin, with the wired OR of everything driving it.
#[derive(Debug)]
struct DreqPin {
    shared: Arc<Shared>,
    index: usize,
    drivers: FanIn,
}

impl WireSink for DreqPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        // No lock, no outward call: the transfer this asks for happens in
        // `run`.
        self.drivers.set(src, level);
        let high = self.drivers.resolve(Resolve::Or).is_high();
        let was = self.shared.dreq[self.index].swap(high, Ordering::Relaxed);
        if high && !was && pulsed(self.index as u32) {
            // A pulsed request counts its rising edges (§12.6.4.2). Its
            // driver pulses with no lock held, so the credit is taken here.
            self.shared.pulse(self.index as u32);
        }
    }
}

/// The RP2350 DMA controller.
#[derive(Debug)]
pub struct Dma {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The request pins handed out, kept alive here: a net holds its sinks
    /// weakly.
    pins: Mutex<Vec<Arc<DreqPin>>>,
}

impl Dma {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `tied-high` is not a list of request numbers
    /// below 59, or a property is one this class does not know.
    pub fn new(props: &Props) -> Result<Dma> {
        let mut r = props.reader();
        let mut tied = 0u64;
        for value in r.optional_list("tied-high")?.unwrap_or_default() {
            let n = value.to_uint("tied-high")?;
            if n >= u64::from(DREQS) {
                return Err(Error::Property(format!(
                    "`tied-high` names request {n}; the peripheral requests are 0 to {}",
                    DREQS - 1
                )));
            }
            tied |= 1 << n;
        }
        r.finish()?;
        Ok(Dma::with_tied(tied))
    }

    /// Build one whose requests in the bit mask `tied` are always asserted.
    #[must_use]
    pub fn with_tied(tied: u64) -> Dma {
        let shared = Arc::new(Shared::new(tied));
        let region = Arc::new(Region::io(
            "dma",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&shared))),
        ));
        Dma {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Point the controller at the space it masters.
    ///
    /// Normally done by [`Instance::bind`] from the object's `space =`
    /// property; a test that builds its own space calls this.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// Drive peripheral request `n` as a wire would. Out of range is
    /// ignored.
    pub fn set_request(&self, n: u32, level: Level) {
        if let Some(line) = self.shared.dreq.get(n as usize) {
            line.store(level.is_high(), Ordering::Relaxed);
        }
    }

    /// Whether channel `n` is busy.
    #[must_use]
    pub fn is_busy(&self, n: usize) -> bool {
        n < CHANNELS && self.shared.state.lock().ch[n].busy
    }

    /// Let `ticks` cycles of the controller's clock pass, making their
    /// transfers, without moving its place in its domain: what a catch-up
    /// does, for a caller with no scheduler. Returns the cycles worked
    /// through, which is all of them unless [`MAX_BEATS_PER_CALL`] transfers
    /// were made first.
    pub fn pump(&self, ticks: u64) -> u64 {
        self.shared.pump(ticks)
    }
}

impl Default for Dma {
    fn default() -> Dma {
        Dma::with_tied(0)
    }
}

impl Device for Dma {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` takes the space and a `map` statement
        // places the registers.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.shared.reset.save(w)?;
        let state = *self.shared.state.lock();
        for c in &state.ch {
            w.write_u32(c.read_addr)?;
            w.write_u32(c.write_addr)?;
            w.write_u32(c.count)?;
            w.write_u32(c.reload)?;
            w.write_u32(c.ctrl)?;
            w.write_bool(c.busy)?;
            w.write_bool(c.read_error)?;
            w.write_bool(c.write_error)?;
            w.write_u8(c.credit)?;
        }
        w.write_u32(state.intr)?;
        for k in 0..IRQS {
            w.write_u32(state.inte[k])?;
            w.write_u32(state.intf[k])?;
            w.write_u32(state.seccfg_irq[k])?;
            w.write_u32(state.timer[k])?;
            w.write_u32(state.timer_acc[k])?;
        }
        w.write_u32(state.sniff_ctrl)?;
        w.write_u32(state.sniff_data)?;
        for v in state.seccfg_ch {
            w.write_u32(v)?;
        }
        w.write_u32(state.seccfg_misc)?;
        w.write_u32(state.mpu_ctrl)?;
        for i in 0..MPU_REGIONS {
            w.write_u32(state.mpu_bar[i])?;
            w.write_u32(state.mpu_lar[i])?;
        }
        w.write_u8(state.last[0])?;
        w.write_u8(state.last[1])?;
        w.write_u8(state.high_run)?;
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))?;
        w.write_u64(self.shared.hold.load(Ordering::Relaxed))
        // The request levels are not saved: a load is followed by every net
        // being announced again, which is the peripherals saying what they
        // hold.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.reset.load(r)?;
        let mut state = State::RESET;
        for c in &mut state.ch {
            c.read_addr = r.read_u32()?;
            c.write_addr = r.read_u32()?;
            c.count = r.read_u32()? & COUNT_MASK;
            c.reload = r.read_u32()?;
            c.ctrl = r.read_u32()? & CTRL_RW;
            c.busy = r.read_bool()?;
            c.read_error = r.read_bool()?;
            c.write_error = r.read_bool()?;
            c.credit = r.read_u8()?.min(CREDIT_MAX);
        }
        state.intr = r.read_u32()? & CHANNEL_MASK;
        for k in 0..IRQS {
            state.inte[k] = r.read_u32()? & CHANNEL_MASK;
            state.intf[k] = r.read_u32()? & CHANNEL_MASK;
            state.seccfg_irq[k] = r.read_u32()? & 0x3;
            state.timer[k] = r.read_u32()?;
            state.timer_acc[k] = r.read_u32()? & 0xffff;
        }
        state.sniff_ctrl = r.read_u32()? & SNIFF_CTRL_MASK;
        state.sniff_data = r.read_u32()?;
        for v in &mut state.seccfg_ch {
            *v = r.read_u32()? & 0x7;
        }
        state.seccfg_misc = r.read_u32()? & 0x3ff;
        state.mpu_ctrl = r.read_u32()? & MPU_CTRL_MASK;
        for i in 0..MPU_REGIONS {
            state.mpu_bar[i] = r.read_u32()? & MPU_BAR_MASK;
            state.mpu_lar[i] = r.read_u32()? & MPU_LAR_MASK;
        }
        state.last[0] = r.read_u8()? % CHANNELS as u8;
        state.last[1] = r.read_u8()? % CHANNELS as u8;
        state.high_run = r.read_u8()?;
        let tick = r.read_u64()?;
        self.shared.tick.store(tick, Ordering::Relaxed);
        self.shared.hold.store(r.read_u64()?, Ordering::Relaxed);
        {
            let mut held = self.shared.state.lock();
            *held = state;
            // A request standing at the save is answered a cycle after the
            // load, which is at worst a cycle early.
            self.shared.standing.store(0, Ordering::Relaxed);
            self.shared.republish(&held, tick);
        }
        self.shared.refresh_irq();
        self.shared.wake();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(k) = IRQ_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a DMA controller drives {}", IRQ_PINS.join(", ")),
            });
        };
        self.shared.irqs.lock()[k] = Some(source);
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if IRQ_PINS.contains(&port) {
            self.shared.refresh_irq();
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        match which {
            PULSE_DEMAND => Some(Export::Opaque(Arc::clone(&self.shared.demand) as _)),
            DREQ_SECURITY => Some(Export::Opaque(Arc::clone(&self.shared.security) as _)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = resetin::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let index = validate::port_index(port, DREQ_PREFIX, DREQS)? as usize;
        let pin = Arc::new(DreqPin {
            shared: Arc::clone(&self.shared),
            index,
            drivers: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn is_lazy(&self) -> bool {
        // And not a runnable: the module docs say why.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that a trigger can be placed where its writer stands.
        handle.read_at_readers();
        self.shared.lazy.attach(handle);
    }
}

/// The machine layer's half: a DMA controller is a bus master.
impl Instance for Dma {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "a DMA controller masters the bus it transfers across: add `space = mem` to the \
                 object that declares it",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `rp.dma` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 DMA controller: sixteen channels mastering the bus a transfer a cycle, paced \
              by peripheral requests or its own timers; chaining, four interrupts, the CRC sniffer",
    properties: &[PropertySpec {
        name: "tied-high",
        kind: ValueKind::List,
        required: false,
        summary: "peripheral request numbers that are always asserted, e.g. [54] for \
                  DREQ_SHA256 (default none)",
    }],
    construct: |props| Ok(Box::new(Dma::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dma::new(props)?)))
}

/// What the validator should know about `rp.dma`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("tied-high", ValueKind::List))
        .region("")
        .region("regs")
        .port_bank(DREQ_PREFIX, PortDir::In, DREQS)
        .port(resetin::RESET_PIN, PortDir::In);
    for pin in IRQ_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests;
