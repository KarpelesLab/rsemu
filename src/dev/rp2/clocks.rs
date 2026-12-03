//! The RP2350 clock generators (`CLOCKS`, datasheet §8.1).
//!
//! Ten generators — `clk_gpout0`–`3`, `clk_ref`, `clk_sys`, `clk_peri`,
//! `clk_hstx`, `clk_usb`, `clk_adc` — each a mux and a divider, three words
//! apiece from offset zero:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `12n + 0` | `CLK_x_CTRL` | `AUXSRC`, and per generator `SRC`, `ENABLE`, `KILL`, `DC50`, `PHASE`, `NUDGE`; read-only `ENABLED` |
//! | `12n + 4` | `CLK_x_DIV` | 16.16 for `gpout` and `sys`; integer only, 8 bits for `ref`, 2 for `peri`/`hstx`, 4 for `usb`/`adc` |
//! | `12n + 8` | `CLK_x_SELECTED` | one-hot glitchless mux position for `ref` and `sys`; hard-wired 1 elsewhere |
//! | `0x78`–`0x80` | `DFTCLK_*_CTRL` | storage |
//! | `0x84`, `0x88` | `CLK_SYS_RESUS_CTRL`, `_STATUS` | the resuscitation circuit |
//! | `0x8c`–`0xa8` | `FC0_*` | the frequency counter |
//! | `0xac`–`0xb8` | `WAKE_EN0/1`, `SLEEP_EN0/1` | the top-level clock gates, below |
//! | `0xbc`, `0xc0` | `ENABLED0/1` | read-only: the gates in force |
//! | `0xc4`–`0xd0` | `INTR`/`INTE`/`INTF`/`INTS` | the resus interrupt |
//!
//! # The frequencies are real
//!
//! This block computes the exact rate of every generator from its mux and
//! divider and from what the oscillators and PLLs are producing, and **asks
//! the scheduler to run the machine's clock domains at those rates**
//! (`docs/techniques/clock-control.md`). A machine file hands it two sets of
//! names:
//!
//! * **the producers** — `xosc`, `rosc`, `pll-sys`, `pll-usb` — objects of
//!   class `rp.xosc`, `rp.rosc` and `rp.pll`, whose published
//!   [`ClockSource`] it takes at bind time and listens to. A producer that
//!   is not named reads as stopped;
//! * **the outputs** — `clk-ref`, `clk-sys`, `clk-peri`, `clk-hstx`,
//!   `clk-usb`, `clk-adc`, `clk-gpout0`–`3` — `clock` objects, each of which
//!   must be declared **directly against the crystal** (`clock = xtal * a /
//!   b`). It re-rates each one to `rate / reference` whenever a write here or
//!   in a producer moves it.
//!
//! ```text
//! osc xtal = 12000000 Hz
//! object clk_ref "clock" { clock = xtal * 11 / 12 }   # ROSC, 11 MHz
//! object clk_sys "clock" { clock = xtal * 11 / 12 }
//! object clocks "rp.clocks" {
//!   xosc = "xosc", rosc = "rosc", pll-sys = "pll_sys", pll-usb = "pll_usb",
//!   clk-ref = "clk_ref", clk-sys = "clk_sys", …
//! }
//! ```
//!
//! Every output hangs off the crystal rather than off its neighbour — the
//! tree is flat — because the muxes make any generator's parent a matter of
//! register state, and a rating is measured against a parent that the seam
//! cannot change. The ring oscillator is therefore modelled as an exact
//! ratio of the crystal too ([`rosc`](crate::dev::rp2::rosc)): what firmware
//! measures is exactly the nominal figure, and the two oscillators' physical
//! independence is not modelled.
//!
//! After the A4 boot ROM and pico-sdk's `runtime_init_clocks` on a 12 MHz
//! board that is `clk_ref` = 12 MHz, `clk_sys` = `clk_peri` = `clk_hstx` =
//! 150 MHz, `clk_usb` = `clk_adc` = 48 MHz; the test at the bottom replays
//! both and asserts it.
//!
//! ## For a sibling block
//!
//! A UART or the TICKS block that wants a rate has two routes. **Being on
//! the domain** is the usual one: `clock = clk_peri` makes one tick of the
//! device one cycle of `clk_peri`, at whatever rate that currently is, with
//! nothing to ask. A block that needs the number in hertz takes this
//! block's [`ExportId::CLOCK_TREE`], a [`Rates`], through
//! `BindCtx::export_as::<Rates>(…)` and calls [`Rates::hz`]; a stopped
//! generator reads zero, and [`Rates::generation`] says when to recompute a
//! cached divisor.
//!
//! ## Arithmetic
//!
//! Integer and exact throughout: a rate is a [`Rational`] and a divider
//! scales it by `65536 / DIV`, where an `INT` of zero means the field's
//! maximum plus one. A fractional divisor is represented exactly as the mean
//! frequency; the cycle-to-cycle jitter §8.1.3.3 describes is not there. A
//! rate that does not fit a `u64` ratio reads as stopped.
//!
//! # What else is modelled
//!
//! * **`SELECTED`** for `clk_ref` and `clk_sys` is `1 << CTRL.SRC`, in the
//!   same write: the SDK spins on `selected & (1 << src)` and on
//!   `selected == 1`. `CLK_SYS_CTRL` resets to `0x41` (aux, ROSC), the A3-on
//!   value (§8.1.1), so `CLK_SYS_SELECTED` reads 2 out of reset; the
//!   register table's reset value of 1 predates that change.
//! * **`ENABLE`/`ENABLED`**: `CTRL.ENABLED` follows `ENABLE` (and not
//!   `KILL`) at once. A generator that is not enabled has a rate of zero —
//!   which leaves its clock domain at the rate it had: the seam re-rates, it
//!   does not gate. That rate is then in none of this block's registers —
//!   after a watchdog reboot `clk_peri` is still rated as it last ran, with
//!   `CLK_PERI_CTRL` back at zero — so it is the machine's clock chunk, not
//!   this block's, that carries a domain's rating through a snapshot
//!   (`machine::machine`, `save_clocks`). pico-sdk does not poll `ENABLED`; it waits a few cycles.
//! * **`FC0`**: a write to `FC0_SRC` measures and finishes within the write,
//!   so `FC0_STATUS.RUNNING` never reads set and `DONE` reads set from then
//!   on. `FC0_RESULT` is what the counter would settle on —
//!   `source / clk_ref × FC0_REF_KHZ`, in kHz with five fractional bits,
//!   truncated — so it is right only if firmware states `clk_ref` correctly,
//!   as on the part. `PASS`/`SLOW`/`FAST`/`FAIL` compare the kHz with
//!   `FC0_MIN_KHZ`/`FC0_MAX_KHZ`; a stopped source or a stopped `clk_ref`
//!   gives `DIED` and `FAIL`. `FC0_INTERVAL`'s accuracy steps and `FC0_DELAY`
//!   change nothing.
//! * **Resus** (§8.1.5): with `CLK_SYS_RESUS_CTRL.ENABLE` set, a clk_sys
//!   that stops while clk_ref runs — its PLL powered down under it, its
//!   source switched off — or a write of `FRCE`, puts clk_sys on clk_ref
//!   whatever `CLK_SYS_CTRL` says, sets `RESUSSED` and `INTR`, and holds
//!   until `CLEAR` is written: pico-sdk's `clocks_enable_resus` and its
//!   handler work as on the part. It acts at the change that stopped
//!   clk_sys rather than `TIMEOUT` clk_ref cycles later.
//! * The `irq` output is `INTS`: `INTR & INTE | INTF`.
//!
//! # The DORMANT state
//!
//! An oscillator whose `DORMANT` register holds `"coma"` has stopped
//! ([`rp.xosc`](super::xosc), [`rp.rosc`](super::rosc)), and if nothing else
//! is left to run `clk_sys` from, the chip is in the DORMANT state
//! (datasheet §6.5.3): "all clocks (and all oscillators) are disabled" and
//! code execution resumes where it stopped when a GPIO event or the
//! always-on timer's alarm restarts the oscillator. The block's `dormant`
//! output is high for as long as that lasts, and the machine file gives it
//! to whatever has to stand still:
//!
//! ```text
//! wire clocks.dormant -> cpu0.hold
//! wire clocks.dormant -> cpu1.hold
//! wire clocks.dormant -> ticks.stop
//! ```
//!
//! A held core executes nothing, so a dormant board costs the host what
//! one asleep in `wfi` does. The line is high only when an
//! oscillator *says* it is dormant: `clk_sys` selecting a source that was
//! never started is firmware's mistake, and stops nothing here.
//!
//! # The top-level clock gates and the SLEEP state
//!
//! Each clock endpoint has a gate, open while its `WAKE_EN` bit is set —
//! or, in the SLEEP state, its `SLEEP_EN` bit (§6.5.1). The chip is in
//! SLEEP while both processors sleep deeply (§6.5.2): the `sleep0`/`sleep1`
//! inputs, wired to each core's `sleepdeep` output — `SCR.SLEEPDEEP` on a
//! Cortex-M33, `msleep.POWERDOWN` on a Hazard3. `ENABLED0/1` read the gates
//! in force.
//!
//! What a closed gate does is stop the block behind it, and that is done
//! the way a re-rating is: the board names, per block, the object whose
//! clock domain is that block's (`gate-pwm = "pwm"`, `gate-timer0 =
//! "timer0"`, …), and this device asks the clock-control seam to **gate**
//! that domain ([`ClockControl::request_gate`]). The scheduler applies it at
//! the next boundary; a lazily advanced block is then caught up to a count
//! that does not move, and a runnable one is handed no budget. Nothing a
//! running block does consults a gate, so a board that never closes one
//! pays nothing for them. A domain several blocks are named on runs while
//! any of them has its clocks; a domain that is `clk_sys` or `clk_ref`
//! itself is refused, since stopping it would stop the processors.
//!
//! In the DORMANT state every named block stops, whatever the gates say:
//! every clock has.
//!
//! Approximate: a change takes effect at the scheduling boundary after the
//! write or the sleep that caused it rather than on its cycle; the SLEEP
//! state does not wait for the DMA to be idle; the gates of blocks with no
//! domain of their own (the bus fabric, the memories, the SIO's other
//! logic, the DMA) and of the generators' endpoints that only clock a bus
//! interface change nothing; the two SPIs and the two UARTs share a domain
//! each on the board, so each pair stops only together, and the PIO group
//! stops only when all three blocks' gates are closed.
//!
//! # What is not
//!
//! * **A stopped generator.** A generator that is disabled, or whose source
//!   has stopped, leaves its blocks' domains running at the rate they had
//!   (above) unless the chip is DORMANT.
//! * **External clocks.** `GPIN0`/`GPIN1` are the `gpin0`/`gpin1` properties,
//!   in hertz, zero unless a board says otherwise; no pin is involved. The
//!   `gpout` generators compute a rate and drive no pin.
//! * The low-power oscillator is the `lposc` property (32.768 kHz, §8.4);
//!   its trim in POWMAN is not read. The test sources (`OPCG`, `OTP_CLK2FC`,
//!   the DFT PLL tap) are stopped.
//! * `DC50`, `PHASE` and `NUDGE` are storage, and a mux switches without a
//!   glitch whatever the order of writes.
//!
//! Sources: the RP2350 datasheet §8.1; pico-sdk `hardware/regs/clocks.h`,
//! `hardware_clocks/clocks.c` and `pico_runtime_init/runtime_init_clocks.c`
//! (BSD-3-Clause) for the masks, the mux encodings and the sequences firmware
//! runs; `NOTES-bootrom.md` §1.3 for the boot ROM's writes.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::{ClockControl, DomainId, Rational};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clksrc::{ClockSource, IRQ_PIN, IrqOut, STOPPED, SourceListener};
use crate::dev::rp2::xosc::DEFAULT_HZ as DEFAULT_REFERENCE;
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.clocks";

/// The output that is high while `clk_sys` is stopped by a dormant
/// oscillator: what a board holds its processors and stops its tick
/// generators with.
pub const DORMANT_PIN: &str = "dormant";
/// 2: `RESUSSED` follows `INTF`.
const STATE_VERSION: u32 = 2;

/// The low-power oscillator's nominal rate (datasheet §8.4).
pub const DEFAULT_LPOSC_HZ: u64 = 32_768;

// ---------------------------------------------------------------------------
// The generators
// ---------------------------------------------------------------------------

/// One of the clock generators, by its index in the register block — the
/// SDK's `clock_handle_t`.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Clock(pub u16);

impl Clock {
    /// `clk_gpout0`.
    pub const GPOUT0: Clock = Clock(0);
    /// `clk_gpout1`.
    pub const GPOUT1: Clock = Clock(1);
    /// `clk_gpout2`.
    pub const GPOUT2: Clock = Clock(2);
    /// `clk_gpout3`.
    pub const GPOUT3: Clock = Clock(3);
    /// `clk_ref`.
    pub const REF: Clock = Clock(4);
    /// `clk_sys`.
    pub const SYS: Clock = Clock(5);
    /// `clk_peri`.
    pub const PERI: Clock = Clock(6);
    /// `clk_hstx`.
    pub const HSTX: Clock = Clock(7);
    /// `clk_usb`.
    pub const USB: Clock = Clock(8);
    /// `clk_adc`.
    pub const ADC: Clock = Clock(9);

    /// How many generators there are.
    pub const COUNT: usize = 10;

    /// The property a machine file names this generator's `clock` object by.
    #[must_use]
    pub fn property(self) -> Option<&'static str> {
        GENERATORS.get(usize::from(self.0)).map(|g| g.property)
    }
}

const REF: usize = 4;
const SYS: usize = 5;
const PERI: usize = 6;
const HSTX: usize = 7;
const USB: usize = 8;
const ADC: usize = 9;

/// What differs between one generator and the next.
#[derive(Debug)]
struct Generator {
    property: &'static str,
    /// The writable bits of `CTRL`.
    ctrl_mask: u32,
    ctrl_reset: u32,
    /// The implemented bits of `DIV`.
    div_mask: u32,
    /// The bits of `CTRL.SRC`, zero for a generator with no glitchless mux.
    src_mask: u32,
}

const CTRL_ENABLED: u32 = 1 << 28;
const CTRL_ENABLE: u32 = 1 << 11;
const CTRL_KILL: u32 = 1 << 10;
const DIV_RESET: u32 = 1 << 16;

const fn generator(
    property: &'static str,
    ctrl_mask: u32,
    ctrl_reset: u32,
    div_mask: u32,
    src_mask: u32,
) -> Generator {
    Generator {
        property,
        ctrl_mask,
        ctrl_reset,
        div_mask,
        src_mask,
    }
}

/// `clocks.h`'s `*_CTRL_BITS` less `ENABLED`, and `*_DIV_BITS`.
static GENERATORS: [Generator; Clock::COUNT] = [
    generator("clk-gpout0", 0x0013_1de0, 0, 0xffff_ffff, 0),
    generator("clk-gpout1", 0x0013_1de0, 0, 0xffff_ffff, 0),
    generator("clk-gpout2", 0x0013_1de0, 0, 0xffff_ffff, 0),
    generator("clk-gpout3", 0x0013_1de0, 0, 0xffff_ffff, 0),
    generator("clk-ref", 0x0000_0063, 0, 0x00ff_0000, 3),
    // §8.1.1: A3 and later reset to SRC = aux, AUXSRC = ROSC.
    generator("clk-sys", 0x0000_00e1, 0x41, 0xffff_ffff, 1),
    generator("clk-peri", 0x0000_0ce0, 0, 0x0003_0000, 0),
    generator("clk-hstx", 0x0013_0ce0, 0, 0x0003_0000, 0),
    generator("clk-usb", 0x0013_0ce0, 0, 0x000f_0000, 0),
    generator("clk-adc", 0x0013_0ce0, 0, 0x000f_0000, 0),
];

// ---------------------------------------------------------------------------
// The rest of the register map
// ---------------------------------------------------------------------------

/// The first offset past the generators.
const GENERATORS_END: u64 = 12 * Clock::COUNT as u64;

const DFTCLK_XOSC_CTRL: u64 = 0x78;
const DFTCLK_LPOSC_CTRL: u64 = 0x80;
const RESUS_CTRL: u64 = 0x84;
const RESUS_STATUS: u64 = 0x88;
const FC0_REF_KHZ: u64 = 0x8c;
const FC0_MIN_KHZ: u64 = 0x90;
const FC0_MAX_KHZ: u64 = 0x94;
const FC0_DELAY: u64 = 0x98;
const FC0_INTERVAL: u64 = 0x9c;
const FC0_SRC: u64 = 0xa0;
const FC0_STATUS: u64 = 0xa4;
const FC0_RESULT: u64 = 0xa8;
const WAKE_EN0: u64 = 0xac;
const WAKE_EN1: u64 = 0xb0;
const SLEEP_EN0: u64 = 0xb4;
const SLEEP_EN1: u64 = 0xb8;
const ENABLED0: u64 = 0xbc;
const ENABLED1: u64 = 0xc0;
const INTR: u64 = 0xc4;
const INTE: u64 = 0xc8;
const INTF: u64 = 0xcc;
const INTS: u64 = 0xd0;

const DFTCLK_MASK: u32 = 3;
const RESUS_CTRL_MASK: u32 = 0x0001_11ff;
const RESUS_CTRL_RESET: u32 = 0xff;
const RESUS_ENABLE: u32 = 1 << 8;
const RESUS_FRCE: u32 = 1 << 12;
const RESUS_CLEAR: u32 = 1 << 16;
const FC0_REF_KHZ_MASK: u32 = 0x000f_ffff;
const FC0_KHZ_MASK: u32 = 0x01ff_ffff;
const FC0_DELAY_MASK: u32 = 7;
const FC0_INTERVAL_MASK: u32 = 0xf;
const FC0_SRC_MASK: u32 = 0xff;
const FC0_RESULT_MASK: u32 = 0x3fff_ffff;
/// Clock enables: every bit of word 0, all but the top bit of word 1.
const EN_MASK: [u32; 2] = [0xffff_ffff, 0x7fff_ffff];
/// `INTR`/`INTE`/`INTF`/`INTS`: `CLK_SYS_RESUS`.
const INT_MASK: u32 = 1;

// ---------------------------------------------------------------------------
// The top-level clock gates (§6.5.1, §6.5.2)
// ---------------------------------------------------------------------------

/// The inputs that are high while each processor sleeps deeply: wired to
/// the cores' `sleepdeep` outputs.
pub const SLEEP_PINS: [&str; 2] = ["sleep0", "sleep1"];

// `WAKE_EN0`/`SLEEP_EN0` bits (pico-sdk `clocks.h`).
const EN0_SYS_SIO: u32 = 1 << 31;
const EN0_SYS_PWM: u32 = 1 << 25;
const EN0_SYS_PIO2: u32 = 1 << 20;
const EN0_SYS_PIO1: u32 = 1 << 19;
const EN0_SYS_PIO0: u32 = 1 << 18;
const EN0_SYS_I2C1: u32 = 1 << 12;
const EN0_SYS_I2C0: u32 = 1 << 11;
const EN0_SYS_HSTX: u32 = 1 << 10;
const EN0_HSTX: u32 = 1 << 9;
const EN0_SYS_ADC: u32 = 1 << 3;
const EN0_ADC: u32 = 1 << 2;
// `WAKE_EN1`/`SLEEP_EN1` bits.
const EN1_SYS_WATCHDOG: u32 = 1 << 28;
const EN1_USB: u32 = 1 << 27;
const EN1_SYS_USBCTRL: u32 = 1 << 26;
const EN1_SYS_UART1: u32 = 1 << 25;
const EN1_PERI_UART1: u32 = 1 << 24;
const EN1_SYS_UART0: u32 = 1 << 23;
const EN1_PERI_UART0: u32 = 1 << 22;
const EN1_SYS_TIMER1: u32 = 1 << 20;
const EN1_SYS_TIMER0: u32 = 1 << 19;
const EN1_REF_TICKS: u32 = 1 << 17;
const EN1_SYS_SPI1: u32 = 1 << 3;
const EN1_PERI_SPI1: u32 = 1 << 2;
const EN1_SYS_SPI0: u32 = 1 << 1;
const EN1_PERI_SPI0: u32 = 1 << 0;

/// A block whose clocks this device can stop: the property that names it,
/// and the clock-gate bits it needs — every bit of `all`, and at least one
/// of `any` when that is not zero.
#[derive(Debug)]
struct Consumer {
    property: &'static str,
    all: [u32; 2],
    any: [u32; 2],
}

/// The blocks a board can hand this device to stop, each by naming the
/// object on the property: the object's own clock domain is what is gated,
/// so it has to be one that nothing which must keep running is on.
///
/// A timer, the watchdog and the RISC-V platform timer count a tick of
/// `clk_ref` (`CLK_REF_TICKS`) and are clocked by `clk_sys` through their
/// own gate. The PIO blocks are one group on one domain, which runs while
/// any of the three has its clock.
const CONSUMERS: [Consumer; 15] = [
    Consumer {
        property: "gate-timer0",
        all: [0, EN1_REF_TICKS | EN1_SYS_TIMER0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-timer1",
        all: [0, EN1_REF_TICKS | EN1_SYS_TIMER1],
        any: [0, 0],
    },
    Consumer {
        property: "gate-watchdog",
        all: [0, EN1_REF_TICKS | EN1_SYS_WATCHDOG],
        any: [0, 0],
    },
    Consumer {
        property: "gate-riscv",
        all: [EN0_SYS_SIO, EN1_REF_TICKS],
        any: [0, 0],
    },
    Consumer {
        property: "gate-uart0",
        all: [0, EN1_SYS_UART0 | EN1_PERI_UART0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-uart1",
        all: [0, EN1_SYS_UART1 | EN1_PERI_UART1],
        any: [0, 0],
    },
    Consumer {
        property: "gate-spi0",
        all: [0, EN1_SYS_SPI0 | EN1_PERI_SPI0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-spi1",
        all: [0, EN1_SYS_SPI1 | EN1_PERI_SPI1],
        any: [0, 0],
    },
    Consumer {
        property: "gate-i2c0",
        all: [EN0_SYS_I2C0, 0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-i2c1",
        all: [EN0_SYS_I2C1, 0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-pwm",
        all: [EN0_SYS_PWM, 0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-pio",
        all: [0, 0],
        any: [EN0_SYS_PIO0 | EN0_SYS_PIO1 | EN0_SYS_PIO2, 0],
    },
    Consumer {
        property: "gate-adc",
        all: [EN0_SYS_ADC | EN0_ADC, 0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-hstx",
        all: [EN0_SYS_HSTX | EN0_HSTX, 0],
        any: [0, 0],
    },
    Consumer {
        property: "gate-usb",
        all: [0, EN1_SYS_USBCTRL | EN1_USB],
        any: [0, 0],
    },
];

impl Consumer {
    /// Whether the block has its clocks, with `en` the gates in force.
    fn runs(&self, en: [u32; 2]) -> bool {
        (0..2).all(|w| en[w] & self.all[w] == self.all[w])
            && (self.any == [0, 0] || (0..2).any(|w| en[w] & self.any[w] != 0))
    }
}

/// One of the `sleep0`/`sleep1` inputs: a processor's `sleepdeep`.
#[derive(Debug)]
struct SleepPin {
    regs: Weak<Registers>,
    index: usize,
}

impl WireSink for SleepPin {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if let Some(regs) = self.regs.upgrade() {
            // Only a change of the chip's state is news: a core going in and
            // out of deep sleep beside one that is awake — the boot ROM's
            // core 1 woken by every `SEV` core 0 sends — changes nothing.
            let was = regs.sleeping();
            regs.sleep[self.index].store(level.is_high(), Ordering::Relaxed);
            if regs.sleeping() != was {
                regs.regate();
            }
        }
    }
}

const FC0_STATUS_DIED: u32 = 1 << 28;
const FC0_STATUS_FAST: u32 = 1 << 24;
const FC0_STATUS_SLOW: u32 = 1 << 20;
const FC0_STATUS_FAIL: u32 = 1 << 16;
const FC0_STATUS_DONE: u32 = 1 << 4;
const FC0_STATUS_PASS: u32 = 1 << 0;

// ---------------------------------------------------------------------------
// Rates
// ---------------------------------------------------------------------------

/// The rates this block is producing, as a sibling sees them.
///
/// Published as [`ExportId::CLOCK_TREE`]. Wiring and derived state: never
/// serialized, recomputed on every write, reset and snapshot load.
#[derive(Debug)]
pub struct Rates {
    rates: Mutex<[Rational; Clock::COUNT]>,
    generation: AtomicU64,
}

impl Rates {
    fn new() -> Rates {
        Rates {
            rates: Mutex::with_rank(LockRank::LEAF, [STOPPED; Clock::COUNT]),
            generation: AtomicU64::new(0),
        }
    }

    /// The exact rate of `clock` in hertz. Zero while it is stopped.
    #[must_use]
    pub fn hz(&self, clock: Clock) -> Rational {
        self.rates
            .lock()
            .get(usize::from(clock.0))
            .copied()
            .unwrap_or(STOPPED)
    }

    /// How many times any rate has changed since the machine was built.
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }

    /// Publish a recomputed table; whether anything moved.
    fn publish(&self, next: [Rational; Clock::COUNT]) -> bool {
        {
            let mut rates = self.rates.lock();
            if *rates == next {
                return false;
            }
            *rates = next;
        }
        self.generation.fetch_add(1, Ordering::Release);
        true
    }
}

/// What the muxes choose between, in hertz.
#[derive(Debug, Clone, Copy)]
struct Inputs {
    xosc: Rational,
    rosc: Rational,
    pll_sys: Rational,
    pll_usb: Rational,
    lposc: Rational,
    gpin0: Rational,
    gpin1: Rational,
}

/// The fixed frequencies a board gives this block.
#[derive(Debug, Clone, Copy)]
struct Config {
    reference: u64,
    lposc: u64,
    gpin0: u64,
    gpin1: u64,
}

/// The producers, once bound. Wiring.
#[derive(Debug, Default, Clone)]
struct Sources {
    xosc: Option<Arc<ClockSource>>,
    rosc: Option<Arc<ClockSource>>,
    pll_sys: Option<Arc<ClockSource>>,
    pll_usb: Option<Arc<ClockSource>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: [u32; Clock::COUNT],
    div: [u32; Clock::COUNT],
    dftclk: [u32; 3],
    resus_ctrl: u32,
    fc_ref_khz: u32,
    fc_min_khz: u32,
    fc_max_khz: u32,
    fc_delay: u32,
    fc_interval: u32,
    fc_src: u32,
    fc_status: u32,
    fc_result: u32,
    wake_en: [u32; 2],
    sleep_en: [u32; 2],
    inte: u32,
    intf: u32,
    /// `CLK_SYS_RESUS_STATUS.RESUSSED`, and `INTR`: clk_sys is being held
    /// on clk_ref whatever `CLK_SYS_CTRL` says.
    resussed: bool,
}

impl State {
    fn power_on() -> State {
        let mut ctrl = [0; Clock::COUNT];
        for (word, generator) in ctrl.iter_mut().zip(&GENERATORS) {
            *word = generator.ctrl_reset;
        }
        State {
            ctrl,
            div: [DIV_RESET; Clock::COUNT],
            dftclk: [0; 3],
            resus_ctrl: RESUS_CTRL_RESET,
            fc_ref_khz: 0,
            fc_min_khz: 0,
            fc_max_khz: FC0_KHZ_MASK,
            fc_delay: 1,
            fc_interval: 8,
            fc_src: 0,
            fc_status: 0,
            fc_result: 0,
            wake_en: EN_MASK,
            sleep_en: EN_MASK,
            inte: 0,
            intf: 0,
            resussed: false,
        }
    }

    /// `INTR`: the resus.
    fn intr(&self) -> u32 {
        u32::from(self.resussed)
    }

    /// `INTS`: "after masking & forcing".
    fn ints(&self) -> u32 {
        (self.intr() & self.inte) | self.intf
    }

    /// The resuscitation circuit (§8.1.5): with `ENABLE` set and `CLEAR`
    /// not, a clk_sys that has stopped — or `FRCE` — switches clk_sys to
    /// clk_ref and sets `RESUSSED`, which raises the interrupt and holds
    /// until firmware writes `CLEAR`. "There is no way for resus to revive
    /// the chip if clk_ref is also stopped."
    ///
    /// The circuit waits `TIMEOUT` clk_ref cycles without a clk_sys edge
    /// before it acts — about 0.5 µs at pico-sdk's timeout of 6 and a
    /// 12 MHz clk_ref; here it acts at the change that stopped clk_sys.
    fn resuscitate(&mut self, i: &Inputs) {
        if self.resussed
            || self.resus_ctrl & RESUS_ENABLE == 0
            || self.resus_ctrl & RESUS_CLEAR != 0
        {
            return;
        }
        let rates = self.rates(i);
        if rates[REF].is_zero() {
            return;
        }
        if self.resus_ctrl & RESUS_FRCE != 0 || rates[SYS].is_zero() {
            self.resussed = true;
        }
    }

    /// `AUXSRC`, which sits at bit 5 in every generator.
    fn auxsrc(&self, index: usize) -> u32 {
        (self.ctrl[index] & GENERATORS[index].ctrl_mask & 0x1e0) >> 5
    }

    /// Whether the generator's divider is running: always, for the two with
    /// no `ENABLE`.
    fn running(&self, index: usize) -> bool {
        GENERATORS[index].ctrl_mask & CTRL_ENABLE == 0
            || self.ctrl[index] & (CTRL_ENABLE | CTRL_KILL) == CTRL_ENABLE
    }

    /// `source` through generator `index`'s divider.
    fn divided(&self, index: usize, source: Rational) -> Rational {
        if !self.running(index) {
            return STOPPED;
        }
        let mask = GENERATORS[index].div_mask;
        let div = u64::from(self.div[index] & mask);
        // "INT: 0 -> max+1".
        let div = if div >> 16 == 0 {
            div | ((u64::from(mask >> 16) + 1) << 16)
        } else {
            div
        };
        source.checked_scale(1 << 16, div).unwrap_or(STOPPED)
    }

    /// Every generator's rate. `clk_ref` first, then `clk_sys`, then what
    /// can be muxed to either, then the outputs that can be muxed to all.
    fn rates(&self, i: &Inputs) -> [Rational; Clock::COUNT] {
        let mut out = [STOPPED; Clock::COUNT];

        let source = match self.ctrl[REF] & 3 {
            0 => i.rosc,
            1 => match self.auxsrc(REF) {
                0 => i.pll_usb,
                1 => i.gpin0,
                2 => i.gpin1,
                _ => STOPPED,
            },
            2 => i.xosc,
            _ => i.lposc,
        };
        out[REF] = self.divided(REF, source);

        let source = if self.ctrl[SYS] & 1 == 0 || self.resussed {
            out[REF]
        } else {
            match self.auxsrc(SYS) {
                0 => i.pll_sys,
                1 => i.pll_usb,
                2 => i.rosc,
                3 => i.xosc,
                4 => i.gpin0,
                5 => i.gpin1,
                _ => STOPPED,
            }
        };
        out[SYS] = self.divided(SYS, source);

        let source = match self.auxsrc(PERI) {
            0 => out[SYS],
            1 => i.pll_sys,
            2 => i.pll_usb,
            3 => i.rosc,
            4 => i.xosc,
            5 => i.gpin0,
            6 => i.gpin1,
            _ => STOPPED,
        };
        out[PERI] = self.divided(PERI, source);

        let source = match self.auxsrc(HSTX) {
            0 => out[SYS],
            1 => i.pll_sys,
            2 => i.pll_usb,
            3 => i.gpin0,
            4 => i.gpin1,
            _ => STOPPED,
        };
        out[HSTX] = self.divided(HSTX, source);

        for index in [USB, ADC] {
            let source = match self.auxsrc(index) {
                0 => i.pll_usb,
                1 => i.pll_sys,
                2 => i.rosc,
                3 => i.xosc,
                4 => i.gpin0,
                5 => i.gpin1,
                _ => STOPPED,
            };
            out[index] = self.divided(index, source);
        }

        for index in 0..4 {
            let source = match self.auxsrc(index) {
                0x0 => i.pll_sys,
                0x1 => i.gpin0,
                0x2 => i.gpin1,
                0x3 => i.pll_usb,
                0x5 => i.rosc,
                0x6 => i.xosc,
                0x7 => i.lposc,
                0x8 => out[SYS],
                0x9 => out[USB],
                0xa => out[ADC],
                0xb => out[REF],
                0xc => out[PERI],
                0xd => out[HSTX],
                _ => STOPPED,
            };
            out[index] = self.divided(index, source);
        }
        out
    }

    /// What `FC0_SRC` selects.
    fn fc_source(&self, i: &Inputs, rates: &[Rational; Clock::COUNT]) -> Rational {
        match self.fc_src {
            0x01 => i.pll_sys,
            0x02 => i.pll_usb,
            0x03 | 0x04 => i.rosc,
            0x05 => i.xosc,
            0x06 => i.gpin0,
            0x07 => i.gpin1,
            0x08 => rates[REF],
            0x09 => rates[SYS],
            0x0a => rates[PERI],
            0x0b => rates[USB],
            0x0c => rates[ADC],
            0x0d => rates[HSTX],
            0x0e => i.lposc,
            _ => STOPPED,
        }
    }

    /// Run the frequency counter to completion and latch what it found.
    fn measure(&mut self, i: &Inputs) {
        let rates = self.rates(i);
        let source = self.fc_source(i, &rates);
        // The counter counts source edges over an interval timed in clk_ref
        // cycles, and scales by what firmware said clk_ref is.
        let measured = source
            .checked_div(rates[REF])
            .and_then(|ratio| ratio.checked_scale(u64::from(self.fc_ref_khz) * 32, 1));
        let (result, verdict) = match measured {
            Some(m) if !source.is_zero() => {
                let result = u32::try_from(m.num() / m.den())
                    .unwrap_or(u32::MAX)
                    .min(FC0_RESULT_MASK);
                let khz = result >> 5;
                let verdict = if khz < self.fc_min_khz {
                    FC0_STATUS_SLOW | FC0_STATUS_FAIL
                } else if khz > self.fc_max_khz {
                    FC0_STATUS_FAST | FC0_STATUS_FAIL
                } else {
                    FC0_STATUS_PASS
                };
                (result, verdict)
            }
            _ => (0, FC0_STATUS_DIED | FC0_STATUS_FAIL),
        };
        self.fc_result = result;
        self.fc_status = FC0_STATUS_DONE | verdict;
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
    config: Config,
    rates: Arc<Rates>,
    irq: IrqOut,
    /// The `dormant` output: `clk_sys` has stopped because the oscillator
    /// behind it is in the DORMANT state.
    dormant: Mutex<Option<WireSource>>,
    /// The producers' names, as the machine file gave them: `xosc`, `rosc`,
    /// `pll-sys`, `pll-usb`.
    source_names: [Option<String>; 4],
    sources: Mutex<Sources>,
    /// Which object the machine file named for each driven generator.
    named: Vec<(Clock, String)>,
    /// The domains those names resolved to, filled in at bind.
    domains: Mutex<Vec<(Clock, DomainId)>>,
    /// The clock-control seam, or `None` for an instance nobody registered.
    control: Mutex<Option<Arc<ClockControl>>>,
    /// Which consumer ([`CONSUMERS`] index) the machine file named, and as
    /// what.
    gate_names: Vec<(usize, String)>,
    /// The domains those names resolved to, filled in at bind.
    gate_domains: Mutex<Vec<(usize, DomainId)>>,
    /// What each gated domain was last asked to be: `true` stopped.
    gates_asked: Mutex<Vec<(DomainId, bool)>>,
    /// The `sleep0`/`sleep1` levels, and whether each has a wire.
    sleep: [AtomicBool; 2],
    sleep_wired: [AtomicBool; 2],
    /// The sinks handed out for them; a net holds its sinks weakly.
    sleep_pins: Mutex<Vec<Arc<SleepPin>>>,
    /// Whether the chip is DORMANT: what `dormant` was last driven to.
    dormant_now: AtomicBool,
}

impl Registers {
    /// Whether the chip is in the SLEEP state (§6.5.2): every processor
    /// with a wire asleep deeply. A board that wired neither input never is.
    fn sleeping(&self) -> bool {
        let wired = |n: usize| self.sleep_wired[n].load(Ordering::Relaxed);
        (wired(0) || wired(1))
            && (0..2).all(|n| !wired(n) || self.sleep[n].load(Ordering::Relaxed))
    }

    /// The clock gates in force: `SLEEP_EN` in the SLEEP state, `WAKE_EN`
    /// otherwise — which is what `ENABLED0/1` reads.
    fn enabled(&self, state: &State) -> [u32; 2] {
        if self.sleeping() {
            state.sleep_en
        } else {
            state.wake_en
        }
    }

    /// Stop or start each named block's clock domain to match the gates and
    /// the generators. No lock held on entry; leaf locks only.
    fn regate(&self) {
        let en = self.enabled(&self.state.lock());
        self.apply_gates(en);
    }

    /// A change is asked of the clock-control seam, which applies it at the
    /// next scheduling boundary — as a re-rating is, and so with nothing for
    /// a running block to consult on its own hot path.
    fn apply_gates(&self, en: [u32; 2]) {
        // DORMANT: every clock has stopped, whatever the gates say.
        let dormant = self.dormant_now.load(Ordering::Relaxed);
        let control = self.control.lock().clone();
        let Some(control) = control else { return };
        let domains = self.gate_domains.lock().clone();
        if domains.is_empty() {
            return;
        }
        // A domain runs while any block named on it has its clocks.
        let mut wanted: Vec<(DomainId, bool)> = Vec::with_capacity(domains.len());
        for (consumer, domain) in domains {
            let runs = !dormant && CONSUMERS[consumer].runs(en);
            match wanted.iter_mut().find(|(d, _)| *d == domain) {
                Some(slot) => slot.1 &= !runs,
                None => wanted.push((domain, !runs)),
            }
        }
        let changed: Vec<(DomainId, bool)> = {
            let mut asked = self.gates_asked.lock();
            wanted
                .into_iter()
                .filter(|&(domain, gated)| {
                    match asked.iter_mut().find(|(d, _)| *d == domain) {
                        Some(slot) if slot.1 == gated => false,
                        Some(slot) => {
                            slot.1 = gated;
                            true
                        }
                        // Every domain starts out running.
                        None => {
                            asked.push((domain, gated));
                            gated
                        }
                    }
                })
                .collect()
        };
        for (domain, gated) in changed {
            control.request_gate(domain, gated);
        }
    }

    /// What the producers are putting out now. Takes leaf locks only, one
    /// at a time.
    fn inputs(&self) -> Inputs {
        let sources = self.sources.lock().clone();
        let rate = |source: &Option<Arc<ClockSource>>| {
            source.as_ref().map_or(STOPPED, |source| source.rate())
        };
        let xosc = rate(&sources.xosc);
        // A PLL publishes a multiple of its reference, which is the crystal.
        let pll = |source: &Option<Arc<ClockSource>>| {
            rate(source).checked_mul(xosc).unwrap_or(STOPPED)
        };
        Inputs {
            xosc,
            rosc: rate(&sources.rosc),
            pll_sys: pll(&sources.pll_sys),
            pll_usb: pll(&sources.pll_usb),
            lposc: Rational::integer(self.config.lposc),
            gpin0: Rational::integer(self.config.gpin0),
            gpin1: Rational::integer(self.config.gpin1),
        }
    }

    /// Recompute the tree, publish it, re-rate the domains and drive `irq`.
    /// No lock held on entry; none held across an outward call.
    fn refresh(&self) {
        let inputs = self.inputs();
        let state = {
            let mut state = self.state.lock();
            state.resuscitate(&inputs);
            *state
        };
        self.irq.drive(state.ints() != 0);
        let rates = state.rates(&inputs);
        if self.rates.publish(rates) {
            self.drive_domains(&rates);
        }
        // The DORMANT state (§6.5.3): an oscillator was put to sleep and
        // took the processors' clock with it. Not merely "clk_sys reads
        // stopped" — firmware that selects a source it has not started gets
        // a glitchless mux that waits, not a chip that stops — so the
        // oscillator has to say that it is dormant.
        let asleep = {
            let sources = self.sources.lock();
            [&sources.xosc, &sources.rosc]
                .into_iter()
                .flatten()
                .any(|source| source.dormant())
        };
        let stopped = asleep && rates[usize::from(Clock::SYS.0)].is_zero();
        let out = self.dormant.lock().clone();
        if let Some(out) = out {
            out.set(crate::core::wire::Level::from_bool(stopped));
        }
        self.dormant_now.store(stopped, Ordering::Relaxed);
        self.apply_gates(self.enabled(&state));
    }

    /// Ask the scheduler to run each named generator's domain at its rate.
    ///
    /// Every domain is rated against the crystal — the machine file declares
    /// each `clock` object as `xtal * a / b` — so the request is `rate /
    /// reference`. A stopped generator asks for nothing and its domain keeps
    /// the rate it had: stopping a domain is gating, which this seam does
    /// not do.
    fn drive_domains(&self, rates: &[Rational; Clock::COUNT]) {
        let control = self.control.lock().clone();
        let Some(control) = control else { return };
        let reference = Rational::integer(self.config.reference);
        let domains = self.domains.lock().clone();
        for (clock, domain) in domains {
            let hz = rates[usize::from(clock.0)];
            if let Some(ratio) = hz.checked_div(reference) {
                // A zero ratio is ignored by the seam.
                control.request_ratio(domain, ratio);
            }
        }
    }
}

impl SourceListener for Registers {
    fn source_changed(&self) {
        self.refresh();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let state = *self.state.lock();
        if offset < GENERATORS_END {
            let index = (offset / 12) as usize;
            let generator = &GENERATORS[index];
            return Ok(match offset % 12 {
                0 => {
                    let enabled = generator.ctrl_mask & CTRL_ENABLE != 0 && state.running(index);
                    state.ctrl[index] | if enabled { CTRL_ENABLED } else { 0 }
                }
                4 => state.div[index],
                _ => 1 << (state.ctrl[index] & generator.src_mask),
            });
        }
        Ok(match offset {
            DFTCLK_XOSC_CTRL..=DFTCLK_LPOSC_CTRL => {
                state.dftclk[((offset - DFTCLK_XOSC_CTRL) / 4) as usize]
            }
            RESUS_CTRL => state.resus_ctrl,
            FC0_REF_KHZ => state.fc_ref_khz,
            FC0_MIN_KHZ => state.fc_min_khz,
            FC0_MAX_KHZ => state.fc_max_khz,
            FC0_DELAY => state.fc_delay,
            FC0_INTERVAL => state.fc_interval,
            FC0_SRC => state.fc_src,
            FC0_STATUS => state.fc_status,
            FC0_RESULT => state.fc_result,
            WAKE_EN0 => state.wake_en[0],
            WAKE_EN1 => state.wake_en[1],
            ENABLED0 => self.enabled(&state)[0],
            ENABLED1 => self.enabled(&state)[1],
            SLEEP_EN0 => state.sleep_en[0],
            SLEEP_EN1 => state.sleep_en[1],
            RESUS_STATUS => u32::from(state.resussed),
            INTR => state.intr(),
            INTE => state.inte,
            INTF => state.intf,
            INTS => state.ints(),
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        // Before the state lock: the frequency counter needs them, and they
        // are other devices' leaf locks.
        let inputs = (offset == FC0_SRC).then(|| self.inputs());
        {
            let mut state = self.state.lock();
            let state = &mut *state;
            let rw = |word: &mut u32, mask: u32| *word = op.apply(*word, wdata) & mask;
            if offset < GENERATORS_END {
                let index = (offset / 12) as usize;
                let generator = &GENERATORS[index];
                match offset % 12 {
                    0 => rw(&mut state.ctrl[index], generator.ctrl_mask),
                    4 => rw(&mut state.div[index], generator.div_mask),
                    _ => {}
                }
            } else {
                match offset {
                    DFTCLK_XOSC_CTRL..=DFTCLK_LPOSC_CTRL => rw(
                        &mut state.dftclk[((offset - DFTCLK_XOSC_CTRL) / 4) as usize],
                        DFTCLK_MASK,
                    ),
                    RESUS_CTRL => {
                        rw(&mut state.resus_ctrl, RESUS_CTRL_MASK);
                        // "Send ctrl_clear=1" once the error is corrected.
                        if state.resus_ctrl & RESUS_CLEAR != 0 {
                            state.resussed = false;
                        }
                    }
                    FC0_REF_KHZ => rw(&mut state.fc_ref_khz, FC0_REF_KHZ_MASK),
                    FC0_MIN_KHZ => rw(&mut state.fc_min_khz, FC0_KHZ_MASK),
                    FC0_MAX_KHZ => rw(&mut state.fc_max_khz, FC0_KHZ_MASK),
                    FC0_DELAY => rw(&mut state.fc_delay, FC0_DELAY_MASK),
                    FC0_INTERVAL => rw(&mut state.fc_interval, FC0_INTERVAL_MASK),
                    FC0_SRC => {
                        rw(&mut state.fc_src, FC0_SRC_MASK);
                        // "Writing to this register initiates the frequency
                        // count", and here it finishes it too.
                        if let Some(inputs) = &inputs {
                            state.measure(inputs);
                        }
                    }
                    WAKE_EN0 => rw(&mut state.wake_en[0], EN_MASK[0]),
                    WAKE_EN1 => rw(&mut state.wake_en[1], EN_MASK[1]),
                    SLEEP_EN0 => rw(&mut state.sleep_en[0], EN_MASK[0]),
                    SLEEP_EN1 => rw(&mut state.sleep_en[1], EN_MASK[1]),
                    INTE => rw(&mut state.inte, INT_MASK),
                    INTF => rw(&mut state.intf, INT_MASK),
                    _ => {}
                }
            }
        }
        self.refresh();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The RP2350 clock generators.
#[derive(Debug)]
pub struct Clocks {
    regs: Arc<Registers>,
    region: RegionRef,
}

/// The properties naming the producers, in `Registers::source_names` order.
const SOURCE_PROPS: [&str; 4] = ["xosc", "rosc", "pll-sys", "pll-usb"];

impl Clocks {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or
    /// is one this class does not know.
    pub fn new(props: &Props) -> Result<Clocks> {
        let mut r = props.reader();
        let config = Config {
            reference: r.or("reference", DEFAULT_REFERENCE)?,
            lposc: r.or("lposc", DEFAULT_LPOSC_HZ)?,
            gpin0: r.or("gpin0", 0u64)?,
            gpin1: r.or("gpin1", 0u64)?,
        };
        if config.reference == 0 {
            return Err(Error::Property(String::from(
                "`reference` is the crystal's rate and cannot be zero",
            )));
        }
        let mut source_names = [None, None, None, None];
        for (name, prop) in source_names.iter_mut().zip(SOURCE_PROPS) {
            *name = r.optional_str(prop)?.map(String::from);
        }
        let mut named = Vec::new();
        for (index, generator) in GENERATORS.iter().enumerate() {
            if let Some(name) = r.optional_str(generator.property)? {
                named.push((Clock(index as u16), String::from(name)));
            }
        }
        let mut gate_names = Vec::new();
        for (index, consumer) in CONSUMERS.iter().enumerate() {
            if let Some(name) = r.optional_str(consumer.property)? {
                gate_names.push((index, String::from(name)));
            }
        }
        r.finish()?;
        Ok(Clocks::build(config, source_names, named, gate_names))
    }

    fn build(
        config: Config,
        source_names: [Option<String>; 4],
        named: Vec<(Clock, String)>,
        gate_names: Vec<(usize, String)>,
    ) -> Clocks {
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            config,
            rates: Arc::new(Rates::new()),
            irq: IrqOut::new(),
            dormant: Mutex::with_rank(LockRank::WIRE, None),
            source_names,
            sources: Mutex::with_rank(LockRank::LEAF, Sources::default()),
            named,
            domains: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            control: Mutex::with_rank(LockRank::LEAF, None),
            gate_names,
            gate_domains: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            gates_asked: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            sleep: [AtomicBool::new(false), AtomicBool::new(false)],
            sleep_wired: [AtomicBool::new(false), AtomicBool::new(false)],
            sleep_pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            dormant_now: AtomicBool::new(false),
        });
        regs.refresh();
        let region = Arc::new(Region::io(
            "clocks",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Clocks { regs, region }
    }

    /// Connect the producers and start listening to them: what `bind` does
    /// with the names the machine file gave, and the route a test takes.
    /// `None` leaves that producer stopped.
    pub fn connect_sources(
        &self,
        xosc: Option<Arc<ClockSource>>,
        rosc: Option<Arc<ClockSource>>,
        pll_sys: Option<Arc<ClockSource>>,
        pll_usb: Option<Arc<ClockSource>>,
    ) {
        let listener = Arc::downgrade(&self.regs) as Weak<dyn SourceListener>;
        for source in [&xosc, &rosc, &pll_sys, &pll_usb].into_iter().flatten() {
            source.listen(Weak::clone(&listener));
        }
        *self.regs.sources.lock() = Sources {
            xosc,
            rosc,
            pll_sys,
            pll_usb,
        };
        self.regs.refresh();
    }

    /// The same handle [`ExportId::CLOCK_TREE`] publishes.
    #[must_use]
    pub fn rates(&self) -> Arc<Rates> {
        Arc::clone(&self.regs.rates)
    }
}

impl Default for Clocks {
    fn default() -> Clocks {
        Clocks::build(
            Config {
                reference: DEFAULT_REFERENCE,
                lposc: DEFAULT_LPOSC_HZ,
                gpin0: 0,
                gpin1: 0,
            },
            [None, None, None, None],
            Vec::new(),
            Vec::new(),
        )
    }
}

impl Strobed for Registers {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, _which: u32) {
        *self.state.lock() = State::power_on();
        self.refresh();
    }
}

impl Device for Clocks {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::power_on();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        let words = state.ctrl.iter().chain(&state.div).chain(&state.dftclk);
        for word in words {
            w.write_u32(*word)?;
        }
        for word in [
            state.resus_ctrl,
            state.fc_ref_khz,
            state.fc_min_khz,
            state.fc_max_khz,
            state.fc_delay,
            state.fc_interval,
            state.fc_src,
            state.fc_status,
            state.fc_result,
            state.wake_en[0],
            state.wake_en[1],
            state.sleep_en[0],
            state.sleep_en[1],
            state.inte,
            state.intf,
            u32::from(state.resussed),
        ] {
            w.write_u32(word)?;
        }
        Ok(())
        // The rates are derived; the producers, the domains and `irq` are
        // wiring.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::power_on();
        for (word, generator) in state.ctrl.iter_mut().zip(&GENERATORS) {
            *word = r.read_u32()? & generator.ctrl_mask;
        }
        for (word, generator) in state.div.iter_mut().zip(&GENERATORS) {
            *word = r.read_u32()? & generator.div_mask;
        }
        for word in &mut state.dftclk {
            *word = r.read_u32()? & DFTCLK_MASK;
        }
        state.resus_ctrl = r.read_u32()? & RESUS_CTRL_MASK;
        state.fc_ref_khz = r.read_u32()? & FC0_REF_KHZ_MASK;
        state.fc_min_khz = r.read_u32()? & FC0_KHZ_MASK;
        state.fc_max_khz = r.read_u32()? & FC0_KHZ_MASK;
        state.fc_delay = r.read_u32()? & FC0_DELAY_MASK;
        state.fc_interval = r.read_u32()? & FC0_INTERVAL_MASK;
        state.fc_src = r.read_u32()? & FC0_SRC_MASK;
        state.fc_status = r.read_u32()?;
        state.fc_result = r.read_u32()? & FC0_RESULT_MASK;
        state.wake_en = [r.read_u32()? & EN_MASK[0], r.read_u32()? & EN_MASK[1]];
        state.sleep_en = [r.read_u32()? & EN_MASK[0], r.read_u32()? & EN_MASK[1]];
        state.inte = r.read_u32()? & INT_MASK;
        state.intf = r.read_u32()? & INT_MASK;
        state.resussed = r.read_u32()? & 1 != 0;
        *self.regs.state.lock() = state;
        self.regs.refresh();
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        if let Some(index) = SLEEP_PINS.iter().position(|p| *p == port) {
            let pin = Arc::new(SleepPin {
                regs: Arc::downgrade(&self.regs),
                index,
            });
            self.regs.sleep_wired[index].store(true, Ordering::Relaxed);
            self.regs.sleep_pins.lock().push(Arc::clone(&pin));
            return Some(crate::core::device::SinkPin {
                sink: pin,
                line: 0,
            });
        }
        (port == RESTART_PIN).then(|| self.regs.strobes.sink(&self.regs, 0, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::CLOCK_TREE)
            .then(|| Export::Opaque(Arc::clone(&self.regs.rates) as Arc<_>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == DORMANT_PIN {
            *self.regs.dormant.lock() = Some(source);
        } else {
            self.regs.irq.connect(port, source)?;
        }
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | DORMANT_PIN) {
            self.regs.refresh();
        }
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        *self.regs.control.lock() = Some(control);
        // The tree was computed before this arrived, so the first request is
        // made from here: the part powers on with everything on the ROSC,
        // whatever ratios the machine file declared.
        let rates = *self.regs.rates.rates.lock();
        self.regs.drive_domains(&rates);
    }
}

impl Instance for Clocks {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        let mut resolved = Vec::with_capacity(self.regs.named.len());
        for (clock, name) in &self.regs.named {
            let peer = ctx.peer(name)?;
            let domain = peer.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: format!(
                    "`{}` names `{name}`, which has no clock domain of its own; declare it as \
                     `object {name} \"clock\" {{ clock = <the crystal> * a / b }}`",
                    GENERATORS[usize::from(clock.0)].property
                ),
            })?;
            resolved.push((*clock, domain));
        }
        // `clk_sys` and `clk_ref` carry what must never stop with a block:
        // the processors, the bus, the tick generators.
        let generator_domains: Vec<DomainId> = resolved
            .iter()
            .filter(|(clock, _)| matches!(usize::from(clock.0), SYS | REF))
            .map(|(_, d)| *d)
            .collect();
        *self.regs.domains.lock() = resolved;
        let mut gates = Vec::with_capacity(self.regs.gate_names.len());
        for (consumer, name) in &self.regs.gate_names {
            let property = CONSUMERS[*consumer].property;
            let domain = ctx.peer(name)?.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: format!("`{property}` names `{name}`, which has no clock domain"),
            })?;
            // Stopping a generator's own domain would stop everything on
            // it, the processors included.
            if generator_domains.contains(&domain) {
                return Err(Error::Config {
                    at: String::from(ctx.path()),
                    message: format!(
                        "`{property}` names `{name}`, which is on clk_sys or clk_ref itself; \
                         give it a clock object of its own below the generator, so that \
                         stopping it stops nothing else"
                    ),
                });
            }
            gates.push((*consumer, domain));
        }
        *self.regs.gate_domains.lock() = gates;

        let mut sources = [None, None, None, None];
        for (source, name) in sources.iter_mut().zip(&self.regs.source_names) {
            if let Some(name) = name {
                *source = Some(ctx.export_as::<ClockSource>(name, ExportId::CLOCK_TREE)?);
            }
        }
        let [xosc, rosc, pll_sys, pll_usb] = sources;
        self.connect_sources(xosc, rosc, pll_sys, pll_usb);
        Ok(())
    }
}

/// The `rp.clocks` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 clock generators: muxes, dividers and SELECTED, the frequency counter, \
              and exact rates that re-rate the machine's clock domains",
    properties: &[
        PropertySpec {
            name: "xosc",
            kind: ValueKind::Str,
            required: false,
            summary: "the rp.xosc object; without it the crystal and both PLLs read as stopped",
        },
        PropertySpec {
            name: "rosc",
            kind: ValueKind::Str,
            required: false,
            summary: "the rp.rosc object",
        },
        PropertySpec {
            name: "pll-sys",
            kind: ValueKind::Str,
            required: false,
            summary: "the rp.pll object that is PLL_SYS",
        },
        PropertySpec {
            name: "pll-usb",
            kind: ValueKind::Str,
            required: false,
            summary: "the rp.pll object that is PLL_USB",
        },
        PropertySpec {
            name: "reference",
            kind: ValueKind::Uint,
            required: false,
            summary: "the crystal the named clock objects are declared against, in Hz \
                      (default 12000000)",
        },
        PropertySpec {
            name: "lposc",
            kind: ValueKind::Uint,
            required: false,
            summary: "the low-power oscillator, in Hz (default 32768)",
        },
        PropertySpec {
            name: "gpin0",
            kind: ValueKind::Uint,
            required: false,
            summary: "the external clock on GPIN0, in Hz (default 0: none)",
        },
        PropertySpec {
            name: "gpin1",
            kind: ValueKind::Uint,
            required: false,
            summary: "the external clock on GPIN1, in Hz (default 0: none)",
        },
        PropertySpec {
            name: "clk-ref",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_ref; like every output it must be declared \
                      directly against the crystal, and this block re-rates it",
        },
        PropertySpec {
            name: "clk-sys",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_sys",
        },
        PropertySpec {
            name: "clk-peri",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_peri",
        },
        PropertySpec {
            name: "clk-hstx",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_hstx",
        },
        PropertySpec {
            name: "clk-usb",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_usb",
        },
        PropertySpec {
            name: "clk-adc",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_adc",
        },
        PropertySpec {
            name: "clk-gpout0",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_gpout0",
        },
        PropertySpec {
            name: "clk-gpout1",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_gpout1",
        },
        PropertySpec {
            name: "clk-gpout2",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_gpout2",
        },
        PropertySpec {
            name: "clk-gpout3",
            kind: ValueKind::Str,
            required: false,
            summary: "the clock object that is clk_gpout3",
        },
        PropertySpec {
            name: "gate-timer0",
            kind: ValueKind::Str,
            required: false,
            summary: "the object on TIMER0's tick (CLK_REF_TICKS, CLK_SYS_TIMER0): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-timer1",
            kind: ValueKind::Str,
            required: false,
            summary: "the object on TIMER1's tick (CLK_REF_TICKS, CLK_SYS_TIMER1): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-watchdog",
            kind: ValueKind::Str,
            required: false,
            summary: "the object on the watchdog's tick (CLK_REF_TICKS, CLK_SYS_WATCHDOG): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-riscv",
            kind: ValueKind::Str,
            required: false,
            summary: "the object on the RISC-V platform timer's tick (CLK_REF_TICKS, CLK_SYS_SIO): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-uart0",
            kind: ValueKind::Str,
            required: false,
            summary: "UART0 (CLK_SYS_UART0, CLK_PERI_UART0): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-uart1",
            kind: ValueKind::Str,
            required: false,
            summary: "UART1 (CLK_SYS_UART1, CLK_PERI_UART1): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-spi0",
            kind: ValueKind::Str,
            required: false,
            summary: "SPI0 (CLK_SYS_SPI0, CLK_PERI_SPI0): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-spi1",
            kind: ValueKind::Str,
            required: false,
            summary: "SPI1 (CLK_SYS_SPI1, CLK_PERI_SPI1): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-i2c0",
            kind: ValueKind::Str,
            required: false,
            summary: "I2C0 (CLK_SYS_I2C0): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-i2c1",
            kind: ValueKind::Str,
            required: false,
            summary: "I2C1 (CLK_SYS_I2C1): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-pwm",
            kind: ValueKind::Str,
            required: false,
            summary: "the PWM (CLK_SYS_PWM): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-pio",
            kind: ValueKind::Str,
            required: false,
            summary: "the PIO group (CLK_SYS_PIO0/1/2: any of the three): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-adc",
            kind: ValueKind::Str,
            required: false,
            summary: "the ADC (CLK_SYS_ADC, CLK_ADC): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-hstx",
            kind: ValueKind::Str,
            required: false,
            summary: "the HSTX (CLK_SYS_HSTX, CLK_HSTX): stopped while its clocks are",
        },
        PropertySpec {
            name: "gate-usb",
            kind: ValueKind::Str,
            required: false,
            summary: "the USB controller (CLK_SYS_USBCTRL, CLK_USB): stopped while its clocks are",
        },
    ],
    construct: |props| Ok(Box::new(Clocks::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Clocks::new(props)?)))
}

/// What the validator should know about `rp.clocks`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
        .prop(PropSchema::new("reference", ValueKind::Uint))
        .prop(PropSchema::new("lposc", ValueKind::Uint))
        .prop(PropSchema::new("gpin0", ValueKind::Uint))
        .prop(PropSchema::new("gpin1", ValueKind::Uint))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(DORMANT_PIN, PortDir::Out);
    for prop in SOURCE_PROPS {
        schema = schema.prop(PropSchema::new(prop, ValueKind::Str));
    }
    for generator in &GENERATORS {
        schema = schema.prop(PropSchema::new(generator.property, ValueKind::Str));
    }
    for consumer in &CONSUMERS {
        schema = schema.prop(PropSchema::new(consumer.property, ValueKind::Str));
    }
    for pin in SLEEP_PINS {
        schema = schema.port(pin, PortDir::In);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::clock::ClockForest;
    use crate::core::props::Value;
    use crate::dev::rp2::clksrc::testing::watch_irq;
    use crate::dev::rp2::pll::Pll;
    use crate::dev::rp2::pll::tests::sdk_pll_init;
    use crate::dev::rp2::rosc::Rosc;
    use crate::dev::rp2::rosc::tests::boot_rom_speed_up;
    use crate::dev::rp2::xosc::Xosc;
    use crate::dev::rp2::xosc::tests::{boot_rom_xosc_enable, sdk_xosc_init};

    const MHZ: u64 = 1_000_000;

    fn ctrl(clock: Clock) -> u64 {
        u64::from(clock.0) * 12
    }
    fn div(clock: Clock) -> u64 {
        ctrl(clock) + 4
    }
    fn selected(clock: Clock) -> u64 {
        ctrl(clock) + 8
    }

    fn read(dev: &Clocks, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Clocks, offset: u64, value: u32, op: AliasOp) {
        dev.regs
            .write_reg(offset, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    /// The SDK's `hw_write_masked`: an XOR-alias write of the difference.
    fn write_masked(dev: &Clocks, offset: u64, values: u32, mask: u32) {
        let old = read(dev, offset);
        write(dev, offset, (old ^ values) & mask, AliasOp::Xor);
    }

    fn hz(dev: &Clocks, clock: Clock) -> Rational {
        dev.rates().hz(clock)
    }

    /// The whole clock subsystem of an RP2350 on a 12 MHz crystal.
    struct Board {
        xosc: Xosc,
        rosc: Rosc,
        pll_sys: Pll,
        pll_usb: Pll,
        clocks: Clocks,
        control: Arc<ClockControl>,
        /// The domain of each generator, in generator order.
        domains: Vec<DomainId>,
    }

    fn board() -> Board {
        let mut props = Props::new();
        for generator in &GENERATORS {
            props.insert(generator.property, Value::from("x"));
        }
        let clocks = Clocks::new(&props).expect("every output named");
        assert_eq!(clocks.regs.named.len(), Clock::COUNT);
        let (xosc, rosc) = (Xosc::default(), Rosc::default());
        let (pll_sys, pll_usb) = (Pll::default(), Pll::default());
        clocks.connect_sources(
            Some(xosc.source()),
            Some(rosc.source()),
            Some(pll_sys.source()),
            Some(pll_usb.source()),
        );
        // What `bind` fills in on a real board: a domain per named output,
        // each declared against the crystal.
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(12 * MHZ))
            .expect("a crystal");
        let domains: Vec<DomainId> = GENERATORS
            .iter()
            .map(|g| forest.add_domain(g.property, xtal, 1, 1).expect("a domain"))
            .collect();
        *clocks.regs.domains.lock() = domains
            .iter()
            .enumerate()
            .map(|(index, domain)| (Clock(index as u16), *domain))
            .collect();
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&clocks, Arc::clone(&control));
        Board {
            xosc,
            rosc,
            pll_sys,
            pll_usb,
            clocks,
            control,
            domains,
        }
    }

    impl Board {
        /// The ratio last asked for `clock`'s domain in the pending batch.
        fn asked(&self, clock: Clock) -> Option<Rational> {
            let domain = self.domains[usize::from(clock.0)];
            self.control
                .take()
                .iter()
                .find(|request| request.domain == domain)
                .map(|request| request.ratio())
        }
    }

    /// pico-sdk's `clock_configure_undivided`, register for register, with
    /// every wait loop's condition asserted. `hardware_clocks/clocks.c`.
    fn sdk_clock_configure_undivided(dev: &Clocks, clock: Clock, src: u32, auxsrc: u32) {
        let new_div = 1 << 16;
        if new_div > read(dev, div(clock)) {
            write(dev, div(clock), new_div, AliasOp::Write);
        }
        let glitchless = clock == Clock::SYS || clock == Clock::REF;
        if glitchless && src == 1 {
            write(dev, ctrl(clock), 3, AliasOp::Clear);
            assert_ne!(read(dev, selected(clock)) & 1, 0, "away from aux");
        } else {
            write(dev, ctrl(clock), CTRL_ENABLE, AliasOp::Clear);
        }
        write_masked(dev, ctrl(clock), auxsrc << 5, 0xe0);
        if glitchless {
            write_masked(dev, ctrl(clock), src, 3);
            assert_ne!(
                read(dev, selected(clock)) & (1 << src),
                0,
                "`clock_configure` spins on SELECTED"
            );
        }
        write(dev, ctrl(clock), CTRL_ENABLE, AliasOp::Set);
        write(dev, div(clock), new_div, AliasOp::Write);
    }

    #[test]
    fn power_on_runs_everything_from_the_ring_oscillator() {
        let b = board();
        assert_eq!(read(&b.clocks, ctrl(Clock::SYS)), 0x41);
        assert_eq!(read(&b.clocks, selected(Clock::SYS)), 2);
        assert_eq!(read(&b.clocks, selected(Clock::REF)), 1);
        assert_eq!(read(&b.clocks, selected(Clock::PERI)), 1);
        assert_eq!(read(&b.clocks, div(Clock::USB)), 0x1_0000);
        assert_eq!(read(&b.clocks, WAKE_EN1), 0x7fff_ffff);
        assert_eq!(read(&b.clocks, ENABLED0), 0xffff_ffff);
        assert_eq!(read(&b.clocks, RESUS_CTRL), 0xff);
        assert_eq!(read(&b.clocks, FC0_MAX_KHZ), 0x01ff_ffff);
        assert_eq!(hz(&b.clocks, Clock::REF), Rational::integer(11 * MHZ));
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(11 * MHZ));
        // Not enabled, so stopped — and nothing is asked of its domain.
        assert!(hz(&b.clocks, Clock::PERI).is_zero());
        let batch = b.control.take();
        assert_eq!(batch.len(), 2, "clk_ref and clk_sys, at attach");
        for request in batch {
            assert_eq!(request.ratio(), Rational::new(11, 12).unwrap());
        }
    }

    /// `dormant` is the DORMANT state and nothing less: the oscillator
    /// behind `clk_sys` asleep. Another oscillator asleep, or a source that
    /// was never started, stops no processor.
    #[test]
    fn dormant_is_high_only_while_a_sleeping_oscillator_has_taken_clk_sys() {
        use crate::core::device::Device;
        use crate::core::wire::{Level, WireId};
        use crate::dev::rp2::tickin::probe::watch;
        use crate::dev::rp2::xosc::WAKE_PIN;

        const XOSC_DORMANT: u64 = 0x08;
        const COMA: u32 = 0x636f_6d61;
        let b = board();
        let c = &b.clocks;
        let (_wire, dormant) = watch(c, DORMANT_PIN);
        let coma = |dev: &dyn Device| {
            let region = dev.region("").expect("registers");
            let crate::core::space::RegionKind::Io(ops) = region.kind() else {
                unreachable!("a register block");
            };
            ops.write(XOSC_DORMANT, &COMA.to_le_bytes(), MemAttrs::DEFAULT)
                .expect("a word write");
        };
        sdk_xosc_init(&b.xosc);

        assert!(!dormant.is_high(), "a crystal starting up beside the ROSC");

        // The crystal asleep under a chip running from the ring oscillator:
        // nothing stops.
        coma(&b.xosc);
        assert!(b.xosc.source().dormant());
        assert!(!dormant.is_high());
        let id = WireId::new(9);
        let wake = Device::sink(&b.xosc, WAKE_PIN, &[id]).expect("wake");
        wake.sink.set_level(id, wake.line, Level::High);
        wake.sink.set_level(id, wake.line, Level::Low);
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert_eq!(b.xosc.source().rate(), Rational::integer(12 * MHZ));

        // pico_sleep's arrangement: clk_ref on the crystal, clk_sys on
        // clk_ref. Now the crystal going dormant is the chip going dormant.
        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(c, Clock::SYS, 0, 0);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(12 * MHZ));
        assert!(!dormant.is_high());
        coma(&b.xosc);
        assert!(hz(c, Clock::SYS).is_zero());
        assert!(dormant.is_high());

        // Awake, but not until the crystal is stable again.
        wake.sink.set_level(id, wake.line, Level::High);
        assert!(dormant.is_high(), "restarting, not running");
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert!(!dormant.is_high());
        assert_eq!(hz(c, Clock::SYS), Rational::integer(12 * MHZ));
    }

    /// The gates (§6.5.1, §6.5.2): `ENABLED` reads `WAKE_EN` while either
    /// processor is awake and `SLEEP_EN` while both sleep deeply, and a
    /// named block's domain is asked to stop exactly while a gate it needs
    /// is closed — or the chip is DORMANT, whatever the gates say.
    #[test]
    fn the_gates_follow_sleep_and_stop_what_they_close() {
        use crate::core::device::Device;
        use crate::core::wire::{Level, WireId};
        use crate::dev::rp2::xosc::WAKE_PIN;

        let b = board();
        let c = &b.clocks;
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(12 * MHZ))
            .expect("a crystal");
        let timer = forest.add_domain("tick", xtal, 1, 12).expect("a tick");
        let pwm = forest.add_domain("pwm", xtal, 1, 1).expect("a pwm");
        let index = |name: &str| CONSUMERS.iter().position(|k| k.property == name).unwrap();
        *c.regs.gate_domains.lock() = vec![(index("gate-timer0"), timer), (index("gate-pwm"), pwm)];
        let pins: Vec<_> = (0..2u32)
            .map(|n| {
                let id = WireId::new(20 + u64::from(n));
                (id, Device::sink(c, SLEEP_PINS[n as usize], &[id]).expect("a sleep input"))
            })
            .collect();
        let sleep = |n: usize, high: bool| {
            let (id, pin) = &pins[n];
            pin.sink.set_level(*id, pin.line, Level::from_bool(high));
        };
        let gates = || b.control.take_gates();
        assert!(gates().is_empty(), "everything starts running");

        // pico-extras' sleep_goto_sleep_until: only POWMAN while asleep.
        write(c, SLEEP_EN0, 1 << 23, AliasOp::Write);
        write(c, SLEEP_EN1, 0, AliasOp::Write);
        assert!(gates().is_empty(), "nobody is asleep");
        assert_eq!(read(c, ENABLED1), EN_MASK[1]);
        sleep(1, true);
        assert!(gates().is_empty(), "one processor is not the chip");
        sleep(0, true);
        assert_eq!(read(c, ENABLED0), 1 << 23);
        assert_eq!(read(c, ENABLED1), 0);
        assert_eq!(gates(), vec![(timer, true), (pwm, true)]);
        sleep(0, false);
        assert_eq!(read(c, ENABLED1), EN_MASK[1]);
        assert_eq!(gates(), vec![(timer, false), (pwm, false)]);

        // sleep_goto_sleep_for: the timer and its tick stay on.
        write(c, SLEEP_EN1, EN1_REF_TICKS | EN1_SYS_TIMER0, AliasOp::Write);
        sleep(0, true);
        assert_eq!(gates(), vec![(pwm, true)]);
        sleep(0, false);
        assert_eq!(gates(), vec![(pwm, false)]);

        // A gate closed while awake stops its block awake.
        write(c, WAKE_EN0, EN0_SYS_PWM, AliasOp::Clear);
        assert_eq!(gates(), vec![(pwm, true)]);
        write(c, WAKE_EN0, EN0_SYS_PWM, AliasOp::Set);
        assert_eq!(gates(), vec![(pwm, false)]);

        // DORMANT stops everything, the timer included, and waking starts
        // it all again.
        const XOSC_DORMANT: u64 = 0x08;
        sdk_xosc_init(&b.xosc);
        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(c, Clock::SYS, 0, 0);
        let _ = gates();
        let region = b.xosc.region("").expect("registers");
        let crate::core::space::RegionKind::Io(ops) = region.kind() else {
            unreachable!("a register block");
        };
        ops.write(XOSC_DORMANT, &0x636f_6d61u32.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
        assert_eq!(gates(), vec![(timer, true), (pwm, true)]);
        let id = WireId::new(9);
        let wake = Device::sink(&b.xosc, WAKE_PIN, &[id]).expect("wake");
        wake.sink.set_level(id, wake.line, Level::High);
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert_eq!(gates(), vec![(timer, false), (pwm, false)]);
    }

    /// The A4 boot ROM's clock writes, then pico-sdk 2.2.0's
    /// `runtime_init_clocks` on a Pico 2, in order, asserting every wait
    /// loop's exit condition and the tree at each stage.
    #[test]
    fn the_boot_rom_and_the_sdk_bring_the_tree_to_150_mhz() {
        let b = board();
        let c = &b.clocks;
        let _ = b.control.take();

        // --- Boot ROM, NOTES-bootrom §1.3 steps 2 and 2b -------------------
        write(c, WAKE_EN0, 0xffff_ffff, AliasOp::Write);
        write(c, WAKE_EN1, 0xffff_ffff, AliasOp::Write);
        write(c, div(Clock::REF), 0x5404_0000, AliasOp::Write);
        assert_eq!(read(c, div(Clock::REF)), 0x0004_0000);
        boot_rom_speed_up(&b.rosc);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(44 * MHZ));
        assert_eq!(hz(c, Clock::REF), Rational::integer(11 * MHZ));
        assert_eq!(b.asked(Clock::SYS), Some(Rational::new(11, 3).unwrap()));

        // --- runtime_init_clocks -------------------------------------------
        write(c, RESUS_CTRL, 0, AliasOp::Write);
        sdk_xosc_init(&b.xosc);

        write(c, ctrl(Clock::SYS), 1, AliasOp::Clear);
        assert_eq!(read(c, selected(Clock::SYS)), 1, "spins until == 1");
        assert_eq!(hz(c, Clock::SYS), Rational::integer(11 * MHZ));
        write(c, ctrl(Clock::REF), 3, AliasOp::Clear);
        assert_eq!(read(c, selected(Clock::REF)), 1, "spins until == 1");

        // PLL_SYS: 12 MHz × 125 / 5 / 2. PLL_USB: 12 MHz × 100 / 5 / 5.
        sdk_pll_init(&b.pll_sys, 1, 125, 5, 2);
        sdk_pll_init(&b.pll_usb, 1, 100, 5, 5);

        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        assert_eq!(read(c, selected(Clock::REF)), 4);
        assert_eq!(hz(c, Clock::REF), Rational::integer(12 * MHZ));

        sdk_clock_configure_undivided(c, Clock::SYS, 1, 0);
        assert_eq!(read(c, selected(Clock::SYS)), 2);
        sdk_clock_configure_undivided(c, Clock::USB, 0, 0);
        sdk_clock_configure_undivided(c, Clock::ADC, 0, 0);
        sdk_clock_configure_undivided(c, Clock::PERI, 0, 0);
        sdk_clock_configure_undivided(c, Clock::HSTX, 0, 0);

        for (clock, mhz) in [
            (Clock::REF, 12),
            (Clock::SYS, 150),
            (Clock::PERI, 150),
            (Clock::HSTX, 150),
            (Clock::USB, 48),
            (Clock::ADC, 48),
        ] {
            assert_eq!(hz(c, clock), Rational::integer(mhz * MHZ), "{clock:?}");
            // ENABLED follows ENABLE on the generators that have one.
            let has_enable = clock != Clock::REF && clock != Clock::SYS;
            assert_eq!(
                read(c, ctrl(clock)) & CTRL_ENABLED != 0,
                has_enable,
                "{clock:?}"
            );
        }
        // What the scheduler is left asked for: exact ratios of 12 MHz.
        let batch = b.control.take();
        let asked = |clock: Clock| {
            let domain = b.domains[usize::from(clock.0)];
            batch
                .iter()
                .find(|request| request.domain == domain)
                .map(|request| request.ratio())
        };
        assert_eq!(asked(Clock::REF), Some(Rational::ONE));
        assert_eq!(asked(Clock::SYS), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::PERI), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::HSTX), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::USB), Some(Rational::integer(4)));
        assert_eq!(asked(Clock::ADC), Some(Rational::integer(4)));
        assert_eq!(asked(Clock::GPOUT0), None, "never enabled");

        // --- frequency_count_khz(clk_sys) ----------------------------------
        assert_eq!(read(c, FC0_STATUS) & 0x100, 0, "spins while RUNNING");
        write(c, FC0_REF_KHZ, 12_000, AliasOp::Write);
        write(c, FC0_INTERVAL, 10, AliasOp::Write);
        write(c, FC0_MIN_KHZ, 0, AliasOp::Write);
        write(c, FC0_MAX_KHZ, 0xffff_ffff, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        assert_ne!(read(c, FC0_STATUS) & FC0_STATUS_DONE, 0, "spins on DONE");
        assert_eq!(read(c, FC0_RESULT) >> 5, 150_000);
        assert_eq!(read(c, FC0_STATUS), FC0_STATUS_DONE | FC0_STATUS_PASS);
    }

    #[test]
    fn the_boot_rom_usb_path_runs_from_pll_usb() {
        // NOTES-bootrom §8: XOSC on, PLL_USB at 48 MHz, clk_sys and clk_ref
        // muxed to it with no SELECTED polling, CLK_REF_DIV = 2.
        let b = board();
        let c = &b.clocks;
        boot_rom_xosc_enable(&b.xosc);
        sdk_pll_init(&b.pll_usb, 1, 100, 5, 5);
        write(c, ctrl(Clock::SYS), (1 << 5) | 1, AliasOp::Write);
        write(c, ctrl(Clock::REF), 1, AliasOp::Write);
        write(c, div(Clock::REF), 2 << 16, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE, AliasOp::Write);
        write(c, ctrl(Clock::USB), CTRL_ENABLE, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(48 * MHZ));
        assert_eq!(hz(c, Clock::REF), Rational::integer(24 * MHZ));
        assert_eq!(hz(c, Clock::PERI), Rational::integer(48 * MHZ));
        assert_eq!(hz(c, Clock::USB), Rational::integer(48 * MHZ));
        // Stopping the crystal stops the PLL it feeds.
        Device::reset(&b.xosc, ResetKind::Cold);
        assert!(hz(c, Clock::SYS).is_zero());
    }

    #[test]
    fn dividers_are_exact_and_zero_means_the_maximum_plus_one() {
        let b = board();
        let c = &b.clocks;
        // clk_sys = ROSC 11 MHz / 2.5, exactly.
        write(c, div(Clock::SYS), (2 << 16) | 0x8000, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(4_400_000));
        // A divisor with no finite decimal is still exact: 11 MHz / 3.
        write(c, div(Clock::SYS), 3 << 16, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::new(11 * MHZ, 3).unwrap());
        // INT = 0: 65536 for a 16-bit field, 256 for clk_ref, 4 for
        // clk_peri, 16 for clk_usb. The reserved fraction bits do not exist.
        write(c, div(Clock::SYS), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::new(11 * MHZ, 65536).unwrap());
        write(c, div(Clock::REF), 0x0000_ffff, AliasOp::Write);
        assert_eq!(read(c, div(Clock::REF)), 0);
        assert_eq!(hz(c, Clock::REF), Rational::new(11 * MHZ, 256).unwrap());
        write(c, div(Clock::SYS), 1 << 16, AliasOp::Write);
        write(c, ctrl(Clock::SYS), 0x41, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE, AliasOp::Write);
        write(c, div(Clock::PERI), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::PERI), Rational::integer(11 * MHZ / 4));
        write(c, ctrl(Clock::USB), CTRL_ENABLE | (2 << 5), AliasOp::Write);
        write(c, div(Clock::USB), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::USB), Rational::integer(11 * MHZ / 16));
        // KILL stops it, and ENABLED says so.
        write(c, ctrl(Clock::USB), CTRL_KILL, AliasOp::Set);
        assert!(hz(c, Clock::USB).is_zero());
        assert_eq!(read(c, ctrl(Clock::USB)) & CTRL_ENABLED, 0);
        // A gpout of a generator: clk_gpout0 = clk_sys / 1.
        write(c, ctrl(Clock::GPOUT0), CTRL_ENABLE | (8 << 5), AliasOp::Write);
        assert_eq!(hz(c, Clock::GPOUT0), Rational::integer(11 * MHZ));
    }

    #[test]
    fn the_frequency_counter_reports_against_the_stated_reference() {
        let b = board();
        let c = &b.clocks;
        assert_eq!(read(c, FC0_STATUS), 0);
        // clk_ref is 11 MHz; say so, and measure the ROSC: 11000 kHz.
        write(c, FC0_REF_KHZ, 11_000, AliasOp::Write);
        write(c, FC0_SRC, 0x03, AliasOp::Write);
        assert_eq!(read(c, FC0_RESULT), 11_000 << 5);
        // The low-power oscillator, 32.768 kHz: 32 and 24/32, truncated.
        write(c, FC0_SRC, 0x0e, AliasOp::Write);
        assert_eq!(read(c, FC0_RESULT), (32 << 5) | 24);
        // Outside the window.
        write(c, FC0_MIN_KHZ, 100, AliasOp::Write);
        write(c, FC0_SRC, 0x0e, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_SLOW | FC0_STATUS_FAIL
        );
        write(c, FC0_MIN_KHZ, 0, AliasOp::Write);
        write(c, FC0_MAX_KHZ, 100, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_FAST | FC0_STATUS_FAIL
        );
        // A stopped source: the crystal has not been started.
        write(c, FC0_SRC, 0x05, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_DIED | FC0_STATUS_FAIL
        );
        assert_eq!(read(c, FC0_RESULT), 0);
    }

    #[test]
    fn intf_raises_the_irq_and_resus_needs_a_running_clk_ref() {
        let clocks = Clocks::default();
        let (_wire, probe) = watch_irq(&clocks);
        // `clocks_enable_resus`.
        write(&clocks, INTE, 1, AliasOp::Write);
        write(&clocks, RESUS_CTRL, (1 << 8) | 6, AliasOp::Write);
        assert_eq!(read(&clocks, RESUS_CTRL), 0x106);
        assert_eq!(read(&clocks, RESUS_STATUS), 0);
        assert!(!probe.is_high());
        write(&clocks, INTF, 1, AliasOp::Set);
        assert_eq!(read(&clocks, INTS), 1);
        assert_eq!(read(&clocks, INTR), 0);
        assert!(probe.is_high());
        write(&clocks, INTF, 1, AliasOp::Clear);
        assert!(!probe.is_high());
    }

    /// hello_resus.c from pico-examples: `clocks_enable_resus`, then
    /// `pll_deinit(pll_sys)` under a running clk_sys, then the SDK's
    /// handler putting clk_sys on clk_ref and clearing the resus.
    #[test]
    fn a_clk_sys_whose_pll_stops_is_resuscitated_onto_clk_ref() {
        let b = board();
        let (_wire, probe) = watch_irq(&b.clocks);
        sdk_xosc_init(&b.xosc);
        sdk_pll_init(&b.pll_sys, 1, 125, 5, 2);
        sdk_clock_configure_undivided(&b.clocks, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(&b.clocks, Clock::SYS, 1, 0);
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(150 * MHZ));
        write(&b.clocks, INTE, 1, AliasOp::Write);
        write(&b.clocks, RESUS_CTRL, RESUS_ENABLE | 6, AliasOp::Write);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0);
        assert!(!probe.is_high());
        // pll_deinit: PWR = all powered down.
        crate::dev::rp2::pll::tests::write(&b.pll_sys, 0x04, 0x2d, AliasOp::Write);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 1);
        assert_eq!((read(&b.clocks, INTR), read(&b.clocks, INTS)), (1, 1));
        assert!(probe.is_high());
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(12 * MHZ), "on clk_ref");
        assert_eq!(read(&b.clocks, ctrl(Clock::SYS)) & 1, 1, "CTRL is not rewritten");
        // clocks_handle_resus.
        sdk_clock_configure_undivided(&b.clocks, Clock::SYS, 0, 0);
        write(&b.clocks, RESUS_CTRL, RESUS_CLEAR, AliasOp::Set);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0);
        write(&b.clocks, RESUS_CTRL, RESUS_CLEAR, AliasOp::Clear);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0, "clk_sys runs, so it stays clear");
        assert!(!probe.is_high());
        // FRCE forces one.
        write(&b.clocks, RESUS_CTRL, RESUS_FRCE, AliasOp::Set);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 1);
        // A snapshot carries it.
        let restored = Clocks::default();
        crate::dev::rp2::round_trip(&b.clocks, &restored);
        assert_eq!(read(&restored, RESUS_STATUS), 1);
    }

    #[test]
    fn a_block_with_no_producers_is_stopped_and_still_answers() {
        let clocks = Clocks::default();
        assert!(hz(&clocks, Clock::SYS).is_zero());
        write(&clocks, ctrl(Clock::REF), 2, AliasOp::Write);
        assert_eq!(read(&clocks, selected(Clock::REF)), 4);
        assert_eq!(read(&clocks, 0x100), 0);
        write(&clocks, 0x100, 0xffff_ffff, AliasOp::Write);
        assert_eq!(Clock::SYS.property(), Some("clk-sys"));
        assert_eq!(Clock(10).property(), None);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let b = board();
        let c = &b.clocks;
        write(c, div(Clock::REF), 4 << 16, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE | (3 << 5), AliasOp::Write);
        write(c, div(Clock::GPOUT2), 0x0003_8000, AliasOp::Write);
        write(c, DFTCLK_XOSC_CTRL + 4, 2, AliasOp::Write);
        write(c, RESUS_CTRL, 0x110, AliasOp::Write);
        write(c, FC0_REF_KHZ, 2_750, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        write(c, WAKE_EN0, 0x1234_5678, AliasOp::Write);
        write(c, SLEEP_EN1, 0x0bad_cafe, AliasOp::Write);
        write(c, INTE, 1, AliasOp::Write);
        // The restored block has the same producers, as it would in a
        // machine: they are wiring.
        let restored = Clocks::default();
        restored.connect_sources(Some(b.xosc.source()), Some(b.rosc.source()), None, None);
        crate::dev::rp2::round_trip(c, &restored);
        let before = *c.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on());
        assert_eq!(read(&restored, FC0_RESULT), 11_000 << 5);
        for index in 0..Clock::COUNT as u16 {
            assert_eq!(hz(&restored, Clock(index)), hz(c, Clock(index)));
        }
        assert_eq!(hz(&restored, Clock::PERI), Rational::integer(11 * MHZ));
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let b = board();
        write(&b.clocks, ctrl(Clock::SYS), 0, AliasOp::Write);
        write(&b.clocks, div(Clock::SYS), 7 << 16, AliasOp::Write);
        Device::reset(&b.clocks, ResetKind::Cold);
        assert_eq!(*b.clocks.regs.state.lock(), State::power_on());
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(11 * MHZ));
    }
}
