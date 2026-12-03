//! The RP2350 power manager and always-on timer (`POWMAN`, datasheet §6.4
//! and §12.10).
//!
//! The block on the always-on supply: the core regulator and brown-out
//! settings, the power-state sequencer, the record of why the chip last
//! reset, and a 64-bit millisecond timer with an alarm.
//!
//! # The password
//!
//! Every register up to and including `DBGCONFIG` (`0xac`) is protected: a
//! write lands only if bits 31:16 of the write data are `0x5afe`, and the
//! register holds at most 16 bits. A write without the password changes
//! nothing and sets `BADPASSWD`. `SCRATCH0`…`7`, `BOOT0`…`3`, `INTR`, `INTE`
//! and `INTF` are unprotected and take all 32 bits.
//!
//! The atomic aliases compose with this in the obvious way and it matters
//! that they do: **the password travels in the write data whatever the
//! alias, and only bits 15:0 are the operand.** The boot ROM clears
//! `PWRUP0.ENABLE` by writing `0x5afe0040` to `PWRUP0 + 0x3000`, and the
//! SDK's `powman_set_bits`/`powman_clear_bits` are `hw_set_bits`/
//! `hw_clear_bits` of `0x5afe0000 | bits`.
//!
//! # What is behaviour
//!
//! | | |
//! | --- | --- |
//! | `BADPASSWD` | set by a protected write without the password; write-one-to-clear (with the password) |
//! | `CHIP_RESET` | which chip-level reset was the last: `HAD_POR` after power-on, one of the four `HAD_WATCHDOG_RESET_*` after a watchdog event `WDSEL` made one (below). `RESCUE_FLAG` always reads 0, so the boot ROM never parks in its rescue halt. `DOUBLE_TAP` is storage |
//! | `WDSEL` | what a watchdog event does at chip level, see "Resets" |
//! | `STATE` | see below |
//! | `TIMER`, `SET_TIME_*`, `READ_TIME_*`, `ALARM_TIME_*` | the always-on timer, see below |
//! | `BOOTDIS` | `NOW` is write-one-to-clear, `NEXT` can be set but not cleared |
//! | `VREG_CTRL.UNLOCK` | sticky once set |
//! | `VREG_STS` | reads `VOUT_OK`: the regulator is in regulation and has started |
//! | `INTR`/`INTE`/`INTF`/`INTS` | `INTR.TIMER` follows `TIMER.ALARM`. `irq_timer` is `INTS.TIMER`; `irq_pow` is the other three; `STATE_REQ_IGNORED` and `PWRUP_WHILE_WAITING` follow the `STATE` flags of those names |
//! | `PWRUP0`…`3` | the GPIO power-up sources, see "Powering the switched core down"; `STATUS` is the edge latch (write-one-to-clear), `RAW_STATUS` the selected pin while enabled |
//! | `CURRENT_PWRUP_REQ`, `LAST_SWCORE_PWRUP` | the requests standing now, and which ended the last power-down: one bit each, `PWRUPn` at bit `n + 1` and the alarm at bit 6 |
//!
//! Everything else — `VREG*`, `BOD*`, `LPOSC`, `SEQ_CFG`,
//! `POW_FASTDIV`, `POW_DELAY`, `EXT_CTRL0/1`, `EXT_TIME_REF`, the
//! `*_FREQ_KHZ_*` pairs, `DBG_PWRCFG`, `DBGCONFIG`, `SCRATCH*`,
//! `BOOT*` — is **storage** with the datasheet's masks and reset values.
//! Read-only status inside them reads as a chip that is powered and idle:
//! `VREG.UPDATE_IN_PROGRESS` 0 (so `vreg_set_voltage`'s wait ends),
//! `SEQ_CFG.USING_FAST_POWCK` 1.
//!
//! # `STATE`: the power sequencer
//!
//! `CURRENT` and `REQ` are four bits, one per domain (SWCORE, XIP, SRAM0,
//! SRAM1), and **1 means powered down**. Everything is on: `CURRENT` reads 0
//! here. (The register table's reset value of `0xf` is the state before the
//! power-up sequence that precedes the first instruction; the SDK's
//! `powman_get_power_state` reads `~STATE & 0xf` as the set of powered
//! domains.)
//!
//! A write of `REQ`:
//!
//! * a request that mixes power-ups and power-downs, or leaves SWCORE on
//!   with XIP off, sets `BAD_SW_REQ` and performs only its power-ups, as the
//!   datasheet says;
//! * with a GPIO power-up request standing, nothing happens but
//!   `REQ_IGNORED` (§6.2.3.1) — what pico-sdk's `powman_set_power_state`
//!   reports as `PICO_ERROR_PRECONDITION_NOT_MET`;
//! * a valid request that keeps SWCORE on **completes inside the write**:
//!   `CURRENT` becomes `REQ` and `CHANGING` is never seen set. An SRAM
//!   domain switched off loses its contents (below);
//! * a valid request to power SWCORE down sets `WAITING`, which on hardware
//!   lasts until the processors halt, and is then carried out — see below.
//!
//! ## Powering the switched core down
//!
//! On a board that wires `swcore-off` (to its processors' `hold`), a
//! waiting power-down happens on this device's next tick, up to a
//! millisecond after the request: pico-sdk's `powman_set_power_state`
//! returns and its caller reaches the `wfi` it is told to follow with.
//! (The model does not look at whether the processors are asleep; firmware
//! that asks for the core to be switched off and then works on for more
//! than a millisecond is cut off where it stands.) Then:
//!
//! 1. `isolate` is pulsed — every pad's `ISO` bit is set, so each pin keeps
//!    the level it was driving (§9.7) — and `swcore-off` goes high, which
//!    stops the processors. `CURRENT` reads the requested state.
//! 2. Nothing runs but the always-on timer.
//! 3. When the alarm fires with `TIMER.PWRUP_ON_ALARM` set, or an enabled
//!    GPIO source sees its level or its edge, the core comes back:
//!    `swcore-off` falls, `chip-reset` restarts everything under the
//!    power-on state machine, and the processors boot from the ROM with
//!    `CHIP_RESET.HAD_SWCORE_PD`, `LAST_SWCORE_PWRUP` naming the source,
//!    `STATE` back at P0.0, and `SCRATCH`/`BOOT` — and the time — intact.
//!    The ROM then takes the `BOOT0`…`3` vector if firmware left one.
//!
//! Without the wire (a board whose processors have no `hold`) `WAITING`
//! stays set and nothing is powered down, as before.
//!
//! **The GPIO sources** read the pins of the banks `bank0` and `qspi` name
//! (sources 0–47, then QSPI SS, SD0–SD3, SCLK), as each bank's input after
//! the pad's input enable. An enabled edge source latches its edge in
//! `STATUS` whenever it sees one; a level source asks for as long as its
//! pin is at its level. A request that stands when the power-down would be
//! carried out halts it (`PWRUP_WHILE_WAITING`, `REQ_IGNORED`, and their
//! `INTR` bits); one that arrives while the core is down powers it up on
//! the next tick of this block. The alarm is the datasheet's exception: one
//! that fires during the sequence powers the core up once it is down.
//!
//! **Memory is lost with its domain** (§6.2.1, §6.5.5). SRAM0 (`0x20000000`
//! – `0x2003ffff`), SRAM1 (the rest, SRAM8/9 included) and the XIP domain
//! (boot RAM, and the XIP cache through `xip-lost`) switched off — with the
//! core or, for the two SRAMs, with it running — come back holding what the
//! datasheet calls "completely undefined": here every word is the low half
//! of its address times `0x9e3779b97f4a7c15`, the same on every run and
//! never the zeros a cold model starts with. A domain left on keeps every
//! byte. The memories are written through the space `space =` names, with
//! debug attributes; without one they keep their contents.
//!
//! `CHANGING` therefore always reads 0, which is what the boot ROM polls for
//! before and after it writes `STATE = 0x5afe0000`.
//!
//! # The always-on timer
//!
//! A 64-bit count of milliseconds, loaded from `SET_TIME_*` when
//! `TIMER.RUN` goes from 0 to 1, cleared by the `TIMER.CLEAR` strobe, read
//! through `READ_TIME_UPPER`/`LOWER`. While `ALARM_ENAB` is set and the time
//! is at or past `ALARM_TIME_*`, `TIMER.ALARM` is set; it is
//! write-one-to-clear, which through the CLR alias is the SDK's
//! `powman_clear_alarm`.
//!
//! **One tick of this device's clock domain is one millisecond.** The
//! hardware divides LPOSC or XOSC by the `*_FREQ_KHZ_*` value firmware
//! programmed, which is a 1 kHz tick by construction, so the machine file
//! gives the domain that rate directly and the frequency registers are
//! storage:
//!
//! ```text
//! object powman "rp.powman" { clock = xosc / 12000 }
//! map mem 0x40100000 size 0x4000 = powman
//! wire powman.irq_pow   -> nvic.irq44
//! wire powman.irq_timer -> nvic.irq45
//! ```
//!
//! `USE_LPOSC`, `USE_XOSC` and `USE_GPIO_1KHZ` are self-clearing strobes
//! that pick which `USING_*` flag reads set while the timer runs; the count
//! rate does not change. LPOSC is the source out of power-on. The device is
//! lazily advanced and an enabled alarm in the future is its next event.
//!
//! `READ_TIME_UPPER`/`LOWER` return the count **where the reading processor
//! stands** ([`LazyHandle::reader_tick`]) rather than where the block was
//! last caught up to, as [`rp.timer`](super::timer) does and for its reason.
//! With a tick as long as the default scheduling round the two are the same
//! millisecond; on a longer round they are not. Writes land where the block
//! stands: a `RUN` or `CLEAR` is placed to within a round, which is to
//! within a tick.
//!
//! # Resets
//!
//! This block is on the always-on supply. Only a power-on
//! ([`ResetKind::Cold`]) resets it; a warm reset — a watchdog reboot through
//! the PSM, `SYSRESETREQ` — and a [`ResetKind::Wake`] leave every register,
//! and the running timer, as they were. That is the datasheet's per-source
//! table under `CHIP_RESET` ("timer no, powman no") and is why `SCRATCH*` and
//! `BOOT*` here outlive what the watchdog's scratch registers do not.
//!
//! ## The watchdog's chip-level resets
//!
//! The block is also where a watchdog event becomes a *chip-level* reset
//! (§7.3). The `watchdog` input is pulsed by [`rp.psm`](super::psm) when the
//! watchdog fired with `PSM.WDSEL` selecting `CLOCKS` or an earlier stage —
//! "powman ignores watchdog resets that do not select at least the CLOCKS
//! stage" (`WDSEL`'s description) — and the deepest reset `WDSEL` selects is
//! the one that happens:
//!
//! | `WDSEL` bit | `CHIP_RESET` reads | POWMAN | `isolate` | `chip-reset` |
//! | --- | --- | --- | --- | --- |
//! | `RESET_POWMAN_ASYNC` (0) | `HAD_WATCHDOG_RESET_POWMAN_ASYNC` | defaults, timer cleared | pulsed | pulsed |
//! | `RESET_POWMAN` (4) | `HAD_WATCHDOG_RESET_POWMAN` | defaults, timer cleared | pulsed | pulsed |
//! | `RESET_SWCORE` (8) | `HAD_WATCHDOG_RESET_SWCORE` | untouched | pulsed | pulsed |
//! | `RESET_RSM` (12) | `HAD_WATCHDOG_RESET_RSM` | untouched | — | pulsed |
//! | none | unchanged | untouched | — | — |
//!
//! `chip-reset` goes to the power-on state machine, which restarts every
//! stage and clears its own registers, and to the watchdog, which loses its
//! scratch registers and its `REASON` (§7.3.1). `isolate` is the switched
//! core's isolation signal, which sets every pad's `ISO` bit (§9.7; the
//! pads' `isolate` input). `SCRATCH0`…`7`, `BOOT0`…`3` and `DOUBLE_TAP`
//! survive all four: §7.3.1's table marks them reset only by a power-on, a
//! brown-out or the `RUN` pin. `CHIP_RESET` holds one `HAD_*` flag, the last
//! reset's — the field descriptions all begin "Last reset was".
//!
//! ```text
//! wire psm.chip-watchdog -> powman.watchdog
//! wire powman.chip-reset -> psm.chip-reset
//! wire powman.chip-reset -> watchdog.chip-reset
//! wire powman.isolate    -> pads_bank0.isolate
//! ```
//!
//! The datasheet calls the first row a hard reset of POWMAN and the second
//! a soft one without saying what differs; they are the same here.
//!
//! # Not modelled
//!
//! * The `BOOTDIS.NEXT` → `NOW` transfer on power-up; the debugger's power-up
//!   request (`CSYSPWRUPREQ`, `DBG_PWRCFG`); `EXT_CTRL0/1`'s power-aware
//!   GPIOs; `SEQ_CFG.HW_PWRUP_SRAM*`, so a power-up always returns to P0.0.
//! * The DORMANT state is the oscillators' ([`rp.xosc`](super::xosc)); this
//!   block's part in it is the `alarm` output, pulsed when `TIMER.ALARM`
//!   asserts, which wakes them. The timer keeps counting whichever tick
//!   source firmware selected, though one on XOSC would stop with it.
//! * Chip-level reset sources other than power-on and the watchdog: the
//!   `RUN` pin, a brown-out, the glitch detector and the debugger's resets
//!   never happen, so their `HAD_*` flags never set.
//! * The regulator and brown-out detector: `INTR.VREG_OUTPUT_LOW` never
//!   sets.
//! * GPIO time references: `USE_GPIO_1KHZ` keeps counting the device's own
//!   domain, and `USE_GPIO_1HZ` only sets its `USING` flag.
//! * `TIMER.NONSEC_WRITE` and the Secure-only rule for the rest: there is no
//!   security attribution on the access.
//! * The "only write while `RUN` = 0" rules are not enforced.
//! * An alarm compares for as long as it is enabled, whether or not the
//!   timer runs; the datasheet does not say whether `RUN` gates the compare.
//!
//! Sources: the RP2350 datasheet §6.4 and §12.10; pico-sdk
//! `hardware/regs/powman.h` and `hardware_powman/powman.c` (BSD-3-Clause);
//! pico-bootrom-rp2350 (BSD-3-Clause) for the ROM's boot-path accesses. No
//! emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AddressSpace, MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::pins::{PIN_BANK, PinBank, PinClient};
use crate::dev::rp2::resetin::{self, Strobed, Strobes};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.powman";
/// 2: the GPIO power-up latches, the two `STATE` flags, the memory owed a
/// scramble.
const STATE_VERSION: u32 = 2;

/// The power-management interrupt output (NVIC 44 on an RP2350).
pub const IRQ_POW_PIN: &str = "irq_pow";
/// The always-on timer's interrupt output (NVIC 45).
pub const IRQ_TIMER_PIN: &str = "irq_timer";
/// The output pulsed for a chip-level reset: the power-on state machine and
/// the watchdog take it.
pub const CHIP_RESET_PIN: &str = "chip-reset";
/// The output pulsed when the switched core is reset or powered down: the
/// isolation signal the pads' `ISO` bits are set by (datasheet §9.7).
pub const ISOLATE_PIN: &str = "isolate";
/// The input the power-on state machine pulses when the watchdog fired and
/// selected `CLOCKS` or an earlier stage.
pub const WATCHDOG_PIN: &str = "watchdog";

/// The output pulsed when the always-on timer's alarm fires: what wakes a
/// dormant oscillator (datasheet §6.5.3.1).
pub const ALARM_PIN: &str = "alarm";
/// The output that is high while the switched core is powered down: what a
/// board holds its processors with.
pub const SWCORE_OFF_PIN: &str = "swcore-off";
/// The output pulsed when the XIP power domain is switched off: the XIP
/// cache's tags and data are gone (`rp.qmi`'s `power-lost`).
pub const XIP_LOST_PIN: &str = "xip-lost";

const STROBE_WATCHDOG: u32 = 0;

/// What bits 31:16 of a protected write must be.
const PASSWORD: u32 = 0x5afe;
/// The last protected register, `DBGCONFIG`.
const LAST_PROTECTED: u64 = 0xac;

const BADPASSWD: u64 = 0x00;
const VREG_CTRL: u64 = 0x04;
const VREG_STS: u64 = 0x08;
const CHIP_RESET: u64 = 0x2c;
const WDSEL: u64 = 0x30;
const SEQ_CFG: u64 = 0x34;
const STATE: u64 = 0x38;
const SET_TIME_63TO48: u64 = 0x60;
const READ_TIME_UPPER: u64 = 0x70;
const READ_TIME_LOWER: u64 = 0x74;
const ALARM_TIME_63TO48: u64 = 0x78;
const TIMER: u64 = 0x88;
const BOOTDIS: u64 = 0xa8;
const SCRATCH0: u64 = 0xb0;
const BOOT3: u64 = 0xdc;
const INTR: u64 = 0xe0;
const INTE: u64 = 0xe4;
const INTF: u64 = 0xe8;
const INTS: u64 = 0xec;

/// How many bytes of registers there are, through `INTS`.
const REGISTER_BYTES: u64 = 0xf0;
const WORDS: usize = (REGISTER_BYTES / 4) as usize;

/// The registers that are plain storage: offset, writable bits, reset value.
/// `powman.h`'s `_BITS` less the read-only and write-one-to-clear fields.
const STORAGE: &[(u64, u32, u32)] = &[
    (VREG_CTRL, 0xb170, 0x8050),
    (0x0c, 0x01f2, 0x00b0), // VREG
    (0x10, 0x01f6, 0x00b4), // VREG_LP_ENTRY
    (0x14, 0x01f6, 0x00b0), // VREG_LP_EXIT
    (0x18, 0x1000, 0x0000), // BOD_CTRL
    (0x1c, 0x01f1, 0x00b1), // BOD
    (0x20, 0x01f1, 0x00b0), // BOD_LP_ENTRY
    (0x24, 0x01f1, 0x00b1), // BOD_LP_EXIT
    (0x28, 0x03f3, 0x0203), // LPOSC
    (0x30, 0x1111, 0x0000), // WDSEL
    (SEQ_CFG, 0x11f3, 0x11f0),
    (0x3c, 0x07ff, 0x0040), // POW_FASTDIV
    (0x40, 0xffff, 0x2011), // POW_DELAY
    (0x44, 0x713f, 0x003f), // EXT_CTRL0
    (0x48, 0x713f, 0x003f), // EXT_CTRL1
    (0x4c, 0x0013, 0x0000), // EXT_TIME_REF
    (0x50, 0x003f, 0x0020), // LPOSC_FREQ_KHZ_INT
    (0x54, 0xffff, 0xc49c), // LPOSC_FREQ_KHZ_FRAC
    (0x58, 0xffff, 0x2ee0), // XOSC_FREQ_KHZ_INT
    (0x5c, 0xffff, 0x0000), // XOSC_FREQ_KHZ_FRAC
    (0x60, 0xffff, 0x0000), // SET_TIME_63TO48
    (0x64, 0xffff, 0x0000),
    (0x68, 0xffff, 0x0000),
    (0x6c, 0xffff, 0x0000), // SET_TIME_15TO0
    (0x78, 0xffff, 0x0000), // ALARM_TIME_63TO48
    (0x7c, 0xffff, 0x0000),
    (0x80, 0xffff, 0x0000),
    (0x84, 0xffff, 0x0000), // ALARM_TIME_15TO0
    (0x8c, 0x01ff, 0x003f), // PWRUP0: SOURCE, ENABLE, DIRECTION, MODE
    (0x90, 0x01ff, 0x003f),
    (0x94, 0x01ff, 0x003f),
    (0x98, 0x01ff, 0x003f), // PWRUP3
    (0xa4, 0x0001, 0x0000), // DBG_PWRCFG
    (0xac, 0x000f, 0x0000), // DBGCONFIG
    (INTE, 0x000f, 0x0000),
    (INTF, 0x000f, 0x0000),
];

const VREG_CTRL_UNLOCK: u32 = 1 << 13;
const VREG_STS_VOUT_OK: u32 = 1 << 4;
const CHIP_RESET_DOUBLE_TAP: u32 = 1 << 0;
const CHIP_RESET_HAD_POR: u32 = 1 << 16;
const CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC: u32 = 1 << 22;
const CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN: u32 = 1 << 23;
const CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE: u32 = 1 << 24;
const CHIP_RESET_HAD_SWCORE_PD: u32 = 1 << 25;
const CHIP_RESET_HAD_WATCHDOG_RESET_RSM: u32 = 1 << 28;
/// `LAST_SWCORE_PWRUP`, read-only: which power-up source ended the last
/// power-down. Bit 6 is the timer's alarm.
const LAST_SWCORE_PWRUP: u64 = 0xa0;
const PWRUP_ALARM: u32 = 1 << 6;

const WDSEL_RESET_POWMAN_ASYNC: u32 = 1 << 0;
const WDSEL_RESET_POWMAN: u32 = 1 << 4;
const WDSEL_RESET_SWCORE: u32 = 1 << 8;
const WDSEL_RESET_RSM: u32 = 1 << 12;
const SEQ_CFG_USING_FAST_POWCK: u32 = 1 << 20;

const STATE_REQ_LSB: u32 = 4;
const STATE_REQ_IGNORED: u32 = 1 << 8;
const STATE_PWRUP_WHILE_WAITING: u32 = 1 << 9;
const STATE_BAD_SW_REQ: u32 = 1 << 10;
const STATE_WAITING: u32 = 1 << 12;
/// `STATE.CURRENT`/`REQ` bits for the two SRAM domains.
const DOMAIN_SRAM0: u32 = 1 << 1;
const DOMAIN_SRAM1: u32 = 1 << 0;

/// `PWRUP0`…`3`, and their fields (datasheet Table 545).
const PWRUP0: u64 = 0x8c;
const PWRUP3: u64 = 0x98;
const PWRUP_SOURCE: u32 = 0x3f;
const PWRUP_ENABLE: u32 = 1 << 6;
const PWRUP_DIRECTION: u32 = 1 << 7;
const PWRUP_MODE_EDGE: u32 = 1 << 8;
const PWRUP_STATUS: u32 = 1 << 9;
const PWRUP_RAW_STATUS: u32 = 1 << 10;
/// `CURRENT_PWRUP_REQ`, read-only: the power-up requests pending now.
const CURRENT_PWRUP_REQ: u64 = 0x9c;
/// The sources' numbering: GPIO 0–47, then QSPI SS, SD0–SD3 and SCLK.
const PWRUP_QSPI_FIRST: u32 = 48;
/// Where those six are in `rp.io-qspi`'s bank: DP, DM, SCLK, SS, SD0–SD3.
const QSPI_BANK_PIN: [u32; 6] = [3, 4, 5, 6, 7, 2];

/// The memories each power domain holds (datasheet §6.2.1, §6.5.5).
const SRAM0_SPAN: (u64, u64) = (0x2000_0000, 0x2004_0000);
const SRAM1_SPAN: (u64, u64) = (0x2004_0000, 0x2008_2000);
const BOOT_RAM_SPAN: (u64, u64) = (0x400e_0000, 0x400e_0400);
/// `STATE.CURRENT`/`REQ` bit for the switched core.
const DOMAIN_SWCORE: u32 = 1 << 3;
/// `STATE.CURRENT`/`REQ` bit for the XIP cache.
const DOMAIN_XIP: u32 = 1 << 2;

/// `TIMER`'s ordinary read/write bits: `NONSEC_WRITE`, `RUN`, `ALARM_ENAB`,
/// `PWRUP_ON_ALARM`, `USE_GPIO_1HZ`.
const TIMER_RW: u32 = 0x2033;
const TIMER_RUN: u32 = 1 << 1;
const TIMER_CLEAR: u32 = 1 << 2;
const TIMER_ALARM_ENAB: u32 = 1 << 4;
const TIMER_PWRUP_ON_ALARM: u32 = 1 << 5;
const TIMER_ALARM: u32 = 1 << 6;
const TIMER_USE_LPOSC: u32 = 1 << 8;
const TIMER_USE_XOSC: u32 = 1 << 9;
const TIMER_USE_GPIO_1KHZ: u32 = 1 << 10;
const TIMER_USE_GPIO_1HZ: u32 = 1 << 13;
const TIMER_USING_XOSC: u32 = 1 << 16;
const TIMER_USING_LPOSC: u32 = 1 << 17;
const TIMER_USING_GPIO_1KHZ: u32 = 1 << 18;
const TIMER_USING_GPIO_1HZ: u32 = 1 << 19;

const BOOTDIS_NOW: u32 = 1 << 0;
const BOOTDIS_NEXT: u32 = 1 << 1;

const INT_TIMER: u32 = 1 << 1;
const INT_STATE_REQ_IGNORED: u32 = 1 << 2;
const INT_PWRUP_WHILE_WAITING: u32 = 1 << 3;
#[cfg(test)]
const INT_MASK: u32 = 0xf;

const NO_EVENT: u64 = u64::MAX;

/// Which tick the always-on timer says it is using.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum TickSource {
    Lposc = 0,
    Xosc = 1,
    Gpio = 2,
}

impl TickSource {
    fn from_code(code: u8) -> TickSource {
        match code {
            1 => TickSource::Xosc,
            2 => TickSource::Gpio,
            _ => TickSource::Lposc,
        }
    }

    fn using(self) -> u32 {
        match self {
            TickSource::Lposc => TIMER_USING_LPOSC,
            TickSource::Xosc => TIMER_USING_XOSC,
            TickSource::Gpio => TIMER_USING_GPIO_1KHZ,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// The storage registers, indexed by `offset / 4`. Holes stay zero.
    words: [u32; WORDS],
    badpasswd: bool,
    /// `CHIP_RESET`: the `HAD_*` flags and `DOUBLE_TAP`.
    chip_reset: u32,
    /// `STATE.REQ`, `STATE.CURRENT` (1 = powered down) and the two flags.
    req: u32,
    current: u32,
    bad_sw_req: bool,
    waiting: bool,
    bootdis: u32,
    /// The always-on timer, in milliseconds.
    time: u64,
    /// `TIMER`'s read/write bits.
    timer: u32,
    alarm: bool,
    source: TickSource,
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
    /// `PWRUPn.STATUS`: an edge latched, bit `n`.
    pwrup_latched: u8,
    /// `STATE.REQ_IGNORED` and `STATE.PWRUP_WHILE_WAITING`.
    req_ignored: bool,
    pwrup_while_waiting: bool,
    /// Power domains switched off whose memory has yet to be scrambled:
    /// `STATE` domain bits.
    lost: u32,
}

impl State {
    fn power_on() -> State {
        let mut words = [0u32; WORDS];
        for (offset, _, reset) in STORAGE {
            words[(offset / 4) as usize] = *reset;
        }
        State {
            words,
            badpasswd: false,
            chip_reset: CHIP_RESET_HAD_POR,
            req: 0,
            current: 0,
            bad_sw_req: false,
            waiting: false,
            bootdis: 0,
            time: 0,
            timer: 0,
            alarm: false,
            source: TickSource::Lposc,
            tick: 0,
            pwrup_latched: 0,
            req_ignored: false,
            pwrup_while_waiting: false,
            lost: 0,
        }
    }

    /// `PWRUPn`'s stored fields.
    fn pwrup(&self, n: usize) -> u32 {
        self.word(PWRUP0 + 4 * n as u64)
    }

    /// The level of the pin `PWRUPn` selects, given each bank's inputs;
    /// `None` for a source this package does not have.
    fn pwrup_level(&self, n: usize, levels: [u64; 2]) -> Option<bool> {
        let source = self.pwrup(n) & PWRUP_SOURCE;
        if source < PWRUP_QSPI_FIRST {
            Some(levels[0] >> source & 1 != 0)
        } else {
            let pin = *QSPI_BANK_PIN.get((source - PWRUP_QSPI_FIRST) as usize)?;
            Some(levels[1] >> pin & 1 != 0)
        }
    }

    /// The GPIO power-up requests standing now, bit `n` for `PWRUPn`: an
    /// enabled source at its level, or an enabled edge source with an edge
    /// latched. "Both types of event get latched into the current_pwrup_req
    /// register."
    fn pwrup_requests(&self, levels: [u64; 2]) -> u8 {
        let mut requests = 0;
        for n in 0..4 {
            let word = self.pwrup(n);
            if word & PWRUP_ENABLE == 0 {
                continue;
            }
            let standing = if word & PWRUP_MODE_EDGE != 0 {
                self.pwrup_latched & (1 << n) != 0
            } else {
                self.pwrup_level(n, levels) == Some(word & PWRUP_DIRECTION != 0)
            };
            if standing {
                requests |= 1 << n;
            }
        }
        requests
    }

    /// Latch the edges `PWRUPn` is watching for in a change of `bank`'s
    /// inputs from `old` to `new`.
    fn latch_edges(&mut self, bank: usize, old: [u64; 2], new: [u64; 2]) {
        for n in 0..4 {
            let word = self.pwrup(n);
            if word & (PWRUP_ENABLE | PWRUP_MODE_EDGE) != PWRUP_ENABLE | PWRUP_MODE_EDGE {
                continue;
            }
            let source = word & PWRUP_SOURCE;
            if (source >= PWRUP_QSPI_FIRST) != (bank == 1) {
                continue;
            }
            let (Some(was), Some(now)) = (self.pwrup_level(n, old), self.pwrup_level(n, new))
            else {
                continue;
            };
            if was != now && now == (word & PWRUP_DIRECTION != 0) {
                self.pwrup_latched |= 1 << n;
            }
        }
    }

    #[inline]
    fn word(&self, offset: u64) -> u32 {
        self.words[(offset / 4) as usize]
    }

    /// The four 16-bit registers at `base` (63:48 first) as one value.
    fn quad(&self, base: u64) -> u64 {
        (0..4).fold(0, |acc, i| (acc << 16) | u64::from(self.word(base + 4 * i)))
    }

    fn running(&self) -> bool {
        self.timer & TIMER_RUN != 0
    }

    fn alarm_time(&self) -> u64 {
        self.quad(ALARM_TIME_63TO48)
    }

    /// Raise `TIMER.ALARM` if the enabled alarm has been reached.
    fn compare(&mut self) {
        if self.timer & TIMER_ALARM_ENAB != 0 && self.time >= self.alarm_time() {
            self.alarm = true;
        }
    }

    fn intr(&self) -> u32 {
        let mut intr = if self.alarm { INT_TIMER } else { 0 };
        if self.req_ignored {
            intr |= INT_STATE_REQ_IGNORED;
        }
        if self.pwrup_while_waiting {
            intr |= INT_PWRUP_WHILE_WAITING;
        }
        intr
    }

    fn ints(&self) -> u32 {
        (self.intr() | self.word(INTF)) & self.word(INTE)
    }

    fn timer_reg(&self) -> u32 {
        let mut value = self.timer;
        if self.alarm {
            value |= TIMER_ALARM;
        }
        if self.running() {
            value |= self.source.using();
            if self.timer & TIMER_USE_GPIO_1HZ != 0 {
                value |= TIMER_USING_GPIO_1HZ;
            }
        }
        value
    }

    fn state_reg(&self) -> u32 {
        let mut value = (self.req << STATE_REQ_LSB) | self.current;
        if self.bad_sw_req {
            value |= STATE_BAD_SW_REQ;
        }
        if self.waiting {
            value |= STATE_WAITING;
        }
        if self.req_ignored {
            value |= STATE_REQ_IGNORED;
        }
        if self.pwrup_while_waiting {
            value |= STATE_PWRUP_WHILE_WAITING;
        }
        value
    }

    /// A write of `STATE.REQ` (datasheet, `STATE` register description).
    /// `pwrups` is the GPIO power-up requests standing: "If there is a
    /// pending power up request, STATE.REQ_IGNORED is set and no further
    /// action is taken" (§6.2.3.1).
    fn request(&mut self, req: u32, pwrups: u8) {
        if pwrups != 0 {
            self.req_ignored = true;
            return;
        }
        let was = self.current;
        self.req = req;
        let ups = self.current & !req;
        let downs = req & !self.current;
        let stranded_xip = req & DOMAIN_SWCORE == 0 && req & DOMAIN_XIP != 0;
        self.waiting = false;
        if (ups != 0 && downs != 0) || stranded_xip {
            // "Implement the power-up requests and ignore the power down
            // requests."
            self.bad_sw_req = true;
            self.current &= !ups;
        } else if req & DOMAIN_SWCORE != 0 {
            // Waits for the processors to halt, which is not modelled.
            self.bad_sw_req = false;
            self.waiting = req != self.current;
        } else {
            self.bad_sw_req = false;
            self.current = req;
        }
        // An SRAM domain switched off with the core still running loses its
        // contents as surely as one switched off under a powered-down core.
        self.lost |= self.current & !was & (DOMAIN_SRAM0 | DOMAIN_SRAM1);
    }

    fn write_timer(&mut self, operand: u32, op: AliasOp) {
        let was_running = self.running();
        self.timer = op.apply(self.timer, operand) & TIMER_RW;
        // The self-clearing strobes act when the write leaves them set.
        let strobes = op.apply(0, operand);
        if strobes & TIMER_USE_LPOSC != 0 {
            self.source = TickSource::Lposc;
        }
        if strobes & TIMER_USE_XOSC != 0 {
            self.source = TickSource::Xosc;
        }
        if strobes & TIMER_USE_GPIO_1KHZ != 0 {
            self.source = TickSource::Gpio;
        }
        if !was_running && self.running() {
            // "Setting this bit loads the timer with the values within the
            // SET_TIME registers."
            self.time = self.quad(SET_TIME_63TO48);
        }
        if strobes & TIMER_CLEAR != 0 {
            self.time = 0;
        }
        // Write-one-to-clear: the written one itself, through any alias.
        if operand & TIMER_ALARM != 0 {
            self.alarm = false;
        }
    }
}

struct Registers {
    state: Mutex<State>,
    irq_pow: Mutex<Option<WireSource>>,
    irq_timer: Mutex<Option<WireSource>>,
    chip_reset_out: Mutex<Option<WireSource>>,
    isolate_out: Mutex<Option<WireSource>>,
    alarm_out: Mutex<Option<WireSource>>,
    swcore_off_out: Mutex<Option<WireSource>>,
    xip_lost_out: Mutex<Option<WireSource>>,
    /// Whether `swcore-off` is connected: the board can stop its processors,
    /// so a request to power the switched core down is carried out.
    can_power_down: AtomicBool,
    strobes: Strobes,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The two pin banks' inputs as last seen — `rp.io-bank0`'s and
    /// `rp.io-qspi`'s — which is what the GPIO power-up sources read.
    levels: [AtomicU64; 2],
    /// The pins of each bank an enabled `PWRUPn` selects: what the banks
    /// are asked to report every edge of ([`PinClient::observed`]).
    watched: [AtomicU64; 2],
    /// The banks, once bound, and the watchers registered with them.
    banks: Mutex<[Option<Arc<PinBank>>; 2]>,
    watchers: Mutex<Vec<Arc<PwrupWatch>>>,
    /// Where the memories a powered-down domain loses are, held weakly: the
    /// space holds this device.
    space: Mutex<Option<Weak<AddressSpace>>>,
}

/// `rp.powman`'s ear on one pin bank: the GPIO power-up sources.
#[derive(Debug)]
struct PwrupWatch {
    regs: Weak<Registers>,
    bank: usize,
}

impl PinClient for PwrupWatch {
    fn inputs_changed(&self, inputs: u64, _changed: u64) {
        if let Some(regs) = self.regs.upgrade() {
            regs.pins_changed(self.bank, inputs);
        }
    }

    fn observed(&self) -> u64 {
        self.regs
            .upgrade()
            .map_or(0, |regs| regs.watched[self.bank].load(Ordering::Relaxed))
    }
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("time", &state.time).field("tick", &state.tick),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let mut next = NO_EVENT;
        if state.running() && state.timer & TIMER_ALARM_ENAB != 0 && !state.alarm {
            let at = state.alarm_time();
            if at > state.time {
                next = state.tick.saturating_add(at - state.time);
            }
        }
        // A power-down that is waiting is carried out on the next tick; so
        // is a GPIO power-up of a core that is down, and the scramble of a
        // memory whose domain was switched off.
        let waking = state.current & DOMAIN_SWCORE != 0 && state.pwrup_requests(self.levels()) != 0;
        if (state.waiting && self.can_power_down.load(Ordering::Relaxed))
            || waking
            || state.lost != 0
        {
            next = next.min(state.tick.saturating_add(1));
        }
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// The two banks' inputs as last seen.
    fn levels(&self) -> [u64; 2] {
        [
            self.levels[0].load(Ordering::Relaxed),
            self.levels[1].load(Ordering::Relaxed),
        ]
    }

    /// A bank's inputs moved: latch the edges the power-up sources watch
    /// for, and if that makes one a request a powered-down core answers,
    /// say so to the scheduler. Called with **no lock held**.
    fn pins_changed(&self, bank: usize, inputs: u64) {
        let old = self.levels();
        self.levels[bank].store(inputs, Ordering::Relaxed);
        let new = self.levels();
        {
            let mut state = self.state.lock();
            state.latch_edges(bank, old, new);
            self.republish(&state);
        }
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }

    /// Work out again which pins the enabled sources select, and tell the
    /// banks. Called with **no lock held**.
    fn rewatch(&self) {
        let mut masks = [0u64; 2];
        {
            let state = self.state.lock();
            for n in 0..4 {
                let word = state.pwrup(n);
                if word & PWRUP_ENABLE == 0 {
                    continue;
                }
                let source = word & PWRUP_SOURCE;
                if source < PWRUP_QSPI_FIRST {
                    masks[0] |= 1 << source;
                } else if let Some(pin) = QSPI_BANK_PIN.get((source - PWRUP_QSPI_FIRST) as usize) {
                    masks[1] |= 1 << pin;
                }
            }
        }
        let banks = self.banks.lock().clone();
        for (n, (bank, mask)) in banks.iter().zip(masks).enumerate() {
            if self.watched[n].swap(mask, Ordering::Relaxed) != mask
                && let Some(bank) = bank
            {
                bank.observation_changed();
            }
        }
    }

    /// Fill the memories of the domains in `lost` (`STATE` domain bits) with
    /// what an SRAM that has been without power holds: something firmware
    /// cannot rely on. Here a fixed function of the address — every word
    /// the low half of `address × 0x9e3779b97f4a7c15`, never the zero a
    /// cold model starts from — so that a run is repeatable. The XIP
    /// domain's cache goes with `xip-lost`. Called with **no lock held**.
    fn scramble(&self, lost: u32) {
        let space = self.space.lock().as_ref().and_then(Weak::upgrade);
        if let Some(space) = space {
            let mut spans = Vec::new();
            if lost & DOMAIN_SRAM0 != 0 {
                spans.push(SRAM0_SPAN);
            }
            if lost & DOMAIN_SRAM1 != 0 {
                spans.push(SRAM1_SPAN);
            }
            if lost & DOMAIN_XIP != 0 {
                spans.push(BOOT_RAM_SPAN);
            }
            let attrs = MemAttrs::DEBUG.with_secure(true).with_privileged(true);
            let mut chunk = vec![0u8; 4096];
            for (start, end) in spans {
                let mut at = start;
                while at < end {
                    let len = (end - at).min(chunk.len() as u64);
                    for (i, word) in chunk[..len as usize].chunks_mut(4).enumerate() {
                        let addr = at + 4 * i as u64;
                        let noise = addr.wrapping_mul(0x9e37_79b9_7f4a_7c15) as u32;
                        word.copy_from_slice(&noise.to_le_bytes()[..word.len()]);
                    }
                    // A hole or a refusal leaves what was there: nothing to
                    // report, as nothing could read it while it was off.
                    let _ = space.write_bytes(at, &chunk[..len as usize], attrs);
                    at += len;
                }
            }
        }
        if lost & DOMAIN_XIP != 0 {
            let out = self.xip_lost_out.lock().clone();
            if let Some(out) = out {
                resetin::pulse(&out);
            }
        }
    }

    /// Drive `swcore-off` to what `STATE.CURRENT` says. **No lock held.**
    fn publish_power(&self) {
        let off = self.state.lock().current & DOMAIN_SWCORE != 0;
        let out = self.swcore_off_out.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(off));
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive both outputs to `INTS`. Called with **no lock held**.
    fn refresh_irq(&self) {
        let ints = self.state.lock().ints();
        let timer = self.irq_timer.lock().clone();
        if let Some(timer) = timer {
            timer.set(Level::from_bool(ints & INT_TIMER != 0));
        }
        let pow = self.irq_pow.lock().clone();
        if let Some(pow) = pow {
            pow.set(Level::from_bool(ints & !INT_TIMER != 0));
        }
    }

    fn advance_to(&self, tick: u64) {
        let levels = self.levels();
        let (rang, down, up, lost, ignored) = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            let alarm = state.alarm;
            state.tick = tick;
            if state.running() {
                state.time = state.time.wrapping_add(elapsed);
                state.compare();
            }
            let rang = state.alarm != alarm;
            let pwrups = state.pwrup_requests(levels);
            // The power-down sequence the last `STATE` write asked for —
            // unless a GPIO power-up request came first: "the transition
            // requested via STATE.REQ will be halted and the power up request
            // completed" (§6.2.3.1).
            let mut down = state.waiting && self.can_power_down.load(Ordering::Relaxed);
            let mut ignored = false;
            if down && pwrups != 0 {
                down = false;
                ignored = true;
                state.waiting = false;
                state.pwrup_while_waiting = true;
                state.req_ignored = true;
            }
            if down {
                let was = state.current;
                state.current = state.req;
                state.waiting = false;
                state.lost |=
                    state.current & !was & (DOMAIN_SRAM0 | DOMAIN_SRAM1 | DOMAIN_XIP);
            }
            // And the way back: the alarm, if it is a power-up source, or a
            // GPIO source. Levels — an alarm that had already fired when the
            // core went down brings it straight back up, as does a pin
            // already at its level or an edge already latched; the GPIO
            // sources "are not enabled until the power sequencer completes
            // the power down operation", which is this tick.
            let alarm_up = state.alarm && state.timer & TIMER_PWRUP_ON_ALARM != 0;
            let up = state.current & DOMAIN_SWCORE != 0 && (alarm_up || pwrups != 0);
            if up {
                let double_tap = state.chip_reset & CHIP_RESET_DOUBLE_TAP;
                state.chip_reset = CHIP_RESET_HAD_SWCORE_PD | double_tap;
                // Which source it was: the alarm, or the lowest `PWRUPn`.
                state.words[(LAST_SWCORE_PWRUP / 4) as usize] = if alarm_up {
                    PWRUP_ALARM
                } else {
                    1 << (pwrups.trailing_zeros() + 1)
                };
                // Everything comes back: power state P0.0.
                state.current = 0;
                state.req = 0;
            }
            let lost = core::mem::take(&mut state.lost);
            self.republish(&state);
            (rang, down, up, lost, ignored)
        };
        if ignored {
            self.refresh_irq();
        }
        if rang {
            self.refresh_irq();
            let out = self.alarm_out.lock().clone();
            if let Some(out) = out {
                resetin::pulse(&out);
            }
        }
        if down {
            // Isolate the pads while the core's outputs are still what they
            // were, then take the power away.
            let out = self.isolate_out.lock().clone();
            if let Some(out) = out {
                resetin::pulse(&out);
            }
            self.publish_power();
        }
        if lost != 0 {
            self.scramble(lost);
        }
        if up {
            // Power, then the reset every power-up is: the processors are
            // released into a full power-on state machine sequence.
            self.publish_power();
            self.chip_reset(false);
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// Where the processor making an access stands in this device's domain;
    /// zero, which is behind everything, for a debug access or with no
    /// scheduler. Called with **no lock held**: it takes leaf locks of its
    /// own.
    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// Read one register for a processor standing at tick `at` of this
    /// device's domain.
    fn read_register(&self, offset: u64, at: u64) -> u32 {
        if offset >= REGISTER_BYTES {
            return 0;
        }
        let state = self.state.lock();
        // The count as the reader sees it; the device stays where it is, and
        // its alarm rings at its own event.
        let time = if state.running() {
            state.time.wrapping_add(at.saturating_sub(state.tick))
        } else {
            state.time
        };
        match offset {
            BADPASSWD => u32::from(state.badpasswd),
            VREG_STS => VREG_STS_VOUT_OK,
            CHIP_RESET => state.chip_reset,
            SEQ_CFG => state.word(SEQ_CFG) | SEQ_CFG_USING_FAST_POWCK,
            STATE => state.state_reg(),
            READ_TIME_UPPER => (time >> 32) as u32,
            READ_TIME_LOWER => time as u32,
            TIMER => state.timer_reg(),
            BOOTDIS => state.bootdis,
            INTR => state.intr(),
            INTS => state.ints(),
            PWRUP0..=PWRUP3 => {
                let n = ((offset - PWRUP0) / 4) as usize;
                let word = state.word(offset);
                let mut value = word;
                if state.pwrup_latched & (1 << n) != 0 {
                    value |= PWRUP_STATUS;
                }
                // "Value of selected gpio pin (only if enable == 1)".
                if word & PWRUP_ENABLE != 0 && state.pwrup_level(n, self.levels()) == Some(true) {
                    value |= PWRUP_RAW_STATUS;
                }
                value
            }
            CURRENT_PWRUP_REQ => {
                let mut value = u32::from(state.pwrup_requests(self.levels())) << 1;
                if state.alarm && state.timer & TIMER_PWRUP_ON_ALARM != 0 {
                    value |= PWRUP_ALARM;
                }
                value
            }
            // Storage, and holes and read-only status that read zero.
            _ => state.word(offset),
        }
    }

    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp) {
        if offset >= REGISTER_BYTES {
            return;
        }
        let mut state = self.state.lock();
        let operand = if offset <= LAST_PROTECTED {
            if wdata >> 16 != PASSWORD {
                state.badpasswd = true;
                return;
            }
            wdata & 0xffff
        } else {
            wdata
        };
        match offset {
            BADPASSWD => {
                if operand & 1 != 0 {
                    state.badpasswd = false;
                }
            }
            CHIP_RESET => {
                // `RESCUE_FLAG` is write-one-to-clear and never set.
                let old = state.chip_reset & CHIP_RESET_DOUBLE_TAP;
                state.chip_reset = (state.chip_reset & !CHIP_RESET_DOUBLE_TAP)
                    | (op.apply(old, operand) & CHIP_RESET_DOUBLE_TAP);
            }
            STATE => {
                // `REQ_IGNORED` and `PWRUP_WHILE_WAITING` are write-one-to-
                // clear, through any alias. A write through SET or CLR that
                // names no `REQ` bit — pico-sdk's clear of `REQ_IGNORED` —
                // asks for nothing.
                if operand & STATE_REQ_IGNORED != 0 {
                    state.req_ignored = false;
                }
                if operand & STATE_PWRUP_WHILE_WAITING != 0 {
                    state.pwrup_while_waiting = false;
                }
                if op == AliasOp::Write || operand & (0xf << STATE_REQ_LSB) != 0 {
                    let old = state.req << STATE_REQ_LSB;
                    let pwrups = state.pwrup_requests(self.levels());
                    state.request((op.apply(old, operand) >> STATE_REQ_LSB) & 0xf, pwrups);
                }
            }
            TIMER => state.write_timer(operand, op),
            BOOTDIS => {
                // `NEXT` "always ORs writes into its current contents".
                state.bootdis |= op.apply(0, operand) & BOOTDIS_NEXT;
                state.bootdis &= !(operand & BOOTDIS_NOW);
            }
            SCRATCH0..=BOOT3 => {
                let i = (offset / 4) as usize;
                state.words[i] = op.apply(state.words[i], operand);
            }
            PWRUP0..=PWRUP3 => {
                // `STATUS` is write-one-to-clear; the rest is storage.
                let n = ((offset - PWRUP0) / 4) as usize;
                if operand & PWRUP_STATUS != 0 {
                    state.pwrup_latched &= !(1 << n);
                }
                let i = (offset / 4) as usize;
                state.words[i] = op.apply(state.words[i], operand) & 0x01ff;
            }
            _ => {
                if let Some((_, mask, _)) = STORAGE.iter().find(|(o, _, _)| *o == offset) {
                    let i = (offset / 4) as usize;
                    let old = state.words[i];
                    let mut new = op.apply(old, operand) & mask;
                    if offset == VREG_CTRL {
                        // "It cannot be relocked when it is unlocked."
                        new |= old & VREG_CTRL_UNLOCK;
                    }
                    state.words[i] = new;
                }
                // Anything else is read-only or a hole.
            }
        }
        state.compare();
        self.republish(&state);
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        // No read has a side effect, so a debug read only skips the catch-up.
        self.sync(attrs);
        let at = self.reader(attrs);
        let value = self.read_register(offset, at);
        self.settle();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write could start the timer or flag a bad password;
            // refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        self.write_register(offset, wdata, op);
        if (PWRUP0..=PWRUP3).contains(&offset) {
            self.rewatch();
        }
        self.refresh_irq();
        self.settle();
        Ok(())
    }
}

impl Registers {
    /// A chip-level reset that leaves the always-on domain's supply up: the
    /// switched core is isolated first if it is reset (`isolate`), then
    /// everything under the power-on state machine restarts. Called with
    /// **no lock held**.
    fn chip_reset(&self, isolate: bool) {
        if isolate {
            let out = self.isolate_out.lock().clone();
            if let Some(out) = out {
                resetin::pulse(&out);
            }
        }
        let out = self.chip_reset_out.lock().clone();
        if let Some(out) = out {
            resetin::pulse(&out);
        }
    }
}

impl Strobed for Registers {
    /// The watchdog fired, and `PSM.WDSEL` selected `CLOCKS` or an earlier
    /// stage — the only kind of watchdog event `WDSEL` here applies to
    /// (its register description).
    fn strobe(&self, _which: u32) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let isolate = {
            let mut state = self.state.lock();
            let wdsel = state.word(WDSEL);
            // The deepest reset selected is the one that happened.
            let (flag, powman, swcore) = if wdsel & WDSEL_RESET_POWMAN_ASYNC != 0 {
                (CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC, true, true)
            } else if wdsel & WDSEL_RESET_POWMAN != 0 {
                (CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN, true, true)
            } else if wdsel & WDSEL_RESET_SWCORE != 0 {
                (CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE, false, true)
            } else if wdsel & WDSEL_RESET_RSM != 0 {
                (CHIP_RESET_HAD_WATCHDOG_RESET_RSM, false, false)
            } else {
                return;
            };
            let double_tap = state.chip_reset & CHIP_RESET_DOUBLE_TAP;
            if powman {
                // "Restore powman defaults, reset the timer": everything
                // but the scratch and boot registers and the double-tap
                // flag, which §7.3.1's table says no watchdog reset loses.
                let mut next = State::power_on();
                next.tick = state.tick;
                let keep = (SCRATCH0 / 4) as usize..=(BOOT3 / 4) as usize;
                next.words[keep.clone()].copy_from_slice(&state.words[keep]);
                *state = next;
            }
            // `CHIP_RESET` says what the *last* reset was, and
            // `LAST_SWCORE_PWRUP` that it was a reset and not a power-up.
            state.chip_reset = flag | double_tap;
            state.words[(LAST_SWCORE_PWRUP / 4) as usize] = 0;
            // Every one of these ends in power state P0.0.
            state.req = 0;
            state.current = 0;
            state.waiting = false;
            self.republish(&state);
            swcore
        };
        self.refresh_irq();
        self.chip_reset(isolate);
    }
}

/// The RP2350 power manager.
#[derive(Debug)]
pub struct Powman {
    regs: Arc<Registers>,
    region: RegionRef,
    /// `bank0` and `qspi`: the pin banks the GPIO power-up sources read.
    bank_names: [Option<String>; 2],
}

impl Powman {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Powman> {
        let mut r = props.reader();
        let bank0 = r.optional_link("bank0")?.map(|l| String::from(l.as_str()));
        let qspi = r.optional_link("qspi")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        let mut powman = Powman::default();
        powman.bank_names = [bank0, qspi];
        Ok(powman)
    }

    /// Give the GPIO power-up sources their pins: what `bind` does with
    /// `bank0` and `qspi`, and the route a test takes.
    pub fn attach_banks(&self, bank0: Option<Arc<PinBank>>, qspi: Option<Arc<PinBank>>) {
        let mut watchers = Vec::new();
        for (n, bank) in [&bank0, &qspi].into_iter().enumerate() {
            if let Some(bank) = bank {
                self.regs.levels[n].store(bank.inputs_now(), Ordering::Relaxed);
                let watch = Arc::new(PwrupWatch {
                    regs: Arc::downgrade(&self.regs),
                    bank: n,
                });
                bank.watch(
                    Arc::downgrade(&watch) as Weak<dyn PinClient>,
                    u64::MAX,
                );
                watchers.push(watch);
            }
        }
        *self.regs.watchers.lock() = watchers;
        *self.regs.banks.lock() = [bank0, qspi];
        self.regs.rewatch();
    }
}

impl Default for Powman {
    fn default() -> Powman {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            irq_pow: Mutex::with_rank(LockRank::WIRE, None),
            irq_timer: Mutex::with_rank(LockRank::WIRE, None),
            chip_reset_out: Mutex::with_rank(LockRank::WIRE, None),
            isolate_out: Mutex::with_rank(LockRank::WIRE, None),
            alarm_out: Mutex::with_rank(LockRank::WIRE, None),
            swcore_off_out: Mutex::with_rank(LockRank::WIRE, None),
            xip_lost_out: Mutex::with_rank(LockRank::WIRE, None),
            can_power_down: AtomicBool::new(false),
            strobes: Strobes::new(),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            levels: [AtomicU64::new(0), AtomicU64::new(0)],
            watched: [AtomicU64::new(0), AtomicU64::new(0)],
            banks: Mutex::with_rank(LockRank::LEAF, [None, None]),
            watchers: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            space: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region = Arc::new(Region::io(
            "powman",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Powman {
            regs,
            region,
            bank_names: [None, None],
        }
    }
}

impl Device for Powman {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The always-on domain: only a power-on reaches it. `Wake` is the
        // switched core coming back, which this block is what survives.
        if kind == ResetKind::Cold {
            let mut state = self.regs.state.lock();
            let tick = state.tick;
            *state = State::power_on();
            state.tick = tick;
            self.regs.republish(&state);
        }
        self.regs.refresh_irq();
        self.regs.publish_power();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for word in state.words {
            w.write_u32(word)?;
        }
        w.write_bool(state.badpasswd)?;
        w.write_u32(state.chip_reset)?;
        w.write_u32(state.req)?;
        w.write_u32(state.current)?;
        w.write_bool(state.bad_sw_req)?;
        w.write_bool(state.waiting)?;
        w.write_u32(state.bootdis)?;
        w.write_u64(state.time)?;
        w.write_u32(state.timer)?;
        w.write_bool(state.alarm)?;
        w.write_u8(state.source as u8)?;
        w.write_u64(state.tick)?;
        w.write_u8(state.pwrup_latched)?;
        w.write_bool(state.req_ignored)?;
        w.write_bool(state.pwrup_while_waiting)?;
        w.write_u32(state.lost)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::power_on();
        for word in &mut state.words {
            *word = r.read_u32()?;
        }
        state.badpasswd = r.read_bool()?;
        state.chip_reset = r.read_u32()?;
        state.req = r.read_u32()? & 0xf;
        state.current = r.read_u32()? & 0xf;
        state.bad_sw_req = r.read_bool()?;
        state.waiting = r.read_bool()?;
        state.bootdis = r.read_u32()? & (BOOTDIS_NOW | BOOTDIS_NEXT);
        state.time = r.read_u64()?;
        state.timer = r.read_u32()? & TIMER_RW;
        state.alarm = r.read_bool()?;
        state.source = TickSource::from_code(r.read_u8()?);
        state.tick = r.read_u64()?;
        state.pwrup_latched = r.read_u8()? & 0xf;
        state.req_ignored = r.read_bool()?;
        state.pwrup_while_waiting = r.read_bool()?;
        state.lost = r.read_u32()? & (DOMAIN_SRAM0 | DOMAIN_SRAM1 | DOMAIN_XIP);
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_irq();
        self.regs.rewatch();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_POW_PIN => *self.regs.irq_pow.lock() = Some(source),
            IRQ_TIMER_PIN => *self.regs.irq_timer.lock() = Some(source),
            CHIP_RESET_PIN => {
                source.set(Level::Low);
                *self.regs.chip_reset_out.lock() = Some(source);
            }
            ISOLATE_PIN => {
                source.set(Level::Low);
                *self.regs.isolate_out.lock() = Some(source);
            }
            ALARM_PIN => {
                source.set(Level::Low);
                *self.regs.alarm_out.lock() = Some(source);
            }
            SWCORE_OFF_PIN => {
                *self.regs.swcore_off_out.lock() = Some(source);
                self.regs.can_power_down.store(true, Ordering::Relaxed);
                self.regs.publish_power();
            }
            XIP_LOST_PIN => {
                source.set(Level::Low);
                *self.regs.xip_lost_out.lock() = Some(source);
            }
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the power manager drives `{IRQ_POW_PIN}`, `{IRQ_TIMER_PIN}`, \
                         `{CHIP_RESET_PIN}`, `{ISOLATE_PIN}`, `{ALARM_PIN}`, \
                         `{SWCORE_OFF_PIN}` and `{XIP_LOST_PIN}`"
                    ),
                });
            }
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        (port == WATCHDOG_PIN)
            .then(|| self.regs.strobes.sink(&self.regs, STROBE_WATCHDOG, sources))
    }

    fn announce(&self, port: &str) {
        match port {
            IRQ_POW_PIN | IRQ_TIMER_PIN => self.regs.refresh_irq(),
            SWCORE_OFF_PIN => self.regs.publish_power(),
            _ => {}
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // Between events only `TIME` moves, exactly; powering down waits on
        // an event, and the watchdog strobe syncs first.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that the count can be read where its reader stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Powman {
    /// # Errors
    ///
    /// If `bank0` or `qspi` names something that publishes no pin bank.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let [bank0, qspi] = &self.bank_names;
        let bank0 = bank0
            .as_ref()
            .map(|path| ctx.export_as::<PinBank>(path, PIN_BANK))
            .transpose()?;
        let qspi = qspi
            .as_ref()
            .map(|path| ctx.export_as::<PinBank>(path, PIN_BANK))
            .transpose()?;
        if bank0.is_some() || qspi.is_some() {
            self.attach_banks(bank0, qspi);
        }
        // Optional: without `space =` a domain switched off keeps what it
        // held.
        if let Some(space) = ctx.space() {
            *self.regs.space.lock() = Some(Arc::downgrade(&space));
        }
        Ok(())
    }
}

/// The `rp.powman` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 power manager: password-protected registers, the power states (a \
              switched core powered down until the alarm), the chip-level resets a watchdog \
              event can be, and the always-on millisecond timer with its alarm",
    properties: &[
        crate::core::device::PropertySpec {
            name: "bank0",
            kind: crate::core::props::ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 whose pins the GPIO power-up sources PWRUP0-3 read",
        },
        crate::core::device::PropertySpec {
            name: "qspi",
            kind: crate::core::props::ValueKind::Link,
            required: false,
            summary: "the rp.io-qspi whose pins the GPIO power-up sources read as 48-53",
        },
    ],
    construct: |props| Ok(Box::new(Powman::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Powman::new(props)?)))
}

/// What the validator should know about `rp.powman`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(IRQ_POW_PIN, PortDir::Out)
            .port(IRQ_TIMER_PIN, PortDir::Out)
            .port(CHIP_RESET_PIN, PortDir::Out)
            .port(ISOLATE_PIN, PortDir::Out)
            .port(ALARM_PIN, PortDir::Out)
            .port(SWCORE_OFF_PIN, PortDir::Out)
            .port(XIP_LOST_PIN, PortDir::Out)
            .port(WATCHDOG_PIN, PortDir::In)
            .prop(PropSchema::new("bank0", crate::core::props::ValueKind::Link))
            .prop(PropSchema::new("qspi", crate::core::props::ValueKind::Link)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const KEY: u32 = PASSWORD << 16;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;
    const PWRUP0: u64 = 0x8c;
    const BOOT0: u64 = 0xd0;

    fn read(dev: &Powman, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Powman, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Powman, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// The SDK's `powman_timer_get_ms`: upper, lower, upper again.
    fn get_ms(dev: &Powman) -> u64 {
        let mut hi = read(dev, READ_TIME_UPPER);
        loop {
            let lo = read(dev, READ_TIME_LOWER);
            let next_hi = read(dev, READ_TIME_UPPER);
            if hi == next_hi {
                return (u64::from(hi) << 32) | u64::from(lo);
            }
            hi = next_hi;
        }
    }

    /// The SDK's `powman_timer_set_ms` on a stopped timer.
    fn set_ms(dev: &Powman, ms: u64) {
        for i in 0..4u64 {
            let part = (ms >> (16 * i)) as u32 & 0xffff;
            write(dev, 0x6c - 4 * i, KEY | part);
        }
    }

    /// The SDK's `powman_timer_enable_alarm_at_ms`.
    fn enable_alarm_at(dev: &Powman, ms: u64) {
        write(dev, SET + INTE, INT_TIMER);
        write(dev, CLR + TIMER, KEY | TIMER_ALARM_ENAB);
        for i in 0..4u64 {
            let part = (ms >> (16 * i)) as u32 & 0xffff;
            write(dev, 0x84 - 4 * i, KEY | part);
        }
        write(dev, CLR + TIMER, KEY | TIMER_ALARM);
        write(dev, SET + TIMER, KEY | TIMER_ALARM_ENAB);
    }

    #[test]
    fn the_time_is_read_where_its_reader_stands() {
        let dev = Powman::default();
        let (_w, irq) = watch(&dev, IRQ_TIMER_PIN);
        set_ms(&dev, 0xffff_fffe);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        enable_alarm_at(&dev, 0x1_0000_0002);
        let regs = &dev.regs;
        let at = Device::current_tick(&dev) + 3;

        // Three ticks into the round: three more, carry included.
        assert_eq!(regs.read_register(READ_TIME_LOWER, at), 1);
        assert_eq!(regs.read_register(READ_TIME_UPPER, at), 1);
        assert_eq!(get_ms(&dev), 0xffff_fffe, "the device did not move");
        // Looking past the alarm does not ring it.
        assert_eq!(regs.read_register(READ_TIME_LOWER, at + 2), 3);
        assert!(!irq.is_high());
        run(&dev, 4);
        assert!(irq.is_high(), "on the device's own tick");

        // A stopped timer reads the same from anywhere.
        write(&dev, CLR + TIMER, KEY | TIMER_RUN);
        let at = Device::current_tick(&dev) + 3;
        assert_eq!(regs.read_register(READ_TIME_LOWER, at), 2);
    }

    /// §7.3.1's table, for the four chip-level resets a watchdog event can
    /// be: what `CHIP_RESET` records, what POWMAN keeps, and which of the two
    /// outputs is pulsed.
    #[test]
    fn a_watchdog_event_is_the_chip_level_reset_wdsel_selects() {
        use crate::dev::rp2::resetin::testkit::strobe;

        let dev = Powman::default();
        let (_w1, chip) = watch(&dev, CHIP_RESET_PIN);
        let (_w2, isolate) = watch(&dev, ISOLATE_PIN);
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, BOOT0, 0xb007_c0d3);
        // Not a reset value: a POWMAN reset puts it back.
        write(&dev, 0x3c, KEY | 0x123);
        write(&dev, TIMER, KEY | TIMER_RUN);
        run(&dev, 7);

        // Nothing selected: the event is not POWMAN's business.
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_POR);
        assert_eq!((chip.rises(), isolate.rises()), (0, 0));

        // The power-on state machine alone.
        write(&dev, WDSEL, KEY | WDSEL_RESET_RSM);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_RSM);
        assert_eq!((chip.rises(), isolate.rises()), (1, 0));
        assert_eq!(read(&dev, 0x3c), 0x123, "POWMAN itself is untouched");
        assert_eq!(get_ms(&dev), 7);

        // The switched core: the pads are isolated first.
        write(&dev, WDSEL, KEY | WDSEL_RESET_SWCORE);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE);
        assert_eq!((chip.rises(), isolate.rises()), (2, 1));
        assert_eq!(read(&dev, 0x3c), 0x123);

        // POWMAN too: its defaults and its timer, but not the scratch.
        write(&dev, WDSEL, KEY | WDSEL_RESET_POWMAN | WDSEL_RESET_RSM);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN);
        assert_eq!((chip.rises(), isolate.rises()), (3, 2));
        assert_eq!(read(&dev, 0x3c), 0x40, "POW_FASTDIV is back at reset");
        assert_eq!(read(&dev, WDSEL), 0);
        assert_eq!(read(&dev, TIMER) & TIMER_RUN, 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);

        write(&dev, WDSEL, KEY | WDSEL_RESET_POWMAN_ASYNC);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(
            read(&dev, CHIP_RESET),
            CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC
        );
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
    }

    /// pico-sdk's `powman_enable_alarm_wakeup_at_ms` and
    /// `powman_set_power_state(POWMAN_POWER_STATE_NONE)`, then nothing until
    /// the alarm.
    #[test]
    fn a_powered_down_core_comes_back_on_the_alarm_through_a_chip_reset() {
        let dev = Powman::default();
        let (_w1, off) = watch(&dev, SWCORE_OFF_PIN);
        let (_w2, isolate) = watch(&dev, ISOLATE_PIN);
        let (_w3, chip) = watch(&dev, CHIP_RESET_PIN);
        let (_w4, alarm) = watch(&dev, ALARM_PIN);
        write(&dev, SCRATCH0, 0x5ca1_ab1e);
        write(&dev, TIMER, KEY | TIMER_RUN);
        run(&dev, 10);
        write(&dev, 0x84, KEY | 50); // ALARM_TIME_15TO0
        write(&dev, SET + TIMER, KEY | TIMER_ALARM_ENAB | TIMER_PWRUP_ON_ALARM);

        // Everything off: 1 means powered down.
        write(&dev, STATE, KEY | 0xf0);
        assert_ne!(read(&dev, STATE) & STATE_WAITING, 0, "the SDK polls for this");
        assert!(!off.is_high(), "not inside the write");
        run(&dev, 1);
        assert!(off.is_high());
        assert_eq!(isolate.rises(), 1);
        assert_eq!(read(&dev, STATE) & 0xf, 0xf);
        assert_eq!(read(&dev, STATE) & STATE_WAITING, 0);

        run(&dev, 38);
        assert!(off.is_high(), "one tick short of the alarm");
        assert_eq!(chip.rises(), 0);
        run(&dev, 1);
        assert!(!off.is_high());
        assert_eq!((chip.rises(), alarm.rises()), (1, 1));
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_SWCORE_PD);
        assert_eq!(read(&dev, LAST_SWCORE_PWRUP), PWRUP_ALARM);
        assert_eq!(read(&dev, STATE) & 0xff, 0, "P0.0");
        assert_eq!(read(&dev, SCRATCH0), 0x5ca1_ab1e);
        assert_eq!(get_ms(&dev), 50, "the clock ran through it");
    }

    /// pico-sdk's `powman_enable_gpio_wakeup` and a power-down that only a
    /// pin brings back (§6.2.3.2, `PWRUPn`): the edge is latched in `STATUS`
    /// and names itself in `LAST_SWCORE_PWRUP`; a source already standing
    /// when the request is written makes POWMAN ignore it.
    #[test]
    fn a_gpio_power_up_source_wakes_a_powered_down_core() {
        use crate::dev::rp2::pins::testkit::mux;
        let dev = Powman::default();
        let bank = PinBank::bank0(30);
        dev.attach_banks(Some(Arc::clone(&bank)), None);
        let (_w1, off) = watch(&dev, SWCORE_OFF_PIN);
        let (_w2, chip) = watch(&dev, CHIP_RESET_PIN);
        mux(&bank, 8, 5);
        mux(&bank, 9, 5);

        // A level source already at its level: the request is ignored.
        bank.set_external(9, Some(true));
        write(&dev, PWRUP0 + 4, KEY | 9 | PWRUP_DIRECTION);
        write(&dev, SET + PWRUP0 + 4, KEY | PWRUP_ENABLE);
        assert_ne!(read(&dev, PWRUP0 + 4) & PWRUP_RAW_STATUS, 0, "GPIO 9 reads high");
        assert_eq!(read(&dev, CURRENT_PWRUP_REQ), 1 << 2);
        write(&dev, STATE, KEY | 0xf0);
        assert_eq!(read(&dev, STATE) & (STATE_REQ_IGNORED | STATE_WAITING), STATE_REQ_IGNORED);
        write(&dev, CLR + STATE, KEY | STATE_REQ_IGNORED);
        assert_eq!(read(&dev, STATE) & STATE_REQ_IGNORED, 0, "write-one-to-clear");
        write(&dev, CLR + PWRUP0 + 4, KEY | PWRUP_ENABLE);
        assert_eq!(read(&dev, CURRENT_PWRUP_REQ), 0);

        // A rising edge on GPIO 8, armed the SDK's way.
        write(&dev, PWRUP0, KEY | PWRUP_MODE_EDGE | PWRUP_DIRECTION | 8);
        write(&dev, CLR + PWRUP0, KEY | PWRUP_STATUS);
        write(&dev, SET + PWRUP0, KEY | PWRUP_ENABLE);
        write(&dev, STATE, KEY | 0xf0);
        run(&dev, 1);
        assert!(off.is_high());
        run(&dev, 50);
        assert!(off.is_high(), "nothing but the pin");
        bank.set_external(8, Some(true));
        assert_ne!(read(&dev, PWRUP0) & PWRUP_STATUS, 0, "the edge is latched");
        run(&dev, 1);
        assert!(!off.is_high());
        assert_eq!(chip.rises(), 1);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_SWCORE_PD);
        assert_eq!(read(&dev, LAST_SWCORE_PWRUP), 1 << 1, "PWRUP0");
        write(&dev, PWRUP0, KEY | PWRUP_STATUS);
        assert_eq!(read(&dev, PWRUP0) & PWRUP_STATUS, 0);

        // The latch is state.
        let restored = Powman::default();
        crate::dev::rp2::round_trip(&dev, &restored);
    }

    /// A board that cannot stop its processors: the request waits for ever,
    /// as it did before there was anything to wire.
    #[test]
    fn without_a_hold_to_drive_a_power_down_stays_waiting() {
        let dev = Powman::default();
        write(&dev, STATE, KEY | 0xf0);
        run(&dev, 100);
        assert_ne!(read(&dev, STATE) & STATE_WAITING, 0);
        assert_eq!(read(&dev, STATE) & 0xf, 0);
    }

    /// The DORMANT state's wake: the alarm *event*, with no interrupt
    /// enabled (§6.5.3.1).
    #[test]
    fn the_alarm_pulses_its_output_once_when_it_fires() {
        let dev = Powman::default();
        let (_w, alarm) = watch(&dev, ALARM_PIN);
        write(&dev, TIMER, KEY | TIMER_RUN);
        write(&dev, 0x84, KEY | 5);
        write(&dev, SET + TIMER, KEY | TIMER_ALARM_ENAB);
        run(&dev, 4);
        assert_eq!(alarm.rises(), 0);
        run(&dev, 1);
        assert_eq!(alarm.rises(), 1);
        assert!(!alarm.is_high(), "a pulse");
        run(&dev, 100);
        assert_eq!(alarm.rises(), 1);
    }

    #[test]
    fn the_power_on_values() {
        let dev = Powman::default();
        for (offset, _, reset) in STORAGE {
            if *offset != SEQ_CFG {
                assert_eq!(read(&dev, *offset), *reset, "{offset:#x}");
            }
        }
        assert_eq!(read(&dev, SEQ_CFG), 0x0010_11f0);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_POR);
        assert_eq!(read(&dev, CHIP_RESET) & (1 << 4), 0, "no rescue");
        assert_eq!(read(&dev, STATE), 0, "all on, nothing changing");
        assert_eq!(read(&dev, VREG_STS), VREG_STS_VOUT_OK);
        assert_eq!(read(&dev, TIMER), 0);
        assert_eq!(read(&dev, BADPASSWD), 0);
        assert_eq!(read(&dev, 0x9c), 0);
        assert_eq!(read(&dev, 0xf0), 0);
    }

    #[test]
    fn a_write_without_the_password_is_ignored_and_flagged() {
        let dev = Powman::default();
        write(&dev, 0x0c, 0x00f0);
        assert_eq!(read(&dev, 0x0c), 0x00b0);
        assert_eq!(read(&dev, BADPASSWD), 1);
        // Clearing the flag needs the password too.
        write(&dev, BADPASSWD, 1);
        assert_eq!(read(&dev, BADPASSWD), 1);
        write(&dev, BADPASSWD, KEY | 1);
        assert_eq!(read(&dev, BADPASSWD), 0);

        // With it, the low 16 bits land, masked; the password never reads.
        write(&dev, 0x0c, KEY | 0xffff);
        assert_eq!(read(&dev, 0x0c), 0x01f2);
        assert_eq!(read(&dev, BADPASSWD), 0);
        // The password is needed through an alias as well.
        write(&dev, CLR + 0x0c, 0x0002);
        assert_eq!(read(&dev, 0x0c), 0x01f2);
        assert_eq!(read(&dev, BADPASSWD), 1);
        write(&dev, CLR + 0x0c, KEY | 0x0002);
        assert_eq!(read(&dev, 0x0c), 0x01f0);
        // A read-only register in the protected range flags too.
        write(&dev, CLR + BADPASSWD, KEY | 1);
        write(&dev, READ_TIME_LOWER, 5);
        assert_eq!(read(&dev, BADPASSWD), 1);
        // UNLOCK does not relock.
        write(&dev, SET + VREG_CTRL, KEY | VREG_CTRL_UNLOCK);
        write(&dev, VREG_CTRL, KEY | 0x8050);
        assert_eq!(read(&dev, VREG_CTRL), 0x8050 | VREG_CTRL_UNLOCK);
    }

    #[test]
    fn the_unprotected_registers_take_32_bits() {
        let dev = Powman::default();
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, SCRATCH0 + 0x1c, 0xffff_ffff);
        write(&dev, BOOT0, 0xb007_c0d3);
        write(&dev, CLR + BOOT3, 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
        assert_eq!(read(&dev, SCRATCH0 + 0x1c), 0xffff_ffff);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);
        write(&dev, SET + INTE, 0xffff_ffff);
        assert_eq!(read(&dev, INTE), INT_MASK);
        assert_eq!(read(&dev, BADPASSWD), 0);
    }

    #[test]
    fn the_boot_rom_sequence() {
        // NOTES-bootrom §1.3 steps 1, 9 and 10.
        let dev = Powman::default();
        assert_eq!(read(&dev, CHIP_RESET) & (1 << 4), 0);
        write(&dev, BOOTDIS, KEY | 1);
        assert_eq!(read(&dev, BOOTDIS), 0);
        // Firmware had enabled a wake-up source and power-up on alarm.
        write(&dev, SET + PWRUP0, KEY | 0x40);
        write(&dev, SET + TIMER, KEY | 0x20);
        assert_eq!(read(&dev, PWRUP0), 0x7f);
        for i in 0..4 {
            write(&dev, CLR + PWRUP0 + 4 * i, KEY | 0x40);
        }
        write(&dev, CLR + TIMER, KEY | 0x20);
        assert_eq!(read(&dev, PWRUP0), 0x3f, "only ENABLE went");
        assert_eq!(read(&dev, TIMER), 0);
        assert_eq!(read(&dev, STATE) & (1 << 13), 0);
        write(&dev, STATE, KEY);
        assert_eq!(read(&dev, STATE), 0);
        assert_eq!(read(&dev, BADPASSWD), 0);
        // The ROM's byte load of BOOTDIS.
        let mut byte = [0xffu8];
        Aliased(Arc::clone(&dev.regs))
            .read(BOOTDIS, &mut byte, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(byte[0], 0);
        // NEXT sets and does not clear.
        write(&dev, BOOTDIS, KEY | 2);
        write(&dev, BOOTDIS, KEY);
        write(&dev, CLR + BOOTDIS, KEY | 2);
        assert_eq!(read(&dev, BOOTDIS), BOOTDIS_NEXT);
    }

    #[test]
    fn power_state_requests_settle_at_once() {
        let dev = Powman::default();
        // `powman_set_power_state`: SRAM1 off, the rest on.
        write(&dev, CLR + STATE, KEY | (1 << 8));
        write(&dev, STATE, KEY | (0b0001 << 4));
        assert_eq!(read(&dev, STATE), (0b0001 << 4) | 0b0001);
        // SRAM1 back on while SRAM0 goes off: a mixed request.
        write(&dev, STATE, KEY | (0b0010 << 4));
        assert_eq!(
            read(&dev, STATE),
            STATE_BAD_SW_REQ | (0b0010 << 4),
            "the power-up happened, the power-down did not"
        );
        // SWCORE on with XIP off is invalid.
        write(&dev, STATE, KEY | (0b0100 << 4));
        assert_ne!(read(&dev, STATE) & STATE_BAD_SW_REQ, 0);
        assert_eq!(read(&dev, STATE) & 0xf, 0);
        // SWCORE off: WAITING, which is where the SDK returns.
        write(&dev, STATE, KEY | (0b1111 << 4));
        assert_eq!(read(&dev, STATE), STATE_WAITING | (0b1111 << 4));
        // And the request can be cancelled.
        write(&dev, STATE, KEY);
        assert_eq!(read(&dev, STATE), 0);
    }

    #[test]
    fn the_aon_timer_counts_milliseconds_and_rings() {
        let dev = Powman::default();
        let (_wt, irq_timer) = watch(&dev, IRQ_TIMER_PIN);
        let (_wp, irq_pow) = watch(&dev, IRQ_POW_PIN);
        run(&dev, 100);
        assert_eq!(get_ms(&dev), 0, "not running");

        // `aon_timer_start`: pick XOSC, set the time, run.
        write(&dev, SET + TIMER, KEY | TIMER_USE_XOSC);
        assert_eq!(read(&dev, TIMER), 0, "self-clearing, and USING waits for RUN");
        set_ms(&dev, 0x0001_0000_fff0);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_XOSC);
        assert_eq!(get_ms(&dev), 0x0001_0000_fff0);
        run(&dev, 0x20);
        assert_eq!(get_ms(&dev), 0x0001_0001_0010);

        enable_alarm_at(&dev, 0x0001_0001_0010 + 250);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 250)
        );
        run(&dev, 249);
        assert!(!irq_timer.is_high());
        run(&dev, 1);
        assert!(irq_timer.is_high());
        assert!(!irq_pow.is_high());
        assert_ne!(read(&dev, TIMER) & TIMER_ALARM, 0);
        assert_eq!(read(&dev, INTR), INT_TIMER);
        assert_eq!(read(&dev, INTS), INT_TIMER);
        assert_eq!(Device::next_event_tick(&dev), None);

        // `powman_timer_disable_alarm`, then `powman_clear_alarm`.
        write(&dev, CLR + INTE, INT_TIMER);
        assert!(!irq_timer.is_high());
        write(&dev, CLR + TIMER, KEY | TIMER_ALARM_ENAB);
        assert_ne!(read(&dev, TIMER) & TIMER_ALARM, 0, "still latched");
        write(&dev, CLR + TIMER, KEY | TIMER_ALARM);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_XOSC);

        // Stop: the count holds. Start: it reloads from SET_TIME.
        write(&dev, CLR + TIMER, KEY | TIMER_RUN);
        let stopped = get_ms(&dev);
        run(&dev, 1000);
        assert_eq!(get_ms(&dev), stopped);
        write(&dev, SET + TIMER, KEY | TIMER_RUN | TIMER_USE_LPOSC);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_LPOSC);
        assert_eq!(get_ms(&dev), 0x0001_0000_fff0);
        // CLEAR zeroes it without stopping it.
        write(&dev, SET + TIMER, KEY | TIMER_CLEAR);
        run(&dev, 3);
        assert_eq!(get_ms(&dev), 3);
        // INTF forces the power interrupt.
        write(&dev, INTE, 0b1001);
        write(&dev, INTF, 0b0001);
        assert!(irq_pow.is_high());
        assert!(!irq_timer.is_high());
    }

    #[test]
    fn only_a_power_on_resets_the_always_on_domain() {
        let dev = Powman::default();
        write(&dev, SCRATCH0, 0xcafe_f00d);
        write(&dev, BOOT0, 0xb007_c0d3);
        write(&dev, SET + CHIP_RESET, KEY | CHIP_RESET_DOUBLE_TAP);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        run(&dev, 40);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, SCRATCH0), 0xcafe_f00d);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);
        assert_eq!(
            read(&dev, CHIP_RESET),
            CHIP_RESET_HAD_POR | CHIP_RESET_DOUBLE_TAP
        );
        run(&dev, 2);
        assert_eq!(get_ms(&dev), 42, "the timer ran through the reset");
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, SCRATCH0), 0xcafe_f00d);

        let tick = Device::current_tick(&dev);
        Device::reset(&dev, ResetKind::Cold);
        let mut fresh = State::power_on();
        fresh.tick = tick;
        assert_eq!(*dev.regs.state.lock(), fresh);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Powman::default();
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        Device::advance_to(&dev, 5);
        assert_eq!(
            dev.regs.read_reg(READ_TIME_LOWER, MemAttrs::DEBUG).unwrap(),
            5
        );
        assert!(
            dev.regs
                .write_reg(0x0c, 1, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(read(&dev, BADPASSWD), 0);
    }

    #[test]
    fn a_snapshot_mid_count_rings_at_the_same_tick() {
        let saved = Powman::default();
        write(&saved, SCRATCH0 + 4, 0x5555_aaaa);
        write(&saved, 0x0c, KEY | 0x00f0);
        write(&saved, 0x0c, 0);
        write(&saved, STATE, KEY | (0b0011 << 4));
        write(&saved, SET + TIMER, KEY | TIMER_USE_XOSC);
        set_ms(&saved, 1_000_000);
        write(&saved, SET + TIMER, KEY | TIMER_RUN);
        enable_alarm_at(&saved, 1_000_500);
        run(&saved, 123);

        let restored = Powman::default();
        let (_w, irq_timer) = watch(&restored, IRQ_TIMER_PIN);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on());
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + 377)
        );
        assert_eq!(read(&restored, BADPASSWD), 1);
        assert_eq!(read(&restored, STATE), (0b0011 << 4) | 0b0011);
        run(&restored, 376);
        assert!(!irq_timer.is_high());
        run(&restored, 1);
        assert!(irq_timer.is_high());
        assert_eq!(get_ms(&restored), 1_000_500);
        assert_eq!(
            read(&restored, TIMER),
            TIMER_RUN | TIMER_ALARM_ENAB | TIMER_ALARM | TIMER_USING_XOSC
        );
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(IRQ_TIMER_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(dev.connect("irq", WireSource::new(wire, ids.alloc())).is_err());
    }
}
