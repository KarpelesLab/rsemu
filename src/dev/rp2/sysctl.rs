//! The RP2350's small system-control blocks: four register files firmware
//! writes on the way up and never waits on.
//!
//! | Class | Base | Datasheet | What it is here |
//! | --- | --- | --- | --- |
//! | `rp.accessctrl` | `0x4006_0000` | §10.6, access control | every register with its reset value, the `0xacce` write password, `CFGRESET`, `LOCK`, who may write the block (`enforce`) and, given the machine's address space, **the bus filters** |
//! | `rp.busctrl` | `0x4006_8000` | §12.15.4, bus control | `BUS_PRIORITY` as storage, `BUS_PRIORITY_ACK` = 1, performance counters that stay zero |
//! | `rp.tbman` | `0x4016_0000` | §12.15.3, testbench manager | `PLATFORM` = `ASIC` |
//! | `rp.glitch-detector` | `0x4015_8000` | §10.9, glitch detector | storage with the `LOCK` rule; no detector ever fires on its own |
//!
//! All four are **storage with the right masks and reset values** unless a
//! row below says otherwise. Each decodes the four atomic aliases
//! ([`alias`](super::alias)); a hole inside a block reads zero and ignores a
//! write.
//!
//! `rp.busctrl` and `rp.tbman` have a `reset` input for their `RESETS` bits
//! (1 and 22; [`resetin`]): the line's rising edge puts the
//! register file back to its reset values, and a held block reads zero —
//! `TBMAN.PLATFORM` included. The other two have no bit in `RESETS` and
//! no such pin.
//!
//! The power-on state machine, which used to be a fifth, is
//! [`rp.psm`](super::psm).
//!
//! `rp.accessctrl` is restarted by the state machine's `ACCESSCTRL` stage
//! through a `restart` input ([`resetin::Strobed`]): every register returns
//! to its reset value, `LOCK` included.
//!
//! # `rp.accessctrl`
//!
//! `LOCK`, `FORCE_CORE_NS`, `CFGRESET`, `GPIO_NSMASK0/1` and the 54 bus
//! access registers `ROM` (`0x14`) to `XIP_AUX` (`0xe8`), each resetting to
//! the permission set the header gives it.
//!
//! * Every register except `GPIO_NSMASK0/1` needs `0xacce` in the top 16
//!   bits of the write data, through the atomic aliases too. A write without
//!   it changes nothing and **takes a bus fault** (§10.6: it does not fail
//!   silently). A byte or halfword write can never carry the password.
//! * `CFGRESET` bit 0 restores every register to its reset value *except*
//!   `LOCK` and `FORCE_CORE_NS` (§10.6.3), and reads back zero. The boot ROM
//!   writes `0xacce0001` here as its first act.
//! * `LOCK` bits are write-one-once: set, they stay set until the block is
//!   reset. `LOCK.DMA` is read-only 1.
//!
//! **Who may write the block** is enforced when the object is given
//! `enforce = true`, which a board whose processors present their security
//! state and privilege on the bus does (`MemAttrs::secure`,
//! `MemAttrs::privileged`; the `rp2350a` machine). Datasheet §10.6: the
//! registers are "always fully readable by the processors in any security
//! or privilege state"; "Unprivileged writes ... return a bus fault";
//! "Writes from a Non-secure, Privileged (NSP) context are generally
//! ignored, with the sole exception of the Non-secure, Unprivileged (NSU)
//! bits in bus access control registers. The NSU bits are
//! Non-secure-writable if and only if the NSP bit is set." Without the
//! property every write is taken, as before — a board whose processor says
//! nothing about its state would otherwise lock itself out.
//!
//! `LOCK` is honoured with `enforce` and a `processors` list: once a
//! master's bit is set, its writes to the block are ignored, silently —
//! "setting the LOCK bit does not affect whether an access raises a bus
//! error". A write from the DMA (`dma = <rp.dma>`) is always a bus fault.
//!
//! ## The bus filters
//!
//! §10.6.2: "Hardware filters on the system bus check each access against
//! the permission list for its destination. The filter shoots down accesses
//! which do not meet the criteria ...; the access does not reach its
//! destination, and instead a bus error is returned directly from the bus
//! fabric."
//!
//! That is what happens here when the object is given the address space the
//! peripherals are mapped in (`space = mem`, with a `clock`): each bus
//! access register becomes the [`Masters`] of the mappings at its
//! destination's addresses ([`TopologyGuard::admit`](crate::core::space::TopologyGuard::admit)), so the space itself
//! refuses the access, on the path every device access takes already. A
//! peripheral model knows nothing of it.
//!
//! | Bit | Admits |
//! | --- | --- |
//! | `SP` | Secure, privileged accesses |
//! | `SU` | Secure, unprivileged — with `SP` |
//! | `NSP` | Non-secure, privileged |
//! | `NSU` | Non-secure, unprivileged — with `NSP` |
//! | `CORE0`, `CORE1` | that processor at all (`processors = [cpu0, cpu1]`) |
//! | `DMA` | the DMA controller at all (`dma = dma`); a channel's transfers carry its `SECCFG_CHn` level |
//! | `DBG` | debug accesses — the monitor, gdb, a snapshot's peeks |
//!
//! **What it costs.** Nothing per access that was not being paid: the
//! filter is part of the constraints a mapping's leaf carries, where two
//! booleans used to be. A register write that changes a filter is a
//! retopology — the space is re-flattened and every processor's cached
//! translations are dropped — which is the right trade for registers
//! written a handful of times in a boot. A write that changes nothing (the
//! boot ROM's `CFGRESET`) costs nothing.
//!
//! **When it takes effect.** Before the next instruction. A write handler
//! cannot retopologise the space it was called through, so the block is
//! lazily advanced for this one purpose, exactly as [`qmi`](super::qmi)'s
//! flash windows are: the write marks the filters stale, the processor that
//! wrote stops at its next instruction boundary, and the change is made
//! there. Under `--threading parallel` it lands at the end of the round
//! instead.
//!
//! **What is filtered.** Every destination with a register (`AC_PORTS`),
//! the boot RAM, which §10.6.2.3 says "is hardwired for Secure access
//! only", and the memories:
//!
//! * `ROM` everything below `0x1000_0000`, `XIP_MAIN` the four flash
//!   windows and the cache's SRAM (and, through [`qmi`](super::qmi), the
//!   panes it lays over a window to execute from flash: each answers to
//!   the window's filter), `USBCTRL` the controller's registers **and its
//!   dual-port RAM** — the boot ROM grants "USB RAM" to Non-secure code
//!   through this register (`arm8_validate_ns_buffer.S`).
//! * `SRAM0`–`SRAM9`. The board maps the SRAM as one RAM. While the ten
//!   registers agree — at reset they are all fully open, and almost every
//!   image leaves them so — that mapping takes their filter and nothing
//!   else is laid over it. When they differ, each group whose banks are
//!   not open gets a mapping of its own over the same store: SRAM8, SRAM9,
//!   or a striped group (SRAM0–3, SRAM4–7, word-striped on address bits
//!   3:2) whose four banks agree; and a striped group whose banks differ is
//!   a region that judges each word by its own bank's filter, because that
//!   is what firmware observes — a refused bank faults on its own words
//!   and no others (an access spanning words needs every bank it touches).
//!
//! **What it costs.** An open filter costs nothing, memory included: the
//! mapping is exactly as it was. Memory behind a filter that is not open is
//! no longer host memory, so firmware that restricts a bank, the ROM or the
//! flash pays the general path on every access there — and the USB RAM,
//! which resets Secure-only, is reached that way always.
//!
//! **`FORCE_CORE_NS.CORE1`** exactly (§10.6.2): core 1's accesses are judged
//! by `NSP` when privileged and by `NSP` and `NSU` when not, whatever state
//! the core is in ([`Masters::judging_non_secure`]); and the blocks that look
//! at security themselves — the SIO's two banks, the IO and pad registers —
//! see core 1 as Non-secure through the pin banks ([`PinBank::non_secure`]).
//!
//! **`GPIO_NSMASK0/1`**, given `bank0` and `qspi`, are pushed to the two
//! pin banks, where the SIO, `rp.io-bank0`/`rp.io-qspi`, `rp.pads` and the
//! GPIO coprocessor read them (§10.6.1): a pin not granted reads zero and
//! ignores Non-secure writes, and its interrupts move between the Secure
//! and the Non-secure lines.
//!
//! **The side effects of §10.6.2.2** that are modelled: given `resets`, a
//! `RESETS` bit is Non-secure-accessible exactly when its peripheral is
//! ([`NsAccess`]); and a peripheral Non-secure code cannot reach (no `NSP`)
//! cannot be selected on a pin granted to it — the null function is
//! selected instead, and one already selected becomes it when the pin is
//! granted or the peripheral is shut (Tables 677 and 679 say which
//! peripheral each function is; JTAG, with no register, counts as Secure).
//!
//! And given an `rp.dma` as `dma`, its channels are disconnected from the
//! requests of a peripheral whose least admitted level is above theirs:
//! "DMA channels below the least-set effective permission bit (ignoring SU
//! when SP is clear, and ignoring NSU when NSP is clear) are disconnected
//! from that peripheral's DREQ signals" ([`DreqSecurity`]; which register
//! each request answers to is the table `DREQ_REGISTERS` in this file).
//!
//! The PIO's two (§10.6.2.2) reach `rp.pio` through the same pin banks: a
//! block Non-secure code reaches and one it does not see none of each
//! other's flags, and a Non-secure-reachable block reads the pins not
//! granted to Non-secure code as low ([`PinBank::ns_reachable`],
//! [`PinClient::security_changed`](super::pins::PinClient::security_changed)).
//! `FORCE_CORE_NS` reaches the platform timer (`rp.mtime`) through the bank
//! too: core 1 made Non-secure finds the Non-secure SIO there, where the
//! timer is not.
//!
//! Not modelled: the CoreSight and HSTX destinations, which nothing is
//! mapped at.
//!
//! Without `space` the registers restrict nothing, as before.
//!
//! # `rp.busctrl`
//!
//! `BUS_PRIORITY` is storage and `BUS_PRIORITY_ACK` reads 1: the arbiters
//! have always "registered the new priority", because there are none.
//! `PERFCTR_EN` and `PERFSEL0-3` are storage; `PERFCTR0-3` read zero — no bus
//! event is counted.
//!
//! # `rp.tbman`
//!
//! `PLATFORM` reads 1 (`ASIC`), which is what the SDK's `running_on_fpga()`
//! and `running_in_sim()` look at. The RP2350 register list has no other
//! TBMAN register.
//!
//! # `rp.glitch-detector`
//!
//! `ARM` (resets to `0x5bad`, "do not force armed"), `DISARM`, `SENSITIVITY`
//! and `LOCK` are storage; a non-zero `LOCK` makes all four read-only until
//! reset. `TRIG_STATUS` is write-one-to-clear and `TRIG_FORCE` sets its bits,
//! as the hardware does. No detector fires by itself, and a forced trigger
//! while armed does **not** reset the core power domain.
//!
//! Sources: the RP2350 datasheet sections above; pico-sdk
//! `hardware/regs/{psm,accessctrl,busctrl,tbman,glitch_detector}.h`
//! (BSD-3-Clause) for offsets, masks and reset values; pico-bootrom-rp2350
//! `varm_boot_path.c` (BSD-3-Clause) for what the boot ROM asks of PSM and
//! ACCESSCTRL. None of its code is reproduced.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{
    AccessConstraints, AddressSpace, Mapping, MappingId, Masters, MemAttrs, MemOps, MemResult,
    RamStore, Region, RegionKind, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::dma::{DREQ_SECURITY, DreqSecurity};
use crate::dev::rp2::pins::{MAX_PINS, PIN_BANK, PinBank, table};
use crate::dev::rp2::resets::{NsAccess, RESETS_NS};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable, Strobed, Strobes};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The largest register file here, in words: ACCESSCTRL, through `XIP_AUX`.
const MAX_WORDS: usize = 0xec / 4;

type Words = [u32; MAX_WORDS];

// -- ACCESSCTRL ----------------------------------------------------------------

const AC_LOCK: u64 = 0x00;
const AC_FORCE_CORE_NS: u64 = 0x04;
const AC_CFGRESET: u64 = 0x08;
const AC_GPIO_NSMASK0: u64 = 0x0c;
const AC_GPIO_NSMASK1: u64 = 0x10;
/// The first bus access register, `ROM`.
const AC_FIRST: u64 = 0x14;
/// The last one, `XIP_AUX`.
const AC_LAST: u64 = 0xe8;
/// What the top half of a write must be.
const AC_PASSWORD: u32 = 0xacce;
/// A bus access register's `NSU` bit: Non-secure, unprivileged.
const AC_NSU: u32 = 1 << 0;
/// Its `NSP` bit: Non-secure, privileged.
const AC_NSP: u32 = 1 << 1;
/// Secure, unprivileged; Secure, privileged.
const AC_SU: u32 = 1 << 2;
const AC_SP: u32 = 1 << 3;
/// The four managers: either processor, the DMA, the debugger.
const AC_CORE0: u32 = 1 << 4;
const AC_CORE1: u32 = 1 << 5;
const AC_DMA: u32 = 1 << 6;
const AC_DBG: u32 = 1 << 7;
/// `FORCE_CORE_NS.CORE1`.
const AC_FORCE_CORE1: u32 = 1 << 1;
/// `LOCK.CORE0`, `CORE1`, `DEBUG`.
const AC_LOCK_CORE0: u32 = 1 << 0;
const AC_LOCK_CORE1: u32 = 1 << 1;
const AC_LOCK_DEBUG: u32 = 1 << 3;
/// `LOCK.DMA`: read-only 1.
const AC_LOCK_DMA: u32 = 1 << 2;
/// `LOCK.DEBUG | CORE1 | CORE0`: the bits software can set.
const AC_LOCK_SETTABLE: u32 = 0b1011;

/// The reset value of each bus access register from `ROM` (`0x14`) to
/// `XIP_AUX` (`0xe8`), as `(how many consecutive registers, value)`.
///
/// `0xff` is fully open; `0xfc` is Secure-only; `0xb8` is Secure, Privileged
/// and no DMA; `0xf8` is Secure, Privileged with DMA (`accessctrl.h`).
const AC_RESETS: [(usize, u32); 9] = [
    (12, 0xff), // ROM, XIP_MAIN, SRAM0-9
    (5, 0xfc),  // DMA, USBCTRL, PIO0-2
    (2, 0xb8),  // CORESIGHT_TRACE, CORESIGHT_PERIPH
    (1, 0xff),  // SYSINFO
    (19, 0xfc), // RESETS ... TBMAN
    (2, 0xb8),  // POWMAN, TRNG
    (1, 0xf8),  // SHA256
    (11, 0xb8), // SYSCFG ... XIP_QMI
    (1, 0xf8),  // XIP_AUX
];

/// An APB slot and an AHB slot of the address map.
const APB: u64 = 0x8000;
const AHB: u64 = 0x10_0000;

/// Where each bus access register's destination is: `(register, base,
/// length)`, from the datasheet's address map (§2.2; `addressmap.h`). The
/// memories are not here (module docs).
const AC_PORTS: [(u64, u64, u64); 46] = [
    (0x14, 0x0000_0000, 0x1000_0000), // ROM
    (0x18, 0x1000_0000, 0x1000_0000), // XIP_MAIN: the four windows, the cache's SRAM
    (0x44, 0x5000_0000, AHB),         // DMA
    // USBCTRL: the dual-port RAM and the registers. The boot ROM grants
    // "USB RAM" to Non-secure code through this register
    // (`arm8_validate_ns_buffer.S`).
    (0x48, 0x5010_0000, 0x2_0000),
    (0x4c, 0x5020_0000, AHB),      // PIO0
    (0x50, 0x5030_0000, AHB),      // PIO1
    (0x54, 0x5040_0000, AHB),      // PIO2
    (0x58, 0x5070_0000, AHB),      // CORESIGHT_TRACE
    (0x5c, 0x4014_0000, 0x1_0000), // CORESIGHT_PERIPH
    (0x60, 0x4000_0000, APB),      // SYSINFO
    (0x64, 0x4002_0000, APB),      // RESETS
    (0x68, 0x4002_8000, APB),      // IO_BANK0
    (0x6c, 0x4003_0000, APB),      // IO_BANK1, which is IO_QSPI
    (0x70, 0x4003_8000, APB),      // PADS_BANK0
    (0x74, 0x4004_0000, APB),      // PADS_QSPI
    (0x78, 0x4006_8000, APB),      // BUSCTRL
    (0x7c, 0x400a_0000, APB),      // ADC0
    (0x80, 0x400c_0000, APB),      // HSTX: control
    (0x80, 0x5060_0000, AHB),      //       and FIFO
    (0x84, 0x4009_0000, APB),      // I2C0
    (0x88, 0x4009_8000, APB),      // I2C1
    (0x8c, 0x400a_8000, APB),      // PWM
    (0x90, 0x4008_0000, APB),      // SPI0
    (0x94, 0x4008_8000, APB),      // SPI1
    (0x98, 0x400b_0000, APB),      // TIMER0
    (0x9c, 0x400b_8000, APB),      // TIMER1
    (0xa0, 0x4007_0000, APB),      // UART0
    (0xa4, 0x4007_8000, APB),      // UART1
    (0xa8, 0x4012_0000, 0x2_0000), // OTP: control, and the four data aliases
    (0xac, 0x4016_0000, APB),      // TBMAN
    (0xb0, 0x4010_0000, APB),      // POWMAN
    (0xb4, 0x400f_0000, APB),      // TRNG
    (0xb8, 0x400f_8000, APB),      // SHA256
    (0xbc, 0x4000_8000, APB),      // SYSCFG
    (0xc0, 0x4001_0000, APB),      // CLOCKS
    (0xc4, 0x4004_8000, APB),      // XOSC
    (0xc8, 0x400e_8000, APB),      // ROSC
    (0xcc, 0x4005_0000, APB),      // PLL_SYS
    (0xd0, 0x4005_8000, APB),      // PLL_USB
    (0xd4, 0x4010_8000, APB),      // TICKS
    (0xd8, 0x400d_8000, APB),      // WATCHDOG
    (0xdc, 0x4001_8000, APB),      // RSM, which is PSM
    (0xe0, 0x400c_8000, APB),      // XIP_CTRL
    (0xe4, 0x400d_0000, APB),      // XIP_QMI
    (0xe8, 0x5050_0000, AHB),      // XIP_AUX
    // Not a register: "Boot RAM is hardwired for Secure access only"
    // (§10.6.2.3). `AC_FIXED_SECURE` stands for the register it lacks.
    (AC_FIXED_SECURE, 0x400e_0000, APB),
];
/// The pseudo-register of a destination that is Secure-only by construction.
const AC_FIXED_SECURE: u64 = u64::MAX;

/// The bus access register of the peripheral `FUNCSEL` = `funcsel` selects
/// on pin `pin` of `IO_BANK0` (`qspi` false) or `IO_QSPI` — datasheet
/// Tables 677 and 679 — or `None` for the SIO and for a function with no
/// peripheral behind it there.
fn function_register(qspi: bool, pin: u32, funcsel: u32) -> Option<u64> {
    let bit = 1u64 << pin;
    let uart = |unit: u32| 0xa0 + 4 * u64::from(unit);
    let uart_unit = |of: fn(u32, table::Uart) -> u64| {
        (0..2).find(|&unit| {
            [
                table::Uart::Tx,
                table::Uart::Rx,
                table::Uart::Cts,
                table::Uart::Rts,
            ]
            .iter()
            .any(|&signal| of(unit, signal) & bit != 0)
        })
    };
    if qspi {
        return match funcsel {
            // QMI: SCK, CS0n, SD0-SD3; nothing on DP and DM.
            0 if pin >= 2 => Some(0xe4),
            2 => uart_unit(table::qspi_uart).map(uart),
            3 => Some(0x84 + 4 * u64::from((pin / 2) % 2)),
            11 => uart_unit(table::qspi_uart_aux).map(uart),
            _ => None,
        };
    }
    match funcsel {
        0 if (12..=19).contains(&pin) => Some(0x80), // HSTX
        1 => Some(0x90 + 4 * u64::from((pin / 8) % 2)),
        2 => uart_unit(table::uart).map(uart),
        3 => Some(0x84 + 4 * u64::from((pin / 2) % 2)),
        4 => Some(0x8c),
        6 => Some(0x4c),
        7 => Some(0x50),
        8 => Some(0x54),
        9 => match pin {
            0 | 8 | 19 | 47 => Some(0xe4),   // QMI CS1n
            1..=5 => Some(0x58),             // TRACECLK, TRACEDATA
            12..=15 | 20..=25 => Some(0xc0), // CLOCK GPIN, GPOUT
            _ => None,
        },
        10 => Some(0x48), // USB VBUS and over-current
        11 => uart_unit(table::uart_aux).map(uart),
        _ => None,
    }
}

/// The bus access register of each `RESETS.RESET` bit's peripheral, ADC
/// (bit 0) to USBCTRL (28). JTAG has none, and is Secure.
const RESETS_REGISTERS: [Option<u64>; 29] = [
    Some(0x7c), // ADC
    Some(0x78), // BUSCTRL
    Some(0x44), // DMA
    Some(0x80), // HSTX
    Some(0x84), // I2C0
    Some(0x88), // I2C1
    Some(0x68), // IO_BANK0
    Some(0x6c), // IO_QSPI
    None,       // JTAG
    Some(0x70), // PADS_BANK0
    Some(0x74), // PADS_QSPI
    Some(0x4c), // PIO0
    Some(0x50), // PIO1
    Some(0x54), // PIO2
    Some(0xcc), // PLL_SYS
    Some(0xd0), // PLL_USB
    Some(0x8c), // PWM
    Some(0xb8), // SHA256
    Some(0x90), // SPI0
    Some(0x94), // SPI1
    Some(0xbc), // SYSCFG
    Some(0x60), // SYSINFO
    Some(0xac), // TBMAN
    Some(0x98), // TIMER0
    Some(0x9c), // TIMER1
    Some(0xb4), // TRNG
    Some(0xa0), // UART0
    Some(0xa4), // UART1
    Some(0x48), // USBCTRL
];

/// The bus access register of the peripheral behind each DMA request,
/// `DREQ_PIO0_TX0` (0) to `DREQ_SHA256` (54), in §12.6.4.1's numbering. The
/// XIP streaming FIFO and the QMI's direct-mode FIFOs (49–51) are reached
/// by the DMA through `XIP_AUX` ("fast AHB access to the streaming FIFO and
/// the QMI Direct Mode FIFOs", §4.4.6), which is the register taken for
/// them; `DREQ_CORESIGHT` (53) is the trace FIFO's.
const DREQ_REGISTERS: [u64; 55] = {
    let mut r = [0u64; 55];
    let mut n = 0;
    while n < 55 {
        r[n] = match n {
            0..=7 => 0x4c,   // PIO0
            8..=15 => 0x50,  // PIO1
            16..=23 => 0x54, // PIO2
            24 | 25 => 0x90, // SPI0
            26 | 27 => 0x94, // SPI1
            28 | 29 => 0xa0, // UART0
            30 | 31 => 0xa4, // UART1
            32..=43 => 0x8c, // PWM
            44 | 45 => 0x84, // I2C0
            46 | 47 => 0x88, // I2C1
            48 => 0x7c,      // ADC
            49..=51 => 0xe8, // XIP_AUX
            52 => 0x80,      // HSTX
            53 => 0x58,      // CORESIGHT_TRACE
            _ => 0xb8,       // SHA256
        };
        n += 1;
    }
    r
};

/// The least security level a bus access register's value admits, as a
/// DMA channel's `SECCFG_CHn` encodes one (NSU 0, NSP 1, SU 2, SP 3) — "the
/// least-set effective permission bit (ignoring SU when SP is clear, and
/// ignoring NSU when NSP is clear)", §10.6.2.2 — or 4 when none is set.
fn least_level(value: u32) -> u32 {
    let sp = value & AC_SP != 0;
    let nsp = value & AC_NSP != 0;
    [
        nsp && value & AC_NSU != 0,
        nsp,
        sp && value & AC_SU != 0,
        sp,
    ]
    .iter()
    .position(|&set| set)
    .map_or(4, |level| level as u32)
}

/// `SRAM0`: the first of the ten SRAM bus access registers.
const AC_SRAM0: u64 = 0x1c;
/// Where the SRAM is (§2.2.3): SRAM0-3 word-striped over 256 kB, SRAM4-7
/// likewise, then SRAM8 and SRAM9, 4 kB each.
const SRAM_BASE: u64 = 0x2000_0000;
/// The four destinations the SRAM's ten filters cover, as `(offset from
/// SRAM_BASE, length, first bank, banks)`: a group of four striped on
/// address bits 3:2 (§2.2.3, "always striped on bits 3:2"), or one bank.
const SRAM_GROUPS: [(u64, u64, usize, usize); 4] = [
    (0x0_0000, 0x4_0000, 0, 4),
    (0x4_0000, 0x4_0000, 4, 4),
    (0x8_0000, 0x1000, 8, 1),
    (0x8_1000, 0x1000, 9, 1),
];

/// What a bus access register's value admits (§10.6.2). `force_core1` is
/// `FORCE_CORE_NS.CORE1`; `who` says which masters the processors and the
/// DMA are, where the board told us.
fn masters_of(value: u32, force_core1: bool, who: &Who) -> Masters {
    let sp = value & AC_SP != 0;
    let nsp = value & AC_NSP != 0;
    let states = [
        (true, true, sp),
        (true, false, sp && value & AC_SU != 0),
        (false, true, nsp),
        (false, false, nsp && value & AC_NSU != 0),
    ];
    let mut masters = Masters::ALL;
    for (secure, privileged, admitted) in states {
        if !admitted {
            masters = masters.without_state(secure, privileged);
        }
    }
    if value & AC_DBG == 0 {
        masters = masters.without_debug();
    }
    let refused = [
        (who.cores[0], value & AC_CORE0 == 0),
        (who.cores[1], value & AC_CORE1 == 0),
        (who.dma, value & AC_DMA == 0),
    ];
    for (id, refuse) in refused {
        if refuse && id != RequesterId::ANONYMOUS {
            masters = masters.without_requester(id);
        }
    }
    // Core 1 made Non-secure is judged by the Non-secure bits at its own
    // privilege level (§10.6.2: "Privileged Arm software running in the
    // Secure domain on core 1, when FORCE_CORE_NS.CORE1 is set" is NSP).
    // Only where that answer differs from its own state's, so that a
    // destination open to everybody stays unfiltered.
    let differs = sp != nsp || states[1].2 != states[3].2;
    if force_core1
        && differs
        && value & AC_CORE1 != 0
        && who.cores[1] != RequesterId::ANONYMOUS
    {
        masters = masters.judging_non_secure(who.cores[1]);
    }
    masters
}

/// Which masters the board's processors and DMA controller are.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Who {
    cores: [RequesterId; 2],
    dma: RequesterId,
}

/// ACCESSCTRL's hold on the address space: derived state, a function of the
/// registers, never serialized.
#[derive(Debug, Default)]
struct Filters {
    /// The space the destinations are mapped in. Weak: the space holds this
    /// block's own region.
    space: Option<Weak<AddressSpace>>,
    /// How the scheduler is told a change is owed.
    handle: Option<LazyHandle>,
    who: Who,
    /// What was last applied, per entry of [`AC_PORTS`] and then per SRAM
    /// bank; empty before the first time.
    applied: Vec<Masters>,
    /// The pin banks `GPIO_NSMASK0/1` and `FORCE_CORE_NS` are pushed to:
    /// `IO_BANK0`'s and `IO_QSPI`'s.
    banks: Option<[Arc<PinBank>; 2]>,
    /// The reset controller's Non-secure view (§10.6.2.2).
    resets: Option<Arc<NsAccess>>,
    /// Which DMA channels each request reaches (§10.6.2.2).
    dreqs: Option<Arc<DreqSecurity>>,
    /// The mappings laid over the SRAM where its banks are filtered
    /// differently from one another ([`Registers::apply_sram`]).
    overlays: Vec<MappingId>,
}

/// A striped SRAM group whose four banks are filtered differently: each
/// word is judged by its own bank's filter (address bits 3:2), then read or
/// written in the store. Derived, like every filter: rebuilt from the
/// registers, never saved.
struct StripedSram {
    store: Arc<RamStore>,
    /// Where the group starts in the store.
    offset: u64,
    /// What each bank admits, by address bits 3:2.
    banks: [Masters; 4],
}

impl core::fmt::Debug for StripedSram {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("StripedSram")
            .field("offset", &self.offset)
            .field("banks", &self.banks)
            .finish_non_exhaustive()
    }
}

impl StripedSram {
    /// Whether every word `len` bytes from `offset` touch admits `attrs`.
    fn admits(&self, offset: u64, len: usize, attrs: MemAttrs) -> bool {
        let last = offset + len.max(1) as u64 - 1;
        // A transfer of more than four words touches every bank.
        if last / 4 - offset / 4 >= 3 {
            return self.banks.iter().all(|m| m.admits(attrs));
        }
        (offset / 4..=last / 4).all(|word| self.banks[(word & 3) as usize].admits(attrs))
    }
}

impl MemOps for StripedSram {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.admits(offset, dst.len(), attrs) {
            return Err(BusError::BadAccess);
        }
        self.store.read_at(self.offset + offset, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.admits(offset, src.len(), attrs) {
            return Err(BusError::BadAccess);
        }
        self.store.write_at(self.offset + offset, src)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
    }
}

// -- BUSCTRL -------------------------------------------------------------------

const BUS_PRIORITY: u64 = 0x00;
const BUS_PRIORITY_ACK: u64 = 0x04;
const BUS_PERFCTR_EN: u64 = 0x08;
/// `PERFCTR0`; then `PERFSEL0`, `PERFCTR1`, … alternate to `PERFSEL3` at `0x28`.
const BUS_PERFCTR0: u64 = 0x0c;
const BUS_PERFSEL3: u64 = 0x28;
/// `PERFSELn` out of reset: event 0x1f.
const BUS_PERFSEL_RESET: u32 = 0x1f;

// -- TBMAN ---------------------------------------------------------------------

const TBMAN_PLATFORM: u64 = 0x0;
const TBMAN_PLATFORM_ASIC: u32 = 1;

// -- GLITCH_DETECTOR -----------------------------------------------------------

const GD_ARM: u64 = 0x00;
const GD_DISARM: u64 = 0x04;
const GD_SENSITIVITY: u64 = 0x08;
const GD_LOCK: u64 = 0x0c;
const GD_TRIG_STATUS: u64 = 0x10;
const GD_TRIG_FORCE: u64 = 0x14;
/// `ARM` out of reset: "do not force the detectors to be armed".
const GD_ARM_NO: u32 = 0x5bad;

#[inline]
fn idx(offset: u64) -> usize {
    (offset / 4) as usize
}

/// Which of the four blocks an instance is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// `rp.accessctrl`.
    Accessctrl,
    /// `rp.busctrl`.
    Busctrl,
    /// `rp.tbman`.
    Tbman,
    /// `rp.glitch-detector`.
    GlitchDetector,
}

impl Kind {
    /// How many words the block's register file (and its snapshot) holds.
    fn words(self) -> usize {
        match self {
            Kind::Accessctrl => MAX_WORDS,
            Kind::Busctrl => idx(BUS_PERFSEL3) + 1,
            Kind::Tbman => 0,
            Kind::GlitchDetector => idx(GD_TRIG_STATUS) + 1,
        }
    }

    /// Whether `RESETS.RESET` has a bit for the block.
    fn resettable(self) -> bool {
        matches!(self, Kind::Busctrl | Kind::Tbman)
    }

    /// The register file out of reset.
    fn power_on(self) -> Words {
        let mut words = [0u32; MAX_WORDS];
        match self {
            Kind::Tbman => {}
            Kind::Accessctrl => {
                words[idx(AC_LOCK)] = AC_LOCK_DMA;
                Self::accessctrl_config_reset(&mut words);
            }
            Kind::Busctrl => {
                for sel in (BUS_PERFCTR0 + 4..=BUS_PERFSEL3).step_by(8) {
                    words[idx(sel)] = BUS_PERFSEL_RESET;
                }
            }
            Kind::GlitchDetector => words[idx(GD_ARM)] = GD_ARM_NO,
        }
        words
    }

    /// What `CFGRESET` does: everything but `LOCK` and `FORCE_CORE_NS`.
    fn accessctrl_config_reset(words: &mut Words) {
        words[idx(AC_GPIO_NSMASK0)] = 0;
        words[idx(AC_GPIO_NSMASK1)] = 0;
        let mut at = idx(AC_FIRST);
        for (count, value) in AC_RESETS {
            for word in &mut words[at..at + count] {
                *word = value;
            }
            at += count;
        }
    }

    /// The bits of the stored word at `offset` that exist, for a snapshot
    /// that must not smuggle in a value the register could never hold.
    fn mask(self, offset: u64) -> u32 {
        match (self, offset) {
            (Kind::Accessctrl, AC_LOCK) => 0xf,
            (Kind::Accessctrl, AC_FORCE_CORE_NS) => 0x2,
            (Kind::Accessctrl, AC_CFGRESET) => 0,
            (Kind::Accessctrl, AC_GPIO_NSMASK0) => 0xffff_ffff,
            (Kind::Accessctrl, AC_GPIO_NSMASK1) => 0xff00_ffff,
            (Kind::Accessctrl, _) => 0xff,
            (Kind::Busctrl, BUS_PRIORITY) => 0x1111,
            (Kind::Busctrl, BUS_PERFCTR_EN) => 0x1,
            (Kind::Busctrl, o) if o > BUS_PERFCTR0 && (o - BUS_PERFCTR0) % 8 == 4 => 0x7f,
            (Kind::Busctrl, _) => 0,
            (Kind::Tbman, _) => 0,
            (Kind::GlitchDetector, GD_ARM | GD_DISARM) => 0xffff,
            (Kind::GlitchDetector, GD_SENSITIVITY) => 0xff00_ffff,
            (Kind::GlitchDetector, GD_LOCK) => 0xff,
            (Kind::GlitchDetector, _) => 0xf,
        }
    }

    fn read(self, words: &Words, offset: u64) -> u32 {
        if idx(offset) >= MAX_WORDS {
            return 0;
        }
        let stored = words[idx(offset)];
        match (self, offset) {
            // Everything is powered up, except what is being held off.
            (Kind::Accessctrl, AC_LOCK) => stored | AC_LOCK_DMA,
            (Kind::Accessctrl, o) if o <= AC_LAST => stored,
            (Kind::Busctrl, BUS_PRIORITY_ACK) => 1,
            (Kind::Busctrl, o) if o <= BUS_PERFSEL3 => stored,
            (Kind::Tbman, TBMAN_PLATFORM) => TBMAN_PLATFORM_ASIC,
            (Kind::GlitchDetector, o) if o <= GD_TRIG_STATUS => stored,
            _ => 0,
        }
    }

    fn write(self, words: &mut Words, offset: u64, wdata: u32, op: AliasOp) -> MemResult {
        if idx(offset) >= MAX_WORDS {
            return Ok(());
        }
        let old = words[idx(offset)];
        // An ordinary read/write field.
        let plain = op.apply(old, wdata) & self.mask(offset);
        match (self, offset) {
            (Kind::Accessctrl, AC_GPIO_NSMASK0 | AC_GPIO_NSMASK1) => words[idx(offset)] = plain,
            (Kind::Accessctrl, o) if o <= AC_LAST => {
                if wdata >> 16 != AC_PASSWORD {
                    return Err(BusError::BadAccess);
                }
                match o {
                    // Write-one-once: a set bit cannot be cleared again.
                    AC_LOCK => words[idx(o)] = old | (plain & AC_LOCK_SETTABLE) | AC_LOCK_DMA,
                    AC_CFGRESET => {
                        // Self-clearing: the strobe is whatever the alias
                        // leaves in bit 0 of a register that always reads 0.
                        if op.apply(0, wdata) & 1 != 0 {
                            Self::accessctrl_config_reset(words);
                        }
                    }
                    _ => words[idx(o)] = plain,
                }
            }
            (Kind::Busctrl, BUS_PRIORITY | BUS_PERFCTR_EN) => words[idx(offset)] = plain,
            // PERFSELn; a write to PERFCTRn clears a counter that is already 0.
            (Kind::Busctrl, o) if o <= BUS_PERFSEL3 && self.mask(o) != 0 => words[idx(o)] = plain,
            (Kind::GlitchDetector, GD_ARM | GD_DISARM | GD_SENSITIVITY | GD_LOCK) => {
                if words[idx(GD_LOCK)] == 0 {
                    words[idx(offset)] = plain;
                }
            }
            // Write-one-to-clear: the ones written are the ones cleared,
            // whether they arrive plainly or through the CLR alias.
            (Kind::GlitchDetector, GD_TRIG_STATUS) => {
                if matches!(op, AliasOp::Write | AliasOp::Clear) {
                    words[idx(offset)] = old & !wdata;
                }
            }
            // A strobe: the CLR alias of a register that reads zero is zero.
            (Kind::GlitchDetector, GD_TRIG_FORCE) if !matches!(op, AliasOp::Clear) => {
                words[idx(GD_TRIG_STATUS)] |= wdata & 0xf;
            }
            _ => {}
        }
        Ok(())
    }
}

#[derive(Debug)]
struct Registers {
    kind: Kind,
    /// ACCESSCTRL only: hold writes to the datasheet's rules about who may
    /// make them (§10.6).
    enforce: bool,
    words: Mutex<Words>,
    /// The `RESETS` line, for the two kinds that have one.
    reset: ResetInput,
    /// ACCESSCTRL's `restart` input.
    strobes: Strobes,
    /// ACCESSCTRL's bus filters. A leaf: taken under `words` to read `who`,
    /// and never held across the space.
    filters: Mutex<Filters>,
    /// The filters were given a space to act on.
    bound: AtomicBool,
    /// The registers moved and the space has not been told.
    stale: AtomicBool,
    /// The tick the change is owed at: the next one after the write that
    /// made it, where its writer stood.
    owed_at: AtomicU64,
    /// The tick of its clock domain the block was last advanced to.
    tick: AtomicU64,
}

impl Registers {
    /// What every entry of [`AC_PORTS`] should admit now.
    fn wanted(&self) -> Vec<Masters> {
        let who = self.filters.lock().who;
        let words = self.words.lock();
        let force = words[idx(AC_FORCE_CORE_NS)] & AC_FORCE_CORE1 != 0;
        AC_PORTS
            .iter()
            .map(|(register, _, _)| match *register {
                AC_FIXED_SECURE => Masters::ALL.secure_only(),
                register => masters_of(words[idx(register)], force, &who),
            })
            .chain((0..10).map(|bank| masters_of(words[idx(AC_SRAM0) + bank], force, &who)))
            .collect()
    }

    /// Push `GPIO_NSMASK0/1` and `FORCE_CORE_NS` to the pin banks, which
    /// every block that filters by pin reads them from: the SIO, the IO and
    /// pad registers, the GPIO coprocessor (§10.6.1). Called with no lock
    /// held.
    fn push_security(&self) {
        let (who, banks, resets, dreqs) = {
            let filters = self.filters.lock();
            (
                filters.who,
                filters.banks.clone(),
                filters.resets.clone(),
                filters.dreqs.clone(),
            )
        };
        if let Some(dreqs) = dreqs {
            // A channel below a peripheral's least admitted level does not
            // see its requests (§10.6.2.2).
            let words = *self.words.lock();
            let mut below = [0u64; 4];
            for (n, register) in DREQ_REGISTERS.iter().enumerate() {
                let least = least_level(words[idx(*register)]);
                for (level, mask) in below.iter_mut().enumerate() {
                    if (level as u32) < least {
                        *mask |= 1 << n;
                    }
                }
            }
            dreqs.set(below);
        }
        if let Some(resets) = resets {
            // Each RESET bit is as Non-secure-accessible as its peripheral
            // (§10.6.2.2): NSP for privileged code, NSU too for the rest.
            let words = *self.words.lock();
            let (mut privileged, mut unprivileged) = (0u32, 0u32);
            for (bit, register) in RESETS_REGISTERS.iter().enumerate() {
                let Some(register) = register else { continue };
                let value = words[idx(*register)];
                if value & AC_NSP != 0 {
                    privileged |= 1 << bit;
                    if value & AC_NSU != 0 {
                        unprivileged |= 1 << bit;
                    }
                }
            }
            resets.set(privileged, unprivileged);
        }
        let Some([bank0, qspi]) = banks else {
            return;
        };
        let (mask0, mask1, force) = {
            let words = self.words.lock();
            (
                u64::from(words[idx(AC_GPIO_NSMASK0)]),
                u64::from(words[idx(AC_GPIO_NSMASK1)]),
                words[idx(AC_FORCE_CORE_NS)] & AC_FORCE_CORE1 != 0,
            )
        };
        let forced = if force {
            who.cores[1]
        } else {
            RequesterId::ANONYMOUS
        };
        // Per pin, the functions whose peripheral Non-secure code cannot
        // reach: no `NSP`, so no Non-secure access at all (§10.6.2.2).
        let denied = {
            let words = self.words.lock();
            [false, true].map(|q| {
                let mut denied = [0u32; MAX_PINS];
                for (pin, slot) in denied.iter_mut().enumerate() {
                    for funcsel in 0..32 {
                        if let Some(register) = function_register(q, pin as u32, funcsel)
                            && words[idx(register)] & AC_NSP == 0
                        {
                            *slot |= 1 << funcsel;
                        }
                    }
                }
                denied
            })
        };
        bank0.set_ns_functions(&denied[0]);
        qspi.set_ns_functions(&denied[1]);
        // The layout of the SIO's GPIO words: GPIO0-31; GPIO32-47 in the low
        // half of the second word, the QSPI bank's eight in its top byte.
        bank0.set_security(mask0 | (mask1 & 0xffff) << 32, forced);
        qspi.set_security(mask1 >> 24, forced);
    }

    /// Bring the space's filters into line with the registers: now if the
    /// space can be retopologised from here, and otherwise at the next
    /// instruction boundary. Called, with no lock held, after anything
    /// [`Registers::wanted`] reads has changed.
    ///
    /// From inside a register write the space is held by that very access,
    /// so the change is owed instead: `stale` is set, the scheduler is told
    /// this device has an event, the processor whose write it was stops at
    /// its next instruction boundary, and [`Device::advance_to`] runs this
    /// again with nothing in flight. [`qmi`](super::qmi) has the long form.
    ///
    /// `writer` is the master whose write this follows, when there is one:
    /// the change is owed where *it* stands
    /// ([`LazyHandle::writer_tick`]), which is where the scheduler ends its
    /// round. The block's own tick is where the round began, and an event
    /// there is one the writer has already passed.
    fn refresh(&self, writer: Option<RequesterId>) {
        if !self.bound.load(Ordering::Relaxed) {
            return;
        }
        let wanted = self.wanted();
        let (space, handle, current) = {
            let filters = self.filters.lock();
            (
                filters.space.as_ref().and_then(Weak::upgrade),
                filters.handle.clone(),
                filters.applied == wanted,
            )
        };
        if current {
            self.stale.store(false, Ordering::Relaxed);
            return;
        }
        let Some(space) = space else {
            return;
        };
        if self.apply(&space, &wanted) {
            self.filters.lock().applied = wanted;
            self.stale.store(false, Ordering::Relaxed);
        } else {
            // Where the writer stands and no later — a tick past that lets
            // it run one more instruction under the old filters before its
            // round ends (`rp.qmi` has the case that showed it) — but never
            // at or behind the block's own tick.
            let here = self.tick.load(Ordering::Relaxed);
            let at = handle
                .as_ref()
                .zip(writer)
                .and_then(|(handle, writer)| handle.writer_tick(writer.0))
                .map_or(here + 1, |tick| tick.max(here + 1));
            self.owed_at.store(at, Ordering::Relaxed);
            self.stale.store(true, Ordering::Relaxed);
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
    }

    /// Admit `wanted` to every mapping at a filtered destination.
    /// **Retopology**, by the try-lock: false when the space is in use,
    /// which from a register write it is.
    fn apply(&self, space: &AddressSpace, wanted: &[Masters]) -> bool {
        let Some(mut topo) = space.try_topology() else {
            return false;
        };
        let old = self
            .filters
            .lock()
            .applied
            .get(AC_PORTS.len()..)
            .map(<[Masters]>::to_vec);
        let sram: [Masters; 10] = core::array::from_fn(|bank| wanted[AC_PORTS.len() + bank]);
        if old.as_deref() != Some(&sram[..]) {
            let overlays = core::mem::take(&mut self.filters.lock().overlays);
            let overlays = Registers::apply_sram(&mut topo, &sram, overlays);
            self.filters.lock().overlays = overlays;
        }
        // Whatever the board mapped inside a destination's addresses is that
        // destination: a block, its aliases, a second region of the device.
        let placed: Vec<_> = topo
            .mappings()
            .filter_map(|(id, mapping)| {
                AC_PORTS
                    .iter()
                    .position(|(_, base, len)| {
                        mapping.base >= *base && mapping.end() <= base + len
                    })
                    .map(|port| (id, wanted[port]))
            })
            .collect();
        for (id, masters) in placed {
            // The only error is "not a mapping of this space", and the id
            // came from this space a moment ago.
            let _ = topo.admit(id, masters);
        }
        true
    }

    /// Filter the SRAM: `wanted` is what each of the ten banks admits, and
    /// `overlays` what was laid over the SRAM last time (taken away here).
    /// Returns what is laid over it now.
    ///
    /// The board maps the 520 kB as one RAM (`sram`), which is right while
    /// every bank admits the same masters — the ROM's reset value, fully
    /// open, and almost every image — and then this admits that mapping
    /// and lays nothing over it: memory nobody filters stays host memory.
    /// Otherwise the mapping is opened to everybody and each group whose
    /// filter is not open gets a mapping of its own one priority up, onto
    /// the same store: a window, filtered, where the group's banks agree;
    /// and where the four banks of a striped group differ — every fourth
    /// word belonging to a different bank — a region that asks the bank of
    /// each word it is handed ([`StripedSram`]), because that is what
    /// firmware can observe: a denied bank faults on its own words and no
    /// others. Memory behind a filter is not host memory, so code filtering
    /// a bank pays for each access to that bank.
    fn apply_sram(
        topo: &mut crate::core::space::TopologyGuard<'_>,
        wanted: &[Masters; 10],
        overlays: Vec<MappingId>,
    ) -> Vec<MappingId> {
        for id in &overlays {
            let _ = topo.unmap(*id);
        }
        let base = topo
            .mappings()
            .find(|(_, m)| {
                m.base == SRAM_BASE && matches!(m.region.kind(), RegionKind::Ram(_))
            })
            .map(|(id, m)| (id, Arc::clone(&m.region), m.priority, m.perms));
        let Some((id, region, priority, perms)) = base else {
            return Vec::new();
        };
        if wanted.iter().all(|m| *m == wanted[0]) {
            let _ = topo.admit(id, wanted[0]);
            return Vec::new();
        }
        let _ = topo.admit(id, Masters::ALL);
        let RegionKind::Ram(store) = region.kind() else {
            return Vec::new();
        };
        // A container, so that a window onto it is a fixed one (`rp.qmi`
        // does the same for the flash).
        let whole = Arc::new(Region::container(
            "accessctrl.sram",
            region.len(),
            vec![Mapping::new(Arc::clone(&region), 0)],
        ));
        let mut placed = Vec::new();
        for (offset, len, first, banks) in SRAM_GROUPS {
            if offset + len > region.len() {
                continue;
            }
            let group = &wanted[first..first + banks];
            let mapping = if group.iter().all(|m| *m == group[0]) {
                if group[0].is_all() {
                    continue;
                }
                let Ok(window) =
                    Region::alias("accessctrl.sram-bank", Arc::clone(&whole), offset, len)
                else {
                    continue;
                };
                Mapping::new(Arc::new(window), SRAM_BASE + offset).with_masters(group[0])
            } else {
                let striped = StripedSram {
                    store: Arc::clone(store),
                    offset,
                    banks: [group[0], group[1], group[2], group[3]],
                };
                Mapping::new(
                    Arc::new(Region::io("accessctrl.sram-striped", len, Arc::new(striped))),
                    SRAM_BASE + offset,
                )
            };
            if let Ok(id) = topo.map_with(
                mapping
                    .with_priority(priority.saturating_add(1))
                    .with_perms(perms),
            ) {
                placed.push(id);
            }
        }
        placed
    }

    /// `LOCK`'s bit for whoever is writing, or 0 for a master it has none
    /// for.
    fn lock_bit(who: &Who, attrs: MemAttrs) -> u32 {
        if attrs.debug {
            AC_LOCK_DEBUG
        } else if attrs.requester == RequesterId::ANONYMOUS {
            0
        } else if attrs.requester == who.cores[0] {
            AC_LOCK_CORE0
        } else if attrs.requester == who.cores[1] {
            AC_LOCK_CORE1
        } else {
            0
        }
    }

    /// An ACCESSCTRL write, held to §10.6's rules about who may make it.
    fn guarded_write(
        &self,
        words: &mut Words,
        offset: u64,
        wdata: u32,
        op: AliasOp,
        attrs: MemAttrs,
    ) -> MemResult {
        let who = self.filters.lock().who;
        // "Unprivileged writes, and writes from the DMA, return a bus
        // fault" — locked or not.
        let from_dma = who.dma != RequesterId::ANONYMOUS && attrs.requester == who.dma;
        if !attrs.debug && (from_dma || !attrs.privileged) {
            return Err(BusError::BadAccess);
        }
        // "Once a LOCK bit is written to 1, ACCESSCTRL silently ignores
        // writes from that master."
        if words[idx(AC_LOCK)] & Registers::lock_bit(&who, attrs) != 0 {
            return Ok(());
        }
        // Core 1 forced Non-secure writes as Non-secure code does.
        let forced = words[idx(AC_FORCE_CORE_NS)] & AC_FORCE_CORE1 != 0
            && who.cores[1] != RequesterId::ANONYMOUS
            && attrs.requester == who.cores[1];
        if attrs.debug || (attrs.secure && !forced) {
            return self.kind.write(words, offset, wdata, op);
        }
        // Non-secure, privileged: ignored, but for the `NSU` bit of a bus
        // access register whose `NSP` bit is set. The password still has
        // to be there.
        if (AC_FIRST..=AC_LAST).contains(&offset) {
            if wdata >> 16 != AC_PASSWORD {
                return Err(BusError::BadAccess);
            }
            let old = words[idx(offset)];
            if old & AC_NSP != 0 {
                let new = op.apply(old, wdata);
                words[idx(offset)] = (old & !AC_NSU) | (new & AC_NSU);
            }
        }
        Ok(())
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.words.lock() = self.kind.power_on();
    }
}

impl Strobed for Registers {
    /// The power-on state machine restarted the block's stage.
    fn strobe(&self, _which: u32) {
        *self.words.lock() = self.kind.power_on();
        self.refresh(None);
        self.push_security();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.kind.read(&self.words.lock(), offset))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let result = {
            let mut words = self.words.lock();
            if self.enforce {
                self.guarded_write(&mut words, offset, wdata, op, attrs)
            } else {
                self.kind.write(&mut words, offset, wdata, op)
            }
        };
        // With the lock released: the filters follow the registers.
        if result.is_ok() && !attrs.debug {
            self.refresh(Some(attrs.requester));
            self.push_security();
        }
        result
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

/// One of the RP2350's small system-control blocks.
#[derive(Debug)]
pub struct Sysctl {
    regs: Arc<Registers>,
    region: RegionRef,
    class: &'static DeviceClass,
    /// ACCESSCTRL: the objects `processors` and `dma` named, resolved to
    /// requester ids at bind.
    processors: Vec<String>,
    dma: Option<String>,
    /// ACCESSCTRL: the IO blocks whose pins `GPIO_NSMASK0/1` grant.
    bank0: Option<String>,
    qspi: Option<String>,
    /// ACCESSCTRL: the reset controller whose bits follow the filters.
    resets: Option<String>,
}

impl Sysctl {
    /// Validate `props` and build the `kind` block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property
    /// the class does not take was given — only `rp.accessctrl` takes any —
    /// or `processors` does not name exactly two.
    pub fn new(kind: Kind, props: &Props) -> Result<Sysctl> {
        let mut r = props.reader();
        let (mut enforce, mut processors, mut dma) = (false, Vec::new(), None);
        let (mut bank0, mut qspi, mut resets) = (None, None, None);
        if kind == Kind::Accessctrl {
            enforce = r.or("enforce", false)?;
            if let Some(list) = r.optional_list("processors")? {
                processors = list
                    .iter()
                    .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                    .collect::<Result<Vec<String>>>()?;
            }
            dma = r.optional_link("dma")?.map(|l| String::from(l.as_str()));
            bank0 = r.optional_link("bank0")?.map(|l| String::from(l.as_str()));
            qspi = r.optional_link("qspi")?.map(|l| String::from(l.as_str()));
            resets = r.optional_link("resets")?.map(|l| String::from(l.as_str()));
        }
        r.finish()?;
        if !processors.is_empty() && processors.len() != 2 {
            return Err(Error::Property(alloc::format!(
                "`processors` names {} processor(s); an RP2350 has two, and the CORE0 and \
                 CORE1 bits are theirs in that order",
                processors.len()
            )));
        }
        let mut dev = Sysctl::build(kind, enforce);
        dev.processors = processors;
        dev.dma = dma;
        dev.bank0 = bank0;
        dev.qspi = qspi;
        dev.resets = resets;
        Ok(dev)
    }

    /// ACCESSCTRL built by hand: every rule about who may write it enforced.
    #[must_use]
    pub fn enforcing() -> Sysctl {
        Sysctl::build(Kind::Accessctrl, true)
    }

    /// Say which masters the two processors and the DMA controller are, for
    /// the `CORE0`, `CORE1` and `DMA` bits and for `LOCK`. What
    /// [`Instance::bind`] does with `processors` and `dma`;
    /// [`RequesterId::ANONYMOUS`] is "not known", and that master is then
    /// never singled out.
    pub fn attach_masters(&self, cores: [RequesterId; 2], dma: RequesterId) {
        self.regs.filters.lock().who = Who { cores, dma };
        self.regs.refresh(None);
        self.regs.push_security();
    }

    /// Disconnect DMA channels from the requests of peripherals their
    /// level is below (§10.6.2.2): the controller's own [`DreqSecurity`].
    /// What [`Instance::bind`] does with `dma`, when it names an `rp.dma`.
    pub fn attach_dreqs(&self, dreqs: Arc<DreqSecurity>) {
        self.regs.filters.lock().dreqs = Some(dreqs);
        self.regs.push_security();
    }

    /// Make the reset controller's bits follow the filters: `RESETS`'s own
    /// [`NsAccess`]. What [`Instance::bind`] does with `resets`.
    pub fn attach_resets(&self, ns: Arc<NsAccess>) {
        self.regs.filters.lock().resets = Some(ns);
        self.regs.push_security();
    }

    /// Give ACCESSCTRL the two pin banks — `IO_BANK0`'s and `IO_QSPI`'s —
    /// whose Non-secure view `GPIO_NSMASK0/1` and `FORCE_CORE_NS` decide
    /// (§10.6.1). What [`Instance::bind`] does with `bank0` and `qspi`.
    /// Returns `false`, changing nothing, unless the banks have those shapes.
    pub fn attach_banks(&self, bank0: Arc<PinBank>, qspi: Arc<PinBank>) -> bool {
        if self.regs.kind != Kind::Accessctrl
            || bank0.shape().decoded != 48
            || qspi.shape().decoded != 8
        {
            return false;
        }
        self.regs.filters.lock().banks = Some([bank0, qspi]);
        self.regs.push_security();
        true
    }

    /// Give ACCESSCTRL the space its destinations are mapped in, so that its
    /// registers filter the bus (module docs). What [`Instance::bind`] does
    /// for an object that says `space =`. A no-op for the other four blocks.
    ///
    /// The filters are applied here if the space is free, and otherwise as
    /// soon as a scheduler has handed the device its [`LazyHandle`].
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        if self.regs.kind != Kind::Accessctrl {
            return;
        }
        self.regs.filters.lock().space = Some(Arc::downgrade(space));
        self.regs.bound.store(true, Ordering::Relaxed);
        self.regs.refresh(None);
    }

    /// Build the `kind` block directly — the route a test takes.
    #[must_use]
    pub fn with_kind(kind: Kind) -> Sysctl {
        Sysctl::build(kind, false)
    }

    fn build(kind: Kind, enforce: bool) -> Sysctl {
        let (class, name): (&'static DeviceClass, _) = match kind {
            Kind::Accessctrl => (&ACCESSCTRL, "accessctrl"),
            Kind::Busctrl => (&BUSCTRL, "busctrl"),
            Kind::Tbman => (&TBMAN, "tbman"),
            Kind::GlitchDetector => (&GLITCH_DETECTOR, "glitch-detector"),
        };
        let regs = Arc::new(Registers {
            kind,
            enforce,
            words: Mutex::with_rank(LockRank::DEVICE, kind.power_on()),
            reset: ResetInput::new(),
            strobes: Strobes::new(),
            filters: Mutex::with_rank(LockRank::LEAF, Filters::default()),
            bound: AtomicBool::new(false),
            stale: AtomicBool::new(false),
            owed_at: AtomicU64::new(0),
            tick: AtomicU64::new(0),
        });
        let region = Arc::new(Region::io(
            name,
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Sysctl {
            regs,
            region,
            class,
            processors: Vec::new(),
            dma: None,
            bank0: None,
            qspi: None,
            resets: None,
        }
    }

    /// Which block this instance is.
    #[must_use]
    pub fn kind(&self) -> Kind {
        self.regs.kind
    }
}

impl Device for Sysctl {
    fn class(&self) -> &'static DeviceClass {
        self.class
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.words.lock() = self.regs.kind.power_on();
        self.regs.refresh(None);
        self.regs.push_security();
    }

    fn after_load(&self) {
        // The filters are derived: a restored machine works them out again.
        self.regs.refresh(None);
        self.regs.push_security();
    }

    // The lazy contract, for one purpose: a retopology owed from inside a
    // register write is made at the next instruction boundary
    // (`Registers::refresh`). `next_event_tick` is `None` unless something
    // is owed, so the block costs the scheduler nothing.

    fn is_lazy(&self) -> bool {
        self.regs.bound.load(Ordering::Relaxed)
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.tick.fetch_max(tick, Ordering::Relaxed);
        if self.regs.stale.load(Ordering::Relaxed) {
            self.regs.refresh(None);
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        // Plain atomic loads: the scheduler asks under its own leaf lock.
        // Never at or behind the block's own tick, which is the one thing
        // an event tick may not be.
        self.regs.stale.load(Ordering::Relaxed).then(|| {
            let tick = self.regs.tick.load(Ordering::Relaxed);
            self.regs.owed_at.load(Ordering::Relaxed).max(tick + 1)
        })
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // A line in every processor's view of the round, which is what
        // lets an event this block takes on in the middle of one end the
        // round of the processor whose write it was: on a board whose two
        // cores share a crystal nothing else places the event at its writer
        // (`core::sched`, `LazySlot::places_writes_for`).
        handle.read_at_readers();
        self.regs.filters.lock().handle = Some(handle);
        self.regs.refresh(None);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let words = *self.regs.words.lock();
        for word in &words[..self.regs.kind.words()] {
            w.write_u32(*word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let kind = self.regs.kind;
        let mut words = kind.power_on();
        for (i, word) in words[..kind.words()].iter_mut().enumerate() {
            *word = r.read_u32()? & kind.mask(4 * i as u64);
        }
        *self.regs.words.lock() = words;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // The power-on state machine has a stage for ACCESSCTRL.
        if self.regs.kind == Kind::Accessctrl && port == resetin::RESTART_PIN {
            return Some(self.regs.strobes.sink(&self.regs, 0, sources));
        }
        // RESETS has a bit for BUSCTRL (1) and TBMAN (22) and none for the
        // other two.
        if !self.regs.kind.resettable() {
            return None;
        }
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Sysctl {
    /// # Errors
    ///
    /// If `processors` or `dma` names something this machine does not have.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if self.regs.kind != Kind::Accessctrl {
            return Ok(());
        }
        let mut who = Who::default();
        for (core, path) in self.processors.iter().enumerate() {
            who.cores[core] = ctx.peer(path)?.requester();
        }
        if let Some(path) = &self.dma {
            who.dma = ctx.peer(path)?.requester();
        }
        self.attach_masters(who.cores, who.dma);
        if let Some(path) = &self.dma
            && let Ok(dreqs) = ctx.export_as::<DreqSecurity>(path, DREQ_SECURITY)
        {
            self.attach_dreqs(dreqs);
        }
        if let (Some(bank0), Some(qspi)) = (&self.bank0, &self.qspi) {
            let banks = (
                ctx.export_as::<PinBank>(bank0, PIN_BANK)?,
                ctx.export_as::<PinBank>(qspi, PIN_BANK)?,
            );
            if !self.attach_banks(banks.0, banks.1) {
                return Err(Error::Config {
                    at: String::from(ctx.path()),
                    message: "`bank0` must name an `rp.io-bank0` and `qspi` an `rp.io-qspi`"
                        .to_string(),
                });
            }
        }
        if let Some(path) = &self.resets {
            let ns = ctx.export_as::<NsAccess>(path, RESETS_NS)?;
            self.attach_resets(ns);
        }
        // Optional: without `space =` the registers restrict nothing.
        if let Some(space) = ctx.space() {
            self.attach_space(space);
        }
        Ok(())
    }
}

/// The `rp.accessctrl` device class.
pub static ACCESSCTRL: DeviceClass = DeviceClass {
    name: "rp.accessctrl",
    version: STATE_VERSION,
    summary: "RP2350 access control: the registers, who may write them, and the bus filters \
              they program in front of every peripheral of the space it is given",
    properties: &[
        PropertySpec {
            name: "enforce",
            kind: ValueKind::Bool,
            required: false,
            summary: "hold writes to the block to the datasheet's rules: Secure privileged \
                      only, but for NSU bits from Non-secure privileged code; LOCK; no DMA \
                      (default false)",
        },
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the two cores, in order: whose accesses the CORE0 and CORE1 bits and \
                      LOCK are about",
        },
        PropertySpec {
            name: "dma",
            kind: ValueKind::Link,
            required: false,
            summary: "the DMA controller: whose accesses the DMA bits are about",
        },
        PropertySpec {
            name: "bank0",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 whose pins GPIO_NSMASK0/1 grant to Non-secure code",
        },
        PropertySpec {
            name: "qspi",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-qspi whose pins the top byte of GPIO_NSMASK1 grants",
        },
        PropertySpec {
            name: "resets",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.resets whose bits are Non-secure-accessible as their peripherals are",
        },
    ],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Accessctrl, props)?)),
};

/// The `rp.busctrl` device class.
pub static BUSCTRL: DeviceClass = DeviceClass {
    name: "rp.busctrl",
    version: STATE_VERSION,
    summary: "RP2350 bus control: BUS_PRIORITY storage, an immediate acknowledge, and \
              performance counters that stay zero",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Busctrl, props)?)),
};

/// The `rp.tbman` device class.
pub static TBMAN: DeviceClass = DeviceClass {
    name: "rp.tbman",
    version: STATE_VERSION,
    summary: "RP2350 testbench manager: PLATFORM reads ASIC",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Tbman, props)?)),
};

/// The `rp.glitch-detector` device class.
pub static GLITCH_DETECTOR: DeviceClass = DeviceClass {
    name: "rp.glitch-detector",
    version: STATE_VERSION,
    summary: "RP2350 glitch detector registers: storage with the LOCK rule; never triggers \
              unforced",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::GlitchDetector, props)?)),
};

/// Add the four classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    for class in [&ACCESSCTRL, &BUSCTRL, &TBMAN, &GLITCH_DETECTOR] {
        registry.add(class)?;
    }
    Ok(())
}

/// Bind the four classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(ACCESSCTRL.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Accessctrl, props)?))
    })?;
    bindings.bind(BUSCTRL.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Busctrl, props)?))
    })?;
    bindings.bind(TBMAN.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Tbman, props)?))
    })?;
    bindings.bind(GLITCH_DETECTOR.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::GlitchDetector, props)?))
    })
}

/// What the validator should know about the four classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(ACCESSCTRL.name)
            .region("")
            .region("regs")
            .port(resetin::RESTART_PIN, PortDir::In)
            .prop(PropSchema::new("enforce", ValueKind::Bool))
            .prop(PropSchema::new("processors", ValueKind::List))
            .prop(PropSchema::new("dma", ValueKind::Link))
            .prop(PropSchema::new("bank0", ValueKind::Link))
            .prop(PropSchema::new("qspi", ValueKind::Link))
            .prop(PropSchema::new("resets", ValueKind::Link)),
        resetin::port(ClassSchema::new(BUSCTRL.name).region("").region("regs")),
        resetin::port(ClassSchema::new(TBMAN.name).region("").region("regs")),
        ClassSchema::new(GLITCH_DETECTOR.name)
            .region("")
            .region("regs"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::pins::FUNCSEL_NULL;
    use crate::dev::rp2::resetin::testkit as line;

    #[test]
    fn the_resets_line_reaches_busctrl_and_tbman_and_no_other_kind() {
        for kind in [Kind::Accessctrl, Kind::GlitchDetector] {
            assert!(Sysctl::with_kind(kind).sink("reset", &[]).is_none());
        }
        let rd = |dev: &Sysctl, offset: u64| {
            let mut word = [0u8; 4];
            Aliased(Arc::clone(&dev.regs))
                .read(offset, &mut word, MemAttrs::DEFAULT)
                .unwrap();
            u32::from_le_bytes(word)
        };
        let wr = |dev: &Sysctl, offset: u64, value: u32| {
            Aliased(Arc::clone(&dev.regs))
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };

        let bus = Sysctl::with_kind(Kind::Busctrl);
        wr(&bus, BUS_PRIORITY, 0x1111);
        let pin = line::wire(&bus);
        // Held: deaf, and the registers are already back.
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 0);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::set(&pin, false);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 1);
        assert_eq!(rd(&bus, BUS_PERFCTR0 + 4), BUS_PERFSEL_RESET);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::pulse(&pin);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);

        let tbman = Sysctl::with_kind(Kind::Tbman);
        let pin = line::wire(&tbman);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), 0, "held in reset");
        line::set(&pin, false);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), TBMAN_PLATFORM_ASIC);
    }

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Sysctl, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn try_write(dev: &Sysctl, offset: u64, value: u32) -> MemResult {
        Aliased(Arc::clone(&dev.regs)).write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
    }

    fn write(dev: &Sysctl, offset: u64, value: u32) {
        try_write(dev, offset, value).unwrap();
    }

    #[test]
    fn accessctrl_reset_values() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0);
        // Spot checks against accessctrl.h, one per run of the table.
        for (offset, value) in [
            (0x14, 0xff), // ROM
            (0x40, 0xff), // SRAM9
            (0x44, 0xfc), // DMA
            (0x54, 0xfc), // PIO2
            (0x58, 0xb8), // CORESIGHT_TRACE
            (0x5c, 0xb8), // CORESIGHT_PERIPH
            (0x60, 0xff), // SYSINFO
            (0x64, 0xfc), // RESETS
            (0xa0, 0xfc), // UART0
            (0xac, 0xfc), // TBMAN
            (0xb0, 0xb8), // POWMAN
            (0xb4, 0xb8), // TRNG
            (0xb8, 0xf8), // SHA256
            (0xbc, 0xb8), // SYSCFG
            (0xe4, 0xb8), // XIP_QMI
            (0xe8, 0xf8), // XIP_AUX
        ] {
            assert_eq!(read(&dev, offset), value, "reset of {offset:#x}");
        }
        assert_eq!(read(&dev, 0xec), 0);
        assert_eq!(AC_RESETS.iter().map(|r| r.0).sum::<usize>(), 54);
    }

    #[test]
    fn accessctrl_needs_the_password_and_faults_without_it() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        // No password: a bus fault and no change, plainly or through an alias.
        assert_eq!(try_write(&dev, 0xa0, 0x0000_00ff), Err(BusError::BadAccess));
        assert_eq!(
            try_write(&dev, SET + 0xa0, 0xacc0_0003),
            Err(BusError::BadAccess)
        );
        assert_eq!(read(&dev, 0xa0), 0xfc);
        // A byte write is replicated and can never carry it.
        assert_eq!(
            Aliased(Arc::clone(&dev.regs)).write(0xa0, &[0xff], MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        // With it: only the low 8 bits exist.
        write(&dev, 0xa0, 0xacce_ffff);
        assert_eq!(read(&dev, 0xa0), 0xff);
        write(&dev, CLR + 0xa0, 0xacce_0003);
        assert_eq!(read(&dev, 0xa0), 0xfc);
        write(&dev, SET + 0xa0, 0xacce_0002);
        assert_eq!(read(&dev, 0xa0), 0xfe);
        write(&dev, XOR + 0xa0, 0xacce_00ff);
        assert_eq!(read(&dev, 0xa0), 0x01);
        // GPIO_NSMASK0/1 are the exception: no password, all 32 bits.
        write(&dev, AC_GPIO_NSMASK0, 0x1234_5678);
        write(&dev, AC_GPIO_NSMASK1, 0xffff_ffff);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0x1234_5678);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0xff00_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_ffff);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
    }

    /// Datasheet §10.6, with `enforce`: who may write the block.
    #[test]
    fn accessctrl_writes_are_for_secure_privileged_code() {
        let dev = Sysctl::build(Kind::Accessctrl, true);
        let block = Aliased(Arc::clone(&dev.regs));
        let put = |offset: u64, value: u32, secure: bool, privileged: bool| {
            let attrs = MemAttrs::DEFAULT
                .with_secure(secure)
                .with_privileged(privileged);
            block.write(offset, &value.to_le_bytes(), attrs)
        };
        // Secure, privileged: as ever.
        assert_eq!(put(0xa0, 0xacce_00fe, true, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Unprivileged, in either state: a bus fault and no change.
        assert_eq!(put(0xa0, 0xacce_0000, true, false), Err(BusError::BadAccess));
        assert_eq!(put(0xa0, 0xacce_0000, false, false), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Non-secure, privileged: only NSU moves, because NSP is set.
        assert_eq!(put(0xa0, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xff);
        assert_eq!(put(0xa0, 0xacce_0000, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // With NSP clear it does not.
        assert_eq!(put(0xa4, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa4), 0xfc);
        // And nothing else is Non-secure-writable.
        assert_eq!(put(AC_GPIO_NSMASK0, 0xffff_ffff, false, true), Ok(()));
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(put(AC_CFGRESET, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Reads are open to everyone.
        let mut buf = [0u8; 4];
        assert_eq!(block.read(0xa0, &mut buf, MemAttrs::DEFAULT), Ok(()));
        assert_eq!(u32::from_le_bytes(buf), 0xfe);
    }

    #[test]
    fn accessctrl_cfgreset_spares_lock_and_force_core_ns() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, 0x14, 0xacce_0000);
        write(&dev, 0xe8, 0xacce_0000);
        write(&dev, AC_GPIO_NSMASK0, 0xffff_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_0002);
        write(&dev, AC_LOCK, 0xacce_0002);
        // Without the password CFGRESET faults and resets nothing.
        assert_eq!(try_write(&dev, AC_CFGRESET, 1), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0x14), 0);
        // The boot ROM's first write.
        write(&dev, AC_CFGRESET, 0xacce_0001);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, 0x14), 0xff);
        assert_eq!(read(&dev, 0xe8), 0xf8);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
        assert_eq!(read(&dev, AC_LOCK), 0x6);
    }

    #[test]
    fn accessctrl_lock_bits_only_ever_set() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, AC_LOCK, 0xacce_0001);
        assert_eq!(read(&dev, AC_LOCK), 0x5);
        write(&dev, AC_LOCK, 0xacce_0008);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        write(&dev, CLR + AC_LOCK, 0xacce_000f);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
    }

    #[test]
    fn dma_channels_below_a_peripherals_least_level_lose_its_requests() {
        // §10.6.2.2, with the levels a `SECCFG_CHn` encodes: NSU 0, NSP 1,
        // SU 2, SP 3.
        assert_eq!(least_level(0xff), 0);
        assert_eq!(least_level(0xfc), 2, "SP and SU");
        assert_eq!(least_level(0xb8), 3, "SP alone");
        assert_eq!(least_level(0x01), 4, "NSU ignored without NSP");
        assert_eq!(least_level(0x06), 1, "SU ignored without SP");
        assert_eq!(least_level(0x00), 4, "nobody");
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        let dreqs = Arc::new(DreqSecurity::open());
        dev.attach_dreqs(Arc::clone(&dreqs));
        // At reset UART0 is Secure-only (SP, SU): a Secure channel sees
        // DREQ_UART0_TX, a Non-secure one does not; SHA-256 is SP alone.
        assert!(dreqs.connected(0x3, 28) && dreqs.connected(0x2, 28));
        assert!(!dreqs.connected(0x1, 28) && !dreqs.connected(0x0, 28));
        assert!(dreqs.connected(0x3, 54) && !dreqs.connected(0x2, 54));
        // UART0 opened to Non-secure privileged code: NSP channels too.
        write(&dev, 0xa0, 0xacce_00fe);
        assert!(dreqs.connected(0x1, 28) && dreqs.connected(0x1, 29));
        assert!(!dreqs.connected(0x0, 28));
        assert!(!dreqs.connected(0x1, 30), "UART1 is still Secure");
        // PWM opened to everyone: all twelve wrap requests, every level.
        write(&dev, 0x8c, 0xacce_00ff);
        assert!((32..44).all(|n| dreqs.connected(0x0, n)));
        // Timers and the permanent request have no peripheral.
        assert!(dreqs.connected(0x0, 0x3b) && dreqs.connected(0x0, 0x3f));
    }

    #[test]
    fn busctrl_acknowledges_at_once_and_counts_nothing() {
        let dev = Sysctl::with_kind(Kind::Busctrl);
        assert_eq!(read(&dev, BUS_PRIORITY), 0);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 0);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x1f);
        }
        for offset in (0..=0x2c).step_by(4) {
            write(&dev, offset, 0xffff_ffff);
        }
        assert_eq!(read(&dev, BUS_PRIORITY), 0x1111);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 1);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x7f);
        }
        assert_eq!(read(&dev, 0x2c), 0);
    }

    #[test]
    fn tbman_reports_an_asic() {
        let dev = Sysctl::with_kind(Kind::Tbman);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        write(&dev, TBMAN_PLATFORM, 0xffff_ffff);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        assert_eq!(read(&dev, 0x4), 0);
    }

    #[test]
    fn the_glitch_detector_stores_locks_and_only_triggers_when_forced() {
        let dev = Sysctl::with_kind(Kind::GlitchDetector);
        assert_eq!(read(&dev, GD_ARM), 0x5bad);
        for offset in [GD_DISARM, GD_SENSITIVITY, GD_LOCK, GD_TRIG_STATUS] {
            assert_eq!(read(&dev, offset), 0);
        }
        write(&dev, GD_ARM, 0xffff_0000);
        write(&dev, GD_DISARM, 0xffff_dcaf);
        write(&dev, GD_SENSITIVITY, 0xffff_ffff);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_DISARM), 0xdcaf);
        assert_eq!(read(&dev, GD_SENSITIVITY), 0xff00_ffff);
        // TRIG_FORCE sets TRIG_STATUS and reads zero; WC clears exactly the
        // bits written, plainly or through the CLR alias.
        write(&dev, GD_TRIG_FORCE, 0xff);
        assert_eq!(read(&dev, GD_TRIG_FORCE), 0);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xf);
        write(&dev, GD_TRIG_STATUS, 0x1);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xe);
        write(&dev, CLR + GD_TRIG_STATUS, 0x2);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        write(&dev, SET + GD_TRIG_STATUS, 0x4);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        // LOCK freezes the configuration, itself included.
        write(&dev, GD_LOCK, 0x1ff);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
        write(&dev, GD_ARM, 0x5bad);
        write(&dev, GD_LOCK, 0);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
    }

    #[test]
    fn snapshots_round_trip_to_identical_state() {
        for kind in [
            Kind::Accessctrl,
            Kind::Busctrl,
            Kind::Tbman,
            Kind::GlitchDetector,
        ] {
            let saved = Sysctl::with_kind(kind);
            // Disturb every register the block has, password included.
            for offset in (0..0xec).step_by(4) {
                let _ = try_write(&saved, offset, 0xacce_0055 ^ (offset as u32) << 8);
            }
            if kind == Kind::Accessctrl {
                write(&saved, AC_GPIO_NSMASK0, 0xdead_beef);
            }
            let restored = Sysctl::with_kind(kind);
            crate::dev::rp2::round_trip(&saved, &restored);
            let before = *saved.regs.words.lock();
            assert_eq!(before, *restored.regs.words.lock(), "{kind:?}");
            if kind != Kind::Tbman {
                assert_ne!(before, kind.power_on(), "{kind:?}");
            }
            Device::reset(&saved, ResetKind::Cold);
            assert_eq!(*saved.regs.words.lock(), kind.power_on(), "{kind:?}");
        }
    }

    // -- the bus filters -----------------------------------------------------

    use crate::core::space::AccessConstraints;
    use crate::core::value::Width;

    const UART0: u64 = 0x4007_0000;
    const TIMER0: u64 = 0x400b_0000;
    const POWMAN: u64 = 0x4010_0000;
    const BOOTRAM: u64 = 0x400e_0000;
    const OTP_DATA: u64 = 0x4013_0000;
    const AC_UART0: u64 = 0xa0;
    const AC_TIMER0: u64 = 0x98;
    const AC_POWMAN: u64 = 0xb0;
    const AC_OTP: u64 = 0xa8;
    const CORE0: RequesterId = RequesterId(11);
    const CORE1: RequesterId = RequesterId(12);
    const DMA: RequesterId = RequesterId(40);

    /// A peripheral that counts what reaches it.
    #[derive(Debug, Default)]
    struct Port(AtomicU64);

    impl MemOps for Port {
        fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            dst.fill(0);
            Ok(())
        }

        fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }

        fn constraints(&self) -> AccessConstraints {
            AccessConstraints::IO
        }
    }

    /// ACCESSCTRL over a space with a few of its destinations in it.
    struct Board {
        space: Arc<AddressSpace>,
        dev: Sysctl,
        uart: Arc<Port>,
    }

    fn board() -> Board {
        board_with(|_| {})
    }

    /// [`board`], with whatever `more` maps beside the peripherals mapped
    /// before ACCESSCTRL is given the space, as a machine file has it.
    fn board_with(more: impl FnOnce(&mut crate::core::space::TopologyGuard<'_>)) -> Board {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let dev = Sysctl::enforcing();
        let uart = Arc::new(Port::default());
        {
            let mut t = space.topology();
            more(&mut t);
            t.map(Region::io("uart0", 0x4000, uart.clone()), UART0)
                .unwrap();
            for base in [TIMER0, POWMAN, BOOTRAM, OTP_DATA, 0x4015_8000] {
                t.map(Region::io("port", 0x4000, Arc::new(Port::default())), base)
                    .unwrap();
            }
            t.map(Arc::clone(&dev.region), 0x4006_0000).unwrap();
        }
        dev.attach_masters([CORE0, CORE1], DMA);
        dev.attach_space(&space);
        Board { space, dev, uart }
    }

    const fn attrs(secure: bool, privileged: bool) -> MemAttrs {
        MemAttrs::DEFAULT
            .with_secure(secure)
            .with_privileged(privileged)
            .with_requester(CORE0)
    }
    const SP: MemAttrs = attrs(true, true);
    const SU: MemAttrs = attrs(true, false);
    const NSP: MemAttrs = attrs(false, true);
    const NSU: MemAttrs = attrs(false, false);

    impl Board {
        fn reaches(&self, addr: u64, attrs: MemAttrs) -> bool {
            self.space.read(addr, Width::U32, attrs).is_ok()
        }

        /// The four states, most privileged first.
        fn states(&self, addr: u64) -> [bool; 4] {
            [SP, SU, NSP, NSU].map(|a| self.reaches(addr, a))
        }

        /// A Secure, privileged write of a bus access register from core 0,
        /// outside any access — so the filters follow at once.
        fn set(&self, register: u64, value: u32) {
            Aliased(Arc::clone(&self.dev.regs))
                .write(register, &(0xacce_0000 | value).to_le_bytes(), SP)
                .unwrap();
        }
    }

    #[test]
    fn the_bus_filters_come_up_at_the_reset_permissions() {
        let b = board();
        // 0xfc: Secure only, from anybody.
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
        // 0xb8: Secure and privileged, and not the DMA.
        assert_eq!(b.states(POWMAN), [true, false, false, false]);
        assert!(!b.reaches(POWMAN, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(CORE1)));
        // The boot RAM is Secure-only with no register to say so.
        assert_eq!(b.states(BOOTRAM), [true, true, false, false]);
        // A destination with no register is not filtered, and neither is
        // ACCESSCTRL itself, which everybody may read.
        assert_eq!(b.states(0x4015_8000), [true; 4]);
        assert_eq!(b.states(0x4006_0000 + AC_UART0), [true; 4]);
        // A refused access never reached the peripheral.
        let before = b.uart.0.load(Ordering::Relaxed);
        assert_eq!(
            b.space.write(UART0, Width::U32, 0x55, NSP),
            Err(BusError::BadAccess)
        );
        assert_eq!(b.uart.0.load(Ordering::Relaxed), before);
    }

    #[test]
    fn a_bus_access_register_admits_exactly_what_its_bits_say() {
        let b = board();
        // The whole byte, one bit at a time below `SP` and `NSP`.
        b.set(AC_UART0, 0xff);
        assert_eq!(b.states(UART0), [true; 4]);
        b.set(AC_UART0, 0xfe);
        assert_eq!(b.states(UART0), [true, true, true, false]);
        b.set(AC_UART0, 0xfa);
        assert_eq!(b.states(UART0), [true, false, true, false]);
        // `SU` and `NSU` are in addition to `SP` and `NSP`.
        b.set(AC_UART0, 0xf5);
        assert_eq!(b.states(UART0), [false; 4]);
        b.set(AC_UART0, 0xf2);
        assert_eq!(b.states(UART0), [false, false, true, false]);
        // One register, one destination.
        assert_eq!(b.states(TIMER0), [true, true, false, false]);

        // The managers.
        b.set(AC_UART0, 0xff & !AC_CORE1);
        assert!(b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, SP.with_requester(CORE1)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        b.set(AC_UART0, 0xff & !(AC_CORE0 | AC_DMA));
        assert!(!b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, NSU.with_requester(DMA)));
        assert!(b.reaches(UART0, SU.with_requester(CORE1)));
        // The debugger has a bit, and is otherwise Secure and privileged.
        assert!(b.reaches(UART0, MemAttrs::DEBUG));
        b.set(AC_UART0, 0xff & !AC_DBG);
        assert!(!b.reaches(UART0, MemAttrs::DEBUG));
        assert!(b.reaches(UART0, SP));

        // OTP's register covers the control block and the data aliases.
        b.set(AC_OTP, 0xff);
        assert_eq!(b.states(OTP_DATA), [true; 4]);

        // CFGRESET puts the filters back with the registers.
        b.set(AC_CFGRESET, 1);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
    }

    /// The Non-secure side grants its own unprivileged code, and the filter
    /// follows that write too.
    #[test]
    fn non_secure_code_opens_its_peripheral_to_unprivileged_code() {
        let b = board();
        b.set(AC_TIMER0, 0xfe);
        assert_eq!(b.states(TIMER0), [true, true, true, false]);
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_0001u32.to_le_bytes(), NSP)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xff);
        assert_eq!(b.states(TIMER0), [true; 4]);
    }

    /// FORCE_CORE_NS keeps core 1 out of whatever Non-secure code is kept
    /// out of, whatever state core 1 says it is in.
    #[test]
    fn force_core_ns_shuts_core_1_out_of_secure_peripherals() {
        let b = board();
        let core1 = SP.with_requester(CORE1);
        assert!(b.reaches(UART0, core1));
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        assert!(!b.reaches(UART0, core1));
        assert!(b.reaches(UART0, SP), "core 0 is as it was");
        b.set(AC_UART0, 0xfe);
        assert!(b.reaches(UART0, core1), "granted to Non-secure, privileged");
        // And its writes to ACCESSCTRL are a Non-secure master's: ignored.
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_00ffu32.to_le_bytes(), core1)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xfc);
        // CFGRESET does not undo it.
        b.set(AC_CFGRESET, 1);
        assert!(!b.reaches(UART0, core1));
    }

    #[test]
    fn a_locked_master_is_ignored_and_the_dma_always_faults() {
        let b = board();
        let regs = Aliased(Arc::clone(&b.dev.regs));
        let put = |attrs: MemAttrs| regs.write(AC_UART0, &0xacce_00ffu32.to_le_bytes(), attrs);
        // The DMA may never write the block, at any level.
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        // Lock core 1 out: its write is taken without complaint and does
        // nothing, core 0's still lands.
        b.set(AC_LOCK, AC_LOCK_CORE1);
        assert_eq!(put(SP.with_requester(CORE1)), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        // An unprivileged write is still a fault, and so is the DMA's.
        assert_eq!(put(SU.with_requester(CORE1)), Err(BusError::BadAccess));
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(put(SP), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xff);
        // The debugger's bit is its own.
        b.set(AC_LOCK, AC_LOCK_DEBUG);
        b.set(AC_UART0, 0xfc);
        assert_eq!(put(MemAttrs::DEBUG), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
    }

    /// A write made through the space cannot retopologise it: the change is
    /// owed, the block asks for an event, and the next advance makes it.
    #[test]
    fn a_write_through_the_space_takes_effect_at_the_next_advance() {
        let b = board();
        assert!(Device::is_lazy(&b.dev));
        assert_eq!(Device::next_event_tick(&b.dev), None);
        {
            let view = b.space.view();
            view.write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
                .unwrap();
            // Still as it was while the access is in flight.
            assert!(view.read(UART0, Width::U32, NSU).is_err());
        }
        assert_eq!(Device::next_event_tick(&b.dev), Some(1));
        Device::advance_to(&b.dev, 5);
        assert_eq!(Device::next_event_tick(&b.dev), None);
        assert_eq!(b.states(UART0), [true; 4]);
        // A write that changes no filter owes nothing.
        b.space
            .write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
            .unwrap();
        assert_eq!(Device::next_event_tick(&b.dev), None);
    }

    /// The filters are derived state: a restored block applies what it was
    /// restored to, and a reset puts them back with the registers.
    #[test]
    fn the_filters_follow_a_restore_and_a_reset() {
        let saved = board();
        saved.set(AC_UART0, 0xff);
        saved.set(AC_POWMAN, 0xff);
        let restored = board();
        crate::dev::rp2::round_trip(&saved.dev, &restored.dev);
        assert_eq!(restored.states(UART0), [true; 4]);
        assert_eq!(restored.states(POWMAN), [true; 4]);

        Device::reset(&restored.dev, ResetKind::Warm);
        assert_eq!(restored.states(UART0), [true, true, false, false]);
        assert_eq!(restored.states(POWMAN), [true, false, false, false]);
    }

    /// FORCE_CORE_NS exactly (§10.6.2): core 1 privileged is judged by
    /// `NSP`, unprivileged by `NSP` and `NSU`, whatever state it is in.
    #[test]
    fn force_core_ns_judges_core_1_by_the_non_secure_bits() {
        let b = board();
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        // NSP only, no Secure bit: Secure core 1 reaches it, core 0 does not.
        b.set(AC_UART0, AC_NSP | AC_CORE0 | AC_CORE1 | AC_DMA | AC_DBG);
        assert!(b.reaches(UART0, SP.with_requester(CORE1)));
        assert!(b.reaches(UART0, NSP.with_requester(CORE1)));
        assert!(!b.reaches(UART0, SU.with_requester(CORE1)), "unprivileged needs NSU");
        assert!(!b.reaches(UART0, SP));
        b.set(AC_UART0, AC_NSP | AC_NSU | AC_CORE1);
        assert!(b.reaches(UART0, SU.with_requester(CORE1)));
        // An open destination stays unfiltered.
        b.set(AC_UART0, 0xff);
        assert_eq!(b.states(UART0), [true; 4]);
    }

    const ROM: u64 = 0x0000_0000;
    const XIP: u64 = 0x1000_0000;
    const SRAM: u64 = 0x2000_0000;
    const DPRAM: u64 = 0x5010_0000;
    const AC_ROM: u64 = 0x14;
    const AC_XIP_MAIN: u64 = 0x18;
    const AC_USBCTRL: u64 = 0x48;

    /// [`board`] with the memories: the ROM, a flash window, the SRAM as
    /// one RAM the way the catalog board maps it, the USB RAM.
    fn memory_board() -> (Board, Arc<RamStore>) {
        let store = Arc::new(RamStore::new(520 * 1024));
        let b = board_with(|t| {
            t.map(Region::ram("rom", Arc::new(RamStore::new(0x8000))), ROM)
                .unwrap();
            t.map(Region::ram("xip", Arc::new(RamStore::new(0x1000))), XIP)
                .unwrap();
            t.map(Region::ram("sram", Arc::clone(&store)), SRAM).unwrap();
            t.map(Region::ram("dpram", Arc::new(RamStore::new(0x1000))), DPRAM)
                .unwrap();
        });
        (b, store)
    }

    #[test]
    fn the_memories_are_filtered_and_open_ones_cost_nothing() {
        let (b, store) = memory_board();
        for addr in [ROM, XIP, SRAM, SRAM + 0x8_1ffc] {
            assert_eq!(b.states(addr), [true; 4]);
        }
        // Open: no filter at all on the RAM's mapping, so it is host memory.
        let t = b.space.topology();
        let sram = t.mappings().find(|(_, m)| m.base == SRAM).unwrap().0;
        assert_eq!(t.masters_of(sram), Some(Masters::ALL));
        drop(t);
        // The USB RAM is USBCTRL's, which resets Secure-only.
        assert_eq!(b.states(DPRAM), [true, true, false, false]);
        b.set(AC_USBCTRL, 0xff);
        assert_eq!(b.states(DPRAM), [true; 4]);
        // The ROM and XIP to Secure code only, XIP to no processor.
        b.set(AC_ROM, 0xfc);
        assert_eq!(b.states(ROM), [true, true, false, false]);
        b.set(AC_XIP_MAIN, 0xff & !(AC_CORE0 | AC_CORE1));
        assert!(!b.reaches(XIP, SP));
        assert!(b.reaches(XIP, SP.with_requester(DMA)));

        // Every SRAM bank alike: the one mapping is filtered.
        for bank in 0..10 {
            b.set(AC_SRAM0 + 4 * bank, 0xfc);
        }
        assert_eq!(b.states(SRAM + 0x4_0010), [true, true, false, false]);
        assert_eq!(b.space.topology().mappings().filter(|(_, m)| m.base >= SRAM && m.base < SRAM + 0x10_0000).count(), 1);
        for bank in 0..10 {
            b.set(AC_SRAM0 + 4 * bank, 0xff);
        }
        assert_eq!(b.states(SRAM + 0x4_0010), [true; 4]);

        // SRAM5 Secure-only: every fourth word of the second striped group,
        // from the second (address bits 3:2 = 1), and nothing else.
        b.set(AC_SRAM0 + 4 * 5, 0xfc);
        store.write_at(0x4_0014, &0x1234_5678u32.to_le_bytes()).unwrap();
        assert_eq!(b.states(SRAM + 0x4_0014), [true, true, false, false]);
        assert_eq!(b.states(SRAM + 0x4_0024), [true, true, false, false]);
        assert_eq!(b.states(SRAM + 0x4_0010), [true; 4]);
        assert_eq!(b.states(SRAM + 0x4_0018), [true; 4]);
        assert_eq!(b.states(SRAM + 0x0_0014), [true; 4], "SRAM1 is not SRAM5");
        assert_eq!(b.states(SRAM + 0x8_0000), [true; 4]);
        // The same store behind it.
        assert_eq!(b.space.read(SRAM + 0x4_0014, Width::U32, SP), Ok(0x1234_5678));
        b.space.write(SRAM + 0x4_0010, Width::U32, 0xabcd, NSU).unwrap();
        assert_eq!(store.read_value(0x4_0010, Width::U32, crate::core::Endian::Little), Ok(0xabcd));
        // A doubleword across the bank boundary asks both banks.
        assert!(b.space.read(SRAM + 0x4_0010, Width::U64, NSP).is_err());
        assert!(b.space.read(SRAM + 0x4_0010, Width::U64, SP).is_ok());
        // SRAM8 alone.
        b.set(AC_SRAM0 + 4 * 8, 0xb8);
        assert_eq!(b.states(SRAM + 0x8_0ffc), [true, false, false, false]);
        assert_eq!(b.states(SRAM + 0x8_1000), [true; 4]);
        // Opened again, nothing is laid over the SRAM any more.
        b.set(AC_CFGRESET, 1);
        assert_eq!(b.space.topology().mappings().filter(|(_, m)| m.base >= SRAM && m.base < SRAM + 0x10_0000).count(), 1);
        assert_eq!(b.states(SRAM + 0x4_0014), [true; 4]);
    }

    #[test]
    fn gpio_nsmask_and_force_core_ns_reach_the_pin_banks() {
        let b = board();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(!b.dev.attach_banks(Arc::clone(&qspi), Arc::clone(&bank0)));
        assert!(b.dev.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        // No password: the two mask registers are the exception.
        let regs = Aliased(Arc::clone(&b.dev.regs));
        regs.write(AC_GPIO_NSMASK0, &0x8000_0003u32.to_le_bytes(), SP)
            .unwrap();
        regs.write(AC_GPIO_NSMASK1, &0xc000_0005u32.to_le_bytes(), SP)
            .unwrap();
        assert_eq!(bank0.ns_mask(), 0x5_8000_0003);
        assert_eq!(qspi.ns_mask(), 0xc0);
        let core1 = SP.with_requester(CORE1);
        assert!(!bank0.non_secure(core1));
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        assert!(bank0.non_secure(core1) && qspi.non_secure(core1));
        assert!(!bank0.non_secure(SP));
        assert!(bank0.non_secure(NSU));
        b.set(AC_CFGRESET, 1);
        assert_eq!(bank0.ns_mask() | qspi.ns_mask(), 0);
        assert!(bank0.non_secure(core1), "CFGRESET spares FORCE_CORE_NS");
    }

    /// §10.6.2.2: a peripheral Non-secure code cannot reach is the null
    /// function on a Non-secure pin, and `RESETS` follows the filters.
    #[test]
    fn a_secure_peripheral_is_the_null_function_on_a_non_secure_pin() {
        use crate::dev::rp2::alias::RegBlock;
        use crate::dev::rp2::resets::{RESETS_NS, Resets};
        let b = board();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(b.dev.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        let resets = Resets::default();
        let Some(crate::core::device::Export::Opaque(ns)) = resets.export(RESETS_NS) else {
            panic!("the reset controller publishes its Non-secure view")
        };
        b.dev.attach_resets(ns.downcast::<NsAccess>().unwrap());
        let ctrl = |n: u64| bank0.read_reg(n * 8 + 4, SP).unwrap() & 0x1f;
        let select = |n: u64, f: u32| {
            bank0
                .write_reg(n * 8 + 4, f, AliasOp::Write, SP)
                .unwrap()
        };
        // GPIO0 on UART0 (F2) while it is Secure; then granted: nulled.
        select(0, 2);
        assert_eq!(ctrl(0), 2);
        let regs = Aliased(Arc::clone(&b.dev.regs));
        regs.write(AC_GPIO_NSMASK0, &1u32.to_le_bytes(), SP).unwrap();
        assert_eq!(ctrl(0), FUNCSEL_NULL);
        select(0, 2);
        assert_eq!(ctrl(0), FUNCSEL_NULL, "and cannot be selected again");
        select(0, 5);
        assert_eq!(ctrl(0), 5, "the SIO always can");
        // UART0 opened to Non-secure, privileged code: it can be selected,
        // and its RESETS bit is Non-secure code's.
        b.set(AC_UART0, 0xfe);
        select(0, 2);
        assert_eq!(ctrl(0), 2);
        let nsp_resets = |offset| {
            let mut w = [0u8; 4];
            resets_ops(&resets).read(offset, &mut w, NSP).unwrap();
            u32::from_le_bytes(w)
        };
        // UART0's bit, and SYSINFO's, open to everybody from reset.
        assert_eq!(nsp_resets(0), 1 << 26 | 1 << 21);
        let mut w = [0u8; 4];
        resets_ops(&resets).read(0, &mut w, NSU).unwrap();
        assert_eq!(u32::from_le_bytes(w), 1 << 21, "UART0 has no NSU");
        // A Non-secure write of zero releases those two alone.
        resets_ops(&resets)
            .write(0, &0u32.to_le_bytes(), NSP)
            .unwrap();
        resets_ops(&resets).read(0, &mut w, SP).unwrap();
        assert_eq!(u32::from_le_bytes(w), ((1 << 29) - 1) & !(1 << 26 | 1 << 21));
        // UART0 shut again: the selection goes to the null function.
        b.set(AC_UART0, 0xfc);
        assert_eq!(ctrl(0), FUNCSEL_NULL);
        // A pin Secure code keeps may select anything.
        select(1, 2);
        assert_eq!(ctrl(1), 2);
    }

    /// The register block behind `rp.resets`' region.
    fn resets_ops(resets: &crate::dev::rp2::resets::Resets) -> Arc<dyn MemOps> {
        let region = resets.region("").unwrap();
        let RegionKind::Io(ops) = region.kind() else {
            unreachable!("a register block")
        };
        Arc::clone(ops)
    }

    /// Without a space the registers are what they always were.
    #[test]
    fn without_a_space_nothing_is_lazy_and_nothing_is_filtered() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert!(!Device::is_lazy(&dev));
        write(&dev, AC_UART0, 0xacce_0000);
        assert_eq!(Device::next_event_tick(&dev), None);
        // And the other three blocks never are.
        let space = Arc::new(AddressSpace::new("mem", 32));
        let other = Sysctl::with_kind(Kind::Busctrl);
        other.attach_space(&space);
        assert!(!Device::is_lazy(&other));
    }
}
