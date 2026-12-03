//! The RP2350 single-cycle IO block (`SIO`, datasheet §3.1): the Secure and
//! the Non-secure SIO, at `0xd0000000` and its mirror at `0xd0020000`.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x000` | `CPUID` | 0 read by core 0, 1 read by core 1 |
//! | `0x004`, `0x008` | `GPIO_IN`, `GPIO_HI_IN` | the pins, after each one's input enable and `INOVER` |
//! | `0x010`–`0x02c` | `GPIO_OUT`, `GPIO_HI_OUT` and their `_SET`, `_CLR`, `_XOR` | output levels for pins on function 5 |
//! | `0x030`–`0x04c` | `GPIO_OE`, `GPIO_HI_OE` and their `_SET`, `_CLR`, `_XOR` | output enables |
//! | `0x050` | `FIFO_ST` | `VLD`, `RDY`, sticky `WOF` and `ROE`; any write clears the sticky two |
//! | `0x054`, `0x058` | `FIFO_WR`, `FIFO_RD` | this core's end of the two mailboxes |
//! | `0x05c` | `SPINLOCK_ST` | which of the 32 spinlocks are held |
//! | `0x080`, `0x0c0` | `INTERP0`, `INTERP1` | the two interpolators, one pair per core |
//! | `0x100 + 4n` | `SPINLOCKn` | read claims (`1 << n`, or 0 if held); any write releases |
//! | `0x180`–`0x18c` | `DOORBELL_OUT_SET/CLR`, `DOORBELL_IN_SET/CLR` | eight doorbell flags each way |
//! | `0x190` | `PERI_NONSEC` | per core: which bank each interpolator and the TMDS encoder answer in |
//! | `0x1a0` | `RISCV_SOFTIRQ` | set/clear flags, one per core, each driving `softirq<n>` — a Hazard3's `mip.msip` |
//! | `0x1a4`–`0x1bc` | `MTIME_CTRL`, `MTIME`, `MTIMEH`, `MTIMECMP`, `MTIMECMPH` | not here: [`rp.mtime`](super::mtime), mapped over them |
//! | `0x1c0`–`0x1e4` | `TMDS_CTRL`, `TMDS_WDATA`, `TMDS_PEEK_*`, `TMDS_POP_*` | `TMDS_CTRL` is storage; the rest read zero |
//!
//! # Two banks (§3.1.1)
//!
//! "Most hardware is duplicated between the two banks": the mailboxes with
//! their flags, the doorbells, the spinlocks and the interrupt outputs
//! (`fifo_irq_ns<n>` is `SIO_IRQ_FIFO_NS`, line 27; `bell_irq_ns<n>`
//! `SIO_IRQ_BELL_NS`, line 28). An access through region `regs` reaches the
//! bank its security attribute names — Arm Non-secure state and RISC-V
//! U-mode are Non-secure, and so is core 1 under `ACCESSCTRL.FORCE_CORE_NS`
//! (the pin banks carry that, [`PinBank::non_secure`]). Region `ns`, mapped
//! at `0xd0020000`, is Secure code's way into the Non-secure bank; a
//! Non-secure access there is a bus fault.
//!
//! Not duplicated: `CPUID` reads the same in both; the GPIO registers are
//! one set of words, which Non-secure code sees through
//! `ACCESSCTRL.GPIO_NSMASK0/1` — a pin not granted reads zero and ignores
//! writes, in every alias; `PERI_NONSEC`, `RISCV_SOFTIRQ` and the platform
//! timer exist only in the Secure bank and read zero in the other; each
//! core's interpolators and TMDS encoder answer in the bank its
//! `PERI_NONSEC` assigns them to, and an access from the other is a bus
//! error.
//!
//! **No atomic aliases.** The SIO is not an APB block and `+0x1000`…`+0x3000`
//! mean nothing here (§2.1.3); its `_SET`/`_CLR`/`_XOR` registers are its own.
//!
//! # Per core
//!
//! `CPUID`, the mailbox ends, the doorbells, the TMDS control and
//! the interpolators answer differently to each core. The accessing core is
//! [`MemAttrs::requester`], resolved against `processors = [cpu0, cpu1]` at
//! bind time exactly as `arm.a9mpcore` does; an access from anything else —
//! a debugger, a test — is core 0's. Without `processors` both cores read
//! `CPUID` 0 and the boot ROM cannot tell them apart.
//!
//! # GPIO
//!
//! `GPIO_HI_*` bits 0–15 are GPIO32–47 (absent on an RP2350A, as are bits
//! 30 and 31 of the low words: a bit with no pin stores nothing), bit 24 USB
//! DP, 25 USB DM, 26 QSPI SCK, 27 QSPI CSn, 28–31 QSPI SD0–SD3. The words
//! live in the two [`PinBank`]s — `bank0 = <rp.io-bank0>` and
//! `qspi = <rp.io-qspi>` — where the pin model that consumes them is
//! ([`pins`](super::pins)); every register here is a view, so a write from
//! either core is one critical section in the bank and none is lost.
//! Without the properties the block has banks of its own at their power-on
//! state: nothing sees its outputs, and `GPIO_HI_IN` reads QSPI CSn high
//! through its pull-up, which is what keeps the boot ROM off the BOOTSEL
//! path.
//!
//! **The GPIO coprocessor is not here.** pico-sdk on Arm reaches these same
//! registers through coprocessor 0 by default (`PICO_USE_GPIO_COPROCESSOR`).
//! That is `rp.gpioc` ([`gpioc`](super::gpioc)), which names this block with
//! `sio = <rp.sio>` and is handed a [`GpioPort`] — the [`SIO_GPIO`] export —
//! onto the same three words.
//!
//! # The mailboxes (§3.1.5)
//!
//! Two FIFOs, 32 bits wide and four deep, one each way. `fifo_irq0` and
//! `fifo_irq1` (`SIO_IRQ_FIFO`, NVIC line 25 on each core) are high while
//! that core's `VLD`, `ROE` or `WOF` is. A write to a full FIFO and a read
//! of an empty one change nothing but the sticky flag; the empty read
//! returns zero (the datasheet gives `FIFO_RD` no defined value then).
//!
//! # Not modelled, or storage
//!
//! * The RISC-V platform timer is a device of its own,
//!   [`rp.mtime`](super::mtime), mapped over `0x1a4`–`0x1bc`; this block
//!   decodes nothing there.
//! * The TMDS encoder: `TMDS_CTRL` stores, the symbol registers read zero.
//! * Erratum RP2350-E2 (A2 silicon: writes above `+0x180` release
//!   spinlocks). pico-sdk works around it with software spin locks
//!   (`PICO_USE_SW_SPIN_LOCKS`), so the hardware ones are rarely exercised.
//! * In blend mode, what a `POP` writes back to the accumulators: the
//!   datasheet says "the lane results", and this model writes the values the
//!   two lanes present (the alpha and the blend).
//!
//! # The interpolators (§3.1.10)
//!
//! Implemented from the datasheet's datapath: per lane a cross-input mux, a
//! right-rotate, a mask, an optional sign extension, an optional bypass
//! (`ADD_RAW`) and an add to that lane's base; a third result adding both
//! lanes to `BASE2`; `POP` feeding results back with an optional cross.
//! `INTERP0` has blend mode and `INTERP1` clamp mode.
//!
//! ```text
//! object sio "rp.sio" { processors = [cpu0, cpu1], bank0 = io_bank0, qspi = io_qspi }
//! map mem 0xd0000000 size 0x20000 = sio
//! map mem 0xd0020000 size 0x20000 = sio.ns
//! wire sio.fifo_irq0 -> cpu0.irq25
//! wire sio.fifo_irq1 -> cpu1.irq25
//! wire sio.bell_irq0 -> cpu0.irq26
//! wire sio.bell_irq1 -> cpu1.irq26
//! wire sio.fifo_irq_ns0 -> cpu0.irq27
//! wire sio.fifo_irq_ns1 -> cpu1.irq27
//! wire sio.bell_irq_ns0 -> cpu0.irq28
//! wire sio.bell_irq_ns1 -> cpu1.irq28
//! ```
//!
//! Sources: the RP2350 datasheet §3.1 and its register list §3.1.11;
//! pico-sdk `hardware/regs/sio.h` (BSD-3-Clause) for offsets and masks, and
//! `pico_multicore/multicore.c` for the launch handshake the tests replay;
//! pico-bootrom-rp2350 `arm8_bootrom_rt0.S` (BSD-3-Clause) for core 1's side
//! of it. No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::AliasOp;
use crate::dev::rp2::pins::{PIN_BANK, PinBank, SioWord};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.sio";
/// 2: the platform timer moved to `rp.mtime`. 3: the Non-secure bank, and
/// `PERI_NONSEC` per core.
const STATE_VERSION: u32 = 3;

/// How much each SIO window decodes: the one at `0xd0000000` up to the
/// Non-secure mirror at `0xd0020000`, and the mirror as much again. The
/// registers end at `0x1e8`; the rest reads zero.
pub const REGION_BYTES: u64 = 0x2_0000;

/// The export an `rp.sio` publishes its GPIO registers under: an
/// [`Export::Opaque`] holding a [`GpioPort`]. The GPIO coprocessor is the
/// consumer.
pub const SIO_GPIO: ExportId = ExportId(0x5211);

/// A second door onto an SIO's `GPIO_OUT`, `GPIO_OE` and `GPIO_IN`, each as
/// one 64-bit word with `GPIO_HI_*` in the top half — the shape the GPIO
/// coprocessor works in.
///
/// It holds no lock of its own; every call is one critical section in a pin
/// bank, taken and released inside the call.
#[derive(Debug, Clone)]
pub struct GpioPort {
    regs: Arc<Registers>,
}

impl GpioPort {
    /// `GPIO_OUT` (`oe` false) or `GPIO_OE` (true).
    #[must_use]
    pub fn read(&self, oe: bool) -> u64 {
        let word = if oe { SioWord::Oe } else { SioWord::Out };
        u64::from(self.regs.gpio_word(word, false))
            | u64::from(self.regs.gpio_word(word, true)) << 32
    }

    /// Write the bits of `GPIO_OUT` or `GPIO_OE` that `mask` selects through
    /// `op`. A half `mask` leaves alone is not written at all, so a plain
    /// write of the low word does not clear the high one.
    pub fn write(&self, oe: bool, op: AliasOp, mask: u64, value: u64) {
        let word = if oe { SioWord::Oe } else { SioWord::Out };
        if mask as u32 != 0 {
            self.regs
                .gpio_write_masked(word, false, op, (value & mask) as u32, mask as u32);
        }
        if (mask >> 32) as u32 != 0 {
            self.regs.gpio_write_masked(
                word,
                true,
                op,
                ((value & mask) >> 32) as u32,
                (mask >> 32) as u32,
            );
        }
    }

    /// The GPIOs `ACCESSCTRL.GPIO_NSMASK0/1` grant to Non-secure code, in
    /// the same 64-bit layout: what Non-secure code may see and change
    /// (§10.6.1).
    #[must_use]
    pub fn ns_mask(&self) -> u64 {
        u64::from(self.regs.gpio_visible(false, true))
            | u64::from(self.regs.gpio_visible(true, true)) << 32
    }

    /// `GPIO_IN` and `GPIO_HI_IN`.
    #[must_use]
    pub fn inputs(&self) -> u64 {
        self.inputs_as(RequesterId::ANONYMOUS)
    }

    /// `GPIO_IN` and `GPIO_HI_IN`, as the processor whose accesses carry
    /// `requester` reads them: a pin with a waveform on it that nobody
    /// observes is read at that processor's own instant
    /// ([`pins`](super::pins), "Waveforms").
    #[must_use]
    pub fn inputs_as(&self, requester: RequesterId) -> u64 {
        let attrs = MemAttrs {
            requester,
            ..MemAttrs::DEFAULT
        };
        u64::from(self.regs.gpio_in(false, attrs)) | u64::from(self.regs.gpio_in(true, attrs)) << 32
    }
}

const CPUID: u64 = 0x000;
const GPIO_IN: u64 = 0x004;
const GPIO_HI_IN: u64 = 0x008;
const GPIO_OUT: u64 = 0x010;
const GPIO_OE: u64 = 0x030;
const GPIO_END: u64 = 0x050;
const FIFO_ST: u64 = 0x050;
const FIFO_WR: u64 = 0x054;
const FIFO_RD: u64 = 0x058;
const SPINLOCK_ST: u64 = 0x05c;
const INTERP0: u64 = 0x080;
const SPINLOCK0: u64 = 0x100;
const DOORBELL_OUT_SET: u64 = 0x180;
const DOORBELL_OUT_CLR: u64 = 0x184;
const DOORBELL_IN_SET: u64 = 0x188;
const DOORBELL_IN_CLR: u64 = 0x18c;
const PERI_NONSEC: u64 = 0x190;
const RISCV_SOFTIRQ: u64 = 0x1a0;
const TMDS_CTRL: u64 = 0x1c0;
/// Past the last TMDS register, `TMDS_POP_DOUBLE_L2`.
const TMDS_END: u64 = 0x1e8;
const INTERP1: u64 = 0x0c0;

const FIFO_ST_VLD: u32 = 1 << 0;
const FIFO_ST_RDY: u32 = 1 << 1;
const FIFO_ST_WOF: u32 = 1 << 2;
const FIFO_ST_ROE: u32 = 1 << 3;

/// `GPIO_HI_*`'s implemented bits: GPIO32–47 and the eight QSPI-bank pins.
const GPIO_HI_MASK: u32 = 0xff00_ffff;
/// Where the QSPI bank's eight pins sit in `GPIO_HI_*`.
const GPIO_HI_QSPI_LSB: u32 = 24;

const PERI_NONSEC_MASK: u32 = 0x23;
const PERI_NONSEC_INTERP0: u32 = 1 << 0;
const PERI_NONSEC_INTERP1: u32 = 1 << 1;
const PERI_NONSEC_TMDS: u32 = 1 << 5;
/// `TMDS_CTRL` less its self-clearing `CLEAR_BALANCE`.
const TMDS_CTRL_MASK: u32 = 0x0f9f_ffff;

const CTRL_SIGNED: u32 = 1 << 15;
const CTRL_CROSS_INPUT: u32 = 1 << 16;
const CTRL_CROSS_RESULT: u32 = 1 << 17;
const CTRL_ADD_RAW: u32 = 1 << 18;
const CTRL_FORCE_MSB_LSB: u32 = 19;
const CTRL_BLEND: u32 = 1 << 21;
const CTRL_CLAMP: u32 = 1 << 22;
const CTRL_OVERF0: u32 = 1 << 23;
const CTRL_OVERF1: u32 = 1 << 24;
const CTRL_OVERF: u32 = 1 << 25;
/// What both lanes' control registers store: shift, mask, `SIGNED`, the
/// crosses, `ADD_RAW`, `FORCE_MSB`.
const CTRL_LANE_MASK: u32 = 0x001f_ffff;

/// The output pins, in `outs` order: the Secure SIO's FIFO and doorbell
/// interrupts, the soft interrupt, the Non-secure SIO's two.
const PIN_NAMES: [&str; 5] = ["fifo_irq", "bell_irq", "softirq", "fifo_irq_ns", "bell_irq_ns"];
const OUTPUTS: usize = PIN_NAMES.len() * 2;

/// One mailbox: four words, first in first out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Fifo {
    words: [u32; Fifo::DEPTH],
    head: u8,
    len: u8,
}

impl Fifo {
    /// §3.1.5: "Each FIFO is 32 bits wide and four entries deep."
    const DEPTH: usize = 4;

    fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn is_full(&self) -> bool {
        usize::from(self.len) == Fifo::DEPTH
    }

    fn push(&mut self, word: u32) -> bool {
        if self.is_full() {
            return false;
        }
        let tail = (usize::from(self.head) + usize::from(self.len)) % Fifo::DEPTH;
        self.words[tail] = word;
        self.len += 1;
        true
    }

    fn pop(&mut self) -> Option<u32> {
        if self.is_empty() {
            return None;
        }
        let word = self.words[usize::from(self.head)];
        self.head = ((usize::from(self.head) + 1) % Fifo::DEPTH) as u8;
        self.len -= 1;
        Some(word)
    }
}

/// One interpolator's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Interp {
    accum: [u32; 2],
    base: [u32; 3],
    ctrl: [u32; 2],
}

/// What an interpolator's combinational datapath is producing.
#[derive(Debug, Clone, Copy)]
struct Results {
    /// The two lane results as the processor reads them, before `FORCE_MSB`.
    lane: [u32; 2],
    /// `BASE2` plus the lanes.
    full: u32,
    /// Each lane's shifted, masked, sign-extended value.
    raw: [u32; 2],
    /// Whether bits above each lane's mask were set.
    overf: [bool; 2],
}

impl Interp {
    /// Evaluate the datapath. `index` is which interpolator this is: blend
    /// mode exists on `INTERP0` and clamp mode on `INTERP1`.
    fn eval(&self, index: usize) -> Results {
        let mut raw = [0u32; 2];
        let mut unsigned = [0u32; 2];
        let mut overf = [false; 2];
        let mut lane = [0u32; 2];
        for i in 0..2 {
            let ctrl = self.ctrl[i];
            let shift = ctrl & 31;
            let lsb = (ctrl >> 5) & 31;
            let msb = (ctrl >> 10) & 31;
            let input = if ctrl & CTRL_CROSS_INPUT != 0 {
                self.accum[1 - i]
            } else {
                self.accum[i]
            };
            // "SHIFT: Right-rotate applied to accumulator before masking."
            let rotated = input.rotate_right(shift);
            let mask = if msb >= lsb {
                (u32::MAX >> (31 - msb)) & (u32::MAX << lsb)
            } else {
                0
            };
            unsigned[i] = rotated & mask;
            raw[i] = unsigned[i];
            if msb < 31 {
                overf[i] = rotated >> (msb + 1) != 0;
                if ctrl & CTRL_SIGNED != 0 && unsigned[i] >> msb & 1 != 0 {
                    raw[i] |= u32::MAX << (msb + 1);
                }
            }
            // `ADD_RAW` bypasses the shift and mask, not the cross-input mux.
            let addend = if ctrl & CTRL_ADD_RAW != 0 {
                input
            } else {
                raw[i]
            };
            lane[i] = self.base[i].wrapping_add(addend);
        }
        let mut full = self.base[2].wrapping_add(raw[0]).wrapping_add(raw[1]);
        if index == 0 && self.ctrl[0] & CTRL_BLEND != 0 {
            // §3.1.10.2: x0 + alpha * (x1 - x0), alpha the 8 LSBs of lane 1's
            // shift-and-mask value, as a fraction of 256.
            let alpha = i64::from(unsigned[1] & 0xff);
            let widen = |base: u32| {
                if self.ctrl[1] & CTRL_SIGNED != 0 {
                    i64::from(base as i32)
                } else {
                    i64::from(base)
                }
            };
            let (x0, x1) = (widen(self.base[0]), widen(self.base[1]));
            lane[0] = alpha as u32;
            lane[1] = (x0 + ((alpha * (x1 - x0)) >> 8)) as u32;
            full = self.base[2].wrapping_add(raw[0]);
        } else if index == 1 && self.ctrl[0] & CTRL_CLAMP != 0 {
            // §3.1.10.3: the lane value between BASE0 and BASE1, no addition.
            let (value, low, high) = (raw[0], self.base[0], self.base[1]);
            let (below, above) = if self.ctrl[0] & CTRL_SIGNED != 0 {
                ((value as i32) < (low as i32), (value as i32) > (high as i32))
            } else {
                (value < low, value > high)
            };
            lane[0] = if below {
                low
            } else if above {
                high
            } else {
                value
            };
        }
        Results {
            lane,
            full,
            raw,
            overf,
        }
    }

    /// `POP`: write the lane results back to the accumulators.
    fn pop(&mut self, results: &Results) {
        for i in 0..2 {
            self.accum[i] = if self.ctrl[i] & CTRL_CROSS_RESULT != 0 {
                results.lane[1 - i]
            } else {
                results.lane[i]
            };
        }
    }

    fn read(&mut self, index: usize, reg: u64, debug: bool) -> u32 {
        let force = |ctrl: u32| ((ctrl >> CTRL_FORCE_MSB_LSB) & 3) << 28;
        match reg {
            0 | 1 => self.accum[reg as usize],
            2..=4 => self.base[reg as usize - 2],
            // POP_LANE0, POP_LANE1, POP_FULL, then the three PEEKs.
            5..=10 => {
                let results = self.eval(index);
                let which = (reg - 5) % 3;
                if reg < 8 && !debug {
                    self.pop(&results);
                }
                match which {
                    0 => results.lane[0] | force(self.ctrl[0]),
                    1 => results.lane[1] | force(self.ctrl[1]),
                    _ => results.full,
                }
            }
            11 => {
                let results = self.eval(index);
                let mut ctrl = self.ctrl[0];
                if results.overf[0] {
                    ctrl |= CTRL_OVERF0 | CTRL_OVERF;
                }
                if results.overf[1] {
                    ctrl |= CTRL_OVERF1 | CTRL_OVERF;
                }
                ctrl
            }
            12 => self.ctrl[1],
            // ACCUMn_ADD: "Reading yields lane n's raw shift and mask value".
            13 | 14 => self.eval(index).raw[reg as usize - 13],
            _ => 0,
        }
    }

    fn write(&mut self, index: usize, reg: u64, value: u32) {
        match reg {
            0 | 1 => self.accum[reg as usize] = value,
            2..=4 => self.base[reg as usize - 2] = value,
            11 => {
                let mode = if index == 0 { CTRL_BLEND } else { CTRL_CLAMP };
                self.ctrl[0] = value & (CTRL_LANE_MASK | mode);
            }
            12 => self.ctrl[1] = value & CTRL_LANE_MASK,
            13 | 14 => {
                let accum = &mut self.accum[reg as usize - 13];
                *accum = accum.wrapping_add(value & 0x00ff_ffff);
            }
            15 => {
                // BASE_1AND0: each half sign-extended by its lane's SIGNED —
                // or, in blend mode, both by lane 1's (§3.1.10.2).
                let blend = index == 0 && self.ctrl[0] & CTRL_BLEND != 0;
                let signed1 = self.ctrl[1] & CTRL_SIGNED != 0;
                let signed0 = if blend {
                    signed1
                } else {
                    self.ctrl[0] & CTRL_SIGNED != 0
                };
                let extend = |half: u16, signed: bool| {
                    if signed {
                        i32::from(half as i16) as u32
                    } else {
                        u32::from(half)
                    }
                };
                self.base[0] = extend(value as u16, signed0);
                self.base[1] = extend((value >> 16) as u16, signed1);
            }
            _ => {}
        }
    }
}

/// What the Secure and the Non-secure SIO each have a copy of (§3.1.1):
/// "Mailbox FIFOs, Doorbell registers, Interrupt outputs to processors,
/// Spinlocks".
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Bank {
    /// `fifo[c]` is the one core `c` writes and the other core reads.
    fifo: [Fifo; 2],
    roe: [bool; 2],
    wof: [bool; 2],
    spinlocks: u32,
    /// `doorbell[c]` is the flags raised *for* core `c`.
    doorbell: [u8; 2],
}

/// Which bank: the Secure one, or the Non-secure one.
const SECURE: usize = 0;
const NON_SECURE: usize = 1;

/// Everything a snapshot carries, bar the GPIO words (which are the banks').
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `bank[SECURE]` and `bank[NON_SECURE]`.
    bank: [Bank; 2],
    /// `PERI_NONSEC`, per core ("This register is per-core").
    peri_nonsec: [u32; 2],
    softirq: u32,
    tmds_ctrl: [u32; 2],
    /// `interp[core][index]`.
    interp: [[Interp; 2]; 2],
}

impl Bank {
    fn fifo_st(&self, cpu: usize) -> u32 {
        let mut st = 0;
        if !self.fifo[1 - cpu].is_empty() {
            st |= FIFO_ST_VLD;
        }
        if !self.fifo[cpu].is_full() {
            st |= FIFO_ST_RDY;
        }
        if self.wof[cpu] {
            st |= FIFO_ST_WOF;
        }
        if self.roe[cpu] {
            st |= FIFO_ST_ROE;
        }
        st
    }
}

impl State {
    fn power_on() -> State {
        State {
            bank: [Bank::default(); 2],
            peri_nonsec: [0; 2],
            softirq: 0,
            tmds_ctrl: [0; 2],
            interp: [[Interp::default(); 2]; 2],
        }
    }

    /// The outputs, in `outs` order: each kind for core 0, then core 1.
    fn levels(&self) -> [bool; OUTPUTS] {
        let mut levels = [false; OUTPUTS];
        for cpu in 0..2 {
            for (kind, bank) in [(0, SECURE), (3, NON_SECURE)] {
                let b = &self.bank[bank];
                levels[kind * 2 + cpu] =
                    b.fifo_st(cpu) & (FIFO_ST_VLD | FIFO_ST_WOF | FIFO_ST_ROE) != 0;
                levels[(kind + 1) * 2 + cpu] = b.doorbell[cpu] != 0;
            }
            // "The register has a single bit per hart, which asserts the soft
            // IRQ interrupt to that hart" (datasheet §3.8.4.2.1).
            levels[4 + cpu] = self.softirq & (1 << cpu) != 0;
        }
        levels
    }
}

#[derive(Debug)]
struct Inner {
    state: State,
    /// What each output was last told; `None` forces a drive.
    driven: [Option<bool>; OUTPUTS],
}

/// The two banks the GPIO registers are a view of.
#[derive(Debug, Clone)]
struct Banks {
    bank0: Arc<PinBank>,
    qspi: Arc<PinBank>,
}

struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    inner: Mutex<Inner>,
    outs: Mutex<[Option<WireSource>; OUTPUTS]>,
    /// Which requester each core answers for.
    owners: [AtomicU32; 2],
    /// A leaf: cloned out and released before a bank is called.
    banks: Mutex<Banks>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.inner.try_lock() {
            Some(inner) => s.field("state", &inner.state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl Registers {
    /// Which core an access came from — `arm.gic`'s rule.
    fn cpu_of(&self, attrs: MemAttrs) -> usize {
        let id = attrs.requester.0;
        if id == RequesterId::ANONYMOUS.0 {
            return 0;
        }
        self.owners
            .iter()
            .position(|owner| owner.load(Ordering::Relaxed) == id)
            .unwrap_or(0)
    }

    fn banks(&self) -> Banks {
        self.banks.lock().clone()
    }

    /// Run `f` on the state, then drive whichever outputs it moved — after
    /// the lock is released.
    fn with<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        let mut todo = [None; OUTPUTS];
        let result = {
            let mut inner = self.inner.lock();
            let result = f(&mut inner.state);
            let levels = inner.state.levels();
            for (i, level) in levels.into_iter().enumerate() {
                if inner.driven[i] != Some(level) {
                    inner.driven[i] = Some(level);
                    todo[i] = Some(level);
                }
            }
            result
        };
        if todo.iter().any(Option::is_some) {
            let outs = self.outs.lock().clone();
            for (out, level) in outs.iter().zip(todo) {
                if let (Some(out), Some(level)) = (out, level) {
                    out.set(Level::from_bool(level));
                }
            }
        }
        result
    }

    // -- GPIO --------------------------------------------------------------

    /// One of the SIO's four 32-bit GPIO words: `hi` selects `GPIO_HI_*`.
    fn gpio_word(&self, word: SioWord, hi: bool) -> u32 {
        let banks = self.banks();
        let get = |bank: &PinBank| match word {
            SioWord::Out => bank.sio_out(),
            SioWord::Oe => bank.sio_oe(),
        };
        if hi {
            ((get(&banks.bank0) >> 32) as u32 & 0xffff)
                | ((get(&banks.qspi) as u32) << GPIO_HI_QSPI_LSB)
        } else {
            get(&banks.bank0) as u32
        }
    }

    fn gpio_write(&self, word: SioWord, hi: bool, op: AliasOp, value: u32) {
        self.gpio_write_masked(word, hi, op, value, u32::MAX);
    }

    /// [`gpio_write`](Self::gpio_write) confined to the bits in `mask`.
    fn gpio_write_masked(&self, word: SioWord, hi: bool, op: AliasOp, value: u32, mask: u32) {
        let banks = self.banks();
        if hi {
            let mask = mask & GPIO_HI_MASK;
            let value = value & mask;
            if mask & 0xffff != 0 {
                banks.bank0.sio_write(
                    word,
                    op,
                    u64::from(mask & 0xffff) << 32,
                    u64::from(value & 0xffff) << 32,
                );
            }
            if mask >> GPIO_HI_QSPI_LSB != 0 {
                banks.qspi.sio_write(
                    word,
                    op,
                    u64::from(mask >> GPIO_HI_QSPI_LSB),
                    u64::from(value >> GPIO_HI_QSPI_LSB),
                );
            }
        } else {
            banks
                .bank0
                .sio_write(word, op, u64::from(mask), u64::from(value & mask));
        }
    }

    fn gpio_in(&self, hi: bool, attrs: MemAttrs) -> u32 {
        let banks = self.banks();
        if hi {
            ((banks.bank0.inputs(attrs) >> 32) as u32 & 0xffff)
                | ((banks.qspi.inputs(attrs) as u32) << GPIO_HI_QSPI_LSB)
        } else {
            banks.bank0.inputs(attrs) as u32
        }
    }

    /// The GPIO bits of one 32-bit SIO word an access with these attributes
    /// may see and change: all of them for Secure code; for Non-secure code
    /// the ones `GPIO_NSMASK0` (`hi` false) or `GPIO_NSMASK1` grants
    /// (§3.1.3: "Writes ... from a Non-secure context have no effect. Reads
    /// from a Non-secure context return zeroes").
    fn gpio_visible(&self, hi: bool, ns: bool) -> u32 {
        if !ns {
            return u32::MAX;
        }
        let banks = self.banks();
        if hi {
            ((banks.bank0.ns_mask() >> 32) as u32 & 0xffff)
                | ((banks.qspi.ns_mask() as u32) << GPIO_HI_QSPI_LSB)
        } else {
            banks.bank0.ns_mask() as u32
        }
    }

    /// Whether an access through the window at `0xd0000000` is to the
    /// Non-secure bank: "accesses from the Arm Non-secure state, or RISC-V
    /// User mode, will access the Non-secure SIO bank" (§3.1.1) — and, by
    /// `FORCE_CORE_NS`, core 1's.
    fn non_secure(&self, attrs: MemAttrs) -> bool {
        self.banks.lock().bank0.non_secure(attrs)
    }

    // -- the register file -------------------------------------------------

    /// Whether `cpu`'s interpolator or TMDS encoder at `offset` belongs to
    /// the bank `bank` (`PERI_NONSEC`), for an offset that is one of them.
    /// "Attempting to access one of these peripherals from the Secure SIO
    /// when it is attached to the Non-secure SIO, or vice versa, will
    /// generate a bus error."
    fn attached(state: &State, cpu: usize, offset: u64, bank: usize) -> bool {
        let bit = match offset {
            INTERP0..INTERP1 => PERI_NONSEC_INTERP0,
            INTERP1..SPINLOCK0 => PERI_NONSEC_INTERP1,
            _ => PERI_NONSEC_TMDS,
        };
        (state.peri_nonsec[cpu] & bit != 0) == (bank == NON_SECURE)
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs, bank: usize) -> core::result::Result<u32, BusError> {
        let cpu = self.cpu_of(attrs);
        let debug = attrs.debug;
        let ns = bank == NON_SECURE;
        Ok(match offset {
            CPUID => cpu as u32,
            GPIO_IN => self.gpio_in(false, attrs) & self.gpio_visible(false, ns),
            GPIO_HI_IN => self.gpio_in(true, attrs) & self.gpio_visible(true, ns),
            GPIO_OUT..GPIO_END => {
                let (word, base) = if offset < GPIO_OE {
                    (SioWord::Out, GPIO_OUT)
                } else {
                    (SioWord::Oe, GPIO_OE)
                };
                let slot = (offset - base) / 4;
                // The `_SET`, `_CLR` and `_XOR` twins are write-only.
                if slot < 2 {
                    self.gpio_word(word, slot == 1) & self.gpio_visible(slot == 1, ns)
                } else {
                    0
                }
            }
            FIFO_ST => self.with(|s| s.bank[bank].fifo_st(cpu)),
            FIFO_RD => self.with(|s| {
                let b = &mut s.bank[bank];
                if debug {
                    let fifo = b.fifo[1 - cpu];
                    return fifo.words[usize::from(fifo.head)] * u32::from(!fifo.is_empty());
                }
                b.fifo[1 - cpu].pop().unwrap_or_else(|| {
                    b.roe[cpu] = true;
                    0
                })
            }),
            SPINLOCK_ST => self.with(|s| s.bank[bank].spinlocks),
            INTERP0..SPINLOCK0 => {
                let index = ((offset - INTERP0) / 0x40) as usize;
                let reg = (offset - INTERP0) % 0x40 / 4;
                self.with(|s| {
                    if !Registers::attached(s, cpu, offset, bank) {
                        return Err(BusError::BadAccess);
                    }
                    Ok(s.interp[cpu][index].read(index, reg, debug))
                })?
            }
            SPINLOCK0..DOORBELL_OUT_SET => {
                let bit = 1u32 << ((offset - SPINLOCK0) / 4);
                self.with(|s| {
                    let b = &mut s.bank[bank];
                    if b.spinlocks & bit != 0 {
                        return 0;
                    }
                    if !debug {
                        b.spinlocks |= bit;
                    }
                    bit
                })
            }
            DOORBELL_OUT_SET | DOORBELL_OUT_CLR => {
                self.with(|s| u32::from(s.bank[bank].doorbell[1 - cpu]))
            }
            DOORBELL_IN_SET | DOORBELL_IN_CLR => {
                self.with(|s| u32::from(s.bank[bank].doorbell[cpu]))
            }
            // "only present on the Secure SIO"; the soft interrupt is a
            // Machine-mode one.
            PERI_NONSEC if !ns => self.with(|s| s.peri_nonsec[cpu]),
            // The flags read back in both the SET and the CLR positions.
            RISCV_SOFTIRQ if !ns => self.with(|s| s.softirq | s.softirq << 8),
            TMDS_CTRL..TMDS_END => self.with(|s| {
                if !Registers::attached(s, cpu, offset, bank) {
                    return Err(BusError::BadAccess);
                }
                Ok(if offset == TMDS_CTRL {
                    s.tmds_ctrl[cpu]
                } else {
                    0
                })
            })?,
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, value: u32, attrs: MemAttrs, bank: usize) -> MemResult {
        let cpu = self.cpu_of(attrs);
        let ns = bank == NON_SECURE;
        match offset {
            GPIO_OUT..GPIO_END => {
                let (word, base) = if offset < GPIO_OE {
                    (SioWord::Out, GPIO_OUT)
                } else {
                    (SioWord::Oe, GPIO_OE)
                };
                let slot = (offset - base) / 4;
                let op = match slot / 2 {
                    0 => AliasOp::Write,
                    1 => AliasOp::Set,
                    2 => AliasOp::Clear,
                    _ => AliasOp::Xor,
                };
                let hi = slot & 1 == 1;
                self.gpio_write_masked(word, hi, op, value, self.gpio_visible(hi, ns));
            }
            // "To clear the ROE and WOF flags, write any value to FIFO_ST."
            FIFO_ST => self.with(|s| {
                s.bank[bank].roe[cpu] = false;
                s.bank[bank].wof[cpu] = false;
            }),
            FIFO_WR => self.with(|s| {
                let b = &mut s.bank[bank];
                if !b.fifo[cpu].push(value) {
                    b.wof[cpu] = true;
                }
            }),
            INTERP0..SPINLOCK0 => {
                let index = ((offset - INTERP0) / 0x40) as usize;
                let reg = (offset - INTERP0) % 0x40 / 4;
                self.with(|s| {
                    if !Registers::attached(s, cpu, offset, bank) {
                        return Err(BusError::BadAccess);
                    }
                    s.interp[cpu][index].write(index, reg, value);
                    Ok(())
                })?;
            }
            SPINLOCK0..DOORBELL_OUT_SET => {
                let bit = 1u32 << ((offset - SPINLOCK0) / 4);
                self.with(|s| s.bank[bank].spinlocks &= !bit);
            }
            DOORBELL_OUT_SET => self.with(|s| s.bank[bank].doorbell[1 - cpu] |= value as u8),
            DOORBELL_OUT_CLR => self.with(|s| s.bank[bank].doorbell[1 - cpu] &= !(value as u8)),
            DOORBELL_IN_SET => self.with(|s| s.bank[bank].doorbell[cpu] |= value as u8),
            DOORBELL_IN_CLR => self.with(|s| s.bank[bank].doorbell[cpu] &= !(value as u8)),
            PERI_NONSEC if !ns => self.with(|s| s.peri_nonsec[cpu] = value & PERI_NONSEC_MASK),
            RISCV_SOFTIRQ if !ns => self.with(|s| {
                s.softirq = (s.softirq | (value & 3)) & !((value >> 8) & 3);
            }),
            TMDS_CTRL..TMDS_END => self.with(|s| {
                if !Registers::attached(s, cpu, offset, bank) {
                    return Err(BusError::BadAccess);
                }
                if offset == TMDS_CTRL {
                    s.tmds_ctrl[cpu] = value & TMDS_CTRL_MASK;
                }
                Ok(())
            })?,
            _ => {}
        }
        Ok(())
    }

    /// A read through one of the two windows: `mirror` is the one at
    /// `0xd0020000`.
    fn read_window(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs, mirror: bool) -> MemResult {
        let bank = self.bank_for(attrs, mirror)?;
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let bytes = self.read_reg(offset & !3, attrs, bank)?.to_le_bytes();
        dst.copy_from_slice(&bytes[lane..lane + dst.len()]);
        Ok(())
    }

    fn write_window(&self, offset: u64, src: &[u8], attrs: MemAttrs, mirror: bool) -> MemResult {
        let bank = self.bank_for(attrs, mirror)?;
        // §2.1.5, as for every other register block: a narrow write is
        // replicated across the data bus and lands on the whole register.
        let value = match *src {
            [a] => u32::from_le_bytes([a, a, a, a]),
            [a, b] => u32::from_le_bytes([a, b, a, b]),
            [a, b, c, d] => u32::from_le_bytes([a, b, c, d]),
            _ => return Err(BusError::BadAccess),
        };
        self.write_reg(offset & !3, value, attrs, bank)
    }

    /// Which bank an access reaches. The mirror is Secure code's way to the
    /// Non-secure bank; "Attempting to access this address range from
    /// Non-secure code will generate a bus fault."
    fn bank_for(&self, attrs: MemAttrs, mirror: bool) -> core::result::Result<usize, BusError> {
        match (mirror, self.non_secure(attrs)) {
            (true, true) => Err(BusError::BadAccess),
            (true, false) | (false, true) => Ok(NON_SECURE),
            (false, false) => Ok(SECURE),
        }
    }
}

/// The Non-secure SIO as Secure code sees it, at `0xd0020000`
/// (`SIO_NONSEC_BASE`): region `ns`.
struct Mirror(Arc<Registers>);

impl fmt::Debug for Mirror {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Mirror")
    }
}

impl MemOps for Mirror {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.0.read_window(offset, dst, attrs, true)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.0.write_window(offset, src, attrs, true)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.read_window(offset, dst, attrs, false)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.write_window(offset, src, attrs, false)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The RP2350 SIO block.
#[derive(Debug)]
pub struct Sio {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The Non-secure mirror, region `ns`.
    mirror: RegionRef,
    /// The machine-file paths of the two cores, in core order.
    processors: Vec<String>,
    bank0: Option<String>,
    qspi: Option<String>,
}

impl Sio {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a `processors` list that does not name
    /// exactly two cores, or a property this class does not know.
    pub fn new(props: &Props) -> Result<Sio> {
        let mut r = props.reader();
        let processors = match r.optional_list("processors")? {
            Some(items) => items
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<String>>>()?,
            None => Vec::new(),
        };
        let bank0 = r.optional_link("bank0")?.map(|l| String::from(l.as_str()));
        let qspi = r.optional_link("qspi")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        if !processors.is_empty() && processors.len() != 2 {
            return Err(Error::Property(format!(
                "`processors` names {} processor(s); an RP2350 has two, and `CPUID` is how the \
                 boot ROM tells them apart",
                processors.len()
            )));
        }
        Ok(Sio {
            processors,
            bank0,
            qspi,
            ..Sio::default()
        })
    }

    /// Say that `requester`'s accesses are core `cpu`'s. Returns `false` for
    /// a core this block does not have, or a requester the other core
    /// already answers for.
    pub fn attach_processor(&self, cpu: usize, requester: RequesterId) -> bool {
        if cpu >= 2 || requester == RequesterId::ANONYMOUS {
            return false;
        }
        if self.regs.owners[1 - cpu].load(Ordering::Relaxed) == requester.0 {
            return false;
        }
        self.regs.owners[cpu].store(requester.0, Ordering::Relaxed);
        true
    }

    /// Make the GPIO registers a view of these two banks. Returns `false`,
    /// changing nothing, unless `bank0` is an `IO_BANK0` bank and `qspi` an
    /// `IO_QSPI` one.
    pub fn attach_banks(&self, bank0: Arc<PinBank>, qspi: Arc<PinBank>) -> bool {
        if bank0.shape().decoded != 48 || qspi.shape().decoded != 8 {
            return false;
        }
        *self.regs.banks.lock() = Banks { bank0, qspi };
        true
    }

    /// Read `GPIO_OUT` (`oe` false) or `GPIO_OE` (true) as one 64-bit word,
    /// `GPIO_HI_*` in the top half — the shape the GPIO coprocessor reads.
    #[must_use]
    pub fn gpio_read(&self, oe: bool) -> u64 {
        let word = if oe { SioWord::Oe } else { SioWord::Out };
        u64::from(self.regs.gpio_word(word, false))
            | u64::from(self.regs.gpio_word(word, true)) << 32
    }

    /// Write `GPIO_OUT` or `GPIO_OE` as one 64-bit word through `op`.
    pub fn gpio_write(&self, oe: bool, op: AliasOp, value: u64) {
        let word = if oe { SioWord::Oe } else { SioWord::Out };
        self.regs.gpio_write(word, false, op, value as u32);
        self.regs.gpio_write(word, true, op, (value >> 32) as u32);
    }

    /// `GPIO_IN` and `GPIO_HI_IN` as one 64-bit word.
    #[must_use]
    pub fn gpio_in(&self) -> u64 {
        u64::from(self.regs.gpio_in(false, MemAttrs::DEFAULT))
            | u64::from(self.regs.gpio_in(true, MemAttrs::DEFAULT)) << 32
    }

    /// The GPIO registers as the GPIO coprocessor reaches them: what this
    /// block publishes as [`SIO_GPIO`].
    #[must_use]
    pub fn gpio_port(&self) -> GpioPort {
        GpioPort {
            regs: Arc::clone(&self.regs),
        }
    }

    /// Which output a port name is: `fifo_irq<n>`, `bell_irq<n>`,
    /// or `softirq<n>`.
    fn pin(port: &str) -> Option<usize> {
        PIN_NAMES
            .iter()
            .enumerate()
            .find_map(|(kind, name)| Some(kind * 2 + port_index(port, name, 2)? as usize))
    }
}

impl Default for Sio {
    fn default() -> Sio {
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            inner: Mutex::with_rank(
                LockRank::DEVICE,
                Inner {
                    state: State::power_on(),
                    driven: [None; OUTPUTS],
                },
            ),
            outs: Mutex::with_rank(LockRank::LEAF, [const { None }; OUTPUTS]),
            owners: [
                AtomicU32::new(RequesterId::ANONYMOUS.0),
                AtomicU32::new(RequesterId::ANONYMOUS.0),
            ],
            banks: Mutex::with_rank(
                LockRank::LEAF,
                Banks {
                    bank0: PinBank::bank0(super::io_bank0::RP2350A_PINS),
                    qspi: PinBank::qspi(),
                },
            ),
        });
        let region = Arc::new(Region::io(
            "sio",
            REGION_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let mirror = Arc::new(Region::io(
            "sio.ns",
            REGION_BYTES,
            Arc::new(Mirror(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Sio {
            regs,
            region,
            mirror,
            processors: Vec::new(),
            bank0: None,
            qspi: None,
        }
    }
}

impl Strobed for Registers {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, _which: u32) {
        self.with(|s| *s = State::power_on());
        for word in [SioWord::Out, SioWord::Oe] {
            for hi in [false, true] {
                self.gpio_write(word, hi, AliasOp::Write, 0);
            }
        }
    }
}

impl Device for Sio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.with(|s| *s = State::power_on());
        for oe in [false, true] {
            self.gpio_write(oe, AliasOp::Write, 0);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.inner.lock().state;
        for bank in state.bank {
            for fifo in bank.fifo {
                for word in fifo.words {
                    w.write_u32(word)?;
                }
                w.write_u8(fifo.head)?;
                w.write_u8(fifo.len)?;
            }
            for cpu in 0..2 {
                w.write_bool(bank.roe[cpu])?;
                w.write_bool(bank.wof[cpu])?;
                w.write_u8(bank.doorbell[cpu])?;
            }
            w.write_u32(bank.spinlocks)?;
        }
        for cpu in 0..2 {
            w.write_u32(state.tmds_ctrl[cpu])?;
            w.write_u32(state.peri_nonsec[cpu])?;
            for interp in state.interp[cpu] {
                for word in interp.accum.into_iter().chain(interp.base).chain(interp.ctrl) {
                    w.write_u32(word)?;
                }
            }
        }
        w.write_u32(state.softirq)?;
        // The GPIO words are the banks'; they are written here as well so a
        // block with banks of its own restores whole. Beside an IO block the
        // same values are simply restored twice.
        w.write_u64(self.gpio_read(false))?;
        w.write_u64(self.gpio_read(true))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::power_on();
        for bank in &mut state.bank {
            for fifo in &mut bank.fifo {
                for word in &mut fifo.words {
                    *word = r.read_u32()?;
                }
                fifo.head = r.read_u8()?;
                fifo.len = r.read_u8()?;
                if usize::from(fifo.head) >= Fifo::DEPTH || usize::from(fifo.len) > Fifo::DEPTH {
                    return Err(Error::State(format!(
                        "snapshot has a mailbox at head {} holding {} of {} words",
                        fifo.head,
                        fifo.len,
                        Fifo::DEPTH
                    )));
                }
            }
            for cpu in 0..2 {
                bank.roe[cpu] = r.read_bool()?;
                bank.wof[cpu] = r.read_bool()?;
                bank.doorbell[cpu] = r.read_u8()?;
            }
            bank.spinlocks = r.read_u32()?;
        }
        for cpu in 0..2 {
            state.tmds_ctrl[cpu] = r.read_u32()? & TMDS_CTRL_MASK;
            state.peri_nonsec[cpu] = r.read_u32()? & PERI_NONSEC_MASK;
            for interp in &mut state.interp[cpu] {
                for word in interp
                    .accum
                    .iter_mut()
                    .chain(&mut interp.base)
                    .chain(&mut interp.ctrl)
                {
                    *word = r.read_u32()?;
                }
            }
        }
        state.softirq = r.read_u32()? & 3;
        let out = r.read_u64()?;
        let oe = r.read_u64()?;
        self.regs.with(|s| *s = state);
        self.gpio_write(false, AliasOp::Write, out);
        self.gpio_write(true, AliasOp::Write, oe);
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        (port == RESTART_PIN).then(|| self.regs.strobes.sink(&self.regs, 0, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "ns" => Some(Arc::clone(&self.mirror)),
            _ => None,
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == SIO_GPIO).then(|| Export::Opaque(Arc::new(self.gpio_port())))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let pin = Sio::pin(port).ok_or_else(|| Error::Config {
            at: port.to_string(),
            message: format!(
                "an SIO drives `fifo_irq<n>`, `bell_irq<n>`, `softirq<n>`, `fifo_irq_ns<n>` \
                 and `bell_irq_ns<n>` for cores 0 and 1; `{port}` is none of them"
            ),
        })?;
        self.regs.outs.lock()[pin] = Some(source);
        self.announce(port);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(pin) = Sio::pin(port) {
            self.regs.inner.lock().driven[pin] = None;
            self.regs.with(|_| ());
        }
    }
}

impl Instance for Sio {
    /// Resolve `processors` to requester ids and fetch the two pin banks.
    ///
    /// # Errors
    ///
    /// If a property names something this machine does not have, one core
    /// twice, or an object that is not the IO block it should be.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let config = |message: String| Error::Config {
            at: ctx.path().to_string(),
            message,
        };
        for (cpu, path) in self.processors.iter().enumerate() {
            let peer = ctx.peer(path)?;
            if !self.attach_processor(cpu, peer.requester()) {
                return Err(config(format!(
                    "`processors` names `{path}` for core {cpu}, but it already answers for the \
                     other core"
                )));
            }
        }
        let mut banks = self.regs.banks();
        if let Some(path) = &self.bank0 {
            banks.bank0 = ctx.export_as::<PinBank>(path, PIN_BANK)?;
        }
        if let Some(path) = &self.qspi {
            banks.qspi = ctx.export_as::<PinBank>(path, PIN_BANK)?;
        }
        if !self.attach_banks(banks.bank0, banks.qspi) {
            return Err(config(
                "`bank0` must name an `rp.io-bank0` and `qspi` an `rp.io-qspi`".to_string(),
            ));
        }
        Ok(())
    }
}

/// The `rp.sio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 SIO: CPUID, GPIO registers, inter-core mailboxes, spinlocks, doorbells, interpolators",
    properties: &[
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the two cores in core order; without it both read CPUID 0",
        },
        PropertySpec {
            name: "bank0",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins GPIO_IN/OUT/OE are",
        },
        PropertySpec {
            name: "qspi",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-qspi object whose pins the top byte of GPIO_HI_* is",
        },
    ],
    construct: |props| Ok(Box::new(Sio::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sio::new(props)?)))
}

/// What the validator should know about `rp.sio`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
        .prop(PropSchema::new("processors", ValueKind::List))
        .prop(PropSchema::new("bank0", ValueKind::Link))
        .prop(PropSchema::new("qspi", ValueKind::Link))
        .region("")
        .region("regs")
        .region("ns");
    for name in PIN_NAMES {
        schema = schema.port_bank(name, PortDir::Out, 2);
    }
    vec![schema]
}

#[cfg(test)]
mod tests;
