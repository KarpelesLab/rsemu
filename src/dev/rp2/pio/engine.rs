//! The PIO state machines themselves: plain data and the function that
//! advances it. No lock, no wire, no clock — [`super`] owns those.
//!
//! [`Core`] is the three PIO blocks of one chip, because they are one
//! machine: an `IRQ` instruction or a `WAIT` in one block can name a flag in
//! its neighbour and see it on the next cycle (datasheet §11.1.1), which no
//! arrangement of three separately advanced devices delivers.
//!
//! # Time
//!
//! `tick` counts `clk_sys` cycles. A [`Core`] at tick `t` has executed cycles
//! `0..t`. Something the system does at tick `t` — a register write, a pin
//! changing level — lands before cycle `t`; what cycle `t` drives is on the
//! pads at tick `t + 1`.
//!
//! # Skipping
//!
//! [`Core::run`] never visits a cycle on which nothing can happen. Each state
//! machine's clock divider is kept as *the tick of its next enable pulse*
//! (plus the fractional accumulator), so the pulses in between cost nothing;
//! delay cycles are counted off in closed form; and a state machine whose
//! instruction stalled is marked `blocked` until something it could be
//! waiting for moves — a register access, an IRQ flag, a pin — when every
//! blocked machine is retried once and blocks again if it was not for it.

use crate::core::error::Result;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::dev::rp2::alias::AliasOp;

/// How many PIO blocks an RP2350 has.
pub(super) const BLOCKS: usize = 3;
/// State machines per block.
pub(super) const SMS: usize = 4;
/// Instruction memory slots per block.
pub(super) const IMEM: usize = 32;
/// "Never": no action, no event.
pub(super) const NEVER: u64 = u64::MAX;

pub(super) const CTRL: u64 = 0x000;
pub(super) const FSTAT: u64 = 0x004;
pub(super) const FDEBUG: u64 = 0x008;
pub(super) const FLEVEL: u64 = 0x00c;
pub(super) const TXF0: u64 = 0x010;
pub(super) const RXF0: u64 = 0x020;
pub(super) const IRQ: u64 = 0x030;
pub(super) const IRQ_FORCE: u64 = 0x034;
pub(super) const INPUT_SYNC_BYPASS: u64 = 0x038;
pub(super) const DBG_PADOUT: u64 = 0x03c;
pub(super) const DBG_PADOE: u64 = 0x040;
pub(super) const DBG_CFGINFO: u64 = 0x044;
pub(super) const INSTR_MEM0: u64 = 0x048;
pub(super) const SM0_CLKDIV: u64 = 0x0c8;
/// The distance from one state machine's registers to the next's.
pub(super) const SM_STRIDE: u64 = 0x18;
pub(super) const SM_CLKDIV: u64 = 0x00;
pub(super) const SM_EXECCTRL: u64 = 0x04;
pub(super) const SM_SHIFTCTRL: u64 = 0x08;
pub(super) const SM_ADDR: u64 = 0x0c;
pub(super) const SM_INSTR: u64 = 0x10;
pub(super) const SM_PINCTRL: u64 = 0x14;
pub(super) const RXF0_PUTGET0: u64 = 0x128;
pub(super) const GPIOBASE: u64 = 0x168;
pub(super) const INTR: u64 = 0x16c;
pub(super) const IRQ0_INTE: u64 = 0x170;
pub(super) const IRQ0_INTF: u64 = 0x174;
pub(super) const IRQ0_INTS: u64 = 0x178;
pub(super) const IRQ1_INTE: u64 = 0x17c;
pub(super) const IRQ1_INTF: u64 = 0x180;
pub(super) const IRQ1_INTS: u64 = 0x184;

/// `DBG_CFGINFO`: version 1, 32 instructions, 4 state machines, FIFO depth 4.
const CFGINFO: u32 = (1 << 28) | ((IMEM as u32) << 16) | ((SMS as u32) << 8) | 4;

const CLKDIV_RESET: u32 = 0x0001_0000;
const CLKDIV_MASK: u32 = 0xffff_ff00;
const EXECCTRL_RESET: u32 = 0x0001_f000;
/// `EXEC_STALLED` is read-only.
const EXECCTRL_MASK: u32 = 0x7fff_ffff;
const SHIFTCTRL_RESET: u32 = 0x000c_0000;
const SHIFTCTRL_MASK: u32 = 0xffff_c01f;
const PINCTRL_RESET: u32 = 0x1400_0000;
const INT_MASK: u32 = 0xffff;

const EXEC_STALLED: u32 = 1 << 31;
const EXEC_SIDE_EN: u32 = 1 << 30;
const EXEC_SIDE_PINDIR: u32 = 1 << 29;
const EXEC_INLINE_OUT_EN: u32 = 1 << 18;
const EXEC_OUT_STICKY: u32 = 1 << 17;

const SHIFT_FJOIN_RX: u32 = 1 << 31;
const SHIFT_FJOIN_TX: u32 = 1 << 30;
const SHIFT_OUT_RIGHT: u32 = 1 << 19;
const SHIFT_IN_RIGHT: u32 = 1 << 18;
const SHIFT_AUTOPULL: u32 = 1 << 17;
const SHIFT_AUTOPUSH: u32 = 1 << 16;
const SHIFT_RX_PUT: u32 = 1 << 15;
const SHIFT_RX_GET: u32 = 1 << 14;
const SHIFT_JOINS: u32 = SHIFT_FJOIN_RX | SHIFT_FJOIN_TX | SHIFT_RX_PUT | SHIFT_RX_GET;

const FDEBUG_RXSTALL: u32 = 0;
const FDEBUG_RXUNDER: u32 = 8;
const FDEBUG_TXOVER: u32 = 16;
const FDEBUG_TXSTALL: u32 = 24;
const FDEBUG_MASK: u32 = 0x0f0f_0f0f;

/// Nothing in the instruction latch.
const LATCH_NONE: u8 = 0;
/// The latch holds what an `OUT EXEC` or `MOV EXEC` left for the next cycle.
const LATCH_EXEC: u8 = 1;
/// The latch holds an instruction written to `SMx_INSTR` that stalled.
const LATCH_FORCED: u8 = 2;

const STICKY_NONE: u8 = 0;
const STICKY_PINS: u8 = 1;
const STICKY_DIRS: u8 = 2;

/// One of a state machine's FIFOs: four words, or eight when it has taken
/// its twin's storage. The owner enforces the depth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Fifo {
    buf: [u32; 8],
    head: u8,
    len: u8,
}

impl Fifo {
    const EMPTY: Fifo = Fifo {
        buf: [0; 8],
        head: 0,
        len: 0,
    };

    fn push(&mut self, value: u32) {
        let at = (self.head + self.len) & 7;
        self.buf[at as usize] = value;
        self.len += 1;
    }

    fn pop(&mut self) -> u32 {
        let value = self.buf[self.head as usize];
        self.head = (self.head + 1) & 7;
        self.len -= 1;
        value
    }

    fn flush(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for word in self.buf {
            w.write_u32(word)?;
        }
        w.write_u8(self.head)?;
        w.write_u8(self.len)
    }

    fn load(r: &mut ChunkReader<'_>) -> Result<Fifo> {
        let mut fifo = Fifo::EMPTY;
        for word in &mut fifo.buf {
            *word = r.read_u32()?;
        }
        fifo.head = r.read_u8()? & 7;
        fifo.len = r.read_u8()?.min(8);
        Ok(fifo)
    }
}

/// How an instruction reached the state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// Fetched from instruction memory at `PC`.
    Normal,
    /// Left in the latch by `OUT EXEC` or `MOV EXEC`.
    Exec,
    /// Written to `SMx_INSTR`.
    Forced,
}

/// Why an instruction did not complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stall {
    /// It will complete on the next cycle by itself: an `OUT` whose autopull
    /// refilled the register this cycle.
    Retry,
    /// It waits for something outside the state machine.
    Block,
}

/// What a state machine sees on one cycle: the state as the previous cycle
/// left it.
#[derive(Debug, Clone, Copy)]
struct Cx {
    /// The GPIO inputs, through the synchronisers or around them.
    pins: u32,
    /// The IRQ flags of this block, the previous block and the next.
    irq: [u8; 3],
}

/// What one state machine asks for on one cycle. Collected from all of them
/// and applied together, by priority.
#[derive(Debug, Clone, Copy, Default)]
struct Fx {
    /// `OUT`/`SET`/`MOV` to the pin levels: mask, data.
    pins: (u32, u32),
    /// The same to the pin directions.
    dirs: (u32, u32),
    /// Whether either of those was written this cycle.
    wrote: bool,
    side_pins: (u32, u32),
    side_dirs: (u32, u32),
    /// Flags to set and to clear, in this block, the previous and the next.
    irq_set: [u8; 3],
    irq_clr: [u8; 3],
    /// A FIFO level moved.
    dirty: bool,
}

/// `count` low bits of `data` placed at pin `base`, wrapping after 31: the
/// write mask and the write data (§11.5.6).
#[inline]
fn spread(base: u32, count: u32, data: u32) -> (u32, u32) {
    if count == 0 {
        return (0, 0);
    }
    let low = if count >= 32 {
        u32::MAX
    } else {
        (1 << count) - 1
    };
    (low.rotate_left(base), (data & low).rotate_left(base))
}

/// Decode a `WAIT IRQ` / `IRQ` index field: which block's flags (0 this, 1
/// the previous, 2 the next) and the flag's bit.
#[inline]
fn irq_target(index: u32, sm: usize) -> (usize, u8) {
    let flag = index & 7;
    match (index >> 3) & 3 {
        0 => (0, 1 << flag),
        1 => (1, 1 << flag),
        // REL: the state machine's number is added to the two low bits.
        2 => (0, 1 << ((flag & 4) | ((flag + sm as u32) & 3))),
        _ => (2, 1 << flag),
    }
}

/// One state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Sm {
    pub(super) pc: u8,
    pub(super) x: u32,
    pub(super) y: u32,
    pub(super) isr: u32,
    pub(super) osr: u32,
    /// Bits shifted into the ISR, 0–32.
    pub(super) isr_count: u8,
    /// Bits shifted out of the OSR, 0–32; 32 is empty.
    pub(super) osr_count: u8,
    /// Delay cycles still to run before the next instruction.
    delay: u8,
    /// The instruction latch and what it holds (`LATCH_*`).
    latch: u16,
    latch_kind: u8,
    /// The current instruction has had its first cycle and did not complete:
    /// its side-set has been applied and is not applied again.
    stalled: bool,
    /// An `IRQ WAIT` has raised its flag and is waiting for it to clear.
    irq_waiting: bool,
    /// Stalled on something only an outside event can change, and not
    /// looked at since. It follows from the rest, but it is in a snapshot:
    /// a restored machine that retried once would spend a cycle of the
    /// look-ahead's bound doing it, and stop one cycle short of where the
    /// saved one did (`rp.pio`, "The look-ahead is in the snapshot").
    pub(super) blocked: bool,
    /// The most recent `OUT`/`SET` pin write, which `OUT_STICKY` keeps
    /// asserted (`STICKY_*`, mask, data).
    sticky_kind: u8,
    sticky_mask: u32,
    sticky_data: u32,
    clkdiv: u32,
    execctrl: u32,
    shiftctrl: u32,
    pinctrl: u32,
    /// The tick of this divider's next enable pulse, and the fractional
    /// accumulator that decides the period after it.
    next_en: u64,
    div_acc: u8,
    /// The tick on which an instruction written to `SMx_INSTR` executed in
    /// place of the one the program counter addressed.
    skip_tick: u64,
    tx: Fifo,
    rx: Fifo,
}

impl Sm {
    fn power_on(tick: u64) -> Sm {
        Sm {
            pc: 0,
            x: 0,
            y: 0,
            isr: 0,
            osr: 0,
            isr_count: 0,
            osr_count: 32,
            delay: 0,
            latch: 0,
            latch_kind: LATCH_NONE,
            stalled: false,
            irq_waiting: false,
            blocked: false,
            sticky_kind: STICKY_NONE,
            sticky_mask: 0,
            sticky_data: 0,
            clkdiv: CLKDIV_RESET,
            execctrl: EXECCTRL_RESET,
            shiftctrl: SHIFTCTRL_RESET,
            pinctrl: PINCTRL_RESET,
            next_en: tick,
            div_acc: 0,
            skip_tick: NEVER,
            tx: Fifo::EMPTY,
            rx: Fifo::EMPTY,
        }
    }

    // -- the clock divider (§11.5.5) --------------------------------------
    //
    // "The clock divider repeatedly counts down from n, and emits an enable
    // pulse when it reaches 1"; "maintains a running total of the fractional
    // value from each division period, and every time this value wraps
    // through 1, the integer divisor is increased by one for the next
    // division period". So the period after an enable pulse is
    // `INT + carry(acc + FRAC)`, and `j` periods on from a pulse with the
    // accumulator at `acc` is `j * INT + floor((acc + j * FRAC) / 256)`
    // cycles: exact, and without visiting the pulses between.

    fn div_int(&self) -> u64 {
        match self.clkdiv >> 16 {
            0 => 65536,
            n => u64::from(n),
        }
    }

    fn div_frac(&self) -> u64 {
        u64::from((self.clkdiv >> 8) & 0xff)
    }

    /// The tick of the enable pulse `j` pulses after the next one.
    fn enable_after(&self, j: u64) -> u64 {
        let span = j * self.div_int() + ((u64::from(self.div_acc) + j * self.div_frac()) >> 8);
        self.next_en.saturating_add(span)
    }

    /// Step the divider over `j` enable pulses.
    fn consume_enables(&mut self, j: u64) {
        self.next_en = self.enable_after(j);
        self.div_acc = ((u64::from(self.div_acc) + j * self.div_frac()) & 0xff) as u8;
    }

    /// Bring the divider to `tick`: afterwards the next enable pulse is not
    /// in the past. An enabled machine that was counting a delay spent the
    /// pulses that went by on it.
    fn sync_div(&mut self, tick: u64, enabled: bool) {
        if self.next_en >= tick {
            return;
        }
        let behind = u128::from(tick - self.next_en);
        let period = u128::from(256 * self.div_int() + self.div_frac());
        // The smallest j with j * INT + floor((acc + j * FRAC) / 256) >= behind.
        let j = (256 * behind - u128::from(self.div_acc)).div_ceil(period) as u64;
        if enabled {
            self.delay = self.delay.saturating_sub(j.min(255) as u8);
        }
        self.consume_enables(j);
    }

    /// `CTRL.CLKDIV_RESTART` at `tick`: phase zero, so the first pulse ends a
    /// whole integer period that starts now.
    fn restart_divider(&mut self, tick: u64) {
        self.next_en = tick + self.div_int() - 1;
        self.div_acc = 0;
    }

    // -- configuration ------------------------------------------------------

    fn pull_thresh(&self) -> u8 {
        match (self.shiftctrl >> 25) & 0x1f {
            0 => 32,
            n => n as u8,
        }
    }

    fn push_thresh(&self) -> u8 {
        match (self.shiftctrl >> 20) & 0x1f {
            0 => 32,
            n => n as u8,
        }
    }

    fn autopull(&self) -> bool {
        self.shiftctrl & SHIFT_AUTOPULL != 0
    }

    fn rx_put(&self) -> bool {
        self.shiftctrl & SHIFT_RX_PUT != 0
    }

    fn rx_get(&self) -> bool {
        self.shiftctrl & SHIFT_RX_GET != 0
    }

    /// How deep the TX FIFO is: 4, 8 when it has the RX FIFO's storage, 0
    /// when the RX FIFO has taken its own (§11.5.3).
    pub(super) fn tx_depth(&self) -> u8 {
        if self.rx_put() || self.rx_get() {
            return 4;
        }
        match (
            self.shiftctrl & SHIFT_FJOIN_RX != 0,
            self.shiftctrl & SHIFT_FJOIN_TX != 0,
        ) {
            (false, false) => 4,
            (false, true) => 8,
            _ => 0,
        }
    }

    /// How deep the RX FIFO is. The random-access modes disable it.
    pub(super) fn rx_depth(&self) -> u8 {
        if self.rx_put() || self.rx_get() {
            return 0;
        }
        match (
            self.shiftctrl & SHIFT_FJOIN_RX != 0,
            self.shiftctrl & SHIFT_FJOIN_TX != 0,
        ) {
            (false, false) => 4,
            (true, false) => 8,
            _ => 0,
        }
    }

    fn tx_full(&self) -> bool {
        self.tx.len >= self.tx_depth()
    }

    fn rx_full(&self) -> bool {
        self.rx.len >= self.rx_depth()
    }

    /// The IN-mapped pins: the inputs rotated so `IN_BASE` is bit 0, with
    /// everything above `IN_COUNT` masked off.
    fn in_pins(&self, pins: u32) -> u32 {
        let rotated = pins.rotate_right((self.pinctrl >> 15) & 0x1f);
        match self.shiftctrl & 0x1f {
            0 => rotated,
            count => rotated & ((1 << count) - 1),
        }
    }

    fn jmp_pin(&self) -> u32 {
        (self.execctrl >> 24) & 0x1f
    }

    /// The GPIOs `instr` samples on this state machine: the pin of a
    /// `JMP PIN`, of a `WAIT` on a GPIO, a mapped pin or the jump pin, the
    /// IN-mapped pins of an `IN PINS` or a `MOV` from `PINS`, through
    /// `IN_BASE`, `IN_COUNT` and `JMP_PIN` — and every pin for an
    /// `OUT EXEC` or a `MOV EXEC`, whose instruction could be any.
    fn samples(&self, instr: u32) -> u32 {
        let base = (self.pinctrl >> 15) & 0x1f;
        let count = match self.shiftctrl & 0x1f {
            0 => 32,
            count => count,
        };
        // The first `bits` IN-mapped pins.
        let mapped = |bits: u32| -> u32 {
            let low = match bits.min(count) {
                32 => u32::MAX,
                bits => (1u32 << bits) - 1,
            };
            low.rotate_left(base)
        };
        let index = instr & 0x1f;
        match instr >> 13 {
            // JMP PIN.
            0b000 if (instr >> 5) & 7 == 0b110 => 1 << self.jmp_pin(),
            // WAIT GPIO, PIN, JMPPIN.
            0b001 => match (instr >> 5) & 3 {
                0b00 => 1 << index,
                0b01 => 1u32.rotate_left(base + index),
                0b11 => 1u32.rotate_left(self.jmp_pin() + (index & 3)),
                _ => 0,
            },
            // IN PINS, n.
            0b010 if (instr >> 5) & 7 == 0 => mapped(if index == 0 { 32 } else { index }),
            // OUT EXEC.
            0b011 if (instr >> 5) & 7 == 0b111 => u32::MAX,
            // MOV EXEC, then MOV dst, PINS.
            0b101 if (instr >> 5) & 7 == 0b100 => u32::MAX,
            0b101 if instr & 7 == 0 => mapped(32),
            _ => 0,
        }
    }

    /// An `OUT`/`SET`/`MOV` to the pins or the directions.
    fn pin_write(&mut self, fx: &mut Fx, dirs: bool, write: (u32, u32)) {
        if dirs {
            fx.dirs = write;
            self.sticky_kind = STICKY_DIRS;
        } else {
            fx.pins = write;
            self.sticky_kind = STICKY_PINS;
        }
        fx.wrote = true;
        (self.sticky_mask, self.sticky_data) = write;
    }

    /// Whether a refill is waiting to happen: autopull, the OSR exhausted,
    /// and a word in the TX FIFO.
    fn wants_pull(&self) -> bool {
        self.autopull() && self.osr_count >= self.pull_thresh() && self.tx.len > 0
    }

    /// §11.5.4.2, "on non-OUT cycles": the refill that happens beside
    /// whatever else the cycle does.
    fn background_pull(&mut self, fx: &mut Fx) {
        if self.wants_pull() {
            self.osr = self.tx.pop();
            self.osr_count = 0;
            fx.dirty = true;
        }
    }

    /// `CTRL.SM_RESTART`: "input and output shift counters; the contents of
    /// the input shift register; the delay counter; the waiting-on-IRQ state;
    /// any stalled instruction written to SMx_INSTR or run by OUT/MOV EXEC;
    /// any pin write left asserted due to OUT_STICKY." The OSR, X, Y and the
    /// program counter stay.
    fn restart(&mut self) {
        self.isr = 0;
        self.isr_count = 0;
        self.osr_count = 32;
        self.delay = 0;
        self.irq_waiting = false;
        self.latch_kind = LATCH_NONE;
        self.stalled = false;
        self.blocked = false;
        self.sticky_kind = STICKY_NONE;
    }

    /// Run one cycle of `instr`. Returns whether it completed.
    fn exec(
        &mut self,
        n: usize,
        instr: u16,
        mode: Mode,
        cx: &Cx,
        fx: &mut Fx,
        fdebug: &mut u32,
    ) -> bool {
        // The Delay/side-set field (§11.4.1, §11.5.1).
        let ss_count = ((self.pinctrl >> 29) & 7).min(5);
        let delay_bits = 5 - ss_count;
        let field = u32::from(instr >> 8) & 0x1f;
        let delay = field & ((1 << delay_bits) - 1);
        // "If an instruction stalls, the side-set still takes effect
        // immediately" — on its first cycle, and once.
        if !self.stalled && ss_count > 0 {
            let side = field >> delay_bits;
            let (go, data, count) = if self.execctrl & EXEC_SIDE_EN != 0 {
                (
                    (side >> (ss_count - 1)) & 1 != 0,
                    side & ((1 << (ss_count - 1)) - 1),
                    ss_count - 1,
                )
            } else {
                (true, side, ss_count)
            };
            if go && count > 0 {
                let write = spread((self.pinctrl >> 10) & 0x1f, count, data);
                if self.execctrl & EXEC_SIDE_PINDIR != 0 {
                    fx.side_dirs = write;
                } else {
                    fx.side_pins = write;
                }
            }
        }

        let arg = u32::from(instr & 0xff);
        let hi = arg >> 5;
        let lo = arg & 0x1f;
        let count = if lo == 0 { 32 } else { lo };
        let mut jump: Option<u8> = None;
        let mut stall: Option<Stall> = None;
        let mut latch: Option<u16> = None;

        match instr >> 13 {
            // JMP
            0 => {
                let taken = match hi {
                    0 => true,
                    1 => self.x == 0,
                    2 => {
                        let nonzero = self.x != 0;
                        self.x = self.x.wrapping_sub(1);
                        nonzero
                    }
                    3 => self.y == 0,
                    4 => {
                        let nonzero = self.y != 0;
                        self.y = self.y.wrapping_sub(1);
                        nonzero
                    }
                    5 => self.x != self.y,
                    6 => (cx.pins >> self.jmp_pin()) & 1 != 0,
                    _ => self.osr_count < self.pull_thresh(),
                };
                if taken {
                    jump = Some(lo as u8);
                }
            }
            // WAIT
            1 => {
                let polarity = arg & 0x80 != 0;
                let level = match hi & 3 {
                    0 => (cx.pins >> lo) & 1 != 0,
                    1 => (self.in_pins(cx.pins) >> lo) & 1 != 0,
                    2 => {
                        let (which, bit) = irq_target(lo, n);
                        let raised = cx.irq[which] & bit != 0;
                        // "If Polarity is 1, the selected IRQ flag is cleared
                        // by the state machine upon the wait condition being
                        // met."
                        if raised && polarity {
                            fx.irq_clr[which] |= bit;
                        }
                        raised
                    }
                    _ => (cx.pins >> ((self.jmp_pin() + (lo & 3)) & 31)) & 1 != 0,
                };
                if level != polarity {
                    stall = Some(Stall::Block);
                }
            }
            // IN
            2 => {
                let data = match hi {
                    0 => self.in_pins(cx.pins),
                    1 => self.x,
                    2 => self.y,
                    6 => self.isr,
                    7 => self.osr,
                    _ => 0,
                };
                let isr = if count == 32 {
                    data
                } else if self.shiftctrl & SHIFT_IN_RIGHT != 0 {
                    (self.isr >> count) | (data << (32 - count))
                } else {
                    (self.isr << count) | (data & ((1 << count) - 1))
                };
                let total = (u32::from(self.isr_count) + count).min(32) as u8;
                if self.shiftctrl & SHIFT_AUTOPUSH != 0 && total >= self.push_thresh() {
                    if self.rx_full() {
                        // The ISR keeps what it had: the instruction runs
                        // again, whole, when there is room.
                        *fdebug |= 1 << (FDEBUG_RXSTALL + n as u32);
                        stall = Some(Stall::Block);
                    } else {
                        self.rx.push(isr);
                        self.isr = 0;
                        self.isr_count = 0;
                        fx.dirty = true;
                    }
                } else {
                    self.isr = isr;
                    self.isr_count = total;
                }
            }
            // OUT
            3 => {
                if self.autopull() && self.osr_count >= self.pull_thresh() {
                    // "It cannot fill an empty OSR and OUT it on the same
                    // cycle": refill if there is a word, and stall either way.
                    if self.tx.len > 0 {
                        self.osr = self.tx.pop();
                        self.osr_count = 0;
                        fx.dirty = true;
                        stall = Some(Stall::Retry);
                    } else {
                        *fdebug |= 1 << (FDEBUG_TXSTALL + n as u32);
                        stall = Some(Stall::Block);
                    }
                } else {
                    let data = if count == 32 {
                        core::mem::take(&mut self.osr)
                    } else if self.shiftctrl & SHIFT_OUT_RIGHT != 0 {
                        let data = self.osr & ((1 << count) - 1);
                        self.osr >>= count;
                        data
                    } else {
                        let data = self.osr >> (32 - count);
                        self.osr <<= count;
                        data
                    };
                    self.osr_count = (u32::from(self.osr_count) + count).min(32) as u8;
                    match hi {
                        0 | 4 => {
                            let enable_bit = (self.execctrl >> 19) & 0x1f;
                            if self.execctrl & EXEC_INLINE_OUT_EN != 0
                                && (data >> enable_bit) & 1 == 0
                            {
                                // "Writes with an enable of 0 will deassert
                                // the latest pin write."
                                self.sticky_kind = STICKY_NONE;
                            } else {
                                let base = self.pinctrl & 0x1f;
                                let pins = ((self.pinctrl >> 20) & 0x3f).min(32);
                                self.pin_write(fx, hi == 4, spread(base, pins, data));
                            }
                        }
                        1 => self.x = data,
                        2 => self.y = data,
                        5 => jump = Some((data & 0x1f) as u8),
                        6 => {
                            self.isr = data;
                            self.isr_count = count as u8;
                        }
                        7 => latch = Some(data as u16),
                        _ => {}
                    }
                    self.background_pull(fx);
                }
            }
            // PUSH, PULL, and the MOVs to and from the RX FIFO's registers
            4 => {
                let to_osr = arg & 0x80 != 0;
                if arg & 0x10 != 0 {
                    let index = if arg & 0x08 != 0 { arg } else { self.y } & 3;
                    if to_osr {
                        if self.rx_get() {
                            self.osr = self.rx.buf[index as usize];
                            self.osr_count = 0;
                        }
                    } else if self.rx_put() {
                        self.rx.buf[index as usize] = self.isr;
                    }
                } else if to_osr {
                    // PULL. With autopull it "becomes a no-op if the OSR is
                    // full", which is IfEmpty's test.
                    let if_empty = arg & 0x40 != 0 || self.autopull();
                    if if_empty && self.osr_count < self.pull_thresh() {
                    } else if self.tx.len > 0 {
                        self.osr = self.tx.pop();
                        self.osr_count = 0;
                        fx.dirty = true;
                    } else if arg & 0x20 != 0 {
                        *fdebug |= 1 << (FDEBUG_TXSTALL + n as u32);
                        stall = Some(Stall::Block);
                    } else {
                        // "Pulling from an empty FIFO copies scratch X to
                        // OSR."
                        self.osr = self.x;
                        self.osr_count = 0;
                    }
                } else {
                    // PUSH
                    let if_full = arg & 0x40 != 0;
                    if if_full && self.isr_count < self.push_thresh() {
                    } else if !self.rx_full() {
                        self.rx.push(self.isr);
                        self.isr = 0;
                        self.isr_count = 0;
                        fx.dirty = true;
                    } else {
                        *fdebug |= 1 << (FDEBUG_RXSTALL + n as u32);
                        if arg & 0x20 != 0 {
                            stall = Some(Stall::Block);
                        } else {
                            self.isr = 0;
                            self.isr_count = 0;
                        }
                    }
                }
            }
            // MOV
            5 => {
                let value = match arg & 7 {
                    0 => self.in_pins(cx.pins),
                    1 => self.x,
                    2 => self.y,
                    5 => {
                        let level = self.execctrl & 0x1f;
                        let all_ones = match (self.execctrl >> 5) & 3 {
                            0 => u32::from(self.tx.len) < level,
                            1 => u32::from(self.rx.len) < level,
                            2 => {
                                let which = match level >> 3 {
                                    1 => 1,
                                    2 => 2,
                                    _ => 0,
                                };
                                (cx.irq[which] >> (level & 7)) & 1 != 0
                            }
                            _ => false,
                        };
                        if all_ones { u32::MAX } else { 0 }
                    }
                    6 => self.isr,
                    7 => self.osr,
                    _ => 0,
                };
                let value = match (arg >> 3) & 3 {
                    1 => !value,
                    2 => value.reverse_bits(),
                    _ => value,
                };
                match hi {
                    0 | 3 => {
                        let base = self.pinctrl & 0x1f;
                        let pins = ((self.pinctrl >> 20) & 0x3f).min(32);
                        self.pin_write(fx, hi == 3, spread(base, pins, value));
                    }
                    1 => self.x = value,
                    2 => self.y = value,
                    4 => latch = Some(value as u16),
                    5 => jump = Some((value & 0x1f) as u8),
                    6 => {
                        self.isr = value;
                        self.isr_count = 0;
                    }
                    _ => {
                        self.osr = value;
                        self.osr_count = 0;
                    }
                }
            }
            // IRQ
            6 => {
                let (which, bit) = irq_target(lo, n);
                if arg & 0x80 != 0 {
                    // Reserved encoding.
                } else if arg & 0x40 != 0 {
                    fx.irq_clr[which] |= bit;
                } else if arg & 0x20 == 0 {
                    fx.irq_set[which] |= bit;
                } else if !self.irq_waiting {
                    fx.irq_set[which] |= bit;
                    self.irq_waiting = true;
                    stall = Some(Stall::Block);
                } else if cx.irq[which] & bit != 0 {
                    stall = Some(Stall::Block);
                } else {
                    self.irq_waiting = false;
                }
            }
            // SET
            _ => match hi {
                0 | 4 => {
                    let base = (self.pinctrl >> 5) & 0x1f;
                    let pins = ((self.pinctrl >> 26) & 7).min(5);
                    self.pin_write(fx, hi == 4, spread(base, pins, lo));
                }
                1 => self.x = lo,
                2 => self.y = lo,
                _ => {}
            },
        }

        if let Some(kind) = stall {
            self.stalled = true;
            self.blocked = kind == Stall::Block;
            if mode == Mode::Forced {
                // "Instructions written to the INSTR register are permitted
                // to stall, in which case the state machine will latch this
                // instruction internally until it completes."
                self.latch = instr;
                self.latch_kind = LATCH_FORCED;
            }
            return false;
        }
        self.stalled = false;
        self.blocked = false;
        match (latch, mode) {
            (Some(value), _) => {
                self.latch = value;
                self.latch_kind = LATCH_EXEC;
            }
            (None, Mode::Exec) => self.latch_kind = LATCH_NONE,
            // A forced instruction leaves a pending EXEC latch alone unless
            // it was itself occupying the latch.
            (None, Mode::Forced) if self.latch_kind == LATCH_FORCED => {
                self.latch_kind = LATCH_NONE;
            }
            _ => {}
        }
        match jump {
            Some(pc) => self.pc = pc,
            None if mode == Mode::Normal => {
                // §11.5.2: a taken jump first, then the wrap, then PC + 1.
                self.pc = if u32::from(self.pc) == (self.execctrl >> 12) & 0x1f {
                    ((self.execctrl >> 7) & 0x1f) as u8
                } else {
                    (self.pc + 1) & 0x1f
                };
            }
            None => {}
        }
        // "Delay cycles are ignored on instructions written to the INSTR
        // register"; "delay cycles on the initial OUT [EXEC] are ignored".
        if mode != Mode::Forced {
            self.delay = if latch.is_some() { 0 } else { delay as u8 };
        }
        true
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u8(self.pc)?;
        for word in [self.x, self.y, self.isr, self.osr] {
            w.write_u32(word)?;
        }
        w.write_u8(self.isr_count)?;
        w.write_u8(self.osr_count)?;
        w.write_u8(self.delay)?;
        w.write_u16(self.latch)?;
        w.write_u8(self.latch_kind)?;
        w.write_bool(self.stalled)?;
        w.write_bool(self.irq_waiting)?;
        w.write_u8(self.sticky_kind)?;
        w.write_u32(self.sticky_mask)?;
        w.write_u32(self.sticky_data)?;
        for word in [self.clkdiv, self.execctrl, self.shiftctrl, self.pinctrl] {
            w.write_u32(word)?;
        }
        w.write_u64(self.next_en)?;
        w.write_u8(self.div_acc)?;
        w.write_u64(self.skip_tick)?;
        self.tx.save(w)?;
        self.rx.save(w)?;
        // Whether it is stalled on something outside itself and has not been
        // looked at since: not what the state machine is, but what the
        // engine has and has not done about it, and a cycle spent looking
        // again is a cycle of the look-ahead's budget (`rp.pio`, "The
        // look-ahead is in the snapshot").
        w.write_bool(self.blocked)
    }

    fn load(r: &mut ChunkReader<'_>) -> Result<Sm> {
        let mut sm = Sm::power_on(0);
        sm.pc = r.read_u8()? & 0x1f;
        sm.x = r.read_u32()?;
        sm.y = r.read_u32()?;
        sm.isr = r.read_u32()?;
        sm.osr = r.read_u32()?;
        sm.isr_count = r.read_u8()?.min(32);
        sm.osr_count = r.read_u8()?.min(32);
        sm.delay = r.read_u8()? & 0x1f;
        sm.latch = r.read_u16()?;
        sm.latch_kind = r.read_u8()?.min(LATCH_FORCED);
        sm.stalled = r.read_bool()?;
        sm.irq_waiting = r.read_bool()?;
        sm.sticky_kind = r.read_u8()?.min(STICKY_DIRS);
        sm.sticky_mask = r.read_u32()?;
        sm.sticky_data = r.read_u32()?;
        sm.clkdiv = r.read_u32()? & CLKDIV_MASK;
        sm.execctrl = r.read_u32()? & EXECCTRL_MASK;
        sm.shiftctrl = r.read_u32()? & SHIFTCTRL_MASK;
        sm.pinctrl = r.read_u32()?;
        sm.next_en = r.read_u64()?;
        sm.div_acc = r.read_u8()?;
        sm.skip_tick = r.read_u64()?;
        sm.tx = Fifo::load(r)?;
        sm.rx = Fifo::load(r)?;
        sm.blocked = r.read_bool()?;
        Ok(sm)
    }
}

/// One PIO block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Block {
    /// Whether a device stands behind this slot. An absent neighbour is
    /// "disconnected (status signals tied to 0 and control signals ignored)".
    pub(super) present: bool,
    instr: [u16; IMEM],
    /// `CTRL.SM_ENABLE`.
    enable: u8,
    /// The eight IRQ flags.
    irq: u8,
    inte: [u32; 2],
    intf: [u32; 2],
    fdebug: u32,
    bypass: u32,
    gpiobase: u32,
    pad_out: u32,
    pad_oe: u32,
    pub(super) sm: [Sm; SMS],
}

impl Block {
    fn power_on(tick: u64, present: bool) -> Block {
        Block {
            present,
            instr: [0; IMEM],
            enable: 0,
            irq: 0,
            inte: [0; 2],
            intf: [0; 2],
            fdebug: 0,
            bypass: 0,
            gpiobase: 0,
            pad_out: 0,
            pad_oe: 0,
            sm: [Sm::power_on(tick); SMS],
        }
    }

    /// `INTR`: the IRQ flags, then each TX FIFO not full, then each RX FIFO
    /// not empty.
    fn intr(&self) -> u32 {
        let mut intr = u32::from(self.irq) << 8;
        for (n, sm) in self.sm.iter().enumerate() {
            if !sm.tx_full() {
                intr |= 1 << (4 + n);
            }
            if sm.rx.len > 0 {
                intr |= 1 << n;
            }
        }
        intr
    }

    fn ints(&self, line: usize) -> u32 {
        (self.intr() & self.inte[line]) | self.intf[line]
    }

    /// What this block presents to the rest of the chip.
    fn outputs(&self) -> Outputs {
        let intr = self.intr();
        let mut lines = 0u16;
        for line in 0..2 {
            if (intr & self.inte[line]) | self.intf[line] != 0 {
                lines |= 1 << line;
            }
        }
        // DREQ: TX FIFO not full, RX FIFO not empty.
        lines |= (((intr >> 4) & 0xf) << LINE_TX_DREQ) as u16;
        lines |= ((intr & 0xf) << LINE_RX_DREQ) as u16;
        Outputs {
            pad_out: self.pad_out,
            pad_oe: self.pad_oe,
            lines,
        }
    }

    /// Without the `blocked` flags, which say what the engine has looked at
    /// and not what the block is: for comparing two runs of one program
    /// that were advanced in different steps.
    #[cfg(test)]
    pub(super) fn normalised(mut self) -> Block {
        for sm in &mut self.sm {
            sm.blocked = false;
        }
        self
    }

    pub(super) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for instr in self.instr {
            w.write_u16(instr)?;
        }
        w.write_u8(self.enable)?;
        w.write_u8(self.irq)?;
        for word in [
            self.inte[0],
            self.inte[1],
            self.intf[0],
            self.intf[1],
            self.fdebug,
            self.bypass,
            self.gpiobase,
            self.pad_out,
            self.pad_oe,
        ] {
            w.write_u32(word)?;
        }
        for sm in &self.sm {
            sm.save(w)?;
        }
        Ok(())
    }

    pub(super) fn load(r: &mut ChunkReader<'_>) -> Result<Block> {
        let mut block = Block::power_on(0, true);
        for instr in &mut block.instr {
            *instr = r.read_u16()?;
        }
        block.enable = r.read_u8()? & 0xf;
        block.irq = r.read_u8()?;
        block.inte[0] = r.read_u32()? & INT_MASK;
        block.inte[1] = r.read_u32()? & INT_MASK;
        block.intf[0] = r.read_u32()? & INT_MASK;
        block.intf[1] = r.read_u32()? & INT_MASK;
        block.fdebug = r.read_u32()? & FDEBUG_MASK;
        block.bypass = r.read_u32()?;
        block.gpiobase = r.read_u32()? & 0x10;
        block.pad_out = r.read_u32()?;
        block.pad_oe = r.read_u32()?;
        for sm in &mut block.sm {
            *sm = Sm::load(r)?;
        }
        Ok(block)
    }
}

/// Bit of [`Outputs::lines`] for `irq0`; `irq1` is the next.
pub(super) const LINE_IRQ: u32 = 0;
/// First bit of [`Outputs::lines`] for the four `tx-dreq` outputs.
pub(super) const LINE_TX_DREQ: u32 = 2;
/// First bit of [`Outputs::lines`] for the four `rx-dreq` outputs.
pub(super) const LINE_RX_DREQ: u32 = 6;

/// Everything a block drives outward.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) struct Outputs {
    /// The pad output levels, one bit per GPIO.
    pub(super) pad_out: u32,
    /// The pad output enables.
    pub(super) pad_oe: u32,
    /// The interrupt and DMA request lines (`LINE_*`).
    pub(super) lines: u16,
}

/// A pad a pin is muxed to changed.
const MOVED_PADS: u8 = 1;
/// A FIFO level or an IRQ flag changed: the lines made of them may have.
const MOVED_LINES: u8 = 2;

/// Why [`Core::run`] returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Stop {
    /// The limit tick.
    Reached,
    /// A cycle changed an output somebody outside can see; the core stands
    /// on the tick the change is at.
    Event,
    /// The budget of executed cycles ran out; the core stands on the next
    /// cycle that has something to do.
    Budget,
    /// Nothing will ever happen again without an outside event. The tick is
    /// where the last thing happened.
    Idle,
}

/// The three PIO blocks and the pins they all read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Core {
    pub(super) tick: u64,
    pub(super) blocks: [Block; BLOCKS],
    /// The GPIO inputs as they are, and as the two-flipflop synchronisers
    /// present them.
    in_raw: u32,
    in_sync: u32,
    /// Changes still inside the synchronisers: the tick each becomes
    /// visible, and the inputs then. At most two are ever outstanding.
    queue: [(u64, u32); 2],
    queued: u8,
    /// Per block, the pins on which a pad change is visible outside: those
    /// muxed to it. Configuration for [`Core::run`], not state.
    pub(super) visible: [u32; BLOCKS],
    /// Per block, the lines whose change is visible outside (`LINE_*`).
    pub(super) watched: [u16; BLOCKS],
    /// Per block, whether Non-secure code may reach it (`ACCESSCTRL`'s
    /// `NSP`), and the pins granted to Non-secure code (`GPIO_NSMASK0`):
    /// §10.6.2.2's side effects ([`Core::linked`], [`Core::pins_of`]).
    /// Configuration, as `visible` is: derived from ACCESSCTRL, not state.
    pub(super) ns: [bool; BLOCKS],
    pub(super) ns_pins: u32,
    /// What the next forced instruction sees on some pins instead of the
    /// synchronisers' output, as `(pins, levels)`
    /// ([`Core::see_for_exec`]). Empty between writes; never saved.
    exec_view: (u32, u32),
}

impl Core {
    pub(super) fn new() -> Core {
        Core {
            tick: 0,
            blocks: [Block::power_on(0, false); BLOCKS],
            in_raw: 0,
            in_sync: 0,
            queue: [(0, 0); 2],
            queued: 0,
            visible: [0; BLOCKS],
            watched: [0b11; BLOCKS],
            ns: [false; BLOCKS],
            ns_pins: 0,
            exec_view: (0, 0),
        }
    }

    /// Whether block `a` sees block `b`'s flags, and starts or stops its
    /// state machines: itself, or a neighbour of the same security. "PIO
    /// blocks which are accessible to Non-secure, and those which are not,
    /// can not perform cross-PIO operations such as observing each other's
    /// interrupt flags" (§10.6.2.2).
    #[inline]
    fn linked(&self, a: usize, b: usize) -> bool {
        a == b || self.ns[a] == self.ns[b]
    }

    /// What block `b`'s state machines read off the pins: the inputs
    /// through its synchroniser bypass — and, for a block Non-secure code
    /// reaches, only the pins granted to Non-secure code: "PIO blocks which
    /// are accessible to Non-secure can not read Secure-only GPIOs"
    /// (§10.6.2.2). The others read low.
    #[inline]
    fn pins_of(&self, b: usize) -> u32 {
        let bypass = self.blocks[b].bypass;
        let pins = (self.in_raw & bypass) | (self.in_sync & !bypass);
        if self.ns[b] { pins & self.ns_pins } else { pins }
    }

    /// Put block `b` back to power-on.
    pub(super) fn reset_block(&mut self, b: usize) {
        self.blocks[b] = Block::power_on(self.tick, true);
        self.wake_all();
    }

    pub(super) fn outputs(&self, b: usize) -> Outputs {
        self.blocks[b].outputs()
    }

    /// Let every stalled state machine look again.
    pub(super) fn wake_all(&mut self) {
        for block in &mut self.blocks {
            for sm in &mut block.sm {
                sm.blocked = false;
            }
        }
    }

    /// Bring every divider to the present, before anything changes what a
    /// pulse that has gone by would have meant.
    fn settle(&mut self) {
        let tick = self.tick;
        for block in &mut self.blocks {
            for (n, sm) in block.sm.iter_mut().enumerate() {
                sm.sync_div(tick, (block.enable >> n) & 1 != 0);
            }
        }
    }

    /// The GPIOs an enabled state machine's program can sample: one bit per
    /// pin named by a `JMP PIN`, a `WAIT` on a GPIO or a mapped pin, an
    /// `IN PINS` or a `MOV` from `PINS` anywhere in its block's instruction
    /// memory, through that state machine's `IN_BASE`, `IN_COUNT` and
    /// `JMP_PIN`. A superset — the whole memory is read for each enabled
    /// state machine, since nothing says which words are whose.
    ///
    /// An instruction that is not in the memory is covered too. A program
    /// with an `OUT EXEC` or a `MOV EXEC` can run any instruction at all, so
    /// its state machine samples every pin; and an instruction held in a
    /// state machine's latch — written to `SMx_INSTR` and stalled, or put
    /// there by an `EXEC` — samples what it names, enabled or not. (One
    /// written to `SMx_INSTR` that completes at once is given its pins at
    /// the instant it runs: [`Core::instr_samples`].)
    ///
    /// These are the pins whose edges the group has to be given one by one
    /// ([`PinClient::observed`](crate::dev::rp2::pins::PinClient::observed)).
    pub(super) fn sampled_pins(&self) -> u32 {
        let mut pins = 0u32;
        for block in &self.blocks {
            if !block.present {
                continue;
            }
            for (n, sm) in block.sm.iter().enumerate() {
                if sm.latch_kind != LATCH_NONE {
                    pins |= sm.samples(u32::from(sm.latch));
                }
                if block.enable & (1 << n) == 0 {
                    continue;
                }
                for instr in block.instr {
                    pins |= sm.samples(u32::from(instr));
                }
            }
        }
        pins
    }

    /// The GPIOs instruction `instr` samples when state machine `n` of
    /// block `b` executes it (see [`Sm::samples`]).
    pub(super) fn instr_samples(&self, b: usize, n: usize, instr: u32) -> u32 {
        self.blocks[b].sm[n].samples(instr)
    }

    /// Block `b`'s `INPUT_SYNC_BYPASS`.
    pub(super) fn bypass(&self, b: usize) -> u32 {
        self.blocks[b].bypass
    }

    /// What the next instruction forced through `SMx_INSTR` sees on the
    /// pins in `mask`, in place of what the synchronisers last delivered:
    /// the level of a waveform nobody observes at the instant it executes.
    /// Consumed by that instruction.
    pub(super) fn see_for_exec(&mut self, mask: u32, levels: u32) {
        self.exec_view = (mask, levels & mask);
    }

    // -- inputs -------------------------------------------------------------

    /// The pins are at `raw`, and have been for long enough to be through
    /// the synchronisers.
    pub(super) fn set_inputs_settled(&mut self, raw: u32) {
        self.in_raw = raw;
        self.in_sync = raw;
        self.queued = 0;
        self.wake_all();
    }

    /// The pins changed to `raw` at the present tick. Returns whether that
    /// is news.
    ///
    /// §11.5.6.3: a level present before cycle `t` is in the first flipflop
    /// after it and the second after cycle `t + 1`, so the instruction of
    /// cycle `t + 2` is the first to see it. A bypassed pin is seen by cycle
    /// `t`.
    pub(super) fn set_inputs(&mut self, raw: u32) -> bool {
        self.mature_inputs();
        if raw == self.in_raw {
            return false;
        }
        self.in_raw = raw;
        let at = self.tick + 2;
        let n = usize::from(self.queued);
        if n > 0 && self.queue[n - 1].0 == at {
            self.queue[n - 1].1 = raw;
        } else if n < 2 {
            self.queue[n] = (at, raw);
            self.queued += 1;
        } else {
            // Unreachable while entries mature in order; keep the newest.
            self.queue[1] = (at, raw);
        }
        self.wake_all();
        true
    }

    fn mature_inputs(&mut self) {
        while self.queued > 0 && self.queue[0].0 <= self.tick {
            let value = self.queue[0].1;
            self.queue[0] = self.queue[1];
            self.queued -= 1;
            if value != self.in_sync {
                self.in_sync = value;
                self.wake_all();
            }
        }
    }

    /// The saved form of the shared inputs.
    pub(super) fn save_shared(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u64(self.tick)?;
        w.write_u32(self.in_raw)?;
        w.write_u32(self.in_sync)?;
        w.write_u8(self.queued)?;
        for (at, value) in self.queue {
            w.write_u64(at)?;
            w.write_u32(value)?;
        }
        Ok(())
    }

    pub(super) fn load_shared(&mut self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.tick = r.read_u64()?;
        self.in_raw = r.read_u32()?;
        self.in_sync = r.read_u32()?;
        self.queued = r.read_u8()?.min(2);
        for slot in &mut self.queue {
            *slot = (r.read_u64()?, r.read_u32()?);
        }
        Ok(())
    }

    // -- execution ----------------------------------------------------------

    /// The first tick at which a state machine has something to do, or an
    /// input comes through a synchroniser.
    pub(super) fn next_action(&mut self) -> u64 {
        let tick = self.tick;
        let mut next = if self.queued > 0 {
            self.queue[0].0
        } else {
            NEVER
        };
        for block in &mut self.blocks {
            if !block.present {
                continue;
            }
            for (n, sm) in block.sm.iter_mut().enumerate() {
                if sm.latch_kind == LATCH_FORCED {
                    // A stalled forced instruction is retried on every
                    // cycle, whatever the divider says, and holds the state
                    // machine until it completes.
                    if !sm.blocked {
                        return tick;
                    }
                    continue;
                }
                if (block.enable >> n) & 1 == 0 {
                    continue;
                }
                sm.sync_div(tick, true);
                let at = if sm.wants_pull() {
                    sm.next_en
                } else if sm.blocked {
                    NEVER
                } else if sm.delay > 0 {
                    sm.enable_after(u64::from(sm.delay))
                } else {
                    sm.next_en
                };
                next = next.min(at);
            }
        }
        next
    }

    /// Execute the cycle at the present tick. Returns what moved that an
    /// output is made of (`MOVED_*`).
    fn cycle(&mut self) -> u8 {
        let tick = self.tick;
        let flags = [0, 1, 2].map(|b| {
            if self.blocks[b].present {
                self.blocks[b].irq
            } else {
                0
            }
        });
        let pins = [0, 1, 2].map(|b| self.pins_of(b));
        let linked = [0, 1, 2].map(|b| [0, 1, 2].map(|r| self.linked(b, r)));
        let mut set = [0u8; BLOCKS];
        let mut clr = [0u8; BLOCKS];
        let mut moved = 0u8;
        for (b, visible) in self.visible.into_iter().enumerate() {
            let block = &mut self.blocks[b];
            if !block.present {
                continue;
            }
            // This block, the previous, the next (§11.4.11).
            let rel = [b, (b + BLOCKS - 1) % BLOCKS, (b + 1) % BLOCKS];
            let cx = Cx {
                pins: pins[b],
                irq: rel.map(|r| if linked[b][r] { flags[r] } else { 0 }),
            };
            let mut fxs = [Fx::default(); SMS];
            let mut any = false;
            for (n, fx) in fxs.iter_mut().enumerate() {
                let enabled = (block.enable >> n) & 1 != 0;
                let sm = &mut block.sm[n];
                let due = enabled && {
                    sm.sync_div(tick, true);
                    sm.next_en == tick
                };
                if sm.latch_kind == LATCH_FORCED {
                    if due {
                        sm.consume_enables(1);
                    }
                    if !sm.blocked {
                        let instr = sm.latch;
                        sm.exec(n, instr, Mode::Forced, &cx, fx, &mut block.fdebug);
                        any = true;
                    }
                    continue;
                }
                if !due {
                    continue;
                }
                sm.consume_enables(1);
                any = true;
                if sm.delay > 0 {
                    sm.delay -= 1;
                    sm.background_pull(fx);
                } else if sm.blocked {
                    sm.background_pull(fx);
                } else if sm.skip_tick == tick {
                    // An instruction written to SMx_INSTR ran on this cycle
                    // instead.
                } else {
                    let (instr, mode) = if sm.latch_kind == LATCH_EXEC {
                        (sm.latch, Mode::Exec)
                    } else {
                        (block.instr[usize::from(sm.pc)], Mode::Normal)
                    };
                    sm.exec(n, instr, mode, &cx, fx, &mut block.fdebug);
                    if instr >> 13 != 3 {
                        sm.background_pull(fx);
                    }
                }
            }
            if !any {
                continue;
            }
            // §11.5.6.1: per GPIO, the write from the highest-numbered state
            // machine; within one, side-set over OUT/SET.
            let (mut out, mut oe) = (block.pad_out, block.pad_oe);
            for (n, fx) in fxs.iter().enumerate() {
                let sm = &block.sm[n];
                let (mut pins, mut dirs) = (fx.pins, fx.dirs);
                if !fx.wrote && sm.execctrl & EXEC_OUT_STICKY != 0 {
                    match sm.sticky_kind {
                        STICKY_PINS => pins = (sm.sticky_mask, sm.sticky_data),
                        STICKY_DIRS => dirs = (sm.sticky_mask, sm.sticky_data),
                        _ => {}
                    }
                }
                out = (out & !pins.0) | pins.1;
                out = (out & !fx.side_pins.0) | fx.side_pins.1;
                oe = (oe & !dirs.0) | dirs.1;
                oe = (oe & !fx.side_dirs.0) | fx.side_dirs.1;
                for k in 0..3 {
                    if linked[b][rel[k]] {
                        set[rel[k]] |= fx.irq_set[k];
                        clr[rel[k]] |= fx.irq_clr[k];
                    }
                }
                if fx.dirty {
                    moved |= MOVED_LINES;
                }
            }
            if ((out ^ block.pad_out) | (oe ^ block.pad_oe)) & visible != 0 {
                moved |= MOVED_PADS;
            }
            block.pad_out = out;
            block.pad_oe = oe;
        }
        if self.commit_irq(set, clr) {
            moved |= MOVED_LINES;
        }
        self.tick = tick + 1;
        moved
    }

    /// Apply a cycle's flag writes: "when a flag is both set and cleared on
    /// the same cycle, the set takes precedence" (§11.2.8). A write to an
    /// absent neighbour goes nowhere.
    fn commit_irq(&mut self, set: [u8; BLOCKS], clr: [u8; BLOCKS]) -> bool {
        let mut moved = false;
        for b in 0..BLOCKS {
            let block = &mut self.blocks[b];
            if !block.present {
                continue;
            }
            let irq = (block.irq & !clr[b]) | set[b];
            if irq != block.irq {
                block.irq = irq;
                moved = true;
            }
        }
        if moved {
            self.wake_all();
        }
        moved
    }

    /// The interrupt and DMA request lines somebody outside is watching.
    fn watched_lines(&self) -> [u16; BLOCKS] {
        let mut lines = [0u16; BLOCKS];
        for (b, slot) in lines.iter_mut().enumerate() {
            if self.blocks[b].present {
                *slot = self.blocks[b].outputs().lines & self.watched[b];
            }
        }
        lines
    }

    /// Advance to `limit`, stopping early at a visible output change or
    /// when `budget` cycles have been executed.
    pub(super) fn run(&mut self, limit: u64, budget: &mut u32) -> Stop {
        let lines = self.watched_lines();
        loop {
            self.mature_inputs();
            if self.tick >= limit {
                return Stop::Reached;
            }
            let next = self.next_action();
            if next == NEVER {
                return Stop::Idle;
            }
            if next >= limit {
                self.tick = limit;
                continue;
            }
            if next > self.tick {
                self.tick = next;
                if self.queued > 0 && self.queue[0].0 <= next {
                    continue;
                }
            }
            if *budget == 0 {
                return Stop::Budget;
            }
            *budget -= 1;
            let moved = self.cycle();
            if moved & MOVED_PADS != 0
                || (moved & MOVED_LINES != 0 && self.watched_lines() != lines)
            {
                return Stop::Event;
            }
        }
    }

    // -- the register file --------------------------------------------------

    /// Read block `b`'s register at `offset`. With `effects` clear nothing
    /// changes. Returns the value and whether state moved.
    pub(super) fn read(&mut self, b: usize, offset: u64, effects: bool) -> (u32, bool) {
        let block = &mut self.blocks[b];
        let value = match offset {
            CTRL => u32::from(block.enable),
            FSTAT => {
                let mut fstat = 0;
                for (n, sm) in block.sm.iter().enumerate() {
                    if sm.tx.len == 0 {
                        fstat |= 1 << (24 + n);
                    }
                    if sm.tx_full() {
                        fstat |= 1 << (16 + n);
                    }
                    if sm.rx.len == 0 {
                        fstat |= 1 << (8 + n);
                    }
                    if sm.rx_full() {
                        fstat |= 1 << n;
                    }
                }
                fstat
            }
            FDEBUG => block.fdebug,
            FLEVEL => {
                let mut flevel = 0;
                for (n, sm) in block.sm.iter().enumerate() {
                    flevel |= (u32::from(sm.tx.len) | (u32::from(sm.rx.len) << 4)) << (8 * n);
                }
                flevel
            }
            RXF0..IRQ => {
                let n = ((offset - RXF0) / 4) as usize;
                let sm = &mut block.sm[n];
                if sm.rx.len == 0 {
                    // "The data returned to the system on a read from an
                    // empty FIFO is undefined": the stale head word.
                    let stale = sm.rx.buf[usize::from(sm.rx.head)];
                    if !effects {
                        return (stale, false);
                    }
                    block.fdebug |= 1 << (FDEBUG_RXUNDER + n as u32);
                    return (stale, true);
                }
                if !effects {
                    return (sm.rx.buf[usize::from(sm.rx.head)], false);
                }
                return (sm.rx.pop(), true);
            }
            IRQ => u32::from(block.irq),
            INPUT_SYNC_BYPASS => block.bypass,
            DBG_PADOUT => block.pad_out,
            DBG_PADOE => block.pad_oe,
            DBG_CFGINFO => CFGINFO,
            SM0_CLKDIV..RXF0_PUTGET0 => {
                let n = ((offset - SM0_CLKDIV) / SM_STRIDE) as usize;
                let sm = &block.sm[n];
                match (offset - SM0_CLKDIV) % SM_STRIDE {
                    SM_CLKDIV => sm.clkdiv,
                    SM_EXECCTRL => {
                        let stalled = if sm.latch_kind == LATCH_FORCED {
                            EXEC_STALLED
                        } else {
                            0
                        };
                        sm.execctrl | stalled
                    }
                    SM_SHIFTCTRL => sm.shiftctrl,
                    SM_ADDR => u32::from(sm.pc),
                    SM_INSTR => {
                        if sm.latch_kind == LATCH_NONE {
                            u32::from(block.instr[usize::from(sm.pc)])
                        } else {
                            u32::from(sm.latch)
                        }
                    }
                    _ => sm.pinctrl,
                }
            }
            RXF0_PUTGET0..GPIOBASE => {
                let index = ((offset - RXF0_PUTGET0) / 4) as usize;
                let sm = &block.sm[index / 4];
                // Readable when the state machine puts and does not get.
                if sm.rx_put() && !sm.rx_get() {
                    sm.rx.buf[index % 4]
                } else {
                    0
                }
            }
            GPIOBASE => block.gpiobase,
            INTR => block.intr(),
            IRQ0_INTE => block.inte[0],
            IRQ0_INTF => block.intf[0],
            IRQ0_INTS => block.ints(0),
            IRQ1_INTE => block.inte[1],
            IRQ1_INTF => block.intf[1],
            IRQ1_INTS => block.ints(1),
            // TXF, IRQ_FORCE and the instruction memory are write-only; the
            // rest is a hole.
            _ => 0,
        };
        (value, false)
    }

    /// Write block `b`'s register at `offset` through alias `op`.
    pub(super) fn write(&mut self, b: usize, offset: u64, wdata: u32, op: AliasOp) {
        self.settle();
        // A self-clearing strobe fires for a one that was written, and a
        // write through the CLR alias writes none.
        let strobe = if op == AliasOp::Clear { 0 } else { wdata };
        let tick = self.tick;
        match offset {
            CTRL => {
                let block = &mut self.blocks[b];
                block.enable = (op.apply(u32::from(block.enable), wdata) & 0xf) as u8;
                Core::strobes(block, tick, (strobe >> 4) & 0xf, (strobe >> 8) & 0xf);
                // The neighbours, "simultaneously with a write to this PIO
                // block's CTRL register".
                let neighbours = [
                    ((b + BLOCKS - 1) % BLOCKS, (strobe >> 16) & 0xf),
                    ((b + 1) % BLOCKS, (strobe >> 20) & 0xf),
                ];
                for (other, mask) in neighbours {
                    let linked = self.linked(b, other);
                    let block = &mut self.blocks[other];
                    if !block.present || mask == 0 || !linked {
                        continue;
                    }
                    if strobe & (1 << 24) != 0 {
                        block.enable |= mask as u8;
                    }
                    // "If both ... are set, the disable takes precedence."
                    if strobe & (1 << 25) != 0 {
                        block.enable &= !(mask as u8);
                    }
                    if strobe & (1 << 26) != 0 {
                        Core::strobes(block, tick, 0, mask);
                    }
                }
            }
            // Write-one-to-clear: the written ones themselves.
            FDEBUG => self.blocks[b].fdebug &= !(wdata & FDEBUG_MASK),
            TXF0..RXF0 => {
                let n = ((offset - TXF0) / 4) as usize;
                let block = &mut self.blocks[b];
                if block.sm[n].tx_full() {
                    block.fdebug |= 1 << (FDEBUG_TXOVER + n as u32);
                } else {
                    block.sm[n].tx.push(wdata);
                }
            }
            IRQ => self.blocks[b].irq &= !(wdata as u8),
            IRQ_FORCE => self.blocks[b].irq |= strobe as u8,
            INPUT_SYNC_BYPASS => {
                let block = &mut self.blocks[b];
                block.bypass = op.apply(block.bypass, wdata);
            }
            INSTR_MEM0..SM0_CLKDIV => {
                let slot = &mut self.blocks[b].instr[((offset - INSTR_MEM0) / 4) as usize];
                *slot = op.apply(u32::from(*slot), wdata) as u16;
            }
            SM0_CLKDIV..RXF0_PUTGET0 => {
                let n = ((offset - SM0_CLKDIV) / SM_STRIDE) as usize;
                let sm = &mut self.blocks[b].sm[n];
                match (offset - SM0_CLKDIV) % SM_STRIDE {
                    // Takes effect when the divider next reloads.
                    SM_CLKDIV => sm.clkdiv = op.apply(sm.clkdiv, wdata) & CLKDIV_MASK,
                    SM_EXECCTRL => sm.execctrl = op.apply(sm.execctrl, wdata) & EXECCTRL_MASK,
                    SM_SHIFTCTRL => {
                        let mut value = op.apply(sm.shiftctrl, wdata) & SHIFTCTRL_MASK;
                        // "Setting this bit will clear the FJOIN_TX and
                        // FJOIN_RX bits."
                        if value & (SHIFT_RX_PUT | SHIFT_RX_GET) != 0 {
                            value &= !(SHIFT_FJOIN_RX | SHIFT_FJOIN_TX);
                        }
                        // "FIFOs are flushed when this bit is changed."
                        if (value ^ sm.shiftctrl) & SHIFT_JOINS != 0 {
                            sm.tx.flush();
                            sm.rx.flush();
                        }
                        sm.shiftctrl = value;
                    }
                    SM_INSTR => {
                        let instr = match op {
                            AliasOp::Write => wdata,
                            _ => op.apply(self.read(b, offset, false).0, wdata),
                        };
                        self.force(b, n, instr as u16);
                    }
                    SM_PINCTRL => sm.pinctrl = op.apply(sm.pinctrl, wdata),
                    _ => {}
                }
            }
            RXF0_PUTGET0..GPIOBASE => {
                let index = ((offset - RXF0_PUTGET0) / 4) as usize;
                let sm = &mut self.blocks[b].sm[index / 4];
                // Writable when the state machine gets and does not put.
                if sm.rx_get() && !sm.rx_put() {
                    sm.rx.buf[index % 4] = op.apply(sm.rx.buf[index % 4], wdata);
                }
            }
            GPIOBASE => {
                // Stored. An RP2350A has 30 GPIOs, so the window stays at 0.
                let block = &mut self.blocks[b];
                block.gpiobase = op.apply(block.gpiobase, wdata) & 0x10;
            }
            IRQ0_INTE | IRQ0_INTF | IRQ1_INTE | IRQ1_INTF => {
                let block = &mut self.blocks[b];
                let slot = match offset {
                    IRQ0_INTE => &mut block.inte[0],
                    IRQ0_INTF => &mut block.intf[0],
                    IRQ1_INTE => &mut block.inte[1],
                    _ => &mut block.intf[1],
                };
                *slot = op.apply(*slot, wdata) & INT_MASK;
            }
            _ => {}
        }
        self.wake_all();
    }

    /// `SM_RESTART` and `CLKDIV_RESTART` for the state machines in the two
    /// masks.
    fn strobes(block: &mut Block, tick: u64, restart: u32, clkdiv: u32) {
        for (n, sm) in block.sm.iter_mut().enumerate() {
            if (restart >> n) & 1 != 0 {
                sm.restart();
            }
            if (clkdiv >> n) & 1 != 0 {
                sm.restart_divider(tick);
            }
        }
    }

    /// An instruction written to `SMx_INSTR` (§11.5.7): executed now,
    /// whatever the enable and the divider say, in place of whatever the
    /// state machine would have done on this cycle.
    ///
    /// It runs alone: its pin and flag writes are applied at once rather
    /// than collated with the other state machines' writes of the same
    /// cycle.
    fn force(&mut self, b: usize, n: usize, instr: u16) {
        let tick = self.tick;
        self.mature_inputs();
        let rel = [b, (b + BLOCKS - 1) % BLOCKS, (b + 1) % BLOCKS];
        let linked = rel.map(|r| self.linked(b, r));
        let irq = [0, 1, 2].map(|k| {
            let r = rel[k];
            if self.blocks[r].present && linked[k] {
                self.blocks[r].irq
            } else {
                0
            }
        });
        let (seen, levels) = core::mem::take(&mut self.exec_view);
        let mut pins = (self.pins_of(b) & !seen) | levels;
        if self.ns[b] {
            pins &= self.ns_pins;
        }
        let cx = Cx { pins, irq };
        let block = &mut self.blocks[b];
        let sm = &mut block.sm[n];
        // The interrupted instruction's own progress, to give back if the
        // forced one neither stalls nor jumps away from it.
        let interrupted = (sm.stalled, sm.irq_waiting, sm.pc);
        if sm.latch_kind == LATCH_FORCED {
            sm.latch_kind = LATCH_NONE;
        }
        sm.stalled = false;
        sm.irq_waiting = false;
        if (block.enable >> n) & 1 != 0 {
            sm.skip_tick = tick;
        }
        let mut fx = Fx::default();
        if sm.exec(n, instr, Mode::Forced, &cx, &mut fx, &mut block.fdebug)
            && sm.pc == interrupted.2
        {
            sm.stalled = interrupted.0;
            sm.irq_waiting = interrupted.1;
        }
        block.pad_out = (block.pad_out & !fx.pins.0) | fx.pins.1;
        block.pad_out = (block.pad_out & !fx.side_pins.0) | fx.side_pins.1;
        block.pad_oe = (block.pad_oe & !fx.dirs.0) | fx.dirs.1;
        block.pad_oe = (block.pad_oe & !fx.side_dirs.0) | fx.side_dirs.1;
        let mut set = [0u8; BLOCKS];
        let mut clr = [0u8; BLOCKS];
        for k in 0..3 {
            if linked[k] {
                set[rel[k]] |= fx.irq_set[k];
                clr[rel[k]] |= fx.irq_clr[k];
            }
        }
        self.commit_irq(set, clr);
    }
}
