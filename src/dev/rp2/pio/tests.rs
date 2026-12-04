//! `rp.pio` on its own: every instruction, the corners the datasheet calls
//! out, and the lazy model against a tick-by-tick run of the same thing.
//!
//! Programs are assembled by the handful of encoders below, which follow
//! Table 1014 of the datasheet.

use alloc::sync::Arc;
use alloc::vec::Vec;

use super::engine::*;
use super::*;
use crate::core::space::MemOps;
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::dev::rp2::io_bank0;
use crate::dev::rp2::pins::{IoBank, PAD_IE, PAD_ISO, PAD_OD};
use crate::dev::rp2::tickin::probe::watch;

// -- a tiny assembler -------------------------------------------------------

const ALWAYS: u16 = 0;
const X_ZERO: u16 = 1;
const X_DEC: u16 = 2;
const Y_ZERO: u16 = 3;
const Y_DEC: u16 = 4;
const X_NE_Y: u16 = 5;
const PIN: u16 = 6;
const NOT_OSRE: u16 = 7;

fn jmp(cond: u16, addr: u16) -> u16 {
    (cond << 5) | addr
}

const W_GPIO: u16 = 0;
const W_PIN: u16 = 1;
const W_IRQ: u16 = 2;
const W_JMPPIN: u16 = 3;

fn wait(polarity: u16, source: u16, index: u16) -> u16 {
    (1 << 13) | (polarity << 7) | (source << 5) | index
}

// IN sources, OUT destinations and MOV operands, by their field values.
const PINS: u16 = 0;
const X: u16 = 1;
const Y: u16 = 2;
const NULL: u16 = 3;
const ISR: u16 = 6;
const OSR: u16 = 7;

fn in_(source: u16, bits: u16) -> u16 {
    (2 << 13) | (source << 5) | (bits & 31)
}

const O_PINDIRS: u16 = 4;
const O_PC: u16 = 5;
const O_EXEC: u16 = 7;

fn out(dest: u16, bits: u16) -> u16 {
    (3 << 13) | (dest << 5) | (bits & 31)
}

fn push(if_full: bool, block: bool) -> u16 {
    (4 << 13) | (u16::from(if_full) << 6) | (u16::from(block) << 5)
}

fn pull(if_empty: bool, block: bool) -> u16 {
    (4 << 13) | 0x80 | (u16::from(if_empty) << 6) | (u16::from(block) << 5)
}

/// `mov rxfifo[index], isr`, or `mov rxfifo[y], isr` without an index.
fn put(index: Option<u16>) -> u16 {
    (4 << 13) | 0x10 | index.map_or(0, |i| 8 | i)
}

/// `mov osr, rxfifo[index]`, or `mov osr, rxfifo[y]`.
fn get(index: Option<u16>) -> u16 {
    put(index) | 0x80
}

const M_PINDIRS: u16 = 3;
const M_EXEC: u16 = 4;
const M_PC: u16 = 5;
const M_STATUS: u16 = 5;
const INVERT: u16 = 1;
const REVERSE: u16 = 2;

fn mov(dest: u16, op: u16, source: u16) -> u16 {
    (5 << 13) | (dest << 5) | (op << 3) | source
}

const NOP: u16 = (5 << 13) | (Y << 5) | Y;

const IRQ_PREV: u16 = 1 << 3;
const IRQ_REL: u16 = 2 << 3;
const IRQ_NEXT: u16 = 3 << 3;

fn irq_set(index: u16) -> u16 {
    (6 << 13) | index
}

fn irq_wait(index: u16) -> u16 {
    (6 << 13) | (1 << 5) | index
}

fn irq_clear(index: u16) -> u16 {
    (6 << 13) | (1 << 6) | index
}

const S_PINDIRS: u16 = 4;

fn set(dest: u16, value: u16) -> u16 {
    (7 << 13) | (dest << 5) | value
}

/// Put `field` in the Delay/side-set bits.
fn ds(instr: u16, field: u16) -> u16 {
    instr | (field << 8)
}

// -- driving the device -----------------------------------------------------

const XOR: u64 = 0x1000;
const SET_ALIAS: u64 = 0x2000;
const CLR: u64 = 0x3000;

fn sm_reg(n: u64, reg: u64) -> u64 {
    SM0_CLKDIV + n * SM_STRIDE + reg
}

fn rd(dev: &Pio, offset: u64) -> u32 {
    dev.window.read_reg(offset, MemAttrs::DEFAULT).unwrap()
}

fn peek(dev: &Pio, offset: u64) -> u32 {
    dev.window.read_reg(offset, MemAttrs::DEBUG).unwrap()
}

/// A bus write at a block offset, so `CLR + FDEBUG` is the CLR alias.
fn wr(dev: &Pio, offset: u64, value: u32) {
    Aliased(Arc::clone(&dev.window))
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn now(dev: &Pio) -> u64 {
    Device::current_tick(dev)
}

fn run(dev: &Pio, ticks: u64) {
    Device::advance_to(dev, now(dev) + ticks);
}

fn load(dev: &Pio, program: &[u16]) {
    for (i, instr) in program.iter().enumerate() {
        wr(dev, INSTR_MEM0 + 4 * i as u64, u32::from(*instr));
    }
}

/// `pio_sm_set_enabled`, for a mask of state machines.
fn enable(dev: &Pio, mask: u32) {
    wr(dev, SET_ALIAS + CTRL, mask);
}

/// A block with `program` at 0 and state machine 0 running it.
fn running(program: &[u16]) -> Pio {
    let dev = Pio::with_index(0);
    load(&dev, program);
    enable(&dev, 1);
    dev
}

fn sm(dev: &Pio, n: usize) -> Sm {
    dev.window.group().state.lock().core.blocks[dev.window.index].sm[n]
}

fn block(dev: &Pio) -> Block {
    dev.window.group().state.lock().core.blocks[dev.window.index].normalised()
}

fn tx(dev: &Pio, n: u64, value: u32) {
    wr(dev, TXF0 + 4 * n, value);
}

fn rx(dev: &Pio, n: u64) -> u32 {
    rd(dev, RXF0 + 4 * n)
}

const PINCTRL_SET1: u32 = 1 << 26;

fn pinctrl(out_base: u32, out_count: u32, set_base: u32, set_count: u32) -> u32 {
    out_base | (set_base << 5) | (out_count << 20) | (set_count << 26)
}

// -- registers ----------------------------------------------------------------

#[test]
fn the_block_comes_up_as_the_datasheet_says() {
    let dev = Pio::with_index(0);
    assert_eq!(rd(&dev, CTRL), 0);
    assert_eq!(rd(&dev, FSTAT), 0x0f00_0f00, "all eight FIFOs empty");
    assert_eq!(rd(&dev, FDEBUG), 0);
    assert_eq!(rd(&dev, FLEVEL), 0);
    assert_eq!(rd(&dev, DBG_CFGINFO), 0x1020_0404);
    for n in 0..4 {
        assert_eq!(rd(&dev, sm_reg(n, SM_CLKDIV)), 0x0001_0000);
        assert_eq!(rd(&dev, sm_reg(n, SM_EXECCTRL)), 0x0001_f000);
        assert_eq!(rd(&dev, sm_reg(n, SM_SHIFTCTRL)), 0x000c_0000);
        assert_eq!(rd(&dev, sm_reg(n, SM_PINCTRL)), 0x1400_0000);
        assert_eq!(rd(&dev, sm_reg(n, SM_ADDR)), 0);
    }
    assert_eq!(rd(&dev, INTR), 0xf0, "four TX FIFOs not full");
    wr(&dev, GPIOBASE, 0xffff_ffff);
    assert_eq!(rd(&dev, GPIOBASE), 0x10);
    // The instruction memory is write-only, but SMx_INSTR shows what PC
    // addresses.
    wr(&dev, INSTR_MEM0, u32::from(set(X, 5)));
    assert_eq!(rd(&dev, INSTR_MEM0), 0);
    assert_eq!(rd(&dev, sm_reg(0, SM_INSTR)), u32::from(set(X, 5)));
    assert!(Device::next_event_tick(&dev).is_none());
}

#[test]
fn a_debug_access_changes_nothing() {
    let dev = Pio::with_index(0);
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(set(X, 9)));
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(in_(X, 32)));
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(push(false, false)));
    assert_eq!(peek(&dev, RXF0), 9);
    assert_eq!(peek(&dev, RXF0), 9);
    assert_eq!(rd(&dev, FLEVEL), 0x10);
    let regs = Aliased(Arc::clone(&dev.window));
    assert!(regs.write(TXF0, &[0; 4], MemAttrs::DEBUG).is_err());
    assert_eq!(rx(&dev, 0), 9);
    assert_eq!(rd(&dev, FLEVEL), 0);
}

// -- control flow -------------------------------------------------------------

#[test]
fn one_instruction_a_cycle_with_delays_and_the_wrap() {
    // set x, 3 / again: jmp x-- again [2] / set y, 7 / (wrap to 2)
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 3), ds(jmp(X_DEC, 1), 2), set(Y, 7), set(Y, 1)]);
    // wrap_top = 2, wrap_bottom = 2: the last instruction is never reached.
    wr(&dev, sm_reg(0, SM_EXECCTRL), (2 << 12) | (2 << 7));
    enable(&dev, 1);
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).pc), (3, 1));
    // Four passes of the jmp, three cycles each: x goes 3, 2, 1, 0 and the
    // fourth falls through after its own delay.
    for expected in [2u32, 1, 0] {
        run(&dev, 1);
        assert_eq!(sm(&dev, 0).x, expected);
        assert_eq!(sm(&dev, 0).pc, 1);
        run(&dev, 2);
        assert_eq!(sm(&dev, 0).x, expected, "delay cycles execute nothing");
    }
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, u32::MAX, "x-- decrements whatever x was");
    assert_eq!(sm(&dev, 0).pc, 2);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).y, 0);
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).y, sm(&dev, 0).pc), (7, 2), "wrapped onto itself");
    run(&dev, 10);
    assert_eq!((sm(&dev, 0).y, sm(&dev, 0).pc), (7, 2));
}

#[test]
fn every_jump_condition() {
    // Each row: x, y, OSR count, condition, taken.
    let cases = [
        (0u16, 0u16, ALWAYS, true),
        (0, 0, X_ZERO, true),
        (1, 0, X_ZERO, false),
        (1, 0, X_DEC, true),
        (0, 0, X_DEC, false),
        (0, 0, Y_ZERO, true),
        (0, 2, Y_ZERO, false),
        (0, 2, Y_DEC, true),
        (0, 0, Y_DEC, false),
        (3, 4, X_NE_Y, true),
        (4, 4, X_NE_Y, false),
        (0, 0, NOT_OSRE, false),
    ];
    for (x, y, cond, taken) in cases {
        let dev = running(&[set(X, x), set(Y, y), jmp(cond, 9)]);
        run(&dev, 3);
        assert_eq!(sm(&dev, 0).pc == 9, taken, "x={x} y={y} cond={cond}");
    }
    // !OSRE once something is in the OSR.
    let dev = running(&[mov(OSR, 0, X), jmp(NOT_OSRE, 9)]);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).pc, 9);
    // A taken jump at the wrap top wins over the wrap.
    let dev = Pio::with_index(0);
    load(&dev, &[NOP, jmp(ALWAYS, 5)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 1 << 12);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).pc, 5);
    // And PC wraps from 31 to 0 where no wrap is configured.
    wr(&dev, INSTR_MEM0 + 4 * 31, u32::from(NOP));
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(jmp(ALWAYS, 31)));
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 31, "the forced jump was that cycle's instruction");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 0);
}

// -- the clock divider ----------------------------------------------------------

/// The datasheet's words, one cycle at a time: count down from the period,
/// pulse at one, and let the fraction's carry lengthen the next period.
fn reference_enables(int: u32, frac: u32, cycles: u64) -> Vec<u64> {
    let int = if int == 0 { 65536 } else { u64::from(int) };
    let (mut counter, mut acc, mut out) = (int, 0u32, Vec::new());
    for t in 0..cycles {
        if counter == 1 {
            out.push(t);
            acc += frac;
            counter = int + u64::from(acc >> 8);
            acc &= 0xff;
        } else {
            counter -= 1;
        }
    }
    out
}

#[test]
fn the_divider_pulses_where_the_reference_does() {
    for (int, frac) in [(1u32, 0u32), (2, 0), (3, 0), (2, 128), (1, 1), (5, 77), (7, 255), (1, 200)] {
        // y counts the pulses: jmp y-- 0, forever.
        let dev = Pio::with_index(0);
        load(&dev, &[jmp(Y_DEC, 0)]);
        wr(&dev, sm_reg(0, SM_EXECCTRL), 0);
        wr(&dev, sm_reg(0, SM_CLKDIV), (int << 16) | (frac << 8));
        // pio_sm_set_enabled plus pio_sm_clkdiv_restart, in one write.
        wr(&dev, SET_ALIAS + CTRL, 1 | (1 << 8));
        let mut seen = Vec::new();
        let mut last = 0u32;
        for t in 0..400u64 {
            run(&dev, 1);
            let y = sm(&dev, 0).y;
            if y != last {
                seen.push(t);
                last = y;
            }
        }
        assert_eq!(seen, reference_enables(int, frac, 400), "divisor {int}+{frac}/256");
        // And the same pulses when nobody looks in between.
        let lazy = Pio::with_index(0);
        load(&lazy, &[jmp(Y_DEC, 0)]);
        wr(&lazy, sm_reg(0, SM_EXECCTRL), 0);
        wr(&lazy, sm_reg(0, SM_CLKDIV), (int << 16) | (frac << 8));
        wr(&lazy, SET_ALIAS + CTRL, 1 | (1 << 8));
        run(&lazy, 400);
        assert_eq!(sm(&lazy, 0).y, last, "divisor {int}+{frac}/256, unobserved");
    }
}

#[test]
fn a_fractional_divider_averages_exactly() {
    // 2.5: periods of 2 and 3, alternating.
    assert_eq!(reference_enables(2, 128, 12), [1, 3, 6, 8, 11]);
    // Divisor 0 is 65536.
    let dev = Pio::with_index(0);
    load(&dev, &[jmp(Y_DEC, 0)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0);
    wr(&dev, sm_reg(0, SM_CLKDIV), 0);
    wr(&dev, SET_ALIAS + CTRL, 1 | (1 << 8));
    run(&dev, 65535);
    assert_eq!(sm(&dev, 0).y, 0);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, u32::MAX);
    run(&dev, 65536 * 3);
    assert_eq!(sm(&dev, 0).y, u32::MAX - 3);
}

#[test]
fn delays_count_enable_pulses_not_cycles() {
    // set x,1 [2] / set x,2 at a divisor of 3: pulses at 2, 5, 8, 11.
    let dev = Pio::with_index(0);
    load(&dev, &[ds(set(X, 1), 2), set(X, 2)]);
    wr(&dev, sm_reg(0, SM_CLKDIV), 3 << 16);
    wr(&dev, SET_ALIAS + CTRL, 1 | (1 << 8));
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 0);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, 1);
    run(&dev, 8);
    assert_eq!(sm(&dev, 0).x, 1, "two delay pulses, at 5 and 8");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, 2, "and the next instruction at 11");
    // Disabling the state machine freezes the delay; the divider runs on.
    let dev = Pio::with_index(0);
    load(&dev, &[ds(set(X, 1), 4), set(X, 2)]);
    enable(&dev, 1);
    run(&dev, 3);
    wr(&dev, CLR + CTRL, 1);
    run(&dev, 100);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 1, "two of the four delay cycles were left");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, 2);
}

// -- shifting -------------------------------------------------------------------

#[test]
fn out_shifts_either_way_to_every_destination() {
    // Right (the reset direction): the low bits leave first.
    let dev = running(&[pull(false, true), out(X, 8), out(Y, 4), out(ISR, 12), out(NULL, 8)]);
    tx(&dev, 0, 0x1234_5678);
    run(&dev, 5);
    let s = sm(&dev, 0);
    assert_eq!((s.x, s.y, s.isr, s.isr_count), (0x78, 0x6, 0x345, 12));
    assert_eq!((s.osr, s.osr_count), (0, 32), "the OSR fills with zeroes");
    // Left: the high bits leave first.
    let dev = Pio::with_index(0);
    load(&dev, &[pull(false, true), out(X, 8), out(Y, 4)]);
    wr(&dev, CLR + sm_reg(0, SM_SHIFTCTRL), 1 << 19);
    enable(&dev, 1);
    tx(&dev, 0, 0x1234_5678);
    run(&dev, 3);
    let s = sm(&dev, 0);
    assert_eq!((s.x, s.y, s.osr, s.osr_count), (0x12, 0x3, 0x4567_8000, 12));
    // A count of 32 is encoded as zero.
    let dev = running(&[pull(false, true), out(X, 32)]);
    tx(&dev, 0, 0xdead_beef);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 0xdead_beef);
    // OUT PC is a jump; OUT EXEC runs the data on the next cycle.
    let dev = running(&[pull(false, true), out(O_PC, 5)]);
    tx(&dev, 0, 17);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).pc, 17);
    let dev = running(&[pull(false, true), ds(out(O_EXEC, 16), 7), set(Y, 3)]);
    tx(&dev, 0, u32::from(ds(set(X, 21), 1)));
    run(&dev, 2);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).pc), (0, 2), "the OUT's own delay is ignored");
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).pc), (21, 2), "PC does not advance for it");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, 0, "but the executee's delay counts");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, 3);
}

#[test]
fn in_shifts_either_way_from_every_source() {
    // Right: data enters from the left.
    let dev = running(&[set(X, 0x15), in_(X, 8), set(Y, 3), in_(Y, 4), in_(NULL, 4)]);
    run(&dev, 4);
    let s = sm(&dev, 0);
    assert_eq!((s.isr, s.isr_count), (0x3150_0000, 12));
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0x0315_0000, 16));
    // Left.
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 0x15), in_(X, 8), set(Y, 3), in_(Y, 4), in_(ISR, 32), in_(OSR, 32)]);
    wr(&dev, CLR + sm_reg(0, SM_SHIFTCTRL), 1 << 18);
    enable(&dev, 1);
    run(&dev, 4);
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0x153, 12));
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0x153, 32), "saturates at 32");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).isr, 0);
}

#[test]
fn mov_copies_inverts_and_reverses() {
    let dev = running(&[
        set(X, 0x13),
        mov(Y, INVERT, X),
        mov(ISR, REVERSE, X),
        mov(OSR, 0, ISR),
        mov(X, 0, NULL),
        mov(M_PC, 0, Y),
    ]);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).y, !0x13);
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0xc800_0000, 0));
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).osr, sm(&dev, 0).osr_count), (0xc800_0000, 0));
    run(&dev, 2);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).pc), (0, (!0x13u32 & 0x1f) as u8));
    // MOV EXEC: the register runs as an instruction on the next cycle.
    let dev = running(&[pull(false, true), ds(mov(M_EXEC, 0, OSR), 3), set(Y, 1)]);
    tx(&dev, 0, u32::from(set(X, 30)));
    run(&dev, 3);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).y), (30, 0));
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, 1);
}

#[test]
fn mov_status_follows_the_fifo_levels_and_the_flags() {
    // TX level < 2.
    let dev = Pio::with_index(0);
    load(&dev, &[mov(X, 0, M_STATUS), jmp(ALWAYS, 0)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0x1f000 | 2);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, u32::MAX);
    tx(&dev, 0, 1);
    tx(&dev, 0, 2);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 0);
    // RX level < 1.
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0x1f000 | (1 << 5) | 1);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, u32::MAX);
    // IRQ flag 5 of this block.
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0x1f000 | (2 << 5) | 5);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 0);
    wr(&dev, IRQ_FORCE, 1 << 5);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, u32::MAX);
}

// -- FIFOs ----------------------------------------------------------------------

#[test]
fn pull_blocks_or_recycles_x() {
    let dev = running(&[set(X, 9), pull(false, true), set(Y, 1), pull(false, false), set(Y, 2)]);
    run(&dev, 10);
    assert_eq!(sm(&dev, 0).pc, 1, "stalled on the empty FIFO");
    assert_eq!(rd(&dev, FDEBUG), 1 << 24, "TXSTALL");
    assert!(Device::next_event_tick(&dev).is_none(), "and costs nothing while it is");
    wr(&dev, FDEBUG, 1 << 24);
    assert_eq!(rd(&dev, FDEBUG), 0);
    run(&dev, 1);
    assert_eq!(rd(&dev, FDEBUG), 1 << 24, "still stalled, so the next cycle sets it again");
    tx(&dev, 0, 0xabcd);
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).osr, sm(&dev, 0).osr_count), (0xabcd, 0));
    wr(&dev, CLR + FDEBUG, 1 << 24);
    assert_eq!(rd(&dev, FDEBUG), 0, "a CLR-alias write of the bit clears the bit");
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).osr, 9, "a non-blocking pull on empty copies X");
    assert_eq!(rd(&dev, FDEBUG), 0, "and is not a stall");
    // IfEmpty: nothing unless the OSR has been shifted out to the threshold.
    let dev = running(&[pull(false, true), out(X, 8), pull(true, true), out(Y, 24), pull(true, true)]);
    tx(&dev, 0, 0x1122_3344);
    tx(&dev, 0, 0x5566_7788);
    run(&dev, 4);
    assert_eq!(sm(&dev, 0).y, 0x11_2233, "the conditional pull did nothing at 8 of 32");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).osr, 0x5566_7788);
}

#[test]
fn push_blocks_drops_or_waits_for_the_threshold() {
    let dev = running(&[set(X, 1), in_(X, 32), push(false, true), jmp(ALWAYS, 1)]);
    run(&dev, 40);
    assert_eq!(rd(&dev, FLEVEL), 0x40);
    assert_eq!(rd(&dev, FSTAT) & 0xf, 1, "RXFULL");
    assert_eq!(sm(&dev, 0).pc, 2, "the fifth push stalls");
    assert_eq!(rd(&dev, FDEBUG), 1, "RXSTALL");
    assert_eq!(rx(&dev, 0), 1);
    run(&dev, 1);
    assert_eq!(rd(&dev, FLEVEL), 0x40, "it went in as soon as there was room");
    // Non-blocking: the data is dropped, the ISR cleared, the flag set.
    let dev = running(&[set(X, 1), in_(X, 32), push(false, false), jmp(ALWAYS, 1)]);
    run(&dev, 40);
    assert_eq!(rd(&dev, FLEVEL), 0x40);
    assert_eq!(rd(&dev, FDEBUG), 1);
    assert_ne!(sm(&dev, 0).pc, 2);
    // IfFull.
    let dev = running(&[in_(NULL, 8), push(true, true), jmp(ALWAYS, 0)]);
    run(&dev, 9);
    assert_eq!(rd(&dev, FLEVEL), 0, "24 bits are not the threshold");
    run(&dev, 2);
    assert_eq!(rd(&dev, FLEVEL), 0x10);
    // Reading an empty FIFO, and writing a full one.
    let dev = Pio::with_index(0);
    rx(&dev, 2);
    assert_eq!(rd(&dev, FDEBUG), 1 << 10, "RXUNDER");
    for word in 0..5 {
        tx(&dev, 1, word);
    }
    assert_eq!(rd(&dev, FDEBUG), (1 << 10) | (1 << 17), "TXOVER");
    assert_eq!(rd(&dev, FLEVEL), 4 << 8);
    assert_eq!(rd(&dev, FSTAT), 0x0d02_0f00);
}

#[test]
fn autopull_and_autopush_run_as_figure_53() {
    // .wrap_target / out x, 32 / in x, 32 / .wrap, both automatic.
    let dev = Pio::with_index(0);
    load(&dev, &[out(X, 32), in_(X, 32)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 1 << 12);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 3 << 16);
    enable(&dev, 1);
    run(&dev, 5);
    assert_eq!(sm(&dev, 0).pc, 0, "stalled on the first OUT");
    assert_eq!(rd(&dev, FDEBUG), 1 << 24);
    for word in 0..4 {
        tx(&dev, 0, 100 + word);
    }
    // The cycle the data arrives refills the OSR and stalls once more.
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).pc, sm(&dev, 0).osr, sm(&dev, 0).osr_count), (0, 100, 0));
    assert_eq!(rd(&dev, FLEVEL), 3);
    // Then OUT and IN alternate, the OSR refilling as the OUT empties it.
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).osr, sm(&dev, 0).osr_count), (100, 101, 0));
    assert_eq!(rd(&dev, FLEVEL), 2);
    run(&dev, 1);
    assert_eq!(rd(&dev, FLEVEL), 0x12, "the IN went straight to the RX FIFO");
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0, 0));
    run(&dev, 6);
    assert_eq!(rd(&dev, FLEVEL), 0x40);
    assert_eq!(sm(&dev, 0).osr_count, 32, "drained");
    for word in 0..4 {
        assert_eq!(rx(&dev, 0), 100 + word);
    }
    run(&dev, 10);
    assert_eq!(sm(&dev, 0).pc, 0);
}

#[test]
fn autopull_corners() {
    // A threshold of 8: the ninth bit waits for a refill, which takes the
    // cycle the OUT would have had.
    let dev = Pio::with_index(0);
    load(&dev, &[out(X, 8), jmp(ALWAYS, 0)]);
    wr(&dev, sm_reg(0, SM_SHIFTCTRL), 0x000c_0000 | (1 << 17) | (8 << 25));
    enable(&dev, 1);
    tx(&dev, 0, 0xaa);
    tx(&dev, 0, 0xbb);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).osr_count, 0, "refill, and stall");
    run(&dev, 1);
    // The OUT empties the OSR to its threshold and refills it in the same
    // cycle.
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).osr, sm(&dev, 0).osr_count), (0xaa, 0xbb, 0));
    run(&dev, 2);
    assert_eq!((sm(&dev, 0).x, sm(&dev, 0).osr_count), (0xbb, 8));
    run(&dev, 5);
    assert_eq!(sm(&dev, 0).pc, 0, "nothing left: stalled");
    // The refill happens beside any instruction, not only an OUT: here a
    // word written while the program spins in a jump.
    let dev = Pio::with_index(0);
    load(&dev, &[jmp(ALWAYS, 0)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 1 << 17);
    enable(&dev, 1);
    run(&dev, 3);
    tx(&dev, 0, 77);
    assert_eq!(rd(&dev, FLEVEL), 1);
    run(&dev, 1);
    assert_eq!((rd(&dev, FLEVEL), sm(&dev, 0).osr, sm(&dev, 0).osr_count), (0, 77, 0));
    // With autopull, PULL is a no-op on a full OSR and a fence on an empty
    // one.
    let dev = Pio::with_index(0);
    load(&dev, &[pull(false, true), set(Y, 1), out(NULL, 32), pull(false, true), set(Y, 2)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 1 << 17);
    tx(&dev, 0, 5);
    tx(&dev, 0, 6);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!((sm(&dev, 0).osr, sm(&dev, 0).y), (5, 1));
    assert_eq!(rd(&dev, FLEVEL), 1, "one pull, not two");
    run(&dev, 3);
    assert_eq!((sm(&dev, 0).osr, sm(&dev, 0).y), (6, 2));
    // MOV to the OSR resets the counter, so the data is not pulled over.
    let dev = Pio::with_index(0);
    load(&dev, &[mov(OSR, INVERT, NULL), out(X, 32)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 1 << 17);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, u32::MAX);
}

#[test]
fn autopush_stalls_on_a_full_fifo_without_shifting() {
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 7), in_(X, 8), jmp(ALWAYS, 1)]);
    wr(&dev, sm_reg(0, SM_SHIFTCTRL), 0x000c_0000 | (1 << 16) | (16 << 20));
    enable(&dev, 1);
    run(&dev, 40);
    assert_eq!(rd(&dev, FLEVEL), 0x40);
    assert_eq!(rd(&dev, FDEBUG), 1);
    let s = sm(&dev, 0);
    assert_eq!((s.pc, s.isr, s.isr_count), (1, 0x0700_0000, 8));
    assert_eq!(rx(&dev, 0), 0x0707_0000);
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).isr, sm(&dev, 0).isr_count), (0, 0));
    assert_eq!(rd(&dev, FLEVEL), 0x40);
}

#[test]
fn joined_fifos_are_eight_deep_one_way() {
    let dev = Pio::with_index(0);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 1 << 30);
    for word in 0..9 {
        tx(&dev, 0, word);
    }
    assert_eq!(rd(&dev, FLEVEL), 8);
    assert_eq!(rd(&dev, FDEBUG), 1 << 16, "the ninth overflowed");
    assert_eq!(rd(&dev, FSTAT) & 0x0101_0101, 0x0001_0101, "TX full; RX full and empty");
    assert_eq!(rd(&dev, INTR) & 0x11, 0);
    // A push into the absent RX FIFO stalls.
    load(&dev, &[push(false, true)]);
    enable(&dev, 1);
    run(&dev, 3);
    assert_eq!(sm(&dev, 0).pc, 0);
    // Changing the join flushes: pio_sm_clear_fifos toggles FJOIN_RX twice.
    wr(&dev, XOR + sm_reg(0, SM_SHIFTCTRL), 1 << 31);
    assert_eq!(rd(&dev, FLEVEL), 0);
    assert_eq!(rd(&dev, FSTAT) & 0x0101_0101, 0x0101_0101, "both joins: neither FIFO exists");
    wr(&dev, XOR + sm_reg(0, SM_SHIFTCTRL), 1 << 31);
    // Joined the other way: eight words of RX.
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 3), in_(X, 32), push(false, true), jmp(ALWAYS, 1)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 1 << 31);
    enable(&dev, 1);
    run(&dev, 60);
    assert_eq!(rd(&dev, FLEVEL), 0x80);
    assert_eq!(rd(&dev, FSTAT) & 0x0101_0101, 0x0101_0001, "TX full and empty; RX full");
    for _ in 0..8 {
        assert_eq!(rx(&dev, 0), 3);
    }
}

#[test]
fn the_rx_fifo_as_random_access_registers() {
    // FJOIN_RX_PUT: the state machine writes, the system reads.
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 11), in_(X, 32), put(Some(2)), set(Y, 1), mov(ISR, INVERT, NULL), put(None)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), (1 << 15) | (3 << 30));
    assert_eq!(rd(&dev, sm_reg(0, SM_SHIFTCTRL)) >> 30, 0, "PUT clears FJOIN_TX and FJOIN_RX");
    enable(&dev, 1);
    run(&dev, 6);
    assert_eq!(rd(&dev, RXF0_PUTGET0 + 8), 11);
    assert_eq!(rd(&dev, RXF0_PUTGET0 + 4), u32::MAX);
    assert_eq!(rd(&dev, FSTAT) & 0x0101, 0x0101, "the RX FIFO itself is gone");
    wr(&dev, RXF0_PUTGET0, 5);
    assert_eq!(rd(&dev, RXF0_PUTGET0), 0, "and the system cannot write");
    // FJOIN_RX_GET: the system writes, the state machine reads.
    let dev = Pio::with_index(0);
    load(&dev, &[get(Some(3)), out(X, 32), set(Y, 1), get(None), out(Y, 32)]);
    wr(&dev, SET_ALIAS + sm_reg(1, SM_SHIFTCTRL), 1 << 14);
    wr(&dev, RXF0_PUTGET0 + 16 + 12, 0x1111);
    wr(&dev, RXF0_PUTGET0 + 16 + 4, 0x2222);
    assert_eq!(rd(&dev, RXF0_PUTGET0 + 16 + 12), 0, "and cannot read them back");
    enable(&dev, 2);
    run(&dev, 5);
    assert_eq!((sm(&dev, 1).x, sm(&dev, 1).y), (0x1111, 0x2222));
    // Both: scratch storage for the state machine, invisible to the system.
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 6), in_(X, 32), put(Some(1)), get(Some(1)), out(Y, 32)]);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 3 << 14);
    enable(&dev, 1);
    run(&dev, 5);
    assert_eq!(sm(&dev, 0).y, 6);
    assert_eq!(rd(&dev, RXF0_PUTGET0 + 4), 0);
}

// -- IRQ flags and interrupts ---------------------------------------------------

#[test]
fn irq_flags_reach_the_interrupt_lines_through_the_enables() {
    let dev = running(&[irq_set(1), irq_wait(6), set(X, 1)]);
    let (_w0, irq0) = watch(&dev, "irq0");
    let (_w1, irq1) = watch(&dev, "irq1");
    wr(&dev, IRQ0_INTE, 1 << 9);
    wr(&dev, IRQ1_INTE, 1 << 14);
    assert_eq!(Device::next_event_tick(&dev), Some(1), "the flag is an event");
    run(&dev, 1);
    assert_eq!(rd(&dev, IRQ), 1 << 1);
    assert!(irq0.is_high() && !irq1.is_high());
    assert_eq!(rd(&dev, IRQ0_INTS), 1 << 9);
    run(&dev, 1);
    assert!(irq1.is_high());
    run(&dev, 20);
    assert_eq!(sm(&dev, 0).pc, 1, "waiting for flag 6 to be cleared");
    assert!(Device::next_event_tick(&dev).is_none());
    // hw_clear_bits on a write-one-to-clear register clears exactly the bit.
    wr(&dev, CLR + IRQ, 1 << 6);
    assert_eq!(rd(&dev, IRQ), 1 << 1);
    assert!(!irq1.is_high());
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 2);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, 1);
    wr(&dev, IRQ, 1 << 1);
    assert!(!irq0.is_high());
    // INTF asserts the line and is invisible to the state machines; the FIFO
    // status bits are interrupt sources too.
    wr(&dev, IRQ1_INTF, 1 << 8);
    assert!(irq1.is_high());
    assert_eq!(rd(&dev, IRQ), 0);
    wr(&dev, IRQ1_INTF, 0);
    wr(&dev, IRQ0_INTE, 1 << 4);
    assert!(irq0.is_high(), "SM0's TX FIFO is not full");
    for word in 0..4 {
        tx(&dev, 0, word);
    }
    assert!(!irq0.is_high());
}

#[test]
fn state_machines_synchronise_on_a_flag() {
    // SM0: wait 1 irq 4 / set x, 1.  SM1: [3 cycles of nop] / irq 4.
    let dev = Pio::with_index(0);
    load(&dev, &[wait(1, W_IRQ, 4), set(X, 1), jmp(ALWAYS, 2), NOP, NOP, NOP, irq_set(4), jmp(ALWAYS, 7)]);
    wr(&dev, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 3)));
    enable(&dev, 3);
    run(&dev, 4);
    assert_eq!((sm(&dev, 0).pc, rd(&dev, IRQ)), (0, 1 << 4), "raised by cycle 3");
    // "Observable to all state machines on the next cycle", and the wait
    // clears it.
    run(&dev, 1);
    assert_eq!((sm(&dev, 0).pc, rd(&dev, IRQ)), (1, 0));
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).x, 1);
    // REL: the state machine's number is added to the two low bits.
    let dev = Pio::with_index(0);
    load(&dev, &[irq_set(IRQ_REL | 1), irq_set(IRQ_REL | 7), jmp(ALWAYS, 2)]);
    enable(&dev, 0b1100);
    run(&dev, 2);
    assert_eq!(rd(&dev, IRQ), (1 << 3) | (1 << 0) | (1 << 5) | (1 << 6));
    // Set and clear on the same cycle: the set wins.
    let dev = Pio::with_index(0);
    load(&dev, &[irq_set(2), jmp(ALWAYS, 1), irq_clear(2), jmp(ALWAYS, 3)]);
    wr(&dev, IRQ_FORCE, 1 << 2);
    wr(&dev, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 2)));
    enable(&dev, 3);
    run(&dev, 1);
    assert_eq!(rd(&dev, IRQ), 1 << 2);
    // wait 0 irq: until it is clear, without touching it.
    let dev = running(&[wait(0, W_IRQ, 3), set(X, 1)]);
    wr(&dev, IRQ_FORCE, 1 << 3);
    run(&dev, 5);
    assert_eq!(sm(&dev, 0).pc, 0);
    wr(&dev, IRQ, 1 << 3);
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).x, 1);
}

#[test]
fn neighbouring_blocks_share_flags_and_start_together() {
    let pio0 = Pio::with_index(0);
    let pio1 = Pio::with_index(1);
    let pio2 = Pio::with_index(2);
    assert!(pio1.join(&pio0.group()) && pio2.join(&pio0.group()));
    assert!(!Pio::with_index(1).join(&pio0.group()), "the slot is taken");
    // PIO0 raises flag 3 of the next block and flag 5 of the previous one.
    load(&pio0, &[irq_set(IRQ_NEXT | 3), irq_set(IRQ_PREV | 5), jmp(ALWAYS, 2)]);
    // PIO1 waits for its own flag 3; PIO2 waits for PIO0's flag 0 ("next",
    // wrapping) and then reads PIO1's flag ("prev") through STATUS.
    load(&pio1, &[wait(1, W_IRQ, 3), set(X, 1), irq_set(IRQ_PREV), jmp(ALWAYS, 3)]);
    load(&pio2, &[wait(1, W_IRQ, IRQ_NEXT), set(X, 2), jmp(ALWAYS, 2)]);
    // One write to PIO1's CTRL starts SM0 of all three on the same cycle.
    wr(&pio1, CTRL, 1 | (1 << 16) | (1 << 20) | (1 << 24) | (1 << 26));
    assert_eq!((rd(&pio0, CTRL), rd(&pio1, CTRL), rd(&pio2, CTRL)), (1, 1, 1));
    run(&pio0, 1);
    assert_eq!(rd(&pio1, IRQ), 1 << 3);
    run(&pio0, 1);
    assert_eq!(rd(&pio2, IRQ), 1 << 5);
    assert_eq!((sm(&pio1, 0).pc, rd(&pio1, IRQ)), (1, 0), "seen on the next cycle");
    run(&pio0, 2);
    assert_eq!(rd(&pio0, IRQ), 1, "PIO1 raised a flag of PIO0's");
    run(&pio0, 2);
    assert_eq!((sm(&pio2, 0).x, rd(&pio0, IRQ)), (2, 0));
    // NEXTPREV_SM_DISABLE.
    wr(&pio2, CTRL, 1 | (1 << 20) | (1 << 25));
    assert_eq!((rd(&pio0, CTRL), rd(&pio1, CTRL), rd(&pio2, CTRL)), (0, 1, 1));
    // A block on its own has no neighbours: the flags read zero and the
    // writes go nowhere.
    let alone = running(&[irq_set(IRQ_NEXT | 1), wait(1, W_IRQ, IRQ_PREV | 1)]);
    run(&alone, 5);
    assert_eq!((rd(&alone, IRQ), sm(&alone, 0).pc), (0, 1));
}

// -- forced instructions --------------------------------------------------------

#[test]
fn an_instruction_written_to_instr_runs_at_once() {
    let dev = Pio::with_index(0);
    load(&dev, &[jmp(ALWAYS, 0), set(Y, 4), jmp(ALWAYS, 2)]);
    // While disabled, and ignoring its delay field.
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(ds(set(X, 17), 31)));
    assert_eq!(sm(&dev, 0).x, 17);
    assert_eq!(sm(&dev, 0).pc, 0, "PC does not advance");
    enable(&dev, 1);
    run(&dev, 5);
    assert_eq!(sm(&dev, 0).pc, 0, "in the hang loop");
    // A forced jump breaks out of it (§11.5.7's example).
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(jmp(ALWAYS, 1)));
    assert_eq!(rd(&dev, sm_reg(0, SM_ADDR)), 1);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, 0, "the write took that cycle");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).y, 4);
    // One that stalls is latched until it completes.
    let dev = Pio::with_index(0);
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(pull(false, true)));
    assert_eq!(rd(&dev, sm_reg(0, SM_EXECCTRL)) >> 31, 1, "EXEC_STALLED");
    assert_eq!(rd(&dev, sm_reg(0, SM_INSTR)), u32::from(pull(false, true)));
    run(&dev, 50);
    assert!(Device::next_event_tick(&dev).is_none());
    tx(&dev, 0, 0x55);
    run(&dev, 1);
    assert_eq!(rd(&dev, sm_reg(0, SM_EXECCTRL)) >> 31, 0);
    assert_eq!(sm(&dev, 0).osr, 0x55);
    // "This can be cleared by ... writing a NOP to INSTR", or a restart.
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(pull(false, true)));
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(NOP));
    assert_eq!(rd(&dev, sm_reg(0, SM_EXECCTRL)) >> 31, 0);
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(pull(false, true)));
    wr(&dev, SET_ALIAS + CTRL, 1 << 4);
    assert_eq!(rd(&dev, sm_reg(0, SM_EXECCTRL)) >> 31, 0);
    assert_eq!(rd(&dev, CTRL), 0, "the strobe reads back clear");
}

#[test]
fn sm_restart_clears_what_the_datasheet_lists() {
    let dev = running(&[set(X, 3), mov(OSR, 0, X), out(NULL, 4), in_(X, 8), ds(set(Y, 2), 31)]);
    run(&dev, 6);
    let before = sm(&dev, 0);
    assert_eq!((before.isr_count, before.osr_count), (8, 4));
    wr(&dev, SET_ALIAS + CTRL, 1 << 4);
    let after = sm(&dev, 0);
    assert_eq!((after.isr, after.isr_count, after.osr_count), (0, 0, 32));
    assert_eq!((after.x, after.y, after.osr, after.pc), (before.x, before.y, before.osr, before.pc));
    assert_eq!(after.pc, 5);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 0, "the delay counter went too: the next instruction ran");
}

// -- pins -----------------------------------------------------------------------

/// A block on a 30-pin bank, with `pins` handed to it the way
/// `pio_gpio_init` does.
fn on_pins(pins: &[usize]) -> (Pio, IoBank) {
    let io = io_bank0::with_pins(30);
    let dev = Pio::with_index(0);
    assert!(dev.attach(io.bank()));
    for n in pins {
        mux(&io, *n, FUNCSEL_PIO0);
    }
    (dev, io)
}

/// `gpio_set_function`.
fn mux(io: &IoBank, n: usize, funcsel: u32) {
    let bank = io.bank();
    bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ PAD_IE) & (PAD_IE | PAD_OD));
    bank.write_reg(4 + 8 * n as u64, funcsel, AliasOp::Write, crate::dev::rp2::pins::testkit::A)
        .unwrap();
    bank.pad_write(n, AliasOp::Clear, PAD_ISO);
}

/// Records every level a wire is driven to, with the tick the PIO stands
/// on when it is.
#[derive(Debug)]
struct Trace {
    group: Arc<Group>,
    edges: Mutex<Vec<(u64, bool)>>,
    count: AtomicU32,
}

impl WireSink for Trace {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.count.fetch_add(1, Ordering::Relaxed);
        self.edges
            .lock()
            .push((self.group.current_tick(), level.is_high()));
    }
}

fn trace(dev: &Pio, io: &IoBank, port: &str) -> (Arc<Wire>, Arc<Trace>) {
    let id = WireIdAllocator::new().alloc();
    let sink = Arc::new(Trace {
        group: dev.group(),
        edges: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        count: AtomicU32::new(0),
    });
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    io.connect(port, WireSource::new(Arc::clone(&wire), id)).unwrap();
    sink.edges.lock().clear();
    sink.count.store(0, Ordering::Relaxed);
    (wire, sink)
}

#[test]
fn a_square_wave_reaches_its_pin_on_the_right_ticks() {
    // The datasheet's squarewave: four cycles a period.
    let (dev, io) = on_pins(&[7]);
    let (_wire, edges) = trace(&dev, &io, "gpio7");
    load(&dev, &[set(S_PINDIRS, 1), ds(set(PINS, 1), 1), set(PINS, 0), jmp(ALWAYS, 1)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 7, 1));
    enable(&dev, 1);
    // Cycle 0 turns the pin round (it was pulled down: no edge), cycle 1
    // raises it, cycle 3 lowers it, cycle 5 raises it.
    assert_eq!(Device::next_event_tick(&dev), Some(1));
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOE), 1 << 7);
    assert_eq!(Device::next_event_tick(&dev), Some(2));
    // However it is advanced, every edge is driven with the device standing
    // on the tick after the cycle that made it.
    run(&dev, 1);
    run(&dev, 7);
    Device::advance_to(&dev, 1000);
    let seen = edges.edges.lock().clone();
    let highs: Vec<u64> = seen.iter().filter(|e| e.1).map(|e| e.0).collect();
    let lows: Vec<u64> = seen.iter().filter(|e| !e.1).map(|e| e.0).collect();
    assert_eq!(highs[..3], [2, 6, 10]);
    assert_eq!(lows[..3], [1, 4, 8], "the first is the pad starting to drive low");
    assert!(highs.windows(2).all(|w| w[1] - w[0] == 4));
    assert_eq!(highs.len(), 250);
    assert!(io.bank().pin_level(7) == (rd(&dev, DBG_PADOUT) >> 7 & 1 != 0));
    // At a divisor of 2.5 the period is ten cycles, in steps of 2 and 3.
    let (dev, io) = on_pins(&[0]);
    let (_wire, edges) = trace(&dev, &io, "gpio0");
    load(&dev, &[set(S_PINDIRS, 1), ds(set(PINS, 1), 1), set(PINS, 0), jmp(ALWAYS, 1)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), PINCTRL_SET1);
    wr(&dev, sm_reg(0, SM_CLKDIV), (2 << 16) | (128 << 8));
    wr(&dev, SET_ALIAS + CTRL, 1 | (1 << 8));
    Device::advance_to(&dev, 500);
    let highs: Vec<u64> = edges.edges.lock().iter().filter(|e| e.1).map(|e| e.0).collect();
    assert_eq!(highs[..4], [4, 14, 24, 34]);
    assert!(highs.windows(2).all(|w| w[1] - w[0] == 10));
}

#[test]
fn a_pin_not_muxed_to_the_block_is_neither_driven_nor_an_event() {
    let (dev, io) = on_pins(&[]);
    let (_wire, edges) = trace(&dev, &io, "gpio3");
    load(&dev, &[set(S_PINDIRS, 1), set(PINS, 1), set(PINS, 0), jmp(ALWAYS, 1)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 3, 1));
    enable(&dev, 1);
    // Nothing to see: the next "event" is only the end of the look-ahead.
    assert_eq!(Device::next_event_tick(&dev), Some(u64::from(LOOKAHEAD_MIN)));
    Device::advance_to(&dev, 100_000);
    assert_eq!(edges.count.load(Ordering::Relaxed), 0);
    assert!(Device::next_event_tick(&dev).unwrap() > 100_000 + 1000, "the look-ahead has grown");
    // Muxing the pin in switches the present level through, and from then
    // on each edge is an event.
    mux(&io, 3, FUNCSEL_PIO0);
    let level = rd(&dev, DBG_PADOUT) >> 3 & 1 != 0;
    assert_eq!(io.bank().pin_level(3), level);
    assert_eq!(Device::next_event_tick(&dev), Some(now(&dev) + 1));
    run(&dev, 3);
    assert!(edges.count.load(Ordering::Relaxed) >= 2);
    // And handing it to the SIO takes it away again.
    mux(&io, 3, 5);
    assert!(!io.bank().pin_level(3));
}

#[test]
fn out_set_and_side_set_map_onto_the_pins_by_priority() {
    let (dev, _io) = on_pins(&[]);
    // OUT to 8 pins from GPIO 28, wrapping after 31.
    load(&dev, &[pull(false, true), out(O_PINDIRS, 8), out(PINS, 8), mov(PINS, INVERT, NULL), mov(M_PINDIRS, 0, NULL)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(28, 8, 0, 0));
    enable(&dev, 1);
    tx(&dev, 0, 0xa5ff);
    run(&dev, 3);
    assert_eq!(rd(&dev, DBG_PADOE), 0xf000_000f);
    assert_eq!(rd(&dev, DBG_PADOUT), 0x5000_000a);
    run(&dev, 2);
    assert_eq!((rd(&dev, DBG_PADOUT), rd(&dev, DBG_PADOE)), (0xf000_000f, 0));
    // Side-set over SET on the same pin, in the same state machine; and the
    // optional form, with its enable bit.
    let dev = Pio::with_index(0);
    load(&dev, &[ds(set(PINS, 0b11), 0b10000), ds(set(PINS, 0), 0b11000), ds(set(PINS, 0b10), 0b00011)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 4, 2) | (4 << 10) | (2 << 29));
    wr(&dev, SET_ALIAS + sm_reg(0, SM_EXECCTRL), 1 << 30);
    enable(&dev, 1);
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOUT), 0b10 << 4, "side 0 beat the SET's bit 0");
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOUT), 0b01 << 4, "side 1");
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOUT), 0b10 << 4, "no side-set: the enable bit was clear");
    run(&dev, 3);
    assert_eq!(sm(&dev, 0).pc, 3, "and the three low bits were a delay");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 0, "after which the jmp 0 that fills the memory ran");
    // SIDE_PINDIR: side-set to the directions.
    let dev = Pio::with_index(0);
    load(&dev, &[ds(NOP, 0b10000), ds(NOP, 0)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), (9 << 10) | (1 << 29));
    wr(&dev, SET_ALIAS + sm_reg(0, SM_EXECCTRL), 1 << 29);
    enable(&dev, 1);
    run(&dev, 1);
    assert_eq!((rd(&dev, DBG_PADOE), rd(&dev, DBG_PADOUT)), (1 << 9, 0));
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOE), 0);
    // Across state machines the highest-numbered write wins, per pin.
    let dev = Pio::with_index(0);
    load(&dev, &[set(PINS, 0b01), jmp(ALWAYS, 1), set(PINS, 0b10), jmp(ALWAYS, 3)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 0, 2));
    wr(&dev, sm_reg(2, SM_PINCTRL), pinctrl(0, 0, 1, 2));
    wr(&dev, sm_reg(2, SM_INSTR), u32::from(jmp(ALWAYS, 2)));
    enable(&dev, 0b101);
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOUT), 0b101, "SM2 took GPIO1; SM0 kept GPIO0");
    // A stalled instruction's side-set happens once, on its first cycle.
    let dev = Pio::with_index(0);
    load(&dev, &[ds(pull(false, true), 0b10000), ds(NOP, 0)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), 1 << 29);
    wr(&dev, sm_reg(1, SM_PINCTRL), PINCTRL_SET1);
    enable(&dev, 1);
    run(&dev, 2);
    assert_eq!(rd(&dev, DBG_PADOUT), 1);
    wr(&dev, sm_reg(1, SM_INSTR), u32::from(set(PINS, 0)));
    run(&dev, 5);
    assert_eq!(rd(&dev, DBG_PADOUT), 0, "the stalled pull did not drive it again");
}

#[test]
fn sticky_and_inline_enable() {
    // SM1 sticks its OUT on GPIO 0; SM0 writes the same pin every cycle and
    // loses.
    let dev = Pio::with_index(0);
    load(&dev, &[set(PINS, 0), jmp(ALWAYS, 0), set(PINS, 1), jmp(ALWAYS, 3)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), PINCTRL_SET1);
    wr(&dev, sm_reg(1, SM_PINCTRL), PINCTRL_SET1);
    wr(&dev, SET_ALIAS + sm_reg(1, SM_EXECCTRL), 1 << 17);
    wr(&dev, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 2)));
    enable(&dev, 3);
    run(&dev, 6);
    assert_eq!(rd(&dev, DBG_PADOUT), 1);
    // Without OUT_STICKY the lower state machine gets through between the
    // higher one's writes.
    wr(&dev, CLR + sm_reg(1, SM_EXECCTRL), 1 << 17);
    run(&dev, 2);
    assert_eq!(rd(&dev, DBG_PADOUT), 0);
    // INLINE_OUT_EN: bit 7 of the OUT data says whether to write at all.
    let dev = Pio::with_index(0);
    load(&dev, &[pull(false, true), out(PINS, 8), out(PINS, 8)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 4, 0, 0));
    wr(&dev, SET_ALIAS + sm_reg(0, SM_EXECCTRL), (1 << 18) | (7 << 19));
    enable(&dev, 1);
    tx(&dev, 0, 0x0f85);
    run(&dev, 2);
    assert_eq!(rd(&dev, DBG_PADOUT), 5);
    run(&dev, 1);
    assert_eq!(rd(&dev, DBG_PADOUT), 5, "enable clear: not written");
}

#[test]
fn inputs_come_through_two_flipflops_unless_bypassed() {
    let (dev, io) = on_pins(&[]);
    mux(&io, 5, 5);
    mux(&io, 6, 5);
    // in pins, 2 with IN_BASE = 5, autopushed: one sample a cycle.
    load(&dev, &[in_(PINS, 2)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0);
    wr(&dev, sm_reg(0, SM_PINCTRL), 5 << 15);
    wr(&dev, sm_reg(0, SM_SHIFTCTRL), 0x000c_0000 | (1 << 16) | (2 << 20) | (1 << 31));
    wr(&dev, INPUT_SYNC_BYPASS, 1 << 6);
    enable(&dev, 1);
    run(&dev, 2);
    // Both pins rise before cycle 2.
    io.bank().set_external(5, Some(true));
    io.bank().set_external(6, Some(true));
    run(&dev, 4);
    let samples: Vec<u32> = (0..6).map(|_| rx(&dev, 0) >> 30).collect();
    // GPIO 6 is seen by cycle 2 itself, GPIO 5 by cycle 4.
    assert_eq!(samples, [0, 0, 0b10, 0b10, 0b11, 0b11]);
    // IN_COUNT masks the pins above it, for MOV as for IN.
    let (dev, io) = on_pins(&[]);
    for n in 0..4 {
        mux(&io, n, 5);
        io.bank().set_external(n, Some(true));
    }
    load(&dev, &[mov(X, 0, PINS), jmp(ALWAYS, 0)]);
    enable(&dev, 1);
    run(&dev, 4);
    assert_eq!(sm(&dev, 0).x, 0xf);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_SHIFTCTRL), 2);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_PINCTRL), 1 << 15);
    run(&dev, 4);
    assert_eq!(sm(&dev, 0).x, 0b11, "two pins from GPIO 1");
}

/// §10.6.2.2: a block Non-secure code reaches and one it does not share no
/// flags and no `CTRL` strobes, and the Non-secure one reads Secure pins as
/// low.
#[test]
fn blocks_of_different_security_are_strangers_and_secure_pins_read_low() {
    let (pio0, io) = on_pins(&[]);
    let pio1 = Pio::with_index(1);
    let pio2 = Pio::with_index(2);
    assert!(pio1.join(&pio0.group()) && pio2.join(&pio0.group()));
    for n in 0..4 {
        mux(&io, n, 5);
        io.bank().set_external(n, Some(true));
    }
    // Through the synchronisers.
    run(&pio0, 4);
    // PIO1 opened to Non-secure code (NSP): PIO0 and PIO2 are denied it,
    // on every pin. GPIO 0 and 1 granted to Non-secure code.
    let mut denied = [0u32; crate::dev::rp2::pins::MAX_PINS];
    denied.fill((1 << FUNCSEL_PIO0) | (1 << (FUNCSEL_PIO0 + 2)));
    io.bank().set_ns_functions(&denied);
    io.bank()
        .set_security(0b11, crate::core::space::RequesterId::ANONYMOUS);
    // PIO0 raises flag 3 of the next block (PIO1) and flag 5 of the
    // previous (PIO2); PIO1 reads the pins and raises a flag of PIO0's.
    load(&pio0, &[irq_set(IRQ_NEXT | 3), irq_set(IRQ_PREV | 5), jmp(ALWAYS, 2)]);
    load(&pio1, &[mov(X, 0, PINS), irq_set(IRQ_PREV | 1), jmp(ALWAYS, 2)]);
    load(&pio2, &[mov(X, 0, PINS), jmp(ALWAYS, 1)]);
    // PIO0's NEXTPREV write starts its own SM0 and PIO2's, not PIO1's.
    wr(&pio0, CTRL, 1 | (1 << 16) | (1 << 20) | (1 << 24) | (1 << 26));
    assert_eq!((rd(&pio0, CTRL), rd(&pio1, CTRL), rd(&pio2, CTRL)), (1, 0, 1));
    enable(&pio1, 1);
    run(&pio0, 6);
    assert_eq!(rd(&pio1, IRQ), 0, "PIO0 cannot reach PIO1's flags");
    assert_eq!(rd(&pio2, IRQ), 1 << 5, "but can its fellow Secure block's");
    assert_eq!(rd(&pio0, IRQ), 0, "nor PIO1 PIO0's");
    // All four pins are high: PIO1 sees the two granted, PIO2 all four.
    assert_eq!(sm(&pio1, 0).x & 0xf, 0b0011);
    assert_eq!(sm(&pio2, 0).x & 0xf, 0b1111);
    // All three Secure again: one domain, every pin.
    denied.fill(0b111 << FUNCSEL_PIO0);
    io.bank().set_ns_functions(&denied);
    wr(&pio0, sm_reg(0, SM_INSTR), u32::from(jmp(ALWAYS, 0)));
    run(&pio0, 4);
    assert_eq!(rd(&pio1, IRQ), 1 << 3);
    wr(&pio1, sm_reg(0, SM_INSTR), u32::from(jmp(ALWAYS, 0)));
    run(&pio0, 4);
    assert_eq!(sm(&pio1, 0).x & 0xf, 0b1111);
    // All three Non-secure: one domain again, and every block reads only
    // the two granted pins.
    io.bank().set_ns_functions(&[0; crate::dev::rp2::pins::MAX_PINS]);
    wr(&pio2, sm_reg(0, SM_INSTR), u32::from(jmp(ALWAYS, 0)));
    run(&pio0, 4);
    assert_eq!(sm(&pio2, 0).x & 0xf, 0b0011);
}

#[test]
fn a_wait_on_a_pin_sleeps_until_the_edge() {
    let (dev, io) = on_pins(&[]);
    for n in [2, 3, 9, 10] {
        mux(&io, n, 5);
    }
    // wait 1 gpio 2 / wait 0 pin 1 (IN_BASE 2: GPIO 3) / wait 1 jmppin+1
    // (JMP_PIN 9: GPIO 10) / jmp pin (GPIO 9) / ...
    load(&dev, &[wait(1, W_GPIO, 2), wait(0, W_PIN, 1), wait(1, W_JMPPIN, 1), jmp(PIN, 7), set(X, 1), jmp(ALWAYS, 5)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), 2 << 15);
    wr(&dev, SET_ALIAS + sm_reg(0, SM_EXECCTRL), 9 << 24);
    io.bank().set_external(3, Some(true));
    enable(&dev, 1);
    run(&dev, 100);
    assert_eq!(sm(&dev, 0).pc, 0);
    assert!(Device::next_event_tick(&dev).is_none(), "asleep");
    io.bank().set_external(2, Some(true));
    run(&dev, 2);
    assert_eq!(sm(&dev, 0).pc, 0, "still in the synchroniser");
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 1);
    run(&dev, 50);
    assert_eq!(sm(&dev, 0).pc, 1, "GPIO 3 is high");
    io.bank().set_external(3, Some(false));
    run(&dev, 3);
    assert_eq!(sm(&dev, 0).pc, 2);
    io.bank().set_external(10, Some(true));
    io.bank().set_external(9, Some(true));
    run(&dev, 3);
    assert_eq!(sm(&dev, 0).pc, 3);
    run(&dev, 1);
    assert_eq!(sm(&dev, 0).pc, 7, "jmp pin, taken");
}

#[test]
fn a_block_reads_its_own_output_three_cycles_later() {
    // SM0 raises GPIO 4 at cycle 1; SM1 samples it every cycle.
    let (dev, _io) = on_pins(&[4]);
    load(&dev, &[set(S_PINDIRS, 1), set(PINS, 1), jmp(ALWAYS, 2), in_(PINS, 1)]);
    wr(&dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 4, 1));
    wr(&dev, sm_reg(1, SM_PINCTRL), 4 << 15);
    wr(&dev, sm_reg(1, SM_EXECCTRL), (3 << 12) | (3 << 7));
    wr(&dev, sm_reg(1, SM_SHIFTCTRL), 0x000c_0000 | (1 << 16) | (1 << 20) | (1 << 31));
    wr(&dev, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 3)));
    enable(&dev, 3);
    run(&dev, 8);
    let samples: Vec<u32> = (0..8).map(|_| rx(&dev, 1) >> 31).collect();
    // Driven by cycle 1, on the pad at tick 2, through the flipflops for
    // cycle 4.
    assert_eq!(samples, [0, 0, 0, 0, 1, 1, 1, 1]);
}

// -- the lazy model -------------------------------------------------------------

/// What a test does to a block at a given tick.
#[derive(Debug, Clone, Copy)]
enum Act {
    Write(u64, u32),
    Read(u64),
    Pin(usize, bool),
}

/// Build a block, apply `script`, and return the state at each of its
/// steps and at `end`. `step` says how to advance between the script's
/// ticks: 0 for one call per gap, otherwise that many ticks at a time.
fn play(setup: &dyn Fn(&Pio), script: &[(u64, Act)], end: u64, step: u64) -> Vec<(Block, u32)> {
    let (dev, io) = on_pins(&[1]);
    for n in [0, 2] {
        mux(&io, n, 5);
    }
    setup(&dev);
    let mut out = Vec::new();
    let goto = |tick: u64| {
        if step == 0 {
            Device::advance_to(&dev, tick);
        } else {
            while now(&dev) < tick {
                Device::advance_to(&dev, (now(&dev) + step).min(tick));
            }
        }
    };
    for (tick, act) in script {
        goto(*tick);
        let read = match *act {
            Act::Write(offset, value) => {
                wr(&dev, offset, value);
                0
            }
            Act::Read(offset) => rd(&dev, offset),
            Act::Pin(n, level) => {
                io.bank().set_external(n, Some(level));
                0
            }
        };
        out.push((block(&dev), read));
    }
    goto(end);
    out.push((block(&dev), rd(&dev, DBG_PADOUT)));
    out
}

#[test]
fn advancing_in_one_stride_equals_advancing_tick_by_tick() {
    // Three state machines at three divisors: a UART-like transmitter with
    // delays and side-set on GPIO 1, a receiver sampling GPIO 1 and waiting
    // on GPIO 0, and a third that trades IRQ flags with the first.
    let setup = |dev: &Pio| {
        load(
            dev,
            &[
                // 0: SM0
                ds(pull(false, true), 0b1_0001),
                ds(set(X, 7), 0b0_0011),
                ds(out(PINS, 1), 0),
                ds(jmp(X_DEC, 2), 0b0_0010),
                ds(irq_wait(4), 0b1_0000),
                jmp(ALWAYS, 0),
                // 6: SM1
                wait(1, W_GPIO, 0),
                ds(in_(PINS, 1), 2),
                jmp(PIN, 7),
                ds(push(false, false), 1),
                jmp(ALWAYS, 6),
                // 11: SM2
                wait(1, W_IRQ, IRQ_REL | 2),
                ds(mov(X, INVERT, X), 5),
                in_(X, 3),
                jmp(ALWAYS, 11),
            ],
        );
        wr(dev, sm_reg(0, SM_PINCTRL), pinctrl(1, 1, 1, 1) | (1 << 10) | (1 << 29));
        wr(dev, sm_reg(0, SM_CLKDIV), (3 << 16) | (77 << 8));
        wr(dev, sm_reg(0, SM_INSTR), u32::from(set(S_PINDIRS, 1)));
        wr(dev, sm_reg(1, SM_PINCTRL), 1 << 15);
        wr(dev, sm_reg(1, SM_EXECCTRL), 0x1f000 | (2 << 24));
        wr(dev, sm_reg(1, SM_CLKDIV), (1 << 16) | (128 << 8));
        wr(dev, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 6)));
        wr(dev, sm_reg(2, SM_SHIFTCTRL), 0x000c_0000 | (1 << 16) | (9 << 20));
        wr(dev, sm_reg(2, SM_CLKDIV), 7 << 16);
        wr(dev, sm_reg(2, SM_INSTR), u32::from(jmp(ALWAYS, 11)));
        wr(dev, IRQ0_INTE, 0xff00);
        wr(dev, SET_ALIAS + CTRL, 0b111 | (0b111 << 8));
    };
    let script = [
        (3, Act::Write(TXF0, 0x5a)),
        (40, Act::Pin(0, true)),
        (41, Act::Read(FSTAT)),
        (97, Act::Write(TXF0, 0xc3)),
        (130, Act::Read(sm_reg(0, SM_ADDR))),
        (200, Act::Write(IRQ, 0xff)),
        (201, Act::Pin(2, true)),
        (260, Act::Read(RXF0 + 4)),
        (300, Act::Write(TXF0, 0x0f)),
        (301, Act::Write(sm_reg(1, SM_CLKDIV), 2 << 16)),
        (333, Act::Pin(0, false)),
        (480, Act::Write(IRQ, 0xff)),
        (481, Act::Write(SET_ALIAS + CTRL, 1 << 5)),
        (600, Act::Read(RXF0 + 8)),
        (777, Act::Write(CLR + CTRL, 2)),
        (900, Act::Write(IRQ, 0xff)),
        (1500, Act::Read(FLEVEL)),
    ];
    let stepped = play(&setup, &script, 5000, 1);
    assert_eq!(play(&setup, &script, 5000, 0), stepped, "one stride per gap");
    assert_eq!(play(&setup, &script, 5000, 13), stepped, "thirteen ticks at a time");
    // The script did something: words arrived, the flags moved.
    assert!(stepped.iter().any(|(_, read)| *read != 0));
}

#[test]
fn a_stalled_or_idle_block_asks_for_nothing() {
    let dev = Pio::with_index(0);
    assert!(Device::next_event_tick(&dev).is_none());
    Device::advance_to(&dev, 1_000_000_000);
    assert_eq!(now(&dev), 1_000_000_000);
    // Running, then stalled on its FIFO: the look-ahead finds the stall and
    // there is nothing to wake for.
    load(&dev, &[set(X, 3), jmp(X_DEC, 1), pull(false, true)]);
    enable(&dev, 1);
    assert!(Device::next_event_tick(&dev).is_none());
    Device::advance_to(&dev, 2_000_000_000);
    assert_eq!(sm(&dev, 0).pc, 2);
    // A free-running one with nothing to show wakes only for its look-ahead,
    // which grows.
    let dev = Pio::with_index(0);
    load(&dev, &[jmp(X_DEC, 0)]);
    wr(&dev, sm_reg(0, SM_EXECCTRL), 0);
    enable(&dev, 1);
    let first = Device::next_event_tick(&dev).unwrap();
    assert_eq!(first, u64::from(LOOKAHEAD_MIN));
    for _ in 0..8 {
        let next = Device::next_event_tick(&dev).unwrap();
        Device::advance_to(&dev, next);
    }
    let gap = Device::next_event_tick(&dev).unwrap() - now(&dev);
    assert_eq!(gap, u64::from(LOOKAHEAD_MAX));
    assert_eq!(sm(&dev, 0).x, 0u32.wrapping_sub(now(&dev) as u32));
    // A register access brings the bound back down.
    rd(&dev, FSTAT);
    assert_eq!(Device::next_event_tick(&dev).unwrap() - now(&dev), u64::from(LOOKAHEAD_MAX));
    wr(&dev, FDEBUG, 0);
    assert_eq!(Device::next_event_tick(&dev).unwrap() - now(&dev), u64::from(LOOKAHEAD_MIN));
}

#[test]
fn dreq_lines_follow_the_fifos() {
    let dev = Pio::with_index(0);
    let (_w0, tx_dreq) = watch(&dev, "tx-dreq1");
    let (_w1, rx_dreq) = watch(&dev, "rx-dreq1");
    assert!(dev.connect("tx-dreq4", WireSource::new(Wire::builder().build_shared(), WireIdAllocator::new().alloc())).is_err());
    assert!(tx_dreq.is_high() && !rx_dreq.is_high());
    for word in 0..4 {
        tx(&dev, 1, word);
    }
    assert!(!tx_dreq.is_high());
    // pull / in osr, 32 / push: a connected DREQ is an event.
    load(&dev, &[pull(false, true), in_(OSR, 32), push(false, true)]);
    enable(&dev, 2);
    assert_eq!(Device::next_event_tick(&dev), Some(1));
    run(&dev, 1);
    assert!(tx_dreq.is_high());
    assert_eq!(Device::next_event_tick(&dev), Some(3));
    run(&dev, 2);
    assert!(rx_dreq.is_high());
    assert_eq!(rx(&dev, 1), 0);
    assert!(!rx_dreq.is_high());
}

// -- snapshots ------------------------------------------------------------------

#[test]
fn a_snapshot_mid_program_resumes_identically() {
    let program = [
        ds(pull(false, true), 0b1_0001),
        ds(set(X, 7), 0b0_0011),
        ds(out(PINS, 1), 0),
        ds(jmp(X_DEC, 2), 0b0_0010),
        in_(OSR, 8),
        ds(irq_wait(IRQ_REL | 1), 3),
        jmp(ALWAYS, 0),
    ];
    let build = || {
        let (dev, io) = on_pins(&[1]);
        load(&dev, &program);
        for n in 0..2 {
            wr(&dev, sm_reg(n, SM_PINCTRL), pinctrl(1, 1, 1, 1) | (1 << 10) | (1 << 29));
            wr(&dev, sm_reg(n, SM_CLKDIV), ((3 + n as u32) << 16) | (77 << 8));
            wr(&dev, sm_reg(n, SM_SHIFTCTRL), 0x000c_0000 | (1 << 16) | (24 << 20));
        }
        wr(&dev, IRQ1_INTE, 0x0200);
        (dev, io)
    };
    let (saved, saved_io) = build();
    wr(&saved, SET_ALIAS + CTRL, 0b11 | (0b11 << 8));
    for word in [0x1234_5678u32, 0x9abc_def0, 0x0f0f_0f0f] {
        tx(&saved, 0, word);
        tx(&saved, 1, !word);
    }
    wr(&saved, sm_reg(3, SM_INSTR), u32::from(pull(false, true)));
    saved_io.bank().set_external(0, Some(true));
    // Mid-word, mid-delay, with one state machine in its IRQ wait and a
    // forced instruction latched.
    Device::advance_to(&saved, 157);
    let (restored, restored_io) = build();
    crate::dev::rp2::round_trip(&saved_io, &restored_io);
    crate::dev::rp2::round_trip(&saved, &restored);
    assert_eq!(block(&restored), block(&saved));
    assert_eq!(now(&restored), 157);
    assert_eq!(rd(&restored, sm_reg(3, SM_EXECCTRL)) >> 31, 1);
    assert_eq!(restored_io.bank().pin_level(1), saved_io.bank().pin_level(1));
    // Both continue the same way, through the same pokes.
    for (tick, offset, value) in [(300u64, IRQ, 0xffu32), (455, TXF0, 7), (456, TXF0 + 12, 9), (800, IRQ, 0xff)] {
        for dev in [&saved, &restored] {
            Device::advance_to(dev, tick);
            wr(dev, offset, value);
        }
        assert_eq!(block(&restored), block(&saved), "at tick {tick}");
    }
    for dev in [&saved, &restored] {
        Device::advance_to(dev, 3000);
    }
    assert_eq!(block(&restored), block(&saved));
    assert_eq!(rx(&restored, 0), rx(&saved, 0));
    // A reset puts the block back, and leaves the cursor where it was.
    Device::reset(&restored, ResetKind::Cold);
    assert_eq!((rd(&restored, CTRL), rd(&restored, FLEVEL)), (0, 0));
    assert_eq!((rd(&restored, DBG_PADOE), rd(&restored, IRQ1_INTE)), (0, 0));
    assert_eq!(rd(&restored, sm_reg(1, SM_CLKDIV)), 0x0001_0000);
    assert_eq!(now(&restored), 3000);
}

/// What the scheduler does with a lazily advanced device: take it to the
/// tick it asked to be woken at. Returns that tick.
fn wake(dev: &Pio) -> u64 {
    let next = Device::next_event_tick(dev).expect("a running program asks to be woken");
    Device::advance_to(dev, next);
    next
}

/// Where a running group asks to be woken is not in its registers: it is how
/// far the look-ahead got, which depends on how many look-aheads came before
/// it undisturbed. The scheduler ends a round there and brings the group up
/// to it, so a restored group that started its look-ahead over stood on a
/// different tick from the saved one at the same instant, and cut the
/// machine's time into different rounds.
///
/// The test above could not see it. It moves both devices to ticks of its
/// own choosing and writes a register between each, which starts every
/// look-ahead over on both sides; and it compares the blocks, not where the
/// group stands or when it next wants to run.
#[test]
fn a_restored_group_asks_to_be_woken_where_the_saved_one_does() {
    // State machine 0 spins flat out and shows nothing; state machine 1 is
    // parked on an empty TX FIFO.
    let build = || {
        let dev = Pio::with_index(0);
        load(&dev, &[jmp(ALWAYS, 0), pull(false, true), jmp(ALWAYS, 1)]);
        dev
    };
    let saved = build();
    wr(&saved, sm_reg(1, SM_INSTR), u32::from(jmp(ALWAYS, 1)));
    enable(&saved, 0b11);
    // Undisturbed, the bound grows: each wake-up is further off than the last.
    let first = wake(&saved);
    let second = wake(&saved);
    let third = wake(&saved);
    assert!(third - second > second - first, "{first} {second} {third}");
    // Somebody catches the group up part of the way to the next one, which
    // the copy run ahead survives.
    let next = Device::next_event_tick(&saved).expect("still running");
    let mid = third + (next - third) / 3;
    Device::advance_to(&saved, mid);
    assert_eq!(Device::next_event_tick(&saved), Some(next));
    assert!(sm(&saved, 1).blocked, "parked");

    let restored = build();
    crate::dev::rp2::round_trip(&saved, &restored);
    assert_eq!(now(&restored), mid);
    assert_eq!(block(&restored), block(&saved));
    assert!(sm(&restored, 1).blocked, "and not looked at again");
    assert_eq!(
        Device::next_event_tick(&restored),
        Some(next),
        "the look-ahead the saved group was holding, not a new one from here"
    );
    for n in 0..6 {
        assert_eq!(wake(&restored), wake(&saved), "wake-up {n}");
        assert_eq!(now(&restored), now(&saved));
        assert_eq!(block(&restored), block(&saved), "wake-up {n}");
    }
    // A second snapshot, taken right on a wake-up, where there is no copy
    // part-way through: the bound alone has to come back.
    let again = build();
    crate::dev::rp2::round_trip(&saved, &again);
    for n in 0..4 {
        assert_eq!(wake(&again), wake(&saved), "wake-up {n} of the second");
    }
    assert_eq!(block(&again), block(&saved));
}

#[test]
fn an_irq_wait_loop_is_an_event_each_time_round() {
    // set x, 4 / again: irq wait 0 / jmp x-- again / halt: jmp halt, at a
    // divisor of 100, with nobody looking but the interrupt handler.
    let dev = Pio::with_index(0);
    load(&dev, &[set(X, 4), irq_wait(0), jmp(X_DEC, 1), jmp(ALWAYS, 3)]);
    wr(&dev, sm_reg(0, SM_CLKDIV), 100 << 16);
    let (_wire, irq0) = watch(&dev, "irq0");
    wr(&dev, SET_ALIAS + IRQ0_INTE, 1 << 8);
    wr(&dev, SET_ALIAS + CTRL, 1 | (1 << 8));
    let mut taken = 0;
    // The program ends in a loop, which wakes the look-ahead for ever.
    while let Some(next) = Device::next_event_tick(&dev).filter(|next| *next < 100_000) {
        Device::advance_to(&dev, next);
        if irq0.is_high() {
            taken += 1;
            // The handler, some cycles later.
            Device::advance_to(&dev, next + 37);
            wr(&dev, IRQ, 1);
            assert!(!irq0.is_high());
        }
    }
    assert_eq!(taken, 5);
    assert_eq!(irq0.rises(), 5);
    assert_eq!(sm(&dev, 0).pc, 3);
}


#[test]
fn the_resets_line_resets_one_block_and_leaves_its_neighbours_running() {
    use crate::dev::rp2::resetin::testkit as line;

    let io = io_bank0::with_pins(30);
    let pio0 = Pio::with_index(0);
    let pio1 = Pio::with_index(1);
    assert!(pio1.join(&pio0.group()));
    assert!(pio0.attach(io.bank()));
    mux(&io, 7, FUNCSEL_PIO0);
    let pin = line::released(&pio0);
    let (_w, irq0) = watch(&pio0, "irq0");

    // PIO0 drives GPIO7 high and raises its flag 0; PIO1 counts.
    let program = [set(S_PINDIRS, 1), set(PINS, 1), irq_set(0), jmp(ALWAYS, 3)];
    let start = |dev: &Pio| {
        load(dev, &program);
        wr(dev, sm_reg(0, SM_PINCTRL), pinctrl(0, 0, 7, 1));
        wr(dev, SET_ALIAS + IRQ0_INTE, 1 << 8);
        enable(dev, 1);
    };
    start(&pio0);
    load(&pio1, &[jmp(X_DEC, 0)]);
    enable(&pio1, 1);
    tx(&pio0, 2, 0xdead_beef);
    run(&pio0, 10);
    assert!(io.bank().pin_level(7) && irq0.is_high());
    assert_eq!(rd(&pio0, FLEVEL), 1 << 16);
    let counted = sm(&pio1, 0).x;

    // `reset_block(RESET_PIO0)`.
    line::set(&pin, true);
    assert!(!io.bank().pin_level(7), "the pad output is gone");
    assert!(!irq0.is_high());
    assert_eq!(line::rd(&pio0, FSTAT), 0, "a held block reads zero");
    line::wr(&pio0, SET_ALIAS + CTRL, 1);
    run(&pio0, 10);
    assert_eq!(sm(&pio0, 0).pc, 0, "and runs nothing");
    // The block next door is in the same group and a different reset.
    assert_eq!(sm(&pio1, 0).x, counted.wrapping_sub(10));
    assert_eq!(rd(&pio1, CTRL), 1);

    line::set(&pin, false);
    line::assert_reset_registers(&pio0, &Pio::with_index(0));
    assert_eq!(rd(&pio0, CTRL), 0);
    assert_eq!(rd(&pio0, FSTAT), 0x0f00_0f00);
    assert_eq!(rd(&pio0, sm_reg(0, SM_INSTR)), 0, "the program is gone");
    // The pin binding survived: the same program drives the pin again.
    start(&pio0);
    run(&pio0, 3);
    assert!(io.bank().pin_level(7) && irq0.is_high());
}

/// A square wave of half-period `half` on pin function 4 (the PWM's), for
/// a waveform nobody observes.
#[derive(Debug)]
struct Square {
    bank: Arc<crate::dev::rp2::pins::PinBank>,
    function: Arc<crate::dev::rp2::pins::PinFunction>,
    pins: u64,
    half: u64,
}

impl crate::dev::rp2::pins::PinWave for Square {
    fn wave(&self, tick: u64, pins: u64) -> Option<u64> {
        let pins = pins & self.pins & self.function.selected();
        if pins == 0 {
            return None;
        }
        let high = (tick / self.half) % 2 == 1;
        self.bank
            .present(&self.function, pins, if high { pins } else { 0 }, pins);
        Some((tick / self.half + 1) * self.half)
    }
}

#[test]
fn a_forced_instruction_sees_an_unobserved_waveform_on_its_own_cycle() {
    let (dev, io) = on_pins(&[]);
    let bank = io.bank();
    let function = bank.function(4);
    let wave = Arc::new(Square {
        bank: Arc::clone(bank),
        function: Arc::clone(&function),
        pins: 1 << 10,
        half: 100,
    });
    bank.wave_source(Arc::downgrade(&wave) as alloc::sync::Weak<dyn crate::dev::rp2::pins::PinWave>);
    bank.set_live(&function, 1 << 10, 1 << 10);
    mux(&io, 10, 4);
    assert_eq!(bank.lazy_pins(), 1 << 10, "nobody observes it");
    // IN_BASE = 10, IN_COUNT = 1; state machine 0 never enabled.
    wr(&dev, sm_reg(0, SM_PINCTRL), 10 << 15);
    wr(&dev, sm_reg(0, SM_SHIFTCTRL), 1);
    let exec_at = |t: u64| {
        Device::advance_to(&io, t);
        Device::advance_to(&dev, t);
        wr(&dev, sm_reg(0, SM_INSTR), u32::from(mov(X, 0, PINS)));
        sm(&dev, 0).x
    };
    assert_eq!(exec_at(50), 0);
    assert_eq!(exec_at(150), 1, "high from 100 to 200");
    // Through the synchronisers the cycle 201 sees 199, and 202 sees 200.
    assert_eq!(exec_at(201), 1);
    assert_eq!(exec_at(202), 0);
    // Bypassed, the cycle itself.
    wr(&dev, INPUT_SYNC_BYPASS, 1 << 10);
    assert_eq!(exec_at(300), 1);
    assert_eq!(exec_at(399), 1);
    assert_eq!(exec_at(400), 0);
    // Nothing was scheduled for it.
    assert_eq!(Device::next_event_tick(&io), None);
}

#[test]
fn a_program_that_can_exec_anything_samples_every_pin() {
    let dev = Pio::with_index(0);
    load(&dev, &[out(O_EXEC, 16)]);
    enable(&dev, 1);
    assert_eq!(dev.window.group().state.lock().core.sampled_pins(), u32::MAX);
    let dev = Pio::with_index(0);
    load(&dev, &[mov(M_EXEC, 0, X)]);
    enable(&dev, 1);
    assert_eq!(dev.window.group().state.lock().core.sampled_pins(), u32::MAX);
    // A stalled forced WAIT on GPIO 7, its state machine disabled.
    let dev = Pio::with_index(0);
    wr(&dev, sm_reg(0, SM_INSTR), u32::from(wait(1, W_GPIO, 7)));
    assert_eq!(dev.window.group().state.lock().core.sampled_pins(), 1 << 7);
}
