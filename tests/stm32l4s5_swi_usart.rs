//! A secure element on a single-wire link whose host end is a USART, polled
//! with transmit flags through a command (rsemu #225).
//!
//! UART4 of an `stm32l4s5` is the host end of a `bus::swi` link
//! (`swi = "se-host"`, `timing = "brr"`) — the Coldcard Mk4's wiring — and an
//! `atmel.atecc` is the part, on its own 1 MHz oscillator or on `hse / 8`, a
//! crystal it shares with the USART's kernel clock. Hand-assembled Thumb-2
//! firmware wakes the part, sends a `Nonce`, and then sends the transmit flag
//! every 0.44 ms until the part answers (DS40002249B §8.3.2), the way
//! production firmware does. The part is busy for the whole of `Nonce`'s
//! execution time (§9.4) and ignores those flags (§8.2), and the command ends
//! while one is on the wire; the part must find the next whole flag and
//! answer it.
//!
//! What the part finds the next flag by is the gap between two tokens: two
//! token frames of idle line, which the tokens inside one flag never leave
//! (rsemu #214). The USART hands the link its frames from its own catch-up,
//! though, and before #225 the part stamped each token where it stood — zero
//! or two frames from the token before inside one flag — and misframed every
//! flag after the busy spell. So a tap between the USART's link and the
//! part's reads the tick the part stamped each token with (the last field of
//! its snapshot, `ResyncTail::last_tok`), and the test asserts that the
//! tokens of every flag are one host frame apart in the part's own ticks.
//!
//! Sources: RM0432 Rev 9 §6.4 (RCC), §50 (USART); DS40002249B §8; the Thumb
//! encodings from the ARMv7-M ARM (DDI 0403, A7.7).

#![cfg(all(feature = "machine-stm32l4s5", feature = "dev-atecc"))]

use std::sync::{Arc, Mutex};

use rsemu::bus::swi::{SwiLink, SwiSlave, Token, links, tokens_of};
use rsemu::core::Device;
use rsemu::core::clock::GlobalTime;
use rsemu::core::hosts::HostObjects;
use rsemu::core::space::MemAttrs;
use rsemu::core::state::{MachineShape, StateReader, StateWriter};
use rsemu::core::value::Width;
use rsemu::dev::atmel::atecc;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l4s5";

const RCC_APB1ENR1: u64 = 0x4002_1058;
/// `UART4EN`, bit 19 of `RCC_APB1ENR1` (RM0432 §6.4.19).
const UART4EN: u64 = 1 << 19;
const UART4: u32 = 0x4000_4c00;
const CR1: u16 = 0x00;
const BRR: u16 = 0x0c;
const ISR: u16 = 0x1c;
const RDR: u16 = 0x24;
const TDR: u16 = 0x28;
/// `UE`, `RE`, `TE` and `M1`: seven data bits, as the data sheet asks of the
/// host UART (DS40002249B §9.3.2, note 1).
const CR1_ON: u64 = 1 | 1 << 2 | 1 << 3 | 1 << 28;
const ISR_RXNE: u16 = 1 << 5;
const ISR_TC: u16 = 1 << 6;
const ISR_TXE: u16 = 1 << 7;

/// The core and `PCLK1` out of reset on this board: the MSI, 4 MHz.
const KERNEL_HZ: u64 = 4_000_000;
/// SysTick counts on the core clock.
const COUNTS_PER_US: u64 = 4;
/// 230.4 kBaud at 4 MHz, to the nearest divider: 235 294 Bd, 2 % fast.
const BRR_TOKENS: u32 = 17;
/// 115.2 kBaud, for the wake: a `0x00` frame then holds the line low for 70 µs.
const BRR_WAKE: u32 = 35;
/// One host frame, start bit, seven data bits and a stop bit, in ps.
const HOST_FRAME_PS: u64 = 9 * BRR_TOKENS as u64 * 1_000_000_000_000 / KERNEL_HZ;
/// How often the firmware sends the transmit flag, in µs.
const PERIOD_US: u64 = 440;

const ENTRY: u32 = 0x100;
const TABLE: u32 = 0x800;
const STACK: u32 = 0x2001_0000;
const RECORD: u32 = 0x2000_1000;
const MARKER: u32 = 0x2000_0100;
const DONE_MARK: u32 = 0xa5;
/// `RandOut`: a count, 32 bytes and a CRC, a token per bit.
const ANSWER_TOKENS: u32 = 35 * 8;

// ---------------------------------------------------------------------------
// The tap: between the USART's link and the part's, reading the part's stamp
// ---------------------------------------------------------------------------

/// Forwards everything the USART sends to the part, and after each token
/// reads back the tick the part stamped it with.
struct Tap {
    part: Arc<SwiLink>,
    device: Mutex<Option<Arc<dyn Device>>>,
    stamps: Mutex<Vec<u64>>,
}

impl std::fmt::Debug for Tap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Tap").finish_non_exhaustive()
    }
}

impl Tap {
    fn stamp(&self) {
        let device = self.device.lock().unwrap().clone();
        let Some(device) = device else { return };
        let mut shape = MachineShape::new();
        shape.add_device("se", atecc::ATECC_CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w
                .chunk("se", atecc::ATECC_CLASS.name, atecc::ATECC_CLASS.version)
                .unwrap();
            device.save(&mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let (_, _, body) = reader.load_raw("se").unwrap();
        // The snapshot's last field: the tick the last token began on.
        let last = u64::from_le_bytes(body[body.len() - 8..].try_into().unwrap());
        self.stamps.lock().unwrap().push(last);
    }
}

impl SwiSlave for Tap {
    fn token(&self, token: Token, low_ns: u64) {
        self.part.deliver(token, low_ns);
        self.stamp();
    }

    fn token_at(&self, token: Token, low_ns: u64, from_present_ps: i64) {
        self.part.deliver_at(token, low_ns, from_present_ps);
        self.stamp();
    }

    fn next_token(&self) -> Option<Token> {
        self.part.recv()
    }
}

// ---------------------------------------------------------------------------
// The firmware
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — T3, A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `STR Rt, [Rn, #imm5*4]` — T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// `STRB Rt, [Rn, #imm5]` — T1, A7.7.160.
fn strb_imm(t: u16, n: u16, off: u16) -> u16 {
    0x7000 | (off << 6) | (n << 3) | t
}

/// `MOVS Rd, #imm8` — T1, A7.7.75.
fn movs(d: u16, imm8: u16) -> u16 {
    0x2000 | (d << 8) | imm8
}

/// `ADDS Rd, Rn, #imm3` — T1, A7.7.3.
fn adds_imm(d: u16, n: u16, imm3: u16) -> u16 {
    0x1c00 | (imm3 << 6) | (n << 3) | d
}

/// `ADDS Rd, Rn, Rm` — T1, A7.7.4.
fn adds_reg(d: u16, n: u16, m: u16) -> u16 {
    0x1800 | (m << 6) | (n << 3) | d
}

/// `SUBS Rd, Rn, Rm` — T1, A7.7.175.
fn subs_reg(d: u16, n: u16, m: u16) -> u16 {
    0x1a00 | (m << 6) | (n << 3) | d
}

/// `LSLS Rd, Rm, #imm5` — T1, A7.7.68.
fn lsls(d: u16, m: u16, imm5: u16) -> u16 {
    (imm5 << 6) | (m << 3) | d
}

/// `LSRS Rd, Rm, #imm5` — T1, A7.7.70.
fn lsrs(d: u16, m: u16, imm5: u16) -> u16 {
    0x0800 | (imm5 << 6) | (m << 3) | d
}

/// `TST Rn, Rm` — T1, A7.7.189.
fn tst(n: u16, m: u16) -> u16 {
    0x4200 | (m << 3) | n
}

/// `CMP Rn, Rm` — T1, A7.7.28.
fn cmp_reg(n: u16, m: u16) -> u16 {
    0x4280 | (m << 3) | n
}

/// `CMP Rn, #imm8` — T1, A7.7.27.
fn cmp_imm(n: u16, imm8: u16) -> u16 {
    0x2800 | (n << 8) | imm8
}

const EQ: u16 = 0;
const NE: u16 = 1;
const CC: u16 = 3;

struct Asm {
    code: Vec<u16>,
}

impl Asm {
    fn at(&self) -> usize {
        self.code.len()
    }

    fn push(&mut self, half: u16) {
        self.code.push(half);
    }

    fn li(&mut self, r: u16, value: u32) {
        self.code.extend(movw(r, value as u16));
        let [a, b] = movw(r, (value >> 16) as u16);
        self.code.extend([a | 0x0080, b]); // MOVT
    }

    /// A conditional branch to `target`.
    fn bcond(&mut self, cond: u16, target: usize) {
        let at = self.at();
        let delta = (target as isize - (at as isize + 2)) as i16;
        assert!((-128..128).contains(&delta), "branch out of range");
        self.push(0xd000 | (cond << 8) | (delta as u16 & 0xff));
    }

    /// A placeholder for a forward conditional branch, patched by `land`.
    fn bcond_fwd(&mut self, cond: u16) -> (usize, u16) {
        self.push(0);
        (self.at() - 1, cond)
    }

    fn land(&mut self, (at, cond): (usize, u16)) {
        let target = self.at();
        let delta = (target as isize - (at as isize + 2)) as i16;
        assert!((0..128).contains(&delta), "branch out of range");
        self.code[at] = 0xd000 | (cond << 8) | (delta as u16 & 0xff);
    }

    fn b(&mut self, target: usize) {
        let at = self.at();
        let delta = (target as isize - (at as isize + 2)) as i16;
        assert!((-1024..1024).contains(&delta), "branch out of range");
        self.push(0xe000 | (delta as u16 & 0x7ff));
    }

    /// `rd` = SysTick counts since the start, `(r3 - CVR) mod 2^24`: the
    /// counter counts down from `0xFFFFFF` (DDI 0403 B3.3.3). `r1` is SysTick.
    fn elapsed(&mut self, rd: u16) {
        self.push(ldr_imm(rd, 1, 8));
        self.push(subs_reg(rd, 3, rd));
        self.push(lsls(rd, rd, 8));
        self.push(lsrs(rd, rd, 8));
    }

    /// Spin until `ISR` has one of `mask`'s bits set; `r0` is UART4.
    fn wait_isr(&mut self, mask: u16) {
        let top = self.at();
        self.push(ldr_imm(5, 0, ISR));
        self.push(movs(6, mask));
        self.push(tst(5, 6));
        self.bcond(EQ, top);
    }
}

/// What the firmware's script says, a word an entry.
const OP_SEND: u32 = 0;
const OP_BRR: u32 = 1 << 30;
const OP_SPIN: u32 = 2 << 30;
const OP_END: u32 = 0xffff_ffff;

/// The script: the wake, tWHI, the command flag and a `Nonce`; then, after
/// the end marker, how long to wait before the first poll and the period, in
/// SysTick counts.
fn script(delay_us: u64) -> Vec<u32> {
    let mut s = vec![
        OP_BRR | BRR_WAKE,
        OP_SEND,
        OP_BRR | BRR_TOKENS,
        // tWHI, 1.5 ms (DS40002249B §7.1.1), and a margin.
        OP_SPIN | (2_000 * COUNTS_PER_US) as u32,
    ];
    let mut byte = |value: u8| {
        for token in tokens_of(value) {
            s.push(OP_SEND | u32::from(token.0));
        }
    };
    byte(0x77); // the command flag (DS40002249B Table 8-1)
    for value in atecc::command(atecc::OP_NONCE, 0x00, 0x0000, &[0x5a; 20]) {
        byte(value);
    }
    s.push(OP_END);
    s.push((delay_us * COUNTS_PER_US) as u32);
    s.push((PERIOD_US * COUNTS_PER_US) as u32);
    s
}

/// The firmware image.
///
/// ```text
///   r0 = UART4, r1 = SysTick, r2 = the script, r3 = SysTick at start,
///   r7 = where the answer goes
/// script:
///   r4 = *r2++
///   end   → polls
///   send  → wait TXE; TDR = r4
///   brr   → wait TC; CR1 &= ~UE; BRR = r4; CR1 |= UE
///   spin  → wait r4 counts
/// polls:
///   r4 = elapsed + *r2++   (the first poll)
/// wait:
///   if RXNE → answer
///   if elapsed < r4 → wait
///   send the eight tokens of 0x88, each after TXE; r4 += *r2 (the period)
///   → wait
/// answer:
///   r4 = the record's end
///   each RXNE: *r7++ = RDR, until r7 == r4
///   *MARKER = 0xA5; *(MARKER + 4) = r7; b .
/// ```
fn firmware(delay_us: u64) -> Vec<u8> {
    let mut a = Asm { code: Vec::new() };
    a.li(0, UART4);
    a.li(1, 0xe000_e010);
    // SysTick: reload 0xFFFFFF, clear, enable on the core clock.
    a.li(6, 0x00ff_ffff);
    a.push(str_imm(6, 1, 4));
    a.push(movs(6, 0));
    a.push(str_imm(6, 1, 8));
    a.push(movs(6, 5));
    a.push(str_imm(6, 1, 0));
    a.push(ldr_imm(3, 1, 8));
    a.li(2, TABLE);
    a.li(7, RECORD);

    let top = a.at();
    a.push(ldr_imm(4, 2, 0));
    a.push(adds_imm(2, 2, 4));
    a.push(adds_imm(6, 4, 1));
    let to_polls = a.bcond_fwd(EQ);
    a.push(lsrs(6, 4, 30));
    a.push(cmp_imm(6, 1));
    let to_brr = a.bcond_fwd(EQ);
    a.push(cmp_imm(6, 2));
    let to_spin = a.bcond_fwd(EQ);
    // send
    a.wait_isr(ISR_TXE);
    a.push(str_imm(4, 0, TDR));
    a.b(top);
    // brr
    a.land(to_brr);
    a.wait_isr(ISR_TC);
    a.push(ldr_imm(5, 0, CR1));
    a.push(movs(6, 1));
    a.push(subs_reg(6, 5, 6)); // UE is set, so this clears it
    a.push(str_imm(6, 0, CR1));
    a.push(lsls(6, 4, 2));
    a.push(lsrs(6, 6, 2));
    a.push(str_imm(6, 0, BRR));
    a.push(str_imm(5, 0, CR1));
    a.b(top);
    // spin
    a.land(to_spin);
    a.elapsed(5);
    a.push(lsls(6, 4, 2));
    a.push(lsrs(6, 6, 2));
    a.push(adds_reg(6, 5, 6));
    let spin = a.at();
    a.elapsed(5);
    a.push(cmp_reg(5, 6));
    a.bcond(CC, spin);
    a.b(top);

    // polls
    a.land(to_polls);
    a.push(ldr_imm(5, 2, 0));
    a.push(adds_imm(2, 2, 4));
    a.elapsed(4);
    a.push(adds_reg(4, 4, 5));
    let wait = a.at();
    a.push(ldr_imm(5, 0, ISR));
    a.push(movs(6, ISR_RXNE));
    a.push(tst(5, 6));
    let to_answer = a.bcond_fwd(NE);
    a.elapsed(5);
    a.push(cmp_reg(5, 4));
    a.bcond(CC, wait);
    for token in tokens_of(0x88) {
        a.wait_isr(ISR_TXE);
        a.push(movs(5, u16::from(token.0)));
        a.push(str_imm(5, 0, TDR));
    }
    a.push(ldr_imm(5, 2, 0));
    a.push(adds_reg(4, 4, 5));
    a.b(wait);

    // answer
    a.land(to_answer);
    a.li(4, RECORD + ANSWER_TOKENS);
    let take = a.at();
    a.wait_isr(ISR_RXNE);
    a.push(ldr_imm(5, 0, RDR));
    a.push(strb_imm(5, 7, 0));
    a.push(adds_imm(7, 7, 1));
    a.push(cmp_reg(7, 4));
    a.bcond(NE, take);
    a.li(6, MARKER);
    a.push(movs(5, DONE_MARK as u16));
    a.push(str_imm(5, 6, 0));
    a.push(str_imm(7, 6, 4));
    a.push(0xe7fe); // b .

    let table = script(delay_us);
    let mut image = vec![0u8; TABLE as usize + table.len() * 4];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    assert!(
        ENTRY as usize + a.code.len() * 2 <= TABLE as usize,
        "program overlaps its script"
    );
    for (i, half) in a.code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    for (i, word) in table.iter().enumerate() {
        let at = TABLE as usize + i * 4;
        image[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    image
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

/// Where the part's clock comes from.
#[derive(Clone, Copy, Debug)]
enum PartClock {
    /// Its own 1 MHz oscillator, as on the Passport.
    Own,
    /// `hse / 8`: 1 MHz off the crystal the USART's kernel clock comes from.
    Shared,
}

fn board(clock: PartClock) -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let stock = r#"object uart4   "st.usart" { clock = uartclk, variant = "u5", port = "uart4" }"#;
    assert!(entry.source.contains(stock), "UART4's object moved");
    let part_clock = match clock {
        PartClock::Own => "se-osc",
        PartClock::Shared => "hse / 8",
    };
    let host = format!(
        r#"object uart4   "st.usart" {{ clock = pclk1, variant = "u5", swi = "se-host", timing = "brr", kernel-hz = {KERNEL_HZ} }}
  osc se-osc = 1000000 Hz
  object se "atmel.atecc" {{ clock = {part_clock}, part = "atecc608a", seed = 7, interface = "swi", swi = "se" }}"#
    );
    entry.source.replacen(stock, &host, 1)
}

fn peek(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn store(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

/// Wake, `Nonce`, poll; return the answer's bytes and the part's stamps.
fn run(clock: PartClock, delay_us: u64) -> (Vec<u8>, Vec<u64>) {
    let hosts = Arc::new(HostObjects::new());
    let usart_link = links::open(&hosts, "se-host").expect("a link");
    let part_link = links::open(&hosts, "se").expect("a link");
    let tap = Arc::new(Tap {
        part: Arc::clone(&part_link),
        device: Mutex::new(None),
        stamps: Mutex::new(Vec::new()),
    });
    usart_link
        .attach(Arc::clone(&tap) as Arc<dyn SwiSlave>)
        .expect("the tap is the USART's part");

    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.hosts = Arc::clone(&hosts);
    options.realize.media.insert("firmware", firmware(delay_us));
    let registry = catalog::registry().expect("a registry");
    let source = board(clock);
    let mut m = rsemu::machine::build(BOARD, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let part = m.device("se").expect("the part").device().clone();
    *tap.device.lock().unwrap() = Some(part);

    store(
        &m,
        RCC_APB1ENR1,
        peek(&m, RCC_APB1ENR1, Width::U32) | UART4EN,
    );
    store(&m, u64::from(UART4 + u32::from(BRR)), u64::from(BRR_TOKENS));
    store(&m, u64::from(UART4 + u32::from(CR1)), CR1_ON);

    let mut elapsed = 0u64;
    while peek(&m, u64::from(MARKER), Width::U32) != u64::from(DONE_MARK) && elapsed < 100_000_000 {
        m.run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        elapsed += 1_000_000;
    }
    let stamps = tap.stamps.lock().unwrap().clone();
    let done = peek(&m, u64::from(MARKER), Width::U32) == u64::from(DONE_MARK);
    let tokens: Vec<u8> = (RECORD..RECORD + ANSWER_TOKENS)
        .map(|at| peek(&m, u64::from(at), Width::U8) as u8)
        .collect();
    if !done {
        return (Vec::new(), stamps);
    }
    // A token per byte: `0x7F` a one, `0x7D` a zero, least significant bit
    // first (DS40002025A §5).
    let answer = tokens
        .chunks(8)
        .map(|bits| {
            bits.iter().enumerate().fold(0u8, |byte, (k, &t)| {
                assert!(t == 0x7f || t == 0x7d, "not a token: {t:#04x}");
                byte | (u8::from(t == 0x7f) << k)
            })
        })
        .collect();
    (answer, stamps)
}

fn polled_through_nonce_is_answered(clock: PartClock) {
    let frame = HOST_FRAME_PS / 1_000_000; // the part's ticks are microseconds
    let tokens_before = 8 + 8 * atecc::command(atecc::OP_NONCE, 0, 0, &[0; 20]).len();
    // Where the command ends in a flag depends on when the polls begin, so
    // run a period's worth of starts: most end it part way through a flag.
    for delay_us in (0..8).map(|k| 100 + k * PERIOD_US / 8) {
        let (answer, stamps) = run(clock, delay_us);
        // The wake is a token the part never stamps; the command flag and the
        // group are the script's; the rest are the transmit flags.
        assert!(
            stamps.len() > 1 + tokens_before,
            "{clock:?}, {delay_us} µs: no polls"
        );
        let (polls, _) = stamps[1 + tokens_before..].as_chunks::<8>();
        for (n, flag) in polls.iter().enumerate() {
            for pair in flag.windows(2) {
                let gap = pair[1].wrapping_sub(pair[0]);
                assert!(
                    gap.abs_diff(frame) <= 1,
                    "{clock:?}, {delay_us} µs: transmit flag {n}'s tokens are stamped {flag:?}, \
                     not one {frame}-tick frame apart"
                );
            }
        }
        for pair in polls.windows(2) {
            let idle = pair[1][0].saturating_sub(pair[0][7]);
            assert!(
                idle >= 2 * frame,
                "{clock:?}, {delay_us} µs: two flags only {idle} ticks apart"
            );
        }
        assert_eq!(
            answer.len(),
            35,
            "{clock:?}, {delay_us} µs: the part never answered after {} polls",
            polls.len()
        );
        assert_eq!(answer[0], 35, "RandOut's count");
        assert_eq!(atecc::crc16(&answer[..33]), [answer[33], answer[34]]);
    }
}

#[test]
fn a_part_on_its_own_oscillator_answers_a_uart_host_polling_through_nonce() {
    polled_through_nonce_is_answered(PartClock::Own);
}

#[test]
fn a_part_on_the_usart_s_crystal_answers_a_uart_host_polling_through_nonce() {
    polled_through_nonce_is_answered(PartClock::Shared);
}
