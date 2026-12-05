//! The K210's high-speed UART, `UARTHS` (`0x3800_0000`, PLIC source 33).
//!
//! A SiFive-style UART on the TileLink side of the chip, clocked from the
//! CPU clock rather than an APB bus. It is the console of the K210: the boot
//! ROM prints on it, and MaixPy's and Krux's REPLs run on it, so its
//! receiver matters as much as its transmitter.
//!
//! # Registers
//!
//! ```text
//!   0x00  txdata  write: the byte to queue.  read: bit 31 FULL
//!   0x04  rxdata  read: the oldest byte, bit 31 EMPTY (and then no byte)
//!   0x08  txctrl  bit 0 TXEN, bit 1 NSTOP (two stop bits), 18:16 TXCNT
//!   0x0c  rxctrl  bit 0 RXEN, 18:16 RXCNT
//!   0x10  ie      bit 0 TXWM, bit 1 RXWM
//!   0x14  ip      bit 0 TXWM, bit 1 RXWM (read-only)
//!   0x18  div     15:0, baud = clock / (div + 1)
//! ```
//!
//! Both FIFOs are eight deep. A write to `txdata` while it is full is
//! ignored; a read of `rxdata` when it is empty returns `EMPTY` and pops
//! nothing. `ip.TXWM` is set while the transmit FIFO holds *fewer* than
//! `TXCNT` entries, `ip.RXWM` while the receive FIFO holds *more* than
//! `RXCNT`; both are levels that follow the FIFOs and nothing clears them
//! otherwise. `irq` is `ip & ie`, a level.
//!
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of the clock it
//! divides** — on the K210 the CPU clock (the machine file's `clk_cpu`; the
//! SDK's `uarths_init` divides `sysctl_clock_get_freq(SYSCTL_CLOCK_CPU)`). A
//! bit is `div + 1` ticks and a frame is a start bit, eight data bits and
//! one or two stop bits (`NSTOP`). With `TXEN` set the transmitter takes one
//! byte at a time from the FIFO into its shift register and hands it to the
//! character port at the end of its last stop bit — the block's next event —
//! so a guest that polls `FULL` or waits for `TXWM` sees the FIFO drain at
//! line rate. Clearing `TXEN` lets the frame in the shift register finish
//! and starts no other. A host that will not take a byte holds the shift
//! register until it does (back pressure, as `uart.ns16550` has it), which
//! no interactive or test console reaches.
//!
//! **Receiving.** While `RXEN` is set and the receive FIFO has room, a
//! character the host sent enters it — one per frame time at this UART's own
//! rate, so a paste arrives at line rate and never faster than firmware
//! configured. The host's port pushes back rather than overrunning: a byte
//! waits there while `RXEN` is clear or the FIFO is full.
//!
//! The block is lazily advanced: a register access first catches it up to
//! the accessing processor, and the end of the frame on the wire and the
//! next host character are its events.
//!
//! # Not modelled
//!
//! * The reset value of `div` is not given by any source; it is 0 here
//!   `[?]` (the boot ROM leaves it programmed on hardware, and the SDK's
//!   `uarths_init` writes it before use).
//! * Parity and framing errors: the host's characters are always well
//!   framed, and this UART has no error flags to report them in.
//!
//! # Sources
//!
//! The Kendryte K210 datasheet (memory map, interrupt 33); the Kendryte
//! standalone SDK, `lib/drivers/include/uarths.h` and `uarths.c`
//! (Copyright 2018 Canaan Inc., Apache-2.0), for the register layout and
//! field widths — transcribed, not copied; the SiFive FE310-G000 manual's
//! UART chapter for the semantics the K210 shares with it (watermarks,
//! FIFO depth, `div`). No emulator source was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.uarths";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x20;

/// The depth of each FIFO.
pub const FIFO_DEPTH: usize = 8;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "console";

const TXDATA: u64 = 0x00;
const RXDATA: u64 = 0x04;
const TXCTRL: u64 = 0x08;
const RXCTRL: u64 = 0x0c;
const IE: u64 = 0x10;
const IP: u64 = 0x14;
const DIV: u64 = 0x18;

/// `txdata.FULL` and `rxdata.EMPTY`.
const FLAG: u32 = 1 << 31;
/// `TXEN` / `RXEN`.
const EN: u32 = 1 << 0;
/// `txctrl.NSTOP`.
const NSTOP: u32 = 1 << 1;
/// What `txctrl` stores: `TXEN`, `NSTOP`, `TXCNT`.
const TXCTRL_MASK: u32 = 0x0007_0003;
/// What `rxctrl` stores: `RXEN`, `RXCNT`.
const RXCTRL_MASK: u32 = 0x0007_0001;
/// `ip.TXWM` / `ie.TXWM`.
pub const IP_TXWM: u32 = 1 << 0;
/// `ip.RXWM` / `ie.RXWM`.
pub const IP_RXWM: u32 = 1 << 1;

/// "No event".
const NEVER: u64 = u64::MAX;

/// Everything the guest can see or change, plus the line's place in time.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    txctrl: u32,
    rxctrl: u32,
    ie: u32,
    div: u32,
    /// The byte in the shift register, and the tick its last stop bit ends.
    shift: Option<u8>,
    shift_end: u64,
    /// The earliest tick the host's next character can have arrived: one
    /// frame after the last.
    rx_at: u64,
    /// The tick the block has been advanced to.
    tick: u64,
}

impl State {
    fn power_on() -> State {
        State {
            tx: VecDeque::with_capacity(FIFO_DEPTH),
            rx: VecDeque::with_capacity(FIFO_DEPTH),
            txctrl: 0,
            rxctrl: 0,
            ie: 0,
            div: 0,
            shift: None,
            shift_end: 0,
            rx_at: 0,
            tick: 0,
        }
    }

    /// One frame, in ticks: start, eight data bits, one or two stop bits.
    fn frame_ticks(&self) -> u64 {
        let bits = if self.txctrl & NSTOP != 0 { 11 } else { 10 };
        (u64::from(self.div) + 1) * bits
    }

    /// A frame on the receive side: the host sends with one stop bit.
    fn rx_frame_ticks(&self) -> u64 {
        (u64::from(self.div) + 1) * 10
    }

    fn ip(&self) -> u32 {
        let txcnt = ((self.txctrl >> 16) & 7) as usize;
        let rxcnt = ((self.rxctrl >> 16) & 7) as usize;
        let mut ip = 0;
        if self.tx.len() < txcnt {
            ip |= IP_TXWM;
        }
        if self.rx.len() > rxcnt {
            ip |= IP_RXWM;
        }
        ip
    }

    /// Run the line up to `now`: finish a frame whose stop bit has gone,
    /// start the next, take what the host has sent.
    fn step(&mut self, now: u64, port: &dyn CharDevice) {
        loop {
            let mut start = now;
            if let Some(byte) = self.shift {
                if self.shift_end > now {
                    break;
                }
                if !port.write_byte(byte) {
                    // Back pressure: the shift register holds until the host
                    // takes the byte.
                    break;
                }
                self.shift = None;
                // The next frame follows this one's last stop bit.
                start = self.shift_end;
            }
            if self.txctrl & EN == 0 {
                break;
            }
            let Some(byte) = self.tx.pop_front() else {
                break;
            };
            self.shift = Some(byte);
            self.shift_end = start.saturating_add(self.frame_ticks());
        }
        while self.rxctrl & EN != 0 && self.rx.len() < FIFO_DEPTH && self.rx_at <= now {
            let Some(byte) = port.read_byte() else {
                break;
            };
            self.rx.push_back(byte);
            self.rx_at = now.saturating_add(self.rx_frame_ticks());
        }
        self.tick = self.tick.max(now);
    }

    /// The next tick something happens on its own, or [`NEVER`].
    fn next_event(&self, port: &dyn CharDevice) -> u64 {
        let mut next = match self.shift {
            Some(_) if self.shift_end > self.tick => self.shift_end,
            _ => NEVER,
        };
        if self.rxctrl & EN != 0
            && self.rx.len() < FIFO_DEPTH
            && self.rx_at > self.tick
            && port.input_pending() != Some(false)
        {
            next = next.min(self.rx_at);
        }
        next
    }
}

/// The register block and the line behind it.
struct Shared {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    port: Arc<dyn CharDevice>,
    port_name: String,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Uarths");
        s.field("port", &self.port_name);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Shared {
    /// Publish the lock-free numbers and drive `irq`. Called with the state
    /// lock released.
    fn settle(&self) {
        let irq = {
            let state = self.state.lock();
            self.tick.store(state.tick, Ordering::Relaxed);
            let next = state.next_event(&*self.port);
            self.next_event.store(
                if next == NEVER {
                    NEVER
                } else {
                    next.max(state.tick.saturating_add(1))
                },
                Ordering::Relaxed,
            );
            state.ip() & state.ie != 0
        };
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(irq));
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            // Each frame end and each host character at its own tick.
            loop {
                let next = state.next_event(&*self.port);
                if next > tick {
                    break;
                }
                state.step(next, &*self.port);
            }
            state.step(tick, &*self.port);
        }
        self.settle();
    }

    fn read_reg(&self, offset: u64, debug: bool) -> u32 {
        let mut state = self.state.lock();
        match offset {
            TXDATA => {
                if state.tx.len() >= FIFO_DEPTH {
                    FLAG
                } else {
                    0
                }
            }
            RXDATA => {
                let byte = if debug {
                    state.rx.front().copied()
                } else {
                    let byte = state.rx.pop_front();
                    // Room again: what the host has waiting may come in.
                    let now = state.tick;
                    state.step(now, &*self.port);
                    byte
                };
                byte.map_or(FLAG, u32::from)
            }
            TXCTRL => state.txctrl,
            RXCTRL => state.rxctrl,
            IE => state.ie,
            IP => state.ip(),
            DIV => state.div,
            _ => 0,
        }
    }

    fn write_reg(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        match offset {
            TXDATA => {
                if state.tx.len() < FIFO_DEPTH {
                    state.tx.push_back(value as u8);
                }
            }
            TXCTRL => state.txctrl = value & TXCTRL_MASK,
            RXCTRL => state.rxctrl = value & RXCTRL_MASK,
            IE => state.ie = value & (IP_TXWM | IP_RXWM),
            DIV => state.div = value & 0xffff,
            _ => {}
        }
        let now = state.tick;
        state.step(now, &*self.port);
    }
}

impl MemOps for Shared {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            dst.copy_from_slice(&self.read_reg(offset, true).to_le_bytes());
            return Ok(());
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let value = self.read_reg(offset, false);
        self.settle();
        self.lazy.settle(self.next_event_tick());
        dst.copy_from_slice(&value.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A byte queued is a byte on the console; none of it can be made
            // harmless.
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        self.write_reg(offset, u32::from_le_bytes([src[0], src[1], src[2], src[3]]));
        self.settle();
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The K210's high-speed UART.
#[derive(Debug)]
pub struct Uarths {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Uarths {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property or one of the wrong kind.
    pub fn new(props: &Props) -> Result<Uarths> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from(DEFAULT_PORT))?;
        r.finish()?;
        Ok(Uarths::with_port(
            ports::attach(props, &port_name)?,
            port_name,
        ))
    }

    /// Build one against a character device the caller already has.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String) -> Uarths {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            port,
            port_name,
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Uarths { shared, region }
    }

    /// The name of the character port this UART is attached to.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.shared.port_name
    }
}

/// The `k210.uarths` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 high-speed UART (SiFive-style): 8-deep FIFOs, watermark \
              interrupts, frames timed by `div` on its clock, on a character port",
    properties: &[PropertySpec {
        name: "port",
        kind: ValueKind::Str,
        required: false,
        summary: "the character port to attach to, by name (default \"console\")",
    }],
    construct: |props| Ok(Box::new(Uarths::new(props)?)),
};

impl Device for Uarths {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            *state = State {
                tick: state.tick,
                ..State::power_on()
            };
        }
        self.shared.settle();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the UARTHS drives one pin, `irq`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.settle();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.settle();
        }
    }

    fn is_lazy(&self) -> bool {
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
        self.shared.lazy.attach(handle);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        for fifo in [&state.tx, &state.rx] {
            w.write_seq_len(fifo.len() as u64)?;
            for byte in fifo {
                w.write_u8(*byte)?;
            }
        }
        for word in [state.txctrl, state.rxctrl, state.ie, state.div] {
            w.write_u32(word)?;
        }
        w.write_bool(state.shift.is_some())?;
        w.write_u8(state.shift.unwrap_or(0))?;
        w.write_u64(state.shift_end)?;
        w.write_u64(state.rx_at)?;
        w.write_u64(state.tick)
        // The port's queues are the host's, not the machine's.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::power_on();
        for fifo in [&mut state.tx, &mut state.rx] {
            let len = r.read_seq_len(1)? as usize;
            if len > FIFO_DEPTH {
                return Err(Error::State(
                    "a UARTHS snapshot overfills a FIFO".to_string(),
                ));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u8()?);
            }
        }
        state.txctrl = r.read_u32()? & TXCTRL_MASK;
        state.rxctrl = r.read_u32()? & RXCTRL_MASK;
        state.ie = r.read_u32()? & (IP_TXWM | IP_RXWM);
        state.div = r.read_u32()? & 0xffff;
        let shifting = r.read_bool()?;
        let byte = r.read_u8()?;
        state.shift = shifting.then_some(byte);
        state.shift_end = r.read_u64()?;
        state.rx_at = r.read_u64()?;
        state.tick = r.read_u64()?;
        *self.shared.state.lock() = state;
        self.shared.settle();
        Ok(())
    }
}

impl Instance for Uarths {}

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uarths::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("port", ValueKind::Str))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    fn wired() -> (Uarths, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Uarths::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".into());
        (uart, port)
    }

    fn rd(u: &Uarths, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        u.shared.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn wr(u: &Uarths, offset: u64, value: u32) {
        u.shared
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(u: &Uarths, ticks: u64) {
        let now = Device::current_tick(u);
        Device::advance_to(u, now + ticks);
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn probe(u: &Uarths) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        u.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        probe
    }

    /// The SDK's `uarths_init` at a divisor of 9: ten ticks a bit, a hundred a
    /// frame.
    fn init(u: &Uarths) {
        wr(u, DIV, 9);
        wr(u, TXCTRL, EN);
        wr(u, RXCTRL, EN);
        wr(u, IP, 0);
        wr(u, IE, 0);
    }

    #[test]
    fn bytes_leave_at_the_end_of_their_frames() {
        let (u, port) = wired();
        init(&u);
        for b in b"hi" {
            assert_eq!(rd(&u, TXDATA) & FLAG, 0);
            wr(&u, TXDATA, u32::from(*b));
        }
        tick(&u, 99);
        assert!(port.drain().is_empty(), "the first stop bit is not over");
        tick(&u, 1);
        assert_eq!(port.drain(), b"h");
        tick(&u, 99);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"i");
        // Two stop bits make the frame eleven bits long.
        wr(&u, TXCTRL, EN | NSTOP);
        wr(&u, TXDATA, u32::from(b'!'));
        tick(&u, 109);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"!");
    }

    #[test]
    fn the_fifo_fills_and_txen_gates_the_transmitter() {
        let (u, port) = wired();
        wr(&u, DIV, 9);
        for b in 0..9u32 {
            wr(&u, TXDATA, b);
        }
        assert_eq!(
            rd(&u, TXDATA) & FLAG,
            FLAG,
            "eight is full; the ninth was dropped"
        );
        tick(&u, 10_000);
        assert!(port.drain().is_empty(), "TXEN is clear");
        wr(&u, TXCTRL, EN);
        assert_eq!(rd(&u, TXDATA) & FLAG, 0, "one went to the shift register");
        tick(&u, 800);
        assert_eq!(port.drain(), (0..8).collect::<Vec<u8>>());
    }

    #[test]
    fn the_transmit_watermark_follows_the_fifo() {
        let (u, _port) = wired();
        let irq = probe(&u);
        init(&u);
        wr(&u, TXCTRL, EN | (2 << 16));
        assert_eq!(rd(&u, IP) & IP_TXWM, IP_TXWM, "empty is below two");
        wr(&u, IE, IP_TXWM);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
        for b in 0..4u32 {
            wr(&u, TXDATA, b);
        }
        // One in the shift register, three in the FIFO.
        assert_eq!(rd(&u, IP) & IP_TXWM, 0);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 100);
        assert_eq!(rd(&u, IP) & IP_TXWM, 0, "two left is not fewer than two");
        tick(&u, 100);
        assert_eq!(rd(&u, IP) & IP_TXWM, IP_TXWM);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn the_host_types_into_rxdata_at_line_rate() {
        let (u, port) = wired();
        let irq = probe(&u);
        init(&u);
        wr(&u, IE, IP_RXWM);
        port.feed(b"ab");
        tick(&u, 1);
        assert_eq!(
            irq.level.load(Ordering::Relaxed),
            1,
            "RXCNT 0: one byte is above it"
        );
        assert_eq!(rd(&u, RXDATA), u32::from(b'a'));
        assert_eq!(rd(&u, RXDATA), FLAG, "the second is still on the wire");
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 100);
        assert_eq!(rd(&u, RXDATA), u32::from(b'b'));
        assert_eq!(rd(&u, RXDATA) & FLAG, FLAG);
    }

    #[test]
    fn rxen_clear_leaves_the_bytes_with_the_host() {
        let (u, port) = wired();
        wr(&u, DIV, 9);
        port.feed(b"z");
        tick(&u, 1000);
        assert_eq!(rd(&u, RXDATA), FLAG);
        wr(&u, RXCTRL, EN | (1 << 16));
        assert_eq!(rd(&u, IP) & IP_RXWM, 0, "one is not above one");
        assert_eq!(rd(&u, RXDATA), u32::from(b'z'));
    }

    #[test]
    fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
        let (u, port) = wired();
        init(&u);
        port.feed(b"k");
        tick(&u, 1);
        let mut b = [0u8; 4];
        u.shared.read(RXDATA, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(b), u32::from(b'k'));
        assert_eq!(rd(&u, RXDATA), u32::from(b'k'), "still there");
        assert!(
            u.shared
                .write(TXDATA, &[1, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        assert!(
            u.shared
                .read(TXDATA, &mut [0u8; 1], MemAttrs::DEFAULT)
                .is_err()
        );
    }

    #[test]
    fn a_snapshot_round_trips_with_a_frame_on_the_wire() {
        let (saved, port) = wired();
        init(&saved);
        wr(&saved, TXCTRL, EN | (3 << 16));
        wr(&saved, IE, IP_TXWM | IP_RXWM);
        for b in b"abc" {
            wr(&saved, TXDATA, u32::from(*b));
        }
        port.feed(b"q");
        tick(&saved, 30);
        let (restored, other) = wired();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());
        tick(&restored, 70);
        assert_eq!(other.drain(), b"a", "the frame finishes where it was");
    }

    #[test]
    fn properties_are_checked() {
        assert_eq!(
            Uarths::new(&Props::new()).unwrap().port_name(),
            DEFAULT_PORT
        );
        assert!(Uarths::new(&Props::new().with("prot", "x")).is_err());
    }
}
