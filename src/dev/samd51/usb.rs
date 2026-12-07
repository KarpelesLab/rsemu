//! The SAM D5x USB controller in device mode (`samd51.usb`; DS60001507N
//! §38).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `RUNSTDBY`, `MODE` (7; 0 is device) |
//! | `0x02`, `0x03` | `SYNCBUSY` (always zero), `QOSCTRL` |
//! | `0x08` | `CTRLB`: `DETACH` (0, reset 1), `UPRSM`, `SPDCONF`, `NREPLY`, `GNAK`, `LPMHDSK` |
//! | `0x0a` | `DADD`: `DADD` (6:0), `ADDEN` (7) |
//! | `0x0c`, `0x0d` | `STATUS` (full speed, J state: `0x40`), `FSMSTATUS` |
//! | `0x10` | `FNUM`: `FNUM` (13:3) |
//! | `0x14`, `0x18`, `0x1c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `SUSPEND`, `SOF`, `EORST`, `WAKEUP`, `EORSM`, `UPRSM`, `RAMACER`, `LPMNYET`, `LPMSUSP` |
//! | `0x20` | `EPINTSMRY`: endpoints with an interrupt pending |
//! | `0x24` | `DESCADD`: the endpoint descriptor table in SRAM |
//! | `0x28` | `PADCAL` |
//! | `0x100 + 0x20n` | endpoint *n*: `EPCFG` (`EPTYPE0` 2:0, `EPTYPE1` 6:4), `EPSTATUSCLR`/`SET`/`EPSTATUS` (`DTGLOUT`, `DTGLIN`, `CURBK`, `STALLRQ0/1`, `BK0RDY`, `BK1RDY`), `EPINTFLAG`/`EPINTENCLR`/`SET` (`TRCPT0/1`, `TRFAIL0/1`, `RXSTP`, `STALL0/1`) |
//!
//! # On the bus
//!
//! A [`UsbDevice`] on the USB bus `bus`, at port `port`: it is on the bus
//! while `CTRLA.ENABLE` is set and `CTRLB.DETACH` clear (§38.6.2.1), signals
//! full speed, and answers at `DADD` once `ADDEN` is set. Each endpoint's
//! two banks are 16-byte descriptors at `DESCADD + 32n` — bank 0 the OUT
//! side, bank 1 the IN — holding the buffer's `ADDR` and `PCKSIZE`
//! (`BYTE_COUNT` 13:0, `MULTI_PACKET_SIZE` 27:14, `SIZE` 30:28,
//! `AUTO_ZLP` 31); the controller reads and writes them, and the buffers,
//! over the object's `space`, as the part's built-in DMA does.
//!
//! * **SETUP** (§38.6.2.6) on a control endpoint writes the eight bytes to
//!   bank 0's buffer, `BYTE_COUNT` = 8, sets `DTGLOUT`, `DTGLIN`, `CURBK`,
//!   `BK0RDY` and `RXSTP`, and clears `BK1RDY` and both stall requests.
//! * **OUT** (§38.6.2.7–8): `STALLRQ0` stalls (`STALL0`); `BK0RDY` set — the
//!   bank still the CPU's — NAKs (`TRFAIL0`); otherwise the packet is written
//!   to the buffer and `DTGLOUT` toggles. With `MULTI_PACKET_SIZE` zero the
//!   packet is the transfer; otherwise packets accumulate at
//!   `ADDR + BYTE_COUNT` until `BYTE_COUNT` reaches it or a short packet ends
//!   it. Then `BK0RDY` and `TRCPT0` are set.
//! * **IN** (§38.6.2.9–10): `STALLRQ1` stalls (`STALL1`); `BK1RDY` clear
//!   NAKs (`TRFAIL1`); otherwise the next `min(BYTE_COUNT − sent, SIZE)`
//!   bytes go out, `MULTI_PACKET_SIZE` counting what has been sent, with a
//!   zero-length packet after a whole number of full ones when `AUTO_ZLP`
//!   asks. When all is sent, `BK1RDY` clears, `TRCPT1` is set and `DTGLIN`
//!   toggles.
//! * **Reset** (§38.6.2.4): `EPCFG` but endpoint 0's, `FNUM`, `DADD`, the
//!   endpoint interrupt enables and flags and the stall requests clear, and
//!   `EORST` is set. **Start of frame** (§38.6.2.5): `FNUM` takes the frame
//!   number and `SOF` is set.
//!
//! # When a token finds the bank
//!
//! A transaction on the fabric is one call that returns its handshake, so
//! the call stands for the transaction's *end*: the host has its `ACK` or
//! `NAK` then. On the wire the device decided at the token, which went out
//! the token, the data packet and the handshake earlier — at full speed,
//! with the shortest inter-packet gaps of USB 2.0 §7.1.18 and no bit
//! stuffing, `93 + 8n` bit times for `n` data bytes, about 50 µs for 64
//! ([`transaction_ticks`]). So a bank answers a transaction only if it was
//! ready that long before: bank 0 (OUT) if `BK0RDY` was last cleared at
//! least that long ago, bank 1 (IN) if `BK1RDY` was last set at least that
//! long ago. A transaction that ends sooner after the bank was handed over
//! NAKs, setting `TRFAIL0`/`1`, as its token found the bank still the
//! CPU's, and the host offers it again later.
//!
//! Without that, a packet landed the instant its bank was armed, and an
//! interrupt-driven stack that arms the bank *and then* records that it did
//! — ASF4's endpoint transfer call followed by a flag write in its caller,
//! as the BitBox02 firmware's HID read and write do — took the completion
//! interrupt in between, and its record overwrote the completion's: a
//! packet ACKed and never seen (issue #207). On the part the window is a
//! few instructions and a packet tens of microseconds, so the completion
//! cannot fall there.
//!
//! The time base is `clock`, which a board gives as a 48 MHz reference:
//! four ticks to a full-speed bit. The block has no event of its own; its
//! tick is only the present, brought up to date by every register access
//! and every transaction.
//!
//! The four interrupt lines are the NVIC table's: `other` (IRQ 80, every
//! source but the three below), `sof` (81), `trcpt0` and `trcpt1` (82, 83:
//! any endpoint's transmit-complete for bank 0 and bank 1).
//!
//! # Not modelled
//!
//! Host mode, suspend and resume, remote wakeup and LPM: no host here
//! suspends the bus. The data toggle is kept but not checked against the
//! host's PID — a retried packet follows a lost handshake, and a fabric
//! that returns the handshake from the call never loses one — and
//! isochronous and dual-bank (ping-pong) endpoints behave as single-bank
//! bulk ones. `PADCAL` and `QOSCTRL` are storage. A NAK sets `TRFAIL0`/`1`
//! but not the bank's `STATUS_BK.ERRORFLOW`.
//!
//! Sources: the DS section above; offsets, reset values and the descriptor
//! layout from the SAMD51 DFP's `component/usb.h` (Apache-2.0, © Microchip
//! Technology Inc.). No emulator source of any licence was consulted.

use alloc::string::String;
use alloc::sync::{Arc, Weak};

use crate::bus::usb::{Completion, DeviceAddress, SetupPacket, Speed, Status, UsbBus, UsbDevice, buses};
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, Shared, merge, read_regs, write_regs};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.usb";
const STATE_VERSION: u32 = 2;

/// The endpoints.
pub const ENDPOINTS: usize = 8;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const DETACH: u32 = 1 << 0;
const ADDEN: u32 = 1 << 7;

const SOF: u32 = 1 << 2;
const EORST: u32 = 1 << 3;
const INT_MASK: u32 = 0x03fd;

// EPSTATUS.
const DTGLOUT: u32 = 1 << 0;
const DTGLIN: u32 = 1 << 1;
const CURBK: u32 = 1 << 2;
const STALLRQ0: u32 = 1 << 4;
const STALLRQ1: u32 = 1 << 5;
const BK0RDY: u32 = 1 << 6;
const BK1RDY: u32 = 1 << 7;

// EPINTFLAG.
const TRCPT0: u32 = 1 << 0;
const TRCPT1: u32 = 1 << 1;
const TRFAIL0: u32 = 1 << 2;
const TRFAIL1: u32 = 1 << 3;
const RXSTP: u32 = 1 << 4;
const STALL0: u32 = 1 << 5;
const STALL1: u32 = 1 << 6;
const EPINT_MASK: u32 = 0x7f;

const EPTYPE_CONTROL: u32 = 1;

/// Ticks of `clock`, a 48 MHz reference, to a full-speed bit (12 Mb/s).
const TICKS_PER_BIT: u64 = 4;

/// How long before its end a full-speed transaction carrying `bytes` data
/// bytes had its token on the wire, in ticks of `clock`: a token (32 bits
/// and a three-bit-time EOP), a gap, the data packet (32 bits besides the
/// data, and an EOP), a gap and a handshake (16 bits and an EOP), with the
/// shortest gap USB 2.0 §7.1.18 allows (two bit times) and no bit stuffing.
#[must_use]
pub const fn transaction_ticks(bytes: u64) -> u64 {
    (35 + 2 + 35 + 8 * bytes + 2 + 19) * TICKS_PER_BIT
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Endpoint {
    cfg: u32,
    status: u32,
    flag: u32,
    inten: u32,
    /// The tick `BK0RDY` was last cleared: bank 0 handed to the controller.
    out_ready: u64,
    /// The tick `BK1RDY` was last set: bank 1 handed to the controller.
    in_ready: u64,
}

impl Endpoint {
    fn fresh(tick: u64) -> Endpoint {
        Endpoint {
            out_ready: tick,
            in_ready: tick,
            ..Endpoint::default()
        }
    }

    /// Whether a transaction of `bytes` ending at `now` found bank 0 ready
    /// at its token.
    fn out_ready_for(&self, now: u64, bytes: u64) -> bool {
        self.status & BK0RDY == 0 && now.saturating_sub(self.out_ready) >= transaction_ticks(bytes)
    }

    /// Whether a transaction of `bytes` ending at `now` found bank 1 ready
    /// at its token.
    fn in_ready_for(&self, now: u64, bytes: u64) -> bool {
        self.status & BK1RDY != 0 && now.saturating_sub(self.in_ready) >= transaction_ticks(bytes)
    }

    fn pending(&self) -> u32 {
        self.flag & self.inten
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    qosctrl: u32,
    ctrlb: u32,
    dadd: u32,
    fnum: u32,
    inten: u32,
    flag: u32,
    descadd: u32,
    padcal: u32,
    ep: [Endpoint; ENDPOINTS],
    /// Where the block stands on `clock`.
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            qosctrl: 0x0f,
            ctrlb: DETACH,
            dadd: 0,
            fnum: 0,
            inten: 0,
            flag: 0,
            descadd: 0,
            padcal: 0,
            ep: [Endpoint::fresh(tick); ENDPOINTS],
            tick,
        }
    }

    fn on_bus(&self) -> bool {
        self.ctrla & ENABLE != 0 && self.ctrla & 0x80 == 0 && self.ctrlb & DETACH == 0
    }

    fn epintsmry(&self) -> u32 {
        (0..ENDPOINTS)
            .filter(|&n| self.ep[n].pending() != 0)
            .fold(0, |m, n| m | 1 << n)
    }

    /// Where endpoint `n`'s bank `bank` descriptor is.
    fn desc(&self, n: usize, bank: u32) -> u32 {
        self.descadd.wrapping_add(32 * n as u32 + 16 * bank)
    }
}

/// A bank's `PCKSIZE`.
#[derive(Debug, Clone, Copy)]
struct PckSize(u32);

impl PckSize {
    fn byte_count(self) -> u32 {
        self.0 & 0x3fff
    }

    fn multi(self) -> u32 {
        self.0 >> 14 & 0x3fff
    }

    fn size(self) -> u32 {
        match self.0 >> 28 & 7 {
            7 => 1023,
            s => 8 << s,
        }
    }

    fn auto_zlp(self) -> bool {
        self.0 >> 31 != 0
    }

    fn with(self, byte_count: u32, multi: u32) -> PckSize {
        PckSize(self.0 & 0xf000_0000 | (multi & 0x3fff) << 14 | byte_count & 0x3fff)
    }
}

/// A SAM D5x USB device controller.
#[derive(Debug)]
pub struct Usb {
    bus: Arc<UsbBus>,
    port: u8,
    state: Mutex<State>,
    /// What the bus holds: the device half, built once the shared half
    /// exists. Derived.
    gadget: Mutex<Option<Arc<Gadget>>>,
    /// Whether the gadget is in the port now. Derived from the registers,
    /// and re-established on load.
    attached: AtomicBool,
}

/// The device the bus sees.
#[derive(Debug)]
struct Gadget {
    usb: Weak<Shared<Usb>>,
}

impl Gadget {
    fn with<R>(&self, default: R, f: impl FnOnce(&Usb, &mut Ctx<'_>) -> R) -> R {
        match self.usb.upgrade() {
            Some(shared) => shared.input(f),
            None => default,
        }
    }
}

impl UsbDevice for Gadget {
    fn speed(&self) -> Speed {
        Speed::Full
    }

    fn address(&self) -> DeviceAddress {
        let Some(shared) = self.usb.upgrade() else {
            return DeviceAddress::DEFAULT;
        };
        let dadd = shared.p.state.lock().dadd;
        if dadd & ADDEN != 0 {
            DeviceAddress((dadd & 0x7f) as u8)
        } else {
            DeviceAddress::DEFAULT
        }
    }

    fn bus_reset(&self) {
        self.with((), |usb, _| {
            let mut s = usb.state.lock();
            for (n, ep) in s.ep.iter_mut().enumerate() {
                if n != 0 {
                    ep.cfg = 0;
                }
                ep.inten = 0;
                ep.flag = 0;
                ep.status &= !(STALLRQ0 | STALLRQ1);
            }
            s.fnum = 0;
            s.dadd = 0;
            s.ctrlb &= !(1 << 1);
            s.flag |= EORST;
        });
    }

    fn start_of_frame(&self, frame: u16) {
        self.with((), |usb, _| {
            let mut s = usb.state.lock();
            s.fnum = u32::from(frame & 0x7ff) << 3;
            s.flag |= SOF;
        });
    }

    fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
        self.with(Status::NoDevice, |usb, ctx| usb.setup(ctx, usize::from(endpoint), packet))
    }

    fn transfer_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        self.with(Completion::nak(), |usb, ctx| usb.transfer_in(ctx, usize::from(endpoint), dst))
    }

    fn transfer_out(&self, endpoint: u8, src: &[u8]) -> Completion {
        self.with(Completion::nak(), |usb, ctx| usb.transfer_out(ctx, usize::from(endpoint), src))
    }
}

/// Register identifiers: the common block, then 0x100 + 8n + r for the
/// endpoints.
fn layout(at: u32) -> Option<periph::Place> {
    if at >= 0x100 {
        let n = (at - 0x100) / 0x20;
        if n as usize >= ENDPOINTS {
            return None;
        }
        let base = 0x100 + 0x20 * n;
        let reg = match at - base {
            0x0 => 0,
            0x4 => 1,
            0x5 => 2,
            0x6 => 3,
            0x7 => 4,
            0x8 => 5,
            0x9 => 6,
            _ => return None,
        };
        let off = [0, 4, 5, 6, 7, 8, 9][reg as usize];
        return Some((0x100 + 8 * n + reg, base + off, 1));
    }
    Some(match at {
        0x00 => (0, 0x00, 1),
        0x02 => (1, 0x02, 1),
        0x03 => (2, 0x03, 1),
        0x08 | 0x09 => (3, 0x08, 2),
        0x0a => (4, 0x0a, 1),
        0x0c => (5, 0x0c, 1),
        0x0d => (6, 0x0d, 1),
        0x10 | 0x11 => (7, 0x10, 2),
        0x14 | 0x15 => (8, 0x14, 2),
        0x18 | 0x19 => (9, 0x18, 2),
        0x1c | 0x1d => (10, 0x1c, 2),
        0x20 | 0x21 => (11, 0x20, 2),
        0x24..=0x27 => (12, 0x24, 4),
        0x28 | 0x29 => (13, 0x28, 2),
        _ => return None,
    })
}

impl Usb {
    /// A bank's descriptor's `ADDR` and `PCKSIZE`, over the bus.
    fn bank(ctx: &Ctx<'_>, at: u32) -> Option<(u32, PckSize)> {
        let addr = ctx.bus_read_u32(at)?;
        let pck = ctx.bus_read_u32(at.wrapping_add(4))?;
        Some((addr, PckSize(pck)))
    }

    fn setup(&self, ctx: &mut Ctx<'_>, n: usize, packet: SetupPacket) -> Status {
        let at = {
            let s = self.state.lock();
            if !s.on_bus() || n >= ENDPOINTS || s.ep[n].cfg & 7 != EPTYPE_CONTROL {
                return Status::NoDevice;
            }
            s.desc(n, 0)
        };
        let Some((addr, pck)) = Usb::bank(ctx, at) else {
            self.state.lock().flag |= 1 << 7; // RAMACER
            return Status::Ack;
        };
        ctx.bus_write(addr, &packet.encode());
        ctx.bus_write(at.wrapping_add(4), &pck.with(8, pck.multi()).0.to_le_bytes());
        let mut s = self.state.lock();
        let ep = &mut s.ep[n];
        ep.status |= DTGLOUT | DTGLIN | CURBK | BK0RDY;
        ep.status &= !(BK1RDY | STALLRQ0 | STALLRQ1);
        ep.flag |= RXSTP;
        Status::Ack
    }

    fn transfer_out(&self, ctx: &mut Ctx<'_>, n: usize, src: &[u8]) -> Completion {
        let at = {
            let mut s = self.state.lock();
            if !s.on_bus() || n >= ENDPOINTS || s.ep[n].cfg & 7 == 0 {
                return Completion {
                    status: Status::NoDevice,
                    len: 0,
                };
            }
            let ep = &mut s.ep[n];
            if ep.status & STALLRQ0 != 0 {
                ep.flag |= STALL0;
                return Completion::stall();
            }
            let now = s.tick;
            let ep = &mut s.ep[n];
            // The data packet on the wire is what the host sent.
            if !ep.out_ready_for(now, src.len() as u64) {
                ep.flag |= TRFAIL0;
                return Completion::nak();
            }
            s.desc(n, 0)
        };
        let Some((addr, pck)) = Usb::bank(ctx, at) else {
            return Completion::nak();
        };
        let size = pck.size();
        let len = (src.len() as u32).min(size);
        let multi = pck.multi();
        let (offset, count, done) = if multi == 0 {
            (0, len, true)
        } else {
            let count = pck.byte_count() + len;
            (pck.byte_count(), count, count >= multi || len < size)
        };
        ctx.bus_write(addr.wrapping_add(offset), &src[..len as usize]);
        ctx.bus_write(at.wrapping_add(4), &pck.with(count, multi).0.to_le_bytes());
        let mut s = self.state.lock();
        let ep = &mut s.ep[n];
        ep.status ^= DTGLOUT;
        if done {
            ep.status |= BK0RDY;
            ep.flag |= TRCPT0;
        }
        Completion::ack(u64::from(len))
    }

    fn transfer_in(&self, ctx: &mut Ctx<'_>, n: usize, dst: &mut [u8]) -> Completion {
        let at = {
            let mut s = self.state.lock();
            if !s.on_bus() || n >= ENDPOINTS || s.ep[n].cfg >> 4 & 7 == 0 {
                return Completion {
                    status: Status::NoDevice,
                    len: 0,
                };
            }
            let ep = &mut s.ep[n];
            if ep.status & STALLRQ1 != 0 {
                ep.flag |= STALL1;
                return Completion::stall();
            }
            if ep.status & BK1RDY == 0 {
                ep.flag |= TRFAIL1;
                return Completion::nak();
            }
            s.desc(n, 1)
        };
        let Some((addr, pck)) = Usb::bank(ctx, at) else {
            return Completion::nak();
        };
        let size = pck.size();
        let total = pck.byte_count();
        let sent = pck.multi().min(total);
        let remaining = total - sent;
        let len = remaining.min(size).min(dst.len() as u32);
        {
            // BK1RDY was set above; whether it was set early enough for the
            // token of a transaction carrying `len` bytes to find it.
            let mut s = self.state.lock();
            let now = s.tick;
            let ep = &mut s.ep[n];
            if !ep.in_ready_for(now, u64::from(len)) {
                ep.flag |= TRFAIL1;
                return Completion::nak();
            }
        }
        if !ctx.bus_read(addr.wrapping_add(sent), &mut dst[..len as usize]) {
            dst[..len as usize].fill(0);
        }
        let sent_now = sent + len;
        // The last packet is a short one — or a full one, unless AUTO_ZLP
        // asks for a zero-length packet after it.
        let done = len < size || (sent_now == total && !(pck.auto_zlp() && len == size && len > 0));
        let done = done && (sent_now == total);
        ctx.bus_write(at.wrapping_add(4), &pck.with(total, if done { 0 } else { sent_now }).0.to_le_bytes());
        let mut s = self.state.lock();
        let ep = &mut s.ep[n];
        ep.status ^= DTGLIN;
        if done {
            ep.status &= !BK1RDY;
            ep.flag |= TRCPT1;
        }
        Completion::ack(u64::from(len))
    }

    /// Put the gadget in the port or take it out, as the registers now say.
    /// Called with no lock of the state held.
    fn follow_bus(&self) {
        let want = self.state.lock().on_bus();
        if want {
            if self
                .attached
                .compare_exchange(false, true, Ordering::Relaxed, Ordering::Relaxed)
                .is_err()
            {
                return;
            }
            let gadget = self.gadget.lock().clone();
            let ok = gadget.is_some_and(|g| self.bus.attach(self.port, g as Arc<dyn UsbDevice>).is_ok());
            if !ok {
                // Something else holds the port: a machine description bug,
                // and the honest outcome is a device not on the bus.
                self.attached.store(false, Ordering::Relaxed);
            }
        } else if self
            .attached
            .compare_exchange(true, false, Ordering::Relaxed, Ordering::Relaxed)
            .is_ok()
        {
            self.bus.detach(self.port);
        }
    }

    fn read_ep(s: &State, n: usize, reg: u32) -> u32 {
        let ep = &s.ep[n];
        match reg {
            0 => ep.cfg,
            3 => ep.status,
            4 => ep.flag,
            5 | 6 => ep.inten,
            _ => 0,
        }
    }

    fn write_ep(s: &mut State, n: usize, reg: u32, v: u32) {
        let now = s.tick;
        let ep = &mut s.ep[n];
        // A bank handed to the controller: from now a token finds it ready.
        if reg == 1 && v & BK0RDY != 0 && ep.status & BK0RDY != 0 {
            ep.out_ready = now;
        }
        if reg == 2 && v & BK1RDY != 0 && ep.status & BK1RDY == 0 {
            ep.in_ready = now;
        }
        match reg {
            0 => {
                ep.cfg = v & 0x77;
                if ep.cfg == 0 {
                    // §38.6.2.2: a disabled endpoint loses its interrupt
                    // enables, flags and stall requests.
                    ep.inten = 0;
                    ep.flag = 0;
                    ep.status &= !(STALLRQ0 | STALLRQ1);
                }
            }
            1 => ep.status &= !(v & 0xf7),
            2 => ep.status |= v & 0xf7,
            4 => ep.flag &= !v,
            5 => ep.inten &= !v,
            6 => ep.inten |= v & EPINT_MASK,
            _ => {}
        }
    }
}

const IRQS: [&str; 4] = ["other", "sof", "trcpt0", "trcpt1"];

impl Peripheral for Usb {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG and each endpoint's EPINTFLAG (§38.5.8).
        periph::exempt_where(offset, |b| {
            (0x1c..0x1e).contains(&b) || (0x100..0x200).contains(&b) && (b - 0x100) % 0x20 == 7
        })
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.gadget.lock() = Some(Arc::new(Gadget {
            usb: Arc::downgrade(shared),
        }));
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| {
            if id >= 0x100 {
                return Usb::read_ep(&s, ((id - 0x100) / 8) as usize, (id - 0x100) % 8);
            }
            match id {
                0 => s.ctrla,
                2 => s.qosctrl,
                3 => s.ctrlb,
                4 => s.dadd,
                // Full speed, the bus idle in the J state.
                5 => 0x40,
                6 => u32::from(s.on_bus()) << 1 | 1,
                7 => s.fnum,
                8 | 9 => s.inten,
                10 => s.flag,
                11 => s.epintsmry(),
                12 => s.descadd,
                13 => s.padcal,
                _ => 0,
            }
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| {
                if id >= 0x100 {
                    Usb::write_ep(&mut s, ((id - 0x100) / 8) as usize, (id - 0x100) % 8, v);
                    return;
                }
                match id {
                    0 => {
                        if v & SWRST != 0 {
                            *s = State::fresh(s.tick);
                        } else {
                            s.ctrla = v & 0x86;
                        }
                    }
                    2 => s.qosctrl = v & 0x0f,
                    3 => s.ctrlb = merge(s.ctrlb, v, m) & 0x0f1f,
                    4 => s.dadd = v & 0xff,
                    8 => s.inten &= !v,
                    9 => s.inten |= v & INT_MASK,
                    10 => s.flag &= !v,
                    12 => s.descadd = merge(s.descadd, v, m),
                    13 => s.padcal = merge(s.padcal, v, m) & 0x77df,
                    _ => {}
                }
            });
        }
        self.follow_bus();
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let dev = s.flag & s.inten;
        let eps = s.ep.iter().fold(0, |m, ep| m | ep.pending());
        u32::from(dev & !SOF != 0 || eps & !(TRCPT0 | TRCPT1) != 0)
            | u32::from(dev & SOF != 0) << 1
            | u32::from(eps & TRCPT0 != 0) << 2
            | u32::from(eps & TRCPT1 != 0) << 3
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.state.lock();
            *s = State::fresh(s.tick);
        }
        self.follow_bus();
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn advance(&self, _ctx: &mut Ctx<'_>, to: u64) {
        // No event: the tick is only the present.
        let mut s = self.state.lock();
        s.tick = s.tick.max(to);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.qosctrl, s.ctrlb, s.dadd, s.fnum, s.inten, s.flag, s.descadd, s.padcal,
        ] {
            w.write_u32(v)?;
        }
        for ep in &s.ep {
            for v in [ep.cfg, ep.status, ep.flag, ep.inten] {
                w.write_u32(v)?;
            }
        }
        w.write_u64(s.tick)?;
        for ep in &s.ep {
            w.write_u64(ep.out_ready)?;
            w.write_u64(ep.in_ready)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & 0x86;
        s.qosctrl = r.read_u32()? & 0x0f;
        s.ctrlb = r.read_u32()? & 0x0f1f;
        s.dadd = r.read_u32()? & 0xff;
        s.fnum = r.read_u32()? & 0xbff8;
        s.inten = r.read_u32()? & INT_MASK;
        s.flag = r.read_u32()? & INT_MASK;
        s.descadd = r.read_u32()?;
        s.padcal = r.read_u32()? & 0x77df;
        for ep in &mut s.ep {
            ep.cfg = r.read_u32()? & 0x77;
            ep.status = r.read_u32()? & 0xf7;
            ep.flag = r.read_u32()? & EPINT_MASK;
            ep.inten = r.read_u32()? & EPINT_MASK;
        }
        s.tick = r.read_u64()?;
        for ep in &mut s.ep {
            ep.out_ready = r.read_u64()?;
            ep.in_ready = r.read_u64()?;
        }
        *self.state.lock() = s;
        self.follow_bus();
        Ok(())
    }
}

/// The `samd51.usb` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x USB device controller: eight endpoints with descriptors in SRAM, full speed, on a USB bus",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the USB bus the device port is on",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Uint,
            required: false,
            summary: "which port of that bus (default 0)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Usb>> {
    periph::build(props, |r, props| {
        let name = String::from(r.require_str("bus")?);
        let port = r.or_range("port", 0u64, 0..=14)? as u8;
        let bus = buses::attach(props, &name, port.saturating_add(1))?;
        Ok(Usb {
            bus,
            port,
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            gadget: Mutex::with_rank(LockRank::WIRE, None),
            attached: AtomicBool::new(false),
        })
    })
}

/// Snapshot upgrades for `samd51.usb`, which the SAMD51 family's
/// `register` collects.
///
/// # v1 -> v2: the block's tick and when each bank was handed over
///
/// v2 appends the tick on `clock` (`u64`) and, per endpoint, the tick
/// `BK0RDY` was last cleared and the tick `BK1RDY` was last set (two
/// `u64`s each). A v1 block had no clock: the step appends zeros, so a
/// restored bank has been ready since the start of time and the block's
/// tick catches up to the present at the first access.
///
/// # Errors
///
/// [`crate::core::error::Error::State`] if a step is already registered for
/// this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        for _ in 0..1 + 2 * ENDPOINTS {
            out.write_u64(0)?;
        }
        Ok(())
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("port", ValueKind::Uint))
);

#[cfg(test)]
mod tests;
