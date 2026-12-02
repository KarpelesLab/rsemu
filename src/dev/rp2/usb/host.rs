//! Host mode of the RP2350 USB controller (datasheet §12.7.3.9).
//!
//! `MAIN_CTRL.HOST_NDEVICE` turns the block round: the device side leaves the
//! bus and the controller becomes the host of its socket — the same port of
//! the same [`UsbBus`](crate::bus::usb::UsbBus), where a machine file puts
//! whatever is plugged into the board:
//!
//! ```text
//! object usbctrl "rp.usb"    { clock = clk_usb, bus = "usb", port = 0 }
//! object mouse   "usb.mouse" { bus = "usb", port = 0, speed = "full" }
//! ```
//!
//! # What it does
//!
//! * **The socket.** `SIE_STATUS.SPEED` is what is plugged in — 1 for a
//!   low-speed device, 2 for a full-speed one — and `HOST_CONN_DIS` is raised
//!   when that changes. The port is enabled as soon as a device is seen,
//!   because TinyUSB's driver never resets the bus; `SIE_CTRL.RESET_BUS`
//!   resets it.
//! * **Frames.** With `SOF_EN` or `KEEP_ALIVE_EN` a frame starts every
//!   48 000 cycles of `clk_usb`: the `SOF` goes out on the bus, `SOF_RD`
//!   counts, `HOST_SOF` is raised, and the interrupt endpoints are polled.
//! * **`EPX`**, the one software-driven endpoint. `START_TRANS` runs what
//!   `SEND_SETUP`, `RECEIVE_DATA` and `SEND_DATA` ask for against the device
//!   and endpoint in `ADDR_ENDP`: the setup packet from RAM offset 0, then
//!   `IN` or `OUT` transactions on the buffers the `EPX` control word (RAM
//!   `0x100`) and buffer control word (`0x80`) describe, one buffer after
//!   another until one is marked `LAST`, a zero-length or short packet
//!   arrives, or the device stalls. Between buffers it waits for the buffer
//!   control word to be armed again, and the write that arms it is what
//!   starts the next transaction — nothing polls.
//! * **`NAK`** sets `NAK_REC` and retries after `NAK_POLL.DELAY_FS`/`_LS`
//!   microseconds, counting in `RETRY_COUNT`; with `STOP_EPX_ON_NAK` it stops
//!   instead and raises `EPX_STOPPED_ON_NAK`. `STALL` sets `STALL_REC` and the
//!   buffer control word's bit 11; silence sets `RX_TIMEOUT`.
//! * **Interrupt endpoints** 1–15: each one enabled in `INT_EP_CTRL` is
//!   polled after the `SOF`, every `interval + 1` frames, against the device
//!   and endpoint in its `ADDR_ENDPn`, in the direction `INTEP_DIR` gives. A
//!   `NAK` is nothing; a completed buffer sets bit `2n` of `BUFF_STATUS`.
//!
//! # Time
//!
//! A transaction happens at the instant it would end on the wire: 13 bytes
//! of protocol overhead and the packet (USB 2.0 §5.11.3), at 32 cycles of
//! `clk_usb` a byte, eight times that for a low-speed device. So a transfer
//! takes what it takes, and the interrupt for a buffer arrives that long
//! after the write that started it. A host with nothing to do schedules
//! nothing but its frames, which the firmware asked for.
//!
//! # Not modelled
//!
//! * **High-speed devices.** The PHY is USB 1.1; a device that only signals
//!   at high speed reads as an empty socket, as on a `usb.dwc2` full-speed
//!   port.
//! * `PREAMBLE_EN` and `INTEP_PREAMBLE`: a low-speed device behind a
//!   full-speed hub is reached without the `PRE` token, the fabric's routing
//!   being by address.
//! * `SIE_CTRL.VBUS_EN` and `KEEP_ALIVE_EN` drive nothing a device here can
//!   see; resume signalling from the host side; `SOF_SYNC` beyond delaying
//!   the first transaction to the next frame.
//! * A bus reset takes no time, where a real one holds SE0 for 50 ms.
//! * A device plugged in while no frames are running is seen at the next
//!   register write.
//!
//! # Decisions the datasheet does not make
//!
//! * **A transfer that ends on the first of two buffers** — a short packet, a
//!   zero-length one, `LAST` — sets its `BUFF_STATUS` bit even when the
//!   endpoint asked for an interrupt per two buffers. TinyUSB arms `EPX` that
//!   way for any transfer longer than a packet, and would otherwise never
//!   hear that a device answered with less.
//! * **The buffer select returns to buffer 0 at `START_TRANS`**; `SEL` is
//!   documented as device-only and nothing else is said to reset it.
//! * **The port is enabled when a device is seen**, with no bus reset:
//!   TinyUSB's `hcd_port_reset` is empty on this part.
//!
//! Sources: the datasheet §12.7.3.9 and the register listing; TinyUSB's
//! `hcd_rp2040.c` (MIT) for what a driver does with it. No emulator source
//! of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;

use crate::bus::usb::{Completion, DataPid, DeviceAddress, SetupPacket, Speed, Status};
use crate::core::error::{Error, Result};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};

use super::{
    BUF_AVAIL, BUF_CTRL_BASE, BUF_FULL, BUF_LAST, BUF_LEN, BUF_PID, BUF_STALL, EP_CTRL_BASE,
    EP0_BUFFER, EpCfg, FRAME_TICKS, INT_HOST_CONN_DIS, INT_HOST_SOF, LINE_J, MAX_ISO_PACKET,
    NAK_EPX_STOPPED, NO_EVENT, Ordering, Registers, SIE_RESET_BUS, SIE_START_TRANS, SIE_STOP_TRANS,
    ST_ACK_REC, ST_DATA_SEQ_ERROR, ST_LINE_STATE_SHIFT, ST_RESUME, ST_RX_OVERFLOW,
    ST_RX_SHORT_PACKET, ST_RX_TIMEOUT, ST_STALL_REC, ST_TRANS_COMPLETE, State,
};

const SIE_KEEP_ALIVE_EN: u32 = 1 << 10;
const SIE_SOF_EN: u32 = 1 << 9;
const SIE_SOF_SYNC: u32 = 1 << 8;
const SIE_RECEIVE_DATA: u32 = 1 << 3;
const SIE_SEND_DATA: u32 = 1 << 2;
const SIE_SEND_SETUP: u32 = 1 << 1;
const ST_NAK_REC: u32 = 1 << 28;
const ST_SPEED_SHIFT: u32 = 8;
const LINE_K: u32 = 0b10;
const NAK_STOP_EPX: u32 = 1 << 26;
const NAK_DELAY_FS_SHIFT: u32 = 16;
const NAK_DELAY: u32 = 0x3ff;

/// `ADDR_ENDPn.INTEP_DIR`: the interrupt endpoint is an `OUT`.
const ADDR_INTEP_OUT: u32 = 1 << 25;
const ADDR_ENDPOINT_SHIFT: u32 = 16;

/// The interval field of a host endpoint control word: "Specified in
/// ms - 1", where the device side has its `NAK` and `STALL` enables.
const EP_CTRL_INTERVAL_SHIFT: u32 = 16;
const EP_CTRL_INTERVAL: u32 = 0x3ff;

/// `SIE_STATUS.SPEED` codes.
const SPEED_NONE: u8 = 0;
const SPEED_LOW: u8 = 1;
const SPEED_FULL: u8 = 2;

/// Cycles of `clk_usb` a byte takes at full speed: eight bits of four.
const BYTE_TICKS: u64 = 32;
/// A full-speed transaction's protocol overhead in bytes (USB 2.0 §5.11.3).
const OVERHEAD_BYTES: u64 = 13;
/// Cycles of `clk_usb` in a microsecond.
const MICRO_TICKS: u64 = 48;

// Things `run` has to do on the bus, in the order it does them.
/// Look at the socket.
const DUE_SAMPLE: u32 = 1 << 0;
/// Reset the port.
const DUE_RESET: u32 = 1 << 1;
/// Start a frame.
const DUE_SOF: u32 = 1 << 2;
/// The `EPX` transaction that is scheduled.
const DUE_EPX: u32 = 1 << 3;
/// Interrupt endpoint `n` is bit `16 + n`.
const DUE_INT_SHIFT: u32 = 16;

/// Where the software-driven endpoint is in its transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Epx {
    Idle,
    /// The setup packet has not gone out.
    Setup,
    /// `IN` transactions, buffer after buffer.
    In,
    /// `OUT` transactions, likewise.
    Out,
}

/// What host mode keeps between register accesses.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct HostState {
    /// `SIE_STATUS.SPEED`: what the socket held when last looked at.
    speed: u8,
    /// The number the next `SOF` carries.
    frame: u16,
    /// When the next frame starts, or [`NO_EVENT`] with frames off.
    frame_at: u64,
    epx: Epx,
    /// `SIE_CTRL`'s `RECEIVE_DATA`/`SEND_DATA` as `START_TRANS` found them:
    /// what follows a setup packet.
    epx_then: u32,
    /// When the scheduled `EPX` transaction ends, or [`NO_EVENT`].
    epx_at: u64,
    /// The transfer is waiting for its buffer control word to be armed.
    epx_wait: bool,
    /// `NAK_POLL.RETRY_COUNT`.
    retries: u16,
    /// Frames until each interrupt endpoint is polled again.
    int_wait: [u16; 15],
    due: u32,
}

impl HostState {
    pub(super) fn idle() -> HostState {
        HostState {
            speed: SPEED_NONE,
            frame: 0,
            frame_at: NO_EVENT,
            epx: Epx::Idle,
            epx_then: 0,
            epx_at: NO_EVENT,
            epx_wait: false,
            retries: 0,
            int_wait: [0; 15],
            due: 0,
        }
    }

    /// The tick of the engine's next event, or [`NO_EVENT`].
    pub(super) fn next_event(&self) -> u64 {
        self.frame_at.min(self.epx_at)
    }

    /// `clk_usb` stood still for `ticks`.
    pub(super) fn slide(&mut self, ticks: u64) {
        for at in [&mut self.frame_at, &mut self.epx_at] {
            if *at != NO_EVENT {
                *at = at.saturating_add(ticks);
            }
        }
    }

    /// Whether there is something to do on the bus now.
    pub(super) fn work_due(&self) -> bool {
        self.due != 0
    }

    /// Whether a write to the control words could be what it is waiting for.
    pub(super) fn waiting(&self) -> bool {
        self.epx_wait
    }

    /// The `SIE_STATUS` bits host mode computes: `SPEED`, `LINE_STATE`.
    pub(super) fn status_bits(&self) -> u32 {
        let line = match self.speed {
            // Idle is the pulled-up line high: J at full speed, and the
            // other line at low speed.
            SPEED_FULL => LINE_J,
            SPEED_LOW => LINE_K,
            _ => 0,
        };
        (u32::from(self.speed) << ST_SPEED_SHIFT) | (line << ST_LINE_STATE_SHIFT)
    }

    /// `NAK_POLL`'s read-only retry count: bits 5:0 at 15:10, 9:6 at 31:28.
    pub(super) fn retry_bits(&self) -> u32 {
        let count = u32::from(self.retries);
        ((count & 0x3f) << 10) | ((count >> 6) << 28)
    }

    /// A write to `SOF_WR`.
    pub(super) fn set_frame(&mut self, frame: u32) {
        self.frame = (frame & 0x7ff) as u16;
    }

    fn stop_epx(&mut self) {
        self.epx = Epx::Idle;
        self.epx_at = NO_EVENT;
        self.epx_wait = false;
        self.due &= !DUE_EPX;
    }

    pub(super) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u8(self.speed)?;
        w.write_u16(self.frame)?;
        w.write_u64(self.frame_at)?;
        w.write_u8(match self.epx {
            Epx::Idle => 0,
            Epx::Setup => 1,
            Epx::In => 2,
            Epx::Out => 3,
        })?;
        w.write_u32(self.epx_then)?;
        w.write_u64(self.epx_at)?;
        w.write_bool(self.epx_wait)?;
        w.write_u16(self.retries)?;
        for wait in self.int_wait {
            w.write_u16(wait)?;
        }
        w.write_u32(self.due)
    }

    pub(super) fn load(r: &mut ChunkReader<'_>) -> Result<HostState> {
        let mut host = HostState::idle();
        host.speed = r.read_u8()?.min(SPEED_FULL);
        host.frame = r.read_u16()? & 0x7ff;
        host.frame_at = r.read_u64()?;
        host.epx = match r.read_u8()? {
            0 => Epx::Idle,
            1 => Epx::Setup,
            2 => Epx::In,
            3 => Epx::Out,
            other => {
                return Err(Error::State(format!(
                    "USB host transfer stage {other} is not one"
                )));
            }
        };
        host.epx_then = r.read_u32()? & (SIE_RECEIVE_DATA | SIE_SEND_DATA);
        host.epx_at = r.read_u64()?;
        host.epx_wait = r.read_bool()?;
        host.retries = r.read_u16()? & 0x3ff;
        for wait in &mut host.int_wait {
            *wait = r.read_u16()? & EP_CTRL_INTERVAL as u16;
        }
        host.due = r.read_u32()?;
        Ok(host)
    }

    /// Whether the port was enabled by this host: a device is in it.
    pub(super) fn port_enabled(&self) -> bool {
        self.speed != SPEED_NONE
    }
}

/// How long a transaction carrying `len` bytes is on the wire.
fn wire_ticks(len: u64, speed: u8) -> u64 {
    let ticks = (OVERHEAD_BYTES + len) * BYTE_TICKS;
    if speed == SPEED_LOW { ticks * 8 } else { ticks }
}

/// The `EPX` control word, which is past the control area: RAM `0x100`.
fn epx_cfg(regs: &Registers, state: &State) -> Option<EpCfg> {
    let mut word = [0u8; 4];
    regs.ram_read(state, EP0_BUFFER, &mut word);
    // The interval shares the word with what are, on a device, the `NAK` and
    // `STALL` interrupt enables; a host has neither.
    EpCfg::decode(u32::from_le_bytes(word)).map(|cfg| EpCfg {
        int_stall: false,
        int_nak: false,
        ..cfg
    })
}

/// The half of `EPX`'s buffer control word the controller is on.
fn epx_half(state: &State, cfg: &EpCfg) -> (bool, u32) {
    let buf_ctrl = state.ctl32(BUF_CTRL_BASE);
    let which = cfg.double && state.buf_sel & 1 != 0;
    (which, if which { buf_ctrl >> 16 } else { buf_ctrl } & 0xffff)
}

/// Schedule the next `EPX` transaction from `now`, or note that the transfer
/// waits for its buffer.
fn arm_epx(regs: &Registers, state: &mut State, now: u64) {
    state.host.epx_wait = false;
    state.host.epx_at = NO_EVENT;
    let len = match state.host.epx {
        Epx::Idle => return,
        Epx::Setup => SetupPacket::SIZE,
        Epx::In | Epx::Out => {
            let Some(cfg) = epx_cfg(regs, state) else {
                // A disabled endpoint moves nothing; the control word is
                // plain RAM, so it is looked at again when the buffer
                // control word is next written.
                state.host.epx_wait = true;
                return;
            };
            let (_, half) = epx_half(state, &cfg);
            let ready = if state.host.epx == Epx::In {
                // "waits for FULL to be clear and AVAILABLE to be set".
                half & (BUF_AVAIL | BUF_FULL) == BUF_AVAIL
            } else {
                half & (BUF_AVAIL | BUF_FULL) == (BUF_AVAIL | BUF_FULL)
            };
            if !ready {
                state.host.epx_wait = true;
                return;
            }
            u64::from(half & BUF_LEN)
        }
    };
    let now = now.max(state.tick);
    state.host.epx_at = now.saturating_add(wire_ticks(len, state.host.speed));
}

/// Whether frames should be running.
fn frames_wanted(state: &State, live: bool) -> bool {
    live && state.host_mode()
        && state.phy_usable()
        && state.sie_ctrl & (SIE_SOF_EN | SIE_KEEP_ALIVE_EN) != 0
}

/// An event of the engine's came due at `at`.
pub(super) fn event(state: &mut State, at: u64) {
    if state.host.frame_at <= at {
        state.host.frame_at = state.host.frame_at.saturating_add(FRAME_TICKS);
        state.host.due |= DUE_SOF;
    }
    if state.host.epx_at <= at {
        state.host.epx_at = NO_EVENT;
        state.host.due |= DUE_EPX;
    }
}

/// The strobes of a `SIE_CTRL` write; whether [`run`] has work.
pub(super) fn strobe(state: &mut State, strobes: u32, now: u64) -> bool {
    if !state.host_mode() {
        return false;
    }
    if strobes & SIE_STOP_TRANS != 0 {
        state.host.stop_epx();
    }
    if strobes & SIE_RESET_BUS != 0 {
        state.host.due |= DUE_RESET;
    }
    if strobes & SIE_START_TRANS != 0 {
        let then = state.sie_ctrl & (SIE_RECEIVE_DATA | SIE_SEND_DATA);
        state.host.stop_epx();
        state.host.retries = 0;
        // The buffer select is the controller's and a transfer starts on
        // buffer 0: `SEL` is "for device only".
        state.buf_sel &= !1;
        state.host.epx_then = then;
        state.host.epx = if state.sie_ctrl & SIE_SEND_SETUP != 0 {
            Epx::Setup
        } else if then & SIE_SEND_DATA != 0 {
            Epx::Out
        } else if then & SIE_RECEIVE_DATA != 0 {
            Epx::In
        } else {
            Epx::Idle
        };
        // "Delay packet(s) until after SOF."
        let from = if state.sie_ctrl & SIE_SOF_SYNC != 0 && state.host.frame_at != NO_EVENT {
            state.host.frame_at
        } else {
            now
        };
        // The registers' half holds no RAM; the caller arms through `poke`.
        state.host.epx_at = from.max(state.tick);
        state.host.epx_wait = true;
    }
    state.host.due != 0 || state.host.epx_wait
}

/// The mode, the power or the socket may have changed. No lock held.
pub(super) fn settle(regs: &Registers, live: bool, now: Option<u64>) {
    let hosting = {
        let mut state = regs.state.lock();
        let now = now.unwrap_or(0).max(state.tick);
        let hosting = live && state.host_mode() && state.phy_usable();
        if frames_wanted(&state, live) {
            if state.host.frame_at == NO_EVENT {
                state.host.frame_at = now.saturating_add(FRAME_TICKS);
            }
        } else {
            state.host.frame_at = NO_EVENT;
            state.host.due &= !DUE_SOF;
        }
        if hosting {
            state.host.due |= DUE_SAMPLE;
        } else if state.host.speed != SPEED_NONE || state.host.epx != Epx::Idle {
            // Not a host any more: the socket is nobody's, and that is not a
            // disconnection anyone is told about.
            state.host.speed = SPEED_NONE;
            state.host.stop_epx();
            state.host.due = 0;
        }
        regs.republish(&state);
        hosting
    };
    if hosting {
        run(regs);
    }
}

/// The control words were written while a transfer waited for its buffer:
/// schedule it if that armed it. No lock held.
pub(super) fn poke(regs: &Registers, now: Option<u64>) {
    let mut state = regs.state.lock();
    if !state.host.epx_wait {
        return;
    }
    // A transfer `START_TRANS` deferred to a frame keeps that start.
    let from = now.unwrap_or(0).max(state.host.epx_at_or_zero());
    arm_epx(regs, &mut state, from);
    regs.republish(&state);
}

impl HostState {
    fn epx_at_or_zero(&self) -> u64 {
        if self.epx_at == NO_EVENT { 0 } else { self.epx_at }
    }
}

/// What the socket holds, as a `SPEED` code.
fn sample(regs: &Registers) -> u8 {
    if regs.attached.load(Ordering::Relaxed) != 0 {
        // The device side of this very block.
        return SPEED_NONE;
    }
    match regs.bus.speed(regs.port) {
        Some(Speed::Full) => SPEED_FULL,
        Some(Speed::Low) => SPEED_LOW,
        // A USB 1.1 PHY: a high-speed device is not there.
        Some(Speed::High) | None => SPEED_NONE,
    }
}

/// One thing to do on the bus, decided under the lock and done outside it.
enum Job {
    Sample,
    Reset,
    Sof(u16),
    Setup(DeviceAddress, u8, SetupPacket),
    In(Slot, usize),
    /// The packet is boxed: it is up to 1023 bytes and the other jobs are
    /// a few words.
    Out(Slot, Box<[u8]>, DataPid),
}

/// The endpoint a data transaction is for, and the buffer it uses.
#[derive(Clone, Copy)]
struct Slot {
    /// 0 for `EPX`, 1–15 for an interrupt endpoint.
    n: usize,
    address: DeviceAddress,
    endpoint: u8,
    cfg: EpCfg,
    which: bool,
    half: u32,
    /// Where the buffer is in the RAM.
    base: usize,
}

impl Slot {
    /// The `BUFF_STATUS` bit: `EPX` is bit 0 and interrupt endpoint `n` sits
    /// where device endpoint `n`'s `IN` bit does.
    fn bit(&self) -> u32 {
        1 << (2 * self.n)
    }
}

/// Pick the next job, or `None` when nothing is due.
fn next_job(regs: &Registers, state: &mut State) -> Option<Job> {
    let host = &mut state.host;
    if host.due & DUE_SAMPLE != 0 {
        host.due &= !DUE_SAMPLE;
        return Some(Job::Sample);
    }
    if host.due & DUE_RESET != 0 {
        host.due &= !DUE_RESET;
        return Some(Job::Reset);
    }
    if host.due & DUE_SOF != 0 {
        host.due &= !DUE_SOF;
        let frame = host.frame;
        host.frame = (frame + 1) & 0x7ff;
        state.sof_rd = u32::from(frame);
        state.latch |= INT_HOST_SOF;
        // "Interrupt endpoints are polled by the controller once a SOF
        // packet has been sent."
        for n in 1..=15usize {
            if state.int_ep_ctrl & (1 << n) == 0 {
                state.host.int_wait[n - 1] = 0;
            } else if state.host.int_wait[n - 1] > 0 {
                state.host.int_wait[n - 1] -= 1;
            } else {
                state.host.due |= 1 << (DUE_INT_SHIFT + n as u32);
            }
        }
        // A plug, an unplug or a device asking to be woken is seen at the
        // frame. Both are lock-free questions; the answers are taken with
        // this block's lock released.
        if regs.bus.any_change() || regs.bus.any_remote_wakeup() {
            state.host.due |= DUE_SAMPLE;
        }
        // Only a full-speed bus carries a `SOF`; low speed gets a keep-alive
        // nothing here can see.
        if state.sie_ctrl & SIE_SOF_EN != 0 && state.host.speed == SPEED_FULL {
            return Some(Job::Sof(frame));
        }
        return next_job(regs, state);
    }
    if state.host.due & DUE_EPX != 0 {
        state.host.due &= !DUE_EPX;
        if let Some(job) = epx_job(regs, state) {
            return Some(job);
        }
    }
    while state.host.due >> DUE_INT_SHIFT != 0 {
        let n = (state.host.due >> DUE_INT_SHIFT).trailing_zeros() as usize;
        state.host.due &= !(1 << (DUE_INT_SHIFT + n as u32));
        if let Some(job) = int_job(regs, state, n) {
            return Some(job);
        }
    }
    None
}

/// The `EPX` transaction that is due, if its buffer is still armed.
fn epx_job(regs: &Registers, state: &mut State) -> Option<Job> {
    let target = state.addr_endp[0];
    let address = DeviceAddress((target & 0x7f) as u8);
    let endpoint = ((target >> ADDR_ENDPOINT_SHIFT) & 0xf) as u8;
    match state.host.epx {
        Epx::Idle => None,
        Epx::Setup => {
            let mut bytes = [0u8; 8];
            bytes.copy_from_slice(&state.ctl[..8]);
            Some(Job::Setup(address, endpoint, SetupPacket::decode(&bytes)))
        }
        Epx::In | Epx::Out => {
            let Some(cfg) = epx_cfg(regs, state) else {
                state.host.epx_wait = true;
                return None;
            };
            let (which, half) = epx_half(state, &cfg);
            let buf_ctrl = state.ctl32(BUF_CTRL_BASE);
            let slot = Slot {
                n: 0,
                address,
                endpoint,
                cfg,
                which,
                half,
                base: cfg.buffer(which, buf_ctrl),
            };
            let job = data_job(regs, state, slot, state.host.epx == Epx::Out);
            if job.is_none() {
                state.host.epx_wait = true;
            }
            job
        }
    }
}

/// Interrupt endpoint `n`'s poll, if it has a buffer for one.
fn int_job(regs: &Registers, state: &mut State, n: usize) -> Option<Job> {
    let ctrl = state.ctl32(EP_CTRL_BASE + 8 * (n - 1));
    let cfg = EpCfg::decode(ctrl)?;
    // "a value of 9 would poll the endpoint every 10ms."
    state.host.int_wait[n - 1] = ((ctrl >> EP_CTRL_INTERVAL_SHIFT) & EP_CTRL_INTERVAL) as u16;
    let target = state.addr_endp[n];
    let slot = Slot {
        n,
        address: DeviceAddress((target & 0x7f) as u8),
        endpoint: ((target >> ADDR_ENDPOINT_SHIFT) & 0xf) as u8,
        // "Because interrupt endpoints are single-buffered, the BUF1 part of
        // the buffer control register is invalid."
        cfg: EpCfg {
            double: false,
            int_stall: false,
            int_nak: false,
            ..cfg
        },
        which: false,
        half: state.ctl32(BUF_CTRL_BASE + 8 * n) & 0xffff,
        base: cfg.base,
    };
    data_job(regs, state, slot, target & ADDR_INTEP_OUT != 0)
}

/// An `IN` or `OUT` on `slot`, if its buffer is the controller's to use.
fn data_job(regs: &Registers, state: &State, slot: Slot, out: bool) -> Option<Job> {
    let cap = slot.cfg.capacity();
    let len = ((slot.half & BUF_LEN) as usize).min(cap);
    if out {
        // "FULL + AVAILABLE if an OUT transfer".
        if slot.half & (BUF_AVAIL | BUF_FULL) != (BUF_AVAIL | BUF_FULL) {
            return None;
        }
        let mut data = alloc::vec![0u8; len].into_boxed_slice();
        regs.ram_read(state, slot.base, &mut data);
        let pid = DataPid::from_toggle(!slot.cfg.iso && slot.half & BUF_PID != 0);
        Some(Job::Out(slot, data, pid))
    } else {
        // "NOT FULL + AVAILABLE for an IN transfer".
        if slot.half & (BUF_AVAIL | BUF_FULL) != BUF_AVAIL {
            return None;
        }
        Some(Job::In(slot, len))
    }
}

/// Write `slot`'s status back and raise what a completed buffer raises.
fn complete(state: &mut State, slot: &Slot, len: usize, full: bool) {
    let status =
        (slot.half & (BUF_PID | BUF_LAST)) | (len as u32 & BUF_LEN) | if full { BUF_FULL } else { 0 };
    state.set_ctl16(
        BUF_CTRL_BASE + 8 * slot.n + 2 * usize::from(slot.which),
        status as u16,
    );
    if slot.cfg.double {
        // "the host controller toggles between the BUF0 and BUF1 sections".
        state.buf_sel ^= slot.bit();
    }
    state.buffer_done(slot.bit(), slot.which, &slot.cfg);
}

/// A transaction that did not move data ended the way `status` says.
/// Returns whether the transfer goes on.
fn failed(state: &mut State, slot: Option<&Slot>, status: Status, now: u64) -> bool {
    let epx = slot.is_none_or(|slot| slot.n == 0);
    match status {
        Status::Nak if !epx => {
            // "the hub replies with a NAK to the controller, and nothing
            // happens."
            true
        }
        Status::Nak => {
            state.sie_status |= ST_NAK_REC;
            state.host.retries = (state.host.retries + 1) & 0x3ff;
            if state.nak_poll & NAK_STOP_EPX != 0 {
                state.nak_poll |= NAK_EPX_STOPPED;
                state.host.stop_epx();
                return false;
            }
            // "the wait time in microseconds before trying again".
            let shift = if state.host.speed == SPEED_LOW {
                0
            } else {
                NAK_DELAY_FS_SHIFT
            };
            let micros = u64::from((state.nak_poll >> shift) & NAK_DELAY).max(1);
            state.host.epx_at = now.saturating_add(micros * MICRO_TICKS);
            true
        }
        Status::Stall => {
            state.sie_status |= ST_STALL_REC;
            if let Some(slot) = slot {
                // "Send STALL for device, STALL received for host."
                let off = BUF_CTRL_BASE + 8 * slot.n;
                let low = (state.ctl32(off) & 0xffff) | BUF_STALL;
                state.set_ctl16(off, low as u16);
            }
            if epx {
                state.host.stop_epx();
            }
            false
        }
        Status::Babble => {
            state.sie_status |= ST_RX_OVERFLOW;
            if epx {
                state.host.stop_epx();
            }
            false
        }
        _ => {
            // Nothing answered: "Raise RX timeout error if the device
            // doesn't reply."
            state.sie_status |= ST_RX_TIMEOUT;
            if epx {
                state.host.stop_epx();
            }
            false
        }
    }
}

/// Do what is due on the bus. No lock held.
pub(super) fn run(regs: &Registers) {
    // A frame is one `SOF`, one `EPX` transaction and fifteen polls at most;
    // the bound is for a state this code did not foresee.
    for _ in 0..64 {
        let job = {
            let mut state = regs.state.lock();
            let job = next_job(regs, &mut state);
            if job.is_none() {
                regs.republish(&state);
            }
            job
        };
        let Some(job) = job else {
            return;
        };
        match job {
            Job::Sample => {
                let moved = regs.bus.take_change(regs.port);
                let woken = regs.bus.take_remote_wakeup(regs.port);
                let speed = sample(regs);
                let changed = {
                    let mut state = regs.state.lock();
                    if woken {
                        // "Host: Device has initiated a remote resume."
                        state.sie_status |= ST_RESUME;
                    }
                    let changed = state.host.speed != speed;
                    if changed {
                        state.host.speed = speed;
                        // "raised when a device is connected or disconnected
                        // (i.e. when SIE_STATUS.SPEED changes)".
                        state.latch |= INT_HOST_CONN_DIS;
                        state.host.stop_epx();
                    }
                    changed
                };
                // TinyUSB's driver has no port reset: a device that is there
                // is a device that can be addressed. Said again when nothing
                // changed, because a device swapped for another of the same
                // speed between two looks arrives with its port disabled.
                if changed || moved {
                    regs.bus.set_enabled(regs.port, speed != SPEED_NONE);
                }
            }
            Job::Reset => {
                regs.bus.reset_port(regs.port);
                let present = regs.state.lock().host.speed != SPEED_NONE;
                regs.bus.set_enabled(regs.port, present);
            }
            Job::Sof(frame) => regs.bus.start_of_frame(frame),
            Job::Setup(address, endpoint, packet) => {
                let status = regs.bus.setup(address, endpoint, packet);
                let mut state = regs.state.lock();
                let now = state.tick;
                if status == Status::Ack {
                    state.sie_status |= ST_ACK_REC;
                    let then = state.host.epx_then;
                    state.host.epx = if then & SIE_SEND_DATA != 0 {
                        Epx::Out
                    } else if then & SIE_RECEIVE_DATA != 0 {
                        Epx::In
                    } else {
                        // "A setup packet is sent when no data in or data
                        // out transaction follows."
                        state.sie_status |= ST_TRANS_COMPLETE;
                        Epx::Idle
                    };
                    arm_epx(regs, &mut state, now);
                } else {
                    failed(&mut state, None, status, now);
                }
            }
            Job::In(slot, want) => {
                let mut data = [0u8; MAX_ISO_PACKET];
                let (done, pid) = regs
                    .bus
                    .read_pid(slot.address, slot.endpoint, &mut data[..want]);
                let mut state = regs.state.lock();
                let now = state.tick;
                finish_in(regs, &mut state, &slot, done, pid, &data, want, now);
            }
            Job::Out(slot, data, pid) => {
                let len = data.len();
                let done = regs
                    .bus
                    .write_pid(slot.address, slot.endpoint, &data, pid);
                let mut state = regs.state.lock();
                let now = state.tick;
                let epx = slot.n == 0;
                // "If the endpoint type is isochronous, there is no ACK
                // phase."
                if done.status == Status::Ack || slot.cfg.iso {
                    if !slot.cfg.iso {
                        state.sie_status |= ST_ACK_REC;
                    }
                    complete(&mut state, &slot, len, false);
                    if slot.half & BUF_LAST != 0 {
                        state.sie_status |= ST_TRANS_COMPLETE;
                        if epx {
                            state.host.stop_epx();
                            if slot.cfg.per_two && !slot.cfg.per_buffer && !slot.which {
                                state.buff_status |= slot.bit();
                                state.should_handle &= !slot.bit();
                            }
                        }
                    } else if epx {
                        arm_epx(regs, &mut state, now);
                    }
                } else {
                    failed(&mut state, Some(&slot), done.status, now);
                }
            }
        }
    }
    let state = regs.state.lock();
    regs.republish(&state);
}

/// An `IN` transaction on `slot` came back.
#[allow(clippy::too_many_arguments)]
fn finish_in(
    regs: &Registers,
    state: &mut State,
    slot: &Slot,
    done: Completion,
    pid: Option<DataPid>,
    data: &[u8],
    want: usize,
    now: u64,
) {
    let epx = slot.n == 0;
    if done.status != Status::Ack {
        if slot.cfg.iso {
            // Nothing came, and nothing is retried: the next frame is the
            // next chance.
            if epx {
                state.host.stop_epx();
            }
        } else {
            failed(state, Some(slot), done.status, now);
        }
        return;
    }
    if !slot.cfg.iso && pid.is_some_and(|pid| pid.toggle() != (slot.half & BUF_PID != 0)) {
        // "An IN packet from the device has the wrong data PID": a packet
        // the host already has. It is acknowledged and not kept.
        state.sie_status |= ST_DATA_SEQ_ERROR;
        if epx {
            state.host.stop_epx();
        }
        return;
    }
    let len = (done.len as usize).min(want);
    regs.ram_write(state, slot.base, &data[..len]);
    complete(state, slot, len, true);
    let short = len < want;
    if short {
        // "Host: the current transfer will be stopped early."
        state.sie_status |= ST_RX_SHORT_PACKET;
    }
    // "An IN packet is received and the LAST_BUFF bit is set [...] An IN
    // packet is received with zero length".
    if slot.half & BUF_LAST != 0 || len == 0 {
        state.sie_status |= ST_TRANS_COMPLETE;
    }
    if epx {
        if slot.half & BUF_LAST != 0 || len == 0 || short {
            state.host.stop_epx();
            // With an interrupt per two buffers, a transfer that ends on its
            // first would otherwise end in silence.
            if slot.cfg.per_two && !slot.cfg.per_buffer && !slot.which {
                state.buff_status |= slot.bit();
                state.should_handle &= !slot.bit();
            }
        } else {
            arm_epx(regs, state, now);
        }
    }
}

/// The host side of a restored snapshot: the port is the host's again.
pub(super) fn after_load(regs: &Registers) {
    let enabled = {
        let state = regs.state.lock();
        state.host_mode() && state.host.port_enabled()
    };
    if enabled {
        regs.bus.set_enabled(regs.port, true);
    }
}
