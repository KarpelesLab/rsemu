//! A USB host that wants one thing from whatever is plugged in: its serial
//! port. Class `usb.cdc-host`.
//!
//! The other end of a development board's USB cable, as far as its firmware
//! is concerned: a host that enumerates the device, finds a CDC-ACM data
//! interface, opens it, and connects it to a **character port** — the same
//! named seam a UART model writes to, which `--console` and a test can read.
//! With it a board whose firmware prints over USB (pico-sdk's `stdio_usb`,
//! TinyUSB's CDC class) has a console:
//!
//! ```text
//! object usbhost "usb.cdc-host" { clock = xtal / 12000, bus = "usb", port = 0, chardev = "usb-console" }
//! ```
//!
//! It is not a host *controller*: it has no registers and no guest drives
//! it. It sits on a [`UsbBus`] port as the host — the role a test plays in
//! `tests/rp2350_usb.rs` — and belongs in a machine whose own controller is
//! a device on that port.
//!
//! | Property | |
//! | --- | --- |
//! | `bus`, `port` | which port of which bus it hosts; default port 0 |
//! | `chardev` | the character port the serial data goes to and comes from |
//! | `enabled` | default `true`. `false` is a host that is not there: nothing is ever asked of the bus, and the object costs nothing. For a machine file that wants the console to be a parameter |
//! | `clock` | **one tick is one frame**, a millisecond: `xtal / 12000` from a 12 MHz crystal |
//!
//! # What it does, frame by frame
//!
//! * **Nothing on the port.** It looks ten times a second — the 100 ms a
//!   host waits for a connection to stop bouncing anyway (USB 2.0 §7.1.7.3)
//!   — and issues nothing: an empty socket costs ten events a second.
//! * **Something arrives.** One more debounce interval, a bus reset held for
//!   the 10 ms of §7.1.7.5, then a start of frame every millisecond from
//!   there on: a device that hears none suspends, and TinyUSB stops writing
//!   to a suspended port.
//! * **Enumeration** (§9.1.2), one control transfer at a time and a frame
//!   between them: the first eight bytes of the device descriptor for the
//!   size of endpoint zero, `SET_ADDRESS`, the device descriptor, the
//!   configuration descriptor twice (its header, then all of it),
//!   `SET_CONFIGURATION`. The configuration is walked for a CDC **data**
//!   interface (class `0Ah`) with a bulk endpoint each way, and the
//!   communications interface (class `02h`) before it.
//! * **Opening the port** (CDC PSTN 1.2 §6.3.10, §6.3.12):
//!   `SET_LINE_CODING` 115200 8N1, then `SET_CONTROL_LINE_STATE` with DTR
//!   and RTS — which is what `stdio_usb_connected()` waits for.
//! * **Running.** Each frame: up to eight `IN` packets from the bulk
//!   endpoint into the character port, while the port will take them, and
//!   one `OUT` packet of whatever the port has for the device. A packet the
//!   device does not take (`NAK`) is kept and offered again.
//!
//! A device with no CDC data interface is left configured and idle, with
//! its frames. A request that fails (`STALL`, or no answer for a second)
//! ends enumeration the same way. Unplugging returns to the first state.
//!
//! # Not modelled
//!
//! * The notification endpoint is never polled, and `SERIAL_STATE` is not
//!   read: nothing here has a use for the modem lines.
//! * No retry of a failed enumeration, no second configuration, no
//!   alternate settings, no hubs. Low-speed devices are driven like
//!   full-speed ones — the bus model does not time bits.
//! * Suspend and resume. The port is never suspended.
//! * Line coding from the host side: always 115200 8N1. The character port
//!   carries bytes, not a baud rate.
//!
//! # Sources
//!
//! USB 2.0 chapters 8 and 9; *USB Class Definitions for Communications
//! Devices* 1.2 and its PSTN subclass 1.2 (the class codes, the functional
//! descriptors' place in a configuration, `SET_LINE_CODING`,
//! `SET_CONTROL_LINE_STATE`). No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::usb::{DeviceAddress, SetupPacket, Status, UsbBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::Instance;

const CLASS_NAME: &str = "usb.cdc-host";
const STATE_VERSION: u32 = 1;

/// Frames between two looks at an empty port, and the debounce of a new
/// connection (USB 2.0 §7.1.7.3, T_ATTDB).
const DEBOUNCE_FRAMES: u64 = 100;
/// Frames a bus reset is held for (§7.1.7.5, T_DRSTR, for a root port).
const RESET_FRAMES: u64 = 10;
/// Frames a device is given to take its new address (§9.2.6.3).
const ADDRESS_FRAMES: u64 = 2;
/// Frames a control transfer is retried for before it is given up on.
const TRANSFER_FRAMES: u16 = 1000;
/// The address the device is given.
const ADDRESS: u8 = 1;
/// Bulk `IN` packets taken in one frame at most. A full-speed frame holds
/// nineteen 64-byte packets (§5.8.4); eight leaves the rest of it free.
const IN_PACKETS_PER_FRAME: usize = 8;
/// The largest configuration descriptor it will read.
const MAX_CONFIG: usize = 1024;
const NO_EVENT: u64 = u64::MAX;

/// Where the host is with the port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Phase {
    /// Nothing there, as far as it knows.
    Empty = 0,
    /// Something appeared; waiting for it to stay.
    Debounce = 1,
    /// Holding the bus in reset.
    Reset = 2,
    /// The device descriptor's first eight bytes, at address zero.
    Header = 3,
    SetAddress = 4,
    /// Letting the address take.
    Addressed = 5,
    DeviceDescriptor = 6,
    ConfigHeader = 7,
    Config = 8,
    SetConfiguration = 9,
    SetLineCoding = 10,
    SetControlLines = 11,
    /// The serial port is open.
    Running = 12,
    /// Configured or abandoned: frames and nothing else.
    Idle = 13,
}

impl Phase {
    fn from_u8(v: u8) -> Option<Phase> {
        use Phase::*;
        [
            Empty,
            Debounce,
            Reset,
            Header,
            SetAddress,
            Addressed,
            DeviceDescriptor,
            ConfigHeader,
            Config,
            SetConfiguration,
            SetLineCoding,
            SetControlLines,
            Running,
            Idle,
        ]
        .into_iter()
        .find(|p| *p as u8 == v)
    }

    /// Whether the host is sending frames.
    fn framing(self) -> bool {
        self as u8 >= Phase::Header as u8
    }
}

/// The three stages of a control transfer (USB 2.0 §8.5.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Stage {
    Setup = 0,
    Data = 1,
    Status = 2,
}

/// A control transfer in flight. Its own state machine rather than
/// [`bus::usb::host::ControlTransfer`](crate::bus::usb::host::ControlTransfer)
/// for one reason: this one is in a snapshot, stage and all.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Transfer {
    setup: SetupPacket,
    stage: Stage,
    /// What came back, or what is going out.
    data: Vec<u8>,
    /// How much of an outgoing `data` has been taken.
    sent: u16,
    /// Frames it has been waited on.
    waited: u16,
}

/// How a step of a transfer went.
enum Step {
    /// `NAK`: try again next frame.
    Wait,
    Done,
    Failed,
}

/// Everything in the snapshot.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    phase: Phase,
    /// The frame the phase moves on at, for the phases that wait.
    until: u64,
    /// The frame number, as the last `SOF` carried it.
    frame: u64,
    /// The device's address once it has one.
    address: u8,
    /// `bMaxPacketSize0`.
    ep0: u8,
    /// The configuration value and total length, from its header.
    config: u8,
    config_len: u16,
    /// The communications interface, and the data interface's endpoints.
    comm: u8,
    bulk_in: u8,
    bulk_out: u8,
    transfer: Option<Transfer>,
    /// A packet for the device that it has not taken yet.
    pending_out: Vec<u8>,
}

impl State {
    const fn new() -> State {
        State {
            phase: Phase::Empty,
            until: 0,
            frame: 0,
            address: 0,
            ep0: 8,
            config: 0,
            config_len: 0,
            comm: 0,
            bulk_in: 0,
            bulk_out: 0,
            transfer: None,
            pending_out: Vec::new(),
        }
    }
}

const fn get_descriptor(kind: u8, length: u16) -> SetupPacket {
    SetupPacket {
        request_type: 0x80,
        request: 6,
        value: (kind as u16) << 8,
        index: 0,
        length,
    }
}

const fn standard_out(request: u8, value: u16) -> SetupPacket {
    SetupPacket {
        request_type: 0x00,
        request,
        value,
        index: 0,
        length: 0,
    }
}

/// 115200 baud, one stop bit, no parity, eight data bits (PSTN §6.3.11).
const LINE_CODING: [u8; 7] = [0x00, 0xc2, 0x01, 0x00, 0, 0, 8];

/// The CDC data interface in a configuration descriptor: `(communications
/// interface, bulk IN endpoint, bulk OUT endpoint)`.
fn find_cdc(config: &[u8]) -> Option<(u8, u8, u8)> {
    let (mut comm, mut class) = (None, 0u8);
    let (mut bulk_in, mut bulk_out) = (None, None);
    let mut at = 0;
    while at + 2 <= config.len() {
        let (len, kind) = (usize::from(config[at]), config[at + 1]);
        if len < 2 || at + len > config.len() {
            break;
        }
        match kind {
            // An interface. The first data interface complete with both
            // endpoints is the one; a second starts the search again.
            4 if len >= 9 => {
                if class == 0x0a && bulk_in.is_some() && bulk_out.is_some() {
                    break;
                }
                class = config[at + 5];
                (bulk_in, bulk_out) = (None, None);
                if class == 0x02 {
                    comm = Some(config[at + 2]);
                }
            }
            // An endpoint: bulk, on the data interface.
            5 if len >= 7 && class == 0x0a && config[at + 3] & 3 == 2 => {
                let address = config[at + 2];
                if address & 0x80 != 0 {
                    bulk_in.get_or_insert(address & 0xf);
                } else {
                    bulk_out.get_or_insert(address & 0xf);
                }
            }
            _ => {}
        }
        at += len;
    }
    match (class, bulk_in, bulk_out) {
        // A data interface with no communications interface in front of it
        // takes its class requests on interface 0, where a lone one sits.
        (0x0a, Some(i), Some(o)) => Some((comm.unwrap_or(0), i, o)),
        _ => None,
    }
}

/// The host. See the [module docs](self).
pub struct CdcHost {
    bus: Arc<UsbBus>,
    port: u8,
    chardev: Arc<dyn CharDevice>,
    enabled: bool,
    state: Mutex<State>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next: AtomicU64,
}

impl core::fmt::Debug for CdcHost {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut s = f.debug_struct("CdcHost");
        s.field("port", &self.port).field("enabled", &self.enabled);
        match self.state.try_lock() {
            Some(state) => s.field("phase", &state.phase),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl CdcHost {
    /// Validate `props` and build the host.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `bus` or `chardev` is missing, `port` is out
    /// of range, or a property this class does not know was given.
    pub fn new(props: &Props) -> Result<CdcHost> {
        let mut r = props.reader();
        let bus_name = r.require_str("bus")?.to_string();
        let port = r.or_range("port", 0u64, 0..=u64::from(u8::MAX - 1))? as u8;
        let chardev = r.require_str("chardev")?.to_string();
        let enabled = r.or("enabled", true)?;
        r.finish()?;
        let bus = buses::attach(props, &bus_name, port + 1)?;
        if port >= bus.port_count() {
            return Err(Error::Property(alloc::format!(
                "`port = {port}`: the bus `{bus_name}` has {} port(s)",
                bus.port_count()
            )));
        }
        Ok(CdcHost::with_parts(
            bus,
            port,
            ports::attach(props, &chardev)?,
            enabled,
        ))
    }

    /// A host on a bus and a character device the caller already holds.
    #[must_use]
    pub fn with_parts(
        bus: Arc<UsbBus>,
        port: u8,
        chardev: Arc<dyn CharDevice>,
        enabled: bool,
    ) -> CdcHost {
        CdcHost {
            bus,
            port,
            chardev,
            enabled,
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            tick: AtomicU64::new(0),
            next: AtomicU64::new(if enabled { 1 } else { NO_EVENT }),
        }
    }

    /// Whether the device's serial port has been found and opened.
    #[must_use]
    pub fn is_open(&self) -> bool {
        self.state.lock().phase == Phase::Running
    }

    /// One frame: tick `now` of the host's own millisecond clock.
    ///
    /// The state is taken out of its lock for the length of the frame and
    /// put back after: every bus call here reaches the device on the port,
    /// which takes its own lock (`CLAUDE.md`, the re-entrancy contract).
    /// Nothing else touches the state in between — a frame is run by the
    /// scheduler alone.
    fn frame(&self, now: u64) -> u64 {
        let mut st = core::mem::replace(&mut *self.state.lock(), State::new());
        let next = self.run(&mut st, now);
        *self.state.lock() = st;
        next
    }

    /// Run frame `now` and say when the next one is.
    fn run(&self, st: &mut State, now: u64) -> u64 {
        let connected = self.bus.connected(self.port);
        if !connected && st.phase != Phase::Empty {
            // Unplugged, at any point: forget it.
            *st = State::new();
        }
        match st.phase {
            Phase::Empty => {
                if !connected {
                    return now + DEBOUNCE_FRAMES;
                }
                st.phase = Phase::Debounce;
                st.until = now + DEBOUNCE_FRAMES;
                return st.until;
            }
            Phase::Debounce => {
                if now < st.until {
                    return st.until;
                }
                self.bus.reset_port(self.port);
                st.phase = Phase::Reset;
                st.until = now + RESET_FRAMES;
                return st.until;
            }
            Phase::Reset => {
                if now < st.until {
                    return st.until;
                }
                self.bus.set_enabled(self.port, true);
                st.phase = Phase::Header;
            }
            _ => {}
        }

        // From here on the port is live: a frame begins.
        st.frame = st.frame.wrapping_add(1);
        self.bus.start_of_frame((st.frame & 0x7ff) as u16);
        match st.phase {
            Phase::Addressed => {
                if now >= st.until {
                    st.address = ADDRESS;
                    st.phase = Phase::DeviceDescriptor;
                }
            }
            Phase::Running => self.serve(st),
            Phase::Idle => {}
            _ => self.enumerate(st, now),
        }
        now + 1
    }

    /// The request the current phase of enumeration makes.
    fn request(st: &State) -> (SetupPacket, Vec<u8>) {
        let class_out = |request: u8, value: u16, length: u16| SetupPacket {
            request_type: 0x21,
            request,
            value,
            index: u16::from(st.comm),
            length,
        };
        match st.phase {
            Phase::Header => (get_descriptor(1, 8), Vec::new()),
            Phase::SetAddress => (standard_out(5, u16::from(ADDRESS)), Vec::new()),
            Phase::DeviceDescriptor => (get_descriptor(1, 18), Vec::new()),
            Phase::ConfigHeader => (get_descriptor(2, 9), Vec::new()),
            Phase::Config => (get_descriptor(2, st.config_len), Vec::new()),
            Phase::SetConfiguration => (standard_out(9, u16::from(st.config)), Vec::new()),
            Phase::SetLineCoding => (class_out(0x20, 0, 7), LINE_CODING.to_vec()),
            // DTR and RTS.
            _ => (class_out(0x22, 3, 0), Vec::new()),
        }
    }

    /// One frame of enumeration: start the phase's transfer or carry it on,
    /// and act on its answer when it is over.
    fn enumerate(&self, st: &mut State, now: u64) {
        let mut xfer = st.transfer.take().unwrap_or_else(|| {
            let (setup, data) = CdcHost::request(st);
            Transfer {
                setup,
                stage: Stage::Setup,
                data,
                sent: 0,
                waited: 0,
            }
        });
        match self.step(st, &mut xfer) {
            Step::Wait => {
                xfer.waited += 1;
                if xfer.waited >= TRANSFER_FRAMES {
                    st.phase = Phase::Idle;
                } else {
                    st.transfer = Some(xfer);
                }
            }
            Step::Failed => st.phase = Phase::Idle,
            Step::Done => self.answered(st, &xfer.data, now),
        }
    }

    /// A transfer of enumeration succeeded with `data`.
    fn answered(&self, st: &mut State, data: &[u8], now: u64) {
        st.phase = match st.phase {
            Phase::Header => {
                // `bMaxPacketSize0` is 8, 16, 32 or 64 (§9.6.1).
                match data.get(7) {
                    Some(&size) if matches!(size, 8 | 16 | 32 | 64) => {
                        st.ep0 = size;
                        Phase::SetAddress
                    }
                    _ => Phase::Idle,
                }
            }
            Phase::SetAddress => {
                st.until = now + ADDRESS_FRAMES;
                Phase::Addressed
            }
            Phase::DeviceDescriptor => Phase::ConfigHeader,
            Phase::ConfigHeader => {
                let total = data.get(2..4).map(|b| u16::from_le_bytes([b[0], b[1]]));
                match total {
                    Some(total) if data.len() >= 9 && usize::from(total) <= MAX_CONFIG => {
                        st.config = data[5];
                        st.config_len = total.max(9);
                        Phase::Config
                    }
                    _ => Phase::Idle,
                }
            }
            Phase::Config => {
                if let Some((comm, bulk_in, bulk_out)) = find_cdc(data) {
                    (st.comm, st.bulk_in, st.bulk_out) = (comm, bulk_in, bulk_out);
                }
                Phase::SetConfiguration
            }
            Phase::SetConfiguration if st.bulk_in == 0 => Phase::Idle,
            Phase::SetConfiguration => Phase::SetLineCoding,
            Phase::SetLineCoding => Phase::SetControlLines,
            _ => Phase::Running,
        };
    }

    /// Carry a control transfer as far as it will go in this frame.
    fn step(&self, st: &State, xfer: &mut Transfer) -> Step {
        let address = DeviceAddress(st.address);
        let max = usize::from(st.ep0);
        let to_host = xfer.setup.request_type & 0x80 != 0;
        loop {
            match xfer.stage {
                Stage::Setup => match self.bus.setup(address, 0, xfer.setup) {
                    Status::Ack => xfer.stage = Stage::Data,
                    Status::Nak => return Step::Wait,
                    _ => return Step::Failed,
                },
                Stage::Data if to_host => {
                    let want = usize::from(xfer.setup.length);
                    if xfer.data.len() >= want {
                        xfer.stage = Stage::Status;
                        continue;
                    }
                    let mut packet = [0u8; 64];
                    let done = self.bus.read(address, 0, &mut packet[..max]);
                    match done.status {
                        Status::Ack => {
                            let got = (done.len as usize).min(max);
                            let room = want - xfer.data.len();
                            xfer.data.extend_from_slice(&packet[..got.min(room)]);
                            // A short packet ends the stage (§5.5.3).
                            if got < max {
                                xfer.stage = Stage::Status;
                            }
                        }
                        Status::Nak => return Step::Wait,
                        _ => return Step::Failed,
                    }
                }
                Stage::Data => {
                    let sent = usize::from(xfer.sent);
                    if sent >= xfer.data.len() {
                        xfer.stage = Stage::Status;
                        continue;
                    }
                    let end = (sent + max).min(xfer.data.len());
                    match self.bus.write(address, 0, &xfer.data[sent..end]).status {
                        Status::Ack => xfer.sent = end as u16,
                        Status::Nak => return Step::Wait,
                        _ => return Step::Failed,
                    }
                }
                // The zero-length packet the other way.
                Stage::Status => {
                    let status = if to_host {
                        self.bus.write(address, 0, &[]).status
                    } else {
                        self.bus.read(address, 0, &mut []).status
                    };
                    return match status {
                        Status::Ack => Step::Done,
                        Status::Nak => Step::Wait,
                        _ => Step::Failed,
                    };
                }
            }
        }
    }

    /// One frame of an open serial port.
    fn serve(&self, st: &mut State) {
        let address = DeviceAddress(st.address);
        // Device to host, for as long as the port has room for a packet.
        for _ in 0..IN_PACKETS_PER_FRAME {
            if !self.chardev.writable() {
                break;
            }
            let mut packet = [0u8; 64];
            let done = self.bus.read(address, st.bulk_in, &mut packet);
            if done.status != Status::Ack {
                break;
            }
            let got = (done.len as usize).min(packet.len());
            // A port that takes less than it said it would loses the rest,
            // as a terminal that is not keeping up does.
            let _ = self.chardev.write(&packet[..got]);
            if got < packet.len() {
                break;
            }
        }
        self.chardev.flush();
        // Host to device: one packet, kept until it is taken.
        if st.pending_out.is_empty() {
            let mut packet = [0u8; 64];
            let n = self.chardev.read(&mut packet);
            st.pending_out.extend_from_slice(&packet[..n]);
        }
        if !st.pending_out.is_empty()
            && self.bus.write(address, st.bulk_out, &st.pending_out).status != Status::Nak
        {
            // Taken, or refused for good: either way it is not offered again.
            st.pending_out.clear();
        }
    }
}

impl Device for CdcHost {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The host is the other end of the cable: a reset of the board is
        // not a reset of whatever it is plugged into. A power-on reset of
        // the machine is the whole bench starting again.
        if kind.is_power_on() {
            *self.state.lock() = State::new();
            let next = if self.enabled {
                self.tick.load(Ordering::Relaxed) + 1
            } else {
                NO_EVENT
            };
            self.next.store(next, Ordering::Relaxed);
        }
    }

    fn is_lazy(&self) -> bool {
        self.enabled
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // Below its next frame a catch-up only moves the tick.
        true
    }

    fn current_tick(&self) -> u64 {
        self.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        let was = self.tick.fetch_max(tick, Ordering::Relaxed);
        if tick <= was || !self.enabled || tick < self.next.load(Ordering::Relaxed) {
            return;
        }
        // One frame per event, at the tick it was asked for. A frame that
        // was slept through is not replayed: nothing was on the bus in it.
        let next = self.frame(tick);
        self.next.store(next, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next.load(Ordering::Relaxed) {
            NO_EVENT => None,
            // Never at or behind where the device stands.
            at => Some(at.max(self.tick.load(Ordering::Relaxed) + 1)),
        }
    }

    fn attach_lazy(&self, _handle: LazyHandle) {}

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.save_to(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.load_from(r)
    }

    fn after_load(&self) {
        // The port's enable is the bus's, and the bus is host state rather
        // than the machine's: a host that had the port live has it live.
        if self.enabled && self.state.lock().phase.framing() {
            self.bus.set_enabled(self.port, true);
        }
    }
}

impl CdcHost {
    fn save_to(&self, w: &mut impl Sink) -> Result<()> {
        let st = self.state.lock();
        w.write_u8(st.phase as u8)?;
        w.write_u64(st.until)?;
        w.write_u64(st.frame)?;
        for byte in [
            st.address,
            st.ep0,
            st.config,
            st.comm,
            st.bulk_in,
            st.bulk_out,
        ] {
            w.write_u8(byte)?;
        }
        w.write_u16(st.config_len)?;
        w.write_u64(self.tick.load(Ordering::Relaxed))?;
        w.write_u64(self.next.load(Ordering::Relaxed))?;
        w.write_bytes(&st.pending_out)?;
        match &st.transfer {
            None => w.write_bool(false)?,
            Some(xfer) => {
                w.write_bool(true)?;
                w.write_all(&xfer.setup.encode())?;
                w.write_u8(xfer.stage as u8)?;
                w.write_u16(xfer.sent)?;
                w.write_u16(xfer.waited)?;
                w.write_bytes(&xfer.data)?;
            }
        }
        Ok(())
    }

    fn load_from<'a>(&self, r: &mut impl Source<'a>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("usb.cdc-host: {what}"));
        let mut st = State::new();
        st.phase = Phase::from_u8(r.read_u8()?).ok_or_else(|| bad("an unknown phase"))?;
        st.until = r.read_u64()?;
        st.frame = r.read_u64()?;
        st.address = r.read_u8()? & 0x7f;
        st.ep0 = r.read_u8()?;
        if !matches!(st.ep0, 8 | 16 | 32 | 64) {
            return Err(bad("an endpoint zero of no legal size"));
        }
        st.config = r.read_u8()?;
        st.comm = r.read_u8()?;
        st.bulk_in = r.read_u8()? & 0xf;
        st.bulk_out = r.read_u8()? & 0xf;
        st.config_len = r.read_u16()?;
        if usize::from(st.config_len) > MAX_CONFIG {
            return Err(bad("a configuration longer than it reads"));
        }
        let tick = r.read_u64()?;
        let next = r.read_u64()?;
        let pending = r.read_bytes()?;
        if pending.len() > 64 {
            return Err(bad("more than a packet pending"));
        }
        st.pending_out = pending.to_vec();
        if r.read_bool()? {
            let mut raw = [0u8; 8];
            raw.copy_from_slice(r.take(8)?);
            let stage = match r.read_u8()? {
                0 => Stage::Setup,
                1 => Stage::Data,
                2 => Stage::Status,
                _ => return Err(bad("an unknown transfer stage")),
            };
            let sent = r.read_u16()?;
            let waited = r.read_u16()?;
            let data = r.read_bytes()?.to_vec();
            if data.len() > MAX_CONFIG || usize::from(sent) > data.len() {
                return Err(bad("a transfer larger than any it makes"));
            }
            st.transfer = Some(Transfer {
                setup: SetupPacket::decode(&raw),
                stage,
                data,
                sent,
                waited,
            });
        }
        *self.state.lock() = st;
        self.tick.store(tick, Ordering::Relaxed);
        self.next.store(
            if self.enabled { next } else { NO_EVENT },
            Ordering::Relaxed,
        );
        Ok(())
    }
}

impl Instance for CdcHost {}

/// The `usb.cdc-host` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a USB host that enumerates the device on its port and bridges its CDC-ACM \
              serial port to a character port",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the USB bus it is the host of",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Uint,
            required: false,
            summary: "which port of that bus (default 0)",
        },
        PropertySpec {
            name: "chardev",
            kind: ValueKind::Str,
            required: true,
            summary: "the character port the device's serial data goes to and comes from",
        },
        PropertySpec {
            name: "enabled",
            kind: ValueKind::Bool,
            required: false,
            summary: "false is a host that is not there (default true)",
        },
    ],
    construct: |props| Ok(Box::new(CdcHost::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(CdcHost::new(props)?)))
}

/// What the validator should know about `usb.cdc-host`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("port", ValueKind::Uint).range(0, u64::from(u8::MAX - 1)))
        .prop(PropSchema::new("chardev", ValueKind::Str).required())
        .prop(PropSchema::new("enabled", ValueKind::Bool))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::usb::{Completion, Speed, UsbDevice};
    use crate::host::chardev::CharPort;
    use alloc::collections::VecDeque;
    use alloc::vec;

    /// A configuration with a CDC-ACM function as TinyUSB lays one out: the
    /// communications interface with its functional descriptors and
    /// notification endpoint, then the data interface.
    const CONFIG: [u8; 67] = [
        9, 2, 67, 0, 2, 1, 0, 0x80, 50, // configuration
        9, 4, 0, 0, 1, 2, 2, 0, 0, // interface 0: communications, ACM
        5, 0x24, 0, 0x20, 1, // header
        5, 0x24, 1, 0, 1, // call management
        4, 0x24, 2, 2, // ACM
        5, 0x24, 6, 0, 1, // union
        7, 5, 0x81, 3, 8, 0, 16, // notification, interrupt IN
        9, 4, 1, 0, 2, 0x0a, 0, 0, 0, // interface 1: data
        7, 5, 0x02, 2, 64, 0, 0, // bulk OUT 2
        7, 5, 0x82, 2, 64, 0, 0, // bulk IN 2
    ];

    #[test]
    fn the_data_interface_is_found_in_a_configuration() {
        assert_eq!(find_cdc(&CONFIG), Some((0, 2, 2)));
        // No data interface, a truncated descriptor, a data interface with
        // one endpoint: nothing to open.
        assert_eq!(find_cdc(&CONFIG[..44]), None);
        assert_eq!(find_cdc(&CONFIG[..60]), None);
        assert_eq!(find_cdc(&[9, 2, 9, 0, 0, 1, 0, 0x80, 50]), None);
        assert_eq!(find_cdc(&[0, 0, 0]), None);
        // A lone data interface takes its requests on interface 0.
        assert_eq!(find_cdc(&CONFIG[44..]), Some((0, 2, 2)));
    }

    /// A serial device as a guest's would look from the bus: it answers the
    /// standard requests, takes the two class requests, and has a queue each
    /// way on endpoint 2.
    #[derive(Debug, Default)]
    struct Serial {
        inner: Mutex<SerialState>,
    }

    #[derive(Debug, Default)]
    struct SerialState {
        address: u8,
        configured: bool,
        lines: u16,
        coding: Vec<u8>,
        /// The data stage of the control transfer in flight.
        reply: VecDeque<u8>,
        expect: usize,
        setup: Option<SetupPacket>,
        to_host: VecDeque<u8>,
        from_host: Vec<u8>,
        frames: u32,
        resets: u32,
        pending_address: Option<u8>,
        /// `NAK` this many bulk OUT packets before taking one.
        busy: u32,
    }

    impl UsbDevice for Serial {
        fn speed(&self) -> Speed {
            Speed::Full
        }

        fn address(&self) -> DeviceAddress {
            DeviceAddress(self.inner.lock().address)
        }

        fn bus_reset(&self) {
            let mut s = self.inner.lock();
            s.address = 0;
            s.configured = false;
            s.resets += 1;
        }

        fn start_of_frame(&self, _frame: u16) {
            self.inner.lock().frames += 1;
        }

        fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
            assert_eq!(endpoint, 0);
            let mut s = self.inner.lock();
            s.reply.clear();
            s.expect = 0;
            let device: [u8; 18] = [
                18, 1, 0, 2, 0xef, 2, 1, 64, 0x8a, 0x2e, 0x0a, 0, 0, 1, 0, 0, 0, 1,
            ];
            match (packet.request_type, packet.request) {
                (0x80, 6) => {
                    let all: &[u8] = match packet.value >> 8 {
                        1 => &device,
                        2 => &CONFIG,
                        _ => return Status::Stall,
                    };
                    let n = all.len().min(usize::from(packet.length));
                    s.reply.extend(&all[..n]);
                }
                (0x00, 5) => s.pending_address = Some(packet.value as u8),
                (0x00, 9) => s.configured = packet.value == 1,
                (0x21, 0x20) => s.expect = usize::from(packet.length),
                (0x21, 0x22) => s.lines = packet.value,
                _ => return Status::Stall,
            }
            s.setup = Some(packet);
            Status::Ack
        }

        fn transfer_in(&self, endpoint: u8, buf: &mut [u8]) -> Completion {
            let mut s = self.inner.lock();
            match endpoint {
                0 => {
                    // The data stage, or the status stage of a request that
                    // had none: where a new address takes.
                    if s.reply.is_empty()
                        && let Some(address) = s.pending_address.take()
                    {
                        s.address = address;
                    }
                    let n = s.reply.len().min(buf.len()).min(64);
                    for byte in &mut buf[..n] {
                        *byte = s.reply.pop_front().unwrap();
                    }
                    Completion::ack(n as u64)
                }
                2 if s.configured => {
                    if s.to_host.is_empty() {
                        return Completion::nak();
                    }
                    let n = s.to_host.len().min(buf.len()).min(64);
                    for byte in &mut buf[..n] {
                        *byte = s.to_host.pop_front().unwrap();
                    }
                    Completion::ack(n as u64)
                }
                _ => Completion::stall(),
            }
        }

        fn transfer_out(&self, endpoint: u8, buf: &[u8]) -> Completion {
            let mut s = self.inner.lock();
            match endpoint {
                0 => {
                    if s.expect > 0 {
                        s.coding = buf.to_vec();
                        s.expect = 0;
                    }
                    Completion::ack(buf.len() as u64)
                }
                2 if s.configured => {
                    if s.busy > 0 {
                        s.busy -= 1;
                        return Completion::nak();
                    }
                    s.from_host.extend_from_slice(buf);
                    Completion::ack(buf.len() as u64)
                }
                _ => Completion::stall(),
            }
        }
    }

    /// What [`Device::save`] writes, loaded into `restored`.
    fn round_trip(saved: &CdcHost, restored: &CdcHost) {
        let mut bytes = Vec::new();
        saved.save_to(&mut bytes).unwrap();
        restored.load_from(&mut ChunkReader::new(&bytes)).unwrap();
        Device::after_load(restored);
        let mut again = Vec::new();
        restored.save_to(&mut again).unwrap();
        assert_eq!(again, bytes, "a loaded host saves what it was given");
    }

    struct Bench {
        host: CdcHost,
        bus: Arc<UsbBus>,
        port: Arc<CharPort>,
        device: Arc<Serial>,
    }

    fn bench() -> Bench {
        let bus = Arc::new(UsbBus::new(1));
        let port = Arc::new(CharPort::new());
        let host = CdcHost::with_parts(Arc::clone(&bus), 0, port.clone(), true);
        Bench {
            host,
            bus,
            port,
            device: Arc::new(Serial::default()),
        }
    }

    impl Bench {
        fn plug(&self) {
            self.bus.attach(0, self.device.clone()).unwrap();
        }

        /// Run the host's events up to frame `to`, as a scheduler would.
        fn run_to(&self, to: u64) {
            while let Some(at) = Device::next_event_tick(&self.host)
                && at <= to
            {
                Device::advance_to(&self.host, at);
            }
            Device::advance_to(&self.host, to);
        }

        fn events_to(&self, to: u64) -> u32 {
            let mut events = 0;
            while let Some(at) = Device::next_event_tick(&self.host)
                && at <= to
            {
                Device::advance_to(&self.host, at);
                events += 1;
            }
            events
        }
    }

    #[test]
    fn an_empty_port_is_looked_at_ten_times_a_second_and_asked_nothing() {
        let b = bench();
        assert!(Device::is_lazy(&b.host));
        assert_eq!(b.events_to(1000), 10);
        assert!(!b.bus.enabled(0));
        assert!(!b.host.is_open());
    }

    #[test]
    fn a_disabled_host_is_not_there() {
        let bus = Arc::new(UsbBus::new(1));
        let host = CdcHost::with_parts(Arc::clone(&bus), 0, Arc::new(CharPort::new()), false);
        let device = Arc::new(Serial::default());
        bus.attach(0, device.clone()).unwrap();
        assert!(!Device::is_lazy(&host));
        assert_eq!(Device::next_event_tick(&host), None);
        Device::advance_to(&host, 5000);
        assert_eq!(device.inner.lock().resets, 0);
        assert!(!bus.enabled(0));
    }

    #[test]
    fn a_serial_device_is_enumerated_opened_and_bridged_both_ways() {
        let b = bench();
        b.plug();
        b.run_to(400);
        assert!(b.host.is_open(), "{:?}", b.host);
        {
            let s = b.device.inner.lock();
            assert_eq!(s.resets, 1, "one bus reset");
            assert_eq!(s.address, ADDRESS);
            assert!(s.configured);
            assert_eq!(s.coding, LINE_CODING, "SET_LINE_CODING");
            assert_eq!(s.lines, 3, "DTR and RTS");
            assert!(s.frames > 100, "a frame a millisecond: {}", s.frames);
        }
        assert!(b.bus.enabled(0));

        // Device to host: more than a frame's worth arrives whole, in order.
        let text: Vec<u8> = (0..1500u32).map(|i| b'a' + (i % 26) as u8).collect();
        b.device.inner.lock().to_host.extend(text.iter());
        b.run_to(410);
        assert_eq!(b.port.drain(), text);

        // Host to device, through a device that is busy for a few frames:
        // the packet is kept, not dropped and not repeated.
        b.device.inner.lock().busy = 3;
        assert_eq!(b.port.feed(b"hello\n"), 6);
        b.run_to(412);
        assert_eq!(b.device.inner.lock().from_host, b"");
        b.run_to(420);
        assert_eq!(b.device.inner.lock().from_host, b"hello\n");
        let long = vec![b'x'; 200];
        b.port.feed(&long);
        b.run_to(430);
        assert_eq!(b.device.inner.lock().from_host[6..], long[..]);
    }

    #[test]
    fn unplugging_goes_back_to_waiting_and_a_second_device_is_enumerated() {
        let b = bench();
        b.plug();
        b.run_to(400);
        assert!(b.host.is_open());
        b.bus.detach(0);
        b.run_to(402);
        assert!(!b.host.is_open());
        let before = b.device.inner.lock().frames;
        b.run_to(1000);
        assert_eq!(b.device.inner.lock().frames, before, "no frames to nobody");
        b.plug();
        b.run_to(1500);
        assert!(b.host.is_open());
        assert_eq!(b.device.inner.lock().resets, 2);
    }

    /// A device that is not a serial port is configured and left alone, with
    /// its frames; one that stalls a descriptor is left alone too.
    #[test]
    fn a_device_with_no_serial_port_is_left_idle() {
        #[derive(Debug, Default)]
        struct Mute(Mutex<(u8, u32)>);
        impl UsbDevice for Mute {
            fn speed(&self) -> Speed {
                Speed::Full
            }
            fn address(&self) -> DeviceAddress {
                DeviceAddress(self.0.lock().0)
            }
            fn bus_reset(&self) {
                self.0.lock().0 = 0;
            }
            fn start_of_frame(&self, _frame: u16) {
                self.0.lock().1 += 1;
            }
            fn setup(&self, _endpoint: u8, _packet: SetupPacket) -> Status {
                Status::Stall
            }
            fn transfer_in(&self, _endpoint: u8, _dst: &mut [u8]) -> Completion {
                Completion::stall()
            }
            fn transfer_out(&self, _endpoint: u8, _src: &[u8]) -> Completion {
                Completion::stall()
            }
        }
        let b = bench();
        let mute = Arc::new(Mute::default());
        b.bus.attach(0, mute.clone()).unwrap();
        b.run_to(1000);
        assert!(!b.host.is_open());
        assert_eq!(b.host.state.lock().phase, Phase::Idle);
        assert!(mute.0.lock().1 > 500, "it still hears frames");
    }

    /// A snapshot taken in the middle of enumeration and one taken with the
    /// port open both restore to a host that carries on identically.
    #[test]
    fn snapshots_round_trip_to_identical_state() {
        for stop in [115u64, 400] {
            let saved = bench();
            saved.plug();
            saved.run_to(stop);
            saved.port.feed(b"abc");
            saved.device.inner.lock().busy = 100;
            saved.run_to(stop + 1);

            let restored = bench();
            round_trip(&saved.host, &restored.host);
            // One device lock at a time: the lock-rank check refuses two.
            let was = alloc::format!("{:?}", *saved.host.state.lock());
            assert_eq!(alloc::format!("{:?}", *restored.host.state.lock()), was);
            assert_eq!(
                Device::next_event_tick(&restored.host),
                Device::next_event_tick(&saved.host)
            );
            assert_eq!(
                Device::current_tick(&restored.host),
                Device::current_tick(&saved.host)
            );
            // And it is a working host: given the same device state, it
            // finishes what the first one started.
            if stop == 400 {
                assert!(restored.host.is_open());
                assert_eq!(restored.host.state.lock().pending_out, b"abc");
                assert!(restored.bus.enabled(0), "the port is live again");
            } else {
                assert!(!restored.host.is_open());
                assert!(restored.host.state.lock().phase.framing());
            }
        }
    }

    #[test]
    fn a_corrupt_snapshot_is_refused() {
        let b = bench();
        let bytes = [99u8; 64];
        assert!(b.host.load_from(&mut ChunkReader::new(&bytes)).is_err());
        assert!(b.host.load_from(&mut ChunkReader::new(&[])).is_err());
    }

    #[test]
    fn properties_are_validated() {
        assert!(CdcHost::new(&Props::new().with("bus", "usb")).is_err());
        assert!(CdcHost::new(&Props::new().with("chardev", "c")).is_err());
        let ok = Props::new().with("bus", "usb").with("chardev", "c");
        assert!(CdcHost::new(&ok).is_ok());
        assert!(CdcHost::new(&ok.clone().with("port", 255u64)).is_err());
        assert!(CdcHost::new(&ok.with("speed", "full")).is_err());
    }
}
