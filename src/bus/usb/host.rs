//! The *host* side of a transfer, for anything driving the bus that is not a
//! modelled host controller.
//!
//! # Why this exists, and why it did not before
//!
//! [`UsbBus`] speaks transactions, and until now every caller of
//! [`UsbBus::setup`], [`UsbBus::read`] and [`UsbBus::write`] was a host
//! controller with a schedule of its own: an EHCI walking queue heads, a dwc2
//! draining host channels. *Which* sequence of transactions a control transfer
//! is made of lived in the controller, which is the right place for it, because
//! the controller is what holds the schedule (see the module docs).
//!
//! Then the guest became the device. Something has to *enumerate* it, and that
//! something is not always a controller:
//!
//! * a test harness, which is what proves a device-mode controller works at
//!   all;
//! * a loopback between two controllers, or between two machines;
//! * later, a bridge to a real host through `usbfs`, which issues whole
//!   transfers and never sees a token.
//!
//! None of those has a schedule, and every one of them would otherwise write
//! the same three-stage state machine again. So it is written here, once, on
//! the host side — exactly the argument [`super::Endpoint0`] makes on the
//! device side.
//!
//! # It never waits
//!
//! [`ControlTransfer::step`] issues **at most one transaction** and returns what
//! happened. A `NAK` is [`Progress::Nak`] and nothing else: the caller decides
//! how much guest time to let pass before trying again, because on this side of
//! the seam the device may be a guest that has not run yet.
//!
//! ```text
//!   while !xfer.is_finished() {
//!       machine.run_for(a_while)?;          // let the guest make progress
//!       xfer.step(&bus, address, 64);       // one transaction
//!   }
//! ```
//!
//! That is also what bounds it: a caller's loop is a caller's loop, and the
//! data stage can never exceed the `wLength` the setup packet named.
//!
//! # Snapshots
//!
//! A transfer in flight is **host-side state**: it lives with whatever drives
//! the bus, not in the machine, so `Machine::save` does not see it. A caller
//! that snapshots the machine mid-enumeration writes the transfer down beside
//! it with [`ControlTransfer::save`] and rebuilds it with
//! [`ControlTransfer::load`], which resumes at the transaction it had reached.
//! Restarting from `SETUP` instead would diverge from a straight run, because
//! the device has already seen the earlier stages.
//!
//! ```text
//!   let machine_bytes = machine.save()?;
//!   let mut host_bytes = Vec::new();
//!   xfer.save(&mut host_bytes)?;
//!   // ... later, on a fresh machine ...
//!   machine.load(&machine_bytes)?;
//!   bus.set_enabled(port, was_enabled);     // the far host's bit: see UsbBus
//!   let mut xfer = ControlTransfer::load(&mut SliceSource::new(&host_bytes))?;
//! ```
//!
//! # Sources
//!
//! USB 2.0 §8.5.3 (control transfers and their three stages), §8.5.3.4 (a host
//! ending a data stage early by moving to the status stage), §5.8.3 (a short
//! packet ends a transfer) and §9.3 for the setup packet. No emulator source
//! was consulted (`ROADMAP.md` §1).

use alloc::string::String;
use alloc::vec::Vec;

use super::{Completion, DeviceAddress, Direction, SetupPacket, Status, UsbBus};
use crate::core::error::{Error, Result};
use crate::core::state::{Sink, Source};

/// The version [`ControlTransfer::save`] writes as its first byte.
///
/// A transfer is not a device and has no chunk header to carry a version, so
/// it carries its own: [`ControlTransfer::load`] refuses any other value rather
/// than misreading a layout it does not know.
pub const TRANSFER_STATE_VERSION: u8 = 1;

/// What one call to [`ControlTransfer::step`] achieved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Progress {
    /// A transaction completed and the transfer moved on. Call again.
    Moved,
    /// The device answered `NAK`. Nothing moved and nothing is wrong: let time
    /// pass and call again.
    Nak,
    /// The transfer is over and every stage succeeded.
    Done,
    /// The transfer failed, and this is the handshake that ended it —
    /// [`Status::Stall`] for a request the device refuses, [`Status::NoDevice`]
    /// for an address nothing answers.
    Failed(Status),
}

impl Progress {
    /// Whether this outcome ends the transfer, one way or the other.
    #[must_use]
    pub const fn is_finished(self) -> bool {
        matches!(self, Progress::Done | Progress::Failed(_))
    }
}

/// Which of the three stages a [`ControlTransfer`] is in (USB 2.0 §8.5.3).
///
/// The status stage is split by direction, and `Finished` covers success and
/// failure alike ([`ControlTransfer::failure`] tells them apart).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Stage {
    /// The eight bytes have not gone out yet.
    Setup,
    /// Collecting the device's answer.
    DataIn,
    /// Handing the device the bytes.
    DataOut,
    /// The zero-length `IN` that ends a host-to-device transfer.
    StatusIn,
    /// The zero-length `OUT` that ends a device-to-host transfer.
    StatusOut,
    /// Over.
    Finished,
}

impl Stage {
    /// The byte a snapshot carries for this stage. Fixed forever: a new stage
    /// takes a new number, never an old one.
    const fn code(self) -> u8 {
        match self {
            Stage::Setup => 0,
            Stage::DataIn => 1,
            Stage::DataOut => 2,
            Stage::StatusIn => 3,
            Stage::StatusOut => 4,
            Stage::Finished => 5,
        }
    }

    fn from_code(code: u8) -> Result<Stage> {
        Ok(match code {
            0 => Stage::Setup,
            1 => Stage::DataIn,
            2 => Stage::DataOut,
            3 => Stage::StatusIn,
            4 => Stage::StatusOut,
            5 => Stage::Finished,
            other => {
                return Err(Error::State(alloc::format!(
                    "usb: a control transfer in stage {other}, which does not exist"
                )));
            }
        })
    }
}

/// The byte a snapshot carries for a handshake.
const fn status_code(status: Status) -> u8 {
    match status {
        Status::Ack => 0,
        Status::Nak => 1,
        Status::Stall => 2,
        Status::NoDevice => 3,
        Status::Babble => 4,
        Status::Error => 5,
    }
}

fn status_from_code(code: u8) -> Result<Status> {
    Ok(match code {
        0 => Status::Ack,
        1 => Status::Nak,
        2 => Status::Stall,
        3 => Status::NoDevice,
        4 => Status::Babble,
        5 => Status::Error,
        other => {
            return Err(Error::State(alloc::format!(
                "usb: a control transfer that failed with handshake {other}, which does not exist"
            )));
        }
    })
}

/// One control transfer, driven a transaction at a time.
///
/// Holds no clock, no bus and no device: it is a state machine over the
/// [`UsbBus`] handed to each [`step`](ControlTransfer::step), so the caller
/// keeps the timing and the retries — and, for the same reason, the snapshot:
/// see [`save`](ControlTransfer::save).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlTransfer {
    setup: SetupPacket,
    endpoint: u8,
    stage: Stage,
    /// The device's answer, or the bytes going out.
    data: Vec<u8>,
    /// How much of an outgoing `data` has been accepted.
    sent: usize,
    /// The handshake that ended it, if it ended badly.
    failure: Option<Status>,
}

impl ControlTransfer {
    /// A device-to-host transfer: a `SETUP`, a data stage the device fills, and
    /// a zero-length `OUT` status stage.
    ///
    /// The direction bit of `setup.request_type` is not consulted — the
    /// constructor is the direction — so a `bmRequestType` that disagrees with
    /// it reaches the device unaltered, which is what a controller would do
    /// with one and is a case a device is entitled to stall.
    #[must_use]
    pub fn device_to_host(setup: SetupPacket) -> ControlTransfer {
        ControlTransfer {
            setup,
            endpoint: 0,
            stage: Stage::Setup,
            data: Vec::new(),
            sent: 0,
            failure: None,
        }
    }

    /// A host-to-device transfer carrying `data` — empty for a request with no
    /// data stage, which is most of them (`SET_ADDRESS`, `SET_CONFIGURATION`).
    #[must_use]
    pub fn host_to_device(setup: SetupPacket, data: &[u8]) -> ControlTransfer {
        ControlTransfer {
            setup,
            endpoint: 0,
            stage: Stage::Setup,
            data: data.to_vec(),
            sent: 0,
            failure: None,
        }
    }

    /// Run it on a control endpoint other than zero.
    ///
    /// Legal USB, and nothing in this tree has one — but a token carries an
    /// endpoint number and a transfer composer that hard-coded zero would be
    /// making a decision that is not its to make.
    #[must_use]
    pub fn on_endpoint(mut self, endpoint: u8) -> ControlTransfer {
        self.endpoint = endpoint & 0x0f;
        self
    }

    /// The request being served.
    #[must_use]
    pub fn request(&self) -> SetupPacket {
        self.setup
    }

    /// The bytes the device returned, or the bytes still going out.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Take the bytes the device returned, leaving the transfer empty.
    #[must_use]
    pub fn take_data(&mut self) -> Vec<u8> {
        core::mem::take(&mut self.data)
    }

    /// Whether the transfer is over, successfully or not.
    #[must_use]
    pub fn is_finished(&self) -> bool {
        self.stage == Stage::Finished
    }

    /// The stage the next [`step`](ControlTransfer::step) will run.
    #[must_use]
    pub fn stage(&self) -> Stage {
        self.stage
    }

    /// The control endpoint the transfer runs on (zero unless
    /// [`on_endpoint`](ControlTransfer::on_endpoint) said otherwise).
    #[must_use]
    pub fn endpoint(&self) -> u8 {
        self.endpoint
    }

    /// How many bytes of an outgoing data stage the device has accepted. Always
    /// zero for a device-to-host transfer, whose progress is
    /// [`data`](ControlTransfer::data)'s length instead.
    #[must_use]
    pub fn sent(&self) -> u64 {
        self.sent as u64
    }

    /// Write the transfer down, mid-flight or not, in the `core::state`
    /// encoding.
    ///
    /// The same rules as a device chunk: everything [`load`](ControlTransfer::load)
    /// needs to resume at the very transaction this one had reached, nothing
    /// derived, and a leading [`TRANSFER_STATE_VERSION`] byte because a
    /// transfer has no chunk header of its own. It is the caller's to store
    /// next to the machine's snapshot, since the transfer is not the machine's.
    ///
    /// ```
    /// # use rsemu::bus::usb::{ControlTransfer, host};
    /// # use rsemu::core::state::SliceSource;
    /// let xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    /// let mut bytes = Vec::new();
    /// xfer.save(&mut bytes)?;
    /// let back = ControlTransfer::load(&mut SliceSource::new(&bytes))?;
    /// assert_eq!(back, xfer);
    /// # Ok::<(), rsemu::Error>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Whatever the sink refuses.
    pub fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_u8(TRANSFER_STATE_VERSION)?;
        w.write_all(&self.setup.encode())?;
        w.write_u8(self.endpoint)?;
        w.write_u8(self.stage.code())?;
        w.write_bytes(&self.data)?;
        w.write_u64(self.sent as u64)?;
        match self.failure {
            Some(status) => {
                w.write_bool(true)?;
                w.write_u8(status_code(status))
            }
            None => w.write_bool(false),
        }
    }

    /// Rebuild a transfer [`save`](ControlTransfer::save) wrote.
    ///
    /// Stepping the result issues exactly the transaction the saved one would
    /// have issued next.
    ///
    /// # Errors
    ///
    /// [`Error::State`] for a truncated input, an unknown version, stage or
    /// handshake, an endpoint above fifteen, a `sent` count past the end of the
    /// data, or a failure recorded on a transfer that has not finished — each a
    /// transfer [`step`](ControlTransfer::step) could never have produced.
    pub fn load<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<ControlTransfer> {
        let version = r.read_u8()?;
        if version != TRANSFER_STATE_VERSION {
            return Err(Error::State(alloc::format!(
                "usb: control transfer state version {version}, expected {TRANSFER_STATE_VERSION}"
            )));
        }
        let mut setup = [0u8; 8];
        setup.copy_from_slice(r.take(8)?);
        let setup = SetupPacket::decode(&setup);
        let endpoint = r.read_u8()?;
        let stage = Stage::from_code(r.read_u8()?)?;
        let data = r.read_bytes()?.to_vec();
        let sent = r.read_u64()?;
        let failure = if r.read_bool()? {
            Some(status_from_code(r.read_u8()?)?)
        } else {
            None
        };

        if endpoint > 0x0f {
            return Err(Error::State(alloc::format!(
                "usb: a control transfer on endpoint {endpoint}, past the fifteen a token can name"
            )));
        }
        let sent = usize::try_from(sent)
            .ok()
            .filter(|&sent| sent <= data.len())
            .ok_or_else(|| {
                Error::State(alloc::format!(
                    "usb: a control transfer that sent {sent} bytes of {}",
                    data.len()
                ))
            })?;
        if failure.is_some() && stage != Stage::Finished {
            return Err(Error::State(String::from(
                "usb: a control transfer that failed and is still running",
            )));
        }
        Ok(ControlTransfer {
            setup,
            endpoint,
            stage,
            data,
            sent,
            failure,
        })
    }

    /// The handshake that ended it badly, or `None` while it is running or if
    /// it succeeded.
    #[must_use]
    pub fn failure(&self) -> Option<Status> {
        self.failure
    }

    /// Issue **one** transaction and report what happened.
    ///
    /// `max_packet` is `bMaxPacketSize0` for this device — the host's number,
    /// because it is the host that decides how much to ask for in one go. Zero
    /// is treated as eight, the smallest a control endpoint may be (§5.5.3).
    ///
    /// Calling this after the transfer has finished repeats the outcome rather
    /// than restarting anything.
    pub fn step(&mut self, bus: &UsbBus, address: DeviceAddress, max_packet: u16) -> Progress {
        let mps = usize::from(if max_packet == 0 { 8 } else { max_packet });
        match self.stage {
            Stage::Setup => self.do_setup(bus, address),
            Stage::DataIn => self.do_data_in(bus, address, mps),
            Stage::DataOut => self.do_data_out(bus, address, mps),
            Stage::StatusIn => {
                let completion = bus.read(address, self.endpoint, &mut []);
                self.do_status(completion)
            }
            Stage::StatusOut => {
                let completion = bus.write(address, self.endpoint, &[]);
                self.do_status(completion)
            }
            Stage::Finished => match self.failure {
                Some(status) => Progress::Failed(status),
                None => Progress::Done,
            },
        }
    }

    /// The `SETUP` stage. §9.2.7: a device acknowledges a setup packet
    /// unconditionally, so anything but an `ACK` here is the device being
    /// absent or the bus being wrong — never a refusal of the request, which
    /// arrives as a stall on the *next* stage.
    fn do_setup(&mut self, bus: &UsbBus, address: DeviceAddress) -> Progress {
        match bus.setup(address, self.endpoint, self.setup) {
            Status::Ack => {
                self.stage = if self.setup.length == 0 {
                    // No data stage, so what remains is the status stage — and
                    // with no data to go the other way from, it is an `IN`
                    // (§8.5.3).
                    Stage::StatusIn
                } else if self.setup.direction() == Direction::In {
                    Stage::DataIn
                } else {
                    Stage::DataOut
                };
                Progress::Moved
            }
            Status::Nak => Progress::Nak,
            status => self.fail(status),
        }
    }

    fn do_data_in(&mut self, bus: &UsbBus, address: DeviceAddress, mps: usize) -> Progress {
        let want = usize::from(self.setup.length).saturating_sub(self.data.len());
        if want == 0 {
            self.stage = Stage::StatusOut;
            return Progress::Moved;
        }
        let mut buf = alloc::vec![0u8; mps.min(want)];
        let completion = bus.read(address, self.endpoint, &mut buf);
        match completion.status {
            Status::Ack => {
                let n = (completion.len as usize).min(buf.len());
                self.data.extend_from_slice(&buf[..n]);
                // §5.8.3: a packet shorter than the maximum is how a device
                // says "that is all of it", and the host must notice.
                if n < buf.len() || self.data.len() >= usize::from(self.setup.length) {
                    self.stage = Stage::StatusOut;
                }
                Progress::Moved
            }
            Status::Nak => Progress::Nak,
            status => self.fail(status),
        }
    }

    fn do_data_out(&mut self, bus: &UsbBus, address: DeviceAddress, mps: usize) -> Progress {
        let remaining = self.data.len().saturating_sub(self.sent);
        if remaining == 0 {
            self.stage = Stage::StatusIn;
            return Progress::Moved;
        }
        let n = mps.min(remaining);
        let completion = bus.write(address, self.endpoint, &self.data[self.sent..self.sent + n]);
        match completion.status {
            Status::Ack => {
                self.sent = self.sent.saturating_add((completion.len as usize).min(n));
                if self.sent >= self.data.len() {
                    self.stage = Stage::StatusIn;
                }
                Progress::Moved
            }
            Status::Nak => Progress::Nak,
            status => self.fail(status),
        }
    }

    /// The status stage's outcome, which is the transfer's.
    fn do_status(&mut self, completion: Completion) -> Progress {
        match completion.status {
            Status::Ack => {
                self.stage = Stage::Finished;
                Progress::Done
            }
            Status::Nak => Progress::Nak,
            status => self.fail(status),
        }
    }

    fn fail(&mut self, status: Status) -> Progress {
        self.stage = Stage::Finished;
        self.failure = Some(status);
        Progress::Failed(status)
    }
}

/// The setup packet for `GET_DESCRIPTOR` (USB 2.0 §9.4.3).
///
/// Here rather than in a caller because every host-side caller needs it and
/// getting `wValue`'s halves the wrong way round is the classic mistake: the
/// **type** is the high byte and the **index** the low one.
#[must_use]
pub fn get_descriptor(kind: u8, index: u8, length: u16) -> SetupPacket {
    SetupPacket {
        request_type: Direction::BIT,
        request: super::request::GET_DESCRIPTOR,
        value: (u16::from(kind) << 8) | u16::from(index),
        index: 0,
        length,
    }
}

/// The setup packet for `SET_ADDRESS` (USB 2.0 §9.4.6).
#[must_use]
pub fn set_address(address: DeviceAddress) -> SetupPacket {
    SetupPacket {
        request_type: 0,
        request: super::request::SET_ADDRESS,
        value: u16::from(address.0),
        index: 0,
        length: 0,
    }
}

/// The setup packet for `SET_CONFIGURATION` (USB 2.0 §9.4.7).
#[must_use]
pub fn set_configuration(value: u8) -> SetupPacket {
    SetupPacket {
        request_type: 0,
        request: super::request::SET_CONFIGURATION,
        value: u16::from(value),
        index: 0,
        length: 0,
    }
}
