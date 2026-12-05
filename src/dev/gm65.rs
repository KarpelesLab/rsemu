//! `grow.gm65`: a GROW GM65-class barcode and QR scanner module on a serial
//! line, with the codes it "sees" supplied by the host.
//!
//! The module is a camera, a decoder and a UART in one: it hands its host the
//! decoded text of a code, followed by a terminator, and takes a small
//! command protocol for its settings. Specter DIY and the Specter Shield put
//! one (or the Waveshare module of the same family) on an STM32 USART and
//! scan PSBTs through it. No image is modelled: what the camera sees arrives
//! as already-decoded bytes.
//!
//! # The line
//!
//! The module is one end of a [`bus::uart`](crate::bus::uart) link (`link`,
//! `side` — `"b"` by default), the USART the other: `st.usart`'s `link`
//! property, or any UART model with one. The line has no baud rate, so the
//! module's (9600 by default, `002Ah`/`002Bh`) is stored, and a firmware that
//! switches it and then its own USART goes on being understood.
//!
//! # Commands
//!
//! From the host (GM65 manual §8.1–8.4):
//!
//! ```text
//!   7E 00  type  lens  addr_hi addr_lo  data[n]  crc_hi crc_lo
//! ```
//!
//! | Type | Meaning | Answer |
//! | --- | --- | --- |
//! | `07` | read `data[0]` zone bytes (`0` = 256) from `addr` | `02 00 00 n bytes… crc` |
//! | `08` | write the `lens` data bytes (`0` = 256) from `addr` | `02 00 00 01 00 33 31` |
//! | `09` | save the zones to EEPROM | `02 00 00 01 00 33 31` |
//!
//! The CRC is CRC-CCITT — polynomial `1021h`, initial value `0`, MSB first,
//! sent high byte first — over `type` to the end of `data`; `AB CD` in its
//! place skips the check. A frame whose CRC fails, of an unknown type, or
//! naming a zone past `00FFh` is not answered at all, as on the module.
//! Bytes before a `7E 00` are skipped.
//!
//! # Zones
//!
//! 256 bytes, read and written as above. The ones with behaviour:
//!
//! | Zone | Here |
//! | --- | --- |
//! | `0000` | bits 1:0, the mode: `00` manual (the `trig` pin), `01` command, `10` continuous, `11` sensing; the light, aim, sound and LED bits are stored |
//! | `0002` | bit 0 set in command mode starts a read; it clears when a code is read |
//! | `000D` | bits 1:0, the interface: anything but `00` (serial) sends decoded data to USB, which is not modelled — so nowhere |
//! | `0060` | bit 0 a terminator, of the kind bits 6:5 say (`CR`, `CR LF`, `TAB`, none); bit 3 a prefix and bit 1 a suffix |
//! | `0062` | the prefix length (bits 7:4) and the suffix length (bits 3:0) |
//! | `0063`–`0071`, `0072`–`0080` | the prefix and suffix bytes |
//! | `00D9` | write-only: `50h` factory defaults, `55h` the saved settings back, `56h` save; others (sleep, wake) do nothing here |
//! | `00E0`–`00E5` | the model, hardware and software versions and the software date; `00E2` is the `version` property |
//! | other | storage |
//!
//! The factory values: `0000` = `D6h` (continuous, LED, sound, standard aim
//! and light), `0005` = `0Ah`, `0006` = `32h`, `002A`/`002B` = `39h 01h`
//! (9600 Bd), `002C` = `04h`, `003F` = `01h` (QR on), `0060` = `01h` (a `CR`
//! after each code). The manuals give the meaning of most bits but few whole
//! factory bytes, and disagree on the mode (the GM65 manual §1.2 says
//! continuous, the Waveshare manual manual); these are the model's, chosen to
//! agree with the manual's defaults where it names one. Interface `00`
//! (serial) is the GM65-S's, as a module on a UART is.
//!
//! The zones are kept in EEPROM only on a save (`09`, or `56h` to `00D9`): a
//! power cycle — a cold reset — puts the saved ones back.
//!
//! # Reading a code
//!
//! A code the host shows the camera waits in front of it until a read takes
//! it: at once in continuous and sensing mode, on a `0002` trigger in command
//! mode (after the trigger's own answer), while `trig` is held low in manual
//! mode. Each read takes one code and sends
//! `[prefix] code [suffix] [terminator]`. Codes shown faster than they are
//! read queue, so a host can show the frames of an animated QR one after
//! another and lose none; a person would have to hold each one up.
//!
//! # Host input and determinism
//!
//! What the camera sees is outside input, so it crosses into the machine
//! through the record/replay seam (`ROADMAP.md` §4.5): the module's state
//! lives in a **named host object**, [`Scanner`], opened from `new(props)` by
//! the `codes` property (default `"scanner"`). [`codes::channel`] is the
//! channel a recorder registers and [`codes::sink`] applies a payload: one
//! payload is one code shown, its decoded bytes verbatim.
//!
//! # Not modelled
//!
//! The camera and the symbologies (every code is QR to this model), the read
//! interval and single-read timeout (`0005`, `0006`: a session waits as long
//! as it must), the same-code delay, the 400 ms command timeout, Code ID and
//! the protocol output format (`0060` bits 7 and 2), USB, and the lights and
//! beeper (stored).
//!
//! # Sources
//!
//! Hangzhou Grow Technology, *GM65 Barcode Reader Module User Manual* V1.3
//! (2016): §1.2 (defaults), §2.1 and §8.5 (the serial settings and the baud
//! zone), §3 (the modes and the command trigger, §3.4), §6 (the output
//! order, prefix, suffix and terminator), §8.1–8.4 (the frames, the CRC and
//! its reference routine) and the zone table of §8.5; Waveshare *Barcode
//! Scanner Module Setting Manual* V2.1 (`AB CD`, the `CR` default, the
//! version and `00D9` zones). The zones Specter DIY's `src/hosts/qr.py`
//! (MIT) sets were read to choose which to test, and nothing was copied. No
//! driver of any other licence and no emulator source was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::uart::{LinkEnd, Side, links};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink};
use crate::host::chardev::CharDevice;
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "grow.gm65";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The trigger input, active low.
pub const TRIG_PIN: &str = "trig";

/// The host code port a module opens when the machine file names none.
pub const DEFAULT_CODES_PORT: &str = "scanner";

/// What a write, a save or a trigger is answered with (§8.3).
pub const SUCCESS: [u8; 7] = [0x02, 0x00, 0x00, 0x01, 0x00, 0x33, 0x31];

/// The longest frame: a 256-byte write.
const MAX_FRAME: usize = 6 + 256 + 2;

/// The most codes waiting in front of the camera; one more drops the oldest.
pub const MAX_QUEUED: usize = 64;

/// Zone addresses.
pub mod zone {
    /// Mode, lights, sound.
    pub const SETTINGS: u8 = 0x00;
    /// The command trigger.
    pub const SCAN: u8 = 0x02;
    /// The read interval, in tenths of a second.
    pub const INTERVAL: u8 = 0x05;
    /// The single-read time.
    pub const READ_TIME: u8 = 0x06;
    /// The output interface and encoding.
    pub const INTERFACE: u8 = 0x0d;
    /// The baud-rate divisor, low byte; the high byte follows.
    pub const BAUD: u8 = 0x2a;
    /// The barcode enables.
    pub const BARCODES: u8 = 0x2c;
    /// QR enable.
    pub const QR: u8 = 0x3f;
    /// The output format.
    pub const OUTPUT: u8 = 0x60;
    /// The prefix and suffix lengths.
    pub const AFFIX_LEN: u8 = 0x62;
    /// The first prefix byte.
    pub const PREFIX: u8 = 0x63;
    /// The first suffix byte.
    pub const SUFFIX: u8 = 0x72;
    /// Defaults, save, sleep.
    pub const CONTROL: u8 = 0xd9;
    /// The software version.
    pub const VERSION: u8 = 0xe2;
}

/// The modes in zone `0000` bits 1:0.
const MODE_MANUAL: u8 = 0b00;
const MODE_COMMAND: u8 = 0b01;

/// The factory zones (see the module docs).
fn factory(version: u8) -> [u8; 256] {
    let mut z = [0u8; 256];
    for (at, v) in [
        (zone::SETTINGS, 0xd6),
        (zone::INTERVAL, 0x0a),
        (zone::READ_TIME, 0x32),
        (zone::BAUD, 0x39),
        (zone::BAUD + 1, 0x01),
        (zone::BARCODES, 0x04),
        (zone::QR, 0x01),
        (zone::OUTPUT, 0x01),
        (0xe0, 0x65),
        (0xe1, 0x01),
        (zone::VERSION, version),
        (0xe3, 16),
        (0xe4, 9),
        (0xe5, 1),
    ] {
        z[usize::from(at)] = v;
    }
    z
}

/// CRC-CCITT as the manual's reference routine computes it: polynomial
/// `1021h`, initial value 0, MSB first, no final XOR.
#[must_use]
pub fn crc(bytes: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in bytes {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// A command frame with its CRC, ready to send: for a test or a host tool.
#[must_use]
pub fn command(kind: u8, addr: u16, data: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(4 + data.len());
    body.push(kind);
    body.push(data.len() as u8);
    body.extend_from_slice(&addr.to_be_bytes());
    body.extend_from_slice(data);
    let mut out = Vec::with_capacity(body.len() + 4);
    out.extend_from_slice(&[0x7e, 0x00]);
    out.extend_from_slice(&body);
    out.extend_from_slice(&crc(&body).to_be_bytes());
    out
}

/// An answer frame.
fn answer(data: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(2 + data.len());
    body.push(0x00);
    body.push(data.len() as u8);
    body.extend_from_slice(data);
    let mut out = Vec::with_capacity(body.len() + 4);
    out.extend_from_slice(&[0x02, 0x00]);
    out.extend_from_slice(&body);
    out.extend_from_slice(&crc(&body).to_be_bytes());
    out
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    zones: [u8; 256],
    /// What the EEPROM holds.
    saved: [u8; 256],
    /// Bytes from the host not yet a whole frame.
    rx: Vec<u8>,
    /// Bytes for the host the line has not taken yet.
    tx: VecDeque<u8>,
    /// Codes in front of the camera, oldest first.
    shown: VecDeque<Vec<u8>>,
    /// `trig` is held low.
    trigger: bool,
    /// A manual-mode press has read its code and waits for a release.
    spent: bool,
    /// How many codes have been read.
    reads: u64,
}

impl State {
    fn new(version: u8) -> State {
        let zones = factory(version);
        State {
            zones,
            saved: zones,
            rx: Vec::new(),
            tx: VecDeque::new(),
            shown: VecDeque::new(),
            trigger: false,
            spent: false,
            reads: 0,
        }
    }

    fn mode(&self) -> u8 {
        self.zones[usize::from(zone::SETTINGS)] & 0b11
    }

    /// Answer every whole frame in `rx`.
    fn commands(&mut self, version: u8) {
        loop {
            // Skip to a header.
            let start = self.rx.windows(2).position(|w| w == [0x7e, 0x00]);
            match start {
                Some(at) => {
                    self.rx.drain(..at);
                }
                None => {
                    // Keep a trailing 7E that may begin the next header.
                    let keep = usize::from(self.rx.last() == Some(&0x7e));
                    let drop = self.rx.len() - keep;
                    self.rx.drain(..drop);
                    return;
                }
            }
            if self.rx.len() < 4 {
                return;
            }
            let lens = usize::from(self.rx[3]);
            let n = if lens == 0 { 256 } else { lens };
            let total = 6 + n + 2;
            if self.rx.len() < total {
                return;
            }
            let frame: Vec<u8> = self.rx.drain(..total).collect();
            let body = &frame[2..total - 2];
            let sent = [frame[total - 2], frame[total - 1]];
            if sent != [0xab, 0xcd] && sent != crc(body).to_be_bytes() {
                continue;
            }
            let kind = body[0];
            let addr = u16::from_be_bytes([body[2], body[3]]);
            let data = &body[4..];
            let Ok(addr) = u8::try_from(addr) else {
                continue;
            };
            match kind {
                0x07 => {
                    let count = if data[0] == 0 {
                        256
                    } else {
                        usize::from(data[0])
                    };
                    let bytes: Vec<u8> = (0..count)
                        .map(|i| {
                            let at = usize::from(addr) + i;
                            if at < 256 && at != usize::from(zone::CONTROL) {
                                self.zones[at]
                            } else {
                                0
                            }
                        })
                        .collect();
                    self.tx.extend(answer(&bytes));
                }
                0x08 => {
                    let data = data.to_vec();
                    self.tx.extend(SUCCESS);
                    for (i, &b) in data.iter().enumerate() {
                        let at = usize::from(addr) + i;
                        if at < 256 {
                            self.write_zone(at as u8, b, version);
                        }
                    }
                }
                0x09 => {
                    self.saved = self.zones;
                    self.tx.extend(SUCCESS);
                }
                _ => {}
            }
        }
    }

    fn write_zone(&mut self, at: u8, value: u8, version: u8) {
        match at {
            zone::CONTROL => match value {
                0x50 => self.zones = factory(version),
                0x55 => self.zones = self.saved,
                0x56 => self.saved = self.zones,
                _ => {}
            },
            // The identity is the module's.
            0xe0..=0xe5 => {}
            _ => self.zones[usize::from(at)] = value,
        }
    }

    /// Whether a read is open now.
    fn reading(&self) -> bool {
        match self.mode() {
            MODE_MANUAL => self.trigger && !self.spent,
            MODE_COMMAND => self.zones[usize::from(zone::SCAN)] & 1 != 0,
            _ => true,
        }
    }

    /// Read every code an open read may take.
    fn scan(&mut self) {
        while self.reading() {
            let Some(code) = self.shown.pop_front() else {
                return;
            };
            self.reads = self.reads.wrapping_add(1);
            match self.mode() {
                MODE_MANUAL => self.spent = true,
                MODE_COMMAND => self.zones[usize::from(zone::SCAN)] &= !1,
                _ => {}
            }
            // Decoded data goes to the serial line only on the serial
            // interface.
            if self.zones[usize::from(zone::INTERFACE)] & 0b11 != 0 {
                continue;
            }
            let out = self.zones[usize::from(zone::OUTPUT)];
            let lens = self.zones[usize::from(zone::AFFIX_LEN)];
            let affix = |first: u8, len: u8| {
                let len = usize::from(len.min(15));
                let at = usize::from(first);
                self.zones[at..at + len].to_vec()
            };
            if out & (1 << 3) != 0 {
                self.tx.extend(affix(zone::PREFIX, lens >> 4));
            }
            self.tx.extend(code);
            if out & (1 << 1) != 0 {
                self.tx.extend(affix(zone::SUFFIX, lens & 0x0f));
            }
            if out & 1 != 0 {
                match (out >> 5) & 0b11 {
                    0b00 => self.tx.push_back(b'\r'),
                    0b01 => self.tx.extend(*b"\r\n"),
                    0b10 => self.tx.push_back(b'\t'),
                    _ => {}
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// the scanner: host object and module in one
// ---------------------------------------------------------------------------

/// The module's state, and the host's end of its camera.
///
/// A named host object (see [`codes`]), so the host and the device meet at it
/// by name before either exists.
pub struct Scanner {
    version: Mutex<u8>,
    state: Mutex<State>,
}

impl fmt::Debug for Scanner {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scanner").finish_non_exhaustive()
    }
}

impl Default for Scanner {
    fn default() -> Scanner {
        Scanner::new()
    }
}

impl Scanner {
    /// A module at its factory settings, nothing in view.
    #[must_use]
    pub fn new() -> Scanner {
        Scanner {
            version: Mutex::with_rank(LockRank::LEAF, DEFAULT_VERSION),
            state: Mutex::with_rank(LockRank::DEVICE, State::new(DEFAULT_VERSION)),
        }
    }

    fn version(&self) -> u8 {
        *self.version.lock()
    }

    /// Show the camera a code whose decoded content is `code`.
    ///
    /// The device end of the record/replay channel — see the [module
    /// docs](self). The code waits until a read takes it; more than
    /// [`MAX_QUEUED`] waiting drops the oldest. An empty code shows nothing.
    pub fn show(&self, code: &[u8]) {
        if code.is_empty() {
            return;
        }
        let mut s = self.state.lock();
        if s.shown.len() >= MAX_QUEUED {
            s.shown.pop_front();
        }
        s.shown.push_back(code.to_vec());
    }

    /// How many codes are waiting in front of the camera.
    #[must_use]
    pub fn waiting(&self) -> usize {
        self.state.lock().shown.len()
    }

    /// How many codes have been read.
    #[must_use]
    pub fn reads(&self) -> u64 {
        self.state.lock().reads
    }

    /// One zone byte, without side effects.
    #[must_use]
    pub fn zone(&self, at: u8) -> u8 {
        self.state.lock().zones[usize::from(at)]
    }
}

/// The software version `00E2` reads by default: V1.10 in the manual's
/// encoding (`64h` V1.00, `6Eh` V1.10).
pub const DEFAULT_VERSION: u8 = 0x6e;

// ---------------------------------------------------------------------------
// the record/replay seam
// ---------------------------------------------------------------------------

/// The build's named code ports.
///
/// The same shape as `ft6x06::touch`: a *name* travels from the machine file
/// into the device constructor, and the host and the device resolve it
/// against the build's own [`HostObjects`](crate::core::hosts::HostObjects).
pub mod codes {
    use super::Scanner;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a code port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("barcode", make_sink);

    /// The code port `name` refers to in `hosts`, creating it on first
    /// mention. The host side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object already holds
    /// that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Scanner>> {
        hosts.open(KIND, name, Scanner::new)
    }

    /// The code port `name` refers to in the build these properties belong
    /// to. The device side; a `Props` that belongs to no build gets a private
    /// one.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Scanner>> {
        props.host(KIND, name, Scanner::new)
    }

    /// The code port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Scanner>>> {
        hosts.get(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// The record/replay channel the code port called `name` is shown codes
    /// through: `barcode:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `scanner`: the
    /// payload is one code's decoded bytes, verbatim.
    ///
    /// No rewind hook: a code shown and not yet read is in the module's
    /// state, which the snapshot a rewind restores holds.
    #[must_use]
    pub fn sink(scanner: &Arc<Scanner>) -> Arc<dyn InputSink> {
        let scanner = Arc::clone(scanner);
        Arc::new(FnSink::new("barcode", move |payload: &[u8]| {
            scanner.show(payload);
        }))
    }

    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Scanner>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The `trig` pin as a net sees it.
struct TrigPin {
    scanner: Arc<Scanner>,
}

impl fmt::Debug for TrigPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("TrigPin")
    }
}

impl WireSink for TrigPin {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let mut s = self.scanner.state.lock();
        s.trigger = level.is_low();
        if !s.trigger {
            s.spent = false;
        }
    }
}

/// A GM65 scanner module.
pub struct Gm65 {
    scanner: Arc<Scanner>,
    line: Arc<dyn CharDevice>,
    link: Option<Arc<LinkEnd>>,
    trig: Arc<TrigPin>,
}

impl fmt::Debug for Gm65 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gm65")
            .field("scanner", &self.scanner)
            .finish_non_exhaustive()
    }
}

impl Gm65 {
    /// Validate `props` and build the module.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the code port is already something else.
    pub fn new(props: &Props) -> Result<Gm65> {
        let mut r = props.reader();
        let link = r.require_str("link")?.to_string();
        let side = r.or_enum("side", "b", &["a", "b"])?;
        let version = r.or_range("version", u64::from(DEFAULT_VERSION), 0..=0xff)? as u8;
        let port = r.or_str("codes", DEFAULT_CODES_PORT)?.to_string();
        r.finish()?;
        let side = Side::parse(side).unwrap_or(Side::B);
        let end = links::attach(props, &link)?.end(side);
        let scanner = codes::attach(props, &port)?;
        *scanner.version.lock() = version;
        *scanner.state.lock() = State::new(version);
        let mut gm65 = Gm65::with_line(scanner, Arc::clone(&end) as Arc<dyn CharDevice>);
        gm65.link = Some(end);
        Ok(gm65)
    }

    /// One on a line the caller already has.
    #[must_use]
    pub fn with_line(scanner: Arc<Scanner>, line: Arc<dyn CharDevice>) -> Gm65 {
        Gm65 {
            trig: Arc::new(TrigPin {
                scanner: Arc::clone(&scanner),
            }),
            scanner,
            line,
            link: None,
        }
    }

    /// The module this device is: the host end of the camera.
    #[must_use]
    pub fn scanner(&self) -> &Arc<Scanner> {
        &self.scanner
    }

    /// Take what the host sent, answer it, read what a read may, and send
    /// what the line will take.
    pub fn pump(&self) {
        let version = self.scanner.version();
        let mut buf = [0u8; 256];
        let out: Vec<u8> = {
            let mut s = self.scanner.state.lock();
            loop {
                let room = MAX_FRAME.saturating_mul(4).saturating_sub(s.rx.len());
                if room == 0 {
                    // A host sending noise faster than frames: drop the oldest
                    // rather than grow without bound.
                    s.rx.drain(..MAX_FRAME);
                    continue;
                }
                let take = room.min(buf.len());
                let n = self.line.read(&mut buf[..take]);
                if n == 0 {
                    break;
                }
                s.rx.extend_from_slice(&buf[..n]);
                s.commands(version);
            }
            s.scan();
            s.tx.iter().copied().collect()
        };
        if out.is_empty() {
            return;
        }
        // Outside the lock: the far end may be a responder.
        let sent = self.line.write(&out);
        let mut s = self.scanner.state.lock();
        let sent = sent.min(s.tx.len());
        s.tx.drain(..sent);
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a GROW GM65-class serial barcode/QR scanner module: its zone-bit command protocol, \
              with decoded codes from a host port",
    properties: &[
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: true,
            summary: "the serial link to the host's UART, by name",
        },
        PropertySpec {
            name: "side",
            kind: ValueKind::Str,
            required: false,
            summary: "which end of the link this is (default \"b\")",
        },
        PropertySpec {
            name: "version",
            kind: ValueKind::Uint,
            required: false,
            summary: "the software version zone 00E2 reads (default 0x6E, V1.10)",
        },
        PropertySpec {
            name: "codes",
            kind: ValueKind::Str,
            required: false,
            summary: "the host code port scans arrive through (default \"scanner\")",
        },
    ],
    construct: |props| Ok(Box::new(Gm65::new(props)?)),
};

impl Device for Gm65 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The module is on the board's supply: only a cold reset is a power
        // cycle, which puts the EEPROM's settings back. Codes in view stay.
        if kind != ResetKind::Cold {
            return;
        }
        let mut s = self.scanner.state.lock();
        s.zones = s.saved;
        s.rx.clear();
        s.tx.clear();
        s.spent = false;
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        (port == TRIG_PIN).then(|| SinkPin {
            sink: Arc::clone(&self.trig) as Arc<dyn WireSink>,
            line: 0,
        })
    }

    fn is_runnable(&self) -> bool {
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.pump();
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        {
            let s = self.scanner.state.lock();
            w.write_bytes(&s.zones)?;
            w.write_bytes(&s.saved)?;
            w.write_bytes(&s.rx)?;
            let tx: Vec<u8> = s.tx.iter().copied().collect();
            w.write_bytes(&tx)?;
            w.write_u32(s.shown.len() as u32)?;
            for code in &s.shown {
                w.write_bytes(code)?;
            }
            w.write_bool(s.trigger)?;
            w.write_bool(s.spent)?;
            w.write_u64(s.reads)?;
        }
        // What the host's UART has sent and the module has not read: on the
        // board's wire, and in no other chunk.
        crate::bus::uart::save_in_flight(self.link.as_deref(), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("a GM65 snapshot with {what}"));
        let mut s = State::new(self.scanner.version());
        for z in [&mut s.zones, &mut s.saved] {
            let bytes = r.read_bytes()?;
            if bytes.len() != 256 {
                return Err(bad("a different zone map"));
            }
            z.copy_from_slice(bytes);
        }
        s.rx = r.read_bytes()?.to_vec();
        if s.rx.len() > MAX_FRAME * 4 {
            return Err(bad("more pending input than the module holds"));
        }
        s.tx = r.read_bytes()?.iter().copied().collect();
        let shown = r.read_u32()? as usize;
        if shown > MAX_QUEUED {
            return Err(bad("more codes in view than the module queues"));
        }
        for _ in 0..shown {
            s.shown.push_back(r.read_bytes()?.to_vec());
        }
        s.trigger = r.read_bool()?;
        s.spent = r.read_bool()?;
        s.reads = r.read_u64()?;
        crate::bus::uart::load_in_flight(self.link.as_deref(), r)?;
        *self.scanner.state.lock() = s;
        Ok(())
    }
}

impl Instance for Gm65 {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gm65::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("link", ValueKind::Str).required())
        .prop(PropSchema::new("side", ValueKind::Str).values(&["a", "b"]))
        .prop(PropSchema::new("version", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("codes", ValueKind::Str))
        .port(TRIG_PIN, PortDir::In)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::uart::UartLink;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    /// A module on end `b`, and the host's end `a`.
    fn linked() -> (Gm65, Arc<LinkEnd>, Arc<UartLink>) {
        let link = Arc::new(UartLink::new());
        let mut m = Gm65::with_line(
            Arc::new(Scanner::new()),
            link.end(Side::B) as Arc<dyn CharDevice>,
        );
        m.link = Some(link.end(Side::B));
        (m, link.end(Side::A), link)
    }

    fn talk(m: &Gm65, host: &LinkEnd, bytes: &[u8]) -> Vec<u8> {
        assert_eq!(host.write(bytes), bytes.len());
        m.pump();
        let mut out = alloc::vec![0u8; LINK_READ];
        let n = host.read(&mut out);
        out.truncate(n);
        out
    }

    const LINK_READ: usize = 4096;

    #[test]
    fn the_crc_matches_the_manuals_frames() {
        assert_eq!(crc(&[0x00, 0x01, 0x00]), 0x3331);
        // §8: the read of 000Ah, and the save.
        assert_eq!(
            command(0x07, 0x000a, &[0x01]),
            [0x7e, 0x00, 0x07, 0x01, 0x00, 0x0a, 0x01, 0xee, 0x8a]
        );
        assert_eq!(
            command(0x09, 0x0000, &[0x00]),
            [0x7e, 0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0xde, 0xc8]
        );
        assert_eq!(
            command(0x08, 0x002a, &[0x39, 0x01]),
            [0x7e, 0x00, 0x08, 0x02, 0x00, 0x2a, 0x39, 0x01, 0xa7, 0xea]
        );
    }

    #[test]
    fn zones_read_and_write_and_a_bad_crc_is_not_answered() {
        let (m, host, _link) = linked();
        // Specter's probe: read 000Dh with AB CD in place of the CRC.
        let got = talk(
            &m,
            &host,
            &[0x7e, 0, 0x07, 0x01, 0x00, 0x0d, 0x01, 0xab, 0xcd],
        );
        assert_eq!(got, answer(&[0x00]));
        assert_eq!(&got[..4], [0x02, 0x00, 0x00, 0x01]);
        // Settings: command mode, read back.
        assert_eq!(talk(&m, &host, &command(0x08, 0, &[0xd1])), SUCCESS);
        assert_eq!(talk(&m, &host, &command(0x07, 0, &[1])), answer(&[0xd1]));
        // Two bytes at once: the baud divisor, 9600 then 115200.
        assert_eq!(
            talk(&m, &host, &command(0x07, 0x2a, &[2])),
            answer(&[0x39, 0x01])
        );
        assert_eq!(
            talk(
                &m,
                &host,
                &[0x7e, 0, 0x08, 0x02, 0x00, 0x2a, 0x1a, 0x00, 0xab, 0xcd]
            ),
            SUCCESS
        );
        assert_eq!(m.scanner.zone(zone::BAUD), 0x1a);
        // A wrong CRC, and garbage before a frame.
        let mut bad = command(0x08, 0, &[0x00]);
        bad[8] ^= 1;
        assert!(talk(&m, &host, &bad).is_empty());
        assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd1);
        let mut noisy = alloc::vec![0x13, 0x7e, 0x7e];
        noisy.extend(command(0x07, zone::VERSION.into(), &[1]));
        assert_eq!(talk(&m, &host, &noisy), answer(&[DEFAULT_VERSION]));
        // A frame split across two pumps.
        let frame = command(0x07, 0x3f, &[1]);
        assert!(talk(&m, &host, &frame[..5]).is_empty());
        assert_eq!(talk(&m, &host, &frame[5..]), answer(&[0x01]));
    }

    #[test]
    fn continuous_mode_sends_each_code_with_a_cr() {
        let (m, host, _link) = linked();
        let sink = codes::sink(&m.scanner);
        sink.deliver(b"UR:CRYPTO-PSBT/1-2/LPADAO");
        sink.deliver(b"UR:CRYPTO-PSBT/2-2/LPAOAO");
        assert_eq!(
            talk(&m, &host, &[]),
            b"UR:CRYPTO-PSBT/1-2/LPADAO\rUR:CRYPTO-PSBT/2-2/LPAOAO\r"
        );
        assert_eq!(m.scanner.reads(), 2);
        // CR LF, a prefix and a suffix.
        talk(&m, &host, &command(0x08, 0x60, &[0x2b]));
        talk(
            &m,
            &host,
            &command(
                0x08,
                0x62,
                &[0x11, b'<', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, b'>'],
            ),
        );
        m.scanner.show(b"x");
        assert_eq!(talk(&m, &host, &[]), b"<x>\r\n");
    }

    #[test]
    fn command_mode_reads_one_code_per_trigger_after_the_ack() {
        let (m, host, _link) = linked();
        assert_eq!(talk(&m, &host, &command(0x08, 0, &[0xd1])), SUCCESS);
        m.scanner.show(b"first");
        m.scanner.show(b"second");
        assert!(talk(&m, &host, &[]).is_empty(), "no trigger, no read");
        let trigger = [0x7e, 0, 0x08, 0x01, 0x00, 0x02, 0x01, 0xab, 0xcd];
        let mut want = SUCCESS.to_vec();
        want.extend(b"first\r");
        assert_eq!(talk(&m, &host, &trigger), want);
        assert_eq!(m.scanner.zone(zone::SCAN), 0, "the read is over");
        assert_eq!(m.scanner.waiting(), 1);
        // A trigger with nothing in view waits for a code.
        let mut want = SUCCESS.to_vec();
        want.extend(b"second\r");
        assert_eq!(talk(&m, &host, &trigger), want);
        assert_eq!(talk(&m, &host, &trigger), SUCCESS);
        m.scanner.show(b"third");
        assert_eq!(talk(&m, &host, &[]), b"third\r");
    }

    #[test]
    fn manual_mode_reads_while_trig_is_held_low_once_per_press() {
        let (m, host, _link) = linked();
        talk(&m, &host, &command(0x08, 0, &[0xd4]));
        let pin = m.sink(TRIG_PIN, &[]).expect("trig");
        m.scanner.show(b"a");
        m.scanner.show(b"b");
        assert!(talk(&m, &host, &[]).is_empty());
        pin.sink.set_level(WireId::NONE, 0, Level::Low);
        assert_eq!(talk(&m, &host, &[]), b"a\r");
        assert!(talk(&m, &host, &[]).is_empty(), "one per press");
        pin.sink.set_level(WireId::NONE, 0, Level::High);
        pin.sink.set_level(WireId::NONE, 0, Level::Low);
        assert_eq!(talk(&m, &host, &[]), b"b\r");
    }

    #[test]
    fn settings_survive_a_power_cycle_only_once_saved() {
        let (m, host, _link) = linked();
        talk(&m, &host, &command(0x08, 0, &[0xd1]));
        m.reset(ResetKind::Cold);
        assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd6);
        talk(&m, &host, &command(0x08, 0, &[0xd1]));
        assert_eq!(talk(&m, &host, &command(0x09, 0, &[0])), SUCCESS);
        m.reset(ResetKind::Cold);
        assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd1);
        // Factory defaults through 00D9h.
        talk(&m, &host, &command(0x08, 0xd9, &[0x50]));
        assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd6);
        // USB keyboard: the code goes nowhere on the serial line.
        talk(&m, &host, &command(0x08, 0x0d, &[0x01]));
        m.scanner.show(b"lost");
        assert!(talk(&m, &host, &[]).is_empty());
        assert_eq!(m.scanner.reads(), 1);
    }

    fn save(m: &Gm65) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("qr", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("qr", CLASS.name, CLASS.version).unwrap();
            m.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    /// FNV-1a, so the round trip is stated as one number.
    fn hash(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    #[test]
    fn a_snapshot_round_trips_with_codes_and_bytes_in_flight() {
        let (m, host, _link) = linked();
        talk(&m, &host, &command(0x08, 0, &[0xd1]));
        m.scanner.show(b"waiting");
        let half = command(0x07, 0, &[1]);
        talk(&m, &host, &half[..3]);
        host.write(&half[3..]);
        let bytes = save(&m);

        let (back, host2, _link2) = linked();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("qr", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.scanner.state.lock().clone();
        assert_eq!(restored, *m.scanner.state.lock());
        assert_eq!(hash(&save(&back)), hash(&bytes));
        // The rest of the frame was on the wire, and comes with it.
        assert_eq!(talk(&back, &host2, &[]), answer(&[0xd1]));
        assert_eq!(back.scanner.waiting(), 1);
    }

    #[cfg(feature = "dev-stm32")]
    #[test]
    fn a_psbt_qr_scanned_through_an_stm32_usart() {
        use crate::core::clock::GlobalTime;
        use crate::core::space::{AddressSpace, MemAttrs};
        use crate::core::value::Width;
        use crate::dev::stm32::usart::{Usart, Variant};

        // USART on end a, the scanner on end b, as `link = "qr"` wires them.
        let hosts = crate::core::hosts::HostObjects::new();
        let link = links::open(&hosts, "qr").unwrap();
        let usart = Usart::on_link(link.end(Side::A), "link:qr".to_string(), Variant::F4, false);
        let scanner = codes::open(&hosts, "scanner").unwrap();
        let mut gm65 = Gm65::with_line(Arc::clone(&scanner), link.end(Side::B));
        gm65.link = Some(link.end(Side::B));
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(Device::region(&usart, "").unwrap(), 0)
            .unwrap();
        let (sr, dr, cr1) = (0x00, 0x04, 0x0c);
        let rd = |a: u64| {
            space
                .read(a, Width::U32, MemAttrs::DEFAULT)
                .ok()
                .unwrap_or(0)
        };
        let wr = |a: u64, v: u64| {
            let _ = space.write(a, Width::U32, v, MemAttrs::DEFAULT);
        };
        let tick = || {
            Device::run(
                &usart,
                Budget {
                    until: GlobalTime::ZERO,
                    ticks: 1,
                },
            );
            gm65.run(Budget {
                until: GlobalTime::ZERO,
                ticks: 1,
            });
        };
        wr(cr1, (1 << 13) | (1 << 3) | (1 << 2));
        let send = |bytes: &[u8]| {
            for &b in bytes {
                while rd(sr) & (1 << 7) == 0 {
                    tick();
                }
                wr(dr, u64::from(b));
                tick();
            }
        };
        let receive = |until: u8| {
            let mut got = Vec::new();
            for _ in 0..10_000 {
                tick();
                if rd(sr) & (1 << 5) != 0 {
                    let b = rd(dr) as u8;
                    got.push(b);
                    if b == until {
                        break;
                    }
                }
            }
            got
        };

        // Command mode, as Specter sets it, then a trigger.
        send(&command(0x08, 0, &[0xd1]));
        assert_eq!(receive(0x31), SUCCESS);
        // The host shows a PSBT QR through the record/replay sink.
        let psbt = b"cHNidP8BAHECAAAAAfIG2Rk2ddp3+N1D1k5VSQBVeGr7WfzJ5D28Z+1MrJyJAAAAAAD9////";
        codes::sink(&scanner).deliver(psbt);
        send(&[0x7e, 0, 0x08, 0x01, 0x00, 0x02, 0x01, 0xab, 0xcd]);
        let mut want = SUCCESS.to_vec();
        want.extend_from_slice(psbt);
        want.push(b'\r');
        assert_eq!(receive(b'\r'), want);
        assert_eq!(scanner.reads(), 1);
    }
}
