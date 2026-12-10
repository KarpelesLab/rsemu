//! The Infineon OPTIGA™ Trust M (SLS32AIA) secure element, on I²C.
//!
//! The part Trezor's Safe 3, Safe 5 and Safe 7 pair their MCU with, and a
//! common "secure element" on boards that are not Microchip's: ECC key
//! generation, ECDSA and ECDH on NIST P-256, SHA-256, a TRNG, monotonic
//! counters, a data and key store guarded by access conditions and life cycle
//! states, and the **Shielded Connection** — an AES-CCM channel between the
//! host and the part, keyed from a secret they share.
//!
//! # Source
//!
//! * Infineon's **OPTIGA™ Trust M Solution Reference Manual** v3.70 (the
//!   "SRM"): the command set, the APDU format, the data objects with their
//!   access conditions and life cycle, the error codes and the protocol stack
//!   variation (Table 13). Cited as "SRM" with table or section.
//! * Infineon's **IFX I2C Protocol Specification** rev 2.03: the register
//!   file (§2.1, Tables 2-1 – 2-4), the data link layer with its frame
//!   numbering, ACK/NAK and CRC (§3), the network and transport layers (§4,
//!   §5), and the presentation layer and its handshake (§6). Cited by section.
//! * Infineon's **OPTIGA™ Trust M Datasheet** (SLS32AIA) rev 3.70: the pin
//!   list (Table 6: RST is pin 9, active low, with a weak internal pull-up)
//!   and the startup of the I²C interface after power-on and after a reset
//!   pulse (§5.1.4, Tables 13 and 14: `tSTARTUP` at least 15 ms). Cited as
//!   "datasheet".
//! * Infineon's object dump of a V3 part (`trust_m3_json.txt`, in the MIT
//!   `Infineon/optiga-trust-m-overview` repository): the exact metadata a
//!   factory-fresh part reports, which the SRM's tables describe but do not
//!   spell out byte by byte.
//! * Infineon's host library **`Infineon/optiga-trust-m` release v5.8.3**,
//!   whose LICENSE and every file consulted (`ifx_i2c_*.c`, `optiga_cmd.c`,
//!   `optiga_crypt.c`) carry `SPDX-License-Identifier: MIT`, Copyright (c)
//!   2018-2024 Infineon Technologies AG. Read — not copied — to settle what the
//!   two documents leave open, because a model has to agree with the master it
//!   will meet: the byte order of the frame checksum, which PRF input the
//!   handshake keys from, the layout of the session-key block, and the tags of
//!   the symmetric and authorization commands. Each such place says so.
//!
//! No emulator was consulted (`ROADMAP.md` §1).
//!
//! # The layers
//!
//! ```text
//!  I2C   ──►  register file (0x80 DATA, 0x81 DATA_REG_LEN, 0x82 I2C_STATE, …)
//!              │ a frame written to DATA
//!              ▼
//!            data link   FCTR ‖ LEN ‖ packet ‖ FCS, frame numbers, ACK/NAK
//!            transport   PCTR chaining                         (link.rs)
//!            presentation  SCTR: Hello / Finished / record / context
//!              │ an APDU
//!              ▼
//!            application  Cmd ‖ Param ‖ InLen ‖ InData        (app.rs)
//! ```
//!
//! # What is modelled
//!
//! * **The register file** (§2.1): `DATA`, `DATA_REG_LEN` with its
//!   accept-or-clamp negotiation, `I2C_STATE` (`RESP_RDY`, `SOFT_RESET`,
//!   `PRESENT_LAYER` and the length of the waiting frame), `BASE_ADDR`
//!   (volatile or persistent), `MAX_SCL_FREQU` following `I2C_MODE`, the
//!   guard-time and timeout registers, `SOFT_RESET`, and `0xFF` for anything
//!   past the end of a register or not there at all.
//! * **The reset pin and the supply** (datasheet §5.1.4): `rst` and `vcc`,
//!   below.
//! * **The data link layer** (§3) with `WIN_SIZE` = 1: frame numbers modulo
//!   four, a NAK for a bad checksum, a bad length or an overflow, an ACK
//!   repeated for a frame number that is not the next one, retransmission of
//!   the unacknowledged frame on a NAK, and the counter-reset control frame.
//! * **Chaining** (§5) in both directions, and the `111` chaining-error packet.
//! * **The Shielded Connection** (§6), pre-shared-secret variant: Hello,
//!   Finished, protected and unprotected records in each direction with the
//!   TRANS_REPEAT sequence window, the integrity-violated alert and its
//!   retransmission, and Save/Restore Context.
//! * **The commands** (SRM "Commands"): `OpenApplication` and
//!   `CloseApplication` (including hibernate and restore), `GetDataObject`
//!   and `SetDataObject` (data, metadata, erase & write, count),
//!   `GetRandom` (including into a session context), `CalcHash` (sequences,
//!   and hashing out of a data object), `CalcSign`, `VerifySign`,
//!   `GenKeyPair` (into a key object, into a session, or exported),
//!   `CalcSSec`, `DeriveKey` (TLS PRF SHA-256/384/512, HKDF), and on a V3
//!   `EncryptSym`/`DecryptSym` (ECB, CBC, CBC-MAC, CMAC, HMAC-SHA2 and HMAC
//!   authorization into an `Auto` state) and `GenSymKey`.
//! * **The store** (SRM Tables 46 – 49): every object a V1 or V3 has, its
//!   metadata, its access conditions evaluated as written (ALW, NEV, LcsG,
//!   LcsA, LcsO, SecStaG, SecStaA, Conf and Int against the binding secret,
//!   Auto, and Luc — a linked usage counter that is advanced on every granted
//!   access and refuses at its threshold), the counters with their thresholds,
//!   the one-way life cycle, and the Last Error Code with its
//!   highest-code-wins and clear-on-read rules.
//!
//! # What is not
//!
//! * **Curves other than P-256, and RSA.** `GenKeyPair`, `CalcSign` and
//!   friends answer "invalid Param" for P-384, P-521, Brainpool and RSA, and
//!   `EncryptAsym`/`DecryptAsym` (RSA only) answer "invalid command". A
//!   V3 does all of them; `purecrypto`'s allocation-free path, which is what
//!   the dependency policy enables, is P-256 only.
//! * **`SetObjectProtected`** (CBOR manifests, COSE signatures) answers
//!   "invalid command", and `VerifySign` against a certificate *in a data
//!   object* answers "unsupported certificate": both need the part's own
//!   parsers. `VerifySign` with a public key in the command works.
//! * **Intermediate hash contexts** (`CalcHash` tags 0x06/0x07): the export
//!   format is the part's own and is not published.
//! * **The ECDHE Shielded Connection** (PVER bit 1): only the pre-shared
//!   secret variant is answered, as on every Trust M.
//! * **The Security Monitor.** The Security Event Counter (`0xE0C5`) reads
//!   zero and never throttles anything.
//! * **Time**, apart from the startup below. A command is answered the moment
//!   its last frame is written: `I2C_STATE.BUSY` never shows and `RESP_RDY`
//!   is immediate. A host polls `I2C_STATE` for exactly this reason, so it
//!   sees a fast part rather than a different one; the sleep-mode delay and
//!   the guard time are registers a host can read, not delays this model
//!   imposes.
//! * **The persistent `BASE_ADDR` and `I2C_MODE`** survive a reset but not the
//!   machine: there is no NVM image of the register file.
//!
//! # Reset and supply
//!
//! Two input pins, both optional; unwired, each reads high (the pull-up on
//! `rst`, a powered part on `vcc`) and the part behaves as it always has.
//!
//! * **`rst`**, active low (datasheet Table 6, pin 9). While it is low the
//!   part is held in reset: it acknowledges nothing on I²C, and the falling
//!   edge has already put everything volatile back to power-on — the
//!   application closed, the Shielded Connection gone, both frame counters at
//!   their reset state (so the next frame either side sends is number 0),
//!   `DATA_REG_LEN` at its default, a volatile `BASE_ADDR` or `I2C_MODE`
//!   undone. The store, and the persistent register settings, survive. This
//!   is the same warm reset a `SOFT_RESET` write makes.
//! * **`vcc`**, the supply. Low is a part with no power: held exactly as by
//!   `rst`, and the rising edge is a power-on. The store is non-volatile and
//!   the model has nothing volatile that a power cycle loses and a warm reset
//!   keeps, so the two pins differ only in name.
//!
//! **Startup.** The datasheet lets the first transmission start at the
//! earliest `tSTARTUP` (at least 15 ms) after power-up or after the rising
//! edge of RST (§5.1.4.1, §5.1.4.2). `startup-ticks` is that time in ticks of
//! the part's clock domain — `15000` on a 1 MHz `clock` — and while it runs
//! the part answers its address with a NACK. Giving it makes the part a
//! lazily advanced device, which needs a `clock`; it times the startup after
//! each release of `rst` or `vcc`, after a machine reset, and at power-on
//! (tick 0). Without it (the default) the part answers from the instant it
//! is released, as it always answered from the start, and needs no clock.
//! A `SOFT_RESET` write imposes no startup either way: the datasheet times
//! only the pin and the supply.
//!
//! # Keys, randomness and provisioning
//!
//! **Every random byte comes from the board's seed** (`CLAUDE.md`,
//! "Determinism"), mixed with this instance's path at realize
//! ([`crate::core::rand::derive_seed`]); the stream's position is in the
//! snapshot. From a second stream of that seed the part is *manufactured* at
//! realize: its UID, its device key in `0xE0F0`, its Platform Binding Secret
//! in `0xE140`, and a device certificate for that key in `0xE0E0`, signed by a
//! CA key the board names (`ca-key`) or derives from the board seed — so every
//! part on one board shares a CA and each has a key of its own. Properties then
//! overwrite any of it: `pbs`, `cert`, and the `objects`, `metadata` and `keys`
//! maps a board uses to ship a provisioned part (`metadata` is written in the
//! part's own format, the TLV `SetDataObject` takes). ECDSA is RFC 6979, so a
//! signature is a function of key and digest.
//!
//! # The entropy meter
//!
//! The part publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`]
//! (issue #73): one draw per command or handshake step that takes from the
//! stream, its bytes counted as *delivered* when the host receives them and
//! *internal* when the part keeps them.
//!
//! | Source | delivered | internal |
//! | --- | --- | --- |
//! | `GetRandom`, `param` 0x00/0x01 | `n` (also when kept in a session) | — |
//! | `GetRandom`, `param` 0x04 (pre-master secret) | — | `n` |
//! | `CloseApplication`, hibernate | 8, the context handle | — |
//! | `GenKeyPair`, exported (`0x07`) | 32, the private key | a rejected candidate |
//! | `GenKeyPair`, into an OID or a session | — | 32 a candidate drawn |
//! | `GenSymKey`, exported / kept | 16, 24 or 32 / — | — / 16, 24 or 32 |
//! | `CalcSign` | — | 32, the ECDSA `k` |
//! | Shielded Connection `Hello` | 34, `RND` and the 16-bit `SSEQ` | — |
//! | Shielded Connection `Finished` | 2, the 16-bit `MSEQ` | — |
//!
//! A command that fails counts nothing. The session keys a handshake derives
//! from `RND` are not counted again, and manufacturing draws nothing the
//! meter sees: it runs from a stream of its own, before any host. `CalcSign`
//! follows the ATECC model's rule: the silicon draws `k` from its generator,
//! this model derives it by RFC 6979 without moving the stream, and the
//! meter reports what the firmware made the chip consume. The meter is
//! observation only: never read by the model, not saved, untouched by reset.

mod app;
mod cert;
mod link;

#[cfg(test)]
mod tests;

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;
use core::sync::atomic::{AtomicU64, Ordering};

pub use app::{
    APPLICATION_ID, MAX_COM_BUFFER, Version, algo, cmd, dtype, err, lcs, oid, public_key_der,
    signature_der, usage,
};
pub use link::{DATA_REG_LEN_MAX, PCTR_PRESENCE, fcs, frame, open, p_hash, seal};

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, Value, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::sched::LazyHandle;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

use app::{App, Ctx};
use link::{Link, Prl, Unwrapped};

/// The class name a machine file uses.
const CLASS_NAME: &str = "infineon.optiga";

/// Bump when the snapshot layout changes.
const STATE_VERSION: u32 = 2;

/// The name of the active-low reset input (datasheet Table 6, pin 9).
pub const RST_PIN: &str = "rst";

/// The name of the supply input: low is a part without power.
pub const VCC_PIN: &str = "vcc";

/// "Nothing scheduled", in the published next-event tick.
const NO_EVENT: u64 = u64::MAX;

/// The seven-bit address out of reset (SRM Table 13, `BASE_ADDR`).
pub const DEFAULT_ADDRESS: u8 = 0x30;

/// The register file (IFX I2C §2.1, Table 2-1).
pub mod reg {
    /// `DATA`: frames in and out.
    pub const DATA: u8 = 0x80;
    /// `DATA_REG_LEN`: the negotiated frame size.
    pub const DATA_REG_LEN: u8 = 0x81;
    /// `I2C_STATE`: busy, response ready, features, and the waiting frame's length.
    pub const I2C_STATE: u8 = 0x82;
    /// `BASE_ADDR`: move the part, volatile or persistent (write only).
    pub const BASE_ADDR: u8 = 0x83;
    /// `MAX_SCL_FREQU`: the fastest SCL in kHz.
    pub const MAX_SCL_FREQU: u8 = 0x84;
    /// `GUARD_TIME`.
    pub const GUARD_TIME: u8 = 0x85;
    /// `TRANS_TIMEOUT`.
    pub const TRANS_TIMEOUT: u8 = 0x86;
    /// `PWR_SAVE_TIMEOUT` (not implemented on the part: all ones).
    pub const PWR_SAVE_TIMEOUT: u8 = 0x87;
    /// `SOFT_RESET`: a write is a warm reset (write only).
    pub const SOFT_RESET: u8 = 0x88;
    /// `I2C_MODE`: SM, Fm, or Fm+.
    pub const I2C_MODE: u8 = 0x89;
    /// `APP_STATE_0`.
    pub const APP_STATE_0: u8 = 0x90;
}

/// `I2C_STATE` byte 0 (Table 2-4): a response is waiting.
pub const STATE_RESP_RDY: u8 = 0x40;
/// `I2C_STATE` byte 0: `SOFT_RESET` is supported.
pub const STATE_SOFT_RESET: u8 = 0x08;
/// `I2C_STATE` byte 1: the presentation layer is supported.
pub const STATE_PRESENT_LAYER: u8 = 0x80;

/// `I2C_MODE` out of reset: SM & Fm (Table 2-3).
const MODE_SM_FM: u8 = 0b011;

/// The fixed head of the Coprocessor UID (SRM Table 54), as Infineon's V3
/// dump reports it: CIM, platform and model identifiers, ROM mask and chip
/// type. The batch number and wafer position after it come from the seed.
const UID_HEAD: [u8; 11] = [
    0xcd, 0x16, 0x33, 0x93, 0x01, 0x00, 0x1c, 0x00, 0x05, 0x00, 0x00,
];
/// Firmware identifier and ESW build number (SRM Table 54), likewise.
const UID_TAIL: [u8; 6] = [0x80, 0x10, 0x10, 0x71, 0x24, 0x40];

/// Where the I²C transaction has got to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    #[default]
    Idle,
    /// Addressed for a write; the register address comes next.
    WantReg,
    /// Collecting the bytes written to the register.
    Writing,
    /// Handing out the register's bytes.
    Reading,
}

impl Phase {
    fn code(self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::WantReg => 1,
            Phase::Writing => 2,
            Phase::Reading => 3,
        }
    }

    fn from_code(code: u8) -> Phase {
        match code {
            1 => Phase::WantReg,
            2 => Phase::Writing,
            3 => Phase::Reading,
            _ => Phase::Idle,
        }
    }
}

/// A key a board provisions.
#[derive(Debug, Clone)]
enum KeySpec {
    Generate,
    Private([u8; 32]),
}

/// What the machine file asked for, kept so realize can manufacture the part
/// again once it knows the instance path.
#[derive(Debug, Clone, Default)]
struct Provision {
    pbs: Option<Vec<u8>>,
    ca_key: Option<[u8; 32]>,
    cert: Option<Vec<u8>>,
    metadata: Vec<(u16, Vec<u8>)>,
    objects: Vec<(u16, Vec<u8>)>,
    keys: Vec<(u16, KeySpec)>,
}

/// An OPTIGA Trust M on an I²C bus.
#[derive(Debug)]
pub struct Optiga {
    shared: Arc<Shared>,
    wires: Arc<SlaveWires>,
    /// The bus to hook onto at realize time, if the machine named one.
    bus: Option<Arc<I2cBus>>,
    /// Every `rst` and `vcc` sink handed out by `sink`.
    ///
    /// **A net holds its sinks weakly** (`core::device`), so a sink built in
    /// `sink` and kept by nobody is dropped the moment it is handed over and
    /// the wire delivers to nothing. This is the strong half, as `SlaveWires`
    /// keeps one for SCL and SDA.
    pins: Mutex<Vec<Arc<ResetPin>>>,
}

struct Shared {
    state: Mutex<State>,
    version: Version,
    board_seed: u64,
    provision: Provision,
    /// What the part's commands have drawn (see "The entropy meter").
    meter: Arc<EntropyMeter>,
    /// `tSTARTUP` in ticks of the part's clock domain; 0 for none, which is
    /// also what makes the part not lazy (see "Reset and supply").
    startup: u64,
    /// Domain ticks simulated, published for the scheduler.
    ticks: AtomicU64,
    /// The tick the startup in progress ends on, or [`NO_EVENT`].
    next_event: AtomicU64,
    /// The handle that knows where the domain stands; `None` until attached,
    /// and always for a part with no startup time.
    lazy: Mutex<Option<LazyHandle>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("OptigaShared");
        s.field("version", &self.version.name());
        match self.state.try_lock() {
            Some(state) => s
                .field("address", &alloc::format!("{:#04x}", state.address))
                .field("phase", &state.phase)
                .field("open", &state.app.open)
                .field("shielded", &state.prl.session.is_some())
                .field("held", &state.held()),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

/// Everything a snapshot carries, and the derived values it does not.
#[derive(Debug, Clone)]
struct State {
    address: u8,
    /// `BASE_ADDR` with `DEF_ADDR` set: what a reset goes back to.
    default_address: u8,
    i2c_mode: u8,
    default_mode: u8,
    phase: Phase,
    /// The register the last write selected.
    reg: u8,
    /// The bytes of the write in progress.
    wbuf: Vec<u8>,
    /// The write ran past `DATA_REG_LEN`.
    overflow: bool,
    /// The register contents a read is handing out, and how far it got.
    rbuf: Vec<u8>,
    rpos: usize,
    link: Link,
    prl: Prl,
    app: App,
    stream: Stream,
    /// The CA public key the device certificate was signed with. Derived from
    /// the machine description; not in the snapshot.
    ca_public: [u8; 65],
    /// `rst` is low: held in reset.
    rst_low: bool,
    /// `vcc` is low: no power.
    vcc_low: bool,
    /// The first tick the part answers on after its last startup.
    ready_at: u64,
    /// Domain ticks simulated.
    ticks: u64,
}

impl State {
    /// Held in reset by either pin.
    fn held(&self) -> bool {
        self.rst_low || self.vcc_low
    }
}

fn bad(message: String) -> Error {
    Error::Config {
        at: String::from(CLASS_NAME),
        message,
    }
}

/// Parse a hex string, tolerating spaces and colons between bytes.
fn hex(text: &str, what: &str) -> Result<Vec<u8>> {
    let digits: Vec<u8> = text
        .bytes()
        .filter(|b| !matches!(b, b' ' | b':' | b'_'))
        .collect();
    let digits = digits.strip_prefix(b"0x").unwrap_or(&digits);
    if !digits.len().is_multiple_of(2) {
        return Err(bad(alloc::format!("`{what}` is not whole bytes of hex")));
    }
    let nib = |c: u8| match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    };
    digits
        .chunks(2)
        .map(|p| match (nib(p[0]), nib(p[1])) {
            (Some(h), Some(l)) => Ok(h << 4 | l),
            _ => Err(bad(alloc::format!("`{what}` is not hex"))),
        })
        .collect()
}

/// An OID written as a map key: `f1d0`, `0xF1D0`.
fn oid_key(name: &str) -> Result<u16> {
    let bytes = hex(name, "an OID key")?;
    if bytes.len() != 2 {
        return Err(bad(alloc::format!(
            "`{name}` is not an OID; write four hex digits, as in `f1d0`"
        )));
    }
    Ok(u16::from_be_bytes([bytes[0], bytes[1]]))
}

/// A map of OID → hex string.
fn hex_map(map: Option<&Props>, what: &str) -> Result<Vec<(u16, Vec<u8>)>> {
    let mut out = Vec::new();
    if let Some(map) = map {
        for (name, value) in map.iter() {
            let Value::Str(text) = value else {
                return Err(bad(alloc::format!("`{what}.{name}` must be a hex string")));
            };
            out.push((oid_key(name)?, hex(text, what)?));
        }
    }
    Ok(out)
}

impl Optiga {
    /// Validate `props` and build the part.
    ///
    /// Properties:
    ///
    /// * `version` — `v1` or `v3` (default `v3`). A V1 has no symmetric
    ///   commands, no `0xE200`, no `0xE0C9`, no HKDF and no `Auto` states.
    /// * `seed` — the board's seed, mixed with this instance's path at realize.
    /// * `address` — the seven-bit address out of reset (default `0x30`).
    /// * `bus` — the named [`I2cBus`] to hang off.
    /// * `pbs` — the Platform Binding Secret in `0xE140`, as hex (64 bytes).
    ///   Defaults to bytes drawn from the seed; read it back with
    ///   [`Optiga::platform_binding_secret`] to pair a host with it.
    /// * `ca-key` — the P-256 private key, as hex, that signs the device
    ///   certificate in `0xE0E0`. Defaults to one derived from the board seed.
    /// * `cert` — a media slot holding `0xE0E0` outright, instead of minting.
    /// * `objects` — a map of OID to hex: the initial contents of data objects,
    ///   as in `objects = { f1d0 = "0011…", e120 = "0000000000000005" }`.
    /// * `metadata` — a map of OID to hex metadata in the part's own format
    ///   (`20 L …`, as `SetDataObject` Param 1 takes it), applied with the
    ///   factory's privileges: this is how a board ships objects locked down.
    /// * `keys` — a map of key OID to `"generate"` or a 32-byte hex P-256
    ///   private key.
    /// * `startup-ticks` — `tSTARTUP`, in ticks of the part's clock domain
    ///   (datasheet §5.1.4: at least 15 ms, so `15000` on a 1 MHz `clock`).
    ///   Non-zero makes the part lazily advanced, which needs a `clock`.
    ///   Default 0: the part answers from the instant it is released.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for a bad
    /// value: an unknown version, an address above `0x7f`, hex that is not
    /// hex, an OID the part does not have, metadata the part would refuse to
    /// parse, or data longer than its object.
    pub fn new(props: &Props) -> Result<Optiga> {
        let mut r = props.reader();
        let version_name = r.or_str("version", "v3")?;
        let seed: u64 = r.or("seed", 0u64)?;
        let address: u64 = r.or("address", u64::from(DEFAULT_ADDRESS))?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let pbs = r.optional_str("pbs")?.map(|t| hex(t, "pbs")).transpose()?;
        let ca_key = r
            .optional_str("ca-key")?
            .map(|t| hex(t, "ca-key"))
            .transpose()?;
        let cert = r.optional_media("cert")?.map(|m| m.bytes().to_vec());
        let objects = hex_map(r.optional_map("objects")?, "objects")?;
        let metadata = hex_map(r.optional_map("metadata")?, "metadata")?;
        let mut keys = Vec::new();
        if let Some(map) = r.optional_map("keys")? {
            for (name, value) in map.iter() {
                let Value::Str(text) = value else {
                    return Err(bad(alloc::format!("`keys.{name}` must be a string")));
                };
                let spec = if text == "generate" {
                    KeySpec::Generate
                } else {
                    let k = hex(text, "keys")?;
                    if k.len() != 32 {
                        return Err(bad(alloc::format!(
                            "`keys.{name}` is {} bytes; a P-256 private key is 32",
                            k.len()
                        )));
                    }
                    KeySpec::Private(link::fixed::<32>(&k))
                };
                keys.push((oid_key(name)?, spec));
            }
        }
        let startup: u64 = r.or("startup-ticks", 0u64)?;
        r.finish()?;

        let version = Version::from_name(version_name).ok_or_else(|| {
            bad(alloc::format!(
                "`version` is `{version_name}`; this class models `v1` and `v3`"
            ))
        })?;
        if address > 0x7f {
            return Err(bad(alloc::format!(
                "`address` is {address:#x}; the part answers a seven-bit address (§2.1)"
            )));
        }
        if let Some(p) = &pbs
            && (p.is_empty() || p.len() > 64)
        {
            return Err(bad(alloc::format!(
                "`pbs` is {} bytes; the Platform Binding Secret holds up to 64 (SRM Table 51)",
                p.len()
            )));
        }
        let ca_key = match ca_key {
            Some(k) if k.len() == 32 => Some(link::fixed::<32>(&k)),
            Some(k) => {
                return Err(bad(alloc::format!(
                    "`ca-key` is {} bytes; a P-256 private key is 32",
                    k.len()
                )));
            }
            None => None,
        };
        let provision = Provision {
            pbs,
            ca_key,
            cert,
            metadata,
            objects,
            keys,
        };

        let address = address as u8;
        let state = State {
            address,
            default_address: address,
            i2c_mode: MODE_SM_FM,
            default_mode: MODE_SM_FM,
            phase: Phase::Idle,
            reg: reg::DATA,
            wbuf: Vec::new(),
            overflow: false,
            rbuf: Vec::new(),
            rpos: 0,
            link: Link::new(),
            prl: Prl::default(),
            app: App::new(version),
            stream: Stream::new(seed),
            ca_public: [0; 65],
            rst_low: false,
            vcc_low: false,
            // Power-on is a startup too (datasheet §5.1.4.1).
            ready_at: startup,
            ticks: 0,
        };
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, state),
            version,
            board_seed: seed,
            provision,
            meter: Arc::new(EntropyMeter::new()),
            startup,
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
        });
        shared.publish(&shared.state.lock());
        // Manufacture once now, so a bad provisioning property is a
        // construction error rather than a realize-time surprise, and so a
        // part nobody realizes (a test) is usable.
        shared.manufacture("")?;
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&shared) as Arc<dyn I2cSlave>));
        Ok(Optiga {
            shared,
            wires,
            bus,
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// The address the part answers now (`BASE_ADDR` can move it).
    #[must_use]
    pub fn address(&self) -> Address {
        Address::Seven(self.shared.state.lock().address)
    }

    /// Which member of the family this is.
    #[must_use]
    pub fn version(&self) -> Version {
        self.shared.version
    }

    /// This part as a bus device, for a controller that hands it whole bytes.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.shared) as Arc<dyn I2cSlave>
    }

    /// The part's wire pins, for a controller that drives them directly.
    #[must_use]
    pub fn wires(&self) -> &Arc<SlaveWires> {
        &self.wires
    }

    /// The seed the board handed this instance, before the path is mixed in.
    #[must_use]
    pub fn board_seed(&self) -> u64 {
        self.shared.board_seed
    }

    /// What the part has drawn so far (see "The entropy meter" in the module
    /// docs).
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.shared.meter
    }

    /// The seed this instance's stream actually runs from.
    #[must_use]
    pub fn stream_seed(&self) -> u64 {
        self.shared.state.lock().stream.seed()
    }

    /// Re-manufacture the part from the board seed and this instance's path.
    ///
    /// What [`Device::realize`] does; a test that is not building a machine
    /// calls it directly. It rebuilds the whole store, so it belongs before
    /// anything has talked to the part.
    pub fn seed_from_path(&self, path: &str) {
        // `new` already ran this with the same provisioning and succeeded.
        let _ = self.shared.manufacture(path);
    }

    /// A data object's contents, without access conditions or side effects:
    /// what a monitor or a test looks at. `None` for a key or an unknown OID.
    #[must_use]
    pub fn object(&self, id: u16) -> Option<Vec<u8>> {
        let state = self.shared.state.lock();
        state
            .app
            .objects
            .get(&id)
            .filter(|o| o.kind != app::Kind::Key)
            .map(|o| o.data.clone())
    }

    /// An object's metadata TLV, as `GetDataObject` Param 1 would answer it.
    #[must_use]
    pub fn metadata(&self, id: u16) -> Option<Vec<u8>> {
        let state = self.shared.state.lock();
        state.app.objects.get(&id).map(app::Obj::metadata)
    }

    /// The public half of a P-256 key object, as a SEC1 uncompressed point.
    #[must_use]
    pub fn public_key(&self, id: u16) -> Option<[u8; 65]> {
        let state = self.shared.state.lock();
        let o = state.app.objects.get(&id)?;
        if o.kind != app::Kind::Key || o.algo != Some(algo::ECC_P256) || o.data.len() != 32 {
            return None;
        }
        app::public_of(&link::fixed::<32>(&o.data))
    }

    /// The Platform Binding Secret (`0xE140`) a host pairs with.
    #[must_use]
    pub fn platform_binding_secret(&self) -> Vec<u8> {
        self.object(oid::PLATFORM_BINDING).unwrap_or_default()
    }

    /// The public key of the CA that signed the device certificate.
    #[must_use]
    pub fn ca_public_key(&self) -> [u8; 65] {
        self.shared.state.lock().ca_public
    }

    /// The 27-byte Coprocessor UID (`0xE0C2`).
    #[must_use]
    pub fn uid(&self) -> Vec<u8> {
        self.object(oid::UID).unwrap_or_default()
    }

    /// Whether the Shielded Connection is established.
    #[must_use]
    pub fn shielded(&self) -> bool {
        self.shared.state.lock().prl.session.is_some()
    }

    /// Whether `rst` or `vcc` holds the part in reset.
    #[must_use]
    pub fn held_in_reset(&self) -> bool {
        self.shared.state.lock().held()
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    /// Run the part until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        let mut state = self.shared.state.lock();
        if target <= state.ticks {
            return;
        }
        state.ticks = target;
        self.shared.publish(&state);
    }
}

impl Shared {
    /// Build the store a fresh part of this board would leave the factory
    /// with, then apply the machine file's provisioning on top.
    fn manufacture(&self, path: &str) -> Result<()> {
        let derived = derive_seed(self.board_seed, path);
        let mut factory = Stream::new(derive_seed(derived, "factory"));
        let mut a = App::new(self.version);
        let p = &self.provision;
        let fail = |id: u16, code: u8| {
            bad(alloc::format!(
                "provisioning {id:#06x} failed with error code {code:#04x} (SRM Table 17)"
            ))
        };

        let mut uid = UID_HEAD.to_vec();
        let mut middle = [0u8; 10];
        factory.fill(&mut middle);
        uid.extend_from_slice(&middle);
        uid.extend_from_slice(&UID_TAIL);
        a.objects
            .get_mut(&oid::UID)
            .expect("every part has a UID")
            .data = uid.clone();

        let device_key = app::generate_private_key(&mut factory).0;
        a.objects
            .get_mut(&oid::DEVICE_KEY)
            .expect("every part has 0xE0F0")
            .data = device_key.to_vec();

        let mut pbs = vec![0u8; 64];
        factory.fill(&mut pbs);
        a.objects
            .get_mut(&oid::PLATFORM_BINDING)
            .expect("every part has 0xE140")
            .data = p.pbs.clone().unwrap_or(pbs);

        // The CA is the *board's*: derived from the seed before the path goes
        // in, so every part on one board chains to the same root.
        let ca_key = p.ca_key.unwrap_or_else(|| {
            app::generate_private_key(&mut Stream::new(derive_seed(
                self.board_seed,
                "infineon.optiga/ca",
            )))
            .0
        });
        let ca_public = app::public_of(&ca_key)
            .ok_or_else(|| bad(String::from("`ca-key` is not a valid P-256 private key")))?;

        // Metadata first — it can change a maximum size — then data, then
        // keys.
        for (id, m) in &p.metadata {
            a.write_metadata(*id, m, true).map_err(|c| fail(*id, c))?;
        }
        for (id, data) in &p.objects {
            let o = a
                .objects
                .get_mut(id)
                .ok_or_else(|| fail(*id, err::INVALID_OID))?;
            if o.kind == app::Kind::Key || data.len() > usize::from(o.max) {
                return Err(fail(*id, err::BOUNDARY));
            }
            o.data = data.clone();
        }
        for (id, spec) in &p.keys {
            let key = match spec {
                KeySpec::Generate => app::generate_private_key(&mut factory).0,
                KeySpec::Private(k) => *k,
            };
            if app::public_of(&key).is_none() {
                return Err(bad(alloc::format!(
                    "`keys.{id:04x}` is not a valid P-256 private key"
                )));
            }
            let o = a
                .objects
                .get_mut(id)
                .ok_or_else(|| fail(*id, err::INVALID_OID))?;
            if o.kind != app::Kind::Key || *id == oid::SYM_KEY {
                return Err(fail(*id, err::INVALID_OID));
            }
            o.data = key.to_vec();
            o.algo = Some(algo::ECC_P256);
        }

        // The certificate last, for whatever key 0xE0F0 ended up holding.
        let cert = match &p.cert {
            Some(c) => c.clone(),
            None => {
                let key = link::fixed::<32>(&a.objects[&oid::DEVICE_KEY].data);
                let public = app::public_of(&key).expect("checked above");
                let serial: String = uid[11..17]
                    .iter()
                    .map(|b| alloc::format!("{b:02X}"))
                    .collect();
                cert::mint(
                    &uid[11..21],
                    "rsemu OPTIGA Trust M CA",
                    &alloc::format!("rsemu OPTIGA Trust M {serial}"),
                    &public,
                    &ca_key,
                )
                .ok_or_else(|| bad(String::from("minting the device certificate failed")))?
            }
        };
        let o = a
            .objects
            .get_mut(&oid::DEVICE_CERT)
            .expect("every part has 0xE0E0");
        if cert.len() > usize::from(o.max) {
            return Err(fail(oid::DEVICE_CERT, err::BOUNDARY));
        }
        o.data = cert;

        let mut state = self.state.lock();
        state.app = a;
        state.stream = Stream::new(derived);
        state.ca_public = ca_public;
        state.link = Link::new();
        state.prl = Prl::default();
        Ok(())
    }

    /// A warm reset: the `SOFT_RESET` register, the `rst` pin, or a power
    /// cycle on `vcc` — the store survives, nothing volatile does (SRM "Warm
    /// Reset").
    fn warm_reset(state: &mut State) {
        state.link = Link::new();
        state.prl.reset();
        state.app.reset();
        state.address = state.default_address;
        state.i2c_mode = state.default_mode;
        state.phase = Phase::Idle;
        state.wbuf.clear();
        state.overflow = false;
        state.rbuf.clear();
        state.rpos = 0;
        state.reg = reg::DATA;
    }

    /// Publish what the scheduler may ask for without taking a lock.
    fn publish(&self, state: &State) {
        self.ticks.store(state.ticks, Ordering::Relaxed);
        self.next_event.store(
            if !state.held() && state.ready_at > state.ticks {
                state.ready_at
            } else {
                NO_EVENT
            },
            Ordering::Relaxed,
        );
    }

    /// Where the domain stands for an input arriving now — a pin edge, an
    /// address on the bus — or the part's own tick without a scheduler.
    /// `LazyHandle::input_tick`, not `sync`, for the re-entrancy reason
    /// `atmel.at24c` gives.
    fn now(&self, state: &State) -> u64 {
        let handle = self.lazy.lock().clone();
        match handle {
            Some(handle) => handle.input_tick().max(state.ticks),
            None => state.ticks,
        }
    }

    /// Whether the part ignores its address: held in reset, or still
    /// starting up (datasheet §5.1.4).
    fn deaf(&self, state: &State) -> bool {
        state.held() || (state.ready_at > state.ticks && self.now(state) < state.ready_at)
    }

    /// `rst` (`supply == false`) or `vcc` went to `high`. Answers whether the
    /// part has just entered reset, so the caller can let go of the bus.
    fn pin_changed(&self, supply: bool, high: bool) -> bool {
        let (entered, released) = {
            let mut state = self.state.lock();
            let was = state.held();
            if supply {
                state.vcc_low = !high;
            } else {
                state.rst_low = !high;
            }
            let held = state.held();
            if held && !was {
                Self::warm_reset(&mut state);
            } else if was && !held {
                // "The first transmission may start at the earliest tSTARTUP
                // after the rising edge of RST" (§5.1.4.2), or after
                // power-up (§5.1.4.1).
                let now = self.now(&state);
                state.ready_at = now.saturating_add(self.startup);
            }
            self.publish(&state);
            (held && !was, was && !held)
        };
        if released {
            // A startup that began without an access to this part.
            if let Some(handle) = self.lazy.lock().clone() {
                handle.event_moved();
            }
        }
        entered
    }

    /// The bytes a read of `r` hands out (Table 2-1).
    fn read_register(state: &State, r: u8) -> Vec<u8> {
        match r {
            reg::DATA => state.link.out.clone(),
            reg::DATA_REG_LEN => state.link.data_reg_len.to_be_bytes().to_vec(),
            reg::I2C_STATE => {
                let len = state.link.out.len() as u16;
                let mut flags = STATE_SOFT_RESET;
                if !state.link.out.is_empty() {
                    flags |= STATE_RESP_RDY;
                }
                let l = len.to_be_bytes();
                vec![flags, STATE_PRESENT_LAYER, l[0], l[1]]
            }
            reg::MAX_SCL_FREQU => {
                let khz: u32 = match state.i2c_mode {
                    0b001 => 100,
                    0b100 => 1000,
                    _ => 400,
                };
                khz.to_be_bytes().to_vec()
            }
            // SRM Table 13: GUARD_TIME 50 µs, TRANS_TIMEOUT 10 ms, and no
            // power-save timeout ("Not implemented" — all ones, footnote 1).
            reg::GUARD_TIME => 50u32.to_be_bytes().to_vec(),
            reg::TRANS_TIMEOUT => 10u32.to_be_bytes().to_vec(),
            reg::PWR_SAVE_TIMEOUT => vec![0xff; 4],
            reg::I2C_MODE => vec![0, state.i2c_mode],
            reg::APP_STATE_0 => vec![0; 4],
            // Write-only, absent, or another network channel's (MAX_NET_CHAN
            // is 1): "the slave returns 0xFF".
            _ => Vec::new(),
        }
    }

    /// The master finished writing `state.wbuf` to `state.reg`.
    fn commit_write(meter: &EntropyMeter, state: &mut State) {
        let data = core::mem::take(&mut state.wbuf);
        let overflow = core::mem::replace(&mut state.overflow, false);
        if data.is_empty() && !overflow {
            // A register address alone selects what the next read returns.
            return;
        }
        match state.reg {
            reg::DATA => Self::frame_written(meter, state, &data, overflow),
            reg::DATA_REG_LEN if data.len() == 2 => {
                // "In case the slave could not accept the new length it
                // indicates its maximum possible length within this register."
                let want = u16::from_be_bytes([data[0], data[1]]);
                state.link.data_reg_len = want.clamp(link::DATA_REG_LEN_MIN, DATA_REG_LEN_MAX);
            }
            reg::BASE_ADDR if data.len() == 2 => {
                // Table 2-2: bits 6:0 the address, bit 15 makes it the
                // default at reset.
                let a = data[1] & 0x7f;
                state.address = a;
                if data[0] & 0x80 != 0 {
                    state.default_address = a;
                }
            }
            reg::I2C_MODE if data.len() == 2 => {
                // Table 2-3: other values "not valid; writing will be ignored".
                let m = data[1] & 0x07;
                if (1..=4).contains(&m) {
                    state.i2c_mode = m;
                    if data[0] & 0x80 != 0 {
                        state.default_mode = m;
                    }
                }
            }
            reg::SOFT_RESET => Self::warm_reset(state),
            _ => {}
        }
    }

    /// A frame in `DATA`: down the stack and, if it completes an APDU, up
    /// through the application and back.
    fn frame_written(meter: &EntropyMeter, state: &mut State, data: &[u8], overflow: bool) {
        let State {
            link,
            prl,
            app,
            stream,
            ..
        } = state;
        let Some(inbound) = link.receive(data, overflow) else {
            return;
        };
        let resp = if inbound.presence {
            let secret = app
                .objects
                .get(&oid::PLATFORM_BINDING)
                .map(|o| o.data.clone())
                .unwrap_or_default();
            match prl.unwrap(&inbound.payload, &secret, stream, meter) {
                Unwrapped::Reply(r) => r,
                Unwrapped::Apdu {
                    sctr,
                    apdu,
                    protected,
                } => {
                    let session = prl.session.is_some();
                    let ctx = Ctx {
                        presence: true,
                        session,
                        cmd: protected,
                        resp: session && sctr & link::PROTECT_SLAVE != 0,
                    };
                    let r = app.execute(&apdu, ctx, stream, meter);
                    prl.wrap(sctr, &r)
                }
            }
        } else {
            app.execute(&inbound.payload, Ctx::default(), stream, meter)
        };
        link.respond(&resp, inbound.presence);
    }
}

/// The longest write the physical layer collects before calling it an
/// overflow: `DATA_REG_LEN` plus the register address's slack.
const MAX_WRITE: usize = DATA_REG_LEN_MAX as usize + 1;

// ---------------------------------------------------------------------------
// The I2C face
// ---------------------------------------------------------------------------

impl I2cSlave for Shared {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut state = self.state.lock();
        let Address::Seven(a) = address else {
            return Ack::Nack;
        };
        if a != state.address || self.deaf(&state) {
            return Ack::Nack;
        }
        // A repeated START ends the write before it (REP_START is not
        // advertised, but a master that uses it should not lose a frame).
        if state.phase == Phase::Writing {
            Self::commit_write(&self.meter, &mut state);
        }
        match dir {
            Direction::Write => {
                state.phase = Phase::WantReg;
            }
            Direction::Read => {
                // CONT_READ is 0 (SRM Table 13): every read starts at the
                // register's first byte.
                let r = state.reg;
                state.rbuf = Self::read_register(&state, r);
                state.rpos = 0;
                state.phase = Phase::Reading;
            }
        }
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut state = self.state.lock();
        match state.phase {
            Phase::WantReg => {
                state.reg = byte;
                state.wbuf.clear();
                state.overflow = false;
                state.phase = Phase::Writing;
                Ack::Ack
            }
            Phase::Writing => {
                if state.wbuf.len() < MAX_WRITE {
                    state.wbuf.push(byte);
                } else {
                    state.overflow = true;
                }
                Ack::Ack
            }
            Phase::Idle | Phase::Reading => Ack::Nack,
        }
    }

    fn read(&self) -> u8 {
        let state = self.state.lock();
        if state.phase != Phase::Reading {
            return 0xff;
        }
        state.rbuf.get(state.rpos).copied().unwrap_or(0xff)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut state = self.state.lock();
        if state.phase == Phase::Reading {
            state.rpos = state.rpos.saturating_add(1);
        }
    }

    fn stop(&self) {
        let mut state = self.state.lock();
        match state.phase {
            Phase::Writing => Self::commit_write(&self.meter, &mut state),
            Phase::Reading => {
                // A frame read out of DATA has been delivered; what happens
                // to it now is the data link layer's business (a NAK brings
                // it back).
                if state.reg == reg::DATA && state.rpos > 0 {
                    state.link.out.clear();
                }
            }
            Phase::Idle | Phase::WantReg => {}
        }
        state.phase = Phase::Idle;
    }

    fn peek(&self) -> u8 {
        // `MemAttrs::debug` on a bus: a look must not move anything.
        let state = self.state.lock();
        if state.phase != Phase::Reading {
            return 0xff;
        }
        state.rbuf.get(state.rpos).copied().unwrap_or(0xff)
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Optiga {
    fn class(&self) -> &'static DeviceClass {
        &OPTIGA_CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.seed_from_path(ctx.path());
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            Shared::warm_reset(&mut state);
            // A persistent BASE_ADDR survives a warm reset; a machine reset is
            // a power cycle of the whole board, after which the register
            // file's NVM is the part's and this model keeps it too.
            state.stream.rewind();
            // A machine reset is a power-on for a part that has power.
            if !state.held() {
                let now = self.shared.now(&state);
                state.ready_at = now.saturating_add(self.shared.startup);
            }
            self.shared.publish(&state);
        }
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock();
        w.write_u8(state.address)?;
        w.write_u8(state.default_address)?;
        w.write_u8(state.i2c_mode)?;
        w.write_u8(state.default_mode)?;
        w.write_u8(state.phase.code())?;
        w.write_u8(state.reg)?;
        w.write_bytes(&state.wbuf)?;
        w.write_bool(state.overflow)?;
        w.write_bytes(&state.rbuf)?;
        w.write_u64(state.rpos as u64)?;
        state.link.save(w)?;
        state.prl.save(w)?;
        state.app.save(w)?;
        state.stream.save(w)?;
        // v2: the reset pins and the startup, last so `migrations` appends.
        let pins = (state.rst_low, state.vcc_low, state.ready_at, state.ticks);
        drop(state);
        self.wires.snapshot().write(w)?;
        w.write_bool(pins.0)?;
        w.write_bool(pins.1)?;
        w.write_u64(pins.2)?;
        w.write_u64(pins.3)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let address = r.read_u8()? & 0x7f;
        let default_address = r.read_u8()? & 0x7f;
        let i2c_mode = r.read_u8()?;
        let default_mode = r.read_u8()?;
        let phase = Phase::from_code(r.read_u8()?);
        let reg = r.read_u8()?;
        let mut wbuf = r.read_bytes()?.to_vec();
        wbuf.truncate(MAX_WRITE);
        let overflow = r.read_bool()?;
        let rbuf = r.read_bytes()?.to_vec();
        let rpos = r.read_u64()?;
        let link = Link::load(r)?;
        let prl = Prl::load(r)?;
        let mut app_stream = {
            let state = self.shared.state.lock();
            (state.app.clone(), state.stream)
        };
        app_stream.0.load(r)?;
        app_stream.1.load(r)?;
        let bits = SlaveWiresState::read(r)?;
        let rst_low = r.read_bool()?;
        let vcc_low = r.read_bool()?;
        let ready_at = r.read_u64()?;
        let ticks = r.read_u64()?;
        {
            let mut state = self.shared.state.lock();
            let (app, stream) = app_stream;
            state.stream = stream;
            state.rst_low = rst_low;
            state.vcc_low = vcc_low;
            state.ready_at = ready_at;
            state.ticks = ticks;
            state.address = address;
            state.default_address = default_address;
            state.i2c_mode = i2c_mode;
            state.default_mode = default_mode;
            state.phase = phase;
            state.reg = reg;
            state.wbuf = wbuf;
            state.overflow = overflow;
            state.rpos = (rpos as usize).min(rbuf.len());
            state.rbuf = rbuf;
            state.link = link;
            state.prl = prl;
            state.app = app;
            self.shared.publish(&state);
        }
        self.wires.restore(bits);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        match port {
            line::SCL_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SCL, sources),
                line: line::SCL,
            }),
            line::SDA_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SDA, sources),
                line: line::SDA,
            }),
            RST_PIN | VCC_PIN => {
                let pin = Arc::new(ResetPin {
                    shared: Arc::clone(&self.shared),
                    wires: Arc::clone(&self.wires),
                    supply: port == VCC_PIN,
                    inputs: FanIn::new(sources),
                });
                self.pins.lock().push(Arc::clone(&pin));
                Some(SinkPin { sink: pin, line: 0 })
            }
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            line::SCL_NAME => self.wires.connect(line::SCL, source),
            line::SDA_NAME => self.wires.connect(line::SDA, source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "an OPTIGA Trust M drives only `{}` and `{}`, both open-drain",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.wires.announce();
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.shared.meter.answer(which)
    }

    /// Only with a startup time: then a release from reset is followed by
    /// `tSTARTUP` the host's polls have to see.
    fn is_lazy(&self) -> bool {
        self.shared.startup != 0
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        Optiga::advance_to(self, tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
    }
}

impl Instance for Optiga {}

/// The `rst` or `vcc` input. Both read high with nothing driving them — the
/// pull-up on RST (datasheet Table 6), a part with power — so the sources
/// resolve wired-AND, whose idle level is high.
struct ResetPin {
    shared: Arc<Shared>,
    wires: Arc<SlaveWires>,
    /// `vcc` rather than `rst`.
    supply: bool,
    inputs: FanIn,
}

impl fmt::Debug for ResetPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("OptigaResetPin")
            .field("pin", &if self.supply { VCC_PIN } else { RST_PIN })
            .finish_non_exhaustive()
    }
}

impl WireSink for ResetPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::And).is_high();
        if self.shared.pin_changed(self.supply, high) {
            // A part in reset drives nothing: let go of SDA, outside the
            // state lock (the release reaches the bus's other sinks).
            self.wires.reset();
        }
    }
}

/// The `infineon.optiga` device class.
pub static OPTIGA_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Infineon OPTIGA Trust M secure element on I2C: the IFX I2C stack with the \
              Shielded Connection, the data and key store with access conditions and counters, \
              P-256 keygen, sign, verify and ECDH, SHA-256, TLS PRF/HKDF and HMAC",
    properties: &[
        PropertySpec {
            name: "version",
            kind: ValueKind::Str,
            required: false,
            summary: "v1 or v3 (default v3)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; mixed with this instance's path at realize",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "the seven-bit I2C address out of reset (default 0x30)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named I2C bus to hang off, for a transactional link",
        },
        PropertySpec {
            name: "pbs",
            kind: ValueKind::Str,
            required: false,
            summary: "the Platform Binding Secret in 0xE140, as hex (default: from the seed)",
        },
        PropertySpec {
            name: "ca-key",
            kind: ValueKind::Str,
            required: false,
            summary: "the P-256 key, as hex, that signs the minted device certificate",
        },
        PropertySpec {
            name: "cert",
            kind: ValueKind::Media,
            required: false,
            summary: "0xE0E0 outright, instead of a minted certificate",
        },
        PropertySpec {
            name: "objects",
            kind: ValueKind::Map,
            required: false,
            summary: "OID -> hex: initial contents of data objects",
        },
        PropertySpec {
            name: "metadata",
            kind: ValueKind::Map,
            required: false,
            summary: "OID -> hex metadata TLV (20 L ...), applied with the factory's privileges",
        },
        PropertySpec {
            name: "keys",
            kind: ValueKind::Map,
            required: false,
            summary: "key OID -> \"generate\" or a hex P-256 private key",
        },
        PropertySpec {
            name: "startup-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "tSTARTUP after power-on or a release of rst/vcc, in clock-domain ticks \
                      (15 ms; default 0, which needs no clock)",
        },
    ],
    construct: |props| Ok(Box::new(Optiga::new(props)?)),
};

/// Add [`OPTIGA_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&OPTIGA_CLASS)
}

/// Bind [`OPTIGA_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Optiga::new(props)?)))
}

/// Register the snapshot steps that carry an older `infineon.optiga` chunk
/// forward.
///
/// v1 -> v2 appends the reset pins and the startup: neither pin low, the
/// part ready since tick 0, which is what a v1 build's part — with no pins
/// and no startup — always was.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_bool(false)?;
        out.write_bool(false)?;
        out.write_u64(0)?;
        out.write_u64(0)
    })
}

/// What the validator should know about `infineon.optiga`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("version", ValueKind::Str).values(&["v1", "v3"]))
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("pbs", ValueKind::Str))
        .prop(PropSchema::new("ca-key", ValueKind::Str))
        .prop(PropSchema::new("cert", ValueKind::Media))
        .prop(PropSchema::new("objects", ValueKind::Map))
        .prop(PropSchema::new("metadata", ValueKind::Map))
        .prop(PropSchema::new("keys", ValueKind::Map))
        .prop(PropSchema::new("startup-ticks", ValueKind::Uint))
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
        .port(RST_PIN, PortDir::In)
        .port(VCC_PIN, PortDir::In)
}
