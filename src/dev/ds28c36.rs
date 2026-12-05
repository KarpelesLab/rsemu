//! The Analog Devices (Maxim) DS28C36B DeepCover secure authenticator, on I²C,
//! as the Coldcard Mk4, Mk5 and Q bootloaders drive it.
//!
//! The second secure element on a Coldcard ("SE2", beside the ATECC608 that
//! `atmel.atecc` models): a 32-page EEPROM with one-way page
//! protections, HMAC-SHA256 page authentication and an HMAC one-time-pad
//! encrypted read and write, a P-256 key pair it generates itself, and an
//! ECDSA-authorised ECDH that derives a volatile secret.
//!
//! # Source, and what this model is not
//!
//! **The full DS28C36B datasheet is NDA-only** and was not consulted, nor was
//! any vendor driver, example code or evaluation-kit document. The public
//! *abridged* sheet (Maxim 19-8564 Rev 3) gives timings and nothing of the
//! command set. Everything here comes from **issue #28's interface spec
//! comment** (2026-12-04, "DS28C36B as Coldcard Mk4 / Mk5 / Q uses it"), which
//! specifies the part as one real host drives it; it is cited below as
//! "spec §N". The primitives are FIPS 180-4 (SHA-256), RFC 2104 (HMAC) and
//! FIPS 186-4 / SEC 1 (P-256 ECDSA and ECDH), through `purecrypto`. No emulator
//! was consulted (`ROADMAP.md` §1).
//!
//! So this is a model that **interoperates with Coldcard**. It is not proven to
//! match silicon anywhere Coldcard does not go, and the spec's confidence tags
//! carry through: where a behaviour is only inferred from how the host uses the
//! part, the code says "inferred" next to it.
//!
//! # What is modelled (spec §3–§5)
//!
//! * **The transport** (§3): seven-bit address `0x1B`; a command is one write
//!   transaction `opcode, length, payload…` ended by a STOP; the answer is
//!   `count, result, data…` where `count` is the number of bytes after itself.
//!   A busy part **NACKs its address on a read** and the host polls; a *write*
//!   is always acknowledged, busy or not.
//! * **The eleven opcodes Coldcard sends** (§4): Write Buffer `0x87`, Read
//!   Memory `0x69`, Write Memory `0x96`, Compute and Read Page Authentication
//!   `0xA5` (HMAC mode), Encrypted Read `0x4B`, encrypted authenticated write
//!   `0x99`, Read Page Protection `0xAA`, Set Page Protection `0xC3`, Generate
//!   ECC Key Pair `0xCB`, Authenticate ECDSA Public Key `0xA8` (with the ECDH
//!   into secret S), and Compute secret S `0x3C`.
//! * **The page map** (§5.1): user pages 0–15, public keys A/B/C at 16–21,
//!   private keys A/B/C at 22–24, secrets A and B at 25/26, the decrement
//!   counter page 27, ROM options 28, and the volatile public key S at 30/31.
//!   Secret S has no page; it is device RAM.
//! * **The protection byte per page** (§5.2, §5.3), set one way only.
//!
//! # Not here
//!
//! Every command the spec marks as never issued by Coldcard (§2, last rows):
//! **Read RNG, Decrement Counter, Read Buffer, Compute ECDSA Signature, Verify
//! ECDSA Signature, Authenticated ECDSA Write, GPIO control, and changing the
//! device address.** Their opcodes and message layouts are not in any source
//! this model may use, and inventing them would produce a part that does not
//! exist. Any opcode outside the eleven answers `01, 77` (bad parameter).
//! Likewise the ECDSA mode of Page Authentication (`0xA5` with bit 7 set), any
//! `0xA8` parameter but `0xFA`, page 29 (GPIO), and EPROM emulation (`EM`,
//! whose bit is stored and does nothing).
//!
//! Also not modelled: the power-up oscillator wake time tOSCWUP (≤ 1 ms, public
//! sheet), because the host adds no wait for it (§3) and a model that NACKed
//! through it would fail a host that real silicon satisfies.
//!
//! # Compute S is emulator-defined
//!
//! The real construction of `0x3C` is unknown (§4.5, §7.3). This model's —
//! [`compute_s`] — meets §7.3's four constraints: a deterministic function of
//! (secret B, the named page, the buffer), unrelated to secret A, a clear form
//! that is independent of any ECDH-derived S, and **frozen**: it is tagged
//! [`COMPUTE_S_TAG`], the tag is in every snapshot, and a snapshot made under
//! another tag refuses to load. A Coldcard main-PIN digest depends on it
//! (§6.4), so changing it strands every persisted device's PIN.
//!
//! # Keeping the part between runs
//!
//! A Coldcard checks this part against its own flash at every boot (spec
//! §6.1: the ROM ID and a MAC keyed by secret A), and the main PIN digest
//! runs through secret B, page 14, page 27 and the ROM ID (§6.4, §7.1). So a
//! part provisioned in one run has to be the same part in the next, or the
//! bootloader locks up at the SE2 error screen. `drive = "se2"` names the
//! slot a host medium is looked for under — what `rsemu run … --drive
//! se2=se2.bin` installs, as `atmel.atecc` does. It is read once, at
//! construction, and [`Device::flush`], which a run ends with, writes back
//! whatever changed.
//!
//! The file is [`DRIVE_BYTES`] long:
//!
//! | bytes | holds |
//! | --- | --- |
//! | 0–31 | [`COMPUTE_S_TAG`], zero-padded |
//! | 32–959 | pages 0 to 28, end to end |
//! | 960–988 | the protection bytes of pages 0 to 28 |
//! | 989 | `01` once page 27 has had its one plain write, else `00` |
//!
//! The tag is the "version or format tag on persisted SE2 state" spec §7.2 (B)
//! asks for: a part whose main-PIN digest came from another Compute S
//! construction is refused at construction rather than quietly answering
//! with different PIN digests (§7.3 point 4). A file that is all zeroes, as
//! `,new=990` makes one, is a blank part (§7.2 (A)) built from the properties,
//! and all of it is written at the first flush. Any other file is the part and
//! wins over `image`, `protection` and `rom-id`. Pages 30/31, the buffer and
//! secret S are volatile (§6.6) and not in it.
//!
//! # Randomness and determinism
//!
//! **Every byte this part calls random comes from the board's seed**
//! (`CLAUDE.md`, "Determinism"), mixed with the instance path at realize
//! through [`crate::core::rand::derive_seed`], exactly as `atmel.atecc` does.
//! The draws (§8): the ROM-options random field, re-rolled **only when Read
//! Memory of page 28 executes** and latched for the Page Auth that follows;
//! the 8-byte device challenge of each Encrypted Read; and the private key of
//! Generate ECC Key Pair. The ROM ID of a blank part is minted from the same
//! seed.
//!
//! # The entropy meter
//!
//! The part publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`]
//! (issue #73), one draw per command that draws:
//!
//! | Source | delivered | internal |
//! | --- | --- | --- |
//! | Read Memory of page 28, the random field | 8 | — |
//! | Generate ECC Key Pair | — | 32 a candidate drawn |
//! | Encrypted Read, the device challenge | — | 8 |
//! | Compute S | — | 32, the new S |
//!
//! The meter counts bytes, not entropy: §8 still says the page-28 field
//! earns 0 bits until silicon is measured, and Coldcard's evaluation is
//! exactly the question of how much it reads. The Encrypted Read challenge
//! travels in the clear but only as the one-time pad's input, and Compute S
//! draws nothing from this model's stream (its construction is
//! deterministic); both are counted as what the firmware made the part
//! consume, the rule `atmel.atecc` applies to its ECDSA `k`. A command that
//! fails counts nothing. The meter is observation only: never read by the
//! model, not saved, untouched by reset.
//!
//! # Time
//!
//! **The scheduler owns it.** Like `atmel.at24c` this is a
//! lazily advanced device: it holds its own tick, publishes the tick its
//! current command finishes on, and answers the busy question from the
//! domain's present tick. Busy times are in microseconds of a 1 MHz domain,
//! times `exec-scale` (see [`BusyTimes`]).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use purecrypto::ec::ecdh::EcdhPrivateKey;
use purecrypto::ec::ecdsa::{EcdsaPrivateKey, EcdsaPublicKey, Signature};
use purecrypto::hash::{Digest, HmacSha256, Sha256};

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::sched::LazyHandle;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{WireId, WireSource};
use crate::dev::medium::{self, Medium};
use crate::machine::realize::Instance;

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "maxim.ds28c36";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The seven-bit address (spec §3). Coldcard never changes it, and changing it
/// is one of the commands this model does not have.
pub const ADDRESS: u8 = 0x1b;

// ---------------------------------------------------------------------------
// Opcodes (spec §4)
// ---------------------------------------------------------------------------

/// Write Buffer: `87, n, data[n]`. No result to collect.
pub const OP_WRITE_BUFFER: u8 = 0x87;
/// Read Memory: `69, 01, page` → `21, AA, data[32]`.
pub const OP_READ_MEMORY: u8 = 0x69;
/// Write Memory: `96, 21, page, data[32]` → `01, AA`.
pub const OP_WRITE_MEMORY: u8 = 0x96;
/// Compute and Read Page Authentication, HMAC mode: `A5, 01, (k<<5)|page` →
/// `21, AA, mac[32]`.
pub const OP_PAGE_AUTH: u8 = 0xa5;
/// Encrypted Read: `4B, 01, (k<<6)|page` → `29, AA, chal[8], ct[32]`.
pub const OP_ENCRYPTED_READ: u8 = 0x4b;
/// Encrypted authenticated write: `99, 21, (k<<6)|page, ct[32]` → `01, AA`.
pub const OP_ENCRYPTED_WRITE: u8 = 0x99;
/// Read Page Protection: `AA, 01, page` → `01, flags`.
pub const OP_READ_PROTECTION: u8 = 0xaa;
/// Set Page Protection: `C3, 02, page, flags` → `01, AA`.
pub const OP_SET_PROTECTION: u8 = 0xc3;
/// Generate ECC Key Pair: `CB, 01, (lock<<6)|pair` → `01, AA`.
pub const OP_GENERATE_KEY: u8 = 0xcb;
/// Authenticate ECDSA Public Key (and ECDH into S): `A8, 41, param, sig[64]`
/// → `01, AA`.
pub const OP_AUTH_PUBKEY: u8 = 0xa8;
/// Compute secret S: `3C, 02, sel, 00` → `01, AA`.
pub const OP_COMPUTE_S: u8 = 0x3c;

// ---------------------------------------------------------------------------
// Result codes (spec §2: the host's four names; it only ever tests for AA)
// ---------------------------------------------------------------------------

/// Success.
pub const RESULT_OK: u8 = 0xaa;
/// Bad parameter. Also this model's answer to an opcode it does not have.
pub const RESULT_BAD_PARAM: u8 = 0x77;
/// Protected: the page's protection, or a failed authentication, refuses it.
/// The value for an authentication failure is the spec's suggestion (§4.3).
pub const RESULT_PROTECTED: u8 = 0x55;
/// Invalid sequence: the buffer does not hold what the command needs. Which
/// failures real silicon reports this way is open (spec "Still open"); this
/// model uses it only for a too-short buffer.
pub const RESULT_SEQUENCE: u8 = 0x33;

// ---------------------------------------------------------------------------
// Pages (spec §5.1)
// ---------------------------------------------------------------------------

/// Bytes in a page.
pub const PAGE_BYTES: usize = 32;
/// Pages in the map, including the volatile 30/31.
pub const PAGES: usize = 32;

/// Public key A, X then Y.
pub const PAGE_PUBKEY_A: u8 = 16;
/// Public key B, X then Y.
pub const PAGE_PUBKEY_B: u8 = 18;
/// Public key C, X then Y: the authority `0xA8` verifies against.
pub const PAGE_PUBKEY_C: u8 = 20;
/// Private key A.
pub const PAGE_PRIVKEY_A: u8 = 22;
/// Private key B.
pub const PAGE_PRIVKEY_B: u8 = 23;
/// Private key C.
pub const PAGE_PRIVKEY_C: u8 = 24;
/// Secret A, the key selector 0 names.
pub const PAGE_SECRET_A: u8 = 25;
/// Secret B, which keys Compute S.
pub const PAGE_SECRET_B: u8 = 26;
/// The decrement counter page.
pub const PAGE_COUNTER: u8 = 27;
/// ROM options: anonymous flag, the random field and the ROM ID.
pub const PAGE_ROM_OPTIONS: u8 = 28;
/// GPIO. Not modelled.
pub const PAGE_GPIO: u8 = 29;
/// Public key S, X then Y: volatile, cleared at power-up.
pub const PAGE_PUBKEY_S: u8 = 30;

/// Where the 8-byte random field sits on page 28 (spec §5.1).
pub const ROM_RANDOM_FIELD: core::ops::Range<usize> = 4..12;
/// Where the ROM ID sits on page 28.
pub const ROM_ID_FIELD: core::ops::Range<usize> = 24..32;
/// The manufacturer ID every hashed message ends with, which the host treats
/// as a constant for this part (spec §4, notes).
pub const MANID: [u8; 2] = [0x00, 0x80];

// ---------------------------------------------------------------------------
// Protection bits (spec §5.2)
// ---------------------------------------------------------------------------

/// Read protection.
pub const PROT_RP: u8 = 0x01;
/// Write protection.
pub const PROT_WP: u8 = 0x02;
/// EPROM emulation. Stored; semantics open, and nothing here acts on it.
pub const PROT_EM: u8 = 0x04;
/// Authenticated write required (a plain write is refused; inferred).
pub const PROT_APH: u8 = 0x08;
/// Encrypted and authenticated write required.
pub const PROT_EPH: u8 = 0x10;
/// The page's key is the ECDSA signature authority (inferred).
pub const PROT_AUTH: u8 = 0x20;
/// Encrypted read only under an ECDH-derived S (the gate is inferred).
pub const PROT_ECH: u8 = 0x40;
/// The companion bit `ECH` needs.
pub const PROT_ECW: u8 = 0x80;

/// Key selector 0: secret A (spec §4).
pub const KEY_A: u8 = 0;
/// Key selector 2: secret S.
pub const KEY_S: u8 = 2;

/// The longest buffer Write Buffer accepts: what one length byte can say.
const MAX_BUFFER: usize = 255;

/// The longest command frame: opcode, length, and 255 bytes of payload.
const MAX_FRAME: usize = MAX_BUFFER + 2;

/// The domain-separation tag of this model's Compute S construction.
///
/// Changing anything about [`compute_s`] means changing this, which makes every
/// older snapshot refuse to load instead of quietly producing a different main
/// PIN digest (spec §7.2 (B), §7.3 point 4).
pub const COMPUTE_S_TAG: &[u8] = b"rsemu/ds28c36/compute-s/v1";

/// Pages 0 to 28: what an `image` or a drive holds. GPIO (29) is not
/// modelled and 30/31 are volatile.
const PERSISTENT_PAGES: usize = PAGE_GPIO as usize;

/// Where a drive's pieces start (see "Keeping the part between runs").
const DRIVE_PAGES: usize = 32;
const DRIVE_PROTECTION: usize = DRIVE_PAGES + PERSISTENT_PAGES * PAGE_BYTES;
const DRIVE_COUNTER: usize = DRIVE_PROTECTION + PERSISTENT_PAGES;

/// The length of a drive: the tag, pages 0–28, their protection bytes and
/// the counter's written flag.
pub const DRIVE_BYTES: usize = DRIVE_COUNTER + 1;

// The tag has to fit the 32 bytes a drive gives it.
const _: () = assert!(COMPUTE_S_TAG.len() <= DRIVE_PAGES);

/// "Nothing scheduled".
const NO_EVENT: u64 = u64::MAX;

// ---------------------------------------------------------------------------
// Busy times
// ---------------------------------------------------------------------------

/// How long each command keeps the part busy, in microseconds of a 1 MHz
/// domain before `exec-scale`.
///
/// The spec (§3) recommends the public sheet's maxima — tRM 1 ms, tWM 15 ms,
/// tCMP 3 ms, tGKP 100 ms, tVES 150 ms — and then gives a hardware measurement
/// those maxima overshoot: the PIN-stretch loop costs about 5.9 ms an
/// iteration, bus time included, which "a model whose Compute S + Page Auth
/// total about 3–4 ms reproduces". So the two HMAC commands of that loop take
/// 2 ms each, under tCMP, and the rest take the maxima.
#[derive(Debug, Clone, Copy)]
pub struct BusyTimes;

impl BusyTimes {
    /// Write Buffer: none. The host never reads after it and issues the next
    /// command at once (spec §3, §4 notes).
    pub const WRITE_BUFFER: u64 = 0;
    /// Read Memory and Read Page Protection: tRM.
    pub const READ: u64 = 1_000;
    /// Write Memory and Set Page Protection: tWM.
    pub const WRITE: u64 = 15_000;
    /// Page Auth and Compute S: under tCMP, for the measured PIN latency.
    pub const HMAC: u64 = 2_000;
    /// Encrypted Read: tCMP.
    pub const ENCRYPTED_READ: u64 = 3_000;
    /// Encrypted write: tWM plus tCMP, two HMACs and an EEPROM write
    /// (inferred).
    pub const ENCRYPTED_WRITE: u64 = 18_000;
    /// Generate ECC Key Pair: tGKP.
    pub const GENERATE_KEY: u64 = 100_000;
    /// Authenticate ECDSA Public Key: a verify *and* an ECDH. 150 + 150 ms would
    /// land on the host's ~300 ms poll budget, so this is the 200 ms the
    /// firmware's own note gives as the peak (spec §3).
    pub const AUTH_PUBKEY: u64 = 200_000;
}

/// What the device is doing between START and STOP.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    /// Not addressed.
    #[default]
    Idle,
    /// Addressed for a write: collecting a command frame.
    Command,
    /// Addressed for a read: sending the result frame.
    Reading,
}

impl Phase {
    const fn code(self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::Command => 1,
            Phase::Reading => 2,
        }
    }

    /// An unknown code loads as idle: a snapshot is untrusted input.
    const fn from_code(code: u8) -> Phase {
        match code {
            1 => Phase::Command,
            2 => Phase::Reading,
            _ => Phase::Idle,
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// A DS28C36B secure authenticator.
#[derive(Debug)]
pub struct Ds28c36 {
    shared: Arc<Shared>,
    wires: Arc<SlaveWires>,
    /// The bus to hook onto at realize time, if the machine named one.
    bus: Option<Arc<I2cBus>>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    /// Multiplier on [`BusyTimes`].
    exec_scale: u64,
    /// The board's seed, before this instance's path is mixed into it.
    board_seed: u64,
    /// Whether the ROM ID came from the machine description (an `image` or
    /// `rom-id`), so realize must not mint one.
    rom_id_given: bool,
    /// Whether the page-28 random field came from an `image`.
    field_given: bool,
    /// Domain ticks simulated, published for the scheduler.
    ticks: AtomicU64,
    /// The tick the current command finishes on, or [`NO_EVENT`].
    next_event: AtomicU64,
    /// The catch-up handle, once the machine has given us one.
    lazy: Mutex<Option<LazyHandle>>,
    /// What the part's commands have drawn (see "The entropy meter").
    meter: Arc<EntropyMeter>,
    /// The host medium the part came from and goes back to, if any.
    media: Option<Arc<dyn Medium>>,
    /// What that medium holds as of the last read or write-back.
    on_medium: Mutex<Vec<u8>>,
}

/// Everything a snapshot has to carry.
#[derive(Debug, Clone)]
struct State {
    /// Domain ticks simulated.
    ticks: u64,
    /// All 32 pages. 30 and 31 are volatile and cleared at power-up.
    pages: [[u8; PAGE_BYTES]; PAGES],
    /// One protection byte per page.
    protection: [u8; PAGES],
    /// Whether page 27 has had its one plain write (spec §5.3).
    counter_written: bool,
    /// The buffer Write Buffer fills. Volatile.
    buffer: Vec<u8>,
    /// Secret S. Volatile; zero at power-up (inferred).
    secret_s: [u8; 32],
    /// Whether S came from `0xA8`'s ECDH, which is what opens an `ECH` page.
    s_from_ecdh: bool,
    /// Where the transaction is.
    phase: Phase,
    /// The command frame being collected.
    rx: Vec<u8>,
    /// The result frame waiting to be read.
    tx: Vec<u8>,
    /// How far into it a read has got.
    tx_pos: usize,
    /// Whether a command is executing.
    busy: bool,
    /// The tick it finishes on.
    busy_until: u64,
    /// The seeded stream every random byte comes from.
    stream: Stream,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Ds28c36Shared");
        s.field("exec_scale", &self.exec_scale);
        match self.state.try_lock() {
            Some(state) => s
                .field("phase", &state.phase)
                .field("busy", &state.busy)
                .field("s_from_ecdh", &state.s_from_ecdh),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

/// A blank part as the factory ships it (spec §7.2 (A)): every protection
/// byte zero, page 27 reading `FF FF FF 00…`, page 28 with the anonymous flag
/// clear, and every other page erased. The ROM ID and the random field are
/// minted at realize.
fn blank_pages() -> [[u8; PAGE_BYTES]; PAGES] {
    let mut pages = [[0xff_u8; PAGE_BYTES]; PAGES];
    pages[usize::from(PAGE_COUNTER)] = [0; PAGE_BYTES];
    pages[usize::from(PAGE_COUNTER)][0..3].copy_from_slice(&[0xff, 0xff, 0xff]);
    // Page 28: byte 1 is the anonymous flag and must read 00 (§5.1). Bytes 0,
    // 2–3 and 12–23 are unknown (§5.1, "[?]"); zero is a choice, not a fact.
    pages[usize::from(PAGE_ROM_OPTIONS)] = [0; PAGE_BYTES];
    pages[usize::from(PAGE_PUBKEY_S)] = [0; PAGE_BYTES];
    pages[usize::from(PAGE_PUBKEY_S) + 1] = [0; PAGE_BYTES];
    pages
}

impl Ds28c36 {
    /// Validate `props` and build the part.
    ///
    /// Properties:
    ///
    /// * `seed` — the board's seed, mixed with this instance's path at realize.
    ///   Defaults to 0.
    /// * `image` — a media slot holding the initial EEPROM, page after page
    ///   from page 0, up to 29 pages (928 bytes). Absent means a blank part
    ///   (spec §7.2 (A)), which is the recommended start: a stock bootloader
    ///   then provisions it. Present is §7.2 (B), a pre-provisioned image; its
    ///   page 28 supplies the ROM ID and the random field, and its page 27
    ///   counts as already written unless byte 2 reads `FF`.
    /// * `protection` — a media slot holding the initial protection bytes, one
    ///   per page from page 0, up to 29. Defaults to all zero.
    /// * `rom-id` — the 8-byte ROM ID as a number, most significant byte first
    ///   in the order the bytes sit on page 28. Overrides the image's and the
    ///   minted one.
    /// * `exec-scale` — a multiplier on [`BusyTimes`], for a domain that is not
    ///   1 MHz. Defaults to 1.
    /// * `drive` — the name a host medium holding the whole part is looked
    ///   for under: read here and written back by [`Device::flush`] (see
    ///   "Keeping the part between runs" in the module docs). A file that
    ///   already holds a part wins over `image`, `protection` and `rom-id`.
    /// * `bus` — the named [`I2cBus`] to hang off.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for an
    /// image or protection block that is too long, an `exec-scale` of 0, or a
    /// drive that is not a part this class could have written.
    pub fn new(props: &Props) -> Result<Ds28c36> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 0u64)?;
        let image = r
            .optional_media("image")?
            .map(crate::core::props::Media::to_bytes);
        let protection = r
            .optional_media("protection")?
            .map(crate::core::props::Media::to_bytes);
        let rom_id: Option<u64> = r.optional("rom-id")?;
        let exec_scale: u64 = r.or("exec-scale", 1u64)?;
        let drive = r.optional_str("drive")?.map(String::from);
        let bus_name = r.optional_str("bus")?.map(String::from);
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        if exec_scale == 0 {
            return Err(bad(String::from(
                "`exec-scale` is 0; a command takes time (issue #28 spec §3), and the host's \
                 poll loop depends on it",
            )));
        }
        // Pages 29–31 are not image material: GPIO is not modelled and 30/31
        // are volatile.
        let persistent = PERSISTENT_PAGES;
        let mut pages = blank_pages();
        let mut counter_written = false;
        let image_given = image.is_some();
        if let Some(image) = image {
            if image.len() > persistent * PAGE_BYTES {
                return Err(bad(alloc::format!(
                    "`image` is {} bytes; it covers pages 0 to 28, so at most {}",
                    image.len(),
                    persistent * PAGE_BYTES
                )));
            }
            for (i, chunk) in image.chunks(PAGE_BYTES).enumerate() {
                pages[i][..chunk.len()].copy_from_slice(chunk);
            }
            counter_written = pages[usize::from(PAGE_COUNTER)][2] != 0xff;
        }
        let mut prot = [0u8; PAGES];
        if let Some(bytes) = protection {
            if bytes.len() > persistent {
                return Err(bad(alloc::format!(
                    "`protection` is {} bytes; it is one byte per page 0 to 28",
                    bytes.len()
                )));
            }
            prot[..bytes.len()].copy_from_slice(&bytes);
        }
        if let Some(id) = rom_id {
            pages[usize::from(PAGE_ROM_OPTIONS)][ROM_ID_FIELD].copy_from_slice(&id.to_be_bytes());
        }
        let mut state = State {
            ticks: 0,
            pages,
            protection: prot,
            counter_written,
            buffer: Vec::new(),
            secret_s: [0; 32],
            s_from_ecdh: false,
            phase: Phase::Idle,
            rx: Vec::new(),
            tx: Vec::new(),
            tx_pos: 0,
            busy: false,
            busy_until: 0,
            stream: Stream::new(seed),
        };

        // A file the host installed under the drive's name and, unless it is
        // blank, the part itself, which wins over the properties above.
        let supplied = match (props.hosts(), drive.as_deref()) {
            (Some(hosts), Some(name)) => medium::get(hosts, name)?.and_then(|slot| slot.take()),
            _ => None,
        };
        let mut on_medium = Vec::new();
        let mut from_drive = false;
        if let Some(media) = &supplied {
            if media.capacity() != DRIVE_BYTES as u64 {
                return Err(bad(alloc::format!(
                    "the medium bound to this part ({}) holds {} byte(s); the part is \
                     {DRIVE_BYTES}, and its backing file is all of it",
                    media.describe(),
                    media.capacity()
                )));
            }
            let mut image = alloc::vec![0u8; DRIVE_BYTES];
            media
                .read_at(0, &mut image)
                .map_err(|e| medium::error_at(0, e))?;
            if image.iter().any(|byte| *byte != 0) {
                state.apply_image(&image).map_err(|why| {
                    bad(alloc::format!(
                        "the medium bound to this part ({}) {why}, so it is not a part this \
                         class wrote",
                        media.describe()
                    ))
                })?;
                from_drive = true;
            }
            on_medium = image;
        }

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, state),
            exec_scale,
            board_seed: seed,
            rom_id_given: from_drive || image_given || rom_id.is_some(),
            field_given: from_drive || image_given,
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            meter: Arc::new(EntropyMeter::new()),
            media: supplied,
            on_medium: Mutex::with_rank(LockRank::LEAF, on_medium),
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&shared) as Arc<dyn I2cSlave>));
        Ok(Ds28c36 { shared, wires, bus })
    }

    /// The seven-bit address this part answers.
    #[must_use]
    pub fn address(&self) -> Address {
        Address::Seven(ADDRESS)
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

    /// One page as the part holds it, with no side effect: the debug view. A
    /// page number past 31 answers `None`.
    #[must_use]
    pub fn page(&self, page: u8) -> Option<[u8; PAGE_BYTES]> {
        self.shared
            .state
            .lock()
            .pages
            .get(usize::from(page))
            .copied()
    }

    /// One page's protection byte, with no side effect.
    #[must_use]
    pub fn protection(&self, page: u8) -> Option<u8> {
        self.shared
            .state
            .lock()
            .protection
            .get(usize::from(page))
            .copied()
    }

    /// The ROM ID: page 28 bytes 24..31.
    #[must_use]
    pub fn rom_id(&self) -> [u8; 8] {
        let state = self.shared.state.lock();
        rom_id(&state)
    }

    /// Secret S, for a test or a debugger. No host command reads it.
    #[must_use]
    pub fn secret_s(&self) -> [u8; 32] {
        self.shared.state.lock().secret_s
    }

    /// Whether S came from an ECDH.
    #[must_use]
    pub fn s_from_ecdh(&self) -> bool {
        self.shared.state.lock().s_from_ecdh
    }

    /// The buffer Write Buffer last filled.
    #[must_use]
    pub fn buffer(&self) -> Vec<u8> {
        self.shared.state.lock().buffer.clone()
    }

    /// Whether a command is still executing, so a read would be NACKed.
    #[must_use]
    pub fn busy(&self) -> bool {
        let state = self.shared.state.lock();
        let now = self.shared.now(&state);
        state.busy && now < state.busy_until
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    /// Run the part until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        self.shared.advance_to(target);
    }

    /// What the part has drawn so far (see "The entropy meter" in the module
    /// docs).
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.shared.meter
    }

    /// The seed this instance's stream runs from.
    #[must_use]
    pub fn stream_seed(&self) -> u64 {
        self.shared.state.lock().stream.seed()
    }

    /// The host medium the part came from and goes back to, if the run
    /// installed one.
    #[must_use]
    pub fn medium(&self) -> Option<&Arc<dyn Medium>> {
        self.shared.media.as_ref()
    }

    /// Everything the part keeps through a power cycle, laid out as a drive
    /// holds it ([`DRIVE_BYTES`], "Keeping the part between runs").
    ///
    /// What [`write_back`](Ds28c36::write_back) writes, and what a host that
    /// keeps the part somewhere other than a medium can save and later hand
    /// back through `drive`.
    #[must_use]
    pub fn image(&self) -> Vec<u8> {
        self.shared.state.lock().image()
    }

    /// Write whatever changed back to the host medium, if the run installed
    /// one.
    ///
    /// # Errors
    ///
    /// [`Error::State`] if the medium is read only and the part changed, or
    /// it refused a write or the flush.
    pub fn write_back(&self) -> Result<()> {
        let Some(media) = &self.shared.media else {
            return Ok(());
        };
        // Each lock alone, and neither across the medium: a host file has
        // locks of its own.
        let image = self.shared.state.lock().image();
        let held = self.shared.on_medium.lock().clone();
        if held == image {
            return Ok(());
        }
        if media.is_read_only() {
            return Err(Error::State(alloc::format!(
                "this secure authenticator's medium ({}) is read only and the guest changed the \
                 part",
                media.describe()
            )));
        }
        // Only the runs that differ, so a trick-PIN slot rewrites one page
        // and not the whole part.
        let mut at = 0;
        while at < DRIVE_BYTES {
            if image[at] == held[at] {
                at += 1;
                continue;
            }
            let start = at;
            while at < DRIVE_BYTES && image[at] != held[at] {
                at += 1;
            }
            media
                .write_at(start as u64, &image[start..at])
                .map_err(|e| medium::error_at(start as u64, e))?;
        }
        media.flush().map_err(|e| medium::error_at(0, e))?;
        *self.shared.on_medium.lock() = image;
        Ok(())
    }

    /// Re-seed from the board seed and this instance's path, and mint what a
    /// blank part's factory state needs: the ROM ID and the first random field.
    ///
    /// What [`Device::realize`] does; a test that is not building a machine
    /// calls it directly.
    pub fn seed_from_path(&self, path: &str) {
        let derived = derive_seed(self.shared.board_seed, path);
        let mut state = self.shared.state.lock();
        state.stream = Stream::new(derived);
        let rom = usize::from(PAGE_ROM_OPTIONS);
        if !self.shared.rom_id_given {
            // Its own derivation, so the ROM ID is not simply the stream's first
            // draw. All eight bytes come from the seed: whether the first is a
            // family code is not in any source this model may use.
            let mut id_stream = Stream::new(derive_seed(derived, "rom-id"));
            id_stream.fill(&mut state.pages[rom][ROM_ID_FIELD]);
        }
        if !self.shared.field_given {
            let mut field_stream = Stream::new(derive_seed(derived, "rom-field"));
            field_stream.fill(&mut state.pages[rom][ROM_RANDOM_FIELD]);
        }
    }
}

impl State {
    /// The non-volatile part, as a drive holds it ([`DRIVE_BYTES`]).
    fn image(&self) -> Vec<u8> {
        let mut out = alloc::vec![0u8; DRIVE_BYTES];
        out[..COMPUTE_S_TAG.len()].copy_from_slice(COMPUTE_S_TAG);
        for (i, page) in self.pages[..PERSISTENT_PAGES].iter().enumerate() {
            let at = DRIVE_PAGES + i * PAGE_BYTES;
            out[at..at + PAGE_BYTES].copy_from_slice(page);
        }
        out[DRIVE_PROTECTION..DRIVE_COUNTER].copy_from_slice(&self.protection[..PERSISTENT_PAGES]);
        out[DRIVE_COUNTER] = u8::from(self.counter_written);
        out
    }

    /// Take the non-volatile part from a drive, or say why it is not one and
    /// change nothing.
    fn apply_image(&mut self, image: &[u8]) -> core::result::Result<(), String> {
        if image.len() != DRIVE_BYTES {
            return Err(alloc::format!("holds {} byte(s)", image.len()));
        }
        let (tag, pad) = image[..DRIVE_PAGES].split_at(COMPUTE_S_TAG.len());
        if tag != COMPUTE_S_TAG || pad.iter().any(|byte| *byte != 0) {
            return Err(String::from(
                "does not start with this model's Compute S tag, and a part made under \
                 another construction would answer with different main-PIN digests (issue \
                 #28 spec §7.3)",
            ));
        }
        let counter_written = match image[DRIVE_COUNTER] {
            0 => false,
            1 => true,
            other => {
                return Err(alloc::format!(
                    "has {other:#04x} as the counter's written flag, which is neither 00 nor 01"
                ));
            }
        };
        for (i, page) in self.pages[..PERSISTENT_PAGES].iter_mut().enumerate() {
            let at = DRIVE_PAGES + i * PAGE_BYTES;
            page.copy_from_slice(&image[at..at + PAGE_BYTES]);
        }
        self.protection[..PERSISTENT_PAGES]
            .copy_from_slice(&image[DRIVE_PROTECTION..DRIVE_COUNTER]);
        self.counter_written = counter_written;
        Ok(())
    }
}

/// The ROM ID out of a state.
fn rom_id(state: &State) -> [u8; 8] {
    let mut id = [0u8; 8];
    id.copy_from_slice(&state.pages[usize::from(PAGE_ROM_OPTIONS)][ROM_ID_FIELD]);
    id
}

// ---------------------------------------------------------------------------
// The hashed messages (spec §4.1–§4.6)
// ---------------------------------------------------------------------------

/// HMAC-SHA256 over the concatenation of `parts`.
///
/// Real RFC 2104 HMAC, keyed by the 32-byte secret. Spec §2 records why that
/// matters: an earlier emulator used `SHA-256(secret ‖ body ‖ secret)` on both
/// sides of the bus, passed, and was wrong; vector V1 tells the two apart.
fn hmac(key: &[u8; 32], parts: &[&[u8]]) -> [u8; 32] {
    let mut mac = HmacSha256::new(key);
    for part in parts {
        mac.update(part);
    }
    let mut out = [0u8; 32];
    out.copy_from_slice(mac.finalize().as_ref());
    out
}

/// The Page Authentication MAC (spec §4.1): 75 bytes of message,
/// `romid ‖ page_data ‖ challenge ‖ page ‖ manid`.
#[must_use]
pub fn page_auth_mac(
    key: &[u8; 32],
    romid: &[u8; 8],
    page_data: &[u8; 32],
    challenge: &[u8; 32],
    page: u8,
) -> [u8; 32] {
    hmac(key, &[romid, page_data, challenge, &[page], &MANID])
}

/// The one-time pad of the encrypted read and write (spec §4.2, §4.3): 19
/// bytes of message, `challenge ‖ romid ‖ page ‖ manid`. For a write, `page`
/// carries bit 7 (`page | 0x80`).
#[must_use]
pub fn otp(key: &[u8; 32], challenge: &[u8; 8], romid: &[u8; 8], page: u8) -> [u8; 32] {
    hmac(key, &[challenge, romid, &[page], &MANID])
}

/// The authenticator of an encrypted write (spec §4.3): 75 bytes of message,
/// `romid ‖ old ‖ new ‖ (page | 0x80) ‖ manid`.
#[must_use]
pub fn write_auth(
    key: &[u8; 32],
    romid: &[u8; 8],
    old: &[u8; 32],
    new: &[u8; 32],
    page: u8,
) -> [u8; 32] {
    hmac(key, &[romid, old, new, &[page | 0x80], &MANID])
}

/// The ECDSA message digest `0xA8` verifies (spec §4.6): SHA-256 of public key
/// S (pages 30‖31) and the first `cs_offset` = 32 bytes of the buffer.
#[must_use]
pub fn auth_pubkey_digest(pubkey_s: &[u8; 64], challenge: &[u8; 32]) -> [u8; 32] {
    let mut msg = Vec::with_capacity(96);
    msg.extend_from_slice(pubkey_s);
    msg.extend_from_slice(challenge);
    let mut out = [0u8; 32];
    out.copy_from_slice(Sha256::digest(&msg).as_ref());
    out
}

/// Secret S from an ECDH (spec §4.6): SHA-256 of the shared X coordinate and
/// the buffer's second 32 bytes. The spec tags this confirmed: the host derives exactly
/// this on its own side.
#[must_use]
pub fn ecdh_secret(x: &[u8; 32], tail: &[u8; 32]) -> [u8; 32] {
    let mut msg = [0u8; 64];
    msg[..32].copy_from_slice(x);
    msg[32..].copy_from_slice(tail);
    let mut out = [0u8; 32];
    out.copy_from_slice(Sha256::digest(&msg).as_ref());
    out
}

/// **This model's** Compute S construction (spec §4.5, §7.3), which the real
/// part's is not known to equal:
///
/// `S = HMAC-SHA256(key = secret B, msg = COMPUTE_S_TAG ‖ sel ‖ [page] ‖ buffer[0:32])`
///
/// where `[page]` is the named page's 32 bytes when `sel` bit 4 asks for one
/// and nothing otherwise. It is a pure function of secret B, the page and the
/// buffer; secret A is not in it; the clear form (`sel = 0x80`) depends on no
/// ECDH state; and [`COMPUTE_S_TAG`] freezes it.
#[must_use]
pub fn compute_s(
    secret_b: &[u8; 32],
    sel: u8,
    page: Option<&[u8; 32]>,
    buffer: &[u8; 32],
) -> [u8; 32] {
    match page {
        Some(page) => hmac(secret_b, &[COMPUTE_S_TAG, &[sel], page, buffer]),
        None => hmac(secret_b, &[COMPUTE_S_TAG, &[sel], buffer]),
    }
}

/// A result frame: the count of the bytes after itself, the result, the data
/// (spec §3).
fn frame(result: u8, data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(2 + data.len());
    out.push((1 + data.len()) as u8);
    out.push(result);
    out.extend_from_slice(data);
    out
}

/// A failure frame, `01, code`.
fn fail(code: u8) -> Vec<u8> {
    frame(code, &[])
}

/// Draw a P-256 private key from the stream (FIPS 186-4 B.4.2, testing
/// candidates), the way `atmel.atecc` does.
/// Returns the key and how many bytes it drew, rejected candidates included,
/// for the entropy meter.
fn generate_private_key(stream: &mut Stream) -> ([u8; 32], u64) {
    let mut drawn = 0u64;
    loop {
        let mut candidate = [0u8; 32];
        stream.fill(&mut candidate);
        drawn += 32;
        if EcdsaPrivateKey::from_bytes(&candidate).is_ok() {
            return (candidate, drawn);
        }
    }
}

/// A 32-byte array out of a slice the caller has already sized.
fn array32(bytes: &[u8]) -> [u8; 32] {
    let mut out = [0u8; 32];
    out.copy_from_slice(&bytes[..32]);
    out
}

/// Pages that hold a private key or a secret. No plain read, Page Auth or
/// encrypted access reaches them (inferred: the spec's host never asks, and a
/// part that answered would hand its keys out).
const fn is_secret_page(page: u8) -> bool {
    page >= PAGE_PRIVKEY_A && page <= PAGE_SECRET_B
}

// ---------------------------------------------------------------------------
// The command engine
// ---------------------------------------------------------------------------

impl Shared {
    /// Publish what the scheduler may ask for without taking a lock.
    fn publish(&self, state: &State) {
        self.ticks.store(state.ticks, Ordering::Relaxed);
        self.next_event.store(
            if state.busy {
                state.busy_until.max(state.ticks.saturating_add(1))
            } else {
                NO_EVENT
            },
            Ordering::Relaxed,
        );
    }

    /// Simulate forward.
    fn advance_to(&self, target: u64) {
        let mut state = self.state.lock();
        if target <= state.ticks {
            return;
        }
        state.ticks = target;
        if state.busy && target >= state.busy_until {
            state.busy = false;
        }
        self.publish(&state);
    }

    /// Where this device's clock domain has got to. Not `LazyHandle::sync`,
    /// for the re-entrancy reason `atmel.at24c` gives.
    fn now(&self, state: &State) -> u64 {
        let handle = self.lazy.lock().clone();
        match handle {
            Some(handle) => handle.present_tick().max(state.ticks),
            None => state.ticks,
        }
    }

    /// Run the collected frame and start the busy interval.
    fn start_command(&self, state: &mut State, now: u64) {
        let frame_bytes = core::mem::take(&mut state.rx);
        let (tx, us) = self.execute(state, &frame_bytes);
        state.tx = tx;
        state.tx_pos = 0;
        let ticks = us.saturating_mul(self.exec_scale);
        state.busy = ticks != 0;
        state.busy_until = now.saturating_add(ticks);
        self.publish(state);
    }

    /// Execute one command frame. Returns the result frame and the busy time
    /// in microseconds.
    ///
    /// The effect happens here, at the STOP; only the *answer* waits for the
    /// busy time. The host cannot tell the difference, since it cannot reach
    /// the part in between.
    fn execute(&self, state: &mut State, rx: &[u8]) -> (Vec<u8>, u64) {
        if rx.len() < 2 {
            return (fail(RESULT_BAD_PARAM), BusyTimes::READ);
        }
        let opcode = rx[0];
        let length = usize::from(rx[1]);
        let payload = &rx[2..];
        // Spec §3: `length` counts every byte after itself. A frame that
        // disagrees is malformed (the answer to one is inferred).
        if payload.len() != length {
            return (fail(RESULT_BAD_PARAM), BusyTimes::READ);
        }
        match opcode {
            OP_WRITE_BUFFER => {
                state.buffer = payload.to_vec();
                // Nothing to collect (spec §4 notes): whatever an earlier
                // command left is gone, and a read gets the idle line.
                (Vec::new(), BusyTimes::WRITE_BUFFER)
            }
            OP_READ_MEMORY => (self.op_read_memory(state, payload), BusyTimes::READ),
            OP_WRITE_MEMORY => (self.op_write_memory(state, payload), BusyTimes::WRITE),
            OP_PAGE_AUTH => (self.op_page_auth(state, payload), BusyTimes::HMAC),
            OP_ENCRYPTED_READ => (
                self.op_encrypted_read(state, payload),
                BusyTimes::ENCRYPTED_READ,
            ),
            OP_ENCRYPTED_WRITE => (
                self.op_encrypted_write(state, payload),
                BusyTimes::ENCRYPTED_WRITE,
            ),
            OP_READ_PROTECTION => (self.op_read_protection(state, payload), BusyTimes::READ),
            OP_SET_PROTECTION => (self.op_set_protection(state, payload), BusyTimes::WRITE),
            OP_GENERATE_KEY => (
                self.op_generate_key(state, payload),
                BusyTimes::GENERATE_KEY,
            ),
            OP_AUTH_PUBKEY => (self.op_auth_pubkey(state, payload), BusyTimes::AUTH_PUBKEY),
            OP_COMPUTE_S => (self.op_compute_s(state, payload), BusyTimes::HMAC),
            // Read RNG, Decrement Counter, Read Buffer, sign, verify, the
            // ECDSA write, GPIO and the address change: not in any source this
            // model may use (module docs, "Not here").
            _ => (fail(RESULT_BAD_PARAM), BusyTimes::READ),
        }
    }

    /// The secret a key selector names, or `None` for one the spec does not
    /// ground (1 and 3).
    fn key(state: &State, selector: u8) -> Option<[u8; 32]> {
        match selector {
            KEY_A => Some(state.pages[usize::from(PAGE_SECRET_A)]),
            KEY_S => Some(state.secret_s),
            _ => None,
        }
    }

    /// Read Memory (spec §4): `page` → the page, in the clear.
    fn op_read_memory(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 {
            return fail(RESULT_BAD_PARAM);
        }
        let page = payload[0];
        if usize::from(page) >= PAGES || page == PAGE_GPIO {
            return fail(RESULT_BAD_PARAM);
        }
        // §5.3: RP refuses a plain read (inferred, "for realism"); an APH page
        // is still readable, and page 28 is read that way at every boot.
        if is_secret_page(page) || state.protection[usize::from(page)] & PROT_RP != 0 {
            return fail(RESULT_PROTECTED);
        }
        if page == PAGE_ROM_OPTIONS {
            // §8: the random field re-rolls only here, and stays latched for
            // the Page Auth that follows, or no boot probe could verify.
            let mut field = [0u8; 8];
            state.stream.fill(&mut field);
            state.pages[usize::from(PAGE_ROM_OPTIONS)][ROM_RANDOM_FIELD].copy_from_slice(&field);
            self.meter.deliver(8);
        }
        frame(RESULT_OK, &state.pages[usize::from(page)])
    }

    /// Write Memory (spec §4, rules §5.3).
    fn op_write_memory(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 + PAGE_BYTES {
            return fail(RESULT_BAD_PARAM);
        }
        let page = payload[0];
        if usize::from(page) >= PAGES || page == PAGE_GPIO {
            return fail(RESULT_BAD_PARAM);
        }
        let prot = state.protection[usize::from(page)];
        // §5.3: plain writes to WP pages and to EPH pages are refused (the
        // refusals are inferred, "for realism"). APH, AUTH and ECW are taken
        // to demand an authenticated or encrypted write in the same way
        // (inferred). Page 28 is the factory's.
        if page == PAGE_ROM_OPTIONS
            || prot & (PROT_WP | PROT_APH | PROT_EPH | PROT_AUTH | PROT_ECW) != 0
        {
            return fail(RESULT_PROTECTED);
        }
        if page == PAGE_COUNTER {
            // §5.3: the counter takes one plain write; a second is refused.
            if state.counter_written {
                return fail(RESULT_PROTECTED);
            }
            state.counter_written = true;
        }
        state.pages[usize::from(page)].copy_from_slice(&payload[1..]);
        fail(RESULT_OK)
    }

    /// Compute and Read Page Authentication, HMAC mode (spec §4.1).
    fn op_page_auth(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 {
            return fail(RESULT_BAD_PARAM);
        }
        let param = payload[0];
        // Bit 7 would be some other mode (ECDSA, presumably): not modelled.
        if param & 0x80 != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        // §4: the key sits at bits 6:5 here, not at 7:6 as for 0x4B/0x99.
        let selector = (param >> 5) & 0x03;
        let page = param & 0x1f;
        let Some(key) = Self::key(state, selector) else {
            return fail(RESULT_BAD_PARAM);
        };
        if page == PAGE_GPIO {
            return fail(RESULT_BAD_PARAM);
        }
        if is_secret_page(page) || state.protection[usize::from(page)] & PROT_RP != 0 {
            return fail(RESULT_PROTECTED);
        }
        if state.buffer.len() < 32 {
            return fail(RESULT_SEQUENCE);
        }
        let challenge = array32(&state.buffer);
        let mac = page_auth_mac(
            &key,
            &rom_id(state),
            &state.pages[usize::from(page)],
            &challenge,
            page,
        );
        frame(RESULT_OK, &mac)
    }

    /// Whether an encrypted access to `page` under `selector` passes the page's
    /// protection (spec §5.3). The `ECH` gate — only under an ECDH-derived S —
    /// is inferred.
    fn encrypted_gate(state: &State, selector: u8, page: u8) -> core::result::Result<(), u8> {
        if page == PAGE_GPIO || usize::from(page) >= PAGES {
            return Err(RESULT_BAD_PARAM);
        }
        let prot = state.protection[usize::from(page)];
        if is_secret_page(page) || prot & PROT_RP != 0 {
            return Err(RESULT_PROTECTED);
        }
        if prot & PROT_ECH != 0 && !(selector == KEY_S && state.s_from_ecdh) {
            return Err(RESULT_PROTECTED);
        }
        Ok(())
    }

    /// Encrypted Read (spec §4.2).
    fn op_encrypted_read(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 {
            return fail(RESULT_BAD_PARAM);
        }
        let param = payload[0];
        // §4: key at bits 7:6; the page fits in bits 4:0, so bit 5 is unused.
        let selector = param >> 6;
        let page = param & 0x1f;
        if param & 0x20 != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        let Some(key) = Self::key(state, selector) else {
            return fail(RESULT_BAD_PARAM);
        };
        if let Err(code) = Self::encrypted_gate(state, selector, page) {
            return fail(code);
        }
        // §8: the device challenge is the part's own draw (inferred RNG).
        let mut challenge = [0u8; 8];
        state.stream.fill(&mut challenge);
        self.meter.consume(8);
        let pad = otp(&key, &challenge, &rom_id(state), page);
        let mut data = [0u8; 40];
        data[..8].copy_from_slice(&challenge);
        for (i, byte) in state.pages[usize::from(page)].iter().enumerate() {
            data[8 + i] = byte ^ pad[i];
        }
        frame(RESULT_OK, &data)
    }

    /// The encrypted authenticated write (spec §4.3). The device-side check is
    /// inferred, and the spec insists on it: without it the model accepts
    /// writes silicon refuses.
    fn op_encrypted_write(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 + PAGE_BYTES {
            return fail(RESULT_BAD_PARAM);
        }
        let param = payload[0];
        let selector = param >> 6;
        let page = param & 0x1f;
        if param & 0x20 != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        let Some(key) = Self::key(state, selector) else {
            return fail(RESULT_BAD_PARAM);
        };
        if let Err(code) = Self::encrypted_gate(state, selector, page) {
            return fail(code);
        }
        // Coldcard's encrypted writes land on pages 0–13. The counter, ROM
        // options and public-key-S pages are refused (inferred), as is a WP
        // page.
        if page >= PAGE_COUNTER || state.protection[usize::from(page)] & PROT_WP != 0 {
            return fail(RESULT_PROTECTED);
        }
        // The buffer is auth(32) ‖ host_chal(8), auth first.
        if state.buffer.len() < 40 {
            return fail(RESULT_SEQUENCE);
        }
        let expect_auth = array32(&state.buffer[..32]);
        let mut host_chal = [0u8; 8];
        host_chal.copy_from_slice(&state.buffer[32..40]);
        let romid = rom_id(state);
        let pad = otp(&key, &host_chal, &romid, page | 0x80);
        let mut new = [0u8; 32];
        for i in 0..32 {
            new[i] = payload[1 + i] ^ pad[i];
        }
        let old = state.pages[usize::from(page)];
        let auth = write_auth(&key, &romid, &old, &new, page);
        if auth != expect_auth {
            // Value of the failure code is open (§4.3); 0x55 is the spec's
            // suggestion.
            return fail(RESULT_PROTECTED);
        }
        state.pages[usize::from(page)] = new;
        fail(RESULT_OK)
    }

    /// Read Page Protection (spec §4): `01, flags`, the flags where a status
    /// would be. Silicon's frame is open; the spec recommends this shape, and
    /// a host that sees anything else simply sets the protection.
    fn op_read_protection(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 || usize::from(payload[0]) >= PAGES {
            return fail(RESULT_BAD_PARAM);
        }
        fail(state.protection[usize::from(payload[0])])
    }

    /// Set Page Protection (spec §4, §5.2). One way: bits are OR-ed in and
    /// never cleared (inferred; Coldcard calls the lockdown permanent).
    fn op_set_protection(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 2 {
            return fail(RESULT_BAD_PARAM);
        }
        let (page, flags) = (payload[0], payload[1]);
        // GPIO is not modelled and 30/31 are volatile.
        if page >= PAGE_GPIO {
            return fail(RESULT_BAD_PARAM);
        }
        let merged = state.protection[usize::from(page)] | flags;
        // §5.2: "ECH 40 (needs ECW)".
        if merged & PROT_ECH != 0 && merged & PROT_ECW == 0 {
            return fail(RESULT_BAD_PARAM);
        }
        state.protection[usize::from(page)] = merged;
        fail(RESULT_OK)
    }

    /// Generate ECC Key Pair (spec §4.4). Only key pair A: it is the only one
    /// Coldcard generates, and the host refuses pair ≥ 2 itself.
    fn op_generate_key(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 {
            return fail(RESULT_BAD_PARAM);
        }
        let param = payload[0];
        let lock = param & 0x40 != 0;
        if param & !0x40 != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        // Only the public key's protection refuses a new pair. §6.2 says
        // provisioning "can be redone with new values" until step 10, and its
        // step 4 is this command with the lock bit set, so the lock this model
        // puts on page 22 cannot be what stops a second one; step 10's WP on
        // page 16 is where the spec says the pair becomes permanent.
        if [PAGE_PUBKEY_A, PAGE_PUBKEY_A + 1]
            .iter()
            .any(|p| state.protection[usize::from(*p)] & PROT_WP != 0)
        {
            return fail(RESULT_PROTECTED);
        }
        let (private, drawn) = generate_private_key(&mut state.stream);
        self.meter.consume(drawn);
        let Ok(key) = EcdsaPrivateKey::from_bytes(&private) else {
            return fail(RESULT_PROTECTED);
        };
        // §4.4: 32-byte big-endian X and Y, uncompressed, no prefix.
        let sec1 = key.public_key().to_sec1();
        state.pages[usize::from(PAGE_PRIVKEY_A)] = private;
        state.pages[usize::from(PAGE_PUBKEY_A)].copy_from_slice(&sec1[1..33]);
        state.pages[usize::from(PAGE_PUBKEY_A) + 1].copy_from_slice(&sec1[33..65]);
        if lock {
            // Which pages the lock bit protects is open (§4.4). The private key
            // page is the one the host never protects itself, so that is the
            // one this model locks against a plain write; the host sets WP on
            // page 16 on its own. It does not refuse a regeneration (above).
            state.protection[usize::from(PAGE_PRIVKEY_A)] |= PROT_WP;
        }
        fail(RESULT_OK)
    }

    /// Authenticate ECDSA Public Key, then ECDH into S (spec §4.6). Only
    /// parameter `0xFA` — `cs_offset` 32, ECDH with private key A, no write —
    /// which is the only one the host sends; the parameter's bit layout is
    /// inferred and is not generalised here.
    fn op_auth_pubkey(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 1 + 64 || payload[0] != 0xfa {
            return fail(RESULT_BAD_PARAM);
        }
        if state.buffer.len() < 64 {
            return fail(RESULT_SEQUENCE);
        }
        let mut pubkey_s = [0u8; 64];
        pubkey_s[..32].copy_from_slice(&state.pages[usize::from(PAGE_PUBKEY_S)]);
        pubkey_s[32..].copy_from_slice(&state.pages[usize::from(PAGE_PUBKEY_S) + 1]);
        let md = auth_pubkey_digest(&pubkey_s, &array32(&state.buffer[..32]));

        let mut authority = [0u8; 65];
        authority[0] = 0x04;
        authority[1..33].copy_from_slice(&state.pages[usize::from(PAGE_PUBKEY_C)]);
        authority[33..65].copy_from_slice(&state.pages[usize::from(PAGE_PUBKEY_C) + 1]);
        let Ok(authority) = EcdsaPublicKey::from_sec1(&authority) else {
            return fail(RESULT_PROTECTED);
        };
        let mut raw = [0u8; 64];
        raw.copy_from_slice(&payload[1..]);
        if authority
            .verify_prehash(&md, &Signature::from_bytes(&raw))
            .is_err()
        {
            return fail(RESULT_PROTECTED);
        }

        let Ok(private) = EcdhPrivateKey::from_bytes(&state.pages[usize::from(PAGE_PRIVKEY_A)])
        else {
            return fail(RESULT_PROTECTED);
        };
        let mut peer = [0u8; 65];
        peer[0] = 0x04;
        peer[1..].copy_from_slice(&pubkey_s);
        let Ok(peer) = EcdsaPublicKey::from_sec1(&peer) else {
            return fail(RESULT_PROTECTED);
        };
        let Ok(x) = private.diffie_hellman(&peer) else {
            return fail(RESULT_PROTECTED);
        };
        state.secret_s = ecdh_secret(&x, &array32(&state.buffer[32..64]));
        state.s_from_ecdh = true;
        fail(RESULT_OK)
    }

    /// Compute secret S (spec §4.5), with this model's construction.
    ///
    /// `sel` bits 7:6 are the destination (2 = S), bit 4 includes a page and
    /// bits 3:0 name it — the spec's proposed reading, inferred. Any other
    /// shape, or a fourth byte that is not `00`, is refused.
    fn op_compute_s(&self, state: &mut State, payload: &[u8]) -> Vec<u8> {
        if payload.len() != 2 || payload[1] != 0x00 {
            return fail(RESULT_BAD_PARAM);
        }
        let sel = payload[0];
        if sel >> 6 != KEY_S || sel & 0x20 != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        let with_page = sel & 0x10 != 0;
        if !with_page && sel & 0x0f != 0 {
            return fail(RESULT_BAD_PARAM);
        }
        if state.buffer.len() < 32 {
            return fail(RESULT_SEQUENCE);
        }
        let page = with_page.then(|| state.pages[usize::from(sel & 0x0f)]);
        let secret_b = state.pages[usize::from(PAGE_SECRET_B)];
        state.secret_s = compute_s(&secret_b, sel, page.as_ref(), &array32(&state.buffer));
        // §4.5, §6.6: this is also how the host drops the ECDH-derived state.
        state.s_from_ecdh = false;
        // A new S (see "The entropy meter" in the module docs).
        self.meter.consume(32);
        // The buffer is left as it was: the next Page Auth uses it (§4.5).
        fail(RESULT_OK)
    }

    /// Power loss (spec §6.6): pages 30/31, S, its ECDH flag and the buffer go;
    /// the EEPROM and the protections stay.
    fn power_cycle(&self, state: &mut State) {
        state.pages[usize::from(PAGE_PUBKEY_S)] = [0; PAGE_BYTES];
        state.pages[usize::from(PAGE_PUBKEY_S) + 1] = [0; PAGE_BYTES];
        state.secret_s = [0; 32];
        state.s_from_ecdh = false;
        state.buffer.clear();
        state.phase = Phase::Idle;
        state.rx.clear();
        state.tx.clear();
        state.tx_pos = 0;
        state.busy = false;
        state.busy_until = 0;
    }
}

// ---------------------------------------------------------------------------
// The I2C face
// ---------------------------------------------------------------------------

impl I2cSlave for Shared {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut state = self.state.lock();
        let now = self.now(&state);
        // A repeated START ends a command write as a STOP would (inferred; the
        // host always sends a STOP).
        if state.phase == Phase::Command && !state.rx.is_empty() {
            self.start_command(&mut state, now);
        }
        if address != Address::Seven(ADDRESS) {
            state.phase = Phase::Idle;
            return Ack::Nack;
        }
        match dir {
            // Spec §3: a command write is always acknowledged, busy or not.
            Direction::Write => {
                state.phase = Phase::Command;
                state.rx.clear();
            }
            Direction::Read => {
                // Spec §3: a busy part NACKs its address on the read, and that
                // is the whole poll protocol.
                if state.busy && now < state.busy_until {
                    state.phase = Phase::Idle;
                    return Ack::Nack;
                }
                // The host retries the *whole* read, so every read starts at
                // the count byte.
                state.phase = Phase::Reading;
                state.tx_pos = 0;
            }
        }
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut state = self.state.lock();
        if state.phase != Phase::Command || state.rx.len() >= MAX_FRAME {
            return Ack::Nack;
        }
        state.rx.push(byte);
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let state = self.state.lock();
        if state.phase != Phase::Reading {
            return 0xff;
        }
        state.tx.get(state.tx_pos).copied().unwrap_or(0xff)
    }

    fn read_ack(&self, ack: Ack) {
        let mut state = self.state.lock();
        if state.phase != Phase::Reading {
            return;
        }
        state.tx_pos = state.tx_pos.saturating_add(1);
        if !ack.is_ack() {
            state.phase = Phase::Idle;
        }
    }

    fn stop(&self) {
        let mut state = self.state.lock();
        if state.phase == Phase::Command && !state.rx.is_empty() {
            let now = self.now(&state);
            self.start_command(&mut state, now);
        }
        state.phase = Phase::Idle;
    }

    fn peek(&self) -> u8 {
        // A debugger's look moves nothing.
        let state = self.state.lock();
        state.tx.get(state.tx_pos).copied().unwrap_or(0xff)
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Ds28c36 {
    fn class(&self) -> &'static DeviceClass {
        &DS28C36_CLASS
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
            // A reset is a power cycle; the tick is not rewound, because
            // `Machine::reset` does not rewind clock domains.
            self.shared.power_cycle(&mut state);
            // The stream goes back to its seed so a reset-and-rerun deals the
            // same numbers, as `atmel.atecc` does.
            state.stream.rewind();
            self.shared.publish(&state);
        }
        self.wires.reset();
    }

    fn flush(&self) -> Result<()> {
        // What a run ends with: nothing else writes the pages and the
        // protections back to the file they came from.
        self.write_back()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock();
        // The Compute S tag first: a device whose main-PIN digest came from
        // another construction must not come back under this one.
        w.write_bytes(COMPUTE_S_TAG)?;
        w.write_u64(state.ticks)?;
        for page in &state.pages {
            w.write_bytes(page)?;
        }
        w.write_bytes(&state.protection)?;
        w.write_bool(state.counter_written)?;
        w.write_bytes(&state.buffer)?;
        w.write_bytes(&state.secret_s)?;
        w.write_bool(state.s_from_ecdh)?;
        w.write_u8(state.phase.code())?;
        w.write_bytes(&state.rx)?;
        w.write_bytes(&state.tx)?;
        w.write_u64(state.tx_pos as u64)?;
        w.write_bool(state.busy)?;
        w.write_u64(state.busy_until)?;
        state.stream.save(w)?;
        drop(state);
        self.wires.snapshot().write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let tag = r.read_bytes()?;
        if tag != COMPUTE_S_TAG {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from(
                    "this snapshot was made under a different Compute S construction; loading \
                     it would change every main-PIN digest the device produces (issue #28 \
                     spec §7.3)",
                ),
            });
        }
        let ticks = r.read_u64()?;
        let mut pages = [[0u8; PAGE_BYTES]; PAGES];
        for page in &mut pages {
            let bytes = r.read_bytes()?;
            if bytes.len() != PAGE_BYTES {
                return Err(Error::Config {
                    at: String::from(CLASS_NAME),
                    message: String::from("a snapshot page is not 32 bytes"),
                });
            }
            page.copy_from_slice(bytes);
        }
        let protection = r.read_bytes()?.to_vec();
        let counter_written = r.read_bool()?;
        let buffer = r.read_bytes()?.to_vec();
        let secret_s = r.read_bytes()?.to_vec();
        let s_from_ecdh = r.read_bool()?;
        let phase = Phase::from_code(r.read_u8()?);
        let rx = r.read_bytes()?.to_vec();
        let tx = r.read_bytes()?.to_vec();
        let tx_pos = r.read_u64()?;
        let busy = r.read_bool()?;
        let busy_until = r.read_u64()?;
        {
            let mut state = self.shared.state.lock();
            state.stream.load(r)?;
            state.ticks = ticks;
            state.pages = pages;
            if protection.len() == PAGES {
                state.protection.copy_from_slice(&protection);
            }
            state.counter_written = counter_written;
            // Untrusted input: bound what a frame can hold.
            state.buffer = buffer;
            state.buffer.truncate(MAX_BUFFER);
            if secret_s.len() == 32 {
                state.secret_s.copy_from_slice(&secret_s);
            }
            state.s_from_ecdh = s_from_ecdh;
            state.phase = phase;
            state.rx = rx;
            state.rx.truncate(MAX_FRAME);
            state.tx = tx;
            state.tx_pos = usize::try_from(tx_pos)
                .unwrap_or(usize::MAX)
                .min(state.tx.len());
            state.busy = busy;
            state.busy_until = busy_until;
            self.shared.publish(&state);
        }
        let bits = SlaveWiresState::read(r)?;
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
                        "a DS28C36B drives only `{}` and `{}`, and only ever low (open drain); \
                         its GPIO pins are not modelled",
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

    /// Yes: every command has a busy time the host polls through.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        Ds28c36::advance_to(self, tick);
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

impl Instance for Ds28c36 {}

/// The `maxim.ds28c36` device class.
pub static DS28C36_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Analog Devices (Maxim) DS28C36B secure authenticator on I2C, as Coldcard drives \
              it: pages and one-way protections, HMAC page auth, encrypted read and write, P-256 \
              keygen and ECDSA-authorised ECDH",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; mixed with this instance's path at realize",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "initial EEPROM, pages 0-28 end to end; absent means a blank part",
        },
        PropertySpec {
            name: "protection",
            kind: ValueKind::Media,
            required: false,
            summary: "initial protection bytes, one per page 0-28 (default all zero)",
        },
        PropertySpec {
            name: "rom-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "the 8-byte ROM ID, first page-28 byte most significant (default minted)",
        },
        PropertySpec {
            name: "exec-scale",
            kind: ValueKind::Uint,
            required: false,
            summary: "multiplier on the busy times, for a domain that is not 1 MHz",
        },
        PropertySpec {
            name: "drive",
            kind: ValueKind::Str,
            required: false,
            summary: "host medium slot holding the whole part, read at construction and written \
                      back at the end of a run",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named I2C bus to hang off, for a transactional link",
        },
    ],
    construct: |props| Ok(Box::new(Ds28c36::new(props)?)),
};

/// Add [`DS28C36_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&DS28C36_CLASS)
}

/// Bind [`DS28C36_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ds28c36::new(props)?)))
}

/// What the validator should know about `maxim.ds28c36`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("protection", ValueKind::Media))
        .prop(PropSchema::new("rom-id", ValueKind::Uint))
        .prop(PropSchema::new("exec-scale", ValueKind::Uint))
        .prop(PropSchema::new("drive", ValueKind::Str))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}
