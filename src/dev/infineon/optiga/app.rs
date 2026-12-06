//! The application layer: the data and key store, its access conditions, and
//! the command set (SRM "OPTIGA Trust M External Interface", "Commands", and
//! "OPTIGA Trust M Data Structures").
//!
//! [`App::execute`] takes one command APDU and answers one response APDU. It
//! is a pure function of the store, the volatile application context and the
//! byte stream everything random comes from; the transport below it decides
//! nothing about what a command means.

use alloc::collections::BTreeMap;
use alloc::vec;
use alloc::vec::Vec;

use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher, Cmac};
use purecrypto::ec::ecdh::EcdhPrivateKey;
use purecrypto::ec::ecdsa::{EcdsaPrivateKey, EcdsaPublicKey, Signature};
use purecrypto::hash::{Digest, Hmac, Sha256, Sha384, Sha512};

use super::link::{fixed, p_hash, read_list, write_list};
use crate::core::entropy::EntropyMeter;
use crate::core::error::Result;
use crate::core::rand::Stream;
use crate::core::state::{Sink, Source};

/// A failed command's Last Error Code (SRM Table 17).
pub(super) type Code = u8;
type R<T> = core::result::Result<T, Code>;

/// SRM Table 17, "Error Codes".
pub mod err {
    /// Invalid OID.
    pub const INVALID_OID: u8 = 0x01;
    /// Invalid Param field in command.
    pub const INVALID_PARAM: u8 = 0x03;
    /// Invalid Length field in command.
    pub const INVALID_LENGTH: u8 = 0x04;
    /// Invalid parameter in command data field.
    pub const INVALID_DATA: u8 = 0x05;
    /// Access conditions are not satisfied.
    pub const ACCESS: u8 = 0x07;
    /// Offset plus length exceeds the data object's maximum length.
    pub const BOUNDARY: u8 = 0x08;
    /// Metadata truncation error.
    pub const METADATA: u8 = 0x09;
    /// Invalid command field.
    pub const INVALID_COMMAND: u8 = 0x0a;
    /// Command or message out of sequence.
    pub const SEQUENCE: u8 = 0x0b;
    /// Command not available (application closed).
    pub const NOT_AVAILABLE: u8 = 0x0c;
    /// Insufficient buffer / memory.
    pub const MEMORY: u8 = 0x0d;
    /// Counter threshold limit exceeded.
    pub const COUNTER: u8 = 0x0e;
    /// Unsupported parameters.
    pub const UNSUPPORTED: u8 = 0x25;
    /// Unsupported certificate.
    pub const CERTIFICATE: u8 = 0x2a;
    /// Signature verification failure.
    pub const SIGNATURE: u8 = 0x2c;
    /// Session random comparison failure or HMAC verification failure.
    pub const AUTHORIZATION: u8 = 0x2f;
}

/// Command codes, without the "flush the Last Error Code" bit (SRM Table 14).
pub mod cmd {
    /// `GetDataObject`: read a data object or its metadata.
    pub const GET_DATA_OBJECT: u8 = 0x01;
    /// `SetDataObject`: write, erase & write, count, or write metadata.
    pub const SET_DATA_OBJECT: u8 = 0x02;
    /// `SetObjectProtected`: a manifest-driven protected update (not modelled).
    pub const SET_OBJECT_PROTECTED: u8 = 0x03;
    /// `GetRandom`: random bytes, returned or kept in a session context.
    pub const GET_RANDOM: u8 = 0x0c;
    /// `EncryptSym` (V3): AES modes, CMAC and HMAC.
    pub const ENCRYPT_SYM: u8 = 0x14;
    /// `DecryptSym` (V3): AES modes and HMAC verification.
    pub const DECRYPT_SYM: u8 = 0x15;
    /// `EncryptAsym`: RSA encryption (not modelled).
    pub const ENCRYPT_ASYM: u8 = 0x1e;
    /// `DecryptAsym`: RSA decryption (not modelled).
    pub const DECRYPT_ASYM: u8 = 0x1f;
    /// `CalcHash`: SHA-256 over supplied data or a data object.
    pub const CALC_HASH: u8 = 0x30;
    /// `CalcSign`: ECDSA over a supplied digest.
    pub const CALC_SIGN: u8 = 0x31;
    /// `VerifySign`: check an ECDSA signature over a digest.
    pub const VERIFY_SIGN: u8 = 0x32;
    /// `CalcSSec`: ECDH shared secret.
    pub const CALC_SSEC: u8 = 0x33;
    /// `DeriveKey`: TLS PRF or HKDF from a shared secret.
    pub const DERIVE_KEY: u8 = 0x34;
    /// `GenKeyPair`: a new ECC key pair.
    pub const GEN_KEY_PAIR: u8 = 0x38;
    /// `GenSymKey` (V3): a new AES key.
    pub const GEN_SYM_KEY: u8 = 0x39;
    /// `OpenApplication`: open (or restore) the application context.
    pub const OPEN_APPLICATION: u8 = 0x70;
    /// `CloseApplication`: close, optionally hibernating the context.
    pub const CLOSE_APPLICATION: u8 = 0x71;
    /// Set in `Cmd`: flush the Last Error Code first (SRM Table 15, note 3).
    pub const FLUSH_ERROR: u8 = 0x80;
}

/// The well-known OIDs (SRM Tables 46 – 48).
pub mod oid {
    /// Global Life Cycle Status (LcsG).
    pub const LCS_G: u16 = 0xe0c0;
    /// Global Security Status.
    pub const SECURITY_STATUS_G: u16 = 0xe0c1;
    /// Coprocessor UID, 27 bytes (SRM Table 54).
    pub const UID: u16 = 0xe0c2;
    /// Sleep Mode Activation Delay, in ms.
    pub const SLEEP_DELAY: u16 = 0xe0c3;
    /// Current limitation, in mA.
    pub const CURRENT_LIMIT: u16 = 0xe0c4;
    /// Security Event Counter.
    pub const SEC: u16 = 0xe0c5;
    /// Maximum Com Buffer Size.
    pub const MAX_COM_BUFFER: u16 = 0xe0c6;
    /// Security Monitor Configurations (V3).
    pub const SECURITY_MONITOR: u16 = 0xe0c9;
    /// Public Key Certificate 1, for the device key.
    pub const DEVICE_CERT: u16 = 0xe0e0;
    /// Device Private ECC Key 1.
    pub const DEVICE_KEY: u16 = 0xe0f0;
    /// The first session context.
    pub const SESSION_FIRST: u16 = 0xe100;
    /// The last session context.
    pub const SESSION_LAST: u16 = 0xe103;
    /// Monotonic Counter 1; counters 2 – 4 follow it.
    pub const COUNTER_FIRST: u16 = 0xe120;
    /// The Shared Platform Binding Secret the Shielded Connection keys from.
    pub const PLATFORM_BINDING: u16 = 0xe140;
    /// Device Symmetric Key 1 (V3).
    pub const SYM_KEY: u16 = 0xe200;
    /// The application's Life Cycle Status (LcsA).
    pub const LCS_A: u16 = 0xf1c0;
    /// The application's Security Status.
    pub const SECURITY_STATUS_A: u16 = 0xf1c1;
    /// Last Error Code: cleared on read.
    pub const LAST_ERROR: u16 = 0xf1c2;
}

/// Life cycle states (SRM Table 52).
pub mod lcs {
    /// Creation (cr).
    pub const CREATION: u8 = 0x01;
    /// Initialization (in).
    pub const INITIALIZATION: u8 = 0x03;
    /// Operational (op).
    pub const OPERATIONAL: u8 = 0x07;
    /// Termination (te).
    pub const TERMINATION: u8 = 0x0f;
}

/// Data Object Types (SRM Table 45).
pub mod dtype {
    /// Byte string.
    pub const BSTR: u8 = 0x00;
    /// Up-counter: value then threshold, four bytes each.
    pub const UPCTR: u8 = 0x01;
    /// Trust anchor.
    pub const TA: u8 = 0x11;
    /// Device identity.
    pub const DEVCERT: u8 = 0x12;
    /// Pre-shared secret, for derivation and MACs.
    pub const PRESSEC: u8 = 0x21;
    /// Platform binding secret, for the Shielded Connection.
    pub const PTFBIND: u8 = 0x22;
    /// Protected update secret.
    pub const UPDATSEC: u8 = 0x23;
    /// Authorization reference, for HMAC authorization into an `Auto` state.
    pub const AUTOREF: u8 = 0x31;
}

/// Algorithm identifiers (SRM Table 35).
pub mod algo {
    /// ECC on NIST P-256.
    pub const ECC_P256: u8 = 0x03;
    /// AES with a 128-bit key.
    pub const AES128: u8 = 0x81;
    /// AES with a 192-bit key.
    pub const AES192: u8 = 0x82;
    /// AES with a 256-bit key.
    pub const AES256: u8 = 0x83;
    /// SHA-256.
    pub const SHA256: u8 = 0xe2;
}

/// Key usage identifiers (SRM Table 36).
pub mod usage {
    /// Authentication.
    pub const AUTH: u8 = 0x01;
    /// Encryption, decryption, key transport.
    pub const ENC: u8 = 0x02;
    /// Signature calculation and verification.
    pub const SIGN: u8 = 0x10;
    /// Key agreement.
    pub const KEY_AGREE: u8 = 0x20;
}

/// The Unique Application Identifier `OpenApplication` names (SRM Table 56):
/// RID `D2 76 00 00 04` and PIX `"GenAuthAppl"`.
pub const APPLICATION_ID: [u8; 16] = *b"\xd2\x76\x00\x00\x04GenAuthAppl";

/// Maximum Com Buffer Size, the default of `0xE0C6`.
pub const MAX_COM_BUFFER: u16 = 0x0615;

/// The most metadata one object may carry (SRM Table 50, note 5).
const MAX_METADATA: usize = 44;

/// The most a hash or MAC sequence accumulates before it is refused. The part
/// keeps a running digest; this model keeps the message, so the snapshot
/// needs nothing from the hash implementation's internals, and a cap stops a
/// guest growing it without bound.
const MAX_SEQUENCE: usize = 1 << 20;

/// Which member of the family this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    /// OPTIGA Trust M V1 (SLS32AIA010MH/MS): no symmetric commands, no
    /// `Auto` states, no HKDF and no SHA-384/512 PRF.
    V1,
    /// OPTIGA Trust M V3 (SLS32AIA010ML/MK and the "Express" parts).
    V3,
}

impl Version {
    /// The name a machine file uses.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Version::V1 => "v1",
            Version::V3 => "v3",
        }
    }

    /// Parse the name a machine file uses.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Version> {
        match name {
            "v1" => Some(Version::V1),
            "v3" => Some(Version::V3),
            _ => None,
        }
    }
}

/// How the metadata of an object is shaped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    /// A data object: maximum and used size (`C4`, `C5`).
    Data,
    /// A fixed-size system register (`0xE0C0` – `0xE0C6`, `0xF1C0` – `0xF1C2`):
    /// maximum size only.
    Fixed,
    /// A key container: no sizes, and never readable or writable as data.
    Key,
}

impl Kind {
    fn code(self) -> u8 {
        match self {
            Kind::Data => 0,
            Kind::Fixed => 1,
            Kind::Key => 2,
        }
    }

    fn from_code(code: u8) -> Kind {
        match code {
            1 => Kind::Fixed,
            2 => Kind::Key,
            _ => Kind::Data,
        }
    }
}

/// One data or key object and its metadata (SRM Table 49).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Obj {
    pub kind: Kind,
    /// The used bytes of a data object, or a key container's key.
    pub data: Vec<u8>,
    /// `C4`.
    pub max: u16,
    /// `C0`, LcsO. Absent means operational and unchangeable.
    pub lcso: Option<u8>,
    /// `C1`.
    pub version: Option<u16>,
    /// `D0`, `D1`, `D3`, `D8`: absent means NEV.
    pub change: Option<Vec<u8>>,
    pub read: Option<Vec<u8>>,
    pub exe: Option<Vec<u8>>,
    pub mupd: Option<Vec<u8>>,
    /// `E0`.
    pub algo: Option<u8>,
    /// `E1`.
    pub usage: Option<u8>,
    /// `E8`.
    pub dtype: Option<u8>,
    /// `F0`.
    pub reset_type: Option<u8>,
}

/// `ALW`.
const ALW: &[u8] = &[0x00];
/// `NEV`.
const NEV: &[u8] = &[0xff];
/// `LcsO < op`.
const LCSO_LT_OP: &[u8] = &[0xe1, 0xfc, lcs::OPERATIONAL];

impl Obj {
    fn data(max: u16, lcso: u8, change: &[u8], read: &[u8], exe: Option<&[u8]>) -> Obj {
        Obj {
            kind: Kind::Data,
            data: Vec::new(),
            max,
            lcso: Some(lcso),
            version: None,
            change: Some(change.to_vec()),
            read: Some(read.to_vec()),
            exe: exe.map(<[u8]>::to_vec),
            mupd: None,
            algo: None,
            usage: None,
            dtype: None,
            reset_type: None,
        }
    }

    fn fixed(value: &[u8], change: Option<&[u8]>) -> Obj {
        Obj {
            kind: Kind::Fixed,
            data: value.to_vec(),
            max: value.len() as u16,
            lcso: None,
            version: None,
            change: change.map(<[u8]>::to_vec),
            read: Some(ALW.to_vec()),
            exe: None,
            mupd: None,
            algo: None,
            usage: None,
            dtype: None,
            reset_type: None,
        }
    }

    fn key(change: &[u8]) -> Obj {
        Obj {
            kind: Kind::Key,
            data: Vec::new(),
            max: 0,
            lcso: Some(lcs::CREATION),
            version: None,
            change: Some(change.to_vec()),
            read: None,
            exe: Some(ALW.to_vec()),
            mupd: None,
            algo: None,
            usage: None,
            dtype: None,
            reset_type: None,
        }
    }

    fn typed(mut self, t: u8) -> Obj {
        self.dtype = Some(t);
        self
    }

    /// The metadata TLV, `20 L …`, in the order a real part lists it (the
    /// object dump Infineon publishes in `optiga-trust-m-overview`).
    pub(super) fn metadata(&self) -> Vec<u8> {
        let mut m = Vec::new();
        let mut tlv = |tag: u8, value: &[u8]| {
            m.push(tag);
            m.push(value.len() as u8);
            m.extend_from_slice(value);
        };
        if let Some(l) = self.lcso {
            tlv(0xc0, &[l]);
        }
        if let Some(v) = self.version {
            tlv(0xc1, &v.to_be_bytes());
        }
        match self.kind {
            Kind::Data => {
                tlv(0xc4, &minimal(self.max));
                tlv(0xc5, &minimal(self.data.len() as u16));
            }
            Kind::Fixed => tlv(0xc4, &minimal(self.max)),
            Kind::Key => {}
        }
        for (tag, ac) in [
            (0xd0, &self.change),
            (0xd1, &self.read),
            (0xd3, &self.exe),
            (0xd8, &self.mupd),
        ] {
            if let Some(ac) = ac {
                tlv(tag, ac);
            }
        }
        for (tag, v) in [
            (0xe0, self.algo),
            (0xe1, self.usage),
            (0xe8, self.dtype),
            (0xf0, self.reset_type),
        ] {
            if let Some(v) = v {
                tlv(tag, &[v]);
            }
        }
        let mut out = vec![0x20, m.len() as u8];
        out.extend_from_slice(&m);
        out
    }
}

/// A size, in as few big-endian bytes as it takes (`C4 01 8C`, `C4 02 06 C0`).
fn minimal(v: u16) -> Vec<u8> {
    if v < 0x100 {
        vec![v as u8]
    } else {
        v.to_be_bytes().to_vec()
    }
}

/// A session context (`0xE100` – `0xE103`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub(super) enum Sess {
    #[default]
    Empty,
    /// A P-256 private key `GenKeyPair` left here, and its key usage.
    Key([u8; 32], u8),
    /// A shared secret from `CalcSSec` or `DeriveKey`.
    Secret(Vec<u8>),
    /// A random value from `GetRandom` (prepended data ‖ random), for a
    /// pre-master secret or an authorization challenge.
    Random(Vec<u8>),
}

/// A symmetric `EncryptSym`/`DecryptSym` sequence in progress.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Sym {
    cmd: u8,
    mode: u8,
    key: Vec<u8>,
    /// The message so far, for a MAC mode.
    msg: Vec<u8>,
    /// The chaining value, for CBC.
    iv: [u8; 16],
}

/// The application context `CloseApplication` (hibernate) saves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Saved {
    handle: [u8; 8],
    sessions: [Sess; 4],
    auto: Vec<u16>,
    security_status: u8,
}

/// How a command arrived (presentation layer, §6 of the IFX I2C spec).
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Ctx {
    /// `PCTR.PRESENCE` was set: the presentation layer is in use.
    pub presence: bool,
    /// The Shielded Connection is established.
    pub session: bool,
    /// The command was protected.
    pub cmd: bool,
    /// The response will be protected.
    pub resp: bool,
}

/// The access types of SRM "Access Conditions".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Access {
    Read,
    Change,
    Exe,
}

/// The application: store and context.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct App {
    pub version: Version,
    pub objects: BTreeMap<u16, Obj>,
    /// Whether `OpenApplication` has run since reset.
    pub open: bool,
    pub sessions: [Sess; 4],
    /// The OIDs whose `Auto` state is achieved, at most four (SRM ACs).
    pub auto: Vec<u16>,
    pub last_error: u8,
    /// A running `CalcHash` sequence: the message so far.
    pub hash: Option<Vec<u8>>,
    pub sym: Option<Sym>,
    pub saved: Option<Saved>,
}

/// Map an OID to its session slot.
fn session_index(oid: u16) -> Option<usize> {
    (oid::SESSION_FIRST..=oid::SESSION_LAST)
        .contains(&oid)
        .then(|| usize::from(oid - oid::SESSION_FIRST))
}

/// Split InData into its TLVs (`tag`, two-byte length, value).
fn tlvs(mut data: &[u8]) -> R<Vec<(u8, &[u8])>> {
    let mut out = Vec::new();
    while !data.is_empty() {
        if data.len() < 3 {
            return Err(err::INVALID_LENGTH);
        }
        let len = usize::from(u16::from_be_bytes([data[1], data[2]]));
        if data.len() < 3 + len {
            return Err(err::INVALID_LENGTH);
        }
        out.push((data[0], &data[3..3 + len]));
        data = &data[3 + len..];
    }
    Ok(out)
}

fn find<'a>(t: &[(u8, &'a [u8])], tag: u8) -> Option<&'a [u8]> {
    t.iter().find(|(g, _)| *g == tag).map(|(_, v)| *v)
}

fn oid_of(v: &[u8]) -> R<u16> {
    if v.len() != 2 {
        return Err(err::INVALID_LENGTH);
    }
    Ok(u16::from_be_bytes([v[0], v[1]]))
}

/// A TLV for a response, with the two-byte length the APDU uses.
fn out_tlv(out: &mut Vec<u8>, tag: u8, value: &[u8]) {
    out.push(tag);
    out.extend_from_slice(&(value.len() as u16).to_be_bytes());
    out.extend_from_slice(value);
}

/// Draw a P-256 private key: FIPS 186-4 B.4.2, candidates from the seeded
/// stream until one lands in `[1, n-1]`.
///
/// Returns the key and how many bytes it drew, rejected candidates included,
/// for the entropy meter.
pub(super) fn generate_private_key(stream: &mut Stream) -> ([u8; 32], u64) {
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

/// The public key of a P-256 private key, as a SEC1 uncompressed point.
pub(super) fn public_of(private: &[u8; 32]) -> Option<[u8; 65]> {
    EcdsaPrivateKey::from_bytes(private)
        .ok()
        .map(|k| k.public_key().to_sec1())
}

/// A public key the way the part encodes one: a DER BIT STRING around the
/// uncompressed point (SRM "ECC Public Key").
#[must_use]
pub fn public_key_der(sec1: &[u8; 65]) -> Vec<u8> {
    let mut out = vec![0x03, 0x42, 0x00];
    out.extend_from_slice(sec1);
    out
}

/// Take apart [`public_key_der`].
fn parse_public_key(der: &[u8]) -> R<EcdsaPublicKey> {
    if der.len() != 68 || der[0] != 0x03 || der[1] != 0x42 || der[2] != 0x00 {
        return Err(err::INVALID_DATA);
    }
    EcdsaPublicKey::from_sec1(&der[3..]).map_err(|_| err::INVALID_DATA)
}

/// One DER INTEGER: leading zeros dropped, a zero put back when the top bit
/// would read as a sign (SRM "ECDSA Signature").
pub(super) fn der_integer(v: &[u8]) -> Vec<u8> {
    let mut v = v;
    while v.len() > 1 && v[0] == 0 {
        v = &v[1..];
    }
    let pad = v[0] & 0x80 != 0;
    let mut out = vec![0x02, (v.len() + usize::from(pad)) as u8];
    if pad {
        out.push(0);
    }
    out.extend_from_slice(v);
    out
}

/// A signature the way the part encodes one: two DER INTEGERs, r then s, and
/// no SEQUENCE around them (SRM "ECDSA Signature").
#[must_use]
pub fn signature_der(sig: &[u8; 64]) -> Vec<u8> {
    let mut out = der_integer(&sig[..32]);
    out.extend_from_slice(&der_integer(&sig[32..]));
    out
}

/// Take apart [`signature_der`].
fn parse_signature(der: &[u8]) -> R<Signature> {
    let mut rest = der;
    let mut take = || -> R<[u8; 32]> {
        if rest.len() < 2 || rest[0] != 0x02 {
            return Err(err::INVALID_DATA);
        }
        let len = usize::from(rest[1]);
        if len == 0 || len > 33 || rest.len() < 2 + len {
            return Err(err::INVALID_DATA);
        }
        let mut v = &rest[2..2 + len];
        rest = &rest[2 + len..];
        while v.len() > 32 && v[0] == 0 {
            v = &v[1..];
        }
        if v.len() > 32 {
            return Err(err::INVALID_DATA);
        }
        let mut out = [0u8; 32];
        out[32 - v.len()..].copy_from_slice(v);
        Ok(out)
    };
    let r = take()?;
    let s = take()?;
    if !rest.is_empty() {
        return Err(err::INVALID_DATA);
    }
    Ok(Signature::from_components(&r, &s))
}

/// HKDF (RFC 5869) over HMAC-`D`.
fn hkdf<D: Digest>(salt: &[u8], ikm: &[u8], info: &[u8], out: &mut [u8]) {
    let prk = Hmac::<D>::mac(salt, ikm);
    let mut t: Vec<u8> = Vec::new();
    let mut filled = 0;
    let mut counter = 1u8;
    while filled < out.len() {
        let mut h = Hmac::<D>::new(prk.as_ref());
        h.update(&t);
        h.update(info);
        h.update(&[counter]);
        t = h.finalize().as_ref().to_vec();
        let take = (out.len() - filled).min(t.len());
        out[filled..filled + take].copy_from_slice(&t[..take]);
        filled += take;
        counter = counter.wrapping_add(1);
    }
}

fn hmac(mode: u8, key: &[u8], msg: &[u8]) -> R<Vec<u8>> {
    Ok(match mode {
        0x20 => Hmac::<Sha256>::mac(key, msg).as_ref().to_vec(),
        0x21 => Hmac::<Sha384>::mac(key, msg).as_ref().to_vec(),
        0x22 => Hmac::<Sha512>::mac(key, msg).as_ref().to_vec(),
        _ => return Err(err::INVALID_PARAM),
    })
}

/// One AES block operation with a key of any of the three sizes.
fn aes_block(key: &[u8], decrypt: bool, block: &mut [u8; 16]) -> R<()> {
    macro_rules! go {
        ($c:ty, $n:literal) => {{
            let mut k = [0u8; $n];
            k.copy_from_slice(key);
            let c = <$c>::new(&k);
            if decrypt {
                c.decrypt_block(block)
            } else {
                c.encrypt_block(block)
            }
        }};
    }
    match key.len() {
        16 => go!(Aes128, 16),
        24 => go!(Aes192, 24),
        32 => go!(Aes256, 32),
        _ => return Err(err::INVALID_DATA),
    }
    Ok(())
}

fn cmac(key: &[u8], msg: &[u8]) -> R<[u8; 16]> {
    macro_rules! go {
        ($c:ty, $n:literal) => {{
            let mut k = [0u8; $n];
            k.copy_from_slice(key);
            let mut m = Cmac::new(<$c>::new(&k));
            m.update(msg);
            m.finalize()
        }};
    }
    Ok(match key.len() {
        16 => go!(Aes128, 16),
        24 => go!(Aes192, 24),
        32 => go!(Aes256, 32),
        _ => return Err(err::INVALID_DATA),
    })
}

/// The symmetric modes (SRM Table 41).
mod mode {
    pub(super) const ECB: u8 = 0x08;
    pub(super) const CBC: u8 = 0x09;
    pub(super) const CBC_MAC: u8 = 0x0a;
    pub(super) const CMAC: u8 = 0x0b;
    pub(super) fn is_hmac(m: u8) -> bool {
        (0x20..=0x22).contains(&m)
    }
}

impl App {
    /// A factory-fresh part (SRM Tables 46 – 48, with the metadata Infineon's
    /// published object dump shows for a V3).
    pub(super) fn new(version: Version) -> App {
        let mut o = BTreeMap::new();
        let v3 = version == Version::V3;
        o.insert(oid::LCS_G, Obj::fixed(&[lcs::OPERATIONAL], Some(ALW)));
        o.insert(oid::SECURITY_STATUS_G, Obj::fixed(&[0x20], Some(ALW)));
        o.insert(oid::UID, Obj::fixed(&[0u8; 27], Some(NEV)));
        o.insert(oid::SLEEP_DELAY, Obj::fixed(&[0x14], Some(ALW)));
        o.insert(oid::CURRENT_LIMIT, Obj::fixed(&[0x06], Some(ALW)));
        o.insert(oid::SEC, Obj::fixed(&[0x00], Some(NEV)));
        o.insert(
            oid::MAX_COM_BUFFER,
            Obj::fixed(&MAX_COM_BUFFER.to_be_bytes(), None),
        );
        if v3 {
            let mut monitor = Obj::data(
                8,
                lcs::OPERATIONAL,
                &[0xe1, 0xfc, lcs::TERMINATION],
                ALW,
                Some(NEV),
            );
            monitor.data = vec![0x32, 0x00, 0x05, 0x01, 0, 0, 0, 0];
            o.insert(oid::SECURITY_MONITOR, monitor);
        }
        o.insert(oid::LCS_A, Obj::fixed(&[lcs::CREATION], Some(ALW)));
        o.insert(oid::SECURITY_STATUS_A, Obj::fixed(&[0x20], Some(ALW)));
        o.insert(oid::LAST_ERROR, Obj::fixed(&[0x00], Some(NEV)));

        // Certificates and trust anchors.
        o.insert(
            oid::DEVICE_CERT,
            Obj::data(0x6c0, lcs::CREATION, NEV, ALW, Some(ALW)).typed(dtype::DEVCERT),
        );
        for id in 0xe0e1..=0xe0e3 {
            o.insert(
                id,
                Obj::data(0x6c0, lcs::CREATION, LCSO_LT_OP, ALW, Some(ALW)).typed(dtype::DEVCERT),
            );
        }
        for id in [0xe0e8, 0xe0e9, 0xe0ef] {
            o.insert(
                id,
                Obj::data(0x4b0, lcs::CREATION, LCSO_LT_OP, ALW, Some(ALW)).typed(dtype::TA),
            );
        }
        // Keys.
        let mut device_key = Obj::key(NEV);
        device_key.algo = Some(algo::ECC_P256);
        device_key.usage = Some(usage::AUTH);
        o.insert(oid::DEVICE_KEY, device_key);
        for id in [0xe0f1, 0xe0f2, 0xe0f3, 0xe0fc, 0xe0fd] {
            o.insert(id, Obj::key(LCSO_LT_OP));
        }
        if v3 {
            o.insert(oid::SYM_KEY, Obj::key(NEV));
        }
        // Monotonic counters: value 0, threshold 0, until somebody sets one.
        for id in oid::COUNTER_FIRST..oid::COUNTER_FIRST + 4 {
            let mut c = Obj::data(8, lcs::CREATION, LCSO_LT_OP, ALW, Some(ALW)).typed(dtype::UPCTR);
            c.data = vec![0; 8];
            o.insert(id, c);
        }
        // The Platform Binding Secret: change "LcsO < op || Conf(0xE140)",
        // read "LcsO < op".
        let mut pbs = Obj::data(
            64,
            lcs::CREATION,
            &[0xe1, 0xfc, lcs::OPERATIONAL, 0xfe, 0x20, 0xe1, 0x40],
            LCSO_LT_OP,
            Some(ALW),
        )
        .typed(dtype::PTFBIND);
        pbs.data = vec![0; 64];
        o.insert(oid::PLATFORM_BINDING, pbs);
        // Arbitrary data objects: type 3 (140 bytes) and type 2 (1500).
        for id in 0xf1d0..=0xf1db {
            o.insert(id, Obj::data(140, lcs::CREATION, LCSO_LT_OP, ALW, None));
        }
        for id in [0xf1e0, 0xf1e1] {
            o.insert(id, Obj::data(1500, lcs::CREATION, LCSO_LT_OP, ALW, None));
        }
        App {
            version,
            objects: o,
            open: false,
            sessions: Default::default(),
            auto: Vec::new(),
            last_error: 0,
            hash: None,
            sym: None,
            saved: None,
        }
    }

    /// A warm or cold reset: every application closed and everything
    /// volatile gone (SRM "OpenApplication"). The store is NVM and stays; so
    /// does a hibernated context, which exists to survive exactly this.
    pub(super) fn reset(&mut self) {
        self.open = false;
        self.flush_context();
        self.last_error = 0;
        if let Some(o) = self.objects.get_mut(&oid::SECURITY_STATUS_G) {
            o.data = vec![0x20];
        }
    }

    fn flush_context(&mut self) {
        self.sessions = Default::default();
        self.auto.clear();
        self.hash = None;
        self.sym = None;
        if let Some(o) = self.objects.get_mut(&oid::SECURITY_STATUS_A) {
            o.data = vec![0x20];
        }
    }

    /// Run one command APDU (SRM Table 15) and answer its response APDU.
    pub(super) fn execute(
        &mut self,
        apdu: &[u8],
        ctx: Ctx,
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> Vec<u8> {
        let result = self.dispatch(apdu, ctx, stream, meter);
        match result {
            Ok(out) => {
                let mut resp = vec![0x00, 0x00];
                resp.extend_from_slice(&(out.len() as u16).to_be_bytes());
                resp.extend_from_slice(&out);
                resp
            }
            Err(code) => {
                // "If multiple commands happen to produce subsequent errors
                // then only the highest-numbered error code is stored."
                self.last_error = self.last_error.max(code);
                vec![0xff, 0x00, 0x00, 0x00]
            }
        }
    }

    fn dispatch(
        &mut self,
        apdu: &[u8],
        ctx: Ctx,
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> R<Vec<u8>> {
        if apdu.len() < 4 {
            return Err(err::INVALID_LENGTH);
        }
        let code = apdu[0];
        // Note 3: the flush "has priority over any further command
        // evaluation".
        if code & cmd::FLUSH_ERROR != 0 {
            self.last_error = 0;
        }
        let code = code & !cmd::FLUSH_ERROR;
        let param = apdu[1];
        let len = usize::from(u16::from_be_bytes([apdu[2], apdu[3]]));
        if apdu.len() != 4 + len {
            return Err(err::INVALID_LENGTH);
        }
        if len > usize::from(MAX_COM_BUFFER) {
            return Err(err::MEMORY);
        }
        let data = &apdu[4..];
        if !self.open && code != cmd::OPEN_APPLICATION {
            return Err(err::NOT_AVAILABLE);
        }
        let v3 = self.version == Version::V3;
        match code {
            cmd::OPEN_APPLICATION => self.open_application(param, data),
            cmd::CLOSE_APPLICATION => self.close_application(param, data, stream, meter),
            cmd::GET_DATA_OBJECT => self.get_data_object(param, data, ctx),
            cmd::SET_DATA_OBJECT => self.set_data_object(param, data, ctx),
            cmd::GET_RANDOM => self.get_random(param, data, stream, meter),
            cmd::CALC_HASH => self.calc_hash(param, data, ctx),
            cmd::CALC_SIGN => self.calc_sign(param, data, ctx, meter),
            cmd::VERIFY_SIGN => self.verify_sign(param, data),
            cmd::GEN_KEY_PAIR => self.gen_key_pair(param, data, ctx, stream, meter),
            cmd::CALC_SSEC => self.calc_ssec(param, data, ctx),
            cmd::DERIVE_KEY => self.derive_key(param, data, ctx),
            cmd::ENCRYPT_SYM | cmd::DECRYPT_SYM if v3 => self.sym(code, param, data, ctx),
            cmd::GEN_SYM_KEY if v3 => self.gen_sym_key(param, data, ctx, stream, meter),
            // SetObjectProtected, EncryptAsym and DecryptAsym exist on the
            // part and are not modelled: the module docs say so, and this is
            // where a guest finds out.
            _ => Err(err::INVALID_COMMAND),
        }
    }

    // -- access conditions --------------------------------------------------

    fn byte_of(&self, oid: u16, default: u8) -> u8 {
        self.objects
            .get(&oid)
            .and_then(|o| o.data.first().copied())
            .unwrap_or(default)
    }

    /// Evaluate one access condition expression (SRM Table "Access Condition
    /// Identifier and Operators"): ATs of simple conditions joined by `&&`,
    /// joined by `||`, left to right. Answers the linked counters to advance
    /// when access is granted, or `None`.
    fn eval(&self, expr: &[u8], lcso: u8, access: Access, ctx: Ctx) -> Option<Vec<u16>> {
        let compare = |op: u8, have: u8, want: u8| match op {
            0xfa => Some(have == want),
            0xfb => Some(have > want),
            0xfc => Some(have < want),
            _ => None,
        };
        let protected = match access {
            Access::Read => ctx.resp,
            Access::Change | Access::Exe => ctx.cmd,
        };
        let mut i = 0;
        let mut at = true;
        let mut lucs = Vec::new();
        while i < expr.len() {
            let id = expr[i];
            let arg = |n: usize| expr.get(i + 1..i + 1 + n);
            let (ok, used) = match id {
                0x00 => (true, 1),
                0xff => (false, 1),
                0xfd => {
                    i += 1;
                    continue;
                }
                0xfe => {
                    if at {
                        return Some(lucs);
                    }
                    at = true;
                    lucs.clear();
                    i += 1;
                    continue;
                }
                0x10 | 0x90 => {
                    let v = arg(1)?[0];
                    let which = if id == 0x10 {
                        oid::SECURITY_STATUS_G
                    } else {
                        oid::SECURITY_STATUS_A
                    };
                    (self.byte_of(which, 0) & v == v, 2)
                }
                0x20 | 0x21 => {
                    let a = arg(2)?;
                    let key = u16::from_be_bytes([a[0], a[1]]);
                    // Conf/Int with the binding secret: the Shielded
                    // Connection keyed from it is up, and this direction of
                    // the exchange went through it.
                    (key == oid::PLATFORM_BINDING && ctx.session && protected, 3)
                }
                0x23 => {
                    let a = arg(2)?;
                    let x = u16::from_be_bytes([a[0], a[1]]);
                    (self.auto.contains(&x), 3)
                }
                0x40 => {
                    let a = arg(2)?;
                    let x = u16::from_be_bytes([a[0], a[1]]);
                    let ok = self.counter(x).is_some_and(|(v, t)| v < t);
                    if ok {
                        lucs.push(x);
                    }
                    (ok, 3)
                }
                0x70 | 0xe0 | 0xe1 => {
                    let a = arg(2)?;
                    let have = match id {
                        0x70 => self.byte_of(oid::LCS_G, lcs::OPERATIONAL),
                        0xe0 => self.byte_of(oid::LCS_A, lcs::CREATION),
                        _ => lcso,
                    };
                    (compare(a[0], have, a[1])?, 3)
                }
                _ => return None,
            };
            at &= ok;
            i += used;
        }
        at.then_some(lucs)
    }

    /// Check `access` to `oid` and, if granted, advance its linked counters.
    fn grant(&mut self, oid: u16, access: Access, ctx: Ctx) -> R<()> {
        let obj = self.objects.get(&oid).ok_or(err::INVALID_OID)?;
        let expr = match access {
            Access::Read => &obj.read,
            Access::Change => &obj.change,
            Access::Exe => &obj.exe,
        };
        // "In case the entry for an access condition is absent, the regarded
        // access condition is defined NEV."
        let Some(expr) = expr else {
            return Err(err::ACCESS);
        };
        let lcso = obj.lcso.unwrap_or(lcs::OPERATIONAL);
        let lucs = self.eval(expr, lcso, access, ctx).ok_or(err::ACCESS)?;
        for c in lucs {
            if let Some((v, t)) = self.counter(c) {
                self.set_counter(c, v.saturating_add(1).min(t));
            }
        }
        Ok(())
    }

    /// A counter object's value and threshold (SRM "Counter": value at
    /// offset 0–3, threshold at 4–7).
    fn counter(&self, oid: u16) -> Option<(u32, u32)> {
        let o = self.objects.get(&oid)?;
        if o.dtype != Some(dtype::UPCTR) || o.data.len() != 8 {
            return None;
        }
        let v = u32::from_be_bytes([o.data[0], o.data[1], o.data[2], o.data[3]]);
        let t = u32::from_be_bytes([o.data[4], o.data[5], o.data[6], o.data[7]]);
        Some((v, t))
    }

    fn set_counter(&mut self, oid: u16, v: u32) {
        if let Some(o) = self.objects.get_mut(&oid) {
            o.data[..4].copy_from_slice(&v.to_be_bytes());
        }
    }

    // -- the commands -------------------------------------------------------

    fn open_application(&mut self, param: u8, data: &[u8]) -> R<Vec<u8>> {
        if data.len() < APPLICATION_ID.len() || data[..16] != APPLICATION_ID {
            return Err(err::INVALID_DATA);
        }
        match param {
            0x00 => {
                if data.len() != 16 {
                    return Err(err::INVALID_LENGTH);
                }
                self.flush_context();
                self.saved = None;
                self.open = true;
                Ok(Vec::new())
            }
            0x01 => {
                // "In case an invalid context handle is used with the restore
                // function, the application context gets flushed and an error
                // gets returned."
                let saved = self.saved.take();
                self.flush_context();
                match saved {
                    Some(s) if data.len() == 24 && data[16..] == s.handle => {
                        self.sessions = s.sessions;
                        self.auto = s.auto;
                        if let Some(o) = self.objects.get_mut(&oid::SECURITY_STATUS_A) {
                            o.data = vec![s.security_status];
                        }
                        self.open = true;
                        Ok(Vec::new())
                    }
                    _ => Err(err::INVALID_DATA),
                }
            }
            _ => Err(err::INVALID_PARAM),
        }
    }

    fn close_application(
        &mut self,
        param: u8,
        data: &[u8],
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> R<Vec<u8>> {
        if !data.is_empty() {
            return Err(err::INVALID_LENGTH);
        }
        match param {
            0x00 => {
                self.flush_context();
                self.open = false;
                Ok(Vec::new())
            }
            0x01 => {
                // Hibernate (note 6: only while SEC is zero, which it always
                // is here — see the module docs on the Security Monitor).
                let mut handle = [0u8; 8];
                stream.fill(&mut handle);
                self.saved = Some(Saved {
                    handle,
                    sessions: core::mem::take(&mut self.sessions),
                    auto: core::mem::take(&mut self.auto),
                    security_status: self.byte_of(oid::SECURITY_STATUS_A, 0x20),
                });
                self.flush_context();
                self.open = false;
                meter.deliver(handle.len() as u64);
                Ok(handle.to_vec())
            }
            _ => Err(err::INVALID_PARAM),
        }
    }

    /// Look up a data object the Get/SetDataObject commands may name.
    fn data_object(&self, oid: u16) -> R<&Obj> {
        if session_index(oid).is_some() {
            return Err(err::INVALID_OID);
        }
        let o = self.objects.get(&oid).ok_or(err::INVALID_OID)?;
        if o.kind == Kind::Key {
            // "The GetDataObject, SetDataObject commands are not allowed for
            // the data part of the key object even if the metadata states the
            // access rights differently."
            return Err(err::ACCESS);
        }
        Ok(o)
    }

    fn get_data_object(&mut self, param: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        if data.len() < 2 {
            return Err(err::INVALID_LENGTH);
        }
        let id = u16::from_be_bytes([data[0], data[1]]);
        match param {
            0x00 => {
                let (offset, len) = match data.len() {
                    2 => (0, usize::MAX),
                    6 => (
                        usize::from(u16::from_be_bytes([data[2], data[3]])),
                        usize::from(u16::from_be_bytes([data[4], data[5]])),
                    ),
                    _ => return Err(err::INVALID_LENGTH),
                };
                if data.len() == 6 && len == 0 {
                    return Err(err::INVALID_LENGTH);
                }
                self.data_object(id)?;
                self.grant(id, Access::Read, ctx)?;
                if id == oid::LAST_ERROR {
                    // "The error code is cleared … after it is read."
                    let code = self.last_error;
                    self.last_error = 0;
                    return Ok(vec![code]);
                }
                let o = &self.objects[&id];
                if offset > o.data.len() {
                    return Err(err::BOUNDARY);
                }
                let end = offset.saturating_add(len).min(o.data.len());
                Ok(o.data[offset..end].to_vec())
            }
            0x01 => {
                if data.len() != 2 {
                    return Err(err::INVALID_LENGTH);
                }
                if session_index(id).is_some() {
                    return Err(err::INVALID_OID);
                }
                let o = self.objects.get(&id).ok_or(err::INVALID_OID)?;
                Ok(o.metadata())
            }
            _ => Err(err::INVALID_PARAM),
        }
    }

    fn set_data_object(&mut self, param: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        if data.len() < 4 {
            return Err(err::INVALID_LENGTH);
        }
        let id = u16::from_be_bytes([data[0], data[1]]);
        let offset = usize::from(u16::from_be_bytes([data[2], data[3]]));
        let body = &data[4..];
        // Metadata is writable on key objects too (that is how a key's
        // conditions are set); the data part is not.
        if param != 0x01 {
            self.data_object(id)?;
        }
        match param {
            0x00 | 0x40 => {
                if body.is_empty() {
                    return Err(err::INVALID_LENGTH);
                }
                let max = usize::from(self.objects[&id].max);
                if offset + body.len() > max {
                    return Err(err::BOUNDARY);
                }
                self.check_register_value(id, body)?;
                self.grant(id, Access::Change, ctx)?;
                let o = self.objects.get_mut(&id).expect("looked up above");
                match id {
                    oid::SECURITY_STATUS_G | oid::SECURITY_STATUS_A => {
                        // "It is only possible to reset an achieved security
                        // status": write clears what the data does not set,
                        // erase & write clears everything.
                        let old = o.data.first().copied().unwrap_or(0);
                        o.data = vec![if param == 0x40 { 0 } else { old & body[0] }];
                        return Ok(Vec::new());
                    }
                    _ => {}
                }
                if param == 0x40 {
                    o.data.clear();
                }
                if o.data.len() < offset + body.len() {
                    o.data.resize(offset + body.len(), 0);
                }
                o.data[offset..offset + body.len()].copy_from_slice(body);
                if param == 0x40 {
                    o.data.truncate(offset + body.len());
                }
                Ok(Vec::new())
            }
            0x01 => {
                if offset != 0 {
                    return Err(err::INVALID_DATA);
                }
                self.write_metadata(id, body, false)?;
                Ok(Vec::new())
            }
            0x02 => {
                // Count (notes 11 – 13): the offset is ignored, EXE governs.
                if body.len() != 1 || body[0] == 0 {
                    return Err(err::INVALID_DATA);
                }
                let (v, t) = self.counter(id).ok_or(err::INVALID_DATA)?;
                self.grant(id, Access::Exe, ctx)?;
                if v >= t {
                    return Err(err::COUNTER);
                }
                self.set_counter(id, v.saturating_add(u32::from(body[0])).min(t));
                Ok(Vec::new())
            }
            _ => Err(err::INVALID_PARAM),
        }
    }

    /// The value rules of the system registers (SRM Tables 51 – 52).
    fn check_register_value(&self, id: u16, body: &[u8]) -> R<()> {
        let one = || -> R<u8> {
            if body.len() == 1 {
                Ok(body[0])
            } else {
                Err(err::INVALID_LENGTH)
            }
        };
        match id {
            oid::LCS_G | oid::LCS_A => {
                // The four primary states "only progress in one direction".
                let v = one()?;
                let now = self.byte_of(id, lcs::CREATION);
                let valid = [
                    lcs::CREATION,
                    lcs::INITIALIZATION,
                    lcs::OPERATIONAL,
                    lcs::TERMINATION,
                ];
                if !valid.contains(&v) || v < now {
                    return Err(err::INVALID_DATA);
                }
            }
            oid::SLEEP_DELAY => {
                if !(20..=255).contains(&one()?) {
                    return Err(err::INVALID_DATA);
                }
            }
            oid::CURRENT_LIMIT => {
                if !(6..=15).contains(&one()?) {
                    return Err(err::INVALID_DATA);
                }
            }
            oid::SECURITY_STATUS_G | oid::SECURITY_STATUS_A => {
                one()?;
            }
            _ => {}
        }
        Ok(())
    }

    /// `SetDataObject` with Param = 1 (note 10), or provisioning when
    /// `factory` is set, which skips every rule but the format.
    pub(super) fn write_metadata(&mut self, id: u16, body: &[u8], factory: bool) -> R<()> {
        if session_index(id).is_some() {
            return Err(err::INVALID_OID);
        }
        let mut o = self.objects.get(&id).ok_or(err::INVALID_OID)?.clone();
        if body.len() < 2 || body[0] != 0x20 || usize::from(body[1]) != body.len() - 2 {
            return Err(err::METADATA);
        }
        let current = o.lcso.unwrap_or(lcs::OPERATIONAL);
        let frozen = current >= lcs::OPERATIONAL;
        let mut rest = &body[2..];
        while !rest.is_empty() {
            if rest.len() < 2 || rest.len() < 2 + usize::from(rest[1]) {
                return Err(err::METADATA);
            }
            let tag = rest[0];
            let value = &rest[2..2 + usize::from(rest[1])];
            rest = &rest[2 + usize::from(rest[1])..];
            let byte = || -> R<u8> {
                if value.len() == 1 {
                    Ok(value[0])
                } else {
                    Err(err::METADATA)
                }
            };
            // SRM Table 49's "Change" column, tag by tag.
            match tag {
                0xc0 => {
                    let v = byte()?;
                    let valid = [
                        lcs::CREATION,
                        lcs::INITIALIZATION,
                        lcs::OPERATIONAL,
                        lcs::TERMINATION,
                    ];
                    if !valid.contains(&v) {
                        return Err(err::INVALID_DATA);
                    }
                    if !factory && (o.lcso.is_none() || v < current) {
                        return Err(err::ACCESS);
                    }
                    o.lcso = Some(v);
                }
                0xc4 | 0xc5 if factory => {
                    let v = match value.len() {
                        1 => u16::from(value[0]),
                        2 => u16::from_be_bytes([value[0], value[1]]),
                        _ => return Err(err::METADATA),
                    };
                    if tag == 0xc4 {
                        o.max = v;
                    } else {
                        o.data.resize(usize::from(v), 0);
                    }
                }
                0xe0 if factory => o.algo = Some(byte()?),
                // "NEV" and "auto".
                0xc4 | 0xc5 | 0xe0 => return Err(err::ACCESS),
                _ => {
                    if !factory && frozen {
                        return Err(err::ACCESS);
                    }
                    match tag {
                        0xc1 => {
                            if value.len() != 2 {
                                return Err(err::METADATA);
                            }
                            o.version = Some(u16::from_be_bytes([value[0], value[1]]));
                        }
                        0xd0 => o.change = Some(value.to_vec()),
                        0xd1 => o.read = Some(value.to_vec()),
                        0xd3 => o.exe = Some(value.to_vec()),
                        0xd8 if self.version == Version::V3 => o.mupd = Some(value.to_vec()),
                        0xe1 => o.usage = Some(byte()?),
                        0xe8 => o.dtype = Some(byte()?),
                        0xf0 if self.version == Version::V3 => o.reset_type = Some(byte()?),
                        _ => return Err(err::INVALID_DATA),
                    }
                }
            }
        }
        if o.max < o.data.len() as u16 {
            o.max = o.data.len() as u16;
        }
        if o.metadata().len() - 2 > MAX_METADATA {
            return Err(err::MEMORY);
        }
        self.objects.insert(id, o);
        Ok(())
    }

    fn get_random(
        &mut self,
        param: u8,
        data: &[u8],
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> R<Vec<u8>> {
        if data.len() < 2 {
            return Err(err::INVALID_LENGTH);
        }
        let n = usize::from(u16::from_be_bytes([data[0], data[1]]));
        let session = if data.len() > 2 {
            if data.len() < 4 {
                return Err(err::INVALID_LENGTH);
            }
            let s =
                session_index(u16::from_be_bytes([data[2], data[3]])).ok_or(err::INVALID_OID)?;
            let t = tlvs(&data[4..])?;
            let prefix = find(&t, 0x41).ok_or(err::INVALID_DATA)?;
            Some((s, prefix.to_vec()))
        } else {
            None
        };
        match param {
            0x00 | 0x01 => {
                if !(8..=256).contains(&n) {
                    return Err(err::INVALID_DATA);
                }
                if session.is_some() && self.version == Version::V1 {
                    return Err(err::INVALID_DATA);
                }
                let mut random = vec![0u8; n];
                stream.fill(&mut random);
                if let Some((s, mut prefix)) = session {
                    if prefix.len() + n > 66 {
                        return Err(err::INVALID_DATA);
                    }
                    prefix.extend_from_slice(&random);
                    self.sessions[s] = Sess::Random(prefix);
                }
                meter.deliver(n as u64);
                Ok(random)
            }
            0x04 => {
                let (s, mut prefix) = session.ok_or(err::INVALID_DATA)?;
                if n == 0 || prefix.len() + n > 66 {
                    return Err(err::INVALID_DATA);
                }
                let mut random = vec![0u8; n];
                stream.fill(&mut random);
                prefix.extend_from_slice(&random);
                self.sessions[s] = Sess::Random(prefix);
                // The pre-master secret never leaves the part.
                meter.consume(n as u64);
                Ok(Vec::new())
            }
            _ => Err(err::INVALID_PARAM),
        }
    }

    fn calc_hash(&mut self, param: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        if param != algo::SHA256 {
            return Err(err::INVALID_PARAM);
        }
        let t = tlvs(data)?;
        let Some(&(tag, value)) = t.first() else {
            return Err(err::INVALID_LENGTH);
        };
        if t.len() > 1 {
            // Intermediate hash contexts (tags 0x06 and 0x07) are not
            // modelled: the context's format is the part's own.
            return Err(err::UNSUPPORTED);
        }
        if tag == 0x04 {
            self.hash = None;
            return Ok(Vec::new());
        }
        let y = tag & 0x0f;
        let message = match tag & 0xf0 {
            0x00 => value.to_vec(),
            0x10 => {
                if value.len() != 6 {
                    return Err(err::INVALID_LENGTH);
                }
                let id = u16::from_be_bytes([value[0], value[1]]);
                let offset = usize::from(u16::from_be_bytes([value[2], value[3]]));
                let len = usize::from(u16::from_be_bytes([value[4], value[5]]));
                self.data_object(id)?;
                self.grant(id, Access::Read, ctx)?;
                let o = &self.objects[&id];
                if offset + len > o.data.len() {
                    return Err(err::BOUNDARY);
                }
                o.data[offset..offset + len].to_vec()
            }
            _ => return Err(err::INVALID_DATA),
        };
        if y == 1 && message.is_empty() {
            return Err(err::INVALID_LENGTH);
        }
        let digest = |m: &[u8]| {
            let mut out = Vec::new();
            out_tlv(&mut out, 0x01, Sha256::digest(m).as_ref());
            out
        };
        match y {
            0 => {
                self.hash = Some(message);
                Ok(Vec::new())
            }
            1 => {
                self.hash = None;
                Ok(digest(&message))
            }
            2 | 3 | 5 => {
                let ctx_msg = self.hash.as_mut().ok_or(err::SEQUENCE)?;
                if ctx_msg.len() + message.len() > MAX_SEQUENCE {
                    self.hash = None;
                    return Err(err::MEMORY);
                }
                ctx_msg.extend_from_slice(&message);
                match y {
                    2 => Ok(Vec::new()),
                    3 => {
                        let m = self.hash.take().expect("present");
                        Ok(digest(&m))
                    }
                    _ => Ok(digest(ctx_msg)),
                }
            }
            _ => Err(err::INVALID_DATA),
        }
    }

    /// Find a P-256 private key by OID, a key container or a session, checking
    /// EXE and that its usage allows one of `allowed`.
    fn private_key(&mut self, id: u16, allowed: u8, ctx: Ctx) -> R<[u8; 32]> {
        if let Some(s) = session_index(id) {
            return match &self.sessions[s] {
                Sess::Key(k, u) if u & allowed != 0 || *u == 0 => Ok(*k),
                Sess::Key(..) => Err(err::ACCESS),
                _ => Err(err::INVALID_DATA),
            };
        }
        let o = self.objects.get(&id).ok_or(err::INVALID_OID)?;
        if o.kind != Kind::Key || id == oid::SYM_KEY {
            return Err(err::INVALID_OID);
        }
        if o.algo != Some(algo::ECC_P256) || o.data.len() != 32 {
            return Err(err::INVALID_DATA);
        }
        if let Some(u) = o.usage
            && u & allowed == 0
        {
            return Err(err::ACCESS);
        }
        let key = fixed::<32>(&o.data);
        self.grant(id, Access::Exe, ctx)?;
        Ok(key)
    }

    fn calc_sign(&mut self, param: u8, data: &[u8], ctx: Ctx, meter: &EntropyMeter) -> R<Vec<u8>> {
        if param != 0x11 {
            // RSASSA-PKCS1-v1.5 is not modelled (RSA keys are not).
            return Err(err::INVALID_PARAM);
        }
        let t = tlvs(data)?;
        let digest = find(&t, 0x01).ok_or(err::INVALID_DATA)?;
        let id = oid_of(find(&t, 0x03).ok_or(err::INVALID_DATA)?)?;
        // Note 62: ten bytes up to the length of the key.
        if !(10..=32).contains(&digest.len()) {
            return Err(err::INVALID_DATA);
        }
        let key = self.private_key(id, usage::SIGN | usage::AUTH, ctx)?;
        let key = EcdsaPrivateKey::from_bytes(&key).map_err(|_| err::INVALID_DATA)?;
        // RFC 6979: deterministic, so there is no nonce to record.
        let sig = key
            .sign_prehash::<Sha256>(digest)
            .map_err(|_| err::INVALID_DATA)?;
        // The part's `k` (see "The entropy meter" in the module docs).
        meter.consume(32);
        Ok(signature_der(&sig.to_bytes()))
    }

    fn verify_sign(&mut self, param: u8, data: &[u8]) -> R<Vec<u8>> {
        if param != 0x11 {
            return Err(err::INVALID_PARAM);
        }
        let t = tlvs(data)?;
        let digest = find(&t, 0x01).ok_or(err::INVALID_DATA)?;
        let sig = parse_signature(find(&t, 0x02).ok_or(err::INVALID_DATA)?)?;
        if digest.is_empty() || digest.len() > 64 {
            return Err(err::INVALID_DATA);
        }
        if find(&t, 0x04).is_some() {
            // Verifying against a certificate in a data object needs the
            // part's X.509 parser, which is not modelled.
            return Err(err::CERTIFICATE);
        }
        if find(&t, 0x05) != Some(&[algo::ECC_P256][..]) {
            return Err(err::INVALID_PARAM);
        }
        let key = parse_public_key(find(&t, 0x06).ok_or(err::INVALID_DATA)?)?;
        key.verify_prehash(digest, &sig)
            .map_err(|_| err::SIGNATURE)?;
        Ok(Vec::new())
    }

    fn gen_key_pair(
        &mut self,
        param: u8,
        data: &[u8],
        ctx: Ctx,
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> R<Vec<u8>> {
        if param != algo::ECC_P256 {
            // P-384, P-521, Brainpool and RSA exist on the part; only P-256
            // is modelled (purecrypto's fixed-curve path).
            return Err(err::INVALID_PARAM);
        }
        let t = tlvs(data)?;
        if find(&t, 0x07).is_some() {
            let (private, drawn) = generate_private_key(stream);
            let public = public_of(&private).ok_or(err::INVALID_DATA)?;
            // The key goes to the host; a rejected candidate stays inside.
            meter.record(32, drawn - 32);
            let mut out = Vec::new();
            let mut p = vec![0x04, 0x20];
            p.extend_from_slice(&private);
            out_tlv(&mut out, 0x01, &p);
            out_tlv(&mut out, 0x02, &public_key_der(&public));
            return Ok(out);
        }
        let id = oid_of(find(&t, 0x01).ok_or(err::INVALID_DATA)?)?;
        let key_usage = match find(&t, 0x02) {
            Some([u]) => Some(*u),
            Some(_) => return Err(err::INVALID_LENGTH),
            None => None,
        };
        if let Some(s) = session_index(id) {
            let (private, drawn) = generate_private_key(stream);
            let public = public_of(&private).ok_or(err::INVALID_DATA)?;
            meter.consume(drawn);
            self.sessions[s] = Sess::Key(private, key_usage.unwrap_or(0));
            let mut out = Vec::new();
            out_tlv(&mut out, 0x02, &public_key_der(&public));
            return Ok(out);
        }
        let o = self.objects.get(&id).ok_or(err::INVALID_OID)?;
        if o.kind != Kind::Key || id == oid::SYM_KEY || id == 0xe0fc || id == 0xe0fd {
            return Err(err::INVALID_OID);
        }
        self.grant(id, Access::Change, ctx)?;
        let (private, drawn) = generate_private_key(stream);
        let public = public_of(&private).ok_or(err::INVALID_DATA)?;
        meter.consume(drawn);
        let o = self.objects.get_mut(&id).expect("looked up above");
        o.data = private.to_vec();
        o.algo = Some(algo::ECC_P256);
        if key_usage.is_some() {
            o.usage = key_usage;
        }
        let mut out = Vec::new();
        out_tlv(&mut out, 0x02, &public_key_der(&public));
        Ok(out)
    }

    fn calc_ssec(&mut self, param: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        if param != 0x01 {
            return Err(err::INVALID_PARAM);
        }
        let t = tlvs(data)?;
        let id = oid_of(find(&t, 0x01).ok_or(err::INVALID_DATA)?)?;
        if find(&t, 0x05) != Some(&[algo::ECC_P256][..]) {
            return Err(err::INVALID_PARAM);
        }
        let peer = parse_public_key(find(&t, 0x06).ok_or(err::INVALID_DATA)?)?;
        let export = find(&t, 0x07).is_some();
        let target = match find(&t, 0x08) {
            Some(v) => Some(session_index(oid_of(v)?).ok_or(err::INVALID_OID)?),
            None => None,
        };
        if export == target.is_some() {
            return Err(err::INVALID_DATA);
        }
        let key = self.private_key(id, usage::KEY_AGREE, ctx)?;
        let key = EcdhPrivateKey::from_bytes(&key).map_err(|_| err::INVALID_DATA)?;
        let secret = key.diffie_hellman(&peer).map_err(|_| err::INVALID_DATA)?;
        match target {
            Some(s) => {
                self.sessions[s] = Sess::Secret(secret.to_vec());
                Ok(Vec::new())
            }
            None => Ok(secret.to_vec()),
        }
    }

    /// The secret a hash-based command keys itself from: a session holding a
    /// shared secret, or a data object of type `want` whose EXE is met.
    fn secret(&mut self, id: u16, want: u8, ctx: Ctx) -> R<(Vec<u8>, bool)> {
        if let Some(s) = session_index(id) {
            return match &self.sessions[s] {
                Sess::Secret(v) => Ok((v.clone(), true)),
                _ => Err(err::INVALID_DATA),
            };
        }
        let o = self.objects.get(&id).ok_or(err::INVALID_OID)?;
        if o.kind == Kind::Key {
            return Err(err::INVALID_OID);
        }
        // The SRM names the type each use wants (PRESSEC for derivation and
        // MACs, AUTOREF for authorization) without naming the error a wrong
        // one gets; "invalid parameter in data field" is this model's guess.
        if o.dtype != Some(want) || o.data.is_empty() || o.data.len() > 64 {
            return Err(err::INVALID_DATA);
        }
        let v = o.data.clone();
        self.grant(id, Access::Exe, ctx)?;
        Ok((v, false))
    }

    fn derive_key(&mut self, param: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        let hkdf_mode = matches!(param, 0x08..=0x0a);
        match param {
            0x01 => {}
            0x02 | 0x03 | 0x08..=0x0a if self.version == Version::V3 => {}
            _ => return Err(err::INVALID_PARAM),
        }
        let t = tlvs(data)?;
        let id = oid_of(find(&t, 0x01).ok_or(err::INVALID_DATA)?)?;
        let seed = find(&t, 0x02).unwrap_or(&[]);
        if seed.len() > 1024 || (!hkdf_mode && seed.len() < 8) {
            return Err(err::INVALID_DATA);
        }
        let len = usize::from(oid_of(find(&t, 0x03).ok_or(err::INVALID_DATA)?)?);
        let info = find(&t, 0x04).unwrap_or(&[]);
        if info.len() > 256 || (!hkdf_mode && !info.is_empty()) {
            return Err(err::INVALID_DATA);
        }
        let export = find(&t, 0x07).is_some();
        let target = match find(&t, 0x08) {
            Some(v) => Some(session_index(oid_of(v)?).ok_or(err::INVALID_OID)?),
            None => None,
        };
        if export == target.is_some() {
            return Err(err::INVALID_DATA);
        }
        // Note 88.
        let max = if target.is_some() {
            if self.version == Version::V1 { 48 } else { 66 }
        } else {
            256
        };
        if !(16..=max).contains(&len) {
            return Err(err::INVALID_DATA);
        }
        let (secret, from_session) = self.secret(id, dtype::PRESSEC, ctx)?;
        // "In case the shared secret from a session is used and the
        // presentation layer protection is enabled the command must be
        // protected."
        if from_session && ctx.presence && !ctx.cmd {
            return Err(err::ACCESS);
        }
        let mut out = vec![0u8; len];
        match param {
            // The host library sends no label ("RFU"): the derivation data is
            // the PRF's whole seed.
            0x01 => p_hash::<Sha256>(&secret, seed, &mut out),
            0x02 => p_hash::<Sha384>(&secret, seed, &mut out),
            0x03 => p_hash::<Sha512>(&secret, seed, &mut out),
            0x08 => hkdf::<Sha256>(seed, &secret, info, &mut out),
            0x09 => hkdf::<Sha384>(seed, &secret, info, &mut out),
            _ => hkdf::<Sha512>(seed, &secret, info, &mut out),
        }
        match target {
            Some(s) => {
                self.sessions[s] = Sess::Secret(out);
                Ok(Vec::new())
            }
            None => Ok(out),
        }
    }

    /// The AES key of `0xE200`, checking EXE.
    fn sym_key(&mut self, id: u16, ctx: Ctx) -> R<Vec<u8>> {
        let o = self.objects.get(&id).ok_or(err::INVALID_OID)?;
        if id != oid::SYM_KEY || o.data.is_empty() {
            return Err(err::INVALID_OID);
        }
        let k = o.data.clone();
        self.grant(id, Access::Exe, ctx)?;
        Ok(k)
    }

    /// `EncryptSym` and `DecryptSym` (V3).
    fn sym(&mut self, code: u8, mode: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        let decrypt = code == cmd::DECRYPT_SYM;
        if data.len() < 2 {
            return Err(err::INVALID_LENGTH);
        }
        let id = u16::from_be_bytes([data[0], data[1]]);
        if decrypt && mode::is_hmac(mode) {
            // DecryptSym note 4: "In case of verification failure, at any
            // execution state of the command, the auto(X) state for the
            // respective data object gets cleared." The host library's
            // `optiga_crypt_clear_auto_state` relies on exactly that: it
            // sends a verification that cannot succeed and ignores the answer.
            let r = self.verify_hmac(id, mode, &data[2..], ctx);
            if r.is_err() {
                self.auto.retain(|a| *a != id);
            }
            return r;
        }
        let t = tlvs(&data[2..])?;
        let Some(&(tag, msg)) = t.first() else {
            return Err(err::INVALID_LENGTH);
        };
        if tag > 0x03 {
            return Err(err::INVALID_DATA);
        }
        let y = tag;
        // Notes 2: the protection the presentation layer must have applied.
        if ctx.presence && ((!decrypt && !ctx.cmd) || (decrypt && !ctx.resp)) {
            return Err(err::ACCESS);
        }
        if decrypt && !matches!(mode, mode::ECB | mode::CBC) {
            // Note 33: of the MAC modes only HMAC decrypts (verifies).
            return Err(err::INVALID_PARAM);
        }
        if !mode::is_hmac(mode)
            && !matches!(mode, mode::ECB | mode::CBC | mode::CBC_MAC | mode::CMAC)
        {
            return Err(err::INVALID_PARAM);
        }
        let start = y == 0 || y == 1;
        let last = y == 1 || y == 3;
        if msg.is_empty() {
            return Err(err::INVALID_LENGTH);
        }
        if start {
            let key = if mode::is_hmac(mode) {
                self.secret(id, dtype::PRESSEC, ctx)?.0
            } else {
                self.sym_key(id, ctx)?
            };
            let iv = match find(&t, 0x41) {
                Some(v) if v.len() == 16 => fixed::<16>(v),
                Some(_) => return Err(err::INVALID_DATA),
                None if mode == mode::CBC => return Err(err::INVALID_DATA),
                None => [0u8; 16],
            };
            self.sym = Some(Sym {
                cmd: code,
                mode,
                key,
                msg: Vec::new(),
                iv,
            });
        }
        let Some(mut s) = self.sym.take() else {
            return Err(err::SEQUENCE);
        };
        if s.cmd != code || s.mode != mode {
            return Err(err::SEQUENCE);
        }
        let blocky = !mode::is_hmac(mode) && mode != mode::CMAC;
        if blocky && msg.len() % 16 != 0 {
            return Err(err::INVALID_LENGTH);
        }
        let mut out = Vec::new();
        match mode {
            mode::ECB | mode::CBC => {
                let mut result = Vec::with_capacity(msg.len());
                for chunk in msg.chunks(16) {
                    let mut b = fixed::<16>(chunk);
                    if mode == mode::CBC && !decrypt {
                        for (x, v) in b.iter_mut().zip(s.iv) {
                            *x ^= v;
                        }
                    }
                    aes_block(&s.key, decrypt, &mut b)?;
                    if mode == mode::CBC {
                        if decrypt {
                            for (x, v) in b.iter_mut().zip(s.iv) {
                                *x ^= v;
                            }
                            s.iv = fixed::<16>(chunk);
                        } else {
                            s.iv = b;
                        }
                    }
                    result.extend_from_slice(&b);
                }
                out_tlv(&mut out, 0x61, &result);
            }
            _ => {
                if s.msg.len() + msg.len() > MAX_SEQUENCE {
                    return Err(err::MEMORY);
                }
                s.msg.extend_from_slice(msg);
                if last {
                    let mac = match mode {
                        mode::CMAC => cmac(&s.key, &s.msg)?.to_vec(),
                        mode::CBC_MAC => {
                            // ISO 9797-1 MAC algorithm 1: CBC from a zero IV,
                            // the last block is the MAC.
                            let mut c = [0u8; 16];
                            for chunk in s.msg.chunks(16) {
                                for (x, v) in c.iter_mut().zip(chunk) {
                                    *x ^= v;
                                }
                                aes_block(&s.key, false, &mut c)?;
                            }
                            c.to_vec()
                        }
                        _ => hmac(mode, &s.key, &s.msg)?,
                    };
                    out_tlv(&mut out, 0x61, &mac);
                }
            }
        }
        if !last {
            self.sym = Some(s);
        }
        Ok(out)
    }

    /// `DecryptSym` in an HMAC mode: authorization (notes 4 and 40). The
    /// data is a session OID, then the input data the MAC covers:
    /// "(optional data ‖ random) stored in the respective session ‖ arbitrary
    /// data". The MAC is over that input data alone, the stored auth code
    /// included once: `optiga_crypt_hmac_verify` in Infineon's MIT host
    /// library (`include/optiga_crypt.h`) documents `input_data` as that
    /// concatenation, the host's MAC is over it, and SRM Figure 47 has
    /// "Calculate Auth code/MAC (UserSecret, Input data)". The key is an AUTOREF object. A match
    /// achieves `Auto(X)`; the caller clears it on any error. With no
    /// verification value at all it is the host library's "clear auto
    /// state", which only clears.
    fn verify_hmac(&mut self, id: u16, mode: u8, data: &[u8], ctx: Ctx) -> R<Vec<u8>> {
        let t = tlvs(data)?;
        let Some(&(y, msg)) = t.first() else {
            return Err(err::INVALID_LENGTH);
        };
        if y > 0x03 {
            return Err(err::INVALID_DATA);
        }
        // Notes 2: the response must be protected if the connection is.
        if ctx.presence && !ctx.resp {
            return Err(err::ACCESS);
        }
        // Note 40: only start and final is applicable.
        if y != 1 {
            return Err(err::SEQUENCE);
        }
        // Note 36: the data is never empty; it holds the session OID at least.
        if msg.len() < 2 {
            return Err(err::INVALID_LENGTH);
        }
        let s = session_index(u16::from_be_bytes([msg[0], msg[1]])).ok_or(err::INVALID_OID)?;
        let Some(expected) = find(&t, 0x43) else {
            self.auto.retain(|a| *a != id);
            return Ok(Vec::new());
        };
        // Note 40: "The random expires once used or by any verification
        // failure."
        // A session holding something else (a key pair, a shared secret)
        // is not a challenge, and refusing must not destroy it.
        if !matches!(self.sessions[s], Sess::Random(_)) {
            return Err(err::AUTHORIZATION);
        }
        let Sess::Random(challenge) = core::mem::take(&mut self.sessions[s]) else {
            unreachable!("checked just above");
        };
        let input = &msg[2..];
        if !input.starts_with(&challenge) {
            return Err(err::AUTHORIZATION);
        }
        let (key, _) = self.secret(id, dtype::AUTOREF, ctx)?;
        let mac = hmac(mode, &key, input)?;
        if mac != expected {
            return Err(err::AUTHORIZATION);
        }
        if !self.auto.contains(&id) {
            if self.auto.len() == 4 {
                self.auto.remove(0);
            }
            self.auto.push(id);
        }
        Ok(Vec::new())
    }

    fn gen_sym_key(
        &mut self,
        param: u8,
        data: &[u8],
        ctx: Ctx,
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> R<Vec<u8>> {
        let n = match param {
            algo::AES128 => 16,
            algo::AES192 => 24,
            algo::AES256 => 32,
            _ => return Err(err::INVALID_PARAM),
        };
        let t = tlvs(data)?;
        let mut key = vec![0u8; n];
        if find(&t, 0x07).is_some() {
            stream.fill(&mut key);
            meter.deliver(n as u64);
            let mut out = Vec::new();
            out_tlv(&mut out, 0x01, &key);
            return Ok(out);
        }
        let id = oid_of(find(&t, 0x01).ok_or(err::INVALID_DATA)?)?;
        if id != oid::SYM_KEY {
            return Err(err::INVALID_OID);
        }
        let key_usage = match find(&t, 0x02) {
            Some([u]) => Some(*u),
            Some(_) => return Err(err::INVALID_LENGTH),
            None => None,
        };
        self.grant(id, Access::Change, ctx)?;
        stream.fill(&mut key);
        meter.consume(n as u64);
        let o = self.objects.get_mut(&id).expect("granted above");
        o.data = key;
        o.algo = Some(param);
        if key_usage.is_some() {
            o.usage = key_usage;
        }
        Ok(Vec::new())
    }

    // -- snapshot -------------------------------------------------------------

    pub(super) fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_seq_len(self.objects.len() as u64)?;
        for (id, o) in &self.objects {
            w.write_u16(*id)?;
            w.write_u8(o.kind.code())?;
            w.write_bytes(&o.data)?;
            w.write_u16(o.max)?;
            write_opt(w, o.lcso.map(u32::from))?;
            write_opt(w, o.version.map(u32::from))?;
            for ac in [&o.change, &o.read, &o.exe, &o.mupd] {
                match ac {
                    Some(v) => {
                        w.write_bool(true)?;
                        w.write_bytes(v)?;
                    }
                    None => w.write_bool(false)?,
                }
            }
            for v in [o.algo, o.usage, o.dtype, o.reset_type] {
                write_opt(w, v.map(u32::from))?;
            }
        }
        w.write_bool(self.open)?;
        write_sessions(w, &self.sessions)?;
        write_oids(w, &self.auto)?;
        w.write_u8(self.last_error)?;
        match &self.hash {
            Some(m) => {
                w.write_bool(true)?;
                w.write_bytes(m)?;
            }
            None => w.write_bool(false)?,
        }
        match &self.sym {
            Some(s) => {
                w.write_bool(true)?;
                w.write_u8(s.cmd)?;
                w.write_u8(s.mode)?;
                w.write_bytes(&s.key)?;
                w.write_bytes(&s.msg)?;
                w.write_bytes(&s.iv)?;
            }
            None => w.write_bool(false)?,
        }
        match &self.saved {
            Some(s) => {
                w.write_bool(true)?;
                w.write_bytes(&s.handle)?;
                write_sessions(w, &s.sessions)?;
                write_oids(w, &s.auto)?;
                w.write_u8(s.security_status)
            }
            None => w.write_bool(false),
        }
    }

    pub(super) fn load<'a, R2: Source<'a> + ?Sized>(&mut self, r: &mut R2) -> Result<()> {
        let n = r.read_seq_len(4)?;
        let mut objects = BTreeMap::new();
        for _ in 0..n {
            let id = r.read_u16()?;
            let kind = Kind::from_code(r.read_u8()?);
            let data = r.read_bytes()?.to_vec();
            let max = r.read_u16()?;
            let lcso = read_opt(r)?.map(|v| v as u8);
            let version = read_opt(r)?.map(|v| v as u16);
            let mut acs: [Option<Vec<u8>>; 4] = Default::default();
            for ac in &mut acs {
                if r.read_bool()? {
                    *ac = Some(r.read_bytes()?.to_vec());
                }
            }
            let mut bytes = [None; 4];
            for b in &mut bytes {
                *b = read_opt(r)?.map(|v| v as u8);
            }
            let [change, read, exe, mupd] = acs;
            objects.insert(
                id,
                Obj {
                    kind,
                    data,
                    max,
                    lcso,
                    version,
                    change,
                    read,
                    exe,
                    mupd,
                    algo: bytes[0],
                    usage: bytes[1],
                    dtype: bytes[2],
                    reset_type: bytes[3],
                },
            );
        }
        self.objects = objects;
        self.open = r.read_bool()?;
        self.sessions = read_sessions(r)?;
        self.auto = read_oids(r)?;
        self.last_error = r.read_u8()?;
        self.hash = if r.read_bool()? {
            Some(r.read_bytes()?.to_vec())
        } else {
            None
        };
        self.sym = if r.read_bool()? {
            Some(Sym {
                cmd: r.read_u8()?,
                mode: r.read_u8()?,
                key: r.read_bytes()?.to_vec(),
                msg: r.read_bytes()?.to_vec(),
                iv: fixed::<16>(r.read_bytes()?),
            })
        } else {
            None
        };
        self.saved = if r.read_bool()? {
            Some(Saved {
                handle: fixed::<8>(r.read_bytes()?),
                sessions: read_sessions(r)?,
                auto: read_oids(r)?,
                security_status: r.read_u8()?,
            })
        } else {
            None
        };
        Ok(())
    }
}

fn write_opt<S: Sink + ?Sized>(w: &mut S, v: Option<u32>) -> Result<()> {
    match v {
        Some(v) => {
            w.write_bool(true)?;
            w.write_u32(v)
        }
        None => w.write_bool(false),
    }
}

fn read_opt<'a, R2: Source<'a> + ?Sized>(r: &mut R2) -> Result<Option<u32>> {
    Ok(if r.read_bool()? {
        Some(r.read_u32()?)
    } else {
        None
    })
}

fn write_oids<S: Sink + ?Sized>(w: &mut S, oids: &[u16]) -> Result<()> {
    w.write_seq_len(oids.len() as u64)?;
    for o in oids {
        w.write_u16(*o)?;
    }
    Ok(())
}

fn read_oids<'a, R2: Source<'a> + ?Sized>(r: &mut R2) -> Result<Vec<u16>> {
    let n = r.read_seq_len(2)?;
    let mut out = Vec::new();
    for _ in 0..n {
        out.push(r.read_u16()?);
    }
    out.truncate(4);
    Ok(out)
}

fn write_sessions<S: Sink + ?Sized>(w: &mut S, sessions: &[Sess; 4]) -> Result<()> {
    let mut list = Vec::new();
    for s in sessions {
        let mut b = Vec::new();
        match s {
            Sess::Empty => b.push(0),
            Sess::Key(k, u) => {
                b.push(1);
                b.push(*u);
                b.extend_from_slice(k);
            }
            Sess::Secret(v) => {
                b.push(2);
                b.extend_from_slice(v);
            }
            Sess::Random(v) => {
                b.push(3);
                b.extend_from_slice(v);
            }
        }
        list.push(b);
    }
    write_list(w, &list)
}

fn read_sessions<'a, R2: Source<'a> + ?Sized>(r: &mut R2) -> Result<[Sess; 4]> {
    let list = read_list(r)?;
    let mut out: [Sess; 4] = Default::default();
    for (slot, b) in out.iter_mut().zip(list) {
        *slot = match b.first() {
            Some(1) if b.len() == 34 => Sess::Key(fixed::<32>(&b[2..]), b[1]),
            Some(2) => Sess::Secret(b[1..].to_vec()),
            Some(3) => Sess::Random(b[1..].to_vec()),
            _ => Sess::Empty,
        };
    }
    Ok(out)
}
