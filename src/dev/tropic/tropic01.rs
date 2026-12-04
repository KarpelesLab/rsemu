//! The Tropic Square TROPIC01 secure element, on SPI.
//!
//! TROPIC01 is Tropic Square's open-architecture secure element: a host MCU
//! talks to it over a four-wire SPI slave port, through a framed request/
//! response transport (L1 and L2) that carries an encrypted, mutually
//! authenticated session (L3) once a Noise-style X25519 handshake with one of
//! four pairing keys has succeeded. Behind the session are 32 ECC key slots
//! (P-256 ECDSA and Ed25519 EdDSA), 512 slots of user data, sixteen monotonic
//! counters, 128 MAC-and-Destroy slots for PIN verification, a TRNG, and the
//! two configuration images — irreversible (I-Config) and reversible
//! (R-Config) — whose bitwise AND decides who may do what.
//!
//! # Sources
//!
//! * **TROPIC01 datasheet**, Rev. A.11 (Tropic Square, 11 Nov 2025), cited as
//!   *DS* with its section numbers: §6 chip modes, §7.3 the L1/L2/L3 protocol
//!   (the CHIP_STATUS byte, Tables 7–14), §7.4 the secure channel (Table 15,
//!   Figure 15), §7.5 user access privileges, §7.6–7.12 the functions.
//! * **ODU_TR01 User API** v1.4.0 (Tropic Square, 10 Nov 2025), cited as
//!   *API*: every REQ_ID, CMD_ID, field layout and result code (Tables 1–37)
//!   and the configuration object map (§5).
//! * **ODN_TR01_app_002 PIN Verification Application Note** v1.2, cited as
//!   *AN002*: Appendix A, the MAC-and-Destroy sequence.
//! * **libtropic** v4.2.0, Tropic Square's host library, under the Clear BSD
//!   licence (checked before it was opened: `LICENSE.md` at that tag is
//!   BSD-3-Clause-Clear, permissive and MIT-compatible). It was read for three
//!   facts the PDFs leave implicit, and is credited where each is used: the
//!   byte order of the L2 CRC on the wire, the X.509 certificate-store header
//!   that `Get_Info_Req` serves, and the CHIP_ID field layout. No code was
//!   copied. Copyright (c) 2020-2026 Tropic Square s.r.o., used under the
//!   Clear BSD licence.
//!
//! No emulator was consulted (`ROADMAP.md` §1).
//!
//! # What is modelled
//!
//! * **L1** (DS §7.3.2): SPI mode 0, MSB first. The first byte of every
//!   chip-select frame is answered with CHIP_STATUS (`READY`, `ALARM`,
//!   `START`). A frame whose first byte is `Get_Response` (`0xAA`) clocks out
//!   the pending L2 response — `STATUS`, `RSP_LEN`, `RSP_DATA`, `RSP_CRC` —
//!   and then `NO_RESP` (`0xFF`) until the end of the frame; with nothing
//!   pending it is `NO_RESP` throughout. Any other first byte starts an L2
//!   request, which is processed when chip select rises.
//! * **L2** (DS §7.3.3, API §4.1): the frame format with its CRC-16 (polynomial
//!   `0x8005`, initial value 0, non-reflected; sent low byte first), `CRC_ERR`
//!   for a bad checksum or a `REQ_LEN` of 253–255, `Resend_Req`,
//!   `Get_Info_Req` (the certificate store, CHIP_ID and the two firmware
//!   versions), `Handshake_Req`, `Encrypted_Cmd_Req` with the command split
//!   across frames (`REQ_CONT`) and the result split into 128-byte frames
//!   (`RES_CONT`, DS §7.3.7), `Encrypted_Session_Abt`, `Sleep_Req` (gated by
//!   `CFG_SLEEP_MODE`), `Startup_Req` with the regular and the maintenance
//!   reboot (gated by `CFG_START_UP[MAINTENANCE_ENA]`), and `Get_Log_Req`
//!   answered `RESP_DISABLED`, as on a provisioned part.
//! * **The secure channel** (DS §7.4, Figure 15): `Noise_KK1_25519_AESGCM_SHA256`
//!   with the datasheet's own HKDF, the pairing-key slot `PKEY_INDEX` picks,
//!   `HSK_ERR` for a blank or invalidated slot, AES-256-GCM on every L3 packet
//!   with the 32-bit session nonce little-endian in the first four bytes of a
//!   twelve-byte IV, `TAG_ERR` and session invalidation on a bad tag, and the
//!   session ending at `n = 2^32 - 1`.
//! * **L3** (API §4.2): `Ping`, `Pairing_Key_Write/Read/Invalidate`,
//!   `R_Config_Write/Read/Erase`, `I_Config_Write/Read`,
//!   `R_Mem_Data_Write/Read/Erase`, `Random_Value_Get`,
//!   `ECC_Key_Generate/Store/Read/Erase`, `ECDSA_Sign`, `EDDSA_Sign`,
//!   `MCounter_Init/Update/Get` and `MAC_And_Destroy`, each behind its
//!   `CFG_UAP_*` privilege (DS §7.5, API §5.2) so a session opened with the
//!   wrong pairing slot gets `UNAUTHORIZED`.
//! * **The GPO pin** (DS §7.3.3, `CFG_GPO`): in `INTERRUPT` mode it rises when
//!   an L2 response is ready and falls as it starts to be read.
//!
//! # What is not
//!
//! * **Processing time.** A request is complete by the time chip select rises,
//!   so CHIP_STATUS always says `READY` and a driver's polling loop never
//!   waits. The datasheet's T_HANDSHAKE and friends are upper bounds a host
//!   must tolerate, not durations it can rely on, so finishing early is a
//!   legal part — but a driver that *assumes* a busy period will not see one.
//! * **The exact signature nonces.** The part derives ECDSA's `k` and EdDSA's
//!   `r` with its own Keccak-based TMAC over the session hash and nonce
//!   (DS Figures 19 and 20), whose definition is in a functional specification
//!   that is not public. Here ECDSA uses RFC 6979 and EdDSA uses RFC 8032's
//!   own nonce, so every signature verifies, is deterministic, and differs
//!   from what one particular chip would have produced.
//! * **Generated P-256 keys** draw 256 bits and retry while the value is not
//!   a valid scalar, where the part reduces a 512-bit draw (DS §7.7.1). The
//!   distributions differ by a negligible amount; nothing can observe it.
//! * **The MAC-and-Destroy keys.** KFA and KFB come from the chip's PUF and
//!   OTP (AN002 Appendix A); here they come from the board seed, and F1/F2 are
//!   KMAC256 with an empty customisation string, because the part's is not
//!   published. Only the *shape* — slot overwritten with F1, output from F2
//!   over the old and new slot contents and the index — is observable to a
//!   host, and that is exact.
//! * **Firmware update** (`Mutable_FW_Update_Req`, `…_Data_Req`): there is no
//!   firmware in this model to update. In maintenance mode both answer
//!   `GEN_ERR`; elsewhere they are unknown requests, as on the part.
//! * **Alarm mode and the attack sensors** (DS §6.5): nothing in an emulator
//!   attacks the chip, so `ALARM` is never set.
//! * **Deep sleep, and the certificate chain's provenance.** The certificate
//!   store is synthesised (see below) unless the machine supplies a dump.
//!
//! # Keys, randomness and determinism
//!
//! Everything the part calls random comes from the board's `seed`, mixed with
//! the instance path at realize ([`crate::core::rand::derive_seed`]), exactly
//! as [`crate::dev::atmel::atecc`] does (`CLAUDE.md`, "Determinism"). There are
//! two streams because the part has two TRNGs (DS §7.12): TRNG1 feeds the
//! handshake's ephemeral keys and `ECC_Key_Generate`, TRNG2 feeds
//! `Random_Value_Get`, so a host asking for random bytes cannot shift the keys
//! the part generates. Both positions are in the snapshot.
//!
//! The part's static X25519 key (ST_PRIV, DS Table 5) and the MAC-and-Destroy
//! keys are derived from the same seed, so two instances on one board hold
//! different identities. **The X.509 certificate store** (DS §7.8) is built at
//! realize: a four-certificate chain in the store format `Get_Info_Req`
//! serves, every certificate Ed25519-signed by a seed-derived emulated CA,
//! with ST_PUB in the device certificate under the X25519 OID — so a driver
//! that extracts ST_PUB from the store finds the key the handshake uses. It is
//! not Tropic Square's chain, and a host that checks the chain against Tropic
//! Square's root will (correctly) refuse it; `certificate-store` and `st-priv`
//! together let a machine supply a real dump instead.
//!
//! # The entropy meter
//!
//! The part publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`]
//! (issue #73), one draw per command that takes from either TRNG:
//!
//! | Source | delivered | internal |
//! | --- | --- | --- |
//! | `Random_Value_Get` (TRNG2) | `n` | — |
//! | Handshake (TRNG1) | — | 32, the ephemeral X25519 key |
//! | `ECC_Key_Generate` (TRNG1) | — | 32 a candidate drawn |
//!
//! The session keys and `ETPUB` derived from the ephemeral key are not
//! counted again, and a zero-length `Random_Value_Get` draws nothing.
//! Signatures count nothing: the part derives ECDSA's `k` and EdDSA's `r` by
//! TMAC over the session, not from a TRNG (see "What is not").
//! The meter is observation only: never read by the model, not saved,
//! untouched by reset.

#![allow(clippy::doc_markdown)]

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use purecrypto::cipher::{Aes256, Gcm};
use purecrypto::ec::ecdsa::EcdsaPrivateKey;
use purecrypto::ec::{Ed25519PrivateKey, X25519PrivateKey};
use purecrypto::hash::{Digest, HmacSha256, Kmac256, Sha256};

use crate::bus::spi::pin as spi_pin;
use crate::bus::spi::{ChipSelect, Format, MAX_CHIP_SELECTS, SlavePins, SpiSlave, buses};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "tropic.tropic01";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The output pin `CFG_GPO` drives.
pub const GPO_PIN: &str = "gpo";

// ---------------------------------------------------------------------------
// L1 (DS §7.3.2, Table 7)
// ---------------------------------------------------------------------------

/// CHIP_STATUS: ready to take a request.
pub const CHIP_READY: u8 = 0x01;
/// CHIP_STATUS: in Alarm mode.
pub const CHIP_ALARM: u8 = 0x02;
/// CHIP_STATUS: in Start-up mode (here: after a maintenance reboot).
pub const CHIP_START: u8 = 0x04;
/// The REQ_ID that reads the pending L2 response (DS Table 10).
pub const GET_RESPONSE: u8 = 0xAA;

// ---------------------------------------------------------------------------
// L2 (API §3, §4.1; DS Tables 10 and 11)
// ---------------------------------------------------------------------------

/// `Get_Info_Req`.
pub const REQ_GET_INFO: u8 = 0x01;
/// `Handshake_Req`.
pub const REQ_HANDSHAKE: u8 = 0x02;
/// `Encrypted_Cmd_Req`.
pub const REQ_ENCRYPTED_CMD: u8 = 0x04;
/// `Encrypted_Session_Abt`.
pub const REQ_SESSION_ABORT: u8 = 0x08;
/// `Resend_Req`.
pub const REQ_RESEND: u8 = 0x10;
/// `Sleep_Req`.
pub const REQ_SLEEP: u8 = 0x20;
/// `Get_Log_Req`.
pub const REQ_GET_LOG: u8 = 0xa2;
/// `Mutable_FW_Update_Req`.
pub const REQ_FW_UPDATE: u8 = 0xb0;
/// `Mutable_FW_Update_Data_Req`.
pub const REQ_FW_UPDATE_DATA: u8 = 0xb1;
/// `Startup_Req`.
pub const REQ_STARTUP: u8 = 0xb3;

/// The request was processed; `RSP_DATA` holds its result.
pub const STATUS_REQ_OK: u8 = 0x01;
/// An L3 command was processed; `RSP_DATA` holds (the last part of) its result.
pub const STATUS_RES_OK: u8 = 0x02;
/// A chunk of an L3 command was taken; send the next one.
pub const STATUS_REQ_CONT: u8 = 0x03;
/// A chunk of an L3 result; read the next one.
pub const STATUS_RES_CONT: u8 = 0x04;
/// The request is disabled.
pub const STATUS_RESP_DISABLED: u8 = 0x78;
/// The handshake failed.
pub const STATUS_HSK_ERR: u8 = 0x79;
/// `Encrypted_Cmd_Req` with no secure channel.
pub const STATUS_NO_SESSION: u8 = 0x7A;
/// An L3 command failed its authentication tag; the session is gone.
pub const STATUS_TAG_ERR: u8 = 0x7B;
/// The request's CRC was wrong (or its length impossible); send it again.
pub const STATUS_CRC_ERR: u8 = 0x7C;
/// Unknown REQ_ID.
pub const STATUS_UNKNOWN_REQ: u8 = 0x7E;
/// Anything else.
pub const STATUS_GEN_ERR: u8 = 0x7F;
/// No response pending.
pub const STATUS_NO_RESP: u8 = 0xFF;

/// The longest `REQ_DATA` or `RSP_DATA` (DS §7.3.7).
pub const MAX_L2_DATA: usize = 252;
/// The longest L2 frame an L3 result is split into (DS §7.3.7).
pub const RESULT_CHUNK: usize = 128;
/// The longest L3 `CMD_CIPHERTEXT`: an `EDDSA_Sign` with a 4 KiB message.
pub const MAX_CMD_SIZE: usize = 0x1010;
/// The AES-GCM tag on every L3 packet.
pub const TAG_BYTES: usize = 16;

/// `Get_Info_Req` object: the X.509 certificate store.
pub const INFO_X509: u8 = 0x00;
/// `Get_Info_Req` object: CHIP_ID.
pub const INFO_CHIP_ID: u8 = 0x01;
/// `Get_Info_Req` object: the RISC-V firmware version.
pub const INFO_RISCV_FW: u8 = 0x02;
/// `Get_Info_Req` object: the SPECT firmware version.
pub const INFO_SPECT_FW: u8 = 0x04;
/// `Get_Info_Req` object (start-up mode only): a firmware bank header.
pub const INFO_FW_BANK: u8 = 0xb0;
/// The certificate store's size (API Table 7).
pub const CERT_STORE_BYTES: usize = 3840;
/// Bytes per `Get_Info_Req` block.
pub const INFO_BLOCK: usize = 128;

/// `Sleep_Req`'s only `SLEEP_KIND`.
pub const SLEEP_MODE: u8 = 0x05;
/// `Startup_Req`: a regular reboot.
pub const STARTUP_REBOOT: u8 = 0x01;
/// `Startup_Req`: reboot into start-up (maintenance) mode.
pub const STARTUP_MAINTENANCE: u8 = 0x03;

// ---------------------------------------------------------------------------
// L3 (API §4.2; DS Table 14)
// ---------------------------------------------------------------------------

/// `Ping`.
pub const CMD_PING: u8 = 0x01;
/// `Pairing_Key_Write`.
pub const CMD_PAIRING_KEY_WRITE: u8 = 0x10;
/// `Pairing_Key_Read`.
pub const CMD_PAIRING_KEY_READ: u8 = 0x11;
/// `Pairing_Key_Invalidate`.
pub const CMD_PAIRING_KEY_INVALIDATE: u8 = 0x12;
/// `R_Config_Write`.
pub const CMD_R_CONFIG_WRITE: u8 = 0x20;
/// `R_Config_Read`.
pub const CMD_R_CONFIG_READ: u8 = 0x21;
/// `R_Config_Erase`.
pub const CMD_R_CONFIG_ERASE: u8 = 0x22;
/// `I_Config_Write`.
pub const CMD_I_CONFIG_WRITE: u8 = 0x30;
/// `I_Config_Read`.
pub const CMD_I_CONFIG_READ: u8 = 0x31;
/// `R_Mem_Data_Write`.
pub const CMD_R_MEM_WRITE: u8 = 0x40;
/// `R_Mem_Data_Read`.
pub const CMD_R_MEM_READ: u8 = 0x41;
/// `R_Mem_Data_Erase`.
pub const CMD_R_MEM_ERASE: u8 = 0x42;
/// `Random_Value_Get`.
pub const CMD_RANDOM: u8 = 0x50;
/// `ECC_Key_Generate`.
pub const CMD_ECC_GENERATE: u8 = 0x60;
/// `ECC_Key_Store`.
pub const CMD_ECC_STORE: u8 = 0x61;
/// `ECC_Key_Read`.
pub const CMD_ECC_READ: u8 = 0x62;
/// `ECC_Key_Erase`.
pub const CMD_ECC_ERASE: u8 = 0x63;
/// `ECDSA_Sign`.
pub const CMD_ECDSA_SIGN: u8 = 0x70;
/// `EDDSA_Sign`.
pub const CMD_EDDSA_SIGN: u8 = 0x71;
/// `MCounter_Init`.
pub const CMD_MCOUNTER_INIT: u8 = 0x80;
/// `MCounter_Update`.
pub const CMD_MCOUNTER_UPDATE: u8 = 0x81;
/// `MCounter_Get`.
pub const CMD_MCOUNTER_GET: u8 = 0x82;
/// `MAC_And_Destroy`.
pub const CMD_MAC_AND_DESTROY: u8 = 0x90;

/// Result: success.
pub const RESULT_OK: u8 = 0xC3;
/// Result: failure.
pub const RESULT_FAIL: u8 = 0x3C;
/// Result: the session's pairing slot lacks the privilege.
pub const RESULT_UNAUTHORIZED: u8 = 0x01;
/// Result: unknown CMD_ID.
pub const RESULT_INVALID_CMD: u8 = 0x02;
/// Result: `R_Mem_Data_Write` to a slot that is not erased.
pub const RESULT_SLOT_NOT_EMPTY: u8 = 0x10;
/// Result: no usable key in that ECC slot.
pub const RESULT_INVALID_KEY: u8 = 0x12;
/// Result: the counter is already 0.
pub const RESULT_UPDATE_ERR: u8 = 0x13;
/// Result: the counter was never initialised.
pub const RESULT_COUNTER_INVALID: u8 = 0x14;
/// Result: the pairing slot is blank.
pub const RESULT_SLOT_EMPTY: u8 = 0x15;
/// Result: the pairing slot was invalidated.
pub const RESULT_SLOT_INVALID: u8 = 0x16;

/// `CURVE`: P-256.
pub const CURVE_P256: u8 = 0x01;
/// `CURVE`: Ed25519.
pub const CURVE_ED25519: u8 = 0x02;
/// `ORIGIN`: made by `ECC_Key_Generate`.
pub const ORIGIN_GENERATED: u8 = 0x01;
/// `ORIGIN`: put there by `ECC_Key_Store`.
pub const ORIGIN_STORED: u8 = 0x02;

// ---------------------------------------------------------------------------
// The memories (DS Tables 4 and 5)
// ---------------------------------------------------------------------------

/// Pairing-key slots.
pub const PAIRING_SLOTS: usize = 4;
/// ECC key slots.
pub const ECC_SLOTS: usize = 32;
/// User-data slots.
pub const UDATA_SLOTS: usize = 512;
/// Bytes a user-data slot holds (API Table 24, v1.4.0).
pub const UDATA_BYTES: usize = 475;
/// Monotonic counters.
pub const COUNTERS: usize = 16;
/// MAC-and-Destroy slots.
pub const MACANDD_SLOTS: usize = 128;
/// The configuration-object address space, in 32-bit words: every CO the API
/// defines sits below `0x200` (API §5).
pub const CONFIG_WORDS: usize = 128;

// The configuration objects this model consults (API §5).
const CFG_START_UP: u16 = 0x00;
const CFG_GPO: u16 = 0x14;
const CFG_SLEEP_MODE: u16 = 0x18;
const CFG_UAP_PAIRING_KEY_WRITE: u16 = 0x20;
const CFG_UAP_PAIRING_KEY_READ: u16 = 0x24;
const CFG_UAP_PAIRING_KEY_INVALIDATE: u16 = 0x28;
const CFG_UAP_R_CONFIG_WRITE_ERASE: u16 = 0x30;
const CFG_UAP_R_CONFIG_READ: u16 = 0x34;
const CFG_UAP_I_CONFIG_WRITE: u16 = 0x40;
const CFG_UAP_I_CONFIG_READ: u16 = 0x44;
const CFG_UAP_PING: u16 = 0x100;
const CFG_UAP_R_MEM_DATA_WRITE: u16 = 0x110;
const CFG_UAP_R_MEM_DATA_READ: u16 = 0x114;
const CFG_UAP_R_MEM_DATA_ERASE: u16 = 0x118;
const CFG_UAP_RANDOM_VALUE_GET: u16 = 0x120;
const CFG_UAP_ECC_KEY_GENERATE: u16 = 0x130;
const CFG_UAP_ECC_KEY_STORE: u16 = 0x134;
const CFG_UAP_ECC_KEY_READ: u16 = 0x138;
const CFG_UAP_ECC_KEY_ERASE: u16 = 0x13c;
const CFG_UAP_ECDSA_SIGN: u16 = 0x140;
const CFG_UAP_EDDSA_SIGN: u16 = 0x144;
const CFG_UAP_MCOUNTER_INIT: u16 = 0x150;
const CFG_UAP_MCOUNTER_GET: u16 = 0x154;
const CFG_UAP_MCOUNTER_UPDATE: u16 = 0x158;
const CFG_UAP_MAC_AND_DESTROY: u16 = 0x160;

/// The first address of the *functionality* COs; below it are the
/// *configuration* COs, which `CFG_UAP_*_CONFIG_*` treat separately (API §5.2).
const FUNCTIONALITY_COS: u16 = 0x100;

/// The handshake's protocol name, padded to 32 bytes (DS §7.4.1).
pub const PROTOCOL_NAME: [u8; 32] = *b"Noise_KK1_25519_AESGCM_SHA256\0\0\0";

/// The firmware versions `Get_Info_Req` reports, `[RFU, patch, minor, major]`
/// (the byte order libtropic's examples print): 1.0.0 for both.
const FW_VERSION: [u8; 4] = [0x00, 0x00, 0x00, 0x01];

// ---------------------------------------------------------------------------
// Framing helpers, public so a host model (and a test) frames exactly as the
// part checks
// ---------------------------------------------------------------------------

/// The L2 CRC-16 (DS §7.3.3: polynomial `0x8005`, initial value `0x0000`,
/// MSB-first and unreflected), in **wire order** — low byte first, the byte
/// order libtropic's `add_crc` puts on the bus and DS §7.3.1's little-endian
/// rule implies.
#[must_use]
pub fn crc16(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x8005
            } else {
                crc << 1
            };
        }
    }
    crc.to_le_bytes()
}

/// An L2 request frame: `REQ_ID | REQ_LEN | REQ_DATA | REQ_CRC` (DS Table 8).
///
/// # Panics
///
/// If `data` is longer than [`MAX_L2_DATA`].
#[must_use]
pub fn request(req_id: u8, data: &[u8]) -> Vec<u8> {
    assert!(data.len() <= MAX_L2_DATA, "REQ_DATA is at most 252 bytes");
    let mut frame = Vec::with_capacity(data.len() + 4);
    frame.push(req_id);
    frame.push(data.len() as u8);
    frame.extend_from_slice(data);
    let crc = crc16(&frame);
    frame.extend_from_slice(&crc);
    frame
}

/// An L2 response frame: `STATUS | RSP_LEN | RSP_DATA | RSP_CRC` (DS Table 9).
fn response(status: u8, data: &[u8]) -> Vec<u8> {
    debug_assert!(data.len() <= MAX_L2_DATA);
    let mut frame = Vec::with_capacity(data.len() + 4);
    frame.push(status);
    frame.push(data.len() as u8);
    frame.extend_from_slice(data);
    let crc = crc16(&frame);
    frame.extend_from_slice(&crc);
    frame
}

/// The twelve-byte AES-GCM IV for session nonce `n`: `n` little-endian in the
/// first four bytes, zeros after (DS §7.3.4: "32 LSB bits of IV ... are given
/// by the Secure Channel Session Nonce").
#[must_use]
pub fn l3_iv(n: u32) -> [u8; 12] {
    let mut iv = [0u8; 12];
    iv[..4].copy_from_slice(&n.to_le_bytes());
    iv
}

/// The handshake's key derivation (DS §7.4.1, "HMAC Key Derivation
/// Function"): `tmp = HMAC(ck, input)`, `o1 = HMAC(tmp, 0x01)`,
/// `o2 = HMAC(tmp, o1 || 0x02)`.
#[must_use]
pub fn hkdf(ck: &[u8], input: &[u8]) -> ([u8; 32], [u8; 32]) {
    let tmp = HmacSha256::mac(ck, input);
    let o1 = HmacSha256::mac(&tmp, &[0x01]);
    let mut second = [0u8; 33];
    second[..32].copy_from_slice(&o1);
    second[32] = 0x02;
    let o2 = HmacSha256::mac(&tmp, &second);
    (o1, o2)
}

/// `SHA256(a || b)`, the handshake's running hash step.
fn chain(a: &[u8], b: &[u8]) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(a);
    h.update(b);
    h.finalize()
}

/// The handshake hash `h` both sides compute (DS Figure 15).
#[must_use]
pub fn handshake_hash(
    shipub: &[u8; 32],
    stpub: &[u8; 32],
    ehpub: &[u8; 32],
    pkey_index: u8,
    etpub: &[u8; 32],
) -> [u8; 32] {
    let mut h = Sha256::digest(&PROTOCOL_NAME);
    h = chain(&h, shipub);
    h = chain(&h, stpub);
    h = chain(&h, ehpub);
    h = chain(&h, &[pkey_index]);
    chain(&h, etpub)
}

/// The session keys and the handshake's authentication key, from the three
/// X25519 results in the order DS Figure 15 feeds them:
/// `(ET·EH, ET·SHi, ST·EH)` on the part, `(EH·ET, SHi·ET, EH·ST)` on the host.
#[must_use]
pub fn session_keys(dh1: &[u8; 32], dh2: &[u8; 32], dh3: &[u8; 32]) -> SessionKeys {
    let (ck, _) = hkdf(&PROTOCOL_NAME, dh1);
    let (ck, _) = hkdf(&ck, dh2);
    let (ck, kauth) = hkdf(&ck, dh3);
    let (kcmd, kres) = hkdf(&ck, &[]);
    SessionKeys { kauth, kcmd, kres }
}

/// What a handshake settles on (DS Table 15).
#[derive(Clone, Copy, PartialEq, Eq)]
#[doc(hidden)]
pub struct SessionKeys {
    /// Authenticates the handshake itself.
    pub kauth: [u8; 32],
    /// Encrypts L3 commands.
    pub kcmd: [u8; 32],
    /// Encrypts L3 results.
    pub kres: [u8; 32],
}

impl fmt::Debug for SessionKeys {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Key material does not belong in a log line.
        f.write_str("SessionKeys { .. }")
    }
}

/// AES-256-GCM with `key`.
fn gcm(key: &[u8; 32]) -> Gcm<Aes256> {
    Gcm::new(Aes256::new(key))
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Which mode the part is in (DS §6). Secure Channel mode is Idle with a
/// session, so it is not a separate variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// Idle, or Secure Channel when a session exists.
    Idle,
    /// Sleep (DS §6.4): the session is gone; the next request wakes the part.
    Sleep,
    /// Start-up mode after a maintenance reboot (DS §6.6).
    Maintenance,
}

impl Mode {
    fn code(self) -> u8 {
        match self {
            Mode::Idle => 0,
            Mode::Sleep => 1,
            Mode::Maintenance => 2,
        }
    }

    fn from_code(code: u8) -> Mode {
        match code {
            1 => Mode::Sleep,
            2 => Mode::Maintenance,
            _ => Mode::Idle,
        }
    }
}

/// A key in an ECC slot (DS §7.7.2). The private half is kept as the value the
/// host or the TRNG supplied: P-256's scalar `d`, big-endian, or Ed25519's
/// 32-byte seed. Everything else is recomputed from it.
#[derive(Clone, Copy, PartialEq, Eq)]
struct EccKey {
    curve: u8,
    origin: u8,
    secret: [u8; 32],
}

impl fmt::Debug for EccKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EccKey")
            .field("curve", &self.curve)
            .field("origin", &self.origin)
            .finish_non_exhaustive()
    }
}

impl EccKey {
    /// The public key as `ECC_Key_Read` returns it: P-256's `X || Y`
    /// big-endian (the uncompressed point without its `04`, which is what the
    /// micro-ecc verifier in libtropic's own tests consumes), or Ed25519's
    /// 32-byte encoding.
    fn public(&self) -> Option<Vec<u8>> {
        match self.curve {
            CURVE_P256 => {
                let key = EcdsaPrivateKey::from_bytes(&self.secret).ok()?;
                Some(key.public_key().to_sec1()[1..].to_vec())
            }
            CURVE_ED25519 => Some(
                Ed25519PrivateKey::from_bytes(self.secret)
                    .public_key()
                    .to_bytes()
                    .to_vec(),
            ),
            _ => None,
        }
    }
}

/// The non-volatile memories: everything a power cycle keeps.
#[derive(Debug, Clone)]
struct Nv {
    /// SHiPUB, per pairing slot. All ones is Blank, all zeros Invalidated
    /// (DS §7.5.3).
    pairing: [[u8; 32]; PAIRING_SLOTS],
    i_config: [u32; CONFIG_WORDS],
    r_config: [u32; CONFIG_WORDS],
    ecc: [Option<EccKey>; ECC_SLOTS],
    /// `None` is an erased slot.
    udata: Vec<Option<Vec<u8>>>,
    /// `None` is a counter nobody initialised.
    counters: [Option<u32>; COUNTERS],
    macandd: [[u8; 32]; MACANDD_SLOTS],
}

impl Nv {
    /// A part fresh from the fab: every slot blank, every bit of both
    /// configurations 1 (DS §7.1, §7.2.2).
    fn blank() -> Nv {
        Nv {
            pairing: [[0xff; 32]; PAIRING_SLOTS],
            i_config: [u32::MAX; CONFIG_WORDS],
            r_config: [u32::MAX; CONFIG_WORDS],
            ecc: [None; ECC_SLOTS],
            udata: alloc::vec![None; UDATA_SLOTS],
            counters: [None; COUNTERS],
            macandd: [[0xff; 32]; MACANDD_SLOTS],
        }
    }

    /// The configuration actually in force: I-Config AND R-Config (DS §7.2).
    fn config(&self, address: u16) -> u32 {
        let word = usize::from(address / 4) % CONFIG_WORDS;
        self.i_config[word] & self.r_config[word]
    }

    /// Whether a session from `pkey` may use the `field`-th byte of the
    /// `CFG_UAP_*` object at `address` (DS Table 16: bit *i* is pairing slot
    /// *i*).
    fn allowed(&self, address: u16, field: usize, pkey: u8) -> bool {
        let byte = (self.config(address) >> (8 * (field % 4))) & 0xff;
        byte & (1 << pkey) != 0
    }
}

/// An established secure channel (DS Table 15).
#[derive(Clone, Copy)]
struct Session {
    kcmd: [u8; 32],
    kres: [u8; 32],
    /// The part's nonce, nT.
    nonce: u32,
    /// The pairing slot the handshake used, which every privilege check asks
    /// about.
    pkey: u8,
}

impl fmt::Debug for Session {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Session")
            .field("nonce", &self.nonce)
            .field("pkey", &self.pkey)
            .finish_non_exhaustive()
    }
}

/// What the seed and the provisioning properties decide, recomputed at realize
/// rather than saved.
#[derive(Clone)]
struct Identity {
    st_priv: [u8; 32],
    st_pub: [u8; 32],
    /// KFA and KFB (AN002 Appendix A).
    kfa: [u8; 32],
    kfb: [u8; 32],
    cert_store: Vec<u8>,
    chip_id: [u8; 128],
}

impl fmt::Debug for Identity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Identity")
            .field("st_pub", &self.st_pub)
            .finish_non_exhaustive()
    }
}

/// A queued L2 response, and whether `Resend_Req` may hand it out again.
#[derive(Debug, Clone)]
struct Pending {
    frame: Vec<u8>,
    /// False for a `CRC_ERR`: resending the complaint about a corrupt request
    /// would tell the host nothing about the response it actually lost.
    resendable: bool,
}

/// Everything a snapshot carries, plus the derived [`Identity`].
#[derive(Debug)]
struct State {
    nv: Nv,
    mode: Mode,
    session: Option<Session>,
    /// The L3 command being assembled from `Encrypted_Cmd_Req` chunks.
    l3_rx: Vec<u8>,
    /// L2 responses waiting for `Get_Response`, oldest first.
    queue: VecDeque<Pending>,
    /// The last response read out, for `Resend_Req`.
    last: Vec<u8>,
    /// A `Startup_Req` that takes effect once its response has been read
    /// (DS §6.6, Note): 0 none, else the STARTUP_ID.
    restart: u8,
    /// The restart is armed: its response went out in this frame.
    restart_armed: bool,

    // -- the L1 frame in progress -------------------------------------------
    selected: bool,
    /// Bytes the host sent in this frame.
    rx: Vec<u8>,
    /// The response being clocked out, after a `Get_Response` byte.
    tx: Vec<u8>,
    tx_pos: usize,
    /// The byte loaded for the next transfer.
    out: u8,

    /// TRNG1: ephemeral keys and generated ECC keys.
    trng1: Stream,
    /// TRNG2: `Random_Value_Get`.
    trng2: Stream,
    identity: Identity,
    /// What the TRNGs have handed out (see "The entropy meter"). Not saved,
    /// untouched by a power cycle.
    meter: Arc<EntropyMeter>,
}

/// What the device and its SPI face share.
struct Shared {
    state: Mutex<State>,
    gpo: Mutex<Option<WireSource>>,
    board_seed: u64,
    /// Provisioning overrides from the machine description.
    st_priv: Option<[u8; 32]>,
    cert_store: Option<Vec<u8>>,
    chip_id: Option<Vec<u8>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Tropic01Shared");
        match self.state.try_lock() {
            Some(state) => s
                .field("mode", &state.mode)
                .field("session", &state.session)
                .field("queued", &state.queue.len()),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

// ---------------------------------------------------------------------------
// Identity: ST_PRIV, the PUF stand-in, CHIP_ID and the certificate store
// ---------------------------------------------------------------------------

/// DER: one tag-length-value.
fn der(tag: u8, content: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(content.len() + 4);
    out.push(tag);
    let len = content.len();
    if len < 0x80 {
        out.push(len as u8);
    } else if len < 0x100 {
        out.push(0x81);
        out.push(len as u8);
    } else {
        out.push(0x82);
        out.push((len >> 8) as u8);
        out.push(len as u8);
    }
    out.extend_from_slice(content);
    out
}

/// DER: a SEQUENCE of already-encoded parts.
fn der_seq(parts: &[&[u8]]) -> Vec<u8> {
    der(0x30, &parts.concat())
}

/// `id-Ed25519` (RFC 8410).
const OID_ED25519: [u8; 3] = [0x2b, 0x65, 0x70];
/// `id-X25519` (RFC 8410) — the object libtropic looks for to find ST_PUB.
const OID_X25519: [u8; 3] = [0x2b, 0x65, 0x6e];

/// A Name with one commonName.
fn der_name(cn: &str) -> Vec<u8> {
    let atv = der_seq(&[&der(0x06, &[0x55, 0x04, 0x03]), &der(0x0c, cn.as_bytes())]);
    der_seq(&[&der(0x31, &atv)])
}

/// One X.509 v3 certificate (RFC 5280 §4.1), Ed25519-signed (RFC 8410).
fn certificate(
    serial: u8,
    issuer: &str,
    subject: &str,
    spki_oid: &[u8; 3],
    spki_key: &[u8; 32],
    signer: &Ed25519PrivateKey,
) -> Vec<u8> {
    let alg = der_seq(&[&der(0x06, &OID_ED25519)]);
    let validity = der_seq(&[&der(0x17, b"250101000000Z"), &der(0x18, b"99991231235959Z")]);
    let mut bits = Vec::with_capacity(33);
    bits.push(0);
    bits.extend_from_slice(spki_key);
    let spki = der_seq(&[&der_seq(&[&der(0x06, spki_oid)]), &der(0x03, &bits)]);
    let tbs = der_seq(&[
        &der(0xa0, &der(0x02, &[0x02])),
        &der(0x02, &[serial & 0x7f]),
        &alg,
        &der_name(issuer),
        &validity,
        &der_name(subject),
        &spki,
    ]);
    let signature = signer.sign(&tbs).to_bytes();
    let mut sig_bits = Vec::with_capacity(65);
    sig_bits.push(0);
    sig_bits.extend_from_slice(&signature);
    der_seq(&[&tbs, &alg, &der(0x03, &sig_bits)])
}

/// The certificate store `Get_Info_Req` serves (DS §7.8): the header libtropic
/// v4.2.0 parses — version `1`, a count of `4`, four big-endian lengths — then
/// the device, TROPIC01-XXXX, TROPIC01 CA and root certificates, padded with
/// `0xFF` to [`CERT_STORE_BYTES`].
fn synthesise_cert_store(seed: u64, st_pub: &[u8; 32]) -> Vec<u8> {
    let mut stream = Stream::new(derive_seed(seed, "certificates"));
    let mut key = || {
        let mut k = [0u8; 32];
        stream.fill(&mut k);
        Ed25519PrivateKey::from_bytes(k)
    };
    let root = key();
    let ca = key();
    let xxxx = key();
    const ROOT: &str = "Emulated Tropic Square Root CA";
    const CA: &str = "Emulated TROPIC01 CA";
    const XXXX: &str = "Emulated TROPIC01-XXXX CA";
    const DEVICE: &str = "Emulated TROPIC01 eSE";
    let certs = [
        certificate(4, XXXX, DEVICE, &OID_X25519, st_pub, &xxxx),
        certificate(
            3,
            CA,
            XXXX,
            &OID_ED25519,
            &xxxx.public_key().to_bytes(),
            &ca,
        ),
        certificate(
            2,
            ROOT,
            CA,
            &OID_ED25519,
            &ca.public_key().to_bytes(),
            &root,
        ),
        certificate(
            1,
            ROOT,
            ROOT,
            &OID_ED25519,
            &root.public_key().to_bytes(),
            &root,
        ),
    ];
    let mut store = Vec::with_capacity(CERT_STORE_BYTES);
    store.push(1);
    store.push(certs.len() as u8);
    for cert in &certs {
        store.extend_from_slice(&(cert.len() as u16).to_be_bytes());
    }
    for cert in &certs {
        store.extend_from_slice(cert);
    }
    store.resize(CERT_STORE_BYTES, 0xff);
    store
}

/// A CHIP_ID object (API Table 7, 128 bytes) in the field layout libtropic
/// v4.2.0's `lt_chip_id_t` reads: version 1.0.0.0, silicon revision `ACAB`,
/// the QFN32 package, and a seed-derived serial number.
fn synthesise_chip_id(seed: u64) -> [u8; 128] {
    let mut id = [0u8; 128];
    id[0..4].copy_from_slice(&[1, 0, 0, 0]);
    id[28..32].copy_from_slice(b"ACAB");
    id[32..34].copy_from_slice(&[0x80, 0xAA]);
    id[42..46].copy_from_slice(&[0, 1, 0, 0]);
    let mut serial = [0u8; 16];
    Stream::new(derive_seed(seed, "serial")).fill(&mut serial);
    id[52..68].copy_from_slice(&serial);
    id[68..84].copy_from_slice(b"TR01-C2P-T101\0\0\0");
    id
}

impl Shared {
    /// Recompute everything the seed decides.
    fn identity(&self, derived: u64) -> Identity {
        let st_priv = self.st_priv.unwrap_or_else(|| {
            let mut k = [0u8; 32];
            Stream::new(derive_seed(derived, "st-priv")).fill(&mut k);
            k
        });
        let st_pub = X25519PrivateKey::from_bytes(st_priv).public_key();
        let mut puf = [0u8; 64];
        Stream::new(derive_seed(derived, "puf")).fill(&mut puf);
        let mut kfa = [0u8; 32];
        let mut kfb = [0u8; 32];
        kfa.copy_from_slice(&puf[..32]);
        kfb.copy_from_slice(&puf[32..]);
        let cert_store = match &self.cert_store {
            Some(image) => {
                let mut store = image.clone();
                store.resize(CERT_STORE_BYTES, 0xff);
                store
            }
            None => synthesise_cert_store(derived, &st_pub),
        };
        let chip_id = match &self.chip_id {
            Some(image) => {
                let mut id = [0u8; 128];
                id[..image.len()].copy_from_slice(image);
                id
            }
            None => synthesise_chip_id(derived),
        };
        Identity {
            st_priv,
            st_pub,
            kfa,
            kfb,
            cert_store,
            chip_id,
        }
    }

    /// What the GPO pin should be showing (DS §7.3.3, `CFG_GPO`).
    fn gpo_level(state: &State) -> Level {
        match state.nv.config(CFG_GPO) & 0x7 {
            // ALWAYS_HIGH.
            0x6 => Level::High,
            // INTERRUPT: a response is waiting and has not started out.
            0x7 => Level::from_bool(!state.queue.is_empty() && state.tx.is_empty()),
            // ALWAYS_LOW, and anything the API does not define.
            _ => Level::Low,
        }
    }

    /// Put GPO where the state says. Never called with the state lock held.
    fn drive_gpo(&self) {
        let level = Self::gpo_level(&self.state.lock());
        let out = self.gpo.lock().clone();
        if let Some(out) = out {
            out.set(level);
        }
    }
}

// ---------------------------------------------------------------------------
// L2
// ---------------------------------------------------------------------------

impl State {
    /// CHIP_STATUS (DS Table 7).
    fn chip_status(&self) -> u8 {
        match self.mode {
            Mode::Maintenance => CHIP_READY | CHIP_START,
            _ => CHIP_READY,
        }
    }

    /// Queue a response that `Resend_Req` may repeat.
    fn reply(&mut self, status: u8, data: &[u8]) {
        self.queue.push_back(Pending {
            frame: response(status, data),
            resendable: true,
        });
    }

    /// End the secure channel and drop any half-received command.
    fn end_session(&mut self) {
        self.session = None;
        self.l3_rx.clear();
    }

    /// Apply a restart whose response has been read (DS §6.6).
    fn restart_now(&mut self) {
        let kind = core::mem::take(&mut self.restart);
        self.restart_armed = false;
        self.end_session();
        self.queue.clear();
        let maintenance =
            kind == STARTUP_MAINTENANCE && self.nv.config(CFG_START_UP) & (1 << 3) != 0;
        self.mode = if maintenance {
            Mode::Maintenance
        } else {
            Mode::Idle
        };
    }

    /// One complete L2 request frame, as the host clocked it in.
    fn process(&mut self, frame: &[u8]) {
        // DS §6.4: any request wakes a sleeping part, which then handles it.
        if self.mode == Mode::Sleep {
            self.mode = Mode::Idle;
        }
        // The CRC check (DS §7.3.3): a short frame, an impossible length
        // (§7.3.7: "Upon sending REQ_LEN of 253, 254 and 255 TROPIC01 returns
        // STATUS=CRC_ERR") and a mismatch are all the same answer, and the
        // request is otherwise ignored — which is why nothing queued is
        // dropped: the host is about to repeat itself.
        let well_formed = frame.len() >= 4 && {
            let len = usize::from(frame[1]);
            len <= MAX_L2_DATA
                && frame.len() >= len + 4
                && crc16(&frame[..len + 2]) == frame[len + 2..len + 4]
        };
        if !well_formed {
            self.queue.push_back(Pending {
                frame: response(STATUS_CRC_ERR, &[]),
                resendable: false,
            });
            return;
        }
        let id = frame[0];
        let data = &frame[2..2 + usize::from(frame[1])];
        if id == REQ_RESEND {
            // DS §7.3.3, "Resending L2 Response frame": the previous response
            // again, ahead of anything still queued after it (the rest of a
            // split L3 result).
            if !self.last.is_empty() {
                let again = Pending {
                    frame: self.last.clone(),
                    resendable: true,
                };
                self.queue.push_front(again);
            }
            return;
        }
        // A new request supersedes an unread response (the GPO interrupt
        // "will also be cleared if L2 Request frame is sent without reading
        // the previous L2 Response frame").
        self.queue.clear();
        // Likewise a restart whose acknowledgement nobody read: the part
        // restarts "only after Host MCU reads this L2 Response frame".
        self.restart = 0;
        let maintenance = self.mode == Mode::Maintenance;
        match id {
            REQ_GET_INFO => self.get_info(data),
            REQ_HANDSHAKE if !maintenance => self.handshake(data),
            REQ_ENCRYPTED_CMD if !maintenance => self.encrypted_cmd(data),
            REQ_SESSION_ABORT if !maintenance => {
                // DS §7.3.6.
                self.end_session();
                self.reply(STATUS_REQ_OK, &[]);
            }
            REQ_SLEEP if !maintenance => {
                if data != [SLEEP_MODE] {
                    self.reply(STATUS_GEN_ERR, &[]);
                    return;
                }
                if self.nv.config(CFG_SLEEP_MODE) & 1 != 0 {
                    // DS §6.4: the session does not survive Sleep.
                    self.end_session();
                    self.mode = Mode::Sleep;
                }
                self.reply(STATUS_REQ_OK, &[]);
            }
            REQ_STARTUP => match data {
                [STARTUP_REBOOT] | [STARTUP_MAINTENANCE] => {
                    self.restart = data[0];
                    self.reply(STATUS_REQ_OK, &[]);
                }
                _ => self.reply(STATUS_GEN_ERR, &[]),
            },
            REQ_GET_LOG => self.reply(STATUS_RESP_DISABLED, &[]),
            REQ_FW_UPDATE | REQ_FW_UPDATE_DATA if maintenance => {
                // There is no firmware to update; see the module docs.
                self.reply(STATUS_GEN_ERR, &[]);
            }
            _ => self.reply(STATUS_UNKNOWN_REQ, &[]),
        }
    }

    /// `Get_Info_Req` (API Table 7).
    fn get_info(&mut self, data: &[u8]) {
        let [object, block] = *data else {
            self.reply(STATUS_GEN_ERR, &[]);
            return;
        };
        let block = usize::from(block);
        match object {
            INFO_X509 if block < CERT_STORE_BYTES / INFO_BLOCK => {
                let at = block * INFO_BLOCK;
                let chunk = self.identity.cert_store[at..at + INFO_BLOCK].to_vec();
                self.reply(STATUS_REQ_OK, &chunk);
            }
            INFO_CHIP_ID => {
                let id = self.identity.chip_id;
                self.reply(STATUS_REQ_OK, &id);
            }
            INFO_RISCV_FW | INFO_SPECT_FW => self.reply(STATUS_REQ_OK, &FW_VERSION),
            INFO_FW_BANK if self.mode == Mode::Maintenance => {
                // An empty bank header: there is no firmware image here.
                self.reply(STATUS_REQ_OK, &[0xff; INFO_BLOCK]);
            }
            _ => self.reply(STATUS_GEN_ERR, &[]),
        }
    }

    /// `Handshake_Req` (API Table 8, DS §7.4.1 and Figure 15).
    fn handshake(&mut self, data: &[u8]) {
        if data.len() != 33 {
            self.reply(STATUS_GEN_ERR, &[]);
            return;
        }
        // A new handshake replaces whatever session there was.
        self.end_session();
        let mut ehpub = [0u8; 32];
        ehpub.copy_from_slice(&data[..32]);
        let pkey = data[32];
        if usize::from(pkey) >= PAIRING_SLOTS {
            self.reply(STATUS_HSK_ERR, &[]);
            return;
        }
        let shipub = self.nv.pairing[usize::from(pkey)];
        // DS §7.5.3: no session from a Blank or an Invalidated slot.
        if shipub == [0xff; 32] || shipub == [0; 32] {
            self.reply(STATUS_HSK_ERR, &[]);
            return;
        }
        let mut et = [0u8; 32];
        self.trng1.fill(&mut et);
        self.meter.consume(32);
        let et = X25519PrivateKey::from_bytes(et);
        let etpub = et.public_key();
        let st = X25519PrivateKey::from_bytes(self.identity.st_priv);
        // A low-order point from the host makes a shared secret of zero,
        // which `purecrypto` refuses; so does the part.
        let (Ok(dh1), Ok(dh2), Ok(dh3)) = (
            et.diffie_hellman(&ehpub),
            et.diffie_hellman(&shipub),
            st.diffie_hellman(&ehpub),
        ) else {
            self.reply(STATUS_HSK_ERR, &[]);
            return;
        };
        let h = handshake_hash(&shipub, &self.identity.st_pub, &ehpub, pkey, &etpub);
        let keys = session_keys(&dh1, &dh2, &dh3);
        let tag = gcm(&keys.kauth).encrypt(&[0u8; 12], &h, &mut []);
        self.session = Some(Session {
            kcmd: keys.kcmd,
            kres: keys.kres,
            nonce: 0,
            pkey,
        });
        let mut out = [0u8; 48];
        out[..32].copy_from_slice(&etpub);
        out[32..].copy_from_slice(&tag);
        self.reply(STATUS_REQ_OK, &out);
    }

    /// `Encrypted_Cmd_Req` (API Table 9, DS §7.3.4 and §7.3.7).
    fn encrypted_cmd(&mut self, chunk: &[u8]) {
        let Some(session) = self.session else {
            self.l3_rx.clear();
            self.reply(STATUS_NO_SESSION, &[]);
            return;
        };
        self.l3_rx.extend_from_slice(chunk);
        if self.l3_rx.len() < 2 {
            self.reply(STATUS_REQ_CONT, &[]);
            return;
        }
        let size = usize::from(u16::from_le_bytes([self.l3_rx[0], self.l3_rx[1]]));
        if size == 0 || size > MAX_CMD_SIZE {
            self.l3_rx.clear();
            self.reply(STATUS_GEN_ERR, &[]);
            return;
        }
        let need = 2 + size + TAG_BYTES;
        if self.l3_rx.len() < need {
            self.reply(STATUS_REQ_CONT, &[]);
            return;
        }
        if self.l3_rx.len() > need {
            self.l3_rx.clear();
            self.reply(STATUS_GEN_ERR, &[]);
            return;
        }
        let packet = core::mem::take(&mut self.l3_rx);
        // DS §7.3.5 Note: the L2 acknowledgement of the last chunk, then the
        // L3 result as a second response.
        self.reply(STATUS_REQ_OK, &[]);
        let mut plain = packet[2..2 + size].to_vec();
        let mut tag = [0u8; TAG_BYTES];
        tag.copy_from_slice(&packet[2 + size..]);
        let iv = l3_iv(session.nonce);
        if gcm(&session.kcmd)
            .decrypt(&iv, &[], &mut plain, &tag)
            .is_err()
        {
            // DS Table 11, TAG_ERR: the command is dropped and the session
            // with it.
            self.end_session();
            self.reply(STATUS_TAG_ERR, &[]);
            return;
        }
        let result = self.execute(session.pkey, plain[0], &plain[1..]);
        let mut sealed = result;
        let tag = gcm(&session.kres).encrypt(&iv, &[], &mut sealed);
        let mut out = Vec::with_capacity(sealed.len() + 2 + TAG_BYTES);
        out.extend_from_slice(&(sealed.len() as u16).to_le_bytes());
        out.extend_from_slice(&sealed);
        out.extend_from_slice(&tag);
        // DS "Nonce Policy Compliance": nT goes up by one per command, and a
        // session whose nonce reaches 2^32 - 1 is over (DS §7.4).
        match session.nonce.checked_add(1) {
            Some(next) if next != u32::MAX => {
                if let Some(s) = self.session.as_mut() {
                    s.nonce = next;
                }
            }
            _ => self.end_session(),
        }
        let chunks = out.chunks(RESULT_CHUNK).count();
        let pieces: Vec<Vec<u8>> = out.chunks(RESULT_CHUNK).map(<[u8]>::to_vec).collect();
        for (i, piece) in pieces.iter().enumerate() {
            let status = if i + 1 == chunks {
                STATUS_RES_OK
            } else {
                STATUS_RES_CONT
            };
            self.reply(status, piece);
        }
    }
}

// ---------------------------------------------------------------------------
// L3
// ---------------------------------------------------------------------------

/// A result with nothing after its RESULT byte.
fn bare(result: u8) -> Vec<u8> {
    alloc::vec![result]
}

/// `RESULT_OK`, `pad` bytes of padding, then `body` — the shape of every
/// result that carries data (API §4.2).
fn ok_with(pad: usize, body: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(1 + pad + body.len());
    out.push(RESULT_OK);
    out.resize(1 + pad, 0);
    out.extend_from_slice(body);
    out
}

/// A little-endian `u16` at `at`.
fn le16(data: &[u8], at: usize) -> usize {
    usize::from(u16::from_le_bytes([data[at], data[at + 1]]))
}

impl State {
    /// Run one decrypted L3 command; return the plaintext result packet,
    /// `RESULT || RES_DATA`.
    fn execute(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        // Each arm checks its CMD_DATA length against API Tables 15–37 first;
        // a wrong length is a malformed command, and `FAIL` is the answer.
        let len = data.len();
        match cmd {
            CMD_PING => {
                if !self.nv.allowed(CFG_UAP_PING, 0, pkey) {
                    return bare(RESULT_UNAUTHORIZED);
                }
                ok_with(0, data)
            }
            CMD_PAIRING_KEY_WRITE | CMD_PAIRING_KEY_READ | CMD_PAIRING_KEY_INVALIDATE => {
                self.pairing(pkey, cmd, data)
            }
            CMD_R_CONFIG_WRITE | CMD_R_CONFIG_READ | CMD_R_CONFIG_ERASE | CMD_I_CONFIG_WRITE
            | CMD_I_CONFIG_READ => self.configuration(pkey, cmd, data),
            CMD_R_MEM_WRITE | CMD_R_MEM_READ | CMD_R_MEM_ERASE => self.user_data(pkey, cmd, data),
            CMD_RANDOM => {
                if len != 1 {
                    return bare(RESULT_FAIL);
                }
                if !self.nv.allowed(CFG_UAP_RANDOM_VALUE_GET, 0, pkey) {
                    return bare(RESULT_UNAUTHORIZED);
                }
                let mut bytes = alloc::vec![0u8; usize::from(data[0])];
                self.trng2.fill(&mut bytes);
                if !bytes.is_empty() {
                    self.meter.deliver(bytes.len() as u64);
                }
                ok_with(3, &bytes)
            }
            CMD_ECC_GENERATE | CMD_ECC_STORE | CMD_ECC_READ | CMD_ECC_ERASE | CMD_ECDSA_SIGN
            | CMD_EDDSA_SIGN => self.ecc(pkey, cmd, data),
            CMD_MCOUNTER_INIT | CMD_MCOUNTER_UPDATE | CMD_MCOUNTER_GET => {
                self.counter(pkey, cmd, data)
            }
            CMD_MAC_AND_DESTROY => self.mac_and_destroy(pkey, data),
            _ => bare(RESULT_INVALID_CMD),
        }
    }

    /// `Pairing_Key_*` (API Tables 16–18, DS §7.5.3).
    fn pairing(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        let expect = if cmd == CMD_PAIRING_KEY_WRITE { 35 } else { 2 };
        if data.len() != expect {
            return bare(RESULT_FAIL);
        }
        let slot = le16(data, 0);
        if slot >= PAIRING_SLOTS {
            return bare(RESULT_FAIL);
        }
        let uap = match cmd {
            CMD_PAIRING_KEY_WRITE => CFG_UAP_PAIRING_KEY_WRITE,
            CMD_PAIRING_KEY_READ => CFG_UAP_PAIRING_KEY_READ,
            _ => CFG_UAP_PAIRING_KEY_INVALIDATE,
        };
        if !self.nv.allowed(uap, slot, pkey) {
            return bare(RESULT_UNAUTHORIZED);
        }
        let key = &mut self.nv.pairing[slot];
        match cmd {
            CMD_PAIRING_KEY_WRITE => {
                // Only a Blank slot takes a key; a Valid or Invalidated one
                // answers FAIL (DS §7.5.3).
                if *key != [0xff; 32] {
                    return bare(RESULT_FAIL);
                }
                key.copy_from_slice(&data[3..35]);
                bare(RESULT_OK)
            }
            CMD_PAIRING_KEY_READ => {
                if *key == [0xff; 32] {
                    bare(RESULT_SLOT_EMPTY)
                } else if *key == [0; 32] {
                    bare(RESULT_SLOT_INVALID)
                } else {
                    ok_with(3, &key[..])
                }
            }
            _ => {
                // Invalidated is all zeros, and irreversible: I-Memory only
                // ever goes from 1 to 0.
                *key = [0; 32];
                bare(RESULT_OK)
            }
        }
    }

    /// `R_Config_*` and `I_Config_*` (API Tables 19–23, DS §7.2).
    fn configuration(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        let expect = match cmd {
            CMD_R_CONFIG_WRITE => 7,
            CMD_R_CONFIG_ERASE => 0,
            CMD_I_CONFIG_WRITE => 3,
            _ => 2,
        };
        if data.len() != expect {
            return bare(RESULT_FAIL);
        }
        if cmd == CMD_R_CONFIG_ERASE {
            if !self.nv.allowed(CFG_UAP_R_CONFIG_WRITE_ERASE, 0, pkey) {
                return bare(RESULT_UNAUTHORIZED);
            }
            self.nv.r_config = [u32::MAX; CONFIG_WORDS];
            return bare(RESULT_OK);
        }
        let address = le16(data, 0);
        if !address.is_multiple_of(4) || address / 4 >= CONFIG_WORDS {
            return bare(RESULT_FAIL);
        }
        let word = address / 4;
        // CFG and FUNC COs have separate privilege fields (API §5.2).
        let field = usize::from(address >= usize::from(FUNCTIONALITY_COS));
        let allowed = match cmd {
            CMD_R_CONFIG_WRITE => self.nv.allowed(CFG_UAP_R_CONFIG_WRITE_ERASE, 0, pkey),
            CMD_R_CONFIG_READ => self.nv.allowed(CFG_UAP_R_CONFIG_READ, field, pkey),
            CMD_I_CONFIG_WRITE => self.nv.allowed(CFG_UAP_I_CONFIG_WRITE, field, pkey),
            _ => self.nv.allowed(CFG_UAP_I_CONFIG_READ, field, pkey),
        };
        if !allowed {
            return bare(RESULT_UNAUTHORIZED);
        }
        match cmd {
            CMD_R_CONFIG_WRITE => {
                // R-Memory writes only clear bits; DS §7.2.2 has the host
                // erase first for exactly that reason.
                let value = u32::from_le_bytes([data[3], data[4], data[5], data[6]]);
                self.nv.r_config[word] &= value;
                bare(RESULT_OK)
            }
            CMD_R_CONFIG_READ => ok_with(3, &self.nv.r_config[word].to_le_bytes()),
            CMD_I_CONFIG_WRITE => {
                let bit = data[2];
                if bit > 31 {
                    return bare(RESULT_FAIL);
                }
                self.nv.i_config[word] &= !(1u32 << bit);
                bare(RESULT_OK)
            }
            _ => ok_with(3, &self.nv.i_config[word].to_le_bytes()),
        }
    }

    /// `R_Mem_Data_*` (API Tables 24–26, DS §7.6).
    fn user_data(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        let ok_len = match cmd {
            CMD_R_MEM_WRITE => (4..=3 + UDATA_BYTES).contains(&data.len()),
            _ => data.len() == 2,
        };
        if !ok_len {
            return bare(RESULT_FAIL);
        }
        let slot = le16(data, 0);
        if slot >= UDATA_SLOTS {
            return bare(RESULT_FAIL);
        }
        let uap = match cmd {
            CMD_R_MEM_WRITE => CFG_UAP_R_MEM_DATA_WRITE,
            CMD_R_MEM_READ => CFG_UAP_R_MEM_DATA_READ,
            _ => CFG_UAP_R_MEM_DATA_ERASE,
        };
        if !self.nv.allowed(uap, slot / 128, pkey) {
            return bare(RESULT_UNAUTHORIZED);
        }
        let cell = &mut self.nv.udata[slot];
        match cmd {
            CMD_R_MEM_WRITE => {
                if cell.is_some() {
                    return bare(RESULT_SLOT_NOT_EMPTY);
                }
                *cell = Some(data[3..].to_vec());
                bare(RESULT_OK)
            }
            // DS §7.6: "When trying to read erased User Data partition slot,
            // TROPIC01 returns RESULT = FAIL."
            CMD_R_MEM_READ => match cell {
                Some(bytes) => ok_with(3, bytes),
                None => bare(RESULT_FAIL),
            },
            _ => {
                *cell = None;
                bare(RESULT_OK)
            }
        }
    }

    /// `ECC_Key_*`, `ECDSA_Sign` and `EDDSA_Sign` (API Tables 28–33, DS §7.7).
    fn ecc(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        let ok_len = match cmd {
            CMD_ECC_GENERATE => data.len() == 3,
            CMD_ECC_STORE | CMD_ECDSA_SIGN => data.len() == 47,
            CMD_EDDSA_SIGN => (15..=15 + 4096).contains(&data.len()),
            _ => data.len() == 2,
        };
        if !ok_len {
            return bare(RESULT_FAIL);
        }
        let slot = le16(data, 0);
        if slot >= ECC_SLOTS {
            return bare(RESULT_FAIL);
        }
        let uap = match cmd {
            CMD_ECC_GENERATE => CFG_UAP_ECC_KEY_GENERATE,
            CMD_ECC_STORE => CFG_UAP_ECC_KEY_STORE,
            CMD_ECC_READ => CFG_UAP_ECC_KEY_READ,
            CMD_ECC_ERASE => CFG_UAP_ECC_KEY_ERASE,
            CMD_ECDSA_SIGN => CFG_UAP_ECDSA_SIGN,
            _ => CFG_UAP_EDDSA_SIGN,
        };
        if !self.nv.allowed(uap, slot / 8, pkey) {
            return bare(RESULT_UNAUTHORIZED);
        }
        match cmd {
            CMD_ECC_GENERATE | CMD_ECC_STORE => {
                let curve = data[2];
                if curve != CURVE_P256 && curve != CURVE_ED25519 {
                    return bare(RESULT_FAIL);
                }
                // DS §7.7.1: "If the slot already contains an ECC key,
                // TROPIC01 returns RESULT=FAIL".
                if self.nv.ecc[slot].is_some() {
                    return bare(RESULT_FAIL);
                }
                let (secret, origin) = if cmd == CMD_ECC_STORE {
                    let mut k = [0u8; 32];
                    k.copy_from_slice(&data[15..47]);
                    // P-256 needs k in [1, q-1]; Ed25519 takes any 256 bits.
                    if curve == CURVE_P256 && EcdsaPrivateKey::from_bytes(&k).is_err() {
                        return bare(RESULT_FAIL);
                    }
                    (k, ORIGIN_STORED)
                } else {
                    let mut k = [0u8; 32];
                    let mut drawn = 0u64;
                    loop {
                        self.trng1.fill(&mut k);
                        drawn += 32;
                        if curve != CURVE_P256 || EcdsaPrivateKey::from_bytes(&k).is_ok() {
                            break;
                        }
                    }
                    self.meter.consume(drawn);
                    (k, ORIGIN_GENERATED)
                };
                self.nv.ecc[slot] = Some(EccKey {
                    curve,
                    origin,
                    secret,
                });
                bare(RESULT_OK)
            }
            CMD_ECC_READ => match self.nv.ecc[slot].and_then(|k| Some((k, k.public()?))) {
                Some((key, public)) => {
                    let mut body = Vec::with_capacity(15 + public.len());
                    body.push(key.curve);
                    body.push(key.origin);
                    body.resize(15, 0);
                    body.extend_from_slice(&public);
                    ok_with(0, &body)
                }
                None => bare(RESULT_INVALID_KEY),
            },
            CMD_ECC_ERASE => {
                self.nv.ecc[slot] = None;
                bare(RESULT_OK)
            }
            CMD_ECDSA_SIGN => {
                let Some(key) = self.nv.ecc[slot].filter(|k| k.curve == CURVE_P256) else {
                    return bare(RESULT_INVALID_KEY);
                };
                let Ok(private) = EcdsaPrivateKey::from_bytes(&key.secret) else {
                    return bare(RESULT_INVALID_KEY);
                };
                match private.sign_prehash::<Sha256>(&data[15..47]) {
                    Ok(signature) => ok_with(15, &signature.to_bytes()),
                    Err(_) => bare(RESULT_FAIL),
                }
            }
            _ => {
                let Some(key) = self.nv.ecc[slot].filter(|k| k.curve == CURVE_ED25519) else {
                    return bare(RESULT_INVALID_KEY);
                };
                let signature = Ed25519PrivateKey::from_bytes(key.secret).sign(&data[15..]);
                ok_with(15, &signature.to_bytes())
            }
        }
    }

    /// `MCounter_*` (API Tables 34–36, DS §7.10).
    fn counter(&mut self, pkey: u8, cmd: u8, data: &[u8]) -> Vec<u8> {
        let expect = if cmd == CMD_MCOUNTER_INIT { 7 } else { 2 };
        if data.len() != expect {
            return bare(RESULT_FAIL);
        }
        let index = le16(data, 0);
        if index >= COUNTERS {
            return bare(RESULT_FAIL);
        }
        let uap = match cmd {
            CMD_MCOUNTER_INIT => CFG_UAP_MCOUNTER_INIT,
            CMD_MCOUNTER_UPDATE => CFG_UAP_MCOUNTER_UPDATE,
            _ => CFG_UAP_MCOUNTER_GET,
        };
        if !self.nv.allowed(uap, index / 4, pkey) {
            return bare(RESULT_UNAUTHORIZED);
        }
        let counter = &mut self.nv.counters[index];
        match cmd {
            CMD_MCOUNTER_INIT => {
                *counter = Some(u32::from_le_bytes([data[3], data[4], data[5], data[6]]));
                bare(RESULT_OK)
            }
            CMD_MCOUNTER_UPDATE => match counter {
                None => bare(RESULT_COUNTER_INVALID),
                // DS §7.10.3: at 0 it stays at 0 and says so.
                Some(0) => bare(RESULT_UPDATE_ERR),
                Some(value) => {
                    *value -= 1;
                    bare(RESULT_OK)
                }
            },
            _ => match counter {
                None => bare(RESULT_COUNTER_INVALID),
                Some(value) => ok_with(3, &value.to_le_bytes()),
            },
        }
    }

    /// `MAC_And_Destroy` (API Table 37, AN002 Appendix A):
    /// `V1 = slot[i]`, `V2 = F1(v_in || i)`, `slot[i] = V2`,
    /// `v_out = F2(V1 || V2 || i)`.
    fn mac_and_destroy(&mut self, pkey: u8, data: &[u8]) -> Vec<u8> {
        if data.len() != 35 {
            return bare(RESULT_FAIL);
        }
        let slot = le16(data, 0);
        if slot >= MACANDD_SLOTS {
            return bare(RESULT_FAIL);
        }
        if !self.nv.allowed(CFG_UAP_MAC_AND_DESTROY, slot / 32, pkey) {
            return bare(RESULT_UNAUTHORIZED);
        }
        let index = [slot as u8];
        let v1 = self.nv.macandd[slot];
        let mut v2 = [0u8; 32];
        let mut f1 = Kmac256::new(&self.identity.kfa, &[]);
        f1.update(&data[3..35]);
        f1.update(&index);
        f1.finalize_into(&mut v2);
        // The new value goes through the slot before F2 reads it back
        // (AN002 Appendix C: "Why must V2_i pass through a slot").
        self.nv.macandd[slot] = v2;
        let stored = self.nv.macandd[slot];
        let mut out = [0u8; 32];
        let mut f2 = Kmac256::new(&self.identity.kfb, &[]);
        f2.update(&v1);
        f2.update(&stored);
        f2.update(&index);
        f2.finalize_into(&mut out);
        ok_with(3, &out)
    }
}

// ---------------------------------------------------------------------------
// L1: the SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        // DS §7.3.2: CPOL = 0, CPHA = 0, MSB first, bytes.
        Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        {
            let mut state = self.state.lock();
            if selected == state.selected {
                return;
            }
            state.selected = selected;
            if selected {
                state.rx.clear();
                state.tx.clear();
                state.tx_pos = 0;
                state.out = state.chip_status();
            } else {
                let rx = core::mem::take(&mut state.rx);
                state.tx.clear();
                state.tx_pos = 0;
                if state.restart_armed {
                    state.restart_now();
                } else if let Some(&first) = rx.first()
                    && first != GET_RESPONSE
                {
                    state.process(&rx);
                }
                state.out = state.chip_status();
            }
        }
        self.drive_gpo();
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let (out, delivered) = {
            let mut state = self.state.lock();
            // Full duplex: what goes out is what was loaded before this byte
            // began (`bus::spi`, "Full duplex is not optional").
            let out = state.out;
            let byte = mosi as u8;
            let first = state.rx.is_empty();
            state.rx.push(byte);
            if first && byte == GET_RESPONSE {
                // DS §7.3.3 and Figure 7: STATUS, and the rest of the frame
                // if there is one, follow the CHIP_STATUS byte.
                if let Some(pending) = state.queue.pop_front() {
                    if pending.resendable {
                        state.last.clone_from(&pending.frame);
                    }
                    state.tx = pending.frame;
                    // A restart waits until its own response has been read
                    // (DS §6.6, Note).
                    if state.restart != 0 && state.queue.is_empty() {
                        state.restart_armed = true;
                    }
                }
                state.tx_pos = 0;
            } else if !state.tx.is_empty() {
                state.tx_pos += 1;
            }
            // Past the end of the response — or with none — NO_RESP, "until
            // the end of the L1 transfer". During a request, SDO floats and
            // the pull resistor DS §7.3.3 asks for makes it read as ones.
            state.out = if state.rx[0] == GET_RESPONSE {
                state
                    .tx
                    .get(state.tx_pos)
                    .copied()
                    .unwrap_or(STATUS_NO_RESP)
            } else {
                0xff
            };
            (out, first && byte == GET_RESPONSE)
        };
        if delivered {
            self.drive_gpo();
        }
        u32::from(out)
    }

    fn peek(&self) -> u32 {
        u32::from(self.state.lock().out)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// A TROPIC01 on an SPI bus.
#[derive(Debug)]
pub struct Tropic01 {
    shared: Arc<Shared>,
    pins: Arc<SlavePins>,
}

/// Parse a 32-byte key written as 64 hex digits.
fn hex32(name: &str, text: &str) -> Result<[u8; 32]> {
    let bad = || Error::Config {
        at: String::from(CLASS_NAME),
        message: alloc::format!("`{name}` is not 64 hex digits (a 32-byte key)"),
    };
    let digits = text.as_bytes();
    if digits.len() != 64 {
        return Err(bad());
    }
    let nibble = |c: u8| match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    };
    let mut out = [0u8; 32];
    for (i, pair) in digits.chunks(2).enumerate() {
        out[i] = (nibble(pair[0]).ok_or_else(bad)? << 4) | nibble(pair[1]).ok_or_else(bad)?;
    }
    Ok(out)
}

/// A configuration image: little-endian 32-bit words from address 0, the
/// words it does not reach left at all ones.
fn config_image(name: &str, image: &[u8]) -> Result<[u32; CONFIG_WORDS]> {
    if image.len() > CONFIG_WORDS * 4 || !image.len().is_multiple_of(4) {
        return Err(Error::Config {
            at: String::from(CLASS_NAME),
            message: alloc::format!(
                "`{name}` is {} bytes; it is whole 32-bit words, at most {}",
                image.len(),
                CONFIG_WORDS * 4
            ),
        });
    }
    let mut words = [u32::MAX; CONFIG_WORDS];
    for (word, bytes) in words.iter_mut().zip(image.chunks(4)) {
        *word = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
    }
    Ok(words)
}

impl Tropic01 {
    /// Validate `props` and build the part.
    ///
    /// Properties:
    ///
    /// * `seed` — the board's seed, mixed with this instance's path at realize
    ///   (see the module docs). Defaults to 0.
    /// * `bus`, `cs` — the named SPI bus and the chip select to answer on.
    /// * `pairing-key-0` … `pairing-key-3` — SHiPUB for each pairing slot, as
    ///   64 hex digits. A slot not named is Blank. On a real part Tropic
    ///   Square writes slot 0 at the factory (DS §7.5.3); here the machine
    ///   says what it holds, which is what lets firmware built with a known
    ///   SH0 key pair open a session.
    /// * `st-priv` — the part's static X25519 private key, as 64 hex digits.
    ///   Defaults to one derived from the seed.
    /// * `i-config`, `r-config` — media holding the initial I-Config and
    ///   R-Config, little-endian 32-bit words from CO address 0 (API §5).
    ///   Words not covered are all ones, the factory state of both.
    /// * `certificate-store` — media holding the X.509 certificate store
    ///   `Get_Info_Req` serves, for a machine replaying a real part's dump;
    ///   give `st-priv` with it, or the handshake will not match the device
    ///   certificate. Defaults to a synthesised chain.
    /// * `chip-id` — media holding the 128-byte CHIP_ID object. Defaults to a
    ///   synthesised one with a seed-derived serial number.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for a
    /// key that is not 64 hex digits, an image larger than what it fills, or
    /// a chip select out of range.
    pub fn new(props: &Props) -> Result<Tropic01> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 0u64)?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=(MAX_CHIP_SELECTS as u64 - 1))?;
        let mut pairing = [[0xffu8; 32]; PAIRING_SLOTS];
        for (slot, key) in pairing.iter_mut().enumerate() {
            let name = alloc::format!("pairing-key-{slot}");
            if let Some(text) = r.optional_str(&name)? {
                *key = hex32(&name, text)?;
            }
        }
        let st_priv = r
            .optional_str("st-priv")?
            .map(|text| hex32("st-priv", text))
            .transpose()?;
        let i_config = r
            .optional_media("i-config")?
            .map(|m| config_image("i-config", &m.to_bytes()))
            .transpose()?;
        let r_config = r
            .optional_media("r-config")?
            .map(|m| config_image("r-config", &m.to_bytes()))
            .transpose()?;
        let cert_store = r
            .optional_media("certificate-store")?
            .map(|m| m.to_bytes().to_vec());
        let chip_id = r.optional_media("chip-id")?.map(|m| m.to_bytes().to_vec());
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        if let Some(store) = &cert_store
            && store.len() > CERT_STORE_BYTES
        {
            return Err(bad(alloc::format!(
                "`certificate-store` is {} bytes and the store is {CERT_STORE_BYTES} (API Table 7)",
                store.len()
            )));
        }
        if let Some(id) = &chip_id
            && id.len() > 128
        {
            return Err(bad(alloc::format!(
                "`chip-id` is {} bytes and CHIP_ID is 128 (API Table 7)",
                id.len()
            )));
        }

        let mut nv = Nv::blank();
        nv.pairing = pairing;
        if let Some(words) = i_config {
            nv.i_config = words;
        }
        if let Some(words) = r_config {
            nv.r_config = words;
        }
        let shared = Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::placeholder(nv)),
            gpo: Mutex::with_rank(LockRank::LEAF, None),
            board_seed: seed,
            st_priv,
            cert_store,
            chip_id,
        };
        // Usable before realize (a test, an embedder): seeded from the board
        // seed alone until the path is known.
        let identity = shared.identity(seed);
        {
            let mut state = shared.state.lock();
            state.identity = identity;
            state.trng1 = Stream::new(derive_seed(seed, "trng1"));
            state.trng2 = Stream::new(derive_seed(seed, "trng2"));
        }
        let shared = Arc::new(shared);
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        let part = Tropic01 { shared, pins };
        if let Some(name) = bus_name {
            let bus = buses::attach(props, &name)?;
            bus.attach(ChipSelect(cs as u8), part.slave())?;
        }
        Ok(part)
    }

    /// This part as a bus slave, for a test or an embedder that wires its own
    /// [`SpiBus`](crate::bus::spi::SpiBus).
    #[must_use]
    pub fn slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
    }

    /// The part's wire pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// ST_PUB, the part's static X25519 public key (DS Table 5).
    #[must_use]
    pub fn st_pub(&self) -> [u8; 32] {
        self.shared.state.lock().identity.st_pub
    }

    /// Whether a secure channel is open (DS §6.3).
    #[must_use]
    pub fn in_session(&self) -> bool {
        self.shared.state.lock().session.is_some()
    }

    /// The seed the board handed this instance, before the path is mixed in.
    #[must_use]
    pub fn board_seed(&self) -> u64 {
        self.shared.board_seed
    }

    /// What the TRNGs have handed out so far (see "The entropy meter" in the
    /// module docs).
    #[must_use]
    pub fn entropy_meter(&self) -> Arc<EntropyMeter> {
        Arc::clone(&self.shared.state.lock().meter)
    }

    /// Re-seed everything random and everything the seed decides from the
    /// board seed and this instance's path.
    ///
    /// What [`Device::realize`] does; a test that is not building a machine
    /// calls it directly.
    pub fn seed_from_path(&self, path: &str) {
        let derived = derive_seed(self.shared.board_seed, path);
        let identity = self.shared.identity(derived);
        let mut state = self.shared.state.lock();
        state.identity = identity;
        state.trng1 = Stream::new(derive_seed(derived, "trng1"));
        state.trng2 = Stream::new(derive_seed(derived, "trng2"));
    }
}

impl State {
    /// A state with `nv` and nothing else decided yet; [`Tropic01::new`]
    /// fills in the identity and the streams straight after.
    fn placeholder(nv: Nv) -> State {
        State {
            nv,
            mode: Mode::Idle,
            session: None,
            l3_rx: Vec::new(),
            queue: VecDeque::new(),
            last: Vec::new(),
            restart: 0,
            restart_armed: false,
            selected: false,
            rx: Vec::new(),
            tx: Vec::new(),
            tx_pos: 0,
            out: CHIP_READY,
            trng1: Stream::new(0),
            trng2: Stream::new(0),
            identity: Identity {
                st_priv: [0; 32],
                st_pub: [0; 32],
                kfa: [0; 32],
                kfb: [0; 32],
                cert_store: Vec::new(),
                chip_id: [0; 128],
            },
            meter: Arc::new(EntropyMeter::new()),
        }
    }

    /// A power cycle: the non-volatile memories stay, nothing else does.
    fn power_cycle(&mut self) {
        self.mode = Mode::Idle;
        self.end_session();
        self.queue.clear();
        self.last.clear();
        self.restart = 0;
        self.restart_armed = false;
        self.selected = false;
        self.rx.clear();
        self.tx.clear();
        self.tx_pos = 0;
        self.out = self.chip_status();
        // The streams go back to their seeds, so a reset-and-rerun deals the
        // same keys (`core::rand`).
        self.trng1.rewind();
        self.trng2.rewind();
    }
}

/// A malformed snapshot.
fn corrupt(what: &str) -> Error {
    Error::State(alloc::format!("tropic01 snapshot: {what}"))
}

/// Read a byte string that must be exactly `N` long.
fn read_fixed<const N: usize>(r: &mut ChunkReader<'_>, what: &str) -> Result<[u8; N]> {
    let bytes = r.read_bytes()?;
    <[u8; N]>::try_from(bytes).map_err(|_| corrupt(what))
}

impl Device for Tropic01 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The path is only available here, and it is what makes two of these
        // on one board hold different identities.
        self.seed_from_path(ctx.path());
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.state.lock().power_cycle();
        self.pins.reset();
        self.shared.drive_gpo();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The shifter first: its lock ranks above a device's own state
        // (`bus::spi`), as in `flash.spinor`.
        let (rx_bits, tx_bits, count, pin_selected, sck, mosi, loaded) = self.pins.snapshot();
        let state = self.shared.state.lock();
        let nv = &state.nv;
        for key in &nv.pairing {
            w.write_bytes(key)?;
        }
        for word in nv.i_config.iter().chain(nv.r_config.iter()) {
            w.write_u32(*word)?;
        }
        for key in &nv.ecc {
            w.write_bool(key.is_some())?;
            if let Some(key) = key {
                w.write_u8(key.curve)?;
                w.write_u8(key.origin)?;
                w.write_bytes(&key.secret)?;
            }
        }
        for cell in &nv.udata {
            w.write_bool(cell.is_some())?;
            if let Some(bytes) = cell {
                w.write_bytes(bytes)?;
            }
        }
        for counter in &nv.counters {
            w.write_bool(counter.is_some())?;
            w.write_u32(counter.unwrap_or(0))?;
        }
        for slot in &nv.macandd {
            w.write_bytes(slot)?;
        }
        w.write_u8(state.mode.code())?;
        w.write_bool(state.session.is_some())?;
        if let Some(session) = &state.session {
            w.write_bytes(&session.kcmd)?;
            w.write_bytes(&session.kres)?;
            w.write_u32(session.nonce)?;
            w.write_u8(session.pkey)?;
        }
        w.write_bytes(&state.l3_rx)?;
        w.write_u32(state.queue.len() as u32)?;
        for pending in &state.queue {
            w.write_bool(pending.resendable)?;
            w.write_bytes(&pending.frame)?;
        }
        w.write_bytes(&state.last)?;
        w.write_u8(state.restart)?;
        w.write_bool(state.restart_armed)?;
        w.write_bool(state.selected)?;
        w.write_bytes(&state.rx)?;
        w.write_bytes(&state.tx)?;
        w.write_u64(state.tx_pos as u64)?;
        w.write_u8(state.out)?;
        state.trng1.save(w)?;
        state.trng2.save(w)?;
        drop(state);
        w.write_u32(rx_bits)?;
        w.write_u32(tx_bits)?;
        w.write_u8(count)?;
        w.write_bool(pin_selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut nv = Nv::blank();
        for key in &mut nv.pairing {
            *key = read_fixed(r, "a pairing key is not 32 bytes")?;
        }
        for word in nv.i_config.iter_mut().chain(nv.r_config.iter_mut()) {
            *word = r.read_u32()?;
        }
        for key in &mut nv.ecc {
            if r.read_bool()? {
                let curve = r.read_u8()?;
                let origin = r.read_u8()?;
                let secret = read_fixed(r, "an ECC key is not 32 bytes")?;
                *key = Some(EccKey {
                    curve,
                    origin,
                    secret,
                });
            }
        }
        for cell in &mut nv.udata {
            if r.read_bool()? {
                let bytes = r.read_bytes()?;
                if bytes.len() > UDATA_BYTES {
                    return Err(corrupt("a user-data slot is longer than a slot"));
                }
                *cell = Some(bytes.to_vec());
            }
        }
        for counter in &mut nv.counters {
            let present = r.read_bool()?;
            let value = r.read_u32()?;
            *counter = present.then_some(value);
        }
        for slot in &mut nv.macandd {
            *slot = read_fixed(r, "a MAC-and-Destroy slot is not 32 bytes")?;
        }
        let mode = Mode::from_code(r.read_u8()?);
        let session = if r.read_bool()? {
            Some(Session {
                kcmd: read_fixed(r, "kCMD is not 32 bytes")?,
                kres: read_fixed(r, "kRES is not 32 bytes")?,
                nonce: r.read_u32()?,
                pkey: r.read_u8()? % PAIRING_SLOTS as u8,
            })
        } else {
            None
        };
        let l3_rx = r.read_bytes()?.to_vec();
        if l3_rx.len() > 2 + MAX_CMD_SIZE + TAG_BYTES {
            return Err(corrupt("the L3 command buffer is longer than a command"));
        }
        let queued = r.read_u32()?;
        // Each entry is at least a bool and a length; refuse a count the
        // chunk cannot hold rather than allocating for it.
        if queued as usize > r.remaining() / 9 {
            return Err(corrupt("the response queue is longer than the chunk"));
        }
        let mut queue = VecDeque::new();
        for _ in 0..queued {
            let resendable = r.read_bool()?;
            let frame = r.read_bytes()?.to_vec();
            queue.push_back(Pending { frame, resendable });
        }
        let last = r.read_bytes()?.to_vec();
        let restart = r.read_u8()?;
        let restart_armed = r.read_bool()?;
        let selected = r.read_bool()?;
        let rx = r.read_bytes()?.to_vec();
        let tx = r.read_bytes()?.to_vec();
        let tx_pos = r.read_u64()?;
        let out = r.read_u8()?;
        {
            let mut state = self.shared.state.lock();
            state.trng1.load(r)?;
            state.trng2.load(r)?;
            state.nv = nv;
            state.mode = mode;
            state.session = session;
            state.l3_rx = l3_rx;
            state.queue = queue;
            state.last = last;
            state.restart = restart;
            state.restart_armed = restart_armed;
            state.selected = selected;
            state.rx = rx;
            // A snapshot is untrusted: a position past the end of the
            // response would read a byte that is not there.
            state.tx_pos = usize::try_from(tx_pos).unwrap_or(usize::MAX).min(tx.len());
            state.tx = tx;
            state.out = out;
        }
        let shifter = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );
        // Outside the state lock: restoring republishes MISO, an outward call.
        self.pins.restore(shifter);
        self.shared.drive_gpo();
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            spi_pin::SCK_NAME => spi_pin::SCK,
            spi_pin::MOSI_NAME => spi_pin::MOSI,
            spi_pin::CS_NAME => spi_pin::CS,
            _ => return None,
        };
        Some(SinkPin {
            sink: self.pins.sink(line),
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            spi_pin::MISO_NAME => self.pins.connect_miso(source),
            GPO_PIN => *self.shared.gpo.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "a TROPIC01 drives `{}` and `{GPO_PIN}`",
                        spi_pin::MISO_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            spi_pin::MISO_NAME => self.pins.publish_miso(),
            GPO_PIN => self.shared.drive_gpo(),
            _ => {}
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.shared.state.lock().meter.answer(which)
    }
}

impl Instance for Tropic01 {}

/// The `tropic.tropic01` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Tropic Square TROPIC01 secure element on SPI: L1/L2 framing with CRC-16, the \
              X25519 Noise handshake, AES-256-GCM L3 commands, P-256/Ed25519 key slots, user \
              data, monotonic counters and MAC-and-Destroy",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; mixed with this instance's path at realize",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to, for a transactional link",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "pairing-key-0",
            kind: ValueKind::Str,
            required: false,
            summary: "SH0PUB, 64 hex digits (default: the slot is blank)",
        },
        PropertySpec {
            name: "pairing-key-1",
            kind: ValueKind::Str,
            required: false,
            summary: "SH1PUB, 64 hex digits (default: the slot is blank)",
        },
        PropertySpec {
            name: "pairing-key-2",
            kind: ValueKind::Str,
            required: false,
            summary: "SH2PUB, 64 hex digits (default: the slot is blank)",
        },
        PropertySpec {
            name: "pairing-key-3",
            kind: ValueKind::Str,
            required: false,
            summary: "SH3PUB, 64 hex digits (default: the slot is blank)",
        },
        PropertySpec {
            name: "st-priv",
            kind: ValueKind::Str,
            required: false,
            summary: "the part's X25519 private key, 64 hex digits (default: from the seed)",
        },
        PropertySpec {
            name: "i-config",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial I-Config, little-endian words from CO address 0",
        },
        PropertySpec {
            name: "r-config",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial R-Config, little-endian words from CO address 0",
        },
        PropertySpec {
            name: "certificate-store",
            kind: ValueKind::Media,
            required: false,
            summary: "the X.509 certificate store Get_Info_Req serves (default: synthesised)",
        },
        PropertySpec {
            name: "chip-id",
            kind: ValueKind::Media,
            required: false,
            summary: "the 128-byte CHIP_ID object (default: synthesised)",
        },
    ],
    construct: |props| Ok(Box::new(Tropic01::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Tropic01::new(props)?)))
}

/// What the validator should know about `tropic.tropic01`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("pairing-key-0", ValueKind::Str))
        .prop(PropSchema::new("pairing-key-1", ValueKind::Str))
        .prop(PropSchema::new("pairing-key-2", ValueKind::Str))
        .prop(PropSchema::new("pairing-key-3", ValueKind::Str))
        .prop(PropSchema::new("st-priv", ValueKind::Str))
        .prop(PropSchema::new("i-config", ValueKind::Media))
        .prop(PropSchema::new("r-config", ValueKind::Media))
        .prop(PropSchema::new("certificate-store", ValueKind::Media))
        .prop(PropSchema::new("chip-id", ValueKind::Media))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(GPO_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
