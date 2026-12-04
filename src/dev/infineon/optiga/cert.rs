//! Minting the device certificate a board provisions into `0xE0E0`.
//!
//! A real part leaves the factory with an X.509 certificate for its device key
//! (`0xE0F0`), issued by Infineon. A model cannot carry Infineon's signature,
//! so it issues its own: an X.509 v3 certificate (RFC 5280) for the device's
//! P-256 public key, signed ecdsa-with-SHA256 by a CA key the board names or
//! derives from its seed. Firmware that checks the chain against Infineon's
//! root will refuse it — which is the truth about an emulated part — and a
//! board that wants a chain to verify hands the device its own CA key and its
//! firmware the matching root.
//!
//! The encoding is DER (X.690) written by hand: a fixed template with the
//! serial number, the two names and the two keys substituted. `purecrypto`'s
//! X.509 writer wants `alloc` and `der` features the dependency policy keeps
//! off, and a certificate with one shape does not need a general encoder.

use alloc::vec::Vec;

use purecrypto::ec::ecdsa::EcdsaPrivateKey;
use purecrypto::hash::Sha256;

/// `1.2.840.10045.4.3.2`, ecdsa-with-SHA256.
const ECDSA_WITH_SHA256: &[u8] = &[0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x02];
/// `1.2.840.10045.2.1`, id-ecPublicKey.
const EC_PUBLIC_KEY: &[u8] = &[0x06, 0x07, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01];
/// `1.2.840.10045.3.1.7`, prime256v1.
const PRIME256V1: &[u8] = &[0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07];
/// `2.5.4.3`, commonName.
const COMMON_NAME: &[u8] = &[0x06, 0x03, 0x55, 0x04, 0x03];
/// `2.5.29.15`, keyUsage.
const KEY_USAGE: &[u8] = &[0x06, 0x03, 0x55, 0x1d, 0x0f];

/// One DER TLV with a definite length (X.690 §8.1.3).
fn tlv(tag: u8, body: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(body.len() + 4);
    out.push(tag);
    let n = body.len();
    if n < 0x80 {
        out.push(n as u8);
    } else if n < 0x100 {
        out.extend_from_slice(&[0x81, n as u8]);
    } else {
        out.extend_from_slice(&[0x82, (n >> 8) as u8, n as u8]);
    }
    out.extend_from_slice(body);
    out
}

fn seq(parts: &[&[u8]]) -> Vec<u8> {
    tlv(0x30, &parts.concat())
}

/// `Name ::= SEQUENCE { SET { SEQUENCE { commonName, UTF8String } } }`.
fn name(cn: &str) -> Vec<u8> {
    let atv = seq(&[COMMON_NAME, &tlv(0x0c, cn.as_bytes())]);
    seq(&[&tlv(0x31, &atv)])
}

/// The `SubjectPublicKeyInfo` of a P-256 key.
fn spki(sec1: &[u8; 65]) -> Vec<u8> {
    let mut bits = Vec::with_capacity(66);
    bits.push(0);
    bits.extend_from_slice(sec1);
    seq(&[&seq(&[EC_PUBLIC_KEY, PRIME256V1]), &tlv(0x03, &bits)])
}

/// Mint a certificate for `subject_key`, signed by `ca_key`.
///
/// Every field is a function of the arguments — fixed validity, no clock —
/// so the same board deals the same certificate every run.
pub(super) fn mint(
    serial: &[u8],
    issuer: &str,
    subject: &str,
    subject_key: &[u8; 65],
    ca_key: &[u8; 32],
) -> Option<Vec<u8>> {
    let ca = EcdsaPrivateKey::from_bytes(ca_key).ok()?;
    // A positive INTEGER (RFC 5280 §4.1.2.2): at most twenty octets.
    let serial = super::app::der_integer(&serial[..serial.len().min(19)]);
    let version = tlv(0xa0, &tlv(0x02, &[0x02]));
    let alg = seq(&[ECDSA_WITH_SHA256]);
    let validity = seq(&[&tlv(0x17, b"200101000000Z"), &tlv(0x18, b"99991231235959Z")]);
    // keyUsage, critical: digitalSignature (bit 0) — what an attestation key
    // is for.
    let ku = seq(&[
        KEY_USAGE,
        &tlv(0x01, &[0xff]),
        &tlv(0x04, &tlv(0x03, &[0x07, 0x80])),
    ]);
    let extensions = tlv(0xa3, &seq(&[&ku]));
    let tbs = seq(&[
        &version,
        &serial,
        &alg,
        &name(issuer),
        &validity,
        &name(subject),
        &spki(subject_key),
        &extensions,
    ]);
    let sig = ca.sign::<Sha256>(&tbs).ok()?.to_bytes();
    let value = seq(&[
        &super::app::der_integer(&sig[..32]),
        &super::app::der_integer(&sig[32..]),
    ]);
    let mut bits = Vec::with_capacity(value.len() + 1);
    bits.push(0);
    bits.extend_from_slice(&value);
    Some(seq(&[&tbs, &alg, &tlv(0x03, &bits)]))
}
