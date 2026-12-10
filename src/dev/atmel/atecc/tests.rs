//! Tests for the ATECC508A/608A/608B model.
//!
//! Written against the datasheets, section by section, and against the
//! standards the primitives come from: every assertion names what it is
//! checking, so a disagreement is either a bug here or a misreading of that
//! paragraph and nothing else.
//!
//! Two of them are worth pointing at before the rest.
//!
//! * [`sign_verifies_against_an_independent_witness_and_the_rfc_6979_vector`]
//!   does not ask the device whether its own signature is good. It checks the
//!   bytes with `purecrypto`'s verifier *and* against RFC 6979 A.2.5's
//!   published P-256/SHA-256 vector — because a consistently wrong curve would
//!   pass a device that only verifies itself.
//! * [`two_runs_with_the_same_seed_produce_the_same_random_and_the_same_key`]
//!   is the determinism claim the whole seed design exists for.

use super::*;

use alloc::vec;
use alloc::vec::Vec;

use crate::bus::i2c::wires::{MasterEvent, MasterOp, MasterWires, pin as line};
use crate::bus::swi::{BAUD, TOKEN_FRAME_PS, tokens_of};
use crate::core::device::{Deferred, ResetKind};
use crate::core::hosts::HostObjects;
use crate::core::props::{Media, Value};
use crate::core::space::{MemResult, RamStore, RequesterId};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireSource};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// The symmetric key this fixture puts in slot 0, so a test can compute what
/// the part is going to answer without asking the part.
const KEY0: [u8; 32] = [
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
    0x0f, 0x1e, 0x2d, 0x3c, 0x4b, 0x5a, 0x69, 0x78, 0x87, 0x96, 0xa5, 0xb4, 0xc3, 0xd2, 0xe1, 0xf0,
];

/// A configuration image with the slots the tests need.
///
/// * slot 0 — a symmetric secret: `IsSecret`, so a `Read` of it is refused.
/// * slots 1 and 2 — P-256 private keys (`KeyConfig.Private`), secret too.
/// * slot 3 — `WriteConfig` = encrypted only, so a clear write is refused.
/// * slot 9 — a 72-byte public-key slot, readable and writable.
fn config_image() -> Vec<u8> {
    let mut config = vec![0u8; CONFIG_BYTES];
    let mut set_slot = |slot: usize, slot_config: u16, key_config: u16| {
        let at = SLOTCONFIG_OFFSET + slot * 2;
        config[at] = (slot_config & 0xff) as u8;
        config[at + 1] = (slot_config >> 8) as u8;
        let at = KEYCONFIG_OFFSET + slot * 2;
        config[at] = (key_config & 0xff) as u8;
        config[at + 1] = (key_config >> 8) as u8;
    };
    // KeyConfig: bit 0 `Private`, bits 4:2 `KeyType` — 4 is a P-256 key, 6 a
    // SHA/symmetric one (§2.2.6).
    set_slot(0, 0x0080, 6 << 2);
    set_slot(1, 0x0080, 0x0001 | (4 << 2));
    set_slot(2, 0x0080, 0x0001 | (4 << 2));
    // WriteConfig lives in bits 15:12; `01xx` takes only an encrypted write
    // (§2.2.5), so the clear writes the tests send are refused.
    set_slot(3, 0x4000, 6 << 2);
    set_slot(9, 0x0000, 4 << 2);
    config
}

/// A data image with [`KEY0`] in slot 0.
fn data_image() -> Vec<u8> {
    let mut data = vec![0u8; DATA_BYTES];
    data[0..32].copy_from_slice(&KEY0);
    data
}

/// A part with the given properties, on a bus nothing else can reach, realized
/// at the path `atecc` so its stream is seeded.
fn build(props: &[(&str, Value)]) -> (Atecc, Arc<I2cBus>) {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    let dev = Atecc::new(&p).expect("it builds");
    dev.seed_from_path("atecc");
    let bus = Arc::new(I2cBus::new());
    bus.attach(dev.slave()).expect("room on the bus");
    (dev, bus)
}

/// A blank 608A: nothing locked, nothing configured.
fn blank() -> (Atecc, Arc<I2cBus>) {
    build(&[("watchdog-ticks", Value::Uint(0))])
}

/// A provisioned 608A: the fixture configuration, both zones locked.
///
/// `watchdog-ticks = 0` holds it awake for a whole test. That is a property of
/// the *model*, not of the part — no ATECC can disable its watchdog — and it is
/// here so that the sequences a command test needs (`Nonce`, `GenDig`, `MAC`)
/// are not interrupted by a timer whose own tests are below.
fn provisioned() -> (Atecc, Arc<I2cBus>) {
    build(&[
        ("config", Value::Media(Media::new("config", config_image()))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("data".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ])
}

/// The same fixture with only the configuration zone locked, which is the state
/// a part is in while it is being provisioned: `PrivWrite` still works.
fn half_locked() -> (Atecc, Arc<I2cBus>) {
    build(&[
        ("config", Value::Media(Media::new("config", config_image()))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("config".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ])
}

// ---------------------------------------------------------------------------
// The transport, as firmware drives it
// ---------------------------------------------------------------------------

/// The wake pulse: address `0x00`, which the part never acknowledges (§6.1).
fn wake(bus: &I2cBus) {
    assert_eq!(
        bus.start(Address::Seven(WAKE_ADDRESS), Direction::Write),
        Ack::Nack,
        "§6.1: the part does not acknowledge the wake token"
    );
    bus.stop();
}

/// Write a word address and, if `body` is not empty, what follows it (§7.1).
fn write_word(bus: &I2cBus, word: u8, body: &[u8]) {
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Ack,
        "the part did not answer its own address"
    );
    assert_eq!(bus.write(word), Ack::Ack);
    for byte in body {
        assert_eq!(bus.write(*byte), Ack::Ack);
    }
    bus.stop();
}

/// Read the response packet: the count byte, then the rest of it (§9.1.2).
fn read_packet(bus: &I2cBus) -> Vec<u8> {
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Ack,
        "the part has nothing to say"
    );
    let count = bus.read(Ack::Ack);
    let mut out = vec![count];
    for i in 1..usize::from(count) {
        let last = i + 1 == usize::from(count);
        out.push(bus.read(if last { Ack::Nack } else { Ack::Ack }));
    }
    bus.stop();
    out
}

/// Check a response packet's framing and hand back its body (§9.1.2).
fn body(packet: &[u8]) -> Vec<u8> {
    assert!(packet.len() >= 3, "a response is count, body and CRC");
    assert_eq!(
        usize::from(packet[0]),
        packet.len(),
        "the count byte covers the whole packet"
    );
    let crc = crc16(&packet[..packet.len() - 2]);
    assert_eq!(
        crc,
        packet[packet.len() - 2..],
        "the part CRCs what it sends"
    );
    packet[1..packet.len() - 2].to_vec()
}

/// Send a command, let it execute, and read the answer back.
fn call(dev: &Atecc, bus: &I2cBus, packet: &[u8]) -> Vec<u8> {
    write_word(bus, WORD_COMMAND, packet);
    assert!(dev.busy(), "§9.4: a command takes time");
    dev.advance_to(dev.ticks() + 1_000_000);
    body(&read_packet(bus))
}

/// The same, for a command whose answer is one status byte.
fn status(dev: &Atecc, bus: &I2cBus, packet: &[u8]) -> u8 {
    let out = call(dev, bus, packet);
    assert_eq!(out.len(), 1, "expected a status byte, got {out:02x?}");
    out[0]
}

// ---------------------------------------------------------------------------
// The packet layer
// ---------------------------------------------------------------------------

#[test]
fn the_crc_of_the_wake_token_is_the_datasheet_s_example() {
    // §9.1.3's own worked example, and the reason this function can be trusted
    // at all: the wake token is `04 11` followed by its CRC.
    assert_eq!(crc16(&[0x04, 0x11]), [0x33, 0x43]);
    assert_eq!(crc16(&[]), [0x00, 0x00]);
}

#[test]
fn a_wake_pulse_yields_04_11_33_43_and_nothing_before_it() {
    let (dev, bus) = blank();
    // §6.2: asleep, the part is not on the bus at all.
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Nack
    );
    bus.stop();
    assert!(!dev.awake());

    wake(&bus);
    assert!(dev.awake());
    assert_eq!(read_packet(&bus), WAKE_TOKEN.to_vec());
    // And the body of that packet is the "after wake" status of §9.3.
    assert_eq!(body(&WAKE_TOKEN), vec![STATUS_AFTER_WAKE]);
}

#[test]
fn a_packet_with_a_bad_crc_is_answered_0xff() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    let mut packet = command(OP_INFO, 0x00, 0x0000, &[]);
    let last = packet.len() - 1;
    packet[last] ^= 0xff;
    // §9.1.3: a packet whose CRC does not check out is not executed.
    assert_eq!(status(&dev, &bus, &packet), STATUS_CRC);
}

#[test]
fn a_command_this_model_does_not_implement_says_so_rather_than_guessing() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    // `SecureBoot` is the one the module docs admit to. A parse error is the
    // honest answer; an invented message layout would not be.
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_SECUREBOOT, 0x00, 0x0000, &[0u8; 32])
        ),
        STATUS_PARSE
    );
}

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

#[test]
fn info_revision_returns_the_part_s_revnum() {
    for (name, revnum) in [
        ("atecc508a", [0x00, 0x00, 0x50, 0x00]),
        ("atecc608a", [0x00, 0x00, 0x60, 0x02]),
        ("atecc608b", [0x00, 0x00, 0x60, 0x03]),
    ] {
        let (dev, bus) = build(&[
            ("part", Value::Str(name.into())),
            ("watchdog-ticks", Value::Uint(0)),
        ]);
        wake(&bus);
        let _ = read_packet(&bus);
        // §9.2, `Info` mode 0: the one command that is legal on a blank part
        // and identifies the silicon.
        assert_eq!(
            call(&dev, &bus, &command(OP_INFO, 0x00, 0x0000, &[])),
            revnum
        );
    }
}

#[test]
fn a_config_zone_read_of_word_0_shows_the_serial_number_prefix_01_23() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    // §2.2.1: SN[0:1] is 01 23 on every part ever made, and SN[8] is 0xEE.
    let first = call(&dev, &bus, &command(OP_READ, 0x00, 0x0000, &[]));
    assert_eq!(&first[0..2], &[0x01, 0x23]);
    // Bytes 4..8 are RevNum, and 8..13 the rest of the serial number.
    let block = call(&dev, &bus, &command(OP_READ, 0x80, 0x0000, &[]));
    assert_eq!(&block[4..8], &[0x00, 0x00, 0x60, 0x02], "a 608A");
    assert_eq!(block[12], 0xee, "SN[8]");
    assert_eq!(dev.serial()[8], 0xee);
    assert_eq!(&dev.serial()[0..2], &[0x01, 0x23]);
    // §2.2.4: the address byte holds the seven-bit address in bits 7:1.
    assert_eq!(block[16], DEFAULT_ADDRESS << 1);
}

// ---------------------------------------------------------------------------
// The zones and their locks
// ---------------------------------------------------------------------------

#[test]
fn lock_config_with_a_wrong_crc_fails_and_with_the_right_one_flips_lockconfig_to_0x00() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(dev.config()[LOCKCONFIG_OFFSET], UNLOCKED);

    // §9.2, `Lock`: `param2` is a CRC-16 of the zone being frozen, so the host
    // and the part have to agree about what is in it.
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x00, 0x1234, &[])),
        STATUS_MISCOMPARE
    );
    assert_eq!(dev.config()[LOCKCONFIG_OFFSET], UNLOCKED, "still unlocked");

    let summary = u16::from_le_bytes(crc16(&dev.config()));
    assert_eq!(status(&dev, &bus, &command(OP_LOCK, 0x00, summary, &[])), 0);
    assert_eq!(dev.config()[LOCKCONFIG_OFFSET], LOCKED);
    // §2.2: and it only happens once.
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x00, summary, &[])),
        STATUS_EXEC
    );
}

#[test]
fn the_data_zone_cannot_be_locked_first_or_read_before_it_is() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    // §2.2: the configuration zone locks first — the data zone's rules live in
    // it, and freezing the data under changeable rules would mean nothing.
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x81, 0x0000, &[])),
        STATUS_EXEC
    );
    // §2.1: and nothing may be read out of the data zone until it is locked.
    assert_eq!(
        status(&dev, &bus, &command(OP_READ, 0x82, 0x0000, &[])),
        STATUS_EXEC
    );
}

/// The fixture with slot 0 holding a P-256 private key that may be locked on
/// its own: `KeyConfig` `01B3` — `Private`, `PubInfo`, `KeyType` 4, `Lockable`
/// (bit 5), `ReqRandom`, `ReqAuth` — as a bootloader provisions it (#195).
/// Nothing is locked; the caller locks what it needs.
fn lockable_slot_0() -> (Atecc, Arc<I2cBus>) {
    let mut config = config_image();
    config[KEYCONFIG_OFFSET] = 0xb3;
    config[KEYCONFIG_OFFSET + 1] = 0x01;
    let (dev, bus) = build(&[
        ("config", Value::Media(Media::new("config", config))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    (dev, bus)
}

/// `SlotLocked`, bytes 88 and 89, as the word a host reads back.
fn slot_locked_word(dev: &Atecc) -> u16 {
    let config = dev.config();
    u16::from_le_bytes([config[SLOTLOCKED_OFFSET], config[SLOTLOCKED_OFFSET + 1]])
}

#[test]
fn a_slot_lock_ignores_the_summary_crc() {
    // #195, the provisioning sequence: configuration locked with the CRC
    // skipped, a key made in slot 0, then `17 02 0000`. DS20005927A §9.10:
    // "This summary digest (CRC) is always ignored when locking an individual
    // slot", and Table 9-31 has Mode<7> "ignored when locking individual data
    // slots"; DS40002138A §5.1.3.1 (ATECC608A-TFLXTLS): "the Summary CRC and
    // Data fields are ignored".
    let (dev, bus) = lockable_slot_0();
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x80, 0x0000, &[])),
        STATUS_OK
    );
    let public = call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0000, &[]));
    assert_eq!(public.len(), 64, "GenKey made a key in slot 0");
    assert_eq!(slot_locked_word(&dev), 0xffff);
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x02, 0x0000, &[])),
        STATUS_OK
    );
    assert_eq!(slot_locked_word(&dev), 0xfffe, "slot 0 reads locked");
    // A slot locked on its own is not written again, data zone or not
    // (§2.4.3, Table 2-15).
    assert_eq!(
        status(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0000, &[])),
        STATUS_EXEC
    );
    // And it locks once: "This command fails if the designated area is
    // already locked" (§9.10).
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x02, 0x0000, &[])),
        STATUS_EXEC
    );
}

#[test]
fn a_slot_lock_takes_any_summary_and_either_mode_7() {
    // The summary is ignored, not required to be zero: a host that sends the
    // slot's CRC, or garbage, or sets Mode<7>, locks the slot just the same.
    for (mode, param2) in [(0x02u8, 0x1234u16), (0x82, 0x0000), (0x82, 0xbeef)] {
        let (dev, bus) = lockable_slot_0();
        assert_eq!(
            status(&dev, &bus, &command(OP_LOCK, 0x80, 0x0000, &[])),
            STATUS_OK
        );
        assert_eq!(
            status(&dev, &bus, &command(OP_LOCK, mode, param2, &[])),
            STATUS_OK,
            "mode {mode:#04x} summary {param2:#06x}"
        );
        assert_eq!(slot_locked_word(&dev), 0xfffe);
    }
}

#[test]
fn a_slot_lock_still_needs_a_locked_config_and_a_lockable_slot() {
    let (dev, bus) = lockable_slot_0();
    // §2.4.3: `Lockable` governs `Lock` "After the configuration zone is
    // locked"; before it, `SlotLocked` is the `Write` command's to set.
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x02, 0x0000, &[])),
        STATUS_EXEC,
        "configuration zone unlocked"
    );
    assert_eq!(slot_locked_word(&dev), 0xffff);
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x80, 0x0000, &[])),
        STATUS_OK
    );
    // Table 2-15: SlotLocked 1, Lockable 0 is "Writeable but not lockable".
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x02 | (1 << 2), 0x0000, &[])),
        STATUS_EXEC,
        "slot 1 is not Lockable"
    );
    assert_eq!(slot_locked_word(&dev), 0xffff);
}

#[test]
fn a_zone_lock_checks_its_summary_and_the_data_summary_skips_private_keys() {
    let (dev, bus) = lockable_slot_0();
    let config_crc = u16::from_le_bytes(crc16(&dev.config()));
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x00, config_crc ^ 1, &[])),
        STATUS_MISCOMPARE
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x00, config_crc, &[])),
        STATUS_OK
    );
    // DS20005927A §9.10: "The slot contents are concatenated in numerical
    // order ... Slots that are configured to contain an ECC private key are
    // never included in the summary CRC calculation. The OTP zone is then
    // concatenated after the last Data slot". Slots 0, 1 and 2 are private
    // here.
    let otp = dev.shared.state.lock().otp.clone();
    let mut summed = Vec::new();
    for slot in 3..SLOTS {
        summed.extend(dev.slot(slot).unwrap());
    }
    summed.extend_from_slice(&otp);
    let data_crc = u16::from_le_bytes(crc16(&summed));
    let mut everything = Vec::new();
    for slot in 0..SLOTS {
        everything.extend(dev.slot(slot).unwrap());
    }
    everything.extend_from_slice(&otp);
    let with_keys = u16::from_le_bytes(crc16(&everything));
    assert_ne!(with_keys, data_crc, "the fixture tells the two apart");
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x01, with_keys, &[])),
        STATUS_MISCOMPARE
    );
    assert_eq!(dev.config()[LOCKVALUE_OFFSET], UNLOCKED);
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x01, data_crc, &[])),
        STATUS_OK
    );
    assert_eq!(dev.config()[LOCKVALUE_OFFSET], LOCKED);
}

#[test]
fn lock_mode_bits_that_must_be_zero_are_a_parse_error() {
    // Table 9-31: bit 6 "Unused, must be zero"; bits 5-2 "must be zero"
    // unless bits 1-0 are `10`; `11` is "Illegal value". Table 9-3: a parse
    // error is "parameters are illegal regardless of the state".
    let (dev, bus) = lockable_slot_0();
    for mode in [0x03u8, 0x83, 0x40, 0x42, 0x04, 0x84, 0x3d, 0xc1] {
        assert_eq!(
            status(&dev, &bus, &command(OP_LOCK, mode, 0x0000, &[])),
            STATUS_PARSE,
            "mode {mode:#04x}"
        );
    }
    assert_eq!(dev.config()[LOCKCONFIG_OFFSET], UNLOCKED);
}

#[test]
fn reading_an_issecret_slot_is_an_execution_error_and_writing_a_never_slot_too() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);

    // §2.2.5: `SlotConfig.IsSecret` means the slot never leaves the part in
    // the clear. Slot 0 holds the symmetric key the MAC tests use.
    assert_eq!(
        status(&dev, &bus, &command(OP_READ, 0x82, 0x0000, &[])),
        STATUS_EXEC
    );
    // Slot 9 is not secret, so the same command against it works.
    let out = call(&dev, &bus, &command(OP_READ, 0x82, 0x0048, &[]));
    assert_eq!(out.len(), 32);

    // `WriteConfig` = never, on slot 3.
    let payload = [0xa5u8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0018, &payload)),
        STATUS_EXEC
    );
    // And the same write into slot 9 lands.
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0048, &payload)),
        STATUS_OK
    );
    assert_eq!(&dev.slot(9).unwrap()[0..32], &payload);
}

#[test]
fn the_first_sixteen_config_bytes_and_the_lock_bytes_are_not_writable() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    // §2.2: bytes 0 through 15 are the serial number, the revision and the
    // interface, and no host writes them.
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x00, 0x0000, &[1, 2, 3, 4])),
        STATUS_EXEC
    );
    // The lock bytes belong to `Lock`.
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_WRITE, 0x00, 0x0015, &[0x00, 0x00, 0xff, 0xff])
        ),
        STATUS_EXEC
    );
    // A configuration byte above the fixed head is writable while unlocked...
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_WRITE, 0x00, 0x0005, &[0xaa, 0xbb, 0xcc, 0xdd])
        ),
        STATUS_OK
    );
    assert_eq!(dev.config()[20], 0xaa);
    // ...and not after (§2.2: `UpdateExtra` is the only way in).
    let summary = u16::from_le_bytes(crc16(&dev.config()));
    assert_eq!(status(&dev, &bus, &command(OP_LOCK, 0x00, summary, &[])), 0);
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_WRITE, 0x00, 0x0005, &[0x11, 0x22, 0x33, 0x44])
        ),
        STATUS_EXEC
    );
    // `UpdateExtra` moves `UserExtra` off zero exactly once.
    assert_eq!(
        status(&dev, &bus, &command(OP_UPDATEEXTRA, 0x00, 0x0042, &[])),
        STATUS_OK
    );
    assert_eq!(dev.config()[USEREXTRA_OFFSET], 0x42);
    assert_eq!(
        status(&dev, &bus, &command(OP_UPDATEEXTRA, 0x00, 0x0043, &[])),
        STATUS_EXEC
    );
}

// ---------------------------------------------------------------------------
// Randomness, counters
// ---------------------------------------------------------------------------

#[test]
fn random_before_the_config_zone_is_locked_is_the_fixed_pattern_and_after_is_seeded() {
    let (dev, bus) = blank();
    wake(&bus);
    let _ = read_packet(&bus);
    // §9.2, `Random`: an unlocked part does not generate random numbers, it
    // answers `FFFF0000` over and over — which is what stops a provisioning
    // script from mistaking a blank part for a working one.
    let fixed = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_eq!(fixed.len(), 32);
    for chunk in fixed.chunks(4) {
        assert_eq!(chunk, [0xff, 0xff, 0x00, 0x00]);
    }

    let summary = u16::from_le_bytes(crc16(&dev.config()));
    assert_eq!(status(&dev, &bus, &command(OP_LOCK, 0x00, summary, &[])), 0);
    let first = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    let second = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_ne!(first, fixed, "a locked part draws from the stream");
    assert_ne!(first, second, "and moves along it");
}

#[test]
fn the_entropy_meter_counts_random_as_delivered_and_genkey_as_internal() {
    use crate::core::EntropyReading;
    let (dev, bus) = blank();
    let meter = Device::export(&dev, ExportId::ENTROPY_METER)
        .and_then(|e| EntropyMeter::from_export(&e))
        .expect("the part publishes a meter");
    assert!(Arc::ptr_eq(&meter, dev.entropy_meter()));
    wake(&bus);
    let _ = read_packet(&bus);
    // An unlocked part's fixed pattern is not randomness.
    call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_eq!(meter.read(), EntropyReading::default());

    let (dev, bus) = provisioned();
    let meter = Arc::clone(dev.entropy_meter());
    wake(&bus);
    let _ = read_packet(&bus);
    call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_eq!(
        meter.read(),
        EntropyReading::default()
            .with_draws(1)
            .with_delivered(32)
            .with_internal(0)
    );
    // A random `Nonce` returns its `RandOut`: delivered, once.
    call(&dev, &bus, &command(OP_NONCE, 0x00, 0x0000, &[0x11; 20]));
    assert_eq!((meter.draws(), meter.delivered()), (2, 64));
    // A pass-through `Nonce` draws nothing.
    let digest = Sha256::digest(b"signed");
    status(
        &dev,
        &bus,
        &command(OP_NONCE, 0x03, 0x0000, digest.as_ref()),
    );
    assert_eq!(meter.draws(), 2);

    // `GenKey` create keeps its bytes: internal only, at least one candidate.
    call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0001, &[]));
    let after_genkey = meter.read();
    assert_eq!(after_genkey.draws, 3);
    assert_eq!(after_genkey.delivered, 64, "GenKey delivers nothing");
    assert!(after_genkey.internal >= 32 && after_genkey.internal % 32 == 0);
    // Recomputing the public key draws nothing.
    call(&dev, &bus, &command(OP_GENKEY, 0x00, 0x0001, &[]));
    assert_eq!(meter.read(), after_genkey);
    // `Sign` consumes its `k`.
    call(&dev, &bus, &command(OP_SIGN, 0x80, 0x0001, &[]));
    assert_eq!(meter.draws(), 4);
    assert_eq!(meter.internal(), after_genkey.internal + 32);
    assert_eq!(meter.delivered(), 64);

    // A snapshot neither carries nor rewinds it.
    let before = meter.read();
    let bytes = save(&dev);
    let (other, _bus) = provisioned();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "atecc",
            ATECC_CLASS.name,
            ATECC_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(other.entropy_meter().read(), EntropyReading::default());
    dev.load(&mut chunk.reader()).unwrap();
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(meter.read(), before);
}

#[test]
fn counter_increments_and_saturates_at_2_097_151() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let read = |dev: &Atecc| {
        let out = call(dev, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[]));
        u32::from_le_bytes([out[0], out[1], out[2], out[3]])
    };
    let bump = |dev: &Atecc| call(dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));

    assert_eq!(read(&dev), 0);
    assert_eq!(bump(&dev), 1u32.to_le_bytes());
    assert_eq!(bump(&dev), 2u32.to_le_bytes());
    assert_eq!(read(&dev), 2);
    // The other counter is its own.
    let other = call(&dev, &bus, &command(OP_COUNTER, 0x00, 0x0001, &[]));
    assert_eq!(other, 0u32.to_le_bytes());
    // There is no third one.
    assert_eq!(
        status(&dev, &bus, &command(OP_COUNTER, 0x00, 0x0002, &[])),
        STATUS_PARSE
    );

    // §9.2: the counter is 21 bits and monotonic. Rather than clock two million
    // commands through the bus, put it one short of the limit and check the
    // wall is there.
    dev.set_counter_for_test(0, COUNTER_MAX - 1);
    assert_eq!(bump(&dev), COUNTER_MAX.to_le_bytes());
    assert_eq!(
        status(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[])),
        STATUS_EXEC,
        "at the limit the increment fails rather than wrapping"
    );
    assert_eq!(read(&dev), COUNTER_MAX);
}

// ---------------------------------------------------------------------------
// The digest commands
// ---------------------------------------------------------------------------

#[test]
fn sha_start_update_end_of_abc_matches_fips_180_4() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    // FIPS 180-4's own worked example: SHA-256("abc").
    const ABC: [u8; 32] = [
        0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22,
        0x23, 0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00,
        0x15, 0xad,
    ];
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x00, 0x0000, &[])),
        STATUS_OK
    );
    let digest = call(&dev, &bus, &command(OP_SHA, 0x02, 0x0003, b"abc"));
    assert_eq!(digest, ABC.to_vec());

    // And a message that needs a whole 64-byte block through `Update`.
    let block = [0x61u8; 64];
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x00, 0x0000, &[])),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x01, 0x0040, &block)),
        STATUS_OK
    );
    let digest = call(&dev, &bus, &command(OP_SHA, 0x02, 0x0003, b"abc"));
    let mut expect = Vec::new();
    expect.extend_from_slice(&block);
    expect.extend_from_slice(b"abc");
    assert_eq!(digest, Sha256::digest(&expect).to_vec());
    // §9.2: the digest also lands in TempKey, which is what lets a host sign a
    // message longer than a nonce.
    assert_eq!(dev.temp_key_for_test(), Some(Sha256::digest(&expect)));
}

#[test]
fn nonce_then_gendig_then_mac_reproduces_the_datasheet_message_construction() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);

    // A pass-through nonce, so the test knows exactly what TempKey holds
    // (§9.2, `Nonce` mode 3).
    let nonce = [0x5au8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &nonce)),
        STATUS_OK
    );

    // `GenDig` on slot 0 folds the key into TempKey. §9.2's table:
    //   SHA-256(KeyValue ‖ Opcode ‖ Zone ‖ KeyID[2] ‖ SN[8] ‖ SN[0:1] ‖ 0×25
    //           ‖ TempKey)
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0000, &[])),
        STATUS_OK
    );
    let serial = dev.serial();
    let mut msg = Vec::new();
    msg.extend_from_slice(&KEY0);
    msg.push(OP_GENDIG);
    msg.push(0x02);
    msg.extend_from_slice(&[0x00, 0x00]);
    msg.push(serial[8]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&[0u8; 25]);
    msg.extend_from_slice(&nonce);
    assert_eq!(msg.len(), 96, "§9.2's GenDig message is 96 bytes");
    let expect_temp = Sha256::digest(&msg);
    assert_eq!(dev.temp_key_for_test(), Some(expect_temp));

    // And now a `MAC` with both halves taken from TempKey, whose message is
    // §9.2's 88-byte layout. Mode bit 2 has to agree with TempKey.SourceFlag,
    // which is "input" here because the nonce was a pass-through one.
    let mode = 0x07u8;
    let out = call(&dev, &bus, &command(OP_MAC, mode, 0x0000, &[]));
    let mut msg = Vec::new();
    msg.extend_from_slice(&expect_temp);
    msg.extend_from_slice(&expect_temp);
    msg.push(OP_MAC);
    msg.push(mode);
    msg.extend_from_slice(&[0x00, 0x00]);
    msg.extend_from_slice(&[0u8; 8]);
    msg.extend_from_slice(&[0u8; 3]);
    msg.push(serial[8]);
    msg.extend_from_slice(&[0u8; 4]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&[0u8; 2]);
    assert_eq!(msg.len(), 88, "§9.2's MAC message is 88 bytes");
    assert_eq!(out, Sha256::digest(&msg).to_vec());

    // The source-flag check itself: claiming the nonce was internally
    // generated when it was not is refused.
    assert_eq!(
        status(&dev, &bus, &command(OP_MAC, 0x03, 0x0000, &[])),
        STATUS_EXEC
    );
}

#[test]
fn a_mac_over_a_challenge_uses_the_slot_key_and_checkmac_agrees_with_it() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let serial = dev.serial();

    // Mode 0: the key from the slot, the challenge from the packet.
    let challenge = [0x33u8; 32];
    let out = call(&dev, &bus, &command(OP_MAC, 0x00, 0x0000, &challenge));
    let mut msg = Vec::new();
    msg.extend_from_slice(&KEY0);
    msg.extend_from_slice(&challenge);
    msg.push(OP_MAC);
    msg.push(0x00);
    msg.extend_from_slice(&[0x00, 0x00]);
    msg.extend_from_slice(&[0u8; 11]);
    msg.push(serial[8]);
    msg.extend_from_slice(&[0u8; 4]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&[0u8; 2]);
    assert_eq!(out, Sha256::digest(&msg).to_vec());

    // `CheckMac` is the same message with the client's own copies of the
    // trailing fields. A client that computed it correctly gets 0x00 back and
    // one that did not gets the miscompare status of §9.3.
    let other = [0u8; 13];
    let mut msg = Vec::new();
    msg.extend_from_slice(&KEY0);
    msg.extend_from_slice(&challenge);
    msg.extend_from_slice(&other[0..4]);
    msg.extend_from_slice(&[0u8; 8]);
    msg.extend_from_slice(&other[4..7]);
    msg.push(serial[8]);
    msg.extend_from_slice(&other[7..11]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&other[11..13]);
    let response = Sha256::digest(&msg);
    let mut data = Vec::new();
    data.extend_from_slice(&challenge);
    data.extend_from_slice(response.as_ref());
    data.extend_from_slice(&other);
    assert_eq!(
        status(&dev, &bus, &command(OP_CHECKMAC, 0x00, 0x0000, &data)),
        STATUS_OK
    );

    data[40] ^= 0x01;
    assert_eq!(
        status(&dev, &bus, &command(OP_CHECKMAC, 0x00, 0x0000, &data)),
        STATUS_MISCOMPARE
    );
}

#[test]
fn hmac_is_rfc_2104_over_the_mac_layout_and_the_608_does_not_have_it() {
    let (dev, bus) = build(&[
        ("part", Value::Str("atecc508a".into())),
        ("config", Value::Media(Media::new("config", config_image()))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("data".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    let nonce = [0x5au8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &nonce)),
        STATUS_OK
    );
    let out = call(&dev, &bus, &command(OP_HMAC, 0x04, 0x0000, &[]));
    let serial = dev.serial();
    let mut msg = Vec::new();
    msg.extend_from_slice(&[0u8; 32]);
    msg.extend_from_slice(&nonce);
    msg.push(OP_HMAC);
    msg.push(0x04);
    msg.extend_from_slice(&[0x00, 0x00]);
    msg.extend_from_slice(&[0u8; 11]);
    msg.push(serial[8]);
    msg.extend_from_slice(&[0u8; 4]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&[0u8; 2]);
    assert_eq!(out, HmacSha256::mac(&KEY0, &msg).to_vec());

    // The 608 dropped the command (`KDF` took its place).
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_HMAC, 0x04, 0x0000, &[])),
        STATUS_PARSE
    );
}

#[test]
fn a_random_nonce_hashes_the_datasheet_s_fifty_five_byte_message() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let num_in = [0x11u8; 20];
    let rand_out = call(&dev, &bus, &command(OP_NONCE, 0x00, 0x0000, &num_in));
    assert_eq!(rand_out.len(), 32);
    // §9.2's `Nonce` table: TempKey = SHA-256(RandOut ‖ NumIn ‖ Opcode ‖ Mode
    // ‖ LSB(Param2)).
    let mut msg = Vec::new();
    msg.extend_from_slice(&rand_out);
    msg.extend_from_slice(&num_in);
    msg.push(OP_NONCE);
    msg.push(0x00);
    msg.push(0x00);
    assert_eq!(msg.len(), 55);
    assert_eq!(dev.temp_key_for_test(), Some(Sha256::digest(&msg)));
}

// ---------------------------------------------------------------------------
// The public-key commands
// ---------------------------------------------------------------------------

#[test]
fn genkey_then_sign_then_verify_round_trips_on_p256() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);

    // §9.2, `GenKey` mode 0x04: a new private key in slot 1, and its public key
    // on the wire as X ‖ Y.
    let public = call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0001, &[]));
    assert_eq!(public.len(), 64);
    // Mode 0x00 recomputes the public key from the stored private one, which
    // has to give the same answer.
    let again = call(&dev, &bus, &command(OP_GENKEY, 0x00, 0x0001, &[]));
    assert_eq!(again, public);

    // Something to sign: a digest in TempKey.
    let digest = Sha256::digest(b"the message the host wants signed");
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_NONCE, 0x03, 0x0000, digest.as_ref())
        ),
        STATUS_OK
    );
    let sig = call(&dev, &bus, &command(OP_SIGN, 0x80, 0x0001, &[]));
    assert_eq!(sig.len(), 64);

    // The device's own `Verify`, external mode: signature then public key.
    let mut data = sig.clone();
    data.extend_from_slice(&public);
    assert_eq!(
        status(&dev, &bus, &command(OP_VERIFY, 0x02, 0x0000, &data)),
        STATUS_OK
    );
    // A tampered signature is a miscompare, not a success.
    let mut bad = data.clone();
    bad[0] ^= 0x01;
    assert_eq!(
        status(&dev, &bus, &command(OP_VERIFY, 0x02, 0x0000, &bad)),
        STATUS_MISCOMPARE
    );

    // And `Verify` stored mode, against a public key written into slot 9. §2.1
    // pads X and Y to 36 bytes apiece with four leading zeros.
    let mut block0 = [0u8; 32];
    block0[4..32].copy_from_slice(&public[0..28]);
    let mut block1 = [0u8; 32];
    block1[0..4].copy_from_slice(&public[28..32]);
    block1[8..32].copy_from_slice(&public[32..56]);
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0048, &block0)),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0148, &block1)),
        STATUS_OK
    );
    // The slot is 72 bytes, so the last eight are two four-byte writes rather
    // than a third block — which is itself the §2.1 geometry being checked.
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_WRITE, 0x02, 0x0248, &public[56..60])
        ),
        STATUS_OK
    );
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_WRITE, 0x02, 0x0249, &public[60..64])
        ),
        STATUS_OK
    );
    // And a 32-byte write of block 2, which runs off the end of the slot,
    // keeps the eight bytes that fit and drops the rest: what a Coldcard's
    // three-block writes of its 72-byte slots rely on (rsemu #27's comment,
    // §6). The slot after it is untouched.
    let next = dev.slot(10).unwrap();
    let mut block = [0x5au8; 32];
    block[..8].copy_from_slice(&public[56..64]);
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0248, &block)),
        STATUS_OK
    );
    assert_eq!(&dev.slot(9).unwrap()[64..72], &public[56..64]);
    assert_eq!(dev.slot(10).unwrap(), next);
    // Read back, block 2 is the slot's last eight bytes and zeros.
    let out = call(&dev, &bus, &command(OP_READ, 0x82, 0x0248, &[]));
    assert_eq!(&out[..8], &public[56..64]);
    assert_eq!(&out[8..], &[0u8; 24]);
    assert_eq!(
        status(&dev, &bus, &command(OP_VERIFY, 0x00, 0x0009, &sig)),
        STATUS_OK
    );
}

#[test]
fn sign_verifies_against_an_independent_witness_and_the_rfc_6979_vector() {
    // The point of this test: the device's own `Verify` is not evidence. A
    // consistently wrong curve would sign and verify happily with itself.
    //
    // So the signature is checked twice against something that is not this
    // model — once with `purecrypto`'s verifier directly, and once against the
    // published vector of **RFC 6979 A.2.5** (P-256, SHA-256, the message
    // "sample"), which also pins the *deterministic nonce*: the same key and
    // message must produce those exact bytes, not merely a valid signature.
    const X: [u8; 32] = [
        0xc9, 0xaf, 0xa9, 0xd8, 0x45, 0xba, 0x75, 0x16, 0x6b, 0x5c, 0x21, 0x57, 0x67, 0xb1, 0xd6,
        0x93, 0x4e, 0x50, 0xc3, 0xdb, 0x36, 0xe8, 0x9b, 0x12, 0x7b, 0x8a, 0x62, 0x2b, 0x12, 0x0f,
        0x67, 0x21,
    ];
    const R: [u8; 32] = [
        0xef, 0xd4, 0x8b, 0x2a, 0xac, 0xb6, 0xa8, 0xfd, 0x11, 0x40, 0xdd, 0x9c, 0xd4, 0x5e, 0x81,
        0xd6, 0x9d, 0x2c, 0x87, 0x7b, 0x56, 0xaa, 0xf9, 0x91, 0xc3, 0x4d, 0x0e, 0xa8, 0x4e, 0xaf,
        0x37, 0x16,
    ];
    const S: [u8; 32] = [
        0xf7, 0xcb, 0x1c, 0x94, 0x2d, 0x65, 0x7c, 0x41, 0xd4, 0x36, 0xc7, 0xa1, 0xb6, 0xe2, 0x9f,
        0x65, 0xf3, 0xe9, 0x00, 0xdb, 0xb9, 0xaf, 0xf4, 0x06, 0x4d, 0xc4, 0xab, 0x2f, 0x84, 0x3a,
        0xcd, 0xa8,
    ];

    let (dev, bus) = half_locked();
    wake(&bus);
    let _ = read_packet(&bus);

    // §9.2, `PrivWrite`: the host chooses the key, which is what makes a known
    // answer possible at all. Four leading zeros, then the 32-byte key.
    let mut payload = vec![0u8; 4];
    payload.extend_from_slice(&X);
    assert_eq!(
        status(&dev, &bus, &command(OP_PRIVWRITE, 0x00, 0x0001, &payload)),
        STATUS_OK
    );

    let digest = Sha256::digest(b"sample");
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_NONCE, 0x03, 0x0000, digest.as_ref())
        ),
        STATUS_OK
    );
    let sig = call(&dev, &bus, &command(OP_SIGN, 0x80, 0x0001, &[]));

    // The witness, one: RFC 6979 A.2.5's own r and s.
    assert_eq!(&sig[0..32], &R, "RFC 6979 A.2.5 r");
    assert_eq!(&sig[32..64], &S, "RFC 6979 A.2.5 s");

    // The witness, two: an implementation that is not this device's command
    // path, given the public key the device derived.
    let public = call(&dev, &bus, &command(OP_GENKEY, 0x00, 0x0001, &[]));
    let mut sec1 = [0u8; 65];
    sec1[0] = 0x04;
    sec1[1..65].copy_from_slice(&public);
    let key = EcdsaPublicKey::from_sec1(&sec1).expect("a point on P-256");
    let mut raw = [0u8; 64];
    raw.copy_from_slice(&sig);
    let signature = Signature::from_bytes(&raw);
    key.verify_prehash(digest.as_ref(), &signature)
        .expect("the signature verifies outside the device");
    // And does not verify over a different digest.
    let other = Sha256::digest(b"not sample");
    assert!(key.verify_prehash(other.as_ref(), &signature).is_err());
}

#[test]
fn ecdh_agrees_with_the_other_side_of_the_exchange() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let device_public = call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0002, &[]));

    // The host's own key pair, from a fixed private key so the test is a known
    // answer rather than a coincidence.
    let host_private = [0x2bu8; 32];
    let host = EcdhPrivateKey::from_bytes(&host_private).expect("a legal scalar");
    let host_public = host.public_key().to_sec1();

    let shared = call(
        &dev,
        &bus,
        &command(OP_ECDH, 0x00, 0x0002, &host_public[1..65]),
    );
    // The other side of the exchange, computed here: X of d_host · Q_device.
    let mut sec1 = [0u8; 65];
    sec1[0] = 0x04;
    sec1[1..65].copy_from_slice(&device_public);
    let peer = EcdsaPublicKey::from_sec1(&sec1).expect("a point on P-256");
    assert_eq!(shared, host.diffie_hellman(&peer).unwrap().to_vec());
}

#[test]
fn a_key_command_against_a_slot_that_is_not_a_key_slot_is_refused() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    // Slot 9 is a public-key slot: `KeyConfig.Private` is clear, so there is no
    // private key in it to generate, sign with or exchange.
    for packet in [
        command(OP_GENKEY, 0x04, 0x0009, &[]),
        command(OP_SIGN, 0x80, 0x0009, &[]),
    ] {
        assert_eq!(status(&dev, &bus, &packet), STATUS_EXEC);
    }
}

#[test]
fn the_608_has_an_aes_engine_and_the_508a_does_not() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    // §9.2, `AES`: one block, under the key in a slot. The expected answer is
    // FIPS 197's own primitive, called here rather than by the device.
    let plain = [0x44u8; 16];
    let out = call(&dev, &bus, &command(OP_AES, 0x00, 0x0000, &plain));
    let mut key = [0u8; 16];
    key.copy_from_slice(&KEY0[0..16]);
    let mut expect = plain;
    Aes128::new(&key).encrypt_block(&mut expect);
    assert_eq!(out, expect.to_vec());
    // And back again.
    let round = call(&dev, &bus, &command(OP_AES, 0x01, 0x0000, &out));
    assert_eq!(round, plain.to_vec());

    let (dev, bus) = build(&[
        ("part", Value::Str("atecc508a".into())),
        ("config", Value::Media(Media::new("config", config_image()))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("data".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_AES, 0x00, 0x0000, &plain)),
        STATUS_PARSE
    );
}

// ---------------------------------------------------------------------------
// Encrypted write
// ---------------------------------------------------------------------------

#[test]
fn an_encrypted_write_is_xored_with_the_session_key_and_carries_a_mac() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);

    // The session key: a pass-through nonce folded with slot 0's key, which is
    // what a host does before an encrypted write (§9.2, `Write`).
    let nonce = [0x77u8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &nonce)),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0000, &[])),
        STATUS_OK
    );
    let session = dev.temp_key_for_test().expect("GenDig left a session key");

    let plain = [0x5cu8; 32];
    let mode = 0xc2u8; // 32 bytes | encrypted | data zone
    let param2 = 0x0048u16; // slot 9, block 0
    let mut data: Vec<u8> = plain
        .iter()
        .zip(session.iter())
        .map(|(p, k)| p ^ k)
        .collect();
    let serial = dev.serial();
    let mut msg = Vec::new();
    msg.extend_from_slice(&session);
    msg.push(OP_WRITE);
    msg.push(mode);
    msg.extend_from_slice(&param2.to_le_bytes());
    msg.push(serial[8]);
    msg.extend_from_slice(&serial[0..2]);
    msg.extend_from_slice(&[0u8; 25]);
    msg.extend_from_slice(&plain);
    let mac = Sha256::digest(&msg);
    data.extend_from_slice(mac.as_ref());

    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, mode, param2, &data)),
        STATUS_OK
    );
    assert_eq!(&dev.slot(9).unwrap()[0..32], &plain);

    // A bit flipped in the ciphertext no longer matches the MAC, which is the
    // whole point of sending one.
    data[0] ^= 0x01;
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, mode, param2, &data)),
        STATUS_MISCOMPARE
    );
}

// ---------------------------------------------------------------------------
// Power and the watchdog
// ---------------------------------------------------------------------------

#[test]
fn sda_held_low_past_twlo_wakes_an_i2c_part() {
    // §6.1: the wake is SDA low for tWLO, whoever holds it there. A BitBox02
    // drives the pin as a GPIO for the pulse and then hands it back to its
    // I²C controller; the part sees only the pin.
    let (dev, bus) = build(&[("watchdog-ticks", Value::Uint(0))]);
    let src = WireId::new(7);
    let pin = dev.sink(line::SDA_NAME, &[src]).expect("an SDA pin");
    pin.sink.set_level(src, pin.line, Level::High);
    pin.sink.set_level(src, pin.line, Level::Low);
    dev.advance_to(29);
    pin.sink.set_level(src, pin.line, Level::High);
    assert!(
        !dev.awake(),
        "29 µs is shorter than the 30 µs this model takes"
    );
    pin.sink.set_level(src, pin.line, Level::Low);
    dev.advance_to(29 + 60);
    pin.sink.set_level(src, pin.line, Level::High);
    assert!(dev.awake(), "60 µs is a wake");
    assert_eq!(read_packet(&bus), WAKE_TOKEN.to_vec());
}

#[test]
fn slots_locked_comes_up_locked_on_a_data_locked_part_only() {
    let slot_locked = |dev: &Atecc| {
        let s = dev.shared.state.lock();
        u16::from_le_bytes([s.config[SLOTLOCKED_OFFSET], s.config[SLOTLOCKED_OFFSET + 1]])
    };
    let props = |lock: &str| {
        [
            ("config", Value::Media(Media::new("config", config_image()))),
            ("data", Value::Media(Media::new("data", data_image()))),
            ("lock", Value::Str(lock.into())),
            ("slots-locked", Value::Uint(0b111)),
        ]
    };
    let (dev, _) = build(&props("data"));
    assert_eq!(
        slot_locked(&dev),
        0xfff8,
        "slots 0-2 locked: their bits clear"
    );
    let (dev, _) = build(&props("config"));
    assert_eq!(
        slot_locked(&dev),
        0xffff,
        "no slot locks before the data zone does"
    );
}

#[test]
fn the_hex_and_counter_properties_are_the_media_written_out() {
    let hex: alloc::string::String = config_image()
        .chunks(8)
        .map(|row| {
            row.iter()
                .map(|b| alloc::format!("{b:02x}"))
                .collect::<alloc::string::String>()
        })
        .collect::<Vec<_>>()
        .join("\n  ");
    let (a, _) = build(&[
        ("config-hex", Value::Str(hex)),
        ("counter0", Value::Uint(1_366_651)),
        ("counter1", Value::Uint(5)),
    ]);
    let (b, _) = build(&[("config", Value::Media(Media::new("config", config_image())))]);
    let config = a.shared.state.lock().config.clone();
    assert_eq!(config, b.shared.state.lock().config);
    assert_eq!(a.shared.state.lock().counters, [1_366_651, 5]);
    let (c, _) = build(&[("data-hex", Value::Str("00112233 4455".into()))]);
    assert_eq!(
        &c.shared.state.lock().data[..7],
        &[0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0xff]
    );
    let mut p = Props::new();
    p.insert("config-hex", Value::Str("0".into()));
    assert!(Atecc::new(&p).is_err(), "an odd digit");
    let mut p = Props::new();
    p.insert("counter0", Value::Uint(u64::from(COUNTER_MAX) + 1));
    assert!(Atecc::new(&p).is_err());
}

#[test]
fn the_device_sleeps_after_the_watchdog_and_needs_a_new_wake() {
    // The default watchdog, this time: §6.3's tWATCHDOG, after which the part
    // puts *itself* to sleep with nobody talking to it. Firmware that does not
    // know this desyncs, which is why the model has it.
    let (dev, bus) = build(&[]);
    wake(&bus);
    assert!(dev.awake());
    let _ = read_packet(&bus);

    dev.advance_to(DEFAULT_WATCHDOG_TICKS - 1);
    assert!(dev.awake(), "still inside tWATCHDOG");
    dev.advance_to(DEFAULT_WATCHDOG_TICKS);
    assert!(!dev.awake(), "§6.3: the part sleeps by itself");
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Nack
    );
    bus.stop();

    // And a second wake brings it back, with the token again.
    wake(&bus);
    assert!(dev.awake());
    assert_eq!(read_packet(&bus), WAKE_TOKEN.to_vec());
}

#[test]
fn a_command_that_would_outlast_the_watchdog_is_refused_with_0xee() {
    let (dev, bus) = build(&[]);
    wake(&bus);
    let _ = read_packet(&bus);
    // §6.3: rather than be cut off mid-command, the part refuses one it cannot
    // finish. `GenKey` takes 115 ms, so park the clock 10 ms from the end.
    dev.advance_to(DEFAULT_WATCHDOG_TICKS - 10_000);
    write_word(&bus, WORD_COMMAND, &command(OP_GENKEY, 0x04, 0x0001, &[]));
    // Read it back inside the time that is left, which is the whole point of
    // being told rather than being cut off.
    dev.advance_to(dev.ticks() + 2_000);
    assert_eq!(body(&read_packet(&bus)), vec![STATUS_WATCHDOG]);
}

#[test]
fn exec_scale_stretches_the_datasheet_times_for_a_board_on_another_clock() {
    // §9.4's execution times are milliseconds, and this model spells them in
    // ticks of the board's own domain — the 1 MHz the defaults assume. A board
    // that clocks the part from 8 MHz says so once, here.
    let (dev, bus) = build(&[
        ("exec-scale", Value::Uint(8)),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    write_word(&bus, WORD_COMMAND, &command(OP_INFO, 0x00, 0x0000, &[]));
    // `Info` is one millisecond, so eight thousand ticks of an 8 MHz domain.
    dev.advance_to(7_999);
    assert!(dev.busy(), "one tick short");
    dev.advance_to(8_000);
    assert!(!dev.busy());
    assert_eq!(&body(&read_packet(&bus))[0..4], &dev.part().revnum());
}

#[test]
fn sleep_clears_tempkey_and_idle_keeps_it() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let nonce = [0x21u8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &nonce)),
        STATUS_OK
    );
    assert_eq!(dev.temp_key_for_test(), Some(nonce));

    // §6.2: idle keeps the volatile registers...
    write_word(&bus, WORD_IDLE, &[]);
    assert!(!dev.awake());
    assert_eq!(dev.temp_key_for_test(), Some(nonce));
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(dev.temp_key_for_test(), Some(nonce));

    // ...and sleep does not.
    write_word(&bus, WORD_SLEEP, &[]);
    assert!(!dev.awake());
    assert_eq!(dev.temp_key_for_test(), None);
}

#[test]
fn the_part_nacks_while_a_command_runs_which_is_how_a_driver_polls() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    write_word(&bus, WORD_COMMAND, &command(OP_SIGN, 0x80, 0x0001, &[]));
    assert!(dev.busy());
    // §9.4: while the command runs the part answers nothing at all — the poll
    // loop a driver writes around exactly this.
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Nack
    );
    bus.stop();
    dev.advance_to(dev.ticks() + 60_000);
    assert!(!dev.busy(), "60 ms is the datasheet's maximum for Sign");
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Ack
    );
    bus.stop();
}

// ---------------------------------------------------------------------------
// Determinism
// ---------------------------------------------------------------------------

#[test]
fn two_runs_with_the_same_seed_produce_the_same_random_and_the_same_key() {
    // The claim the whole seed design exists for, and the one a state hash
    // depends on: the same machine file, run twice, deals the same numbers and
    // generates the same key pair.
    let run = |seed: u64, path: &str| {
        let mut p = Props::new();
        p.insert("config", Value::Media(Media::new("config", config_image())));
        p.insert("data", Value::Media(Media::new("data", data_image())));
        p.insert("lock", Value::Str("data".into()));
        p.insert("watchdog-ticks", Value::Uint(0));
        p.insert("seed", Value::Uint(seed));
        let dev = Atecc::new(&p).expect("it builds");
        dev.seed_from_path(path);
        let bus = Arc::new(I2cBus::new());
        bus.attach(dev.slave()).unwrap();
        wake(&bus);
        let _ = read_packet(&bus);
        let random = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
        let public = call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0001, &[]));
        (random, public, dev.serial())
    };

    let first = run(1, "board/atecc");
    let second = run(1, "board/atecc");
    assert_eq!(first, second, "same seed, same path, same everything");

    // A different instance of the same class on the same board is a different
    // stream, because the path goes into the mix (`core::rand::derive_seed`).
    let sibling = run(1, "board/atecc2");
    assert_ne!(first.0, sibling.0, "the random bytes differ");
    assert_ne!(first.1, sibling.1, "and so does the generated key");
    assert_ne!(first.2, sibling.2, "and the serial number");

    // As does a different board seed.
    let reseeded = run(7, "board/atecc");
    assert_ne!(first.0, reseeded.0);
    assert_ne!(first.1, reseeded.1);
}

#[test]
fn realize_is_what_mixes_the_path_in() {
    // The same claim through the real path: `Device::realize` is where the
    // instance name reaches the seed, because `new(props)` has no path.
    let mut p = Props::new();
    p.insert("seed", Value::Uint(1));
    let dev = Atecc::new(&p).expect("it builds");
    let before = dev.stream_seed();
    let hosts = HostObjects::new();
    let mut deferred = Deferred::new();
    let mut ctx = RealizeCtx::new("board/atecc", RequesterId(1), &mut deferred, &hosts);
    Device::realize(&dev, &mut ctx).expect("an ATECC realizes");
    assert_eq!(dev.board_seed(), 1);
    assert_ne!(dev.stream_seed(), before);
    assert_eq!(
        dev.stream_seed(),
        crate::core::rand::derive_seed(1, "board/atecc")
    );
}

#[test]
fn a_reset_rewinds_the_stream_so_a_rerun_deals_the_same_numbers() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let first = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    let second = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_ne!(first, second);

    dev.reset(ResetKind::Cold);
    // A reset is a power cycle: the part comes up asleep (§6).
    assert!(!dev.awake());
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[])),
        first,
        "the stream went back to its seed"
    );
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

#[test]
fn a_part_mid_session_round_trips_to_an_identical_chunk() {
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    // Something in every corner of the state: a stream position, a TempKey, a
    // generated key, a counter and a half-read response.
    let _ = call(&dev, &bus, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    let _ = call(&dev, &bus, &command(OP_GENKEY, 0x04, 0x0001, &[]));
    let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &[0x9u8; 32])),
        STATUS_OK
    );
    write_word(&bus, WORD_COMMAND, &command(OP_INFO, 0x00, 0x0000, &[]));
    dev.advance_to(dev.ticks() + 1_000_000);
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Ack
    );
    assert_eq!(bus.read(Ack::Ack), 7, "the count byte of an Info response");
    bus.stop();

    let bytes = save(&dev);
    let (other, bus2) = provisioned();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "atecc",
            ATECC_CLASS.name,
            ATECC_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();

    // The identical-state-hash property, checked where it is observable: the
    // two parts' saved chunks are byte for byte the same.
    assert_eq!(save(&other), bytes);
    // And the restored part finishes the response the first one was part way
    // through reading, rather than starting it again.
    let rest = {
        assert_eq!(
            bus2.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
            Ack::Ack
        );
        let mut out = Vec::new();
        for i in 0..6 {
            out.push(bus2.read(if i == 5 { Ack::Nack } else { Ack::Ack }));
        }
        bus2.stop();
        out
    };
    assert_eq!(&rest[0..4], &other.part().revnum());
}

/// One device's chunk, on its own.
fn save(dev: &Atecc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("atecc", ATECC_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("atecc", ATECC_CLASS.name, ATECC_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

// ---------------------------------------------------------------------------
// The other link
// ---------------------------------------------------------------------------

#[test]
fn a_wired_master_carries_the_same_packets_a_transactional_one_does() {
    // The claim `docs/buses/low-speed.md` asks for, on a device whose answer is
    // a cryptographic packet rather than a byte of RAM. The single-wire twin of
    // it is `the_swi_transport_carries_the_same_packets_as_i2c`, below: three
    // transports now reach one packet layer.
    let (transactional, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let by_call = call(&transactional, &bus, &command(OP_INFO, 0x00, 0x0000, &[]));

    let (wired, _) = provisioned();
    let master = Arc::new(MasterWires::new());
    let slave = Arc::clone(wired.wires());
    let ids = [
        WireId::new(1),
        WireId::new(2),
        WireId::new(3),
        WireId::new(4),
    ];
    let scl = Wire::builder()
        .sources(&[ids[0], ids[2]])
        .sink(master.sink(line::SCL, &[ids[0], ids[2]]), line::SCL)
        .sink(slave.sink(line::SCL, &[ids[0], ids[2]]), line::SCL)
        .build_shared();
    let sda = Wire::builder()
        .sources(&[ids[1], ids[3]])
        .sink(master.sink(line::SDA, &[ids[1], ids[3]]), line::SDA)
        .sink(slave.sink(line::SDA, &[ids[1], ids[3]]), line::SDA)
        .build_shared();
    master.connect(line::SCL, WireSource::new(Arc::clone(&scl), ids[0]));
    master.connect(line::SDA, WireSource::new(Arc::clone(&sda), ids[1]));
    slave.connect(line::SCL, WireSource::new(Arc::clone(&scl), ids[2]));
    slave.connect(line::SDA, WireSource::new(Arc::clone(&sda), ids[3]));
    master.announce();
    slave.announce();

    // Drive one bus event to completion and say how it ended.
    let step = |op: MasterOp| -> MasterEvent {
        assert!(master.submit(op));
        for _ in 0..64 {
            match master.tick() {
                MasterEvent::Working | MasterEvent::Stretched => {}
                other => return other,
            }
        }
        panic!("{op:?} never finished");
    };
    let run = |ops: &[MasterOp]| {
        for op in ops {
            step(*op);
        }
    };
    // The wake pulse, bit by bit.
    run(&[
        MasterOp::Start,
        MasterOp::Write(WAKE_ADDRESS << 1),
        MasterOp::Stop,
    ]);
    // The command.
    let mut ops = vec![
        MasterOp::Start,
        MasterOp::Write(DEFAULT_ADDRESS << 1),
        MasterOp::Write(WORD_COMMAND),
    ];
    for byte in command(OP_INFO, 0x00, 0x0000, &[]) {
        ops.push(MasterOp::Write(byte));
    }
    ops.push(MasterOp::Stop);
    run(&ops);
    wired.advance_to(wired.ticks() + 1_000_000);

    // And the answer, read back the same way.
    run(&[MasterOp::Start, MasterOp::Write((DEFAULT_ADDRESS << 1) | 1)]);
    let mut packet = Vec::new();
    for i in 0..7 {
        let last = i == 6;
        match step(MasterOp::Read(if last { Ack::Nack } else { Ack::Ack })) {
            MasterEvent::Read(byte) => packet.push(byte),
            other => panic!("a read ended as {other:?}"),
        }
    }
    run(&[MasterOp::Stop]);
    assert_eq!(body(&packet), by_call);
}

// ---------------------------------------------------------------------------
// The single wire (DS40002249B §8)
// ---------------------------------------------------------------------------

/// Put this part on a single wire nothing else can reach.
///
/// The *same object* the I²C fixtures put on a bus, behind the other trait, so
/// a test can drive one device both ways.
fn wire(dev: &Atecc) -> Arc<SwiLink> {
    let link = Arc::new(SwiLink::new());
    link.attach(dev.swi()).expect("an empty wire");
    link
}

/// The wake pulse on one wire.
///
/// §7.1.1: "a data byte of 0x00 [transmitted] at a clock rate sufficiently slow
/// so that SDA is low for a minimum period of tWLO". At 7N1 a `0x00` is low for
/// eight bit times, so half the token rate makes 69 µs of it — over the 60 µs
/// of [`WAKE_LOW_NS`] — and the host puts its rate back afterwards.
fn swi_wake(link: &SwiLink) {
    link.set_baud(BAUD / 2).expect("a real rate");
    link.send(Token::WAKE);
    link.set_baud(BAUD).expect("a real rate");
}

/// Take the wake token the part answers a freshly woken transmit flag with.
fn swi_wake_token(link: &SwiLink) {
    link.flag(Flag::TRANSMIT);
    assert_eq!(
        link.read_group(),
        Some(WAKE_TOKEN.to_vec()),
        "§8.3.2 step 7: the part answers a 0x11 status after a wake"
    );
}

/// Send a command group, let it execute, and read the answer back.
///
/// The single-wire twin of [`call`], and deliberately the same shape: a flag,
/// the group, tEXEC, a transmit flag, the group back.
fn swi_call(dev: &Atecc, link: &SwiLink, packet: &[u8]) -> Vec<u8> {
    link.flag(Flag::COMMAND);
    link.write_group(packet);
    assert!(dev.busy(), "§9.4: a command takes time");
    dev.advance_to(dev.ticks() + 1_000_000);
    link.flag(Flag::TRANSMIT);
    body(&link.read_group().expect("the part answered"))
}

#[test]
fn the_swi_transport_carries_the_same_packets_as_i2c() {
    // The claim the whole front end exists to make. Two halves:
    //
    // 1. one device, two faces, one command — the packet layer is reached
    //    through either transport and answers the identical bytes;
    // 2. two identically seeded devices driven through a *sequence* that moves
    //    their state — `Random` and `GenKey` draw from the deterministic
    //    stream, `Nonce` and `MAC` carry `TempKey` between commands — one over
    //    two wires and one over one, with the transcripts compared. A front end
    //    that dropped or reordered a byte would pass (1) and fail this.
    let (dev, bus) = provisioned();
    let link = wire(&dev);

    wake(&bus);
    assert_eq!(read_packet(&bus), WAKE_TOKEN.to_vec());
    let over_i2c = call(&dev, &bus, &command(OP_INFO, 0x00, 0x0000, &[]));
    // To sleep, so the single wire's wake is a real one: a wake of an awake
    // part keeps its output buffer.
    write_word(&bus, WORD_SLEEP, &[]);
    swi_wake(&link);
    swi_wake_token(&link);
    let over_swi = swi_call(&dev, &link, &command(OP_INFO, 0x00, 0x0000, &[]));
    assert_eq!(
        over_swi, over_i2c,
        "one device, one packet layer, two transports"
    );

    let script = [
        command(OP_RANDOM, 0x00, 0x0000, &[]),
        command(OP_GENKEY, 0x04, 0x0001, &[]),
        command(OP_NONCE, 0x03, 0x0000, &[0x9u8; 32]),
        command(OP_MAC, 0x01, 0x0000, &[]),
        command(OP_COUNTER, 0x01, 0x0000, &[]),
        command(OP_READ, 0x00, 0x0000, &[]),
    ];

    let (two_wire, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    let by_i2c: Vec<Vec<u8>> = script.iter().map(|p| call(&two_wire, &bus, p)).collect();

    let (one_wire, _) = provisioned();
    let link = wire(&one_wire);
    swi_wake(&link);
    swi_wake_token(&link);
    let by_swi: Vec<Vec<u8>> = script
        .iter()
        .map(|p| swi_call(&one_wire, &link, p))
        .collect();

    assert_eq!(by_swi, by_i2c);
    // Not vacuously: the stream really did move, so these are not six copies
    // of one answer.
    assert_ne!(by_i2c[0], by_i2c[1]);
    assert_eq!(by_i2c[0].len(), 32, "`Random` is 32 bytes (§9.2)");
}

#[test]
fn a_wake_needs_a_low_pulse_longer_than_a_token_can_make() {
    let (dev, _bus) = blank();
    let link = wire(&dev);

    // §8.1: a part asleep "ignores all data tokens until [it receives] a legal
    // Wake token", and a token is not one however it is spelled — not even a
    // one sent at half the rate, whose start bit is then two token bits long.
    link.flag(Flag::TRANSMIT);
    assert_eq!(link.recv(), None);
    link.set_baud(BAUD / 2).expect("a real rate");
    link.send(Token::ONE);
    link.set_baud(BAUD).expect("a real rate");
    assert!(!dev.awake());

    // A 0x00 at the token rate is 34.7 µs of low. The data sheet's tWLO is
    // 60 µs, and production firmware wakes the part with exactly this frame;
    // the default threshold follows the firmware (`DEFAULT_WAKE_LOW_NS`).
    assert!(Token::WAKE.low_ns(BAUD) < WAKE_LOW_NS);
    assert!(Token::WAKE.low_ns(BAUD) >= DEFAULT_WAKE_LOW_NS);
    link.send(Token::WAKE);
    assert!(dev.awake(), "the stock Coldcard wake");
    swi_wake_token(&link);
    // §9.1.3's own worked example, arriving down the other transport.
    assert_eq!(body(&WAKE_TOKEN), vec![STATUS_AFTER_WAKE]);

    // With the data sheet's figure the same frame is too short, and only the
    // slowed-down UART the data sheet describes (§7.1.1) wakes the part.
    let (strict, _bus) = build(&[
        ("watchdog-ticks", Value::Uint(0)),
        ("wake-low-ns", Value::Uint(WAKE_LOW_NS)),
    ]);
    let link = wire(&strict);
    link.send(Token::WAKE);
    assert!(!strict.awake(), "§9.3.1: under tWLO");
    assert!(Token::WAKE.low_ns(BAUD / 2) >= WAKE_LOW_NS);
    swi_wake(&link);
    assert!(strict.awake());
    swi_wake_token(&link);
    assert!(Atecc::new(&Props::new().with("wake-low-ns", 0u64)).is_err());
}

#[test]
fn a_wake_while_busy_is_ignored_and_one_while_awake_keeps_the_answer() {
    // rsemu #27's Coldcard comment, §7 scenario 2: a driver that polls too
    // early hears nothing, waits, re-wakes and asks again. The re-wake lands
    // while the part is busy, and again after it has finished; neither may
    // cost the answer, and neither may cost TempKey.
    let (dev, _bus) = build(&[
        ("config", Value::Media(Media::new("config", config_image()))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("data".into())),
    ]);
    let link = wire(&dev);
    link.send(Token::WAKE);
    swi_wake_token(&link);
    let woke_until = dev.shared.state.lock().awake_until;

    link.flag(Flag::COMMAND);
    link.write_group(&command(OP_NONCE, 0x00, 0x0000, &[0x5a; 20]));
    assert!(dev.busy());
    link.flag(Flag::TRANSMIT);
    assert_eq!(link.recv(), None, "busy: silence");
    link.send(Token::WAKE);
    assert!(
        dev.busy(),
        "§8.2: a busy part ignores the pin, wake included"
    );
    dev.advance_to(dev.ticks() + exec_us(OP_NONCE));
    assert!(!dev.busy());
    // Re-woken after the command finished, as the retry loop does.
    link.send(Token::WAKE);
    link.flag(Flag::TRANSMIT);
    let rand_out = body(&link.read_group().expect("the part answered"));
    assert_eq!(rand_out.len(), 32, "the Nonce's RandOut, not 04 11 33 43");
    assert!(dev.temp_key_for_test().is_some(), "and TempKey survived it");
    assert_eq!(
        dev.shared.state.lock().awake_until,
        woke_until,
        "a wake of an awake part does not restart the watchdog"
    );
    // The idle-then-wake keep-alive is what restarts it, and keeps TempKey.
    link.flag(Flag::IDLE);
    link.send(Token::WAKE);
    assert!(dev.shared.state.lock().awake_until > woke_until);
    assert!(dev.temp_key_for_test().is_some());
}

#[test]
fn a_group_rides_the_wire_as_0x7f_and_0x7d_tokens_in_both_directions() {
    // The encoding itself, spelled out by hand rather than through the link's
    // helpers, so this test would fail if `bus::swi` and this front end agreed
    // with each other and disagreed with DS40002025A Table 5-1.
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    let packet = command(OP_INFO, 0x00, 0x0000, &[]);
    for token in tokens_of(Flag::COMMAND.0) {
        link.send(token);
    }
    for byte in &packet {
        // Least significant bit first (DS40002025A §5).
        for i in 0..8 {
            link.send(if (byte >> i) & 1 != 0 {
                Token::ONE
            } else {
                Token::ZERO
            });
        }
    }
    assert!(dev.busy(), "the count byte ended the group, not a STOP");
    dev.advance_to(dev.ticks() + 1_000_000);

    for token in tokens_of(Flag::TRANSMIT.0) {
        link.send(token);
    }
    let mut tokens = Vec::new();
    while let Some(token) = link.recv() {
        tokens.push(token);
    }
    assert!(
        tokens.iter().all(|t| *t == Token::ONE || *t == Token::ZERO),
        "the part drives nothing but 0x7f and 0x7d"
    );
    assert_eq!(tokens.len(), 7 * 8, "an `Info` response is seven bytes");
    let mut bytes = Vec::new();
    for chunk in tokens.chunks(8) {
        let mut byte = 0u8;
        for (i, token) in chunk.iter().enumerate() {
            byte |= u8::from(*token == Token::ONE) << i;
        }
        bytes.push(byte);
    }
    assert_eq!(&body(&bytes)[..4], &dev.part().revnum());
}

#[test]
fn each_of_the_four_flags_does_what_table_8_1_says() {
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);

    // 0x88 Transmit: "wait for a bus turnaround time and then start
    // transmitting its response".
    swi_wake_token(&link);
    // And again — DS40002025A §5.2: "When valid data is in the output buffer,
    // the transmit flag may be repeatedly issued to the device to resend the
    // buffer to the system."
    swi_wake_token(&link);

    // 0x77 Command: "the system starts sending a command group to the device".
    let info = swi_call(&dev, &link, &command(OP_INFO, 0x00, 0x0000, &[]));
    assert_eq!(&info[..4], &dev.part().revnum());

    // Something in `TempKey` to tell idle from sleep by.
    assert_eq!(
        swi_call(&dev, &link, &command(OP_NONCE, 0x03, 0x0000, &[0x9u8; 32])),
        vec![STATUS_OK]
    );
    let temp_key = dev.temp_key_for_test().expect("`Nonce` loaded it");

    // 0xBB Idle: "the device goes into the idle mode ... It does not invalidate
    // the contents of the TempKey". The I/O buffer does go.
    link.flag(Flag::IDLE);
    assert!(!dev.awake());
    link.flag(Flag::TRANSMIT);
    assert_eq!(link.recv(), None, "idle answers nothing at all");
    swi_wake(&link);
    assert_eq!(
        dev.temp_key_for_test(),
        Some(temp_key),
        "§8.2: an idle flag keeps TempKey"
    );

    // 0xCC Sleep: "the low-power sleep mode, which causes a complete reset of
    // the device, including invalidation of the contents of the SRAM and all
    // volatile registers".
    link.flag(Flag::SLEEP);
    assert!(!dev.awake());
    swi_wake(&link);
    assert_eq!(
        dev.temp_key_for_test(),
        None,
        "§8.2: a sleep flag takes TempKey with it"
    );
    swi_wake_token(&link);

    // "All other values are reserved and must not be used." One that arrives
    // anyway leaves the part where it was rather than inventing a meaning.
    link.flag(Flag(0x5a));
    assert!(dev.awake());
    swi_wake_token(&link);
}

#[test]
fn a_malformed_token_stream_sleeps_the_part_after_the_io_timeout() {
    // §8.3.1: "Failure to send enough bits, or the transmission of an illegal
    // token ... will cause the device to enter the Sleep mode after the
    // tTIMEOUT-SWI interval." Note *after*: the part does not fail on the spot,
    // which is what lets a host recover by waiting.
    let (dev, _bus) = blank();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    link.send(Token(0x55));
    assert!(dev.awake(), "an illegal token does not fail on the spot");
    dev.advance_to(DEFAULT_SWI_TIMEOUT_TICKS - 1);
    assert!(dev.awake(), "still inside tTIMEOUT-SWI");
    dev.advance_to(DEFAULT_SWI_TIMEOUT_TICKS);
    assert!(!dev.awake(), "§8.3.1: the part sleeps by itself");

    // A group that stops half way through is the same failure: the count byte
    // promised seven bytes and one arrived.
    swi_wake(&link);
    let at = dev.ticks();
    link.flag(Flag::COMMAND);
    link.write_group(&[0x07]);
    dev.advance_to(at + DEFAULT_SWI_TIMEOUT_TICKS - 1);
    assert!(dev.awake());
    dev.advance_to(at + DEFAULT_SWI_TIMEOUT_TICKS);
    assert!(
        !dev.awake(),
        "§8.3.1: nor does it wait forever for the rest"
    );

    // And so is a byte that stops half way through.
    swi_wake(&link);
    let at = dev.ticks();
    link.send(Token::ONE);
    link.send(Token::ZERO);
    dev.advance_to(at + DEFAULT_SWI_TIMEOUT_TICKS);
    assert!(!dev.awake());

    // Whereas a part that is simply left alone between transactions keeps its
    // watchdog and nothing else: the timeout counter is not running.
    swi_wake(&link);
    swi_wake_token(&link);
    dev.advance_to(dev.ticks() + DEFAULT_SWI_TIMEOUT_TICKS * 4);
    assert!(dev.awake(), "nothing was half sent, so nothing timed out");
}

#[test]
fn the_watchdog_takes_the_part_on_the_single_wire_too() {
    // §6.3 is a property of the part, not of a transport: the same tWATCHDOG
    // that ends an I²C session ends this one, with nobody talking to the part.
    let (dev, _bus) = build(&[]);
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    dev.advance_to(DEFAULT_WATCHDOG_TICKS - 1);
    assert!(dev.awake(), "still inside tWATCHDOG");
    dev.advance_to(DEFAULT_WATCHDOG_TICKS);
    assert!(!dev.awake(), "§6.3: the part sleeps by itself");
    link.flag(Flag::TRANSMIT);
    assert_eq!(link.recv(), None, "and answers nothing until it is woken");

    swi_wake(&link);
    assert!(dev.awake());
    swi_wake_token(&link);

    // And the other half of §6.3: a command that could not finish inside what
    // is left of the watchdog is refused rather than cut off. `GenKey` takes
    // 115 ms, and there are 10 left.
    dev.advance_to(dev.ticks() + DEFAULT_WATCHDOG_TICKS - 10_000);
    link.flag(Flag::COMMAND);
    link.write_group(&command(OP_GENKEY, 0x04, 0x0001, &[]));
    dev.advance_to(dev.ticks() + 2_000);
    link.flag(Flag::TRANSMIT);
    assert_eq!(
        body(&link.read_group().expect("the part answered")),
        vec![STATUS_WATCHDOG]
    );
}

#[test]
fn a_busy_part_ignores_the_single_wire_rather_than_nacking_it() {
    // §8.2: "When the device is busy executing a command, it ignores the SDA
    // pin and any flags that are sent by the system." There is no acknowledge
    // on this wire to say so with, so what a host sees is silence — and §8.3.2
    // is the procedure that follows from it: wait tEXEC, send the flag again.
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    link.flag(Flag::COMMAND);
    link.write_group(&command(OP_INFO, 0x00, 0x0000, &[]));
    assert!(dev.busy());
    link.flag(Flag::TRANSMIT);
    assert_eq!(link.recv(), None, "silence, not a NACK");
    assert!(!link.pending(), "and a monitor's look agrees");

    dev.advance_to(dev.ticks() + 1_000_000);
    // The swallowed flag has to be sent again: the part was not sampling the
    // pin, so it did not half-receive it either.
    link.flag(Flag::TRANSMIT);
    assert!(link.pending(), "a debug peek finds the answer");
    assert_eq!(
        &body(&link.read_group().expect("the part answered"))[..4],
        &dev.part().revnum()
    );
}

/// Send `flag` the way a UART host does at the token rate: eight tokens, one
/// per frame, each delivered at the tick its frame begins on (a 1 MHz
/// domain, so a tick is a microsecond). Returns the tick after the flag.
fn swi_flag_at(dev: &Atecc, link: &SwiLink, flag: Flag, start: u64) -> u64 {
    let frame = TOKEN_FRAME_PS / 1_000_000;
    let mut at = start;
    for token in tokens_of(flag.0) {
        dev.advance_to(at);
        link.send(token);
        at += frame;
    }
    at
}

#[test]
fn a_host_polling_with_transmit_flags_through_a_command_is_answered() {
    // rsemu #214: a host that sends the transmit flag every 0.42 ms after a
    // command, with no wake between (§8.3.2's retry, done eagerly). §8.2: the
    // busy part ignores those flags — and the command finishes while one is
    // on the wire, leaving that flag's last tokens to a part listening again.
    // Taking them as the start of a byte would misframe every flag after it;
    // the part has to find the next whole flag and answer it.
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    link.flag(Flag::COMMAND);
    link.write_group(&command(OP_NONCE, 0x00, 0x0000, &[0x5a; 20]));
    assert!(dev.busy(), "§9.4: Nonce takes time");
    let issued = dev.ticks();
    let done = issued + exec_us(OP_NONCE);

    // Poll from 0.2 ms on, which puts the end of execution on the seventh
    // token of a flag rather than in the gap between two.
    let (first, period) = (issued + 200, 420);
    let into = (done - first) % period;
    let frame = TOKEN_FRAME_PS / 1_000_000;
    assert!(
        into > 0 && into < 7 * frame,
        "the command must end part way through a flag, not {into} µs into a period"
    );

    let mut answer = None;
    for poll in 0..101 {
        swi_flag_at(&dev, &link, Flag::TRANSMIT, first + poll * period);
        if link.pending() {
            answer = link.read_group();
            break;
        }
    }
    let answer = answer.expect("the part answered a transmit flag once Nonce was done");
    assert!(dev.ticks() >= done);
    assert_eq!(answer.len(), 1 + 32 + 2, "RandOut, framed");
    assert_eq!(body(&answer).len(), 32);
}

#[test]
fn a_busy_spell_without_host_traffic_leaves_the_framing_alone() {
    // The resync only follows tokens the busy part ignored: a host that waits
    // tEXEC out and then sends its flag is framed from that flag's first
    // token, however soon after the command it comes.
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    link.flag(Flag::COMMAND);
    link.write_group(&command(OP_INFO, 0x00, 0x0000, &[]));
    let done = dev.ticks() + exec_us(OP_INFO);
    swi_flag_at(&dev, &link, Flag::TRANSMIT, done);
    assert_eq!(
        &body(&link.read_group().expect("the part answered"))[..4],
        &dev.part().revnum()
    );
}

#[test]
fn the_interface_property_is_what_i2c_enable_reports() {
    // §2.2.4: configuration byte 14 is `I2C_Enable`, and bit 0 is what tells
    // firmware which part it is holding. Both faces answer either way — see
    // the module docs — so this byte is the whole of the difference.
    let (i2c, _) = build(&[("watchdog-ticks", Value::Uint(0))]);
    assert_eq!(i2c.interface(), Interface::I2c);
    assert_eq!(i2c.config()[14], 0x01);

    let (swi, _) = build(&[
        ("interface", Value::Str("swi".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    assert_eq!(swi.interface(), Interface::Swi);
    assert_eq!(swi.config()[14], 0x00);

    let mut p = Props::new();
    p.insert("interface", Value::Str("spi".into()));
    Atecc::new(&p).expect_err("a part is ordered as `i2c` or `swi`");
}

#[test]
fn a_part_mid_group_on_the_single_wire_round_trips_to_an_identical_chunk() {
    // The framing of a half-received group is live state exactly as the I²C
    // phase is, so a snapshot has to carry it: this one is taken between two
    // tokens of one byte of one group.
    let (dev, _bus) = provisioned();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);

    let packet = command(OP_INFO, 0x00, 0x0000, &[]);
    link.flag(Flag::COMMAND);
    link.write_group(&packet[..3]);
    // And one token of the fourth byte, so the snapshot lands mid-byte.
    link.send(Token::of(packet[3] & 1 != 0));

    let bytes = save(&dev);
    let (other, _bus) = provisioned();
    let link = wire(&other);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "atecc",
            ATECC_CLASS.name,
            ATECC_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes, "byte for byte, framing included");

    // The restored part finishes the byte it was part way through rather than
    // starting it again, and then the group.
    for i in 1..8 {
        link.send(Token::of((packet[3] >> i) & 1 != 0));
    }
    link.write_group(&packet[4..]);
    assert!(other.busy(), "the group completed on its count byte");
    other.advance_to(other.ticks() + 1_000_000);
    link.flag(Flag::TRANSMIT);
    assert_eq!(
        &body(&link.read_group().expect("the part answered"))[..4],
        &other.part().revnum()
    );
}

// ---------------------------------------------------------------------------
// What a stock Coldcard needs (rsemu #76, from #27's interface comment)
// ---------------------------------------------------------------------------

/// SlotConfig and KeyConfig as a Coldcard Mk4 provisions them, as the 16-bit
/// little-endian values the bytes make (rsemu #27's comment, §3.2).
const MK4_SLOTS: [(u16, u16); SLOTS] = [
    (0x0000, 0x003c),
    (0x218f, 0x005c),
    (0x808f, 0x01bc),
    (0x438f, 0x01fc),
    (0x80af, 0x01bc),
    (0x4300, 0x01dc),
    (0x4300, 0x01dc),
    (0x2083, 0x03d1),
    (0x43c3, 0x03dc),
    (0x43c3, 0x03dc),
    (0x43c3, 0x03dc),
    (0x43c3, 0x03dc),
    (0x43c3, 0x03dc),
    (0x43c3, 0x03dc),
    (0x438f, 0x01dc),
    (0x0000, 0x003c),
];

/// The 128-byte image the Mk4 bootloader assembles: what it read for bytes
/// 0–15 and 84–89, its template for the rest (§3.1).
fn mk4_config(read: &[u8]) -> Vec<u8> {
    let mut config = read.to_vec();
    config[16] = 0xe1;
    config[17] = 0x00;
    config[18] = 0x61;
    config[19] = 0x00;
    for (slot, (slot_config, key_config)) in MK4_SLOTS.iter().enumerate() {
        config[SLOTCONFIG_OFFSET + slot * 2..][..2].copy_from_slice(&slot_config.to_le_bytes());
        config[KEYCONFIG_OFFSET + slot * 2..][..2].copy_from_slice(&key_config.to_le_bytes());
    }
    for counter in [52, 60] {
        config[counter..counter + 8].copy_from_slice(&[0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0]);
    }
    config[68..72].fill(0);
    config[72] = 0xf0;
    config[73..84].fill(0);
    config[90] = 0x02;
    config[91] = 0x15;
    config[92..96].fill(0);
    config
}

/// The pairing secret, the copyright line in slot 0, and the value slot 6
/// starts at: 1024, twice.
const PAIRING: [u8; 32] = [0x42; 32];
const COPYRIGHT: &[u8; 32] = b"(C) 2018 by Coinkite Inc. ......";

/// A blank SWI part taken through the Mk4 bootloader's self-provisioning
/// (§4.3 "provisioning", §3.3): the config template as word writes, the
/// config lock with the host's CRC, the data slots in the clear, slots 0, 2
/// and 4 locked **before** the data zone, `GenKey` into slot 7, then the
/// data lock `81`.
fn self_provisioned() -> (Atecc, Arc<I2cBus>) {
    let (dev, bus) = provisioned_short_of_the_data_lock();
    lock_the_data_zone(&dev, &bus);
    (dev, bus)
}

/// The `GenKey` into slot 7 and the data lock `81` that end the Mk4
/// bootloader's provisioning.
fn lock_the_data_zone(dev: &Atecc, bus: &I2cBus) {
    let _ = call(dev, bus, &command(OP_GENKEY, 0x04, 0x0007, &[0; 3]));
    assert_eq!(
        status(dev, bus, &command(OP_LOCK, 0x81, 0x0000, &[])),
        STATUS_OK
    );
}

/// [`self_provisioned`] up to its slot locks: the configuration zone and
/// slots 0, 2 and 4 locked, the data zone not (`LockValue` still `55`).
fn provisioned_short_of_the_data_lock() -> (Atecc, Arc<I2cBus>) {
    let (dev, bus) = build(&[
        ("watchdog-ticks", Value::Uint(0)),
        ("interface", Value::Str("swi".into())),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    let mut read = Vec::new();
    for block in 0..4u16 {
        read.extend(call(&dev, &bus, &command(OP_READ, 0x80, block << 3, &[])));
    }
    assert_eq!(read[LOCKCONFIG_OFFSET], UNLOCKED);
    let image = mk4_config(&read);
    for word in (16..84).chain(88..128).step_by(4) {
        let packet = command(OP_WRITE, 0x00, (word / 4) as u16, &image[word..word + 4]);
        assert_eq!(status(&dev, &bus, &packet), STATUS_OK, "config word {word}");
    }
    let crc = u16::from_le_bytes(crc16(&image));
    assert_eq!(
        dev.config(),
        image,
        "the part holds what the host assembled"
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x00, crc, &[])),
        STATUS_OK
    );

    let mut slot6 = [0u8; 32];
    slot6[0..8].copy_from_slice(&[0x00, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00]);
    let blocks = |slot: usize| SLOT_SIZES[slot].div_ceil(32) as u16;
    for slot in 0..SLOTS {
        let first: [u8; 32] = match slot {
            0 => *COPYRIGHT,
            1 => PAIRING,
            2 | 4 => [slot as u8; 32],
            6 => slot6,
            7 | 12 | 15 => continue,
            _ => [0; 32],
        };
        let count = if slot >= 8 { blocks(slot) } else { 1 };
        for block in 0..count {
            let data = if block == 0 { first } else { [0; 32] };
            let p2 = (block << 8) | ((slot as u16) << 3);
            assert_eq!(
                status(&dev, &bus, &command(OP_WRITE, 0x82, p2, &data)),
                STATUS_OK,
                "slot {slot} block {block}"
            );
        }
    }
    // §3.3: the host sends each slot lock with the CRC of the whole slot,
    // the 32 bytes written and the `FF` an erased part reads beyond them —
    // which the part ignores (DS20005927A §9.10), so one off by a bit locks
    // the slot all the same.
    for (slot, first) in [(0usize, *COPYRIGHT), (2, [2; 32]), (4, [4; 32])] {
        let mut whole = first.to_vec();
        whole.extend_from_slice(&[0xff; 4]);
        let crc = u16::from_le_bytes(crc16(&whole));
        let crc = if slot == 2 { crc ^ 1 } else { crc };
        let mode = 0x02 | ((slot as u8) << 2);
        assert_eq!(
            status(&dev, &bus, &command(OP_LOCK, mode, crc, &[])),
            STATUS_OK,
            "slot {slot} locks before the data zone"
        );
    }
    assert_eq!(dev.config()[LOCKVALUE_OFFSET], UNLOCKED);
    (dev, bus)
}

/// §4.2 A: a random nonce, and the `TempKey` the host works out from it.
fn host_nonce(dev: &Atecc, bus: &I2cBus) -> [u8; 32] {
    let num_in = [0x31u8; 20];
    let rand_out = call(dev, bus, &command(OP_NONCE, 0x00, 0x0000, &num_in));
    let mut msg = rand_out.clone();
    msg.extend_from_slice(&num_in);
    msg.extend_from_slice(&[OP_NONCE, 0x00, 0x00]);
    let mut temp = [0u8; 32];
    temp.copy_from_slice(Sha256::digest(&msg).as_ref());
    temp
}

/// §4.2 B: authorise slot `k` with `key`, answering the part's status.
fn host_checkmac(dev: &Atecc, bus: &I2cBus, k: u16, key: &[u8; 32]) -> u8 {
    let temp = host_nonce(dev, bus);
    let od = [0x0au8; 13];
    let mut msg = key.to_vec();
    msg.extend_from_slice(&temp);
    msg.extend_from_slice(&od[0..4]);
    msg.extend_from_slice(&[0; 8]);
    msg.extend_from_slice(&od[4..7]);
    msg.push(0xee);
    msg.extend_from_slice(&od[7..11]);
    msg.extend_from_slice(&[0x01, 0x23]);
    msg.extend_from_slice(&od[11..13]);
    let mut data = vec![0u8; 32];
    data.extend_from_slice(Sha256::digest(&msg).as_ref());
    data.extend_from_slice(&od);
    status(dev, bus, &command(OP_CHECKMAC, 0x01, k, &data))
}

/// §4.2 C: a fresh nonce, `GenDig` over slot `k`, and the session key the
/// host works out, given what it believes slot `k` holds.
fn host_gendig(dev: &Atecc, bus: &I2cBus, k: u16, value: &[u8; 32]) -> [u8; 32] {
    let temp = host_nonce(dev, bus);
    assert_eq!(
        status(dev, bus, &command(OP_GENDIG, 0x02, k, &[])),
        STATUS_OK
    );
    let mut msg = value.to_vec();
    msg.extend_from_slice(&[OP_GENDIG, 0x02, k as u8, 0x00, 0xee, 0x01, 0x23]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(&temp);
    let mut out = [0u8; 32];
    out.copy_from_slice(Sha256::digest(&msg).as_ref());
    out
}

/// §4.2 I: an encrypted write of block `b` of slot `s` under slot `k`.
fn host_encrypted_write(
    dev: &Atecc,
    bus: &I2cBus,
    (s, b): (u16, u16),
    (k, key): (u16, &[u8; 32]),
    plain: &[u8; 32],
) -> u8 {
    assert_eq!(host_checkmac(dev, bus, 1, &PAIRING), STATUS_OK);
    let session = host_gendig(dev, bus, k, key);
    let p2 = (b << 8) | (s << 3);
    let mut data: Vec<u8> = plain.iter().zip(session).map(|(p, k)| p ^ k).collect();
    let mut msg = session.to_vec();
    msg.extend_from_slice(&[OP_WRITE, 0x82, (s << 3) as u8, b as u8, 0xee, 0x01, 0x23]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(plain);
    data.extend_from_slice(Sha256::digest(&msg).as_ref());
    status(dev, bus, &command(OP_WRITE, 0x82, p2, &data))
}

/// §4.2 H: an encrypted read of block `b` of slot `s` under slot `k`.
fn host_encrypted_read(
    dev: &Atecc,
    bus: &I2cBus,
    (s, b): (u16, u16),
    (k, key): (u16, &[u8; 32]),
) -> Vec<u8> {
    assert_eq!(host_checkmac(dev, bus, 1, &PAIRING), STATUS_OK);
    let session = host_gendig(dev, bus, k, key);
    let out = call(dev, bus, &command(OP_READ, 0x82, (b << 8) | (s << 3), &[]));
    out.iter().zip(session).map(|(c, k)| c ^ k).collect()
}

#[test]
fn a_blank_part_takes_the_mk4_self_provisioning() {
    // rsemu #27's comment, §7 scenario 3.
    let (dev, bus) = self_provisioned();
    let config = dev.config();
    assert_eq!(
        config[SLOTLOCKED_OFFSET..SLOTLOCKED_OFFSET + 2],
        [0xea, 0xff]
    );
    assert_eq!(config[16], 0xe1, "byte 16 is GPIO control on an SWI part");
    // Unwritten bytes are erased, not zero: slot 7's first four, slot 15.
    assert_eq!(dev.slot(15).unwrap(), vec![0xff; 72]);
    assert_eq!(
        call(&dev, &bus, &command(OP_READ, 0x82, 5 << 3, &[])),
        vec![0; 32]
    );
    let slot6 = call(&dev, &bus, &command(OP_READ, 0x82, 6 << 3, &[]));
    assert_eq!(slot6[..8], [0x00, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00]);
    // Slot 9 is `EncryptRead`: no session key, no read.
    assert_eq!(
        status(&dev, &bus, &command(OP_READ, 0x82, 9 << 3, &[])),
        STATUS_EXEC
    );
    // A slot locked alone stays locked, and `Lockable` decides who may be.
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 2 << 3, &[0; 32])),
        STATUS_EXEC
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x82 | (1 << 2), 0, &[])),
        STATUS_EXEC,
        "slot 1's KeyConfig is not Lockable"
    );
}

#[test]
fn an_encrypted_72_byte_secret_round_trips_under_slot_3() {
    // §7 scenario 7: I writes a 72-byte value to slot 9 under slot 3 (zeros),
    // three blocks; H with the same key returns it.
    let (dev, bus) = self_provisioned();
    let zeros = [0u8; 32];
    let secret: Vec<u8> = (0..96u8).map(|i| i.wrapping_mul(7) ^ 0x5a).collect();
    for b in 0..3u16 {
        let mut block = [0u8; 32];
        let at = usize::from(b) * 32;
        block.copy_from_slice(&secret[at..at + 32]);
        if b == 2 {
            block[8..].fill(0);
        }
        assert_eq!(
            host_encrypted_write(&dev, &bus, (9, b), (3, &zeros), &block),
            STATUS_OK,
            "block {b}"
        );
    }
    assert_eq!(dev.slot(9).unwrap(), secret[..72].to_vec());
    let mut back = Vec::new();
    for b in 0..3u16 {
        back.extend(host_encrypted_read(&dev, &bus, (9, b), (3, &zeros)));
    }
    assert_eq!(back[..72], secret[..72]);
    assert_eq!(back[72..], [0u8; 24], "the 24 bytes past the slot's end");

    // A host that is wrong about slot 3 reads garbage, and its write fails
    // the MAC.
    let wrong = [1u8; 32];
    assert_ne!(
        host_encrypted_read(&dev, &bus, (9, 0), (3, &wrong))[..32],
        secret[..32]
    );
    assert_eq!(
        host_encrypted_write(&dev, &bus, (9, 0), (3, &wrong), &[0; 32]),
        STATUS_MISCOMPARE
    );
    // And a session key over the wrong slot opens nothing, however it was
    // made.
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    let _ = host_gendig(&dev, &bus, 5, &zeros);
    assert_eq!(
        status(&dev, &bus, &command(OP_READ, 0x82, 9 << 3, &[])),
        STATUS_EXEC
    );
    // `WriteConfig` 0100 takes nothing in the clear.
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 5 << 3, &[0; 32])),
        STATUS_EXEC
    );
}

#[test]
fn sha_hmac_start_and_the_c2_finish_answer_an_hmac_and_leave_tempkey() {
    // §4.2 J: SHA 04 with the key slot, then C2 with 32 bytes back.
    let (dev, bus) = self_provisioned();
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    let before = dev.temp_key_for_test();
    let x = [0x77u8; 32];
    let hmac = |dev: &Atecc| {
        assert_eq!(
            status(dev, &bus, &command(OP_SHA, 0x04, 0x0002, &[])),
            STATUS_OK
        );
        call(dev, &bus, &command(OP_SHA, 0xc2, 0x0020, &x))
    };
    let out = hmac(&dev);
    assert_eq!(out, HmacSha256::mac(&[2u8; 32], &x).as_ref().to_vec());
    assert_eq!(hmac(&dev), out, "deterministic");
    assert_eq!(dev.temp_key_for_test(), before, "C2 leaves TempKey alone");
}

#[test]
fn gendig_over_a_counter_folds_its_value_in() {
    // §7 scenario 6: a non-zero count, since at zero the layouts coincide.
    let (dev, bus) = self_provisioned();
    for _ in 0..19 {
        let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    }
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x04, 0x0000, &[])),
        STATUS_OK
    );
    let mut msg = vec![0u8; 32];
    msg.extend_from_slice(&[OP_GENDIG, 0x04, 0x00, 0x00, 0xee, 0x01, 0x23, 0x00]);
    msg.extend_from_slice(&19u32.to_le_bytes());
    msg.extend_from_slice(&[0; 20]);
    msg.extend_from_slice(&temp);
    let mut want = [0u8; 32];
    want.copy_from_slice(Sha256::digest(&msg).as_ref());
    assert_eq!(dev.temp_key_for_test(), Some(want));
}

#[test]
fn a_power_cycle_keeps_the_monotonic_counters() {
    let (dev, bus) = self_provisioned();
    for _ in 0..3 {
        let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    }
    Device::reset(&dev, ResetKind::Cold);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        call(&dev, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[])),
        3u32.to_le_bytes().to_vec(),
        "§2.2: the counters are EEPROM"
    );
}

/// A save state's chunk body re-wrapped as `version`, with `drop` bytes cut
/// off its end — an older build's encoding, since each version only appends.
fn older(v_now: &[u8], drop: usize, version: u32) -> Vec<u8> {
    let reader = StateReader::new(v_now).unwrap();
    let (_, _, body) = reader.load_raw("atecc").unwrap();
    let mut shape = MachineShape::new();
    shape.add_device("atecc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    w.raw_chunk("atecc", CLASS_NAME, version, &body[..body.len() - drop])
        .unwrap();
    w.to_vec().unwrap()
}

/// How many bytes `write` puts in a chunk.
fn encoded_len(write: impl FnOnce(&mut crate::core::state::ChunkWriter<'_>)) -> usize {
    let mut shape = MachineShape::new();
    shape.add_device("t", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    let mut chunk = w.chunk("t", CLASS_NAME, STATE_VERSION).unwrap();
    write(&mut chunk);
    chunk.len()
}

/// Load `old` through the class's migrations into a fresh part and save it.
fn upgraded(old: &[u8]) -> Vec<u8> {
    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let (other, _) = provisioned();
    let reader = StateReader::new(old).unwrap();
    let chunk = reader
        .load("atecc", CLASS_NAME, STATE_VERSION, &steps)
        .unwrap();
    assert!(chunk.migrated());
    Device::load(&other, &mut chunk.reader()).unwrap();
    save(&other)
}

#[test]
fn a_v2_snapshot_upgrades_through_every_version_to_the_current_one() {
    // An older build saved a part whose pin it never read, which is what the
    // steps append; a part saved before its first wake is that part.
    let (dev, _) = provisioned();
    let now = save(&dev);
    assert!(!dev.shared.state.lock().gpio_up);
    let gpio = encoded_len(|w| GpioTail::default().write(w).unwrap());
    let tail = encoded_len(|w| Tail::default().write(w).unwrap());
    // v6's SDA tick, after everything else: a part not mid-pulse.
    let sda = encoded_len(|w| w.write_u64(u64::MAX).unwrap());
    // v7's pin engine, last: a line at its pull-up, nothing in flight.
    let pin = encoded_len(|w| PinTail::default().write(w).unwrap());
    // v8's upper TempKey and Alternate Key Buffer, after that: both empty.
    let kdf = encoded_len(|w| KdfTail::default().write(w).unwrap());
    // v9's single-wire resynchronisation, last: nothing pending, no token.
    let resync = encoded_len(|w| ResyncTail::default().write(w).unwrap());
    // v2 wrote everything but the tails; v3 everything but the GPIO one and
    // v6's to v9's; v5 everything but v6's to v9's; v6 all but v7's to
    // v9's; v7 all but v8's and v9's; v8 all but v9's.
    assert_eq!(
        upgraded(&older(&now, gpio + tail + sda + pin + kdf + resync, 2)),
        now
    );
    assert_eq!(
        upgraded(&older(&now, gpio + sda + pin + kdf + resync, 3)),
        now
    );
    assert_eq!(upgraded(&older(&now, sda + pin + kdf + resync, 5)), now);
    assert_eq!(upgraded(&older(&now, pin + kdf + resync, 6)), now);
    assert_eq!(upgraded(&older(&now, kdf + resync, 7)), now);
    assert_eq!(upgraded(&older(&now, resync, 8)), now);
}

/// `v_now` as a v4 build wrote it: everything before v5's GPIO tail, then
/// v4's authorised slot (`0xFF` for none) and GPIO level.
fn as_v4(v_now: &[u8], auth: u8, level: u8) -> Vec<u8> {
    let gpio = encoded_len(|w| GpioTail::default().write(w).unwrap());
    let sda = encoded_len(|w| w.write_u64(u64::MAX).unwrap());
    let pin = encoded_len(|w| PinTail::default().write(w).unwrap());
    let kdf = encoded_len(|w| KdfTail::default().write(w).unwrap());
    let resync = encoded_len(|w| ResyncTail::default().write(w).unwrap());
    let reader = StateReader::new(v_now).unwrap();
    let (_, _, body) = reader.load_raw("atecc").unwrap();
    let mut old = body[..body.len() - gpio - sda - pin - kdf - resync].to_vec();
    old.extend_from_slice(&[auth, level]);
    let mut shape = MachineShape::new();
    shape.add_device("atecc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    w.raw_chunk("atecc", CLASS_NAME, 4, &old).unwrap();
    w.to_vec().unwrap()
}

#[test]
fn a_v4_snapshot_keeps_its_authorisation_and_its_pin() {
    // Auth0 on SignalKey 0, asserted by a match on slot 0: what a v4 build
    // saved as slot 0 authorised and the level high. Its pin was up from
    // byte 16, which the step reads out of the chunk's configuration zone.
    let (dev, bus, _, _, _) = gpio_part(0x01);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    let now = save(&dev);
    assert_eq!(upgraded(&as_v4(&now, 0x00, 1)), now);

    // An input pin and no authorisation: `0xFF`, and a low level.
    let (dev, bus, _, _, _) = gpio_part(0x02);
    wake(&bus);
    let _ = read_packet(&bus);
    let now = save(&dev);
    assert_eq!(upgraded(&as_v4(&now, 0xff, 0)), now);

    // A level byte no build wrote is refused, not guessed at.
    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let bad = as_v4(&now, 0xff, 3);
    let reader = StateReader::new(&bad).unwrap();
    assert!(
        reader
            .load("atecc", CLASS_NAME, STATE_VERSION, &steps)
            .is_err()
    );
}

// ---------------------------------------------------------------------------
// The SWI GPIO (DS20005927A §7, §9.9)
// ---------------------------------------------------------------------------

/// What a board hangs on the `gpio` port: it remembers the last level and
/// counts the changes it was told about.
#[derive(Debug, Default)]
struct Probe {
    level: crate::core::sync::AtomicU32,
    changes: crate::core::sync::AtomicU32,
}

impl crate::core::wire::WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let level = u32::from(level.is_high());
        if self.level.swap(level, Ordering::Relaxed) != level {
            self.changes.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// A provisioned single-wire part with configuration byte 16 = `byte16`, its
/// `gpio` port on a net the test can also drive: the part's source, the
/// test's own source on the same net, and what a board would see.
fn gpio_part(byte16: u8) -> (Atecc, Arc<I2cBus>, WireSource, WireSource, Arc<Probe>) {
    let mut config = config_image();
    config[I2C_ADDRESS_OFFSET] = byte16;
    let (dev, bus) = build(&[
        ("config", Value::Media(Media::new("config", config))),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("data".into())),
        ("interface", Value::Str("swi".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    let ids = crate::core::wire::WireIdAllocator::new();
    let (part, other) = (ids.alloc(), ids.alloc());
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(part)
        .source(other)
        .sink(
            Arc::clone(&probe) as Arc<dyn crate::core::wire::WireSink>,
            0,
        )
        .build_shared();
    let source = WireSource::new(Arc::clone(&wire), part);
    Device::connect(&dev, GPIO_PIN, source.clone()).unwrap();
    Device::announce(&dev, GPIO_PIN);
    (dev, bus, source, WireSource::new(wire, other), probe)
}

/// `Info` mode 3 with `param2`, answering byte 0 — or the status, if the
/// part refused.
fn gpio_info(dev: &Atecc, bus: &I2cBus, param2: u16) -> core::result::Result<u8, u8> {
    let out = call(dev, bus, &command(OP_INFO, 0x03, param2, &[]));
    match out.len() {
        4 => {
            assert_eq!(&out[1..], &[0, 0, 0], "§9.9: three bytes of 0x00 follow");
            Ok(out[0])
        }
        _ => Err(out[0]),
    }
}

/// [`host_checkmac`]'s §4.2 B, but stopping after the command is written so
/// a test can look at the pin before the status is read back.
fn checkmac_then_look(
    dev: &Atecc,
    bus: &I2cBus,
    k: u16,
    key: &[u8; 32],
    look: impl FnOnce(),
) -> u8 {
    let temp = host_nonce(dev, bus);
    let od = [0x0au8; 13];
    let mut msg = key.to_vec();
    msg.extend_from_slice(&temp);
    msg.extend_from_slice(&od[0..4]);
    msg.extend_from_slice(&[0; 8]);
    msg.extend_from_slice(&od[4..7]);
    msg.push(0xee);
    msg.extend_from_slice(&od[7..11]);
    msg.extend_from_slice(&[0x01, 0x23]);
    msg.extend_from_slice(&od[11..13]);
    let mut data = vec![0u8; 32];
    data.extend_from_slice(Sha256::digest(&msg).as_ref());
    data.extend_from_slice(&od);
    write_word(bus, WORD_COMMAND, &command(OP_CHECKMAC, 0x01, k, &data));
    look();
    dev.advance_to(dev.ticks() + 1_000_000);
    let out = body(&read_packet(bus));
    assert_eq!(out.len(), 1);
    out[0]
}

#[test]
fn byte_16_is_the_gpio_byte_on_a_single_wire_part_and_the_address_on_an_i2c_one() {
    let mut config = config_image();
    config[I2C_ADDRESS_OFFSET] = 0xe1;
    let image = |iface: &str, address: u64| {
        build(&[
            ("config", Value::Media(Media::new("config", config.clone()))),
            ("interface", Value::Str(iface.into())),
            ("address", Value::Uint(address)),
        ])
        .0
        .config()[I2C_ADDRESS_OFFSET]
    };
    // Table 2-5: with `I2C_Enable` bit 0 clear the byte is the part's GPIO
    // control, and what the image put there stays.
    assert_eq!(image("swi", 0x60), 0xe1);
    // With it set the byte is the address, bits 7:1.
    assert_eq!(image("i2c", 0x60), 0xc0);
    assert_eq!(image("i2c", 0x35), 0x6a);

    // And a host's own `Write` of word 4 on a blank single-wire part lands
    // there too, which is how a provisioning script sets the mode.
    let (dev, bus) = build(&[
        ("interface", Value::Str("swi".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x00, 4, &[0xe1, 0, 0x61, 0])),
        STATUS_OK
    );
    assert_eq!(dev.config()[I2C_ADDRESS_OFFSET], 0xe1);
}

#[test]
fn a_disabled_pin_and_an_i2c_part_refuse_info_mode_3() {
    let (dev, bus, source, _, _) = gpio_part(0x00);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Err(STATUS_PARSE));
    assert_eq!(
        source.drive_state(),
        Drive::HiZ,
        "a disabled pin is an input"
    );

    // Byte 16 of an I²C part is its address, whatever the bits look like.
    let (dev, bus) = provisioned();
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Err(STATUS_PARSE));
}

#[test]
fn an_output_pin_is_driven_by_info_and_answers_its_new_state() {
    // `11`: Output0. An input from power-up until the first wake (§7).
    let (dev, bus, source, _, probe) = gpio_part(0x03);
    assert_eq!(source.drive_state(), Drive::HiZ);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        source.drive_state(),
        Drive::Low,
        "driven low at the first wake"
    );

    assert_eq!(
        gpio_info(&dev, &bus, 0x0003),
        Ok(1),
        "the answer is the pin after"
    );
    assert!(probe.high());
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Ok(0));
    assert!(!probe.high());
    // Bits 15:2 must be zero.
    assert_eq!(gpio_info(&dev, &bus, 0x0007), Err(STATUS_PARSE));
    // Param2<1> clear turns the pin round, and the part lets go of it.
    let _ = gpio_info(&dev, &bus, 0x0000);
    assert_eq!(source.drive_state(), Drive::HiZ);

    // `x111`: Output1 comes up high instead.
    let (_, bus, source, _, probe) = gpio_part(0x07);
    wake(&bus);
    assert_eq!(source.drive_state(), Drive::High);
    assert!(probe.high());
}

#[test]
fn an_input_pin_reports_the_net_and_refuses_to_drive() {
    let (dev, bus, source, other, _) = gpio_part(0x02);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(source.drive_state(), Drive::HiZ);
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(0));
    other.raise();
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(1));
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Err(STATUS_PARSE));
}

#[test]
fn a_matching_checkmac_on_the_signal_key_asserts_the_pin_before_the_status_and_a_miss_drops_it() {
    // `01`, bit 3 clear, default 0, SignalKey 0: the authorisation output
    // on the fixture's `KEY0` slot.
    let (dev, bus, source, _, probe) = gpio_part(0x01);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(source.drive_state(), Drive::Low, "Auth0 comes up low");
    // Without authorisation the pin stays at its default however it is asked.
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(0));
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(0));

    // A match asserts it — on the wire before the status is read back.
    let status = checkmac_then_look(&dev, &bus, 0, &KEY0, || {
        assert!(probe.high(), "Table 2-5: the SCL pin is asserted");
    });
    assert_eq!(status, STATUS_OK);
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(1));
    // §9.9: the default is always reachable, and the other level is again
    // while `SignalKey` is the authorised slot.
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Ok(0));
    assert!(!probe.high());
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(1));
    assert!(probe.high());

    // A miss on the signal key drops it, before its status too, and takes
    // the authorisation with it.
    let status = checkmac_then_look(&dev, &bus, 0, &[0x55; 32], || {
        assert!(!probe.high(), "a miss returns the pin to its default");
    });
    assert_eq!(status, STATUS_MISCOMPARE);
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(0));

    // A match on another slot authorises that slot and leaves the pin alone.
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    assert!(probe.high());
    assert_eq!(host_checkmac(&dev, &bus, 9, &[0; 32]), STATUS_OK);
    assert!(probe.high());
    assert_eq!(
        gpio_info(&dev, &bus, 0x0002),
        Ok(0),
        "the default needs nothing"
    );
    assert_eq!(
        gpio_info(&dev, &bus, 0x0003),
        Ok(0),
        "AuthKeyID is 9 now, not SignalKey"
    );
}

#[test]
fn the_pin_survives_sleep_and_its_authorisation_does_not() {
    let (dev, bus, source, _, probe) = gpio_part(0x01);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    assert!(probe.high());
    // §7: direction and state "remain unchanged during sleep and idle".
    write_word(&bus, WORD_SLEEP, &[]);
    assert!(probe.high());
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(source.drive_state(), Drive::High);
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(1));
    // §2.2.5: `AuthValid` does not survive sleep, so once dropped the pin
    // cannot be raised again without a new `CheckMac`.
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Ok(0));
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(0));

    // A power cycle puts it back to an input until the next first wake.
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(source.drive_state(), Drive::HiZ);
    wake(&bus);
    assert_eq!(source.drive_state(), Drive::Low);
}

#[test]
fn auth1_starts_high_and_signal_key_comes_from_bits_7_to_4() {
    // `1001 0101`: Auth1 (default 1), SignalKey 9. Slot 9 holds the fixture's zeros.
    let (dev, bus, _, _, probe) = gpio_part(0x95);
    wake(&bus);
    let _ = read_packet(&bus);
    assert!(probe.high(), "Auth1's power-up state is one");
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    assert!(probe.high(), "slot 0 is not the signal key");
    assert_eq!(host_checkmac(&dev, &bus, 9, &[0; 32]), STATUS_OK);
    assert!(
        !probe.high(),
        "asserted is the other level from the default"
    );
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(1));
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Ok(0));
}

#[test]
fn intrusion_mode_reports_a_latch_only_authorisation_sets() {
    // `01` with bit 3 set: intrusion detection on SignalKey 0.
    let (dev, bus, source, _, _) = gpio_part(0x09);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(source.drive_state(), Drive::HiZ, "the pin is an input");
    assert_eq!(
        gpio_info(&dev, &bus, 0x0003),
        Ok(0),
        "no authorisation, no set"
    );
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    assert_eq!(gpio_info(&dev, &bus, 0x0003), Ok(1));
    assert_eq!(gpio_info(&dev, &bus, 0x0000), Ok(1));
    assert_eq!(gpio_info(&dev, &bus, 0x0002), Ok(0));
    assert_eq!(source.drive_state(), Drive::HiZ);
}

#[test]
fn a_part_with_its_pin_asserted_round_trips_to_an_identical_chunk() {
    let (dev, bus, _, _, _) = gpio_part(0x01);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    let bytes = save(&dev);

    // A part that has never woken, restored into the moment above: the
    // pin, the authorisation and the mode it read all come back, and the
    // wire hears the level at the load.
    let (other, bus2, source, _, probe) = gpio_part(0x01);
    assert_eq!(source.drive_state(), Drive::HiZ);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "atecc",
            ATECC_CLASS.name,
            ATECC_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert!(probe.high());
    assert_eq!(gpio_info(&other, &bus2, 0x0002), Ok(0));
    assert_eq!(
        gpio_info(&other, &bus2, 0x0003),
        Ok(1),
        "the authorisation came back with it"
    );
}

#[test]
fn a_v3_snapshot_of_a_single_wire_part_reads_its_pin_at_the_next_wake() {
    let (dev, _, _, _, _) = gpio_part(0x07);
    let now = save(&dev);
    let gpio = encoded_len(|w| GpioTail::default().write(w).unwrap());
    // v3 stopped short of the GPIO tail and of v6's to v9's after it.
    let sda = encoded_len(|w| w.write_u64(u64::MAX).unwrap());
    let pin = encoded_len(|w| PinTail::default().write(w).unwrap());
    let kdf = encoded_len(|w| KdfTail::default().write(w).unwrap());
    let resync = encoded_len(|w| ResyncTail::default().write(w).unwrap());
    let v3 = older(&now, gpio + sda + pin + kdf + resync, 3);
    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let (other, bus, source, _, _) = gpio_part(0x07);
    let reader = StateReader::new(&v3).unwrap();
    let chunk = reader
        .load("atecc", CLASS_NAME, STATE_VERSION, &steps)
        .unwrap();
    Device::load(&other, &mut chunk.reader()).unwrap();
    assert_eq!(source.drive_state(), Drive::HiZ);
    wake(&bus);
    assert_eq!(
        source.drive_state(),
        Drive::High,
        "Output1, read at the wake"
    );
}

/// §4.2 J's first half on slot `k`, after authorising slot 1: the status of
/// the HMAC start.
fn host_hmac_start(dev: &Atecc, bus: &I2cBus, k: u16) -> u8 {
    assert_eq!(host_checkmac(dev, bus, 1, &PAIRING), STATUS_OK);
    status(dev, bus, &command(OP_SHA, 0x04, k, &[]))
}

/// Counter 0, read.
fn counter0(dev: &Atecc, bus: &I2cBus) -> u32 {
    let out = call(dev, bus, &command(OP_COUNTER, 0x00, 0x0000, &[]));
    u32::from_le_bytes([out[0], out[1], out[2], out[3]])
}

#[test]
fn limited_use_counts_every_slot_4_hmac_and_countmatch_ends_them() {
    // rsemu #27's comment, §3.4 and §7 scenario 8.
    let (dev, bus) = self_provisioned();
    assert_eq!(counter0(&dev, &bus), 0);
    // Setting the first PIN: the slot-4 use counts one...
    assert_eq!(host_hmac_start(&dev, &bus, 4), STATUS_OK);
    assert_eq!(counter0(&dev, &bus), 1);
    // ...then m = (1 + 13 + 32) & !31 = 32 goes into slot 6 under slot 3,
    // and 18 increments bring the counter to m - 13.
    let mut slot6 = [0u8; 32];
    slot6[0..4].copy_from_slice(&32u32.to_le_bytes());
    slot6[4..8].copy_from_slice(&32u32.to_le_bytes());
    assert_eq!(
        host_encrypted_write(&dev, &bus, (6, 0), (3, &[0; 32]), &slot6),
        STATUS_OK
    );
    for _ in 0..18 {
        let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    }
    assert_eq!(counter0(&dev, &bus), 19, "13 attempts left");
    // Thirteen attempts, right or wrong, then the HMAC key is spent.
    for n in 0..13 {
        assert_eq!(host_hmac_start(&dev, &bus, 4), STATUS_OK, "attempt {n}");
    }
    assert_eq!(counter0(&dev, &bus), 32);
    assert_eq!(host_hmac_start(&dev, &bus, 4), STATUS_EXEC);
    assert_eq!(counter0(&dev, &bus), 32, "a refused use counts nothing");
    // And `Counter` will not pass the match value either.
    assert_eq!(
        status(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[])),
        STATUS_EXEC
    );
    // A slot that is not `LimitedUse` counts nothing.
    assert_eq!(host_hmac_start(&dev, &bus, 2), STATUS_OK);
    assert_eq!(counter0(&dev, &bus), 32);
}

#[test]
fn req_auth_wants_a_checkmac_on_its_auth_key_until_one_fails_or_the_part_sleeps() {
    let (dev, bus) = self_provisioned();
    // Slot 2's KeyConfig: ReqAuth, AuthKey 1.
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x04, 0x0002, &[])),
        STATUS_EXEC
    );
    assert_eq!(host_hmac_start(&dev, &bus, 2), STATUS_OK);
    // A wrong pairing secret withdraws it.
    assert_eq!(host_checkmac(&dev, &bus, 1, &[0; 32]), STATUS_MISCOMPARE);
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x04, 0x0002, &[])),
        STATUS_EXEC
    );
    // So does sleep; idle does not.
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    write_word(&bus, WORD_IDLE, &[]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x04, 0x0002, &[])),
        STATUS_OK
    );
    write_word(&bus, WORD_SLEEP, &[]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x04, 0x0002, &[])),
        STATUS_EXEC
    );
    // Slot 1's ReqRandom: a GenDig over it under a host-chosen TempKey is
    // refused.
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &[7; 32])),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0001, &[])),
        STATUS_EXEC
    );
}

#[test]
fn key_use_restrictions_wait_for_the_data_lock() {
    // rsemu #126: the Mk4 and Q factory bootloaders `GenDig` slot 3 —
    // `0x438F`/`0x01FC`, ReqRandom and ReqAuth with AuthKey 1 — with the
    // data zone unlocked and no `CheckMac` behind it. DS20005927A §2.2.5:
    // "When the data zone is unlocked, these restrictions do not apply".
    let (dev, bus) = provisioned_short_of_the_data_lock();
    assert_eq!(MK4_SLOTS[3], (0x438f, 0x01fc));
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0018, &[0; 32])),
        STATUS_OK
    );
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0003, &[])),
        STATUS_OK,
        "ReqAuth is not enforced before the data lock"
    );
    // And the digest is the ordinary one over the slot's zeros (§9.6).
    let mut msg = vec![0u8; 32];
    msg.extend_from_slice(&[OP_GENDIG, 0x02, 0x03, 0x00, 0xee, 0x01, 0x23]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(&temp);
    let mut want = [0u8; 32];
    want.copy_from_slice(Sha256::digest(&msg).as_ref());
    assert_eq!(dev.temp_key_for_test(), Some(want));
    // ReqRandom is not either: a host-chosen TempKey is taken too.
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &[7; 32])),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0003, &[])),
        STATUS_OK
    );

    // Once the data zone is locked, both are back.
    lock_the_data_zone(&dev, &bus);
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0003, &[])),
        STATUS_EXEC,
        "no CheckMac on slot 1"
    );
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0003, &[])),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &[7; 32])),
        STATUS_OK
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0003, &[])),
        STATUS_EXEC,
        "ReqRandom refuses a host-chosen TempKey"
    );
}

#[test]
fn limited_use_does_not_count_before_the_data_lock() {
    // Slot 4 is LimitedUse (SlotConfig bit 5) and ReqAuth. Before the data
    // lock neither applies (DS20005927A §2.2.1, §2.2.5): the key works
    // without authorisation, as often as the host likes, and Counter[0]
    // stays where it was — a factory that exercises the key does not spend
    // the unit's PIN attempts.
    let (dev, bus) = provisioned_short_of_the_data_lock();
    assert_ne!(MK4_SLOTS[4].0 & 0x0020, 0, "slot 4 is LimitedUse");
    for n in 0..40 {
        assert_eq!(
            status(&dev, &bus, &command(OP_SHA, 0x04, 0x0004, &[])),
            STATUS_OK,
            "use {n}"
        );
    }
    assert_eq!(counter0(&dev, &bus), 0);

    lock_the_data_zone(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_SHA, 0x04, 0x0004, &[])),
        STATUS_EXEC,
        "ReqAuth, once locked"
    );
    assert_eq!(counter0(&dev, &bus), 0, "a refused use counts nothing");
    assert_eq!(host_hmac_start(&dev, &bus, 4), STATUS_OK);
    assert_eq!(counter0(&dev, &bus), 1, "and now each use counts");
}

#[test]
fn the_genuine_light_goes_green_only_after_a_checkmac_on_signalkey() {
    // §7 scenario 10, with the pin on a wire. Byte 16 = E1: mode 1, low at
    // power-up, SignalKey 14 — slot 14 holds zeros after provisioning. The
    // part reads byte 16 at the first wake after a power-up (DS20005927A
    // §7), so the byte provisioning wrote takes effect at the next one.
    let (dev, bus) = self_provisioned();
    let id = WireId::new(7);
    let wire = Wire::builder().source(id).build_shared();
    dev.connect(GPIO_PIN, WireSource::new(Arc::clone(&wire), id))
        .unwrap();
    Device::reset(&dev, ResetKind::Cold);
    wake(&bus);
    let _ = read_packet(&bus);
    let light = || wire.level_of(id) == Some(Level::High);
    let info = |p2: u16| call(&dev, &bus, &command(OP_INFO, 0x03, p2, &[]))[0];

    assert_eq!(info(0), 0);
    assert_eq!(info(3), 0, "no authorisation, no green");
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    assert_eq!(host_checkmac(&dev, &bus, 14, &[1; 32]), STATUS_MISCOMPARE);
    assert_eq!(info(3), 0, "the wrong firmware digest");
    assert!(!light());
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    assert_eq!(host_checkmac(&dev, &bus, 14, &[0; 32]), STATUS_OK);
    assert!(light(), "the match itself asserts the pin (Table 2-5)");
    assert_eq!(info(3), 1);
    assert!(light());
    // It latches through sleep...
    write_word(&bus, WORD_SLEEP, &[]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(info(0), 1);
    // ...low always works...
    assert_eq!(info(2), 0);
    assert!(!light());
    // ...and a power cycle brings back GPIODefault.
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    assert_eq!(host_checkmac(&dev, &bus, 14, &[0; 32]), STATUS_OK);
    assert_eq!(info(3), 1);
    Device::reset(&dev, ResetKind::Cold);
    assert!(!light());
    assert_eq!(dev.config()[16], 0xe1, "byte 16 is not the I2C address");
}

#[test]
fn derivekey_rolls_the_pairing_key_and_the_old_secret_stops_working() {
    // §7 scenario 11: the brick.
    let (dev, bus) = self_provisioned();
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 0x0001, &[])),
        STATUS_OK
    );
    assert_ne!(dev.slot(1).unwrap()[..32], PAIRING);
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_MISCOMPARE);
    Device::reset(&dev, ResetKind::Cold);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_MISCOMPARE);
    // A slot whose WriteConfig does not allow it (slot 3, `0100`) refuses.
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 0x0003, &[])),
        STATUS_EXEC
    );
}

#[test]
fn sign_takes_its_message_from_the_digest_buffer_nonce_43_fills() {
    // §7 scenario 13: B(1); B(3, d); Nonce 43; Sign E0 on slot 7.
    let (dev, bus) = self_provisioned();
    let public = call(&dev, &bus, &command(OP_GENKEY, 0x00, 0x0007, &[0; 3]));
    assert_eq!(public.len(), 64);
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    assert_eq!(host_checkmac(&dev, &bus, 3, &[0; 32]), STATUS_OK);
    let before = dev.temp_key_for_test();
    let digest = [0x3cu8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x43, 0x0000, &digest)),
        STATUS_OK
    );
    assert_eq!(dev.temp_key_for_test(), before, "TempKey is left alone");
    let sig = call(&dev, &bus, &command(OP_SIGN, 0xe0, 0x0007, &[]));
    assert_eq!(sig.len(), 64);
    let mut sec1 = [0u8; 65];
    sec1[0] = 0x04;
    sec1[1..].copy_from_slice(&public);
    let key = EcdsaPublicKey::from_sec1(&sec1).unwrap();
    let mut raw = [0u8; 64];
    raw.copy_from_slice(&sig);
    assert!(
        key.verify_prehash(&digest, &Signature::from_bytes(&raw))
            .is_ok()
    );
    // Slot 7's AuthKey is 3: authorised by slot 1 alone, Sign refuses.
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    assert_eq!(
        status(&dev, &bus, &command(OP_SIGN, 0xe0, 0x0007, &[])),
        STATUS_EXEC
    );
}

#[test]
fn a_provisioned_part_keeps_its_serial_slots_and_pin_counter_through_a_drive() {
    let (dev, _bus) = build(&[("serial", Value::Str("0123a1b2c3d4e5f6ee".into()))]);
    assert_eq!(
        dev.serial(),
        [0x01, 0x23, 0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6, 0xee]
    );
    assert_eq!(dev.config()[8..13], [0xc3, 0xd4, 0xe5, 0xf6, 0xee]);
    assert!(Atecc::new(&Props::new().with("serial", "0123")).is_err());

    // A provisioned part, PIN counter moved, as an image...
    let (old, bus) = self_provisioned();
    for _ in 0..5 {
        let _ = call(&old, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    }
    let image = old.image();
    assert_eq!(image.len(), IMAGE_BYTES);
    // ...behind the drive the host installed: a new part is the old one,
    // serial, slots, locks and counters, and the end of the run writes
    // back what changed.
    let medium = crate::dev::medium::from_bytes(&image);
    let (new, bus) = backed(
        Arc::clone(&medium),
        &[("interface", Value::Str("swi".into()))],
    )
    .unwrap();
    new.seed_from_path("somewhere-else");
    assert_eq!(new.serial(), old.serial());
    assert_eq!(new.image(), image);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(counter0(&new, &bus), 5);
    let _ = call(&new, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    Device::flush(&new).unwrap();
    let back = file(&medium);
    assert_eq!(back, new.image());
    assert_eq!(
        back[IMAGE_BYTES - COUNTER_BYTES..IMAGE_BYTES - 4],
        6u32.to_le_bytes()
    );
}

#[test]
fn the_608c_is_the_608b_with_its_own_revision() {
    let (dev, bus) = build(&[("part", Value::Str("atecc608c".into()))]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        call(&dev, &bus, &command(OP_INFO, 0x00, 0x0000, &[])),
        vec![0x00, 0x00, 0x60, 0x05]
    );
    assert_eq!(
        dev.config()[7],
        0x05,
        "what the firmware labels the part by"
    );
}

// ---------------------------------------------------------------------------
// Keeping the part between runs
// ---------------------------------------------------------------------------

/// A part built on `medium`, installed under the drive name `se` the way
/// `--drive se=…` installs it, with `props` on top, realized at `atecc`.
fn backed(medium: Arc<dyn Medium>, props: &[(&str, Value)]) -> Result<(Atecc, Arc<I2cBus>)> {
    let hosts = Arc::new(HostObjects::new());
    medium::install(&hosts, "se", medium).expect("nothing else claimed the slot");
    let mut p = Props::new()
        .with("drive", "se")
        .with("watchdog-ticks", Value::Uint(0))
        .with_hosts(hosts);
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    let dev = Atecc::new(&p)?;
    dev.seed_from_path("atecc");
    let bus = Arc::new(I2cBus::new());
    bus.attach(dev.slave()).expect("room on the bus");
    Ok((dev, bus))
}

/// A blank file the size of the part, as `,new=1408` makes one.
fn blank_file() -> Arc<dyn Medium> {
    Arc::new(RamStore::new(IMAGE_BYTES as u64))
}

/// What the file holds, all of it.
fn file(medium: &Arc<dyn Medium>) -> Vec<u8> {
    let mut out = vec![0u8; IMAGE_BYTES];
    medium.read_at(0, &mut out).unwrap();
    out
}

/// A medium that refuses writes, as a file opened `,ro` does.
#[derive(Debug)]
struct ReadOnly(RamStore);

impl Medium for ReadOnly {
    fn capacity(&self) -> u64 {
        self.0.capacity()
    }
    fn read_at(&self, offset: u64, dst: &mut [u8]) -> MemResult {
        self.0.read_at(offset, dst)
    }
    fn write_at(&self, _offset: u64, _src: &[u8]) -> MemResult {
        Err(crate::core::error::BusError::Protected)
    }
    fn is_read_only(&self) -> bool {
        true
    }
}

#[test]
fn a_blank_file_becomes_a_new_part_and_the_first_flush_writes_all_of_it() {
    let medium = blank_file();
    let (dev, _bus) = backed(
        Arc::clone(&medium),
        &[
            ("config", Value::Media(Media::new("config", config_image()))),
            ("data", Value::Media(Media::new("data", data_image()))),
        ],
    )
    .unwrap();
    // All zeroes is nobody's part: the properties made this one, and the
    // file says nothing until the run ends.
    assert_eq!(dev.slot(0).unwrap()[..32], KEY0);
    assert!(file(&medium).iter().all(|b| *b == 0));
    Device::flush(&dev).unwrap();
    let held = file(&medium);
    assert_eq!(held, dev.image());
    assert_eq!(
        &held[0..2],
        &[0x01, 0x23],
        "SN[0:1] in configuration bytes 0-1"
    );
    assert_eq!(
        held[CONFIG_BYTES + OTP_BYTES..][..32],
        KEY0,
        "the data zone"
    );
    // Nothing changed, so a second flush has nothing to write.
    Device::flush(&dev).unwrap();
    assert_eq!(file(&medium), held);
}

#[test]
fn each_zone_and_both_counters_come_back_from_the_file_after_a_flush() {
    let medium = blank_file();
    let (dev, bus) = backed(
        Arc::clone(&medium),
        &[
            ("config", Value::Media(Media::new("config", config_image()))),
            ("lock", Value::Str("config".into())),
        ],
    )
    .unwrap();
    wake(&bus);
    let _ = read_packet(&bus);
    // §2.3: the OTP zone takes writes between the two locks; §2.1: the data
    // zone takes whole blocks before its lock. Then a counter, both locks.
    let otp = [0x5au8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x81, 1 << 3, &otp)),
        STATUS_OK
    );
    let slot9 = [0x99u8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 9 << 3, &slot9)),
        STATUS_OK
    );
    for _ in 0..3 {
        let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    }
    let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0001, &[]));
    assert_eq!(
        status(&dev, &bus, &command(OP_LOCK, 0x81, 0x0000, &[])),
        STATUS_OK
    );
    let serial = dev.serial();
    Device::flush(&dev).unwrap();

    // A new part on the same file: no `config`, no `lock`, and a different
    // seed, and it is still the part the first run left.
    let (again, bus) = backed(Arc::clone(&medium), &[("seed", Value::Uint(99))]).unwrap();
    assert_eq!(again.image(), dev.image());
    assert_eq!(again.serial(), serial, "the file's serial, not the seed's");
    wake(&bus);
    let _ = read_packet(&bus);
    let config = call(&again, &bus, &command(OP_READ, 0x80, 2 << 3, &[]));
    assert_eq!(config[LOCKVALUE_OFFSET - 64], LOCKED);
    assert_eq!(config[LOCKCONFIG_OFFSET - 64], LOCKED);
    assert_eq!(
        call(&again, &bus, &command(OP_READ, 0x81, 1 << 3, &[])),
        otp.to_vec()
    );
    assert_eq!(
        call(&again, &bus, &command(OP_READ, 0x82, 9 << 3, &[])),
        slot9.to_vec()
    );
    assert_eq!(
        call(&again, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[])),
        3u32.to_le_bytes().to_vec()
    );
    assert_eq!(
        call(&again, &bus, &command(OP_COUNTER, 0x00, 0x0001, &[])),
        1u32.to_le_bytes().to_vec()
    );
    // The locks hold on the far side: a locked data zone refuses what the
    // first run's unlocked one took.
    assert_eq!(
        status(&again, &bus, &command(OP_WRITE, 0x81, 1 << 3, &otp)),
        STATUS_EXEC
    );
}

#[test]
fn a_write_reaches_the_file_at_the_flush_and_a_reload_sees_it() {
    let medium = blank_file();
    let (dev, bus) = backed(
        Arc::clone(&medium),
        &[
            ("config", Value::Media(Media::new("config", config_image()))),
            ("lock", Value::Str("data".into())),
        ],
    )
    .unwrap();
    Device::flush(&dev).unwrap();
    let before = file(&medium);

    wake(&bus);
    let _ = read_packet(&bus);
    // Slot 9 is `WriteConfig` always, so a four-byte write takes after the
    // data lock (§2.2.5).
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x02, 9 << 3, &[1, 2, 3, 4])),
        STATUS_OK
    );
    let _ = call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0000, &[]));
    assert_eq!(
        file(&medium),
        before,
        "nothing reaches the file before the flush"
    );
    Device::flush(&dev).unwrap();
    let after = file(&medium);
    let changed: Vec<usize> = (0..IMAGE_BYTES)
        .filter(|&i| before[i] != after[i])
        .collect();
    let slot9 = CONFIG_BYTES + OTP_BYTES + slot_offset(9) as usize;
    let counter0 = IMAGE_BYTES - COUNTER_BYTES;
    assert!(
        changed
            .iter()
            .all(|&i| (slot9..slot9 + 4).contains(&i) || (counter0..counter0 + 4).contains(&i)),
        "only the written bytes and the counter moved: {changed:?}"
    );

    let (again, bus) = backed(medium, &[]).unwrap();
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        call(&again, &bus, &command(OP_READ, 0x02, 9 << 3, &[])),
        vec![1, 2, 3, 4]
    );
    assert_eq!(
        call(&again, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[])),
        1u32.to_le_bytes().to_vec(),
        "the counter survives the end of a run, not only a power cycle"
    );
}

#[test]
fn volatile_state_stays_behind_when_the_part_goes_to_a_file() {
    let medium = blank_file();
    let (dev, bus) = backed(
        Arc::clone(&medium),
        &[
            ("config", Value::Media(Media::new("config", config_image()))),
            ("lock", Value::Str("data".into())),
        ],
    )
    .unwrap();
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_NONCE, 0x03, 0x0000, &[0x9u8; 32])),
        STATUS_OK
    );
    assert!(dev.temp_key_for_test().is_some());
    Device::flush(&dev).unwrap();
    let (again, _) = backed(medium, &[]).unwrap();
    // §6.2: a power-up starts asleep with every volatile register empty, and
    // that is what the next run is.
    assert_eq!(again.temp_key_for_test(), None);
    assert!(!again.awake());
}

#[test]
fn a_file_that_is_not_a_part_is_refused_rather_than_half_read() {
    let refused = |image: Vec<u8>, part: &str| {
        let medium: Arc<dyn Medium> = Arc::new(RamStore::new(image.len() as u64));
        medium.write_at(0, &image).unwrap();
        match backed(medium, &[("part", Value::Str(part.into()))]) {
            Err(Error::Config { message, .. }) => message,
            other => panic!("expected a refusal, got {other:?}"),
        }
    };
    let (dev, _) = backed(blank_file(), &[]).unwrap();
    let good = dev.image();

    // Truncated: a file a crash cut short is not a part with its tail erased.
    let why = refused(good[..IMAGE_BYTES - 1].to_vec(), "atecc608a");
    assert!(why.contains("1407"), "{why}");
    // A lock byte no part can hold.
    let mut bad = good.clone();
    bad[LOCKCONFIG_OFFSET] = 0x12;
    assert!(refused(bad, "atecc608a").contains("LockConfig"));
    // The data zone locked first, which §2.4 makes impossible.
    let mut bad = good.clone();
    bad[LOCKVALUE_OFFSET] = LOCKED;
    assert!(refused(bad, "atecc608a").contains("unlocked configuration"));
    // A counter past its 21 bits.
    let mut bad = good.clone();
    bad[IMAGE_BYTES - 4..].copy_from_slice(&(COUNTER_MAX + 1).to_le_bytes());
    assert!(refused(bad, "atecc608a").contains("Counter[1]"));
    // Another part's RevNum.
    assert!(refused(good.clone(), "atecc508a").contains("RevNum"));

    // And a refused file was not written to, nor taken out of its slot by a
    // part that went on to exist.
    assert_eq!(good.len(), IMAGE_BYTES);
}

#[test]
fn a_read_only_file_behind_a_changed_part_is_an_error_at_the_flush() {
    let medium: Arc<dyn Medium> = Arc::new(ReadOnly(RamStore::new(IMAGE_BYTES as u64)));
    let (dev, _) = backed(medium, &[]).unwrap();
    // A blank file is a new part, so even the first flush has something to
    // say, and a file that cannot take it is not allowed to lose it quietly.
    assert!(matches!(Device::flush(&dev), Err(Error::State(_))));
}

#[test]
fn the_counters_property_sets_the_starting_counts_and_refuses_a_bad_image() {
    let mut counts = Vec::new();
    counts.extend_from_slice(&5u32.to_le_bytes());
    counts.extend_from_slice(&7u32.to_le_bytes());
    let (dev, bus) = build(&[
        ("config", Value::Media(Media::new("config", config_image()))),
        ("lock", Value::Str("data".into())),
        ("counters", Value::Media(Media::new("counters", counts))),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        call(&dev, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[])),
        5u32.to_le_bytes().to_vec()
    );
    assert_eq!(
        call(&dev, &bus, &command(OP_COUNTER, 0x01, 0x0001, &[])),
        8u32.to_le_bytes().to_vec()
    );

    for bad in [vec![0u8; 7], {
        let mut v = (COUNTER_MAX + 1).to_le_bytes().to_vec();
        v.extend_from_slice(&[0; 4]);
        v
    }] {
        let props = Props::new().with("counters", Value::Media(Media::new("counters", bad)));
        assert!(matches!(Atecc::new(&props), Err(Error::Config { .. })));
    }
}

#[test]
fn the_serial_property_lands_in_config_bytes_0_to_3_and_8_to_12() {
    let sn = [0x01, 0x23, 0xde, 0xad, 0xbe, 0xef, 0x42, 0x99, 0xee];
    let (dev, bus) = build(&[
        ("serial", Value::Str("0123deadbeef4299ee".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    // `build` has realized it at a path, which would derive a serial; the
    // property is the part's and stays.
    assert_eq!(dev.serial(), sn);
    let config = dev.config();
    assert_eq!(&config[0..4], &sn[0..4], "SN[0:3]");
    assert_eq!(&config[8..13], &sn[4..9], "SN[4:8]");
    assert_eq!(&config[4..8], &dev.part().revnum(), "RevNum between them");
    wake(&bus);
    let _ = read_packet(&bus);
    let block0 = call(&dev, &bus, &command(OP_READ, 0x80, 0x0000, &[]));
    assert_eq!(&block0[0..4], &sn[0..4]);
    assert_eq!(&block0[8..13], &sn[4..9]);

    // Without it, the seed-derived number: 01 23, six bytes, EE.
    let (other, _) = blank();
    let derived = other.serial();
    assert_eq!((&derived[0..2], derived[8]), (&[0x01, 0x23][..], 0xee));
    assert_ne!(derived, sn);

    for bad in [
        "0123deadbeef4299e",
        "0123deadbeef4299eeff",
        "0123deadbeef4299zz",
        "+123deadbeef4299ee",
    ] {
        let props = Props::new().with("serial", bad);
        assert!(
            matches!(Atecc::new(&props), Err(Error::Config { .. })),
            "`{bad}` is not a serial"
        );
    }
}

// ---------------------------------------------------------------------------
// WriteConfig and DeriveKey, against DS20005927A Tables 2-8 and 2-9
// ---------------------------------------------------------------------------

/// `config_image` with `SlotConfig`/`KeyConfig` replaced for some slots.
fn config_with(slots: &[(usize, u16, u16)]) -> Vec<u8> {
    let mut config = config_image();
    for (slot, slot_config, key_config) in slots {
        config[SLOTCONFIG_OFFSET + slot * 2..][..2].copy_from_slice(&slot_config.to_le_bytes());
        config[KEYCONFIG_OFFSET + slot * 2..][..2].copy_from_slice(&key_config.to_le_bytes());
    }
    config
}

/// A part with `config` and `data`, both zones locked, held awake and woken.
fn locked_with(config: Vec<u8>, data: Vec<u8>) -> (Atecc, Arc<I2cBus>) {
    let (dev, bus) = build(&[
        ("config", Value::Media(Media::new("config", config))),
        ("data", Value::Media(Media::new("data", data))),
        ("lock", Value::Str("data".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    (dev, bus)
}

/// An encrypted 32-byte write of block `b` of slot `s` under `session`, with
/// the integrity MAC of §4.2 I: the status.
fn write_under(
    dev: &Atecc,
    bus: &I2cBus,
    (s, b): (u16, u16),
    session: &[u8; 32],
    plain: &[u8; 32],
) -> u8 {
    let mut data: Vec<u8> = plain.iter().zip(session).map(|(p, k)| p ^ k).collect();
    let mut msg = session.to_vec();
    msg.extend_from_slice(&[OP_WRITE, 0x82, (s << 3) as u8, b as u8, 0xee, 0x01, 0x23]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(plain);
    data.extend_from_slice(Sha256::digest(&msg).as_ref());
    status(
        dev,
        bus,
        &command(OP_WRITE, 0x82, (b << 8) | (s << 3), &data),
    )
}

#[test]
fn bit_14_alone_makes_a_slot_encrypt_whatever_bit_15_says() {
    // DS20005927A Table 2-8: `0000` Always, `0001` PubInvalid, `001X` and
    // `10XX` Never, `X1XX` Encrypt.
    for bits in 0u8..16 {
        let want = match bits {
            0b0000 => WriteConfig::Always,
            0b0001 => WriteConfig::PubInvalid,
            0b0100..=0b0111 | 0b1100..=0b1111 => WriteConfig::Encrypt,
            _ => WriteConfig::Never,
        };
        assert_eq!(WriteConfig::decode(bits), want, "WriteConfig {bits:04b}");
    }
    // End to end: slot 10 is `1100` under its own key, slot 11 `1000`.
    let (dev, bus) = locked_with(
        config_with(&[(10, 0xca00, 0), (11, 0x8b00, 0)]),
        data_image(),
    );
    let plain = [0x6du8; 32];
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 10 << 3, &plain)),
        STATUS_EXEC,
        "an Encrypt slot takes nothing in the clear"
    );
    let session = host_gendig(&dev, &bus, 10, &[0; 32]);
    assert_eq!(
        write_under(&dev, &bus, (10, 0), &session, &plain),
        STATUS_OK
    );
    assert_eq!(dev.slot(10).unwrap()[..32], plain);
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 11 << 3, &plain)),
        STATUS_EXEC,
        "`1000` is Never"
    );
}

#[test]
fn an_encrypted_write_needs_a_session_over_its_own_write_key() {
    // §2.2.3 Table 2-8: an Encrypt slot's data "must be encrypted by the
    // system with WriteKey". A session key from a GenDig over another slot
    // is refused even with a MAC that is right for it (rsemu #76,
    // "session-key binding").
    let (dev, bus) = self_provisioned();
    let plain = [0x19u8; 32];
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    let other = host_gendig(&dev, &bus, 5, &[0; 32]);
    assert_eq!(write_under(&dev, &bus, (9, 0), &other, &plain), STATUS_EXEC);
    assert_eq!(dev.slot(9).unwrap()[..32], [0; 32]);
    // Slot 9's WriteKey is 3.
    assert_eq!(host_checkmac(&dev, &bus, 1, &PAIRING), STATUS_OK);
    let own = host_gendig(&dev, &bus, 3, &[0; 32]);
    assert_eq!(write_under(&dev, &bus, (9, 0), &own, &plain), STATUS_OK);
    assert_eq!(dev.slot(9).unwrap()[..32], plain);
}

#[test]
fn a_block_that_runs_past_its_slot_reads_none_of_the_next_one() {
    // Block 2 of a 72-byte slot holds eight bytes and block 1 of a 36-byte
    // one four; the rest of the 32 is not the next slot's first bytes (rsemu
    // #27's comment, §6 "Block 2 of 72-byte slots"). The next slots here are
    // full of a pattern, so a read that strayed into them would show it.
    let mut data = data_image();
    let slot = |n: usize| slot_offset(n) as usize..(slot_offset(n) + SLOT_SIZES[n]) as usize;
    data[slot(5)].fill(0x55);
    data[slot(6)].fill(0xa6);
    data[slot(9)].fill(0x99);
    data[slot(10)].fill(0xaa);
    let (dev, bus) = locked_with(config_with(&[(5, 0, 0), (6, 0, 0)]), data);
    let mut want = vec![0x99u8; 8];
    want.extend_from_slice(&[0; 24]);
    assert_eq!(
        call(
            &dev,
            &bus,
            &command(OP_READ, 0x82, (2 << 8) | (9 << 3), &[])
        ),
        want
    );
    let mut want = vec![0x55u8; 4];
    want.extend_from_slice(&[0; 28]);
    assert_eq!(
        call(
            &dev,
            &bus,
            &command(OP_READ, 0x82, (1 << 8) | (5 << 3), &[])
        ),
        want
    );
    // And a block wholly past the end is no block at all.
    assert_eq!(
        status(
            &dev,
            &bus,
            &command(OP_READ, 0x82, (3 << 8) | (9 << 3), &[])
        ),
        STATUS_PARSE
    );
}

/// What DS20005927A §9.4 says `DeriveKey` writes: SHA-256 of the source key,
/// opcode, mode, `param2`, SN<8>, SN<0:1>, 25 zeros and `TempKey`.
fn derived(source: &[u8; 32], mode: u8, target: u16, temp: &[u8; 32]) -> Vec<u8> {
    let mut msg = source.to_vec();
    msg.extend_from_slice(&[OP_DERIVEKEY, mode, target as u8, (target >> 8) as u8]);
    msg.extend_from_slice(&[0xee, 0x01, 0x23]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(temp);
    Sha256::digest(&msg).as_ref().to_vec()
}

#[test]
fn derivekey_creates_on_bit_12_rolls_without_it_and_checks_the_bit_15_mac() {
    // Table 2-9: bit 13 allows it, bit 12 takes the parent (`WriteKey`)
    // rather than the target, bit 15 wants an authorising MAC; bit 14 is
    // "X". Slot 11 is the parent, `LimitedUse`, and `ReqAuth` on slot 0.
    const PARENT: [u8; 32] = [0xb1; 32];
    const T10: [u8; 32] = [0x10; 32];
    const T12: [u8; 32] = [0x12; 32];
    const T13: [u8; 32] = [0x13; 32];
    let mut data = data_image();
    for (slot, bytes) in [(10, T10), (11, PARENT), (12, T12), (13, T13)] {
        let at = slot_offset(slot) as usize;
        data[at..at + 32].copy_from_slice(&bytes);
    }
    let secret = 0x0080;
    let (dev, bus) = locked_with(
        config_with(&[
            // `0011`: create from slot 11.
            (10, 0x3b00 | secret, 0),
            (11, 0x0020 | secret, 0x0080),
            // `1010`: roll, with a MAC under slot 11.
            (12, 0xab00 | secret, 0),
            // `0110`: roll — bit 14 is not the create bit — and LimitedUse,
            // which a roll ignores on its target.
            (13, 0x6b20 | secret, 0),
            // A P-256 private key is never a DeriveKey target.
            (14, 0x2000 | secret, 0x0001 | (4 << 2)),
        ]),
        data,
    );
    let counter = |dev: &Atecc| {
        let out = call(dev, &bus, &command(OP_COUNTER, 0x00, 0x0000, &[]));
        u32::from_le_bytes([out[0], out[1], out[2], out[3]])
    };

    // Roll: the target's own bytes, and no count for its LimitedUse.
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 13, &[])),
        STATUS_OK
    );
    assert_eq!(dev.slot(13).unwrap()[..32], derived(&T13, 0, 13, &temp)[..]);
    assert_eq!(
        counter(&dev),
        0,
        "\"DeriveKey always ignores LimitedUse for the target key\""
    );

    // Create: the parent's ReqAuth first...
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 10, &[])),
        STATUS_EXEC
    );
    assert_eq!(host_checkmac(&dev, &bus, 0, &KEY0), STATUS_OK);
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 10, &[])),
        STATUS_OK
    );
    // ...and then the parent's bytes, and one use of the limited parent.
    assert_eq!(
        dev.slot(10).unwrap()[..32],
        derived(&PARENT, 0, 10, &temp)[..]
    );
    assert_eq!(counter(&dev), 1);

    // The MAC: missing, wrong, right.
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 12, &[])),
        STATUS_PARSE
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 12, &[0; 32])),
        STATUS_MISCOMPARE
    );
    assert_eq!(
        dev.slot(12).unwrap()[..32],
        T12,
        "a wrong MAC derives nothing"
    );
    let mut msg = PARENT.to_vec();
    msg.extend_from_slice(&[OP_DERIVEKEY, 0x00, 12, 0x00, 0xee, 0x01, 0x23]);
    let mac = Sha256::digest(&msg).as_ref().to_vec();
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 12, &mac)),
        STATUS_OK
    );
    assert_eq!(dev.slot(12).unwrap()[..32], derived(&T12, 0, 12, &temp)[..]);

    // The refusals of §9.4 and Table 9-14.
    let _ = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 14, &[])),
        STATUS_EXEC,
        "an ECC private key"
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x01, 13, &[])),
        STATUS_PARSE,
        "mode bits 1-0 must be zero"
    );
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x04, 13, &[])),
        STATUS_EXEC,
        "Mode<2> against a random TempKey"
    );
}

#[test]
fn derivekey_needs_only_the_configuration_zone_locked() {
    // §9.4: "DeriveKey always returns an error if ... the configuration zone
    // has not been locked" — that zone, not the data zone.
    let (dev, bus) = build(&[
        (
            "config",
            Value::Media(Media::new("config", config_with(&[(13, 0x2d80, 0)]))),
        ),
        ("data", Value::Media(Media::new("data", data_image()))),
        ("lock", Value::Str("config".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    let temp = host_nonce(&dev, &bus);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 13, &[])),
        STATUS_OK
    );
    assert_eq!(
        dev.slot(13).unwrap()[..32],
        derived(&[0; 32], 0, 13, &temp)[..]
    );
}

// ---------------------------------------------------------------------------
// The single wire on a pin
// ---------------------------------------------------------------------------

/// The host's open-drain output on the bench net.
const PIN_HOST: WireId = WireId::new(40);
/// The part's.
const PIN_PART: WireId = WireId::new(41);

/// A host bit-banging a single-wire part's `sda` pin: one open-drain net with
/// a pull-up, the host's output stage and the part's on it, timed in the
/// part's own ticks — a microsecond each, at the default `exec-scale`.
struct PinBench {
    dev: Atecc,
    net: Arc<Wire>,
    host: WireSource,
    now: u64,
}

impl PinBench {
    fn new() -> PinBench {
        PinBench::around(swi_part())
    }

    fn around(dev: Atecc) -> PinBench {
        let ids = [PIN_HOST, PIN_PART];
        let pin = dev.sink(line::SDA_NAME, &ids).expect("an sda pin");
        let net = Wire::builder()
            .sources(&ids)
            .sink(pin.sink, pin.line)
            .resolved(crate::core::wire::Pull::Up)
            .build_shared();
        dev.connect(line::SDA_NAME, WireSource::new(Arc::clone(&net), PIN_PART))
            .expect("the part drives sda");
        let host = WireSource::new(Arc::clone(&net), PIN_HOST);
        host.release();
        dev.announce(line::SDA_NAME);
        let now = dev.ticks();
        PinBench {
            dev,
            net,
            host,
            now,
        }
    }

    fn at(&mut self, t: u64) {
        assert!(t >= self.now, "the bench only goes forward");
        self.dev.advance_to(t);
        self.now = t;
    }

    fn line_low(&self) -> bool {
        self.net.resolve_net() == Level::Low
    }

    fn pull(&mut self, t: u64) {
        self.at(t);
        self.host.drive(Drive::Low);
    }

    fn let_go(&mut self, t: u64) {
        self.at(t);
        self.host.release();
    }

    /// The line held low for `us`, then tWHI before anything else.
    fn wake(&mut self, us: u64) {
        let t = self.now + 10;
        self.pull(t);
        self.let_go(t + us);
        self.at(t + us + 1_500);
    }

    /// One token from here: a 4 µs start pulse and, for a zero, a second
    /// one 9 µs after the first; the next token 39 µs on (DS40002025A
    /// Table 5-1, at the 230.4 kBaud of DS40002249B §8.1).
    fn token(&mut self, bit: bool) {
        let t = self.now;
        self.pull(t);
        self.let_go(t + 4);
        if !bit {
            self.pull(t + 9);
            self.let_go(t + 13);
        }
        self.at(t + 39);
    }

    fn byte(&mut self, byte: u8) {
        for i in 0..8 {
            self.token((byte >> i) & 1 != 0);
        }
    }

    /// Sample the line every tick for `ticks`, returning each change as
    /// `(tick, low)`.
    fn listen(&mut self, ticks: u64) -> Vec<(u64, bool)> {
        let mut out = Vec::new();
        let mut was = self.line_low();
        for _ in 0..ticks {
            let t = self.now + 1;
            self.at(t);
            let low = self.line_low();
            if low != was {
                out.push((t, low));
                was = low;
            }
        }
        out
    }
}

/// A single-wire part held awake.
fn swi_part() -> Atecc {
    build(&[
        ("interface", Value::Str("swi".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ])
    .0
}

/// The bytes an answer's edges carry: one falling edge per token, and a
/// second inside half a frame making it a zero; least significant bit first.
fn decode_pin(edges: &[(u64, bool)]) -> Vec<u8> {
    let falls: Vec<u64> = edges.iter().filter(|e| e.1).map(|e| e.0).collect();
    let mut bits = Vec::new();
    let mut i = 0;
    while i < falls.len() {
        if i + 1 < falls.len() && falls[i + 1] - falls[i] < 20 {
            bits.push(false);
            i += 2;
        } else {
            bits.push(true);
            i += 1;
        }
    }
    bits.chunks(8)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0u8, |b, (k, &v)| b | (u8::from(v) << k))
        })
        .collect()
}

#[test]
fn a_host_bit_banging_the_pin_wakes_the_part_and_reads_its_wake_token() {
    let mut b = PinBench::new();
    // Too short for a wake (`wake-low-ns`, 30 µs by default), and a data
    // token to a sleeping part is ignored (§8.1).
    b.wake(20);
    assert!(!b.dev.awake());
    b.wake(100);
    assert!(
        b.dev.awake(),
        "100 µs low is past tWLO (DS40002249B §7.1.1)"
    );

    b.byte(Flag::TRANSMIT.0);
    // The flag's last token began 39 µs ago; the answer is a turnaround
    // after it has gone (§8.2).
    let flag_end = b.now;
    let edges = b.listen(32 * 39 + 200);
    assert_eq!(decode_pin(&edges), WAKE_TOKEN.to_vec());
    let first = edges[0].0;
    assert!(
        first >= flag_end + 64,
        "the answer began {} µs after the flag, inside tTURNAROUND",
        first - flag_end
    );
    // The part's pulses are the host's: a start bit low, and a zero's second
    // low bit after one high one. `0x04`'s first token is a zero.
    assert_eq!(edges[1].0 - edges[0].0, 4, "tSTART");
    assert_eq!(edges[2].0 - edges[0].0, 9, "tSTART + tZHI");
    assert_eq!(edges[3].0 - edges[2].0, 4, "tZLO");
    assert_eq!(edges[4].0 - edges[0].0, 39, "one token frame");
    assert!(!b.line_low(), "and the line is the pull-up's again");
}

#[test]
fn a_bit_banged_command_reads_the_configuration_zone() {
    let mut b = PinBench::new();
    b.wake(100);
    b.byte(Flag::COMMAND.0);
    for byte in command(OP_READ, 0x80, 0x0000, &[]) {
        b.byte(byte);
    }
    assert!(b.dev.busy(), "§9.4: the group's last token ran the command");
    let t = b.now + 5_000;
    b.at(t);
    b.byte(Flag::TRANSMIT.0);
    let edges = b.listen(35 * 8 * 39 + 200);
    let answer = decode_pin(&edges);
    assert_eq!(body(&answer), b.dev.config()[..32].to_vec());
    assert_eq!(answer[1 + I2C_ENABLE_OFFSET], 0x00, "a single-wire part");
}

#[test]
fn the_pin_and_the_uart_link_carry_the_same_packets() {
    // One packet layer: what a bit-banged host reads is what a UART host on
    // an identically built part reads.
    let mut b = PinBench::new();
    b.wake(100);
    b.byte(Flag::TRANSMIT.0);
    let _ = b.listen(32 * 39 + 200);
    b.byte(Flag::COMMAND.0);
    for byte in command(OP_RANDOM, 0x00, 0x0000, &[]) {
        b.byte(byte);
    }
    let t = b.now + 30_000;
    b.at(t);
    b.byte(Flag::TRANSMIT.0);
    let by_pin = decode_pin(&b.listen(35 * 8 * 39 + 200));

    let dev = swi_part();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);
    let by_link = swi_call(&dev, &link, &command(OP_RANDOM, 0x00, 0x0000, &[]));
    assert_eq!(body(&by_pin), by_link);
}

#[test]
fn a_bit_banged_answer_snapshotted_mid_token_finishes_on_the_restored_part() {
    let mut a = PinBench::new();
    a.wake(100);
    a.byte(Flag::TRANSMIT.0);
    // Into the answer, inside the low half of a token.
    let before = a.listen(64 + 39 * 3 + 2);
    assert!(a.line_low(), "cut while the part holds the line");
    let saved = save(&a.dev);

    let other = swi_part();
    let reader = StateReader::new(&saved).unwrap();
    let chunk = reader
        .load("atecc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&other, &mut chunk.reader()).unwrap();
    let mut b = PinBench::around(other);
    assert_eq!(save(&b.dev), saved, "the state round-trips");
    assert!(b.line_low(), "the restored part holds the line too");

    let rest_a = a.listen(32 * 39);
    let rest_b = b.listen(32 * 39);
    assert_eq!(rest_a, rest_b);
    let mut all = before;
    all.extend(rest_b);
    assert_eq!(decode_pin(&all), WAKE_TOKEN.to_vec());
}

#[test]
fn an_i2c_parts_sda_is_not_a_single_wire() {
    // The pin engine is the single-wire part's: on an I²C part the same port
    // still feeds the bit-level I²C front end and the SDA wake.
    let (dev, _) = build(&[("watchdog-ticks", Value::Uint(0))]);
    let mut b = PinBench::around(dev);
    b.wake(100);
    assert!(b.dev.awake(), "the SDA wake (§6.1)");
    b.byte(Flag::TRANSMIT.0);
    assert!(b.listen(32 * 39 + 200).is_empty(), "no single wire here");
}

#[test]
fn a_bit_banging_host_polling_through_a_command_is_answered() {
    // rsemu #214 on the pin rather than the link: a host polling with the
    // transmit flag every 0.42 ms while `Nonce` executes, the command ending
    // part way through a flag. The pin engine stamps each token on its own
    // falling edge, so the tokens of one flag are one frame apart and the
    // part finds the next whole flag after the busy spell (rsemu #225 is
    // the same for the UART link).
    let mut b = PinBench::new();
    b.wake(100);
    b.byte(Flag::COMMAND.0);
    for byte in command(OP_NONCE, 0x00, 0x0000, &[0x5a; 20]) {
        b.byte(byte);
    }
    assert!(b.dev.busy(), "§9.4: Nonce takes time");
    let done = b.dev.shared.state.lock().busy_until;
    let (first, period) = (b.now + 200, 420);
    let into = (done - first) % period;
    assert!(
        into > 0 && into < 7 * 39,
        "the command must end part way through a flag, not {into} µs into a period"
    );

    let last_tok = |b: &PinBench| b.dev.shared.state.lock().swi_last_tok;
    let mut answer = Vec::new();
    for poll in 0..101 {
        b.at(first + poll * period);
        let mut stamps = Vec::new();
        for i in 0..8 {
            b.token((Flag::TRANSMIT.0 >> i) & 1 != 0);
            stamps.push(last_tok(&b));
        }
        for pair in stamps.windows(2) {
            assert_eq!(pair[1] - pair[0], 39, "flag {poll} stamped {stamps:?}");
        }
        // The answer begins a turnaround after the flag (§8.2).
        let mut edges = b.listen(100);
        if !edges.is_empty() {
            edges.extend(b.listen(35 * 8 * 39));
            answer = decode_pin(&edges);
            break;
        }
    }
    assert_eq!(answer.len(), 35, "RandOut, framed: {answer:02x?}");
    assert_eq!(crc16(&answer[..33]), [answer[33], answer[34]]);
}

#[test]
fn a_link_token_is_stamped_with_the_instant_the_host_says_it_began() {
    // rsemu #225: a token the UART link delivers carries when it began, in
    // picoseconds from the scheduler's published position, and the part
    // takes that instant in its own ticks — not where it stands. With no
    // scheduler the part's own tick is the position measured from.
    let dev = swi_part();
    let link = wire(&dev);
    swi_wake(&link);
    swi_wake_token(&link);
    dev.advance_to(dev.ticks() + 10_000);
    let base = dev.ticks();
    let last_tok = || dev.shared.state.lock().swi_last_tok;
    // Three tokens one 230.4 kBaud frame apart, the first a frame and a
    // half before the part's position and the last after it.
    let frame = TOKEN_FRAME_PS as i64;
    let mut stamps = Vec::new();
    for k in 0..3i64 {
        link.deliver_at(Token::ZERO, 4_340, (2 * k - 3) * frame / 2);
        stamps.push(last_tok());
    }
    assert_eq!(dev.ticks(), base, "an instant is never advanced to");
    // -1.5, -0.5 and +0.5 frames: 39.06 µs each, to the nearest tick.
    assert_eq!(stamps, [base - 59, base - 20, base + 20]);
    // And the rule reads those gaps, not the part's own: a byte can begin
    // only after two frames of idle line.
    assert!(!dev.shared.swi_resync(stamps[0], stamps[1]));
}

// ---------------------------------------------------------------------------
// KDF and the I/O protection key (DS40002138A §5.3.4)
// ---------------------------------------------------------------------------

/// `KDF` mode bits: source slot, target the output buffer encrypted, HKDF —
/// what the BitBox02's password stretch sends.
const KDF_SLOT_ENC_HKDF: u8 = 0x02 | 0x14 | 0x40;

/// A `KDF` command: `details` little-endian, then the message.
fn kdf(mode: u8, key_id: u16, details: u32, msg: &[u8]) -> Vec<u8> {
    let mut data = details.to_le_bytes().to_vec();
    data.extend_from_slice(msg);
    command(OP_KDF, mode, key_id, &data)
}

/// HMAC-SHA-256, the HKDF step the part computes.
fn hmac(key: &[u8], msg: &[u8]) -> [u8; 32] {
    let mut out = [0u8; 32];
    out.copy_from_slice(HmacSha256::mac(key, msg).as_ref());
    out
}

/// The host's side of §5.3.4.4: XOR each 32-byte block with SHA-256 of the
/// I/O protection key and the nonce's next sixteen bytes. `answer` is the
/// encrypted result followed by the 32-byte nonce.
fn io_decrypt(io_key: &[u8; 32], answer: &[u8]) -> Vec<u8> {
    assert!(answer.len() > 32, "an encrypted answer carries its nonce");
    let (data, nonce) = answer.split_at(answer.len() - 32);
    let mut out = data.to_vec();
    for (i, block) in out.chunks_mut(32).enumerate() {
        let mut msg = io_key.to_vec();
        msg.extend_from_slice(&nonce[i * 16..i * 16 + 16]);
        let pad = Sha256::digest(&msg);
        for (b, k) in block.iter_mut().zip(pad.as_ref()) {
            *b ^= k;
        }
    }
    out
}

/// A part with `config_image`'s slots plus `extra`, `ChipOptions` set to
/// `options`, and `data` in the data zone; both zones locked.
fn kdf_part(options: u16, extra: &[(usize, u16, u16)], data: Vec<u8>) -> (Atecc, Arc<I2cBus>) {
    let mut config = config_image();
    for &(slot, slot_config, key_config) in extra {
        config[SLOTCONFIG_OFFSET + slot * 2..SLOTCONFIG_OFFSET + slot * 2 + 2]
            .copy_from_slice(&slot_config.to_le_bytes());
        config[KEYCONFIG_OFFSET + slot * 2..KEYCONFIG_OFFSET + slot * 2 + 2]
            .copy_from_slice(&key_config.to_le_bytes());
    }
    config[CHIPOPTIONS_OFFSET..CHIPOPTIONS_OFFSET + 2].copy_from_slice(&options.to_le_bytes());
    let (dev, bus) = build(&[
        ("config", Value::Media(Media::new("config", config))),
        ("data", Value::Media(Media::new("data", data))),
        ("lock", Value::Str("data".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    (dev, bus)
}

/// `ChipOptions` with the I/O protection key in slot 0 and enabled, and the
/// `KDF` AES mode enabled.
const IO_IN_SLOT_0: u16 = 0x0006;

#[test]
fn hkdf_into_the_clear_output_is_hmac_under_the_slot_key() {
    // §5.3.4.3: "a single iteration of HMACSHA256 using the key and
    // message". Mode 0x52: source slot, target output in the clear.
    let (dev, bus) = kdf_part(0, &[], data_image());
    let msg = b"the message is the input parameter";
    let len = msg.len() as u32;
    let out = call(&dev, &bus, &kdf(0x52, 0x0000, 0x02 | (len << 24), msg));
    assert_eq!(out, hmac(&KEY0, msg));

    // A zero length is "32 bytes of 0x00" (Table 5-106).
    let out = call(&dev, &bus, &kdf(0x52, 0x0000, 0x02, &[]));
    assert_eq!(out, hmac(&KEY0, &[0u8; 32]));
    // `ZeroKey`: the key is thirty-two zeros, whatever the slot holds.
    let out = call(&dev, &bus, &kdf(0x52, 0x0000, 0x06 | (3 << 24), b"abc"));
    assert_eq!(out, hmac(&[0u8; 32], b"abc"));
}

#[test]
fn an_encrypted_output_is_the_result_xored_with_a_digest_of_the_io_key_and_the_nonce() {
    let (dev, bus) = kdf_part(IO_IN_SLOT_0, &[(4, 0x0000, 7 << 2)], {
        let mut data = data_image();
        let at = slot_offset(4) as usize;
        data[at..at + 32].copy_from_slice(&[0x44; 32]);
        data
    });
    let msg = [0x5au8; 32];
    let out = call(
        &dev,
        &bus,
        &kdf(KDF_SLOT_ENC_HKDF, 0x0004, 0x02 | (32 << 24), &msg),
    );
    // Table 5-107: the 32-byte result, then the 32-byte `OutNonce`.
    assert_eq!(out.len(), 64);
    assert_ne!(
        &out[..32],
        &hmac(&[0x44; 32], &msg),
        "it is not in the clear"
    );
    assert_eq!(io_decrypt(&KEY0, &out), hmac(&[0x44; 32], &msg));
    // The nonce is the part's own and fresh each time.
    let again = call(
        &dev,
        &bus,
        &kdf(KDF_SLOT_ENC_HKDF, 0x0004, 0x02 | (32 << 24), &msg),
    );
    assert_ne!(again[32..], out[32..]);
    assert_eq!(io_decrypt(&KEY0, &again), hmac(&[0x44; 32], &msg));

    // `KDFPROT` = 01 encrypts a clear-text mode too.
    let (dev, bus) = kdf_part(IO_IN_SLOT_0 | 0x0400, &[], data_image());
    let out = call(&dev, &bus, &kdf(0x52, 0x0000, 0x02 | (2 << 24), b"hi"));
    assert_eq!(out.len(), 64);
    assert_eq!(io_decrypt(&KEY0, &out), hmac(&KEY0, b"hi"));
    // And `10`, which no public sheet describes, refuses the output.
    let (dev, bus) = kdf_part(IO_IN_SLOT_0 | 0x0800, &[], data_image());
    assert_eq!(
        status(&dev, &bus, &kdf(0x52, 0x0000, 0x02 | (2 << 24), b"hi")),
        STATUS_EXEC
    );
}

#[test]
fn an_encrypted_output_needs_the_io_protection_key_enabled() {
    // `ChipOptions` bit 1 clear: there is no key to encrypt with.
    let (dev, bus) = kdf_part(0, &[], data_image());
    assert_eq!(
        status(&dev, &bus, &kdf(0x56, 0x0000, 0x02 | (1 << 24), b"x")),
        STATUS_EXEC
    );
}

#[test]
fn prf_is_tls_1_2_s_p_sha256_with_the_message_as_label_and_seed() {
    // The TLS 1.2 PRF (SHA-256) vector circulated on the IETF TLS list:
    // a 16-byte secret, "test label", a 16-byte seed. KeyLen 0 is one
    // 16-byte block; TargetLen 1 asks for 64 bytes.
    let secret = [
        0x9b, 0xbe, 0x43, 0x6b, 0xa9, 0x40, 0xf0, 0x17, 0xb1, 0x76, 0x52, 0x84, 0x9a, 0x71, 0xdb,
        0x35,
    ];
    let seed = [
        0xa0, 0xba, 0x9f, 0x93, 0x6c, 0xda, 0x31, 0x18, 0x27, 0xa6, 0xf7, 0x96, 0xff, 0xd5, 0x19,
        0x8c,
    ];
    let expect = [
        0xe3, 0xf2, 0x29, 0xba, 0x72, 0x7b, 0xe1, 0x7b, 0x8d, 0x12, 0x26, 0x20, 0x55, 0x7c, 0xd4,
        0x53, 0xc2, 0xaa, 0xb2, 0x1d, 0x07, 0xc3, 0xd4, 0x95, 0x32, 0x9b, 0x52, 0xd4, 0xe6, 0x1e,
        0xdb, 0x5a, 0x6b, 0x30, 0x17, 0x91, 0xe9, 0x0d, 0x35, 0xc9, 0xc9, 0xa4, 0x6b, 0x4e, 0x14,
        0xba, 0xf9, 0xaf, 0x0f, 0xa0, 0x22, 0xf7, 0x07, 0x7d, 0xef, 0x17, 0xab, 0xfd, 0x37, 0x97,
        0xc0, 0x56, 0x4b, 0xab,
    ];
    let mut data = data_image();
    data[0..16].copy_from_slice(&secret);
    let (dev, bus) = kdf_part(0, &[], data);
    let mut msg = b"test label".to_vec();
    msg.extend_from_slice(&seed);
    let len = msg.len() as u32;
    // Mode 0x12: PRF, source slot, output in the clear.
    let out = call(&dev, &bus, &kdf(0x12, 0x0000, 0x0100 | (len << 24), &msg));
    assert_eq!(out, expect.to_vec());
    // TargetLen 0: the first thirty-two.
    let out = call(&dev, &bus, &kdf(0x12, 0x0000, len << 24, &msg));
    assert_eq!(out, expect[..32].to_vec());
}

#[test]
fn prf_aead_puts_the_first_half_in_the_target_and_the_second_out_in_the_clear() {
    let (dev, bus) = kdf_part(0, &[], data_image());
    // Mode 0x0e: PRF, source slot, target the Alternate Key Buffer; Aead 01
    // with TargetLen 1, KeyLen 32.
    let msg = b"key expansion";
    let len = msg.len() as u32;
    let details = 0x0200 | 0x0100 | 0x01 | (len << 24);
    let out = call(&dev, &bus, &kdf(0x0e, 0x0000, details, msg));
    let whole = tls12_prf(&KEY0, msg, 64);
    assert_eq!(out, whole[32..].to_vec());
    assert_eq!(
        dev.shared.state.lock().alt_key.map(|k| k.to_vec()),
        Some(whole[..32].to_vec())
    );
    // Aead with the output as its target, or without TargetLen, is a parse
    // error (Table 5-100).
    assert_eq!(
        status(&dev, &bus, &kdf(0x12, 0x0000, details, msg)),
        STATUS_PARSE
    );
    assert_eq!(
        status(&dev, &bus, &kdf(0x0e, 0x0000, details & !0x0100, msg)),
        STATUS_PARSE
    );
}

#[test]
fn aes_mode_is_one_ecb_block_padded_to_thirty_two_and_needs_its_chip_option() {
    // FIPS-197 Appendix C.1.
    let key: [u8; 16] = core::array::from_fn(|i| i as u8);
    let plain: [u8; 16] = core::array::from_fn(|i| (i as u8) * 0x11);
    let cipher = [
        0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5,
        0x5a,
    ];
    let mut data = data_image();
    data[16..32].copy_from_slice(&key);
    let (dev, bus) = kdf_part(IO_IN_SLOT_0, &[], data.clone());
    // Mode 0x32: AES, source slot, output in the clear; KeyLoc 1 is bytes
    // 16..32 of the slot.
    let out = call(&dev, &bus, &kdf(0x32, 0x0000, 0x01, &plain));
    let mut expect = cipher.to_vec();
    expect.resize(32, 0);
    assert_eq!(out, expect);
    // KeyLoc 2 is past a 36-byte slot's key.
    assert_eq!(
        status(&dev, &bus, &kdf(0x32, 0x0000, 0x02, &plain)),
        STATUS_EXEC
    );
    // `ChipOptions` bit 2 clear: no AES mode.
    let (dev, bus) = kdf_part(0x0002, &[], data);
    assert_eq!(
        status(&dev, &bus, &kdf(0x32, 0x0000, 0x01, &plain)),
        STATUS_EXEC
    );
}

#[test]
fn the_internal_targets_chain_tempkey_the_upper_half_and_the_alternate_buffer() {
    let (dev, bus) = kdf_part(0, &[], data_image());
    // The upper half needs a valid lower one first (§5.3.4).
    assert_eq!(
        status(&dev, &bus, &kdf(0x46, 0x0000, 0x02 | (1 << 24), b"a")),
        STATUS_EXEC
    );
    // Slot 0 into TempKey (0x42), then into its upper half (0x46), then
    // into the Alternate Key Buffer (0x4e).
    for (mode, m) in [(0x42, b"a"), (0x46, b"b"), (0x4e, b"c")] {
        assert_eq!(
            status(&dev, &bus, &kdf(mode, 0x0000, 0x02 | (1 << 24), m)),
            STATUS_OK
        );
    }
    let lo = hmac(&KEY0, b"a");
    let hi = hmac(&KEY0, b"b");
    let alt = hmac(&KEY0, b"c");
    assert_eq!(dev.temp_key_for_test(), Some(lo));
    // Each as a source, out in the clear: TempKey (0x50), its upper half
    // (0x51), the buffer (0x53).
    for (mode, key) in [(0x50, lo), (0x51, hi), (0x53, alt)] {
        let out = call(&dev, &bus, &kdf(mode, 0x0000, 0x02 | (1 << 24), b"z"));
        assert_eq!(out, hmac(&key, b"z"), "mode {mode:#04x}");
    }
    // TempKey as message, from the buffer: the first `DataLen` bytes of the
    // 64-byte register.
    let out = call(&dev, &bus, &kdf(0x53, 0x0000, 0x01 | (40 << 24), &[]));
    let mut both = lo.to_vec();
    both.extend_from_slice(&hi);
    assert_eq!(out, hmac(&alt, &both[..40]));
    // TempKey as source, target and message is forbidden.
    assert_eq!(
        status(&dev, &bus, &kdf(0x40, 0x0000, 0x01 | (32 << 24), &[])),
        STATUS_PARSE
    );
    // Sleep clears both new registers.
    write_word(&bus, WORD_SLEEP, &[]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &kdf(0x53, 0x0000, 0x02 | (1 << 24), b"z")),
        STATUS_EXEC
    );
}

#[test]
fn a_slot_takes_a_kdf_result_only_when_its_pubinfo_says_so() {
    // Slot 10: always writable, KeyConfig.PubInfo set; slot 9 the
    // fixture's, PubInfo clear.
    let (dev, bus) = kdf_part(0, &[(10, 0x0000, 0x0002 | (7 << 2))], data_image());
    // Mode 0x4a: HKDF from slot 0 into a slot, output slot in KeyId's high
    // byte.
    assert_eq!(
        status(&dev, &bus, &kdf(0x4a, 0x0a00, 0x02 | (1 << 24), b"k")),
        STATUS_OK
    );
    assert_eq!(&dev.slot(10).unwrap()[..32], &hmac(&KEY0, b"k"));
    assert_eq!(
        status(&dev, &bus, &kdf(0x4a, 0x0900, 0x02 | (1 << 24), b"k")),
        STATUS_EXEC
    );
    // Never a private key, as source or target.
    assert_eq!(
        status(&dev, &bus, &kdf(0x4a, 0x0100, 0x02 | (1 << 24), b"k")),
        STATUS_EXEC
    );
    assert_eq!(
        status(&dev, &bus, &kdf(0x52, 0x0001, 0x02 | (1 << 24), b"k")),
        STATUS_EXEC
    );
}

#[test]
fn malformed_kdf_commands_are_parse_errors() {
    let (dev, bus) = kdf_part(IO_IN_SLOT_0, &[], data_image());
    let cases: &[(u8, u32, &[u8])] = &[
        // Mode bit 7, target 110, algorithm 11.
        (0xd2, 0x02 | (1 << 24), b"m"),
        (0x5a, 0x02 | (1 << 24), b"m"),
        (0x72, 0x02 | (1 << 24), b"m"),
        // HKDF: a reserved bit, the special-IV message, a length that is
        // not the message's.
        (0x52, 0x02 | 0x08 | (1 << 24), b"m"),
        (0x52, 0x03 | (1 << 24), b"m"),
        (0x52, 0x02 | (2 << 24), b"m"),
        // HKDF from a slot or TempKey takes no input bytes.
        (0x52, 0x01 | (1 << 24), b"m"),
        // PRF: a reserved bit, Aead 10.
        (0x12, 0x04 | (1 << 24), b"m"),
        (0x12, 0x0400 | (1 << 24), b"m"),
        // AES: anything but sixteen bytes, a reserved bit.
        (0x32, 0x00, b"short"),
        (0x32, 0x10, &[0u8; 16]),
    ];
    for &(mode, details, msg) in cases {
        assert_eq!(
            status(&dev, &bus, &kdf(mode, 0x0000, details, msg)),
            STATUS_PARSE,
            "mode {mode:#04x} details {details:#010x}"
        );
    }
    // Shorter than its Details.
    assert_eq!(
        status(&dev, &bus, &command(OP_KDF, 0x52, 0x0000, &[0x02, 0x00])),
        STATUS_PARSE
    );
    // And the 508A has no KDF at all.
    let (dev, bus) = build(&[
        ("part", Value::Str("atecc508a".into())),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    assert_eq!(
        status(&dev, &bus, &kdf(0x52, 0x0000, 0x02 | (1 << 24), b"m")),
        STATUS_PARSE
    );
}

#[test]
fn a_part_holding_kdf_registers_round_trips_to_an_identical_chunk() {
    let (dev, bus) = kdf_part(0, &[], data_image());
    for (mode, m) in [(0x42, b"a"), (0x46, b"b"), (0x4e, b"c")] {
        assert_eq!(
            status(&dev, &bus, &kdf(mode, 0x0000, 0x02 | (1 << 24), m)),
            STATUS_OK
        );
    }
    let bytes = save(&dev);
    let (other, bus2) = kdf_part(0, &[], data_image());
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "atecc",
            ATECC_CLASS.name,
            ATECC_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    // And the restored registers are the ones in use.
    let out = call(&other, &bus2, &kdf(0x53, 0x0000, 0x02 | (1 << 24), b"z"));
    assert_eq!(out, hmac(&hmac(&KEY0, b"c"), b"z"));
}

// -- the BitBox02's password stretch, against its own provisioning ---------

/// The `bitbox02` machine's part: its configuration and data zones as the
/// machine file carries them, both zones and slots 0–2 locked, `Counter[0]`
/// where its factory leaves it.
fn bitbox02_part() -> (Atecc, Arc<I2cBus>) {
    let machine = include_str!("../../../../machines/bitbox02.machine");
    let prop = |name: &str| -> String {
        let line = machine
            .lines()
            .find(|l| l.trim_start().starts_with(name))
            .unwrap_or_else(|| panic!("bitbox02.machine sets {name}"));
        let start = line.find('"').unwrap() + 1;
        let end = line.rfind('"').unwrap();
        line[start..end].into()
    };
    let (dev, bus) = build(&[
        ("part", Value::Str("atecc608a".into())),
        ("config-hex", Value::Str(prop("config-hex"))),
        ("data-hex", Value::Str(prop("data-hex"))),
        ("lock", Value::Str("data".into())),
        ("slots-locked", Value::Uint(7)),
        ("counter0", Value::Uint(1_366_651)),
        ("watchdog-ticks", Value::Uint(0)),
    ]);
    wake(&bus);
    let _ = read_packet(&bus);
    (dev, bus)
}

/// The unit's keys, as `machines/bitbox02.machine` provisions them.
fn bitbox02_key(base: u8) -> [u8; 32] {
    core::array::from_fn(|i| base + i as u8)
}

/// What a random `Nonce` with a zero `NumIn` leaves in `TempKey`, as the
/// host works it out (§9.2's 55-byte message).
fn bb_nonce(dev: &Atecc, bus: &I2cBus, num_in: &[u8; 20]) -> [u8; 32] {
    let rand_out = call(dev, bus, &command(OP_NONCE, 0x00, 0x0000, num_in));
    let mut msg = rand_out;
    msg.extend_from_slice(num_in);
    msg.extend_from_slice(&[OP_NONCE, 0x00, 0x00]);
    let mut temp = [0u8; 32];
    temp.copy_from_slice(Sha256::digest(&msg).as_ref());
    temp
}

/// BitBox's `_authorize_key`: a random nonce, then `CheckMac` mode 01 on
/// the authorisation key (slot 1) with zero `OtherData`.
fn bb_authorize(dev: &Atecc, bus: &I2cBus) -> u8 {
    let temp = bb_nonce(dev, bus, &[0; 20]);
    let sn = dev.serial();
    let mut msg = bitbox02_key(0x20).to_vec();
    msg.extend_from_slice(&temp);
    msg.extend_from_slice(&[0; 4 + 8 + 3]);
    msg.push(sn[8]);
    msg.extend_from_slice(&[0; 4]);
    msg.extend_from_slice(&sn[0..2]);
    msg.extend_from_slice(&[0; 2]);
    let mut data = vec![0u8; 32];
    data.extend_from_slice(Sha256::digest(&msg).as_ref());
    data.extend_from_slice(&[0; 13]);
    status(dev, bus, &command(OP_CHECKMAC, 0x01, 0x0001, &data))
}

/// BitBox's `_atecc_kdf`: authorise, HKDF from `slot` into the encrypted
/// output, decrypt with the I/O protection key.
fn bb_kdf(dev: &Atecc, bus: &I2cBus, slot: u16, msg: &[u8; 32]) -> [u8; 32] {
    assert_eq!(bb_authorize(dev, bus), STATUS_OK);
    let out = call(
        dev,
        bus,
        &kdf(KDF_SLOT_ENC_HKDF, slot, 0x02 | (32 << 24), msg),
    );
    assert_eq!(out.len(), 64, "slot {slot}: {out:02x?}");
    let plain = io_decrypt(&bitbox02_key(0x00), &out);
    let mut r = [0u8; 32];
    r.copy_from_slice(&plain);
    r
}

#[test]
fn the_bitbox02_password_stretch_runs_against_its_own_provisioning() {
    let (dev, bus) = bitbox02_part();
    let sn = dev.serial();

    // `_rollkey`: authorise, a random nonce, `DeriveKey` roll on slot 3. The
    // host works the new key out to check what follows (§9.4's message).
    let old_rollkey = dev.slot(3).unwrap()[..32].to_vec();
    assert_eq!(bb_authorize(&dev, &bus), STATUS_OK);
    let temp = bb_nonce(&dev, &bus, &[0; 20]);
    assert_eq!(
        status(&dev, &bus, &command(OP_DERIVEKEY, 0x00, 0x0003, &[])),
        STATUS_OK
    );
    // Slot 3 as the factory left it, past what `data-hex` covers.
    let mut msg = old_rollkey;
    msg.extend_from_slice(&[OP_DERIVEKEY, 0x00, 0x03, 0x00, sn[8], sn[0], sn[1]]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(&temp);
    let mut rollkey = [0u8; 32];
    rollkey.copy_from_slice(Sha256::digest(&msg).as_ref());

    // `_update_kdf_key`: authorise, then an encrypted write of a new key to
    // slot 4 under the encryption key (slot 2): `Nonce`, `GenDig`, `Write`.
    let kdf_key = [0x7eu8; 32];
    assert_eq!(bb_authorize(&dev, &bus), STATUS_OK);
    let temp = bb_nonce(&dev, &bus, &[0x33; 20]);
    assert_eq!(
        status(&dev, &bus, &command(OP_GENDIG, 0x02, 0x0002, &[])),
        STATUS_OK
    );
    let mut msg = bitbox02_key(0x40).to_vec();
    msg.extend_from_slice(&[OP_GENDIG, 0x02, 0x02, 0x00, sn[8], sn[0], sn[1]]);
    msg.extend_from_slice(&[0; 25]);
    msg.extend_from_slice(&temp);
    let session = Sha256::digest(&msg);
    let mut data: Vec<u8> = kdf_key
        .iter()
        .zip(session.as_ref())
        .map(|(p, k)| p ^ k)
        .collect();
    let mut mac = session.as_ref().to_vec();
    mac.extend_from_slice(&[OP_WRITE, 0x82, 0x20, 0x00, sn[8], sn[0], sn[1]]);
    mac.extend_from_slice(&[0; 25]);
    mac.extend_from_slice(&kdf_key);
    data.extend_from_slice(Sha256::digest(&mac).as_ref());
    assert_eq!(
        status(&dev, &bus, &command(OP_WRITE, 0x82, 0x0020, &data)),
        STATUS_OK
    );

    // `atecc_stretch_password`: one KDF on the roll key, which counts, then
    // two on the KDF slot, which do not.
    let before = counter0(&dev, &bus);
    let input = [0xa1u8; 32];
    let first = bb_kdf(&dev, &bus, 3, &input);
    assert_eq!(first, hmac(&rollkey, &input));
    assert_eq!(counter0(&dev, &bus), before + 1, "slot 3 is LimitedUse");
    let second = bb_kdf(&dev, &bus, 4, &first);
    let third = bb_kdf(&dev, &bus, 4, &second);
    assert_eq!(second, hmac(&kdf_key, &first));
    assert_eq!(third, hmac(&kdf_key, &second));
    assert_eq!(counter0(&dev, &bus), before + 1, "slot 4 is not");

    // Without the `CheckMac`, after a sleep: `ReqAuth` refuses both slots.
    write_word(&bus, WORD_SLEEP, &[]);
    wake(&bus);
    let _ = read_packet(&bus);
    for slot in [3, 4] {
        assert_eq!(
            status(
                &dev,
                &bus,
                &kdf(KDF_SLOT_ENC_HKDF, slot, 0x02 | (32 << 24), &input)
            ),
            STATUS_EXEC
        );
    }
    assert_eq!(counter0(&dev, &bus), before + 1, "a refusal spends nothing");
}
