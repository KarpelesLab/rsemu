use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;

fn mint_with(chip: Chip, fe: bool, sb: bool) -> Efuse {
    Efuse::minted(
        chip,
        &Mint {
            seed: 5,
            mac: [0x24, 0x0a, 0xc4, 0x12, 0x34, 0x56],
            flash_encryption: fe,
            secure_boot: sb,
        },
    )
}

#[test]
fn the_esp32_reads_its_mac_revision_and_a_protected_key_as_zero() {
    let e = mint_with(Chip::Esp32, true, true);
    assert_eq!(e.peek(0x04), 0xc412_3456);
    assert_eq!(e.peek(0x08) & 0xffff, 0x240a);
    assert_eq!(e.peek(0x0c) & (1 << 15), 1 << 15, "CHIP_VER_REV1");
    assert_eq!(e.peek(0x14) & (1 << 20), 1 << 20, "CHIP_VER_REV2");
    assert_eq!((e.peek(0x00) >> 20) & 0x7f, 1, "flash_crypt_cnt odd");
    assert_eq!(e.peek(0x38), 0, "BLOCK1 is read-protected");
    assert_ne!(e.fuses(1).unwrap()[0], 0, "but it is there");
    assert_ne!(e.peek(0x58), 0, "BLOCK2 is readable");
    assert_eq!(e.peek(0x18) & (1 << 5), 1 << 5, "ABS_DONE_1");
}

#[test]
fn programming_ors_bits_in_and_a_read_latches_them() {
    let e = mint_with(Chip::Esp32, false, false);
    let r = &e.regs;
    // BLOCK3 word 0.
    r.write(0xd8, 0x0000_00f0, !0);
    r.write(0xfc, OP_PROGRAM, !0);
    r.write(0x104, PGM_CMD, !0);
    assert_eq!(e.peek(0x104), 0, "the command clears itself");
    assert_eq!(e.peek(0x78), 0, "not read back until READ_CMD");
    r.write(0xd8, 0x0000_000f, !0);
    r.write(0x104, PGM_CMD, !0);
    r.write(0xfc, OP_READ, !0);
    r.write(0x104, READ_CMD, !0);
    assert_eq!(e.peek(0x78), 0xff, "a fuse never goes back to 0");
    assert_eq!(e.peek(0x108) & 3, 3);
    // Write-protecting BLOCK3 (wr_disable bit 9) stops further programs.
    r.write(0x1c, 1 << 9, !0);
    r.write(0xd8, 0, !0);
    r.write(0xfc, OP_PROGRAM, !0);
    r.write(0x104, PGM_CMD, !0);
    r.write(0x1c, 0, !0);
    r.write(0xd8, 0xff00, !0);
    r.write(0x104, PGM_CMD, !0);
    r.write(0xfc, OP_READ, !0);
    r.write(0x104, READ_CMD, !0);
    assert_eq!(e.peek(0x78), 0xff);
}

#[test]
fn the_s3_programs_one_block_and_keeps_key_purposes() {
    let e = mint_with(Chip::Esp32S3, true, false);
    assert_eq!(e.peek(0x44), 0xc412_3456);
    assert_eq!(e.peek(0x48) & 0xffff, 0x240a);
    assert_eq!(
        (e.peek(0x34) >> 24) & 0xf,
        4,
        "KEY0 purpose XTS_AES_128_KEY"
    );
    assert_eq!(e.peek(0x9c), 0, "KEY0 read-protected");
    let r = &e.regs;
    r.write(0x00, 0xabcd, !0);
    r.write(0x1cc, OP_PROGRAM, !0);
    r.write(0x1d4, PGM_CMD | (3 << 2), !0);
    r.write(0x1cc, OP_READ, !0);
    r.write(0x1d4, READ_CMD, !0);
    assert_eq!(e.peek(0x7c), 0xabcd, "BLOCK3, the user data");
    assert_eq!(e.peek(0x1d0) & 0xf, 1);
}

#[test]
fn the_fuses_survive_a_reset_and_a_snapshot_round_trips() {
    let e = mint_with(Chip::Esp32, false, false);
    e.regs.write(0xd8, 7, !0);
    e.regs.write(0xfc, OP_PROGRAM, !0);
    e.regs.write(0x104, PGM_CMD, !0);
    e.reset(ResetKind::Cold);
    assert_eq!(e.peek(0x78), 7);
    let restored = mint_with(Chip::Esp32, true, true);
    snapshot_round_trip(&e, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(0x78), 7);
}

#[test]
fn the_mac_crc_is_crc8_maxim() {
    // CRC-8/MAXIM's check value over "123456789" is 0xa1.
    assert_eq!(crc8(b"123456789"), 0xa1);
}
