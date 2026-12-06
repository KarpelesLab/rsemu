//! What the register block must do, what a debugger must not disturb, and what
//! a snapshot must carry.

use super::*;

use alloc::string::ToString;
use alloc::vec::Vec;
use core::sync::atomic::{AtomicU32, Ordering as AtomicOrdering};

use crate::core::space::{Region, RegionKind, UnassignedPolicy};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::dev::sd::card::{BLOCK, Identity, IdentityText, Phase};
use crate::dev::sd::{BusMode, SdCard};

/// Where guest RAM sits in the test board's address space.
const RAM_BASE: u64 = 0x2000_0000;
/// How much of it there is.
const RAM_BYTES: u64 = 64 * 1024;

/// A controller, a card in its socket, and an address space with RAM in it.
struct Rig {
    dev: Sdmmc,
    card: Arc<SdCard>,
    space: Arc<AddressSpace>,
}

fn card_of(capacity: u64, high_capacity: bool) -> Arc<SdCard> {
    let id = Identity::new(
        capacity,
        high_capacity,
        false,
        IdentityText {
            manufacturer: 0x03,
            oem: "RE",
            product: "RSEMU",
            revision: 0x10,
            serial: 0x1234_5678,
            year: 2024,
            month: 1,
        },
    )
    .expect("a plausible card");
    Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).expect("it fits"))
}

fn rig() -> Rig {
    rig_with(Some(card_of(8 * 1024 * 1024, true)))
}

fn rig_with(card: Option<Arc<SdCard>>) -> Rig {
    let slot = Arc::new(Slot::new());
    if let Some(card) = card.as_ref() {
        slot.insert(Arc::clone(card)).expect("an empty socket");
    }
    let dev = Sdmmc::with_slot(Arc::clone(&slot), "sd0".to_string());
    let space = Arc::new(AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT));
    let ram = Arc::new(crate::core::space::RamStore::new(RAM_BYTES));
    space
        .topology()
        .map(Arc::new(Region::ram("ram", ram)), RAM_BASE)
        .expect("ram maps");
    dev.attach_bus(&space, RequesterId::ANONYMOUS);
    Rig {
        dev,
        card: card.unwrap_or_else(|| card_of(64 * 1024, false)),
        space,
    }
}

fn ops(dev: &Sdmmc) -> Arc<dyn MemOps> {
    match dev.region("").expect("a register block").kind() {
        RegionKind::Io(o) => Arc::clone(o),
        other => panic!("expected an io region, got {other:?}"),
    }
}

fn poke(dev: &Sdmmc, offset: u64, value: u32) {
    ops(dev)
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is a legal bus cycle");
}

fn peek(dev: &Sdmmc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    ops(dev)
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is a legal bus cycle");
    u32::from_le_bytes(buf)
}

fn peek_debug(dev: &Sdmmc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    ops(dev)
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debugger may read");
    u32::from_le_bytes(buf)
}

/// Send one command through the register block, as a driver does.
fn command(dev: &Sdmmc, index: u32, arg: u32, waitresp: u32) -> u32 {
    poke(dev, R_ICR, ICR_MASK);
    poke(dev, R_ARGR, arg);
    poke(
        dev,
        R_CMDR,
        index | (waitresp << CMD_WAITRESP_SHIFT) | CMD_CPSMEN,
    );
    peek(dev, R_STAR)
}

fn power_on(dev: &Sdmmc) {
    poke(dev, R_POWER, POWER_ON);
    // 400 kHz from a 200 MHz kernel clock, which is what a driver programs for
    // the identification phase.
    poke(dev, R_CLKCR, 250);
}

/// Walk the identification sequence entirely through the register block, and
/// return the address the card published.
///
/// This is the milestone the whole file exists for: no test helper touches the
/// card directly, and the sequence is the one ST's own initialisation performs.
fn bring_up(dev: &Sdmmc) -> u32 {
    power_on(dev);
    let sta = command(dev, 0, 0, WAITRESP_NONE);
    assert_ne!(sta & STA_CMDSENT, 0, "CMD0 has no response to wait for");

    let sta = command(dev, 8, 0x0000_01aa, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0, "CMD8 answered");
    assert_eq!(peek(dev, R_RESP1R), 0x1aa, "the check pattern came back");
    assert_eq!(peek(dev, R_RESPCMDR), 8);

    command(dev, 55, 0, WAITRESP_SHORT);
    // ACMD41's R3 carries no CRC, which is what WAITRESP = 10b is for.
    let sta = command(dev, 41, (1 << 30) | 0x00ff_8000, WAITRESP_SHORT_NOCRC);
    assert_ne!(sta & STA_CMDREND, 0);
    let ocr = peek(dev, R_RESP1R);
    assert_ne!(ocr & (1 << 31), 0, "the card finished powering up");
    assert_ne!(ocr & (1 << 30), 0, "and it is high capacity");
    assert_eq!(peek(dev, R_RESPCMDR), 0x3f, "R3 carries no command index");

    let sta = command(dev, 2, 0, WAITRESP_LONG);
    assert_ne!(sta & STA_CMDREND, 0, "the CID arrived");
    assert_eq!(peek(dev, R_RESPCMDR), 0x3f, "nor does R2");

    let sta = command(dev, 3, 0, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0);
    let rca = peek(dev, R_RESP1R) >> 16;

    command(dev, 7, rca << 16, WAITRESP_SHORT);
    // Four-bit bus, and a 512-byte block length.
    command(dev, 55, rca << 16, WAITRESP_SHORT);
    command(dev, 6, 0b10, WAITRESP_SHORT);
    command(dev, 16, BLOCK as u32, WAITRESP_SHORT);
    poke(dev, R_CLKCR, 4);
    rca
}

/// Arm a data transfer: `len` bytes, in 512-byte blocks, in `dir`.
fn arm_data(dev: &Sdmmc, len: u32, to_host: bool) {
    poke(dev, R_DTIMER, 0x00ff_ffff);
    poke(dev, R_DLENR, len);
    let mut dctrl = (9 << DCTRL_DBLOCKSIZE_SHIFT) | DCTRL_DTEN;
    if to_host {
        dctrl |= DCTRL_DTDIR;
    }
    poke(dev, R_DCTRL, dctrl);
}

fn ram_read(space: &AddressSpace, addr: u64, len: usize) -> alloc::vec::Vec<u8> {
    let mut out = alloc::vec![0u8; len];
    space
        .read_bytes(addr, &mut out, MemAttrs::DEBUG)
        .expect("mapped RAM");
    out
}

fn ram_write(space: &AddressSpace, addr: u64, bytes: &[u8]) {
    space
        .write_bytes(addr, bytes, MemAttrs::DEBUG)
        .expect("mapped RAM");
}

fn pattern(seed: u8) -> alloc::vec::Vec<u8> {
    (0..BLOCK as u32)
        .map(|i| (i as u8).wrapping_mul(3).wrapping_add(seed))
        .collect()
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

#[test]
fn the_registers_a_driver_programs_read_back_what_it_wrote() {
    let rig = rig();
    poke(&rig.dev, R_CLKCR, 0xffff_ffff);
    assert_eq!(
        peek(&rig.dev, R_CLKCR),
        CLKCR_MASK,
        "reserved bits stay zero"
    );
    assert_eq!(rig.dev.clock_divider(), CLKCR_CLKDIV);
    // `WIDBUS = 01` is the 4-bit bus every SD driver switches to after ACMD6;
    // its low bit is bit 14, and it must read back.
    poke(&rig.dev, R_CLKCR, 0x4000 | 4);
    assert_eq!(peek(&rig.dev, R_CLKCR), 0x4004, "WIDBUS = 01 reads back");
    poke(&rig.dev, R_ARGR, 0xdead_beef);
    assert_eq!(peek(&rig.dev, R_ARGR), 0xdead_beef);
    poke(&rig.dev, R_DTIMER, 0x1234_5678);
    assert_eq!(peek(&rig.dev, R_DTIMER), 0x1234_5678);
    poke(&rig.dev, R_DLENR, 0xffff_ffff);
    assert_eq!(peek(&rig.dev, R_DLENR), DLEN_MASK, "DATALENGTH is 25 bits");
    poke(&rig.dev, R_MASKR, 0xffff_ffff);
    assert_eq!(peek(&rig.dev, R_MASKR), MASK_MASK);
    poke(&rig.dev, R_IDMABASE0R, 0x2000_0007);
    assert_eq!(
        peek(&rig.dev, R_IDMABASE0R),
        0x2000_0004,
        "an IDMA base is word aligned"
    );
    // Read-only registers swallow a write rather than faulting the bus.
    poke(&rig.dev, R_RESPCMDR, 0x3f);
    assert_eq!(peek(&rig.dev, R_RESPCMDR), 0);
    // And a reserved word answers zero, which is what this part does.
    assert_eq!(peek(&rig.dev, 0x44), 0);
    assert_eq!(peek(&rig.dev, 0x300), 0);
}

#[test]
fn an_unaligned_or_narrow_access_is_a_bus_fault() {
    let rig = rig();
    let mut byte = [0u8; 1];
    assert!(
        ops(&rig.dev)
            .read(R_STAR, &mut byte, MemAttrs::DEFAULT)
            .is_err()
    );
    let mut word = [0u8; 4];
    assert!(
        ops(&rig.dev)
            .read(R_STAR + 1, &mut word, MemAttrs::DEFAULT)
            .is_err()
    );
}

#[test]
fn a_command_with_the_power_off_times_out() {
    let rig = rig();
    let sta = command(&rig.dev, 0, 0, WAITRESP_SHORT);
    assert_ne!(sta & STA_CTIMEOUT, 0, "there is no clock on the bus");
    assert_eq!(rig.card.phase(), Phase::Idle, "and the card heard nothing");
}

#[test]
fn a_command_into_an_empty_socket_times_out() {
    let rig = rig_with(None);
    power_on(&rig.dev);
    let sta = command(&rig.dev, 8, 0x1aa, WAITRESP_SHORT);
    assert_ne!(sta & STA_CTIMEOUT, 0);
    assert_eq!(sta & STA_CMDREND, 0);
}

#[test]
fn a_command_wanting_no_response_is_sent_into_an_empty_socket() {
    // CMD0 waits for nothing, so it completes whether or not a card is
    // there: CMDSENT, not a timeout. A driver probing an empty slot learns
    // so from the CMD8 that follows.
    let rig = rig_with(None);
    power_on(&rig.dev);
    let sta = command(&rig.dev, 0, 0, WAITRESP_NONE);
    assert_ne!(sta & STA_CMDSENT, 0);
    assert_eq!(sta & STA_CTIMEOUT, 0);
}

#[test]
fn cutting_the_power_resets_the_card() {
    // What this register is for: a driver that cannot get a card to answer
    // power-cycles it and starts the identification sequence again.
    let rig = rig();
    bring_up(&rig.dev);
    assert_eq!(rig.card.phase(), Phase::Transfer);
    poke(&rig.dev, R_POWER, 0);
    assert_eq!(rig.card.phase(), Phase::Idle);
    assert_eq!(rig.card.rca(), 0);
}

// ---------------------------------------------------------------------------
// The command state machine
// ---------------------------------------------------------------------------

#[test]
fn a_guest_walks_the_whole_identification_sequence_through_the_registers() {
    let rig = rig();
    let rca = bring_up(&rig.dev);
    assert_eq!(rca, 1);
    assert_eq!(rig.card.phase(), Phase::Transfer);
    assert_eq!(rig.card.bus_width(), 4, "ACMD6 went through");
}

#[test]
fn a_long_response_lands_in_all_four_response_registers() {
    let rig = rig();
    power_on(&rig.dev);
    command(&rig.dev, 0, 0, WAITRESP_NONE);
    command(&rig.dev, 55, 0, WAITRESP_SHORT);
    command(&rig.dev, 41, (1 << 30) | 0x00ff_8000, WAITRESP_SHORT_NOCRC);
    command(&rig.dev, 2, 0, WAITRESP_LONG);
    let mut bytes = [0u8; 16];
    for i in 0..4 {
        let word = peek(&rig.dev, R_RESP1R + (i as u64) * 4);
        bytes[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    assert_eq!(
        bytes,
        rig.card.identity().cid,
        "RESP1R is bits 127:96 and RESP4R is 31:0, CRC7 and end bit included"
    );
}

#[test]
fn asking_for_the_wrong_response_length_fails_the_way_the_silicon_does() {
    let rig = rig();
    let rca = bring_up(&rig.dev);
    // 48 bits arrive where 136 were expected: the CPSM waits and gives up.
    let sta = command(&rig.dev, 13, rca << 16, WAITRESP_LONG);
    assert_ne!(sta & STA_CTIMEOUT, 0);
    assert_eq!(sta & STA_CMDREND, 0);

    // And the other way: 136 bits where 48 were expected, so what the CPSM
    // sampled as a CRC is not one.
    command(&rig.dev, 7, 0, WAITRESP_SHORT); // deselect, so CMD9 is legal
    let sta = command(&rig.dev, 9, rca << 16, WAITRESP_SHORT);
    assert_ne!(sta & STA_CCRCFAIL, 0);
    assert_eq!(sta & STA_CMDREND, 0);
}

#[test]
fn a_command_with_no_expected_response_reports_cmdsent_whatever_the_card_said() {
    // WAITRESP = 00b does not wait, so a response the card *did* send is
    // simply not heard. A driver getting this wrong is a driver bug, and this
    // is what it looks like on real hardware.
    let rig = rig();
    let rca = bring_up(&rig.dev);
    let before = peek(&rig.dev, R_RESP1R);
    let sta = command(&rig.dev, 13, rca << 16, WAITRESP_NONE);
    assert_ne!(sta & STA_CMDSENT, 0);
    assert_eq!(sta & STA_CMDREND, 0);
    assert_eq!(
        peek(&rig.dev, R_RESP1R),
        before,
        "the previous command's response is still there, unlatched over"
    );
}

// ---------------------------------------------------------------------------
// The FIFO path
// ---------------------------------------------------------------------------

#[test]
fn a_block_reaches_the_guest_through_a_sixteen_word_fifo() {
    let rig = rig();
    let want = pattern(0x11);
    rig.card.write_media(4 * BLOCK, &want).expect("inside");
    let rca = bring_up(&rig.dev);
    let _ = rca;

    arm_data(&rig.dev, BLOCK as u32, true);
    let sta = command(&rig.dev, 17, 4, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0);

    // The FIFO is a real sixteen words deep, so it is full and half full and
    // not empty before the guest has read anything.
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_RXFIFOF, 0, "sixteen words are waiting");
    assert_ne!(sta & STA_RXFIFOHF, 0);
    assert_eq!(sta & STA_RXFIFOE, 0);
    assert_eq!(
        peek(&rig.dev, R_DCNTR),
        BLOCK as u32 - (FIFO_WORDS as u32) * 4,
        "DCNTR counts what the card has not handed over yet"
    );

    let mut got = alloc::vec::Vec::new();
    for _ in 0..BLOCK / 4 {
        got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
    }
    assert_eq!(got, want);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0);
    assert_ne!(sta & STA_DBCKEND, 0);
    assert_eq!(
        sta & STA_RXOVERR,
        0,
        "the card never ran ahead of the reader"
    );
    assert_eq!(sta & STA_DPSMACT, 0);
    assert_eq!(peek(&rig.dev, R_DCNTR), 0);
}

#[test]
fn a_block_written_through_the_fifo_reads_back_through_it() {
    // The test that proves the model rather than the plumbing: the bytes make
    // the whole round trip through the register block and the card's protocol,
    // and nothing in the middle is peeked at directly.
    let rig = rig();
    bring_up(&rig.dev);
    let want = pattern(0x77);

    arm_data(&rig.dev, BLOCK as u32, false);
    let sta = command(&rig.dev, 24, 7, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0);
    for word in want.chunks(4) {
        assert_ne!(
            peek(&rig.dev, R_STAR) & STA_TXFIFOHE,
            0,
            "there is always room: the card takes each word as it arrives"
        );
        poke(
            &rig.dev,
            R_FIFOR,
            u32::from_le_bytes([word[0], word[1], word[2], word[3]]),
        );
    }
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0);
    assert_eq!(sta & STA_TXUNDERR, 0);

    poke(&rig.dev, R_ICR, ICR_MASK);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 7, WAITRESP_SHORT);
    let mut got = alloc::vec::Vec::new();
    for _ in 0..BLOCK / 4 {
        got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
    }
    assert_eq!(got, want);
}

#[test]
fn a_multiple_block_read_walks_forward_and_cmd12_stops_it() {
    let rig = rig();
    for block in 0..3u64 {
        rig.card
            .write_media(block * BLOCK, &pattern(block as u8))
            .expect("inside");
    }
    bring_up(&rig.dev);
    arm_data(&rig.dev, 3 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    for block in 0..3u8 {
        let mut got = alloc::vec::Vec::new();
        for _ in 0..BLOCK / 4 {
            got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
        }
        assert_eq!(got, pattern(block), "block {block}");
    }
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DATAEND, 0);
    // CMDSTOP is the H7's way of saying "this command ends the data path".
    poke(&rig.dev, R_ARGR, 0);
    poke(
        &rig.dev,
        R_CMDR,
        12 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_STOP | CMD_CPSMEN,
    );
    assert_eq!(rig.card.phase(), Phase::Transfer);
}

#[test]
fn cmdstop_aborts_a_transfer_that_is_still_running() {
    let rig = rig();
    bring_up(&rig.dev);
    arm_data(&rig.dev, 3 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DPSMACT, 0);
    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_ARGR, 0);
    poke(
        &rig.dev,
        R_CMDR,
        12 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_STOP | CMD_CPSMEN,
    );
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DABORT, 0);
    assert_eq!(sta & STA_DPSMACT, 0);
    assert_ne!(sta & STA_RXFIFOE, 0, "and the FIFO went with it");
}

#[test]
fn a_data_path_armed_before_its_command_waits_rather_than_failing() {
    // The older sequence, which plenty of drivers use: set DTEN first, send
    // the read command second. On real silicon the DPSM waits on DAT until the
    // card starts talking, and this model must not mistake that for a timeout.
    let rig = rig();
    let want = pattern(0x81);
    rig.card.write_media(0, &want).expect("inside");
    bring_up(&rig.dev);
    arm_data(&rig.dev, BLOCK as u32, true);
    let sta = peek(&rig.dev, R_STAR);
    assert_eq!(sta & STA_DTIMEOUT, 0, "nothing has gone wrong yet");
    assert_ne!(sta & STA_DPSMACT, 0, "the data path is armed and waiting");
    assert_eq!(peek(&rig.dev, R_DCNTR), BLOCK as u32);

    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    let mut got = alloc::vec::Vec::new();
    for _ in 0..BLOCK / 4 {
        got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
    }
    assert_eq!(got, want);
}

#[test]
fn cpsmen_reads_back_clear_once_the_command_has_run() {
    // RM0433 §55.10.4: CPSMEN is cleared by hardware when the CPSM returns to
    // Idle. Everything else written to CMDR stays.
    let rig = rig();
    power_on(&rig.dev);
    command(&rig.dev, 8, 0x0000_01aa, WAITRESP_SHORT);
    assert_eq!(
        peek(&rig.dev, R_CMDR),
        8 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT),
        "the index and WAITRESP remain, CPSMEN does not"
    );
    // The same holds for a command nobody answered.
    let empty = rig_with(None);
    power_on(&empty.dev);
    command(&empty.dev, 0, 0, WAITRESP_NONE);
    assert_eq!(peek(&empty.dev, R_CMDR) & CMD_CPSMEN, 0);
}

#[test]
fn clearing_cmdtrans_by_read_modify_write_does_not_send_the_command_again() {
    // A driver clears CMDTRANS after a data command by reading CMDR, masking
    // the bit and writing the rest back. Were CPSMEN still set, that write
    // would be a second CMD17 and a second block would start to arrive.
    let rig = rig();
    let want = pattern(0x5a);
    rig.card.write_media(2 * BLOCK, &want).expect("inside");
    bring_up(&rig.dev);

    // CMDTRANS route: the CPSM starts the DPSM, so DTEN stays clear here.
    poke(&rig.dev, R_DTIMER, 0x00ff_ffff);
    poke(&rig.dev, R_DLENR, BLOCK as u32);
    poke(
        &rig.dev,
        R_DCTRL,
        (9 << DCTRL_DBLOCKSIZE_SHIFT) | DCTRL_DTDIR,
    );
    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_ARGR, 2);
    poke(
        &rig.dev,
        R_CMDR,
        17 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_TRANS | CMD_CPSMEN,
    );
    assert_ne!(peek(&rig.dev, R_STAR) & STA_CMDREND, 0);
    let mut got = alloc::vec::Vec::new();
    for _ in 0..BLOCK / 4 {
        got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
    }
    assert_eq!(got, want);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DATAEND, 0);
    assert_eq!(rig.card.phase(), Phase::Transfer, "one block, then back");

    poke(&rig.dev, R_ICR, ICR_MASK);
    let back = peek(&rig.dev, R_CMDR);
    poke(&rig.dev, R_CMDR, back & !CMD_TRANS);

    let sta = peek(&rig.dev, R_STAR);
    assert_eq!(sta & STA_CMDREND, 0, "no command went out");
    assert_eq!(sta & STA_CTIMEOUT, 0);
    assert_eq!(sta & STA_DPSMACT, 0, "and no data path started");
    assert_ne!(sta & STA_RXFIFOE, 0);
    assert_eq!(rig.card.phase(), Phase::Transfer, "the card heard nothing");
}

#[test]
fn a_data_command_with_no_data_length_is_not_sent() {
    // RM0433 §55.10.8 (RM0432 §54.10.8): with DATALENGTH = 0, a CPSMEN write
    // carrying CMDTRANS transfers neither data nor the command, and leaves
    // CPSMEN and DTEN clear.
    let rig = rig();
    bring_up(&rig.dev);
    poke(&rig.dev, R_DLENR, 0);
    poke(
        &rig.dev,
        R_DCTRL,
        (9 << DCTRL_DBLOCKSIZE_SHIFT) | DCTRL_DTDIR,
    );
    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_ARGR, 0);
    poke(
        &rig.dev,
        R_CMDR,
        17 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_TRANS | CMD_CPSMEN,
    );
    let sta = peek(&rig.dev, R_STAR);
    assert_eq!(sta & (STA_CMDREND | STA_CMDSENT | STA_CTIMEOUT), 0);
    assert_eq!(sta & STA_DPSMACT, 0);
    assert_eq!(peek(&rig.dev, R_CMDR) & CMD_CPSMEN, 0);
    assert_eq!(peek(&rig.dev, R_DCTRL) & DCTRL_DTEN, 0);
    assert_eq!(rig.card.phase(), Phase::Transfer, "the card heard nothing");

    // The same command with a length is sent as before.
    poke(&rig.dev, R_DLENR, BLOCK as u32);
    poke(
        &rig.dev,
        R_CMDR,
        17 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_TRANS | CMD_CPSMEN,
    );
    assert_ne!(peek(&rig.dev, R_STAR) & STA_CMDREND, 0);
}

#[test]
fn the_data_path_times_out_when_the_card_stops_talking_mid_transfer() {
    // A card that has started and then stops is a different thing: on the wire
    // that is silence past DTIMER, and the flag exists for it. Reading past the
    // end of a multiple-block transfer is the reachable way to provoke it.
    let rig = rig();
    let blocks = rig.card.identity().blocks() as u32;
    bring_up(&rig.dev);
    arm_data(&rig.dev, 2 * BLOCK as u32, true);
    command(&rig.dev, 18, blocks - 1, WAITRESP_SHORT);
    for _ in 0..BLOCK / 4 {
        let _ = peek(&rig.dev, R_FIFOR);
    }
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DTIMEOUT, 0, "the last block was the last block");
    assert_eq!(sta & STA_DATAEND, 0);
}

#[test]
fn a_short_transfer_lands_wholly_inside_the_fifo() {
    // ACMD51's eight bytes and CMD6's sixty-four both fit, so on the unpaced
    // path the block is across — DBCKEND — before the guest reads a word; a
    // driver that waits for it and then drains, the way ST's own SCR read
    // does, gets both words. DATAEND waits for the FIFO to empty (RM0432
    // Table 400), so a driver that reads until DATAEND gets them too.
    let rig = rig();
    let rca = bring_up(&rig.dev);
    arm_data(&rig.dev, 8, true);
    command(&rig.dev, 55, rca << 16, WAITRESP_SHORT);
    command(&rig.dev, 51, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DBCKEND, 0);
    assert_eq!(sta & STA_DATAEND, 0, "two words still in the FIFO");
    let lo = peek(&rig.dev, R_FIFOR).to_le_bytes();
    assert_eq!(
        peek(&rig.dev, R_STAR) & STA_DATAEND,
        0,
        "one word still in it"
    );
    let hi = peek(&rig.dev, R_FIFOR).to_le_bytes();
    assert_ne!(
        peek(&rig.dev, R_STAR) & STA_DATAEND,
        0,
        "and now it is empty"
    );
    let mut scr = [0u8; 8];
    scr[..4].copy_from_slice(&lo);
    scr[4..].copy_from_slice(&hi);
    assert_eq!(scr, rig.card.identity().scr);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_RXFIFOE, 0);
}

// ---------------------------------------------------------------------------
// The internal DMA
// ---------------------------------------------------------------------------

#[test]
fn the_internal_dma_puts_a_block_in_guest_memory_by_itself() {
    let rig = rig();
    let want = pattern(0x5a);
    rig.card.write_media(2 * BLOCK, &want).expect("inside");
    bring_up(&rig.dev);

    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x400) as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    let sta = command(&rig.dev, 17, 2, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0);

    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0);
    assert_eq!(sta & STA_IDMATE, 0);
    assert_eq!(peek(&rig.dev, R_DCNTR), 0);
    assert_ne!(sta & STA_RXFIFOE, 0, "the FIFO is not on this path");
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x400, want.len()), want);
}

#[test]
fn the_internal_dma_writes_a_block_out_of_guest_memory_and_reads_it_back() {
    let rig = rig();
    let want = pattern(0xc3);
    ram_write(&rig.space, RAM_BASE + 0x800, &want);
    bring_up(&rig.dev);

    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x800) as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, false);
    let sta = command(&rig.dev, 24, 11, WAITRESP_SHORT);
    assert_ne!(sta & STA_CMDREND, 0);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DATAEND, 0);

    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0xc00) as u32);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 11, WAITRESP_SHORT);
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0xc00, want.len()), want);
}

#[test]
fn the_internal_dma_moves_several_blocks_at_once() {
    let rig = rig();
    for block in 0..4u64 {
        rig.card
            .write_media(block * BLOCK, &pattern(0x20 + block as u8))
            .expect("inside");
    }
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, 4 * BLOCK as u32, true);
    command(&rig.dev, 23, 4, WAITRESP_SHORT);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DATAEND, 0);
    let got = ram_read(&rig.space, RAM_BASE, 4 * BLOCK as usize);
    for block in 0..4usize {
        assert_eq!(
            got[block * 512..(block + 1) * 512],
            pattern(0x20 + block as u8)[..],
            "block {block}"
        );
    }
    assert_eq!(
        rig.card.phase(),
        Phase::Transfer,
        "the CMD23 count ended the transfer without a CMD12"
    );
}

#[test]
fn double_buffer_mode_alternates_and_reports_each_buffer() {
    let rig = rig();
    for block in 0..2u64 {
        rig.card
            .write_media(block * BLOCK, &pattern(0x40 + block as u8))
            .expect("inside");
    }
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMABASE1R, (RAM_BASE + 0x1000) as u32);
    // IDMABNDT counts units of eight double words, so 512 bytes is sixteen.
    poke(&rig.dev, R_IDMABSIZER, 16 << IDMABSIZE_SHIFT);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN | IDMA_BMODE);
    arm_data(&rig.dev, 2 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_IDMABTC, 0, "a buffer completed");
    assert_ne!(sta & STA_DATAEND, 0);
    assert_eq!(ram_read(&rig.space, RAM_BASE, 512), pattern(0x40));
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x1000, 512), pattern(0x41));
}

#[test]
fn the_internal_dma_with_no_address_space_reports_a_transfer_error() {
    // A machine file that enables IDMAEN on a controller with no `space =`
    // has made a mistake, and the part already has a flag that says so.
    let slot = Arc::new(Slot::new());
    slot.insert(card_of(8 * 1024 * 1024, true)).expect("empty");
    let dev = Sdmmc::with_slot(slot, "sd0".to_string());
    bring_up(&dev);
    poke(&dev, R_IDMABASE0R, 0x2000_0000);
    poke(&dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&dev, BLOCK as u32, true);
    // Arming is enough: there is nowhere for the bytes to go, and the data
    // path gives up before it has asked the card for any.
    assert_ne!(peek(&dev, R_STAR) & STA_IDMATE, 0);
    assert_eq!(peek(&dev, R_STAR) & STA_DPSMACT, 0);
}

#[test]
fn the_internal_dma_reports_an_address_space_that_refuses() {
    let rig = rig();
    bring_up(&rig.dev);
    // Above the RAM, where the space's unassigned policy is to fault.
    poke(&rig.dev, R_IDMABASE0R, 0x4000_0000);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_IDMATE, 0);
    assert_eq!(sta & STA_DATAEND, 0);
}

// ---------------------------------------------------------------------------
// The interrupt
// ---------------------------------------------------------------------------

#[derive(Debug, Default)]
struct Counter {
    level: AtomicU32,
    edges: AtomicU32,
}

impl WireSink for Counter {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.as_bool()), AtomicOrdering::SeqCst);
        self.edges.fetch_add(1, AtomicOrdering::SeqCst);
    }
}

#[test]
fn the_irq_follows_sta_and_mask_and_a_write_to_icr_drops_it() {
    let rig = rig();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Counter::default());
    let pin: Arc<dyn WireSink> = Arc::clone(&sink) as Arc<dyn WireSink>;
    let wire = Arc::new(Wire::builder().source(id).sink(pin, 0).build());
    rig.dev
        .connect(pin::IRQ, WireSource::new(Arc::clone(&wire), id))
        .expect("the only pin this device has");

    bring_up(&rig.dev);
    poke(&rig.dev, R_ICR, ICR_MASK);
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        0,
        "nothing enabled"
    );

    // Enable DATAEND only, then read a block by DMA. The transfer completes
    // inside the write that starts it, so the line is already high when the
    // guest's store retires — which is the whole point of an interrupt-driven
    // driver working under a zero-time model.
    poke(&rig.dev, R_MASKR, STA_DATAEND);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        1,
        "DATAEND is asserted"
    );

    poke(&rig.dev, R_ICR, STA_DATAEND);
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        0,
        "and acknowledged"
    );

    // A FIFO *level* is an interrupt source too, and it is the one an
    // interrupt-driven FIFO read uses. It is not clearable — a level is not an
    // event — so the only way down is to drain the FIFO.
    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_IDMACTRLR, 0);
    poke(&rig.dev, R_MASKR, STA_RXFIFOHF);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        1,
        "the FIFO filled and RXFIFOHFIE is enabled"
    );
    poke(&rig.dev, R_ICR, ICR_MASK);
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        1,
        "and ICR cannot clear a level"
    );
    for _ in 0..BLOCK / 4 {
        let _ = peek(&rig.dev, R_FIFOR);
    }
    assert_eq!(
        sink.level.load(AtomicOrdering::SeqCst),
        0,
        "draining it is what drops the line"
    );

    // A flag that is set but not enabled does not drive the line.
    poke(&rig.dev, R_MASKR, 0);
    poke(&rig.dev, R_ICR, ICR_MASK);
    command(
        &rig.dev,
        13,
        u32::from(rig.card.rca()) << 16,
        WAITRESP_SHORT,
    );
    assert_ne!(peek(&rig.dev, R_STAR) & STA_CMDREND, 0);
    assert_eq!(sink.level.load(AtomicOrdering::SeqCst), 0);
}

#[test]
fn connecting_a_pin_this_device_does_not_have_is_an_error() {
    let rig = rig();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Arc::new(Wire::builder().source(id).build());
    assert!(rig.dev.connect("dat0", WireSource::new(wire, id)).is_err());
}

// ---------------------------------------------------------------------------
// The debug contract
// ---------------------------------------------------------------------------

#[test]
fn a_debug_read_pops_nothing_and_clears_nothing() {
    // The trap this device is most exposed to: a monitor showing the register
    // block would otherwise eat the guest's data one word at a time.
    let rig = rig();
    let want = pattern(0x99);
    rig.card.write_media(0, &want).expect("inside");
    bring_up(&rig.dev);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);

    let sta = peek_debug(&rig.dev, R_STAR);
    let dcnt = peek_debug(&rig.dev, R_DCNTR);
    let head = peek_debug(&rig.dev, R_FIFOR);
    for _ in 0..8 {
        assert_eq!(
            peek_debug(&rig.dev, R_FIFOR),
            head,
            "the same word, forever"
        );
    }
    assert_eq!(peek_debug(&rig.dev, R_STAR), sta, "and no flag moved");
    assert_eq!(peek_debug(&rig.dev, R_DCNTR), dcnt);

    // The guest's own read is unaffected: it still gets the whole block, first
    // word first.
    let mut got = alloc::vec::Vec::new();
    for _ in 0..BLOCK / 4 {
        got.extend_from_slice(&peek(&rig.dev, R_FIFOR).to_le_bytes());
    }
    assert_eq!(got, want);
}

#[test]
fn a_debug_write_is_refused_rather_than_obeyed() {
    // There is no harmless version: a write here sends a command, moves a
    // block or clears a status bit.
    let rig = rig();
    assert!(
        ops(&rig.dev)
            .write(R_CMDR, &0u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert!(
        ops(&rig.dev)
            .write(R_POWER, &POWER_ON.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

fn snapshot(dev: &Sdmmc) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape
        .add_device("sdmmc", CLASS.name)
        .expect("a fresh shape");
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("sdmmc", CLASS.name, CLASS.version)
            .expect("one chunk");
        dev.save(&mut chunk).expect("the controller saves");
    }
    w.to_vec().expect("a snapshot")
}

fn restore(dev: &Sdmmc, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("a snapshot");
    let chunk = reader
        .load("sdmmc", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    dev.load(&mut chunk.reader()).expect("the controller loads");
}

#[test]
fn a_snapshot_carries_a_transfer_in_flight_and_the_words_in_the_fifo() {
    let rig = rig();
    let want = pattern(0x3c);
    rig.card.write_media(0, &want).expect("inside");
    bring_up(&rig.dev);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    // Drain a few words, so the FIFO is neither full nor empty and the DPSM is
    // part way through its block.
    for _ in 0..5 {
        let _ = peek(&rig.dev, R_FIFOR);
    }

    let bytes = snapshot(&rig.dev);
    let other = super::tests::rig();
    restore(&other.dev, &bytes);
    assert_eq!(snapshot(&other.dev), bytes, "identical state");
    assert_eq!(peek(&other.dev, R_DCNTR), peek(&rig.dev, R_DCNTR));
    assert_eq!(
        peek(&other.dev, R_STAR) & STA_LATCHED,
        peek(&rig.dev, R_STAR) & STA_LATCHED
    );
    // The restored controller hands back the same next word, which is the one
    // the saved one had not popped yet.
    assert_eq!(peek(&other.dev, R_FIFOR), peek(&rig.dev, R_FIFOR));
}

#[test]
fn a_snapshot_with_an_impossible_fifo_is_refused() {
    let rig = rig();
    let mut bytes = snapshot(&rig.dev);
    // The FIFO length is the first `u64` after the seventeen register words,
    // ahead of the transfer flag and v2's tick and data phase.
    let at = bytes.len() - V2_TAIL - 8 - 1;
    bytes[at] = 0xff;
    let reader = StateReader::new(&bytes).expect("a snapshot");
    let chunk = reader
        .load("sdmmc", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    assert!(rig.dev.load(&mut chunk.reader()).is_err());
}

#[test]
fn a_reset_clears_the_register_block_and_leaves_the_card_alone() {
    // `Machine::reset` reaches every device once, so the controller must not
    // reach across and reset the card a second time.
    let rig = rig();
    bring_up(&rig.dev);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    rig.dev.reset(ResetKind::Cold);
    assert_eq!(peek(&rig.dev, R_POWER), 0);
    assert_eq!(peek(&rig.dev, R_STAR) & STA_LATCHED, 0);
    assert_eq!(peek(&rig.dev, R_DCNTR), 0);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_RXFIFOE, 0);
    assert_eq!(
        rig.card.phase(),
        Phase::SendingData,
        "the card is its own device and resets itself"
    );
}

// ---------------------------------------------------------------------------
// The clock gate (`RCC_AHB3ENR.SDMMC1EN`, `RCC_AHB3RSTR.SDMMC1RST`)
// ---------------------------------------------------------------------------

/// Wire one of the two gate inputs up, and hand back the pin and its source.
///
/// Drawing the `enable` wire is itself the assertion that RCC owns this clock,
/// so a controller comes back gated **off** from this call.
fn gate_pin(dev: &Sdmmc, port: &str) -> (SinkPin, WireId) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(dev, port, &[id]).expect("a gate pin this controller has");
    (pin, id)
}

/// Wire `irq` to a fresh counting sink.
fn watch_irq(dev: &Sdmmc) -> Arc<Counter> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Counter::default());
    let pin: Arc<dyn WireSink> = Arc::clone(&sink) as Arc<dyn WireSink>;
    let wire = Arc::new(Wire::builder().source(id).sink(pin, 0).build());
    dev.connect(pin::IRQ, WireSource::new(wire, id))
        .expect("the only pin this device drives");
    sink
}

#[test]
fn a_gated_controller_reads_as_zero_and_drops_every_write() {
    // GitHub issue #14: with `RCC_AHB3ENR.SDMMC1EN` clear the block is not
    // readable — zero comes back — and a write to it is not effective.
    let rig = rig();
    bring_up(&rig.dev);
    poke(&rig.dev, R_ICR, ICR_MASK);
    poke(&rig.dev, R_MASKR, STA_DATAEND);
    poke(&rig.dev, R_DTIMER, 0x00ff_ffff);
    let power = peek(&rig.dev, R_POWER);
    let clkcr = peek(&rig.dev, R_CLKCR);
    assert_ne!(power, 0);

    let (enable, id) = gate_pin(&rig.dev, gate::ENABLE_PIN);
    assert_eq!(peek(&rig.dev, R_POWER), 0, "the whole block reads as zero");
    assert_eq!(peek(&rig.dev, R_CLKCR), 0);
    assert_eq!(peek(&rig.dev, R_STAR), 0);
    assert_eq!(peek(&rig.dev, R_MASKR), 0);
    assert_eq!(peek(&rig.dev, R_DTIMER), 0);
    assert_eq!(
        peek_debug(&rig.dev, R_STAR),
        0,
        "and so does a debug read, because that is what the bus returns"
    );

    // Not effective, and not a bus fault: an STM32's bridge answers.
    poke(&rig.dev, R_CLKCR, 0x3ff);
    poke(&rig.dev, R_POWER, 0);
    poke(&rig.dev, R_MASKR, 0);

    enable.sink.set_level(id, 0, Level::High);
    // Removing a clock is not a reset — `SDMMC1RST` is what resets — so every
    // register is exactly where the guest left it.
    assert_eq!(peek(&rig.dev, R_POWER), power);
    assert_eq!(peek(&rig.dev, R_CLKCR), clkcr);
    assert_eq!(peek(&rig.dev, R_MASKR), STA_DATAEND);
    assert_eq!(peek(&rig.dev, R_DTIMER), 0x00ff_ffff);
}

#[test]
fn an_unwired_enable_leaves_the_controller_clocked() {
    // Every machine file written before the gate draws no `enable`, and none of
    // them may go deaf because this landed.
    let rig = rig();
    let want = pattern(0x2c);
    rig.card.write_media(0, &want).expect("inside");
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_eq!(ram_read(&rig.space, RAM_BASE, want.len()), want);
}

#[test]
fn a_gated_controller_issues_no_command() {
    // The half a register model alone would get wrong: there is no `SDMMC_CK`,
    // so the CPSM does not run and the card is never addressed.
    let rig = rig();
    bring_up(&rig.dev);
    poke(&rig.dev, R_ICR, ICR_MASK);
    let phase = rig.card.phase();
    let arg = peek(&rig.dev, R_ARGR);

    let (enable, id) = gate_pin(&rig.dev, gate::ENABLE_PIN);
    poke(&rig.dev, R_ARGR, 0xdead_beef);
    poke(
        &rig.dev,
        R_CMDR,
        13 | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_CPSMEN,
    );

    enable.sink.set_level(id, 0, Level::High);
    assert_eq!(
        peek(&rig.dev, R_ARGR),
        arg,
        "the argument write was dropped too"
    );
    assert_eq!(
        peek(&rig.dev, R_STAR) & STA_LATCHED,
        0,
        "no CMDSENT, no CMDREND and no CTIMEOUT: nothing was sent to time out"
    );
    assert_eq!(rig.card.phase(), phase, "and the card was never spoken to");
}

#[test]
fn a_gated_controller_moves_no_fifo_word_and_masters_no_idma_burst() {
    let rig = rig();
    let irq = watch_irq(&rig.dev);
    rig.card.write_media(0, &pattern(0x39)).expect("inside");
    bring_up(&rig.dev);
    poke(&rig.dev, R_MASKR, STA_CMDREND);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_eq!(irq.level.load(AtomicOrdering::SeqCst), 1);
    let dcntr = peek(&rig.dev, R_DCNTR);
    let first = peek_debug(&rig.dev, R_FIFOR);

    let (enable, id) = gate_pin(&rig.dev, gate::ENABLE_PIN);
    for _ in 0..8 {
        assert_eq!(peek(&rig.dev, R_FIFOR), 0, "a gated FIFO hands out nothing");
    }
    assert_eq!(
        irq.level.load(AtomicOrdering::SeqCst),
        0,
        "and an unclocked controller raises no interrupt"
    );
    // The internal DMA is armed entirely through this register block, so a
    // write that is not effective is a burst that never starts.
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);

    enable.sink.set_level(id, 0, Level::High);
    assert_eq!(
        peek(&rig.dev, R_DCNTR),
        dcntr,
        "not one word left the FIFO while the clock was off"
    );
    assert_eq!(peek_debug(&rig.dev, R_FIFOR), first);
    assert_eq!(
        peek(&rig.dev, R_IDMACTRLR),
        0,
        "and the IDMA was never armed"
    );
    assert_eq!(
        ram_read(&rig.space, RAM_BASE, 16),
        alloc::vec![0u8; 16],
        "so guest memory was never touched"
    );
    assert_eq!(irq.level.load(AtomicOrdering::SeqCst), 1, "it resumes");
}

#[test]
fn the_reset_pin_puts_the_register_block_back_and_leaves_the_card_alone() {
    // `RCC_AHB3RSTR.SDMMC1RST`, as a level: the block is deaf while it stands
    // and comes back at its reset values when it is let go.
    let rig = rig();
    bring_up(&rig.dev);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_ne!(peek(&rig.dev, R_POWER), 0);

    let (reset, id) = gate_pin(&rig.dev, gate::RESET_PIN);
    // An `enable` nobody drew stays clocked, so `reset` alone is what shuts the
    // block here.
    reset.sink.set_level(id, 0, Level::High);
    assert_eq!(
        peek(&rig.dev, R_POWER),
        0,
        "held in reset, the block is deaf"
    );
    poke(&rig.dev, R_POWER, POWER_ON);

    reset.sink.set_level(id, 0, Level::Low);
    assert_eq!(
        peek(&rig.dev, R_POWER),
        0,
        "and what it kept is the reset value"
    );
    assert_eq!(peek(&rig.dev, R_STAR) & STA_LATCHED, 0);
    assert_eq!(peek(&rig.dev, R_DCNTR), 0, "the FIFO and the DPSM went too");
    assert_ne!(peek(&rig.dev, R_STAR) & STA_RXFIFOE, 0);
    assert_eq!(
        rig.card.phase(),
        Phase::SendingData,
        "the card is its own device and its reset line is not this one"
    );

    // The address space the IDMA masters is the machine's wiring, not chip
    // state, so a peripheral reset does not take it away.
    let want = pattern(0x84);
    rig.card.write_media(0, &want).expect("inside");
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 0, WAITRESP_SHORT);
    assert_eq!(ram_read(&rig.space, RAM_BASE, want.len()), want);
}

#[test]
fn a_reset_level_that_did_not_move_is_not_an_edge() {
    let rig = rig();
    let (reset, id) = gate_pin(&rig.dev, gate::RESET_PIN);
    reset.sink.set_level(id, 0, Level::High);
    reset.sink.set_level(id, 0, Level::Low);
    bring_up(&rig.dev);
    let power = peek(&rig.dev, R_POWER);
    reset.sink.set_level(id, 0, Level::Low);
    assert_eq!(
        peek(&rig.dev, R_POWER),
        power,
        "a low that was already low resets nothing"
    );
}

/// The cycle `virtio.mmio` was found to have, in the shape this file had it.
///
/// A cycle is invisible to `Drop` — nothing runs, which is the defect — but it
/// is exactly visible as a `Weak` that still upgrades after the last strong
/// handle is gone. Both halves have to be present for the loop to close, so
/// this fixture adds the one `rig` leaves out: the controller's register block
/// mapped into the very space its IDMA masters, which is what
/// `tests/stm32_sdmmc.rs`'s machine file does with `map mem 0x52007000`.
#[test]
fn the_controller_does_not_keep_the_space_it_masters_alive() {
    const REGS_BASE: u64 = 0x5200_7000;
    let rig = rig();
    rig.space
        .topology()
        .map(rig.dev.region("").expect("a register block"), REGS_BASE)
        .expect("the window fits");

    let Rig { dev, card, space } = rig;
    let watch = Arc::downgrade(&space);
    drop(space);
    assert!(
        watch.upgrade().is_none(),
        "the address space outlived its last owner: the controller holds it strongly"
    );

    // And the controller is still a controller. A space that has gone is the
    // same situation as one a machine file never bound, and the part already
    // has a flag for it: `STA.IDMATE`, rather than a panic or a silent
    // transfer into nothing.
    card.write_media(2 * BLOCK, &pattern(0x5a)).expect("inside");
    bring_up(&dev);
    poke(&dev, R_IDMABASE0R, (RAM_BASE + 0x400) as u32);
    poke(&dev, R_IDMACTRLR, IDMA_EN);
    // The command first and `DTEN` second, which is the older of the two
    // orders the part accepts — and the one that matters here, because
    // `CMDR`'s `ICR` write would otherwise clear the very flag being asserted.
    command(&dev, 17, 2, WAITRESP_SHORT);
    arm_data(&dev, BLOCK as u32, true);
    assert_ne!(
        peek(&dev, R_STAR) & STA_IDMATE,
        0,
        "an IDMA with no space must raise IDMATE rather than pretend it moved data"
    );
}

// ---------------------------------------------------------------------------
// `variant = "u5"`: the linked-list IDMA (RM0456 §31.5.6)
// ---------------------------------------------------------------------------

/// A U5 controller, a card in its socket, and an address space with RAM in it.
fn rig_u5() -> Rig {
    let card = card_of(8 * 1024 * 1024, true);
    let slot = Arc::new(Slot::new());
    slot.insert(Arc::clone(&card)).expect("an empty socket");
    let dev = Sdmmc::with_variant(slot, "sd0".to_string(), Variant::U5);
    let space = Arc::new(AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT));
    let ram = Arc::new(crate::core::space::RamStore::new(RAM_BYTES));
    space
        .topology()
        .map(Arc::new(Region::ram("ram", ram)), RAM_BASE)
        .expect("ram maps");
    dev.attach_bus(&space, RequesterId::ANONYMOUS);
    Rig { dev, card, space }
}

fn ram_word(space: &AddressSpace, addr: u64, value: u32) {
    ram_write(space, addr, &value.to_le_bytes());
}

#[test]
fn the_u5_register_map_has_the_linked_list_registers_and_no_second_base() {
    let rig = rig_u5();
    assert_eq!(rig.dev.variant(), Variant::U5);
    poke(&rig.dev, R_IDMABSIZER, 0xffff_ffff);
    assert_eq!(
        peek(&rig.dev, R_IDMABSIZER),
        0xfff << 5,
        "IDMABNDT is 12 bits"
    );
    poke(&rig.dev, R_IDMALAR, 0xffff_ffff);
    assert_eq!(peek(&rig.dev, R_IDMALAR), 0xe000_fffc);
    poke(&rig.dev, R_IDMABAR, 0x2000_0103);
    assert_eq!(peek(&rig.dev, R_IDMABAR), 0x2000_0100);
    poke(&rig.dev, R_IDMABASE1R, 0x2000_0000);
    assert_eq!(peek(&rig.dev, R_IDMABASE1R), 0, "0x5C is reserved on a U5");
    // And an H7 has neither linked-list register.
    let h7 = super::tests::rig();
    poke(&h7.dev, R_IDMALAR, 0xffff_ffff);
    assert_eq!(peek(&h7.dev, R_IDMALAR), 0);
}

#[test]
fn single_buffer_mode_on_a_u5_is_one_run_at_idmabaser() {
    let rig = rig_u5();
    let want = pattern(0x11);
    rig.card.write_media(5 * BLOCK, &want).expect("inside");
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x200) as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 5, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0);
    assert_eq!(sta & (STA_IDMATE | STA_IDMABTC), 0);
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x200, BLOCK as usize), want);
}

#[test]
fn a_linked_list_scatters_a_read_across_its_buffers() {
    let rig = rig_u5();
    for block in 0..3u64 {
        rig.card
            .write_media(block * BLOCK, &pattern(0x60 + block as u8))
            .expect("inside");
    }
    bring_up(&rig.dev);
    // The list lives at RAM_BASE + 0x100. Item 1 is a full one (its
    // predecessor's ULS is set) giving a 1 KiB buffer at +0x4000; item 2 a
    // compacted one, keeping that size, at +0x8000 and the last (ULA = 0).
    let list = RAM_BASE + 0x100;
    let ula_uls_abr = IDMALAR_ULA | IDMALAR_ULS | IDMALAR_ABR;
    ram_word(&rig.space, list, IDMALAR_ULA | IDMALAR_ABR | 0x20);
    ram_word(&rig.space, list + 4, (RAM_BASE + 0x4000) as u32);
    ram_word(&rig.space, list + 8, 32 << IDMABSIZE_SHIFT);
    ram_word(&rig.space, list + 0x20, IDMALAR_ABR);
    ram_word(&rig.space, list + 0x24, (RAM_BASE + 0x8000) as u32);

    // The first item is the registers: 512 bytes at +0x1000.
    poke(&rig.dev, R_IDMABAR, list as u32);
    poke(&rig.dev, R_IDMALAR, ula_uls_abr);
    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x1000) as u32);
    poke(&rig.dev, R_IDMABSIZER, 16 << IDMABSIZE_SHIFT);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN | IDMA_BMODE);
    // Three blocks: one fills the first buffer, two the second (1 KiB); the
    // third buffer is never reached.
    arm_data(&rig.dev, 3 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0);
    assert_eq!(sta & STA_IDMATE, 0);
    assert_ne!(sta & STA_IDMABTC, 0, "a buffer with ULA set completed");
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x1000, 512), pattern(0x60));
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x4000, 512), pattern(0x61));
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x4200, 512), pattern(0x62));
    assert_eq!(peek(&rig.dev, R_IDMALAR), IDMALAR_ULA | IDMALAR_ABR | 0x20);
    assert_eq!(
        peek(&rig.dev, R_IDMABSIZER),
        32 << IDMABSIZE_SHIFT,
        "ULS loaded it"
    );

    // Again with a fourth block: the compacted item is loaded, keeps the
    // 1 KiB size, and is the last.
    command(&rig.dev, 12, 0, WAITRESP_SHORT);
    poke(&rig.dev, R_ICR, ICR_MASK);
    for block in 0..4u64 {
        rig.card
            .write_media(block * BLOCK, &pattern(0x70 + block as u8))
            .expect("inside");
    }
    poke(&rig.dev, R_IDMALAR, ula_uls_abr);
    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x1000) as u32);
    poke(&rig.dev, R_IDMABSIZER, 16 << IDMABSIZE_SHIFT);
    arm_data(&rig.dev, 4 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    assert_ne!(peek(&rig.dev, R_STAR) & STA_DATAEND, 0);
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x8000, 512), pattern(0x73));
    assert_eq!(peek(&rig.dev, R_IDMALAR), IDMALAR_ABR);
    assert_eq!(peek(&rig.dev, R_IDMABASE0R), (RAM_BASE + 0x8000) as u32);
}

#[test]
fn a_list_that_runs_out_or_an_item_not_ready_is_a_transfer_error() {
    let rig = rig_u5();
    bring_up(&rig.dev);
    // ULA = 0 on a 512-byte buffer and two blocks to move.
    poke(&rig.dev, R_IDMALAR, 0);
    poke(&rig.dev, R_IDMABASE0R, RAM_BASE as u32);
    poke(&rig.dev, R_IDMABSIZER, 16 << IDMABSIZE_SHIFT);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN | IDMA_BMODE);
    arm_data(&rig.dev, 2 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_IDMATE, 0, "the list ended with data left");
    assert_eq!(sta & STA_DPSMACT, 0, "and the transfer stopped");
    command(&rig.dev, 12, 0, WAITRESP_SHORT);

    // A loaded item whose ABR is clear.
    poke(&rig.dev, R_ICR, ICR_MASK);
    let list = RAM_BASE + 0x100;
    ram_word(&rig.space, list, IDMALAR_ULA);
    ram_word(&rig.space, list + 4, (RAM_BASE + 0x2000) as u32);
    poke(&rig.dev, R_IDMABAR, list as u32);
    poke(&rig.dev, R_IDMALAR, IDMALAR_ULA | IDMALAR_ABR);
    arm_data(&rig.dev, 2 * BLOCK as u32, true);
    command(&rig.dev, 18, 0, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_IDMABTC, 0, "the first buffer completed");
    assert_ne!(sta & STA_IDMATE, 0, "the second was not acknowledged");
    assert_eq!(sta & STA_DPSMACT, 0);
}

#[test]
fn a_u5_snapshot_carries_the_linked_list_registers() {
    let rig = rig_u5();
    poke(&rig.dev, R_IDMALAR, IDMALAR_ULA | 0x40);
    poke(&rig.dev, R_IDMABAR, 0x2000_0400);
    poke(&rig.dev, R_IDMABSIZER, 0x800 << IDMABSIZE_SHIFT);
    let bytes = snapshot(&rig.dev);
    let other = rig_u5();
    restore(&other.dev, &bytes);
    assert_eq!(snapshot(&other.dev), bytes, "an identical state hash");
    assert_eq!(peek(&other.dev, R_IDMALAR), IDMALAR_ULA | 0x40);
    assert_eq!(peek(&other.dev, R_IDMABAR), 0x2000_0400);
    assert_eq!(peek(&other.dev, R_IDMABSIZER), 0x800 << IDMABSIZE_SHIFT);
}

#[test]
fn the_variant_is_a_property() {
    let props = Props::new().with("variant", crate::core::props::Value::from("u5"));
    assert_eq!(
        Sdmmc::new(&props).expect("a U5 SDMMC").variant(),
        Variant::U5
    );
    let props = Props::new().with("variant", crate::core::props::Value::from("f4"));
    assert!(Sdmmc::new(&props).is_err());
    assert_eq!(
        Sdmmc::new(&Props::new()).expect("an H7").variant(),
        Variant::H7
    );
    // Only the U5's sits behind a TZSC.
    assert!(rig_u5().dev.export(TZSC_MASTER).is_some());
    assert!(rig().dev.export(TZSC_MASTER).is_none());
}

// ---------------------------------------------------------------------------
// #177: a polled card-to-host transfer, paced by SDMMC_CK
// ---------------------------------------------------------------------------

/// The bytes v2 appends: the tick, the paced flag, the phase kind, its
/// deadline and its word.
const V2_TAIL: usize = 8 + 1 + 1 + 8 + 4;

/// A clocked controller of `variant`, a card, and RAM for its IDMA.
fn clocked_rig_of(variant: Variant) -> Rig {
    let slot = Arc::new(Slot::new());
    let card = card_of(8 * 1024 * 1024, true);
    slot.insert(Arc::clone(&card)).expect("an empty socket");
    let dev = Sdmmc::with_variant_clocked(slot, "sd0".to_string(), variant, true);
    let space = Arc::new(AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT));
    let ram = Arc::new(crate::core::space::RamStore::new(RAM_BYTES));
    space
        .topology()
        .map(Arc::new(Region::ram("ram", ram)), RAM_BASE)
        .expect("ram maps");
    dev.attach_bus(&space, RequesterId::ANONYMOUS);
    Rig { dev, card, space }
}

fn clocked_rig() -> Rig {
    clocked_rig_of(Variant::H7)
}

/// Let `ticks` of the kernel clock pass, as the scheduler would.
fn wait(dev: &Sdmmc, ticks: u64) {
    let now = Device::current_tick(dev);
    Device::advance_to(dev, now + ticks);
}

/// `ACMD51` as ST's L4+ HAL sends it: an eight-byte block, card to host, no
/// IDMA, `CMDTRANS`, at the 400 kHz identification clock on one line.
fn send_scr(dev: &Sdmmc, rca: u32) -> u32 {
    poke(dev, R_CLKCR, 250);
    poke(dev, R_IDMACTRLR, 0);
    poke(dev, R_DTIMER, 0x00ff_ffff);
    poke(dev, R_DLENR, 8);
    poke(dev, R_DCTRL, (3 << DCTRL_DBLOCKSIZE_SHIFT) | DCTRL_DTDIR);
    command(dev, 55, rca << 16, WAITRESP_SHORT);
    poke(dev, R_ICR, ICR_MASK);
    poke(
        dev,
        R_CMDR,
        51 | CMD_TRANS | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_CPSMEN,
    );
    peek(dev, R_STAR)
}

#[test]
fn the_l4plus_hal_scr_loop_reads_the_scr_before_dataend() {
    // ST's L4+ HAL, SD_FindSCR: until an error, DBCKEND or DATAEND, read two
    // words the first time RXFIFOE is clear. On a block that latched DATAEND
    // inside the command write, it read nothing and saw an all-zero SCR.
    for variant in [Variant::H7, Variant::U5] {
        let rig = clocked_rig_of(variant);
        let dev = &rig.dev;
        let rca = bring_up(dev);
        let sta = send_scr(dev, rca);
        assert_ne!(sta & STA_CMDREND, 0);
        assert_eq!(
            sta & (STA_DATAEND | STA_DBCKEND),
            0,
            "{variant:?}: nothing has crossed DAT inside the command write"
        );
        assert_ne!(sta & STA_RXFIFOE, 0);
        assert_ne!(sta & STA_DPSMACT, 0);
        assert_eq!(peek(dev, R_DCNTR), 8);

        let mut scr = [0u32; 2];
        let mut index = 0;
        let mut polls = 0;
        while peek(dev, R_STAR)
            & (STA_RXOVERR | STA_DCRCFAIL | STA_DTIMEOUT | STA_DBCKEND | STA_DATAEND)
            == 0
        {
            if peek(dev, R_STAR) & STA_RXFIFOE == 0 && index == 0 {
                scr[0] = peek(dev, R_FIFOR);
                scr[1] = peek(dev, R_FIFOR);
                index += 1;
            }
            wait(dev, 20);
            polls += 1;
            assert!(polls < 100_000, "{variant:?}: DATAEND never came");
        }
        let mut got = Vec::new();
        got.extend_from_slice(&scr[0].to_le_bytes());
        got.extend_from_slice(&scr[1].to_le_bytes());
        assert_eq!(got, rig.card.identity().scr, "{variant:?}");
        let sta = peek(dev, R_STAR);
        assert_ne!(sta & STA_DATAEND, 0);
        assert_eq!(sta & (STA_DPSMACT | STA_DTIMEOUT | STA_RXOVERR), 0);
    }
}

#[test]
fn dataend_waits_for_the_crc_and_an_empty_fifo() {
    // At CLKDIV = 250 a bit is 500 ticks: a start bit and 32 data bits put
    // the first word 33 bits after the command, the second 32 after that,
    // and the CRC16 and end bit are across 17 bits later. RM0432 Table 400:
    // DATAEND then waits until "all data has been read".
    let rig = clocked_rig();
    let dev = &rig.dev;
    let rca = bring_up(dev);
    send_scr(dev, rca);
    let bit = 500;
    wait(dev, 33 * bit - 1);
    assert_ne!(peek(dev, R_STAR) & STA_RXFIFOE, 0, "a tick early");
    wait(dev, 1);
    assert_eq!(peek(dev, R_STAR) & STA_RXFIFOE, 0, "the first word");
    assert_eq!(peek(dev, R_DCNTR), 4, "DCNTR follows the data");
    wait(dev, 32 * bit + 17 * bit);
    let sta = peek(dev, R_STAR);
    assert_eq!(peek(dev, R_DCNTR), 0);
    assert_eq!(
        sta & (STA_DATAEND | STA_DBCKEND),
        0,
        "every word is in, and DATAEND still waits for the FIFO"
    );
    assert_ne!(sta & STA_DPSMACT, 0, "the DPSM waits in Wait_R");
    let first = peek(dev, R_FIFOR);
    assert_eq!(peek(dev, R_STAR) & STA_DATAEND, 0);
    let second = peek(dev, R_FIFOR);
    let sta = peek(dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0, "the FIFO is empty");
    assert_eq!(sta & STA_DPSMACT, 0);
    let mut got = Vec::new();
    got.extend_from_slice(&first.to_le_bytes());
    got.extend_from_slice(&second.to_le_bytes());
    assert_eq!(got, rig.card.identity().scr);
}

#[test]
fn the_h7_hal_polled_block_read_drains_by_half_fifos() {
    // ST's H7 HAL, HAL_SD_ReadBlocks: until DATAEND, read eight words each
    // time RXFIFOHF is set while data remain.
    let rig = clocked_rig();
    let dev = &rig.dev;
    let want = pattern(0x6b);
    rig.card.write_media(3 * BLOCK, &want).expect("inside");
    bring_up(dev);
    poke(dev, R_CLKCR, (0b01 << CLKCR_WIDBUS_SHIFT) | 4);
    poke(dev, R_IDMACTRLR, 0);
    poke(dev, R_DTIMER, 0x00ff_ffff);
    poke(dev, R_DLENR, BLOCK as u32);
    poke(dev, R_DCTRL, (9 << DCTRL_DBLOCKSIZE_SHIFT) | DCTRL_DTDIR);
    poke(dev, R_ICR, ICR_MASK);
    poke(dev, R_ARGR, 3);
    poke(
        dev,
        R_CMDR,
        17 | CMD_TRANS | (WAITRESP_SHORT << CMD_WAITRESP_SHIFT) | CMD_CPSMEN,
    );
    assert_ne!(peek(dev, R_STAR) & STA_RXFIFOE, 0, "zero time is gone");

    // Nobody reads for long enough to move the whole block: the FIFO fills
    // and holds the card.
    wait(dev, 100_000);
    let sta = peek(dev, R_STAR);
    assert_ne!(sta & STA_RXFIFOF, 0);
    assert_eq!(sta & (STA_RXOVERR | STA_DATAEND), 0, "held, not overrun");

    let mut got = Vec::new();
    let mut remaining = BLOCK;
    let mut polls = 0;
    while peek(dev, R_STAR) & (STA_RXOVERR | STA_DCRCFAIL | STA_DTIMEOUT | STA_DATAEND) == 0 {
        if peek(dev, R_STAR) & STA_RXFIFOHF != 0 && remaining >= 32 {
            for _ in 0..8 {
                got.extend_from_slice(&peek(dev, R_FIFOR).to_le_bytes());
            }
            remaining -= 32;
        }
        wait(dev, 13);
        polls += 1;
        assert!(polls < 100_000, "DATAEND never came");
    }
    assert_eq!(remaining, 0);
    assert_eq!(got, want);
    assert_eq!(peek(dev, R_STAR) & (STA_RXOVERR | STA_DPSMACT), 0);
}

#[test]
fn the_internal_dma_on_a_clocked_block_is_still_zero_time() {
    let rig = clocked_rig();
    let want = pattern(0x2e);
    rig.card.write_media(2 * BLOCK, &want).expect("inside");
    bring_up(&rig.dev);
    poke(&rig.dev, R_IDMABASE0R, (RAM_BASE + 0x400) as u32);
    poke(&rig.dev, R_IDMACTRLR, IDMA_EN);
    arm_data(&rig.dev, BLOCK as u32, true);
    command(&rig.dev, 17, 2, WAITRESP_SHORT);
    let sta = peek(&rig.dev, R_STAR);
    assert_ne!(sta & STA_DATAEND, 0, "inside the command write, as before");
    assert_eq!(sta & STA_IDMATE, 0);
    assert_eq!(ram_read(&rig.space, RAM_BASE + 0x400, want.len()), want);
}

#[test]
fn a_debug_read_does_not_advance_a_paced_transfer() {
    let rig = clocked_rig();
    let dev = &rig.dev;
    let rca = bring_up(dev);
    send_scr(dev, rca);
    // Nothing has landed: a debug read of the empty FIFO must not pull the
    // word in flight forward the way a guest read does.
    assert_eq!(peek_debug(dev, R_FIFOR), 0);
    assert_eq!(peek_debug(dev, R_DCNTR), 8);
    wait(dev, 33 * 500);
    let word = peek_debug(dev, R_FIFOR);
    assert_eq!(peek_debug(dev, R_FIFOR), word);
    assert_eq!(peek(dev, R_FIFOR), word);
}

#[test]
fn a_snapshot_carries_a_paced_transfer_part_way_across_dat() {
    let rig = clocked_rig();
    let dev = &rig.dev;
    let rca = bring_up(dev);
    send_scr(dev, rca);
    wait(dev, 33 * 500 + 50);
    let saved = snapshot(dev);

    let other = clocked_rig();
    let rca2 = bring_up(&other.dev);
    send_scr(&other.dev, rca2);
    restore(&other.dev, &saved);
    assert_eq!(snapshot(&other.dev), saved, "identical state");
    for d in [dev, &other.dev] {
        wait(d, 49 * 500);
    }
    let words = |d: &Sdmmc| (peek(d, R_FIFOR), peek(d, R_FIFOR), peek(d, R_STAR));
    assert_eq!(words(dev), words(&other.dev));

    // A paced transfer cannot be restored into a block with no clock.
    let unclocked = super::tests::rig();
    let reader = StateReader::new(&saved).expect("a snapshot");
    let chunk = reader
        .load("sdmmc", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    assert!(unclocked.dev.load(&mut chunk.reader()).is_err());
}

#[test]
fn a_v1_snapshot_upgrades_to_an_unpaced_v2() {
    for variant in [Variant::H7, Variant::U5] {
        let slot = Arc::new(Slot::new());
        let first = Sdmmc::with_variant(Arc::clone(&slot), "sd0".to_string(), variant);
        poke(&first, R_DTIMER, 0x1234);
        let v2 = snapshot(&first);
        let reader = StateReader::new(&v2).expect("a snapshot");
        let (_, _, body) = reader.load_raw("sdmmc").expect("the chunk");
        let mut shape = MachineShape::new();
        shape
            .add_device("sdmmc", CLASS.name)
            .expect("a fresh shape");
        let mut w = StateWriter::new(shape);
        w.raw_chunk("sdmmc", CLASS.name, 1, &body[..body.len() - V2_TAIL])
            .expect("a v1 chunk");
        let v1 = w.to_vec().expect("a snapshot");

        let mut steps = Migrations::new();
        migrations(&mut steps).expect("registers once");
        let reader = StateReader::new(&v1).expect("a snapshot");
        let chunk = reader
            .load("sdmmc", CLASS.name, STATE_VERSION, &steps)
            .expect("upgrades");
        assert!(chunk.migrated());
        let other = Sdmmc::with_variant(slot, "sd1".to_string(), variant);
        other.load(&mut chunk.reader()).expect("loads");
        assert_eq!(
            snapshot(&other),
            v2,
            "{variant:?}: saves as the v2 it now is"
        );
    }
}
