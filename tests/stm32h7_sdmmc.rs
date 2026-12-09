//! SDMMC1's internal DMA on the H7 boards, over the bus (rsemu#230).
//!
//! The boards once bound no space to `sdmmc1`, so every IDMA transfer ended
//! at once in `STA.IDMATE` and moved nothing. Each board now gives it
//! `sdmmc1bus`, which holds what RM0433 Table 3 (RM0399 Table 2 on the
//! dual-core parts) lets SDMMC1 reach: the flash, the AXI SRAM, QUADSPI and
//! the FMC. Here, on every H7 board this build has:
//!
//! * a CMD17 read with `CMDTRANS` and the IDMA into the AXI SRAM moves the
//!   block, with `DATAEND` and no `IDMATE` — the sequence a firmware's own
//!   driver makes (`DCTRL` = 0x92, `IDMACTRL` = IDMAEN, single buffer);
//! * the same read into the DTCM, which is the M7's own port and in no bus
//!   master's reach, ends in `IDMATE` and leaves the DTCM untouched.
//!
//! The H743/H753 boards take an SD card in their `sd0` slot; the H747/H757
//! boards have an eMMC soldered there (`mmc.emmc`, sector addressed),
//! filled through its `emmc` media slot and brought up with `CMD1`. The test
//! makes the register accesses from the host with the machine running
//! between them; the core idles at `b .`. Addresses and bits are
//! `stm32h743xx.h`'s (cmsis-device-h7, Apache-2.0) and RM0433 §55.10's.

#![cfg(feature = "machine-stm32h743")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::props::{Props, Value};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::sd::{SdCard, slots};
use rsemu::machine::{Machine, catalog};

/// `b .` at the reset vector: SP = the top of the DTCM, PC = 0x08000008 | 1.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

/// `RCC_AHB3ENR`; `SDMMC1EN` is bit 16.
const RCC_AHB3ENR: u64 = 0x5802_4400 + 0xd4;
const SDMMC1: u64 = 0x5200_7000;

const POWER: u64 = 0x00;
const CLKCR: u64 = 0x04;
const ARGR: u64 = 0x08;
const CMDR: u64 = 0x0c;
const RESP1: u64 = 0x14;
const DTIMER: u64 = 0x24;
const DLENR: u64 = 0x28;
const DCTRL: u64 = 0x2c;
const STA: u64 = 0x34;
const ICR: u64 = 0x38;
const IDMACTRL: u64 = 0x50;
const IDMABASE0: u64 = 0x58;

const CMD_TRANS: u64 = 1 << 6;
const CMD_CPSMEN: u64 = 1 << 12;
const WAIT_NONE: u64 = 0;
const WAIT_SHORT: u64 = 1;
const WAIT_SHORT_NOCRC: u64 = 2;
const WAIT_LONG: u64 = 3;

const STA_CMDREND: u64 = 1 << 6;
const STA_DATAEND: u64 = 1 << 8;
const STA_IDMATE: u64 = 1 << 27;

const AXI_SRAM: u64 = 0x2400_0000;
const DTCM: u64 = 0x2000_0000;

fn boards() -> Vec<&'static str> {
    let mut out = vec!["stm32h743"];
    if cfg!(feature = "machine-stm32h753") {
        out.push("stm32h753");
    }
    if cfg!(feature = "machine-stm32h747") {
        out.push("stm32h747");
    }
    if cfg!(feature = "machine-stm32h757") {
        out.push("stm32h757");
    }
    out
}

/// Whether the board has an eMMC on SDMMC1 rather than a socket.
fn has_emmc(board: &str) -> bool {
    matches!(board, "stm32h747" | "stm32h757")
}

/// A block's worth of a pattern.
fn pattern(seed: u8) -> Vec<u8> {
    (0..512u32)
        .map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed))
        .collect()
}

/// The board, with block 3 of what is on SDMMC1 = `pattern(0x21)`: an 8 MiB
/// SDHC card in its `sd0` slot, or its own eMMC's image.
fn build(board: &str) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", IDLE.to_vec());
    if has_emmc(board) {
        let mut image = vec![0u8; 4 * 512];
        image[3 * 512..].copy_from_slice(&pattern(0x21));
        options.realize.media.insert("emmc", image);
    } else {
        let card = SdCard::new(
            &Props::new()
                .with("size", Value::Size(8 * 1024 * 1024))
                .with("high-capacity", Value::Bool(true)),
        )
        .expect("a card");
        card.write_media(3 * 512, &pattern(0x21)).expect("block 3");
        slots::open(&options.realize.hosts, "sd0")
            .expect("the slot")
            .insert(std::sync::Arc::new(card))
            .expect("an empty slot");
    }
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn bytes(m: &Machine, addr: u64) -> Vec<u8> {
    let mut out = vec![0u8; 512];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(addr, &mut out, MemAttrs::DEBUG)
        .expect("RAM");
    out
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

/// Send one command and let it run; `STA` afterwards.
fn command(m: &mut Machine, index: u64, arg: u64, wait: u64, extra: u64) -> u64 {
    wr(m, SDMMC1 + ICR, 0xffff_ffff);
    wr(m, SDMMC1 + ARGR, arg);
    wr(m, SDMMC1 + CMDR, index | (wait << 8) | CMD_CPSMEN | extra);
    run_us(m, 2_000);
    rd(m, SDMMC1 + STA)
}

/// Identification and selection, as ST's HAL does it, ending in transfer
/// state at a 512-byte block length; the argument CMD17 takes for block 3
/// (both the SDHC card and the eMMC are block addressed).
fn bring_up(m: &mut Machine, board: &str) -> u64 {
    wr(m, RCC_AHB3ENR, rd(m, RCC_AHB3ENR) | (1 << 16));
    wr(m, SDMMC1 + POWER, 0x3);
    wr(m, SDMMC1 + CLKCR, 250);
    run_us(m, 100);
    command(m, 0, 0, WAIT_NONE, 0);
    let (rca, block3) = if has_emmc(board) {
        // SEND_OP_COND with the HAL's high-voltage window and sector access
        // asked for, which the board's part is.
        command(m, 1, 0x40ff_8080, WAIT_SHORT_NOCRC, 0);
        assert_ne!(rd(m, SDMMC1 + RESP1) & (1 << 31), 0, "{board}: powered up");
        command(m, 2, 0, WAIT_LONG, 0);
        // The host gives an eMMC its address.
        let sta = command(m, 3, 1 << 16, WAIT_SHORT, 0);
        assert_ne!(sta & STA_CMDREND, 0, "{board}: CMD3 answered ({sta:#x})");
        (1, 3)
    } else {
        let sta = command(m, 8, 0x1aa, WAIT_SHORT, 0);
        assert_ne!(sta & STA_CMDREND, 0, "{board}: CMD8 answered ({sta:#x})");
        command(m, 55, 0, WAIT_SHORT, 0);
        command(m, 41, (1 << 30) | 0x00ff_8000, WAIT_SHORT_NOCRC, 0);
        assert_ne!(rd(m, SDMMC1 + RESP1) & (1 << 31), 0, "{board}: powered up");
        command(m, 2, 0, WAIT_LONG, 0);
        command(m, 3, 0, WAIT_SHORT, 0);
        (rd(m, SDMMC1 + RESP1) >> 16, 3)
    };
    let sta = command(m, 7, rca << 16, WAIT_SHORT, 0);
    assert_ne!(sta & STA_CMDREND, 0, "{board}: selected ({sta:#x})");
    command(m, 16, 512, WAIT_SHORT, 0);
    wr(m, SDMMC1 + CLKCR, 4);
    block3
}

/// CMD17 at `arg` with `CMDTRANS`, the IDMA pointed at `buffer`; `STA`.
fn read_block_into(m: &mut Machine, arg: u64, buffer: u64) -> u64 {
    wr(m, SDMMC1 + DTIMER, 0x00ff_ffff);
    wr(m, SDMMC1 + DLENR, 512);
    // DBLOCKSIZE = 9 (512 bytes), DTDIR = card to host; CMDTRANS starts it.
    wr(m, SDMMC1 + DCTRL, 0x92);
    wr(m, SDMMC1 + IDMABASE0, buffer);
    wr(m, SDMMC1 + IDMACTRL, 1);
    command(m, 17, arg, WAIT_SHORT, CMD_TRANS);
    rd(m, SDMMC1 + STA)
}

#[test]
fn sdmmc1_reads_a_block_into_the_axi_sram_by_its_internal_dma() {
    for board in boards() {
        let mut m = build(board);
        let block3 = bring_up(&mut m, board);
        let sta = read_block_into(&mut m, block3, AXI_SRAM + 0x5680);
        assert_ne!(sta & STA_DATAEND, 0, "{board}: DATAEND ({sta:#x})");
        assert_eq!(sta & STA_IDMATE, 0, "{board}: no IDMATE ({sta:#x})");
        assert_eq!(
            bytes(&m, AXI_SRAM + 0x5680),
            pattern(0x21),
            "{board}: the block"
        );
    }
}

#[test]
fn sdmmc1_cannot_reach_the_dtcm_and_reports_an_idma_transfer_error() {
    for board in boards() {
        let mut m = build(board);
        let block3 = bring_up(&mut m, board);
        let sta = read_block_into(&mut m, block3, DTCM + 0x1000);
        assert_ne!(sta & STA_IDMATE, 0, "{board}: IDMATE ({sta:#x})");
        assert_eq!(
            bytes(&m, DTCM + 0x1000),
            vec![0u8; 512],
            "{board}: the DTCM untouched"
        );
    }
}
