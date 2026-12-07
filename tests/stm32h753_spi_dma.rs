//! A full-duplex SPI4 transfer on the STM32H753 with both directions on
//! DMA2 through DMAMUX1 clocks every frame of its `TSIZE` and ends in `EOT`
//! (#169).
//!
//! RM0433 §50.4.11 (*Transaction handling*) and §50.4.14 (*Communication
//! using DMA*): with `TSIZE` = 4 and four bytes written by the transmit
//! stream, the master clocks four frames, `CTSIZE` counts down to zero, `EOT`
//! is set and `CSTART` clears; the receive stream takes all four frames.
//!
//! Sources: RM0433 Rev 9 §15 (DMA streams: `SxCR`, `SxNDTR`, `SxPAR`,
//! `SxM0AR`), §17 (DMAMUX `CxCR`, Table 124's requests 83/84), §50 (SPI);
//! addresses and bits are `stm32h753xx.h`'s (cmsis-device-h7, Apache-2.0).

#![cfg(feature = "machine-stm32h753")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `b .` at the reset vector: SP = the top of the DTCM, PC = 0x08000008 | 1.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

const BOARD: &str = "stm32h753";

const RCC: u64 = 0x5802_4400;
const RCC_AHB1ENR: u64 = RCC + 0xd8;
const RCC_APB2ENR: u64 = RCC + 0xf0;
const DMA2: u64 = 0x4002_0400;
const DMAMUX1: u64 = 0x4002_0800;
const SPI4: u64 = 0x4001_3400;
const AXISRAM: u64 = 0x2400_0000;

const SPI_CR1: u64 = SPI4;
const SPI_CR2: u64 = SPI4 + 0x04;
const SPI_CFG1: u64 = SPI4 + 0x08;
const SPI_CFG2: u64 = SPI4 + 0x0c;
const SPI_SR: u64 = SPI4 + 0x14;
const SPI_IFCR: u64 = SPI4 + 0x18;
const SPI_TXDR: u64 = SPI4 + 0x20;
const SPI_RXDR: u64 = SPI4 + 0x30;

const CR1_SPE: u64 = 1;
const CR1_CSTART: u64 = 1 << 9;
const CR1_SSI: u64 = 1 << 12;
const CFG1_RXDMAEN: u64 = 1 << 14;
const CFG1_TXDMAEN: u64 = 1 << 15;
const SR_EOT: u64 = 1 << 3;
const SR_TXTF: u64 = 1 << 4;

/// Stream `n`'s `SxCR`; `NDTR`, `PAR` and `M0AR` follow it.
const fn stream(n: u64) -> u64 {
    DMA2 + 0x10 + 0x18 * n
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

fn boot() -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    options.realize.media.insert("firmware", IDLE.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

const TX: u64 = AXISRAM + 0x100;
const RX: u64 = AXISRAM + 0x200;

/// One four-frame full-duplex transfer, set up in the order ST's HAL uses
/// for `HAL_SPI_TransmitReceive_DMA` — receive stream, `RXDMAEN`, transmit
/// stream, `TSIZE`, `TXDMAEN`, then `SPE` and `CSTART` — with time passing
/// between arming the streams and enabling the SPI, as it does on a part
/// whose processor takes an interrupt there. Then closed the way the HAL's
/// `SPI_CloseTransfer` closes it: `EOTC`/`TXTFC` while `SPE` and `TXDMAEN`
/// still stand, then `SPE`, then the DMA enables.
fn transfer(m: &mut Machine, round: u64) {
    let s3 = stream(3);
    let s4 = stream(4);
    wr(m, TX, 0x9f03_0201 ^ round);
    wr(m, RX, 0);
    // RX: DMA2 stream 3 hears DMAMUX1 channel 11 = spi4_rx_dma (83).
    wr(m, DMAMUX1 + 4 * 11, 83);
    wr(m, s3 + 4, 4);
    wr(m, s3 + 8, SPI_RXDR);
    wr(m, s3 + 12, RX);
    // MINC, P->M, TCIE, TEIE, DMEIE, EN.
    wr(m, s3, 1 << 10 | 1 << 4 | 1 << 2 | 1 << 1 | 1);
    wr(m, SPI_CFG1, 7 | CFG1_RXDMAEN);
    // TX: DMA2 stream 4 hears DMAMUX1 channel 12 = spi4_tx_dma (84).
    wr(m, DMAMUX1 + 4 * 12, 84);
    wr(m, s4 + 4, 4);
    wr(m, s4 + 8, SPI_TXDR);
    wr(m, s4 + 12, TX);
    // MINC, M->P, TEIE, DMEIE, EN.
    wr(m, s4, 1 << 10 | 1 << 6 | 1 << 2 | 1 << 1 | 1);
    wr(m, SPI_CR2, 4);
    wr(m, SPI_CFG1, 7 | CFG1_RXDMAEN | CFG1_TXDMAEN);
    run_us(m, 2_000);
    wr(m, SPI_CR1, CR1_SSI | CR1_SPE);
    wr(m, SPI_CR1, CR1_SSI | CR1_SPE | CR1_CSTART);
    run_us(m, 4_000);

    let what = format!("transfer {round}");
    let sr = rd(m, SPI_SR);
    assert_eq!(
        sr >> 16,
        0,
        "{what}: CTSIZE {} with SR {sr:#x}, RX NDTR {}, TX NDTR {}",
        sr >> 16,
        rd(m, s3 + 4),
        rd(m, s4 + 4)
    );
    assert_ne!(sr & SR_EOT, 0, "{what}: EOT, SR {sr:#x}");
    assert_eq!(rd(m, SPI_CR1) & CR1_CSTART, 0, "{what}: CSTART clears");
    assert_eq!(rd(m, s3 + 4), 0, "{what}: the RX stream took four");
    assert_eq!(rd(m, s4 + 4), 0, "{what}: the TX stream gave four");
    // Nothing on the bus answers: every frame reads the idle line.
    assert_eq!(rd(m, RX), 0xffff_ffff, "{what}: four frames received");

    wr(m, SPI_IFCR, SR_EOT | SR_TXTF);
    wr(m, SPI_CR1, CR1_SSI);
    wr(m, SPI_CFG1, 7);
    wr(m, DMA2 + 0x08, 0x3d << 22); // LIFCR: stream 3's flags
    wr(m, DMA2 + 0x0c, 0x3d); // HIFCR: stream 4's flags
    run_us(m, 1_000);
}

#[test]
fn a_full_duplex_dma_transfer_clocks_every_frame_and_ends_in_eot() {
    let mut m = boot();
    wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1 << 1); // DMA2EN
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 13); // SPI4EN
    // SSM, MASTER, full duplex.
    wr(&m, SPI_CFG2, 1 << 26 | 1 << 22);
    for round in 0..3 {
        transfer(&mut m, round);
    }
}

/// Whether DMA2 would sit out a round (`Device::run_idle`).
fn dma2_idle(m: &Machine) -> bool {
    m.device("dma2")
        .expect("the board has DMA2")
        .device()
        .run_idle()
}

/// SPI4 slowed to `MBR` = /256, so a frame is 8 x 256 = 2048 ticks of its
/// 64 MHz kernel clock, 32 us (RM0433 §50.11.3, `CFG1.MBR`): sixteen frames
/// through DMAMUX1 with both streams served on demand (#203), paced by the
/// SPI and nothing else. Sampled a frame apart, `CTSIZE` and the receive
/// stream's `NDTR` count down one frame per sample, together, and the
/// transmit stream runs ahead of them by no more than SPI4's eight-byte FIFO
/// and the frame in flight. Neither stream makes DMA2 take a turn.
///
/// Counted frame to frame rather than from `CSTART`: a write from the test,
/// made between runs, reaches the SPI where its domain was last caught up
/// rather than at the machine's present, so the first frames are already
/// behind the first sample.
#[test]
fn a_dma_transfer_through_the_dmamux_keeps_the_spi_clock_pace() {
    const FRAMES: u64 = 16;
    const FRAME_NS: u64 = 32_000;
    const MBR_256: u64 = 7 << 28;
    let mut m = boot();
    wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1 << 1); // DMA2EN
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 13); // SPI4EN
    wr(&m, SPI_CFG2, 1 << 26 | 1 << 22);
    let s3 = stream(3);
    let s4 = stream(4);
    for i in 0..FRAMES / 4 {
        wr(&m, TX + 4 * i, 0x0403_0201 * (i + 1));
    }
    wr(&m, DMAMUX1 + 4 * 11, 83);
    wr(&m, s3 + 4, FRAMES);
    wr(&m, s3 + 8, SPI_RXDR);
    wr(&m, s3 + 12, RX);
    wr(&m, s3, 1 << 10 | 1 << 4 | 1 << 2 | 1 << 1 | 1);
    wr(&m, SPI_CFG1, MBR_256 | 7 | CFG1_RXDMAEN);
    wr(&m, DMAMUX1 + 4 * 12, 84);
    wr(&m, s4 + 4, FRAMES);
    wr(&m, s4 + 8, SPI_TXDR);
    wr(&m, s4 + 12, TX);
    wr(&m, s4, 1 << 10 | 1 << 6 | 1 << 2 | 1 << 1 | 1);
    wr(&m, SPI_CR2, FRAMES);
    wr(&m, SPI_CFG1, MBR_256 | 7 | CFG1_RXDMAEN | CFG1_TXDMAEN);
    run_us(&mut m, 100);
    assert!(dma2_idle(&m), "two streams waiting cost DMA2 no turn");
    assert_eq!(rd(&m, s4 + 4), FRAMES, "nothing to send before SPE");
    wr(&m, SPI_CR1, CR1_SSI | CR1_SPE);
    wr(&m, SPI_CR1, CR1_SSI | CR1_SPE | CR1_CSTART);
    run_us(&mut m, 16);
    let first = rd(&m, SPI_SR) >> 16;
    assert!(
        (8..FRAMES).contains(&first),
        "the transfer started, and most of it is still to come: CTSIZE {first}"
    );
    for step in 0..=first {
        if step > 0 {
            m.run_for(GlobalTime::from_nanos(FRAME_NS))
                .expect("it runs");
        }
        let ctsize = rd(&m, SPI_SR) >> 16;
        let rx = rd(&m, s3 + 4);
        let tx = rd(&m, s4 + 4);
        assert_eq!(ctsize, first - step, "a frame later each time: CTSIZE");
        assert_eq!(rx, ctsize, "step {step}: the RX stream keeps up");
        assert!(
            tx <= rx && rx - tx <= 9,
            "step {step}: the TX stream at {tx}, RX at {rx}"
        );
        assert!(dma2_idle(&m), "step {step}: DMA2 takes no turn");
    }
    run_us(&mut m, 32);
    let sr = rd(&m, SPI_SR);
    assert_ne!(sr & SR_EOT, 0, "EOT, SR {sr:#x}");
    assert_eq!(rd(&m, s3 + 4), 0, "the RX stream took sixteen");
    assert_eq!(rd(&m, s4 + 4), 0, "the TX stream gave sixteen");
}
