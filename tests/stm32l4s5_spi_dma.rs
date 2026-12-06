//! A memory-to-SPI1 DMA transfer on the STM32L4S5, routed through the
//! DMAMUX, keeps pace with the SPI's own clock while the core sleeps (#164).
//!
//! The request a transmit channel answers is SPI1's `TXE`, which on the L4+
//! rises each time the TX FIFO has room (RM0432 §52.4.9, *Communication using
//! DMA*: "a DMA request is issued each time TXE is set to 1"), and the DMAMUX
//! passes it straight through when the channel is not synchronized (RM0432
//! §14.3.2, `SE = 0`). So the transfer takes the frames' time and nothing
//! more: 65 535 bytes of eight bits at 60 MHz are 8.74 ms.
//!
//! Sources: RM0432 Rev 9 §6.4 (RCC), §11 (DMA: `CCR`, `CNDTR`, `CPAR`,
//! `CMAR`, `ISR`), §14 (DMAMUX `CxCR`), §52 (SPI). The request number is the
//! board's (`machines/stm32l4s5.machine`: `spi1.dma-tx -> dmamux.req11`).

#![cfg(feature = "machine-stm32l4s5")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l4s5";

const RCC: u64 = 0x4002_1000;
const RCC_CR: u64 = RCC;
const RCC_CFGR: u64 = RCC + 0x08;
const RCC_PLLCFGR: u64 = RCC + 0x0C;
const RCC_AHB1ENR: u64 = RCC + 0x48;
const RCC_APB1ENR1: u64 = RCC + 0x58;
const RCC_APB2ENR: u64 = RCC + 0x60;
const FLASH_ACR: u64 = 0x4002_2000;
const PWR_CR5: u64 = 0x4000_7080;
const DMA1: u64 = 0x4002_0000;
const DMAMUX1: u64 = 0x4002_0800;
const SPI1: u64 = 0x4001_3000;
const SRAM: u64 = 0x2000_0000;

/// SP, PC = 0x08000008 | 1, then `wfi` and a branch back to it.
const SLEEP: [u8; 12] = [
    0x00, 0x00, 0x03, 0x20, 0x09, 0x00, 0x00, 0x08, 0x30, 0xbf, 0xfd, 0xe7,
];

/// Bytes moved: `CNDTR` is sixteen bits.
const BYTES: u64 = 65_535;

fn boot() -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    options.realize.media.insert("firmware", SLEEP.to_vec());
    let registry = catalog::registry().expect("a registry");
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    rsemu::machine::build(BOARD, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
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

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

/// HCLK = PCLK2 = 120 MHz from the 8 MHz HSE: PLLM /1, PLLN 30, PLLR /2,
/// the range 1 boost mode and five wait states (RM0432 §6.4.4, §5.4.26,
/// §3.3.3), as `stm32l4s5_board.rs` sets it.
fn at_120_mhz(m: &mut Machine) {
    wr(m, RCC_APB1ENR1, rd(m, RCC_APB1ENR1) | 1 << 28); // PWREN
    wr(m, PWR_CR5, rd(m, PWR_CR5) & !(1 << 8));
    wr(m, RCC_CR, rd(m, RCC_CR) | 1 << 16); // HSEON
    run_us(m, 2_000);
    wr(m, RCC_PLLCFGR, 3 | 30 << 8 | 1 << 24);
    wr(m, RCC_CR, rd(m, RCC_CR) | 1 << 24);
    run_us(m, 1_000);
    wr(m, FLASH_ACR, rd(m, FLASH_ACR) & !0xf | 5);
    wr(m, RCC_CFGR, rd(m, RCC_CFGR) & !3 | 3);
    run_us(m, 1_000);
    assert_eq!(rd(m, RCC_CFGR) >> 2 & 3, 3, "SWS = PLL");
}

#[test]
fn spi1_tx_dma_through_the_dmamux_keeps_pace_with_the_spi_clock() {
    let mut m = boot();
    at_120_mhz(&mut m);
    wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1 | 1 << 2); // DMA1EN, DMAMUX1EN
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 12); // SPI1EN
    for k in (0..BYTES + 1).step_by(4) {
        wr(&m, SRAM + k, k.wrapping_mul(0x0101_0101) & 0xffff_ffff);
    }
    // DMA1 channel 2 is DMAMUX channel 1; request 11 is SPI1_TX.
    wr(&m, DMAMUX1 + 4, 11);
    let ch2 = DMA1 + 0x08 + 20; // CCR2
    wr(&m, ch2 + 4, BYTES); // CNDTR2
    wr(&m, ch2 + 8, SPI1 + 0x0c); // CPAR2 = SPI1_DR
    wr(&m, ch2 + 12, SRAM); // CMAR2
    wr(&m, ch2, 1 << 7 | 1 << 4 | 1); // MINC, DIR = memory to peripheral, EN
    // DS = 8 bits, FRXTH, TXDMAEN; then MSTR, BR = /2, SPE, SSI, SSM.
    wr(&m, SPI1 + 4, 7 << 8 | 1 << 12 | 1 << 1);
    wr(&m, SPI1, 1 << 2 | 1 << 6 | 1 << 8 | 1 << 9);

    // 65 535 frames of eight bits at 60 MHz: 8 738 us. Measured over the
    // middle of the transfer: registers poked from outside a run are placed
    // where the scheduler last published the SPI, which is up to a quantum
    // behind, so the first frames can run ahead of the first window.
    let tcif2 = 1 << 5;
    let ndtr = |m: &Machine| rd(m, ch2 + 4) & 0xffff;
    run_us(&mut m, 2_000);
    let early = ndtr(&m);
    run_us(&mut m, 4_000);
    let moved = early - ndtr(&m);
    assert!(
        (29_700..=30_300).contains(&moved),
        "4 ms at 60 MHz is 30 000 frames of eight bits, not {moved}"
    );
    assert_eq!(rd(&m, DMA1) & tcif2, 0, "done before the frames could be");
    run_us(&mut m, 4_000);
    assert_ne!(
        rd(&m, DMA1) & tcif2,
        0,
        "TCIF2 within 10 ms; {} bytes left",
        ndtr(&m)
    );
}
