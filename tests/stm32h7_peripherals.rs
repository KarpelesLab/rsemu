//! The STM32H743/H753 boards' peripherals, over the bus.
//!
//! Each check makes the register accesses a driver makes, from the host and
//! in the order RM0433 gives, with the machine running between them so that
//! anything timed by the scheduler happens. What is under test is that each
//! block is where `stm32h743xx.h` puts it, answers as RM0433 says, and is
//! wired — clock gate, interrupt, DMAMUX1 line, pins — the way the part is:
//!
//! * an edge on PC13 crosses SYSCFG's `EXTICR` mux into the EXTI and raises
//!   `EXTI15_10` (RM0433 §12.3.5, §20.3.1, Table 150);
//! * SPI1 reads the JEDEC ID of a NOR on its bus in one `TSIZE` = 4
//!   transfer ending in `EOT` (§50.4);
//! * QUADSPI in memory-mapped mode reads that NOR's contents through the
//!   window at 0x90000000 (§23.3.3);
//! * ADC1 converts the level its `adc1-mv` property puts on channel 5 at
//!   sixteen bits, after the HAL's regulator, calibration and enable
//!   sequence (§25.4);
//! * both OTG cores read `CID` = 0x2300 and complete a core soft reset
//!   (§57.14.5, §57.14.16), and OTG1 comes onto its bus in device mode with
//!   the ULPI PHY selected (§57.14.4) while OTG2, with no ULPI port, does not;
//! * a snapshot taken with the EXTI state round-trips to an identical hash;
//! * the M7 executes double-precision arithmetic — `vadd.f64`, `vsqrt.f64` —
//!   rather than taking a UsageFault, as the H7's FPv5-DP-D16 unit does.
//!
//! Every address and bit is `stm32h743xx.h`'s (cmsis-device-h7,
//! Apache-2.0).

#![cfg(feature = "machine-stm32h743")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::Level;
use rsemu::machine::{Machine, catalog};

/// `b .` at the reset vector: SP = the top of the DTCM, PC = 0x08000008 | 1.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

const RCC: u64 = 0x5802_4400;
const RCC_AHB4ENR: u64 = RCC + 0xe0;
const RCC_APB4ENR: u64 = RCC + 0xf4;
const GPIOC: u64 = 0x5802_0800;
const SYSCFG: u64 = 0x5800_0400;
const EXTI: u64 = 0x5800_0000;

/// The boards this build has: the H743, and the H753, H747 and H757 when
/// they are built — the last two carry the H743's blocks at its addresses.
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

/// `board`'s source with `extra` spliced in before its closing brace.
fn source(board: &str, extra: &str) -> String {
    let entry = catalog::machine(board).expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    format!("{}{extra}{}", &entry.source[..end], &entry.source[end..])
}

fn boot_with(board: &str, extra: &str) -> Machine {
    boot_media(board, extra, &[])
}

/// The board with `extra` spliced in and `media` in its slots.
fn boot_media(board: &str, extra: &str, media: &[(&'static str, Vec<u8>)]) -> Machine {
    let options = {
        let mut o = catalog::build_options().expect("the catalog agrees with itself");
        o.realize.media.insert("firmware", IDLE.to_vec());
        for (slot, bytes) in media {
            o.realize.media.insert(*slot, bytes.clone());
        }
        o
    };
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(board, &source(board, extra), &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn boot(board: &str) -> Machine {
    boot_with(board, "")
}

fn try_rd(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .ok()
}

fn rd(m: &Machine, addr: u64) -> u64 {
    try_rd(m, addr).unwrap_or_else(|| panic!("read {addr:#x}: nothing answers"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn set(m: &Machine, addr: u64, bits: u64) {
    wr(m, addr, rd(m, addr) | bits);
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

/// What `device.port` is driving: the net it is a source of.
fn level(m: &Machine, device: &str, port: &str) -> Level {
    m.nets()
        .iter()
        .find(|net| {
            net.sources()
                .iter()
                .any(|pin| pin.port == port && m.devices()[pin.device].path() == device)
        })
        .unwrap_or_else(|| panic!("the board wires {device}.{port}"))
        .wire()
        .resolve_net()
}

/// What a HAL does to take an interrupt from PC13 on a rising edge: clock
/// the port and SYSCFG, make the pin an output so the test can move it,
/// point line 13 at port C (`EXTICR4`, bits 7:4) and unmask it.
fn arm_pc13(m: &Machine) {
    set(m, RCC_AHB4ENR, 1 << 2); // GPIOCEN
    set(m, RCC_APB4ENR, 1 << 1); // SYSCFGEN
    let moder = rd(m, GPIOC) & !(0b11 << 26);
    wr(m, GPIOC, moder | (0b01 << 26));
    wr(m, SYSCFG + 0x14, 2 << 4);
    assert_eq!(rd(m, SYSCFG + 0x14), 0x20, "EXTICR4 took port C");
    set(m, EXTI, 1 << 13); // RTSR1
    set(m, EXTI + 0x80, 1 << 13); // CPUIMR1
}

#[test]
fn a_pc13_edge_crosses_the_syscfg_mux_and_raises_exti15_10() {
    for board in boards() {
        let mut m = boot(board);
        run_us(&mut m, 10);
        arm_pc13(&m);
        assert_eq!(rd(&m, EXTI + 0x88) & (1 << 13), 0, "{board}: nothing yet");
        assert_eq!(level(&m, "exti", "irq13"), Level::Low);
        wr(&m, GPIOC + 0x18, 1 << 13); // BSRR: PC13 high
        run_us(&mut m, 1);
        assert_eq!(rd(&m, EXTI + 0x88) & (1 << 13), 1 << 13, "{board}: CPUPR1");
        assert_eq!(level(&m, "exti", "irq13"), Level::High, "{board}");
        // Write one to clear; the line drops.
        wr(&m, EXTI + 0x88, 1 << 13);
        assert_eq!(level(&m, "exti", "irq13"), Level::Low, "{board}");
        // Without SYSCFGEN the mux does not take a port, as on the part.
        let m = boot(board);
        wr(&m, SYSCFG + 0x14, 2 << 4);
        assert_eq!(rd(&m, SYSCFG + 0x14), 0, "{board}: SYSCFG is gated");
    }
}

#[test]
fn the_board_snapshots_and_restores_to_an_identical_state_hash() {
    for board in boards() {
        let mut m = boot(board);
        run_us(&mut m, 10);
        arm_pc13(&m);
        wr(&m, GPIOC + 0x18, 1 << 13);
        run_us(&mut m, 10);
        let bytes = m.save().expect("the machine snapshots");
        let before = m.state_hash().expect("a hash");
        let mut other = boot(board);
        other.load(&bytes).expect("the snapshot loads");
        assert_eq!(
            other.state_hash().expect("a hash"),
            before,
            "{board}: a save/load round trip changed the state hash"
        );
        assert_eq!(rd(&other, EXTI + 0x88) & (1 << 13), 1 << 13, "{board}");
    }
}

const RCC_AHB3ENR: u64 = RCC + 0xd4;
const RCC_APB2ENR: u64 = RCC + 0xf0;
const SPI1: u64 = 0x4001_3000;
const QUADSPI: u64 = 0x5200_5000;
const QSPI_WINDOW: u64 = 0x9000_0000;

/// A 1 MiB Winbond-style NOR on `bus`, chip select 0, whose contents are the
/// `nor` media slot.
fn nor_on(bus: &str) -> String {
    format!(
        r#"
  object nor "flash.spinor" {{ size = 1M, bus = "{bus}", cs = 0, image = "nor" }}
"#
    )
}

#[test]
fn spi1_reads_the_jedec_id_of_a_nor_on_its_bus() {
    for board in boards() {
        let mut m = boot_media(board, &nor_on("spi1"), &[("nor", vec![0xff; 16])]);
        run_us(&mut m, 10);
        set(&m, RCC_APB2ENR, 1 << 12); // SPI1EN
        // Master, hardware NSS (CFG2.MASTER | SSOE); eight-bit frames are
        // CFG1's reset DSIZE. TSIZE = 4: `9Fh` and three clocking bytes.
        wr(&m, SPI1 + 0x0c, (1 << 22) | (1 << 29));
        wr(&m, SPI1 + 0x04, 4);
        wr(&m, SPI1, 1); // SPE
        // One 32-bit TXDR write packs four frames (RM0433 §50.4.13).
        wr(&m, SPI1 + 0x20, 0x9f);
        assert_ne!(rd(&m, SPI1 + 0x14) & (1 << 4), 0, "{board}: TXTF");
        wr(&m, SPI1, 1 | (1 << 9)); // CSTART
        run_us(&mut m, 50);
        assert_ne!(rd(&m, SPI1 + 0x14) & (1 << 3), 0, "{board}: EOT");
        // `EFh 40h 14h` after the byte clocked out under the opcode.
        assert_eq!(
            (rd(&m, SPI1 + 0x30) as u32).to_le_bytes(),
            [0xff, 0xef, 0x40, 0x14],
            "{board}: RXDR"
        );
    }
}

#[test]
fn quadspi_maps_its_flash_at_0x90000000() {
    for board in boards() {
        let image: Vec<u8> = (0..4096u32).map(|i| (i * 7 + 3) as u8).collect();
        let mut m = boot_media(board, &nor_on("qspi"), &[("nor", image.clone())]);
        run_us(&mut m, 10);
        assert!(
            try_rd(&m, QSPI_WINDOW).is_none(),
            "{board}: the window is dead until QUADSPI is set up"
        );
        set(&m, RCC_AHB3ENR, 1 << 14); // QSPIEN
        wr(&m, QUADSPI + 0x04, 19 << 16); // DCR.FSIZE: 2^20 bytes
        wr(&m, QUADSPI, 1); // CR.EN
        // CCR: FMODE = 11 (memory-mapped), single-line data, 24-bit address
        // and instruction, READ (03h) — RM0433 §23.3.3.
        wr(
            &m,
            QUADSPI + 0x14,
            (0b11 << 26) | (0b01 << 24) | (0b10 << 12) | (0b01 << 10) | (0b01 << 8) | 0x03,
        );
        for offset in [0u64, 4, 0x100, 0xffc] {
            let at = offset as usize;
            let want = u32::from_le_bytes(image[at..at + 4].try_into().unwrap());
            assert_eq!(
                rd(&m, QSPI_WINDOW + offset),
                u64::from(want),
                "{board}: the flash at {offset:#x}"
            );
        }
        assert_ne!(rd(&m, QUADSPI + 0x08) & (1 << 5), 0, "{board}: SR.BUSY");
    }
}

#[test]
fn quadspi_quad_and_dual_output_reads_wait_eight_dummy_clocks_of_a_w25q() {
    // W25Q128JV §8.1.3: Fast Read Quad Output (6Bh) and Dual Output (3Bh)
    // both have eight dummy clocks. QUADSPI clocks a dummy phase at the data
    // phase's width (RM0433 §23.3.3, "determined by DMODE"), so DCYC = 8 is
    // four bytes on four lines or two on two, and the part has to count the
    // clocks, not the bytes, for the data to start where the driver expects.
    for board in boards() {
        let image: Vec<u8> = (0..4096u32).map(|i| (i * 11 + 1) as u8).collect();
        let mut m = boot_media(board, &nor_on("qspi"), &[("nor", image.clone())]);
        run_us(&mut m, 10);
        set(&m, RCC_AHB3ENR, 1 << 14); // QSPIEN
        wr(&m, QUADSPI + 0x04, 19 << 16); // DCR.FSIZE: 2^20 bytes
        wr(&m, QUADSPI, 1); // CR.EN
        for (op, dmode) in [(0x6bu64, 0b11u64), (0x3b, 0b10)] {
            // Memory-mapped, single-line instruction and 24-bit address,
            // eight dummy cycles, data on DMODE's lines.
            wr(&m, QUADSPI, 1 | (1 << 1)); // CR.ABORT, out of the last mode
            wr(
                &m,
                QUADSPI + 0x14,
                (0b11 << 26)
                    | (dmode << 24)
                    | (8 << 18)
                    | (0b10 << 12)
                    | (0b01 << 10)
                    | (0b01 << 8)
                    | op,
            );
            for offset in [0u64, 0x40, 0x7fc] {
                let at = offset as usize;
                let want = u32::from_le_bytes(image[at..at + 4].try_into().unwrap());
                assert_eq!(
                    rd(&m, QSPI_WINDOW + offset),
                    u64::from(want),
                    "{board}: {op:02x}h at {offset:#x}"
                );
            }
        }
    }
}

const RCC_AHB1ENR: u64 = RCC + 0xd8;
const ADC1: u64 = 0x4002_2000;
const OTG1: u64 = 0x4004_0000;
const OTG2: u64 = 0x4008_0000;

#[test]
fn adc1_converts_the_level_its_property_puts_on_a_channel() {
    for board in boards() {
        // 1.65 V on ADC1's channel 5: half of the 3.3 V VDDA.
        let entry = catalog::machine(board).expect("the board");
        let old = r#"object adc12 "st.adc" { variant = "h7", adcs = 2 }"#;
        assert!(entry.source.contains(old), "{board} places ADC1/2");
        let text = entry.source.replace(
            old,
            r#"object adc12 "st.adc" { variant = "h7", adcs = 2, adc1-mv = [0, 0, 0, 0, 0, 1650] }"#,
        );
        let options = {
            let mut o = catalog::build_options().expect("the catalog agrees with itself");
            o.realize.media.insert("firmware", IDLE.to_vec());
            o
        };
        let registry = catalog::registry().expect("a registry");
        let mut m = rsemu::machine::build(board, &text, &registry, &options)
            .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
        run_us(&mut m, 10);
        set(&m, RCC_AHB1ENR, 1 << 5); // ADC12EN
        // The HAL's sequence (RM0433 §25.4.6-§25.4.9): out of deep
        // power-down, the regulator on, calibrate, enable, convert.
        wr(&m, ADC1 + 0x08, 0);
        wr(&m, ADC1 + 0x08, 1 << 28); // ADVREGEN
        wr(&m, ADC1 + 0x08, (1 << 28) | (1 << 31)); // ADCAL
        run_us(&mut m, 1);
        assert_eq!(rd(&m, ADC1 + 0x08) & (1 << 31), 0, "{board}: ADCAL done");
        wr(&m, ADC1 + 0x08, (1 << 28) | 1); // ADEN
        run_us(&mut m, 1);
        assert_ne!(rd(&m, ADC1) & 1, 0, "{board}: ISR.ADRDY");
        wr(&m, ADC1 + 0x1c, 1 << 5); // PCSEL: channel 5
        wr(&m, ADC1 + 0x30, 5 << 6); // SQR1: L = 0, SQ1 = 5
        wr(&m, ADC1 + 0x08, (1 << 28) | 1 | (1 << 2)); // ADSTART
        run_us(&mut m, 1);
        assert_ne!(rd(&m, ADC1) & (1 << 2), 0, "{board}: ISR.EOC");
        let data = rd(&m, ADC1 + 0x40);
        assert!(
            (0x7ff0..=0x8010).contains(&data),
            "{board}: 1.65 V of 3.3 V at sixteen bits is mid-scale, not {data:#x}"
        );
    }
}

#[test]
fn both_otg_cores_identify_and_soft_reset() {
    for board in boards() {
        let mut m = boot(board);
        run_us(&mut m, 10);
        set(&m, RCC_AHB1ENR, (1 << 25) | (1 << 27)); // USB1OTGHSEN, USB2OTGFSEN
        for otg in [OTG1, OTG2] {
            // OTG_CID resets to 0x0000_2300 (RM0433 §57.14.16).
            assert_eq!(rd(&m, otg + 0x3c), 0x2300, "{board} {otg:#x}: CID");
            // GRSTCTL: CSRST, then AHBIDL — what USB_CoreReset polls.
            wr(&m, otg + 0x10, 1);
            run_us(&mut m, 1);
            let grstctl = rd(&m, otg + 0x10);
            assert_eq!(grstctl & 1, 0, "{board} {otg:#x}: CSRST cleared");
            assert_ne!(grstctl & (1 << 31), 0, "{board} {otg:#x}: AHBIDL");
        }
    }
}

/// The register state a device-mode driver on OTG1's external ULPI PHY
/// leaves (issue #199): `GUSBCFG.PHYSEL` clear and nothing in `GCCFG` — the
/// embedded FS PHY's `PWRDWN` and V<sub>BUS</sub> comparators are not in the
/// path (RM0433 §57.14.4, §57.14.15). OTG1 attaches on the board's ULPI PHY;
/// OTG2, which has no ULPI port, does not.
#[test]
fn otg1_attaches_on_its_ulpi_phy_and_otg2_has_none() {
    use rsemu::bus::usb::{Speed, buses};
    for board in boards() {
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options.realize.media.insert("firmware", IDLE.to_vec());
        let usb1 = buses::open(&options.realize.hosts, "usb1", 1).expect("OTG1's bus");
        let usb2 = buses::open(&options.realize.hosts, "usb2", 1).expect("OTG2's bus");
        let registry = catalog::registry().expect("a registry");
        let mut m = rsemu::machine::build(board, &source(board, ""), &registry, &options)
            .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
        run_us(&mut m, 10);
        // USB1OTGHSEN | USB1OTGHSULPIEN, and OTG2's clock for the contrast.
        wr(&m, RCC_AHB1ENR, 0x0600_0000 | (1 << 27));
        for otg in [OTG1, OTG2] {
            wr(&m, otg + 0x0c, 0x4000_1410); // GUSBCFG: FDMOD, TRDT 5
            wr(&m, otg + 0x08, 1); // GAHBCFG: GINTMSK
            wr(&m, otg + 0x18, 0x803c_3818); // GINTMSK
            wr(&m, otg + 0x38, 0); // GCCFG
            wr(&m, otg + 0x800, 0); // DCFG
            wr(&m, otg + 0x804, 0); // DCTL
        }
        run_us(&mut m, 1);
        assert!(usb1.connected(0), "{board}: OTG1 is on the bus");
        assert!(!usb2.connected(0), "{board}: OTG2 has no ULPI PHY");
        // A host resets the port: the core sees it and enumerates at full
        // speed, the fabric's.
        usb1.reset_port(0);
        let gintsts = rd(&m, OTG1 + 0x14);
        assert_ne!(gintsts & (1 << 12), 0, "{board}: USBRST");
        assert_ne!(gintsts & (1 << 13), 0, "{board}: ENUMDNE");
        assert_eq!(usb1.speed(0), Some(Speed::Full), "{board}");
    }
}

/// A ULPI register read through `GPVNDCTL` (`0x34`): `NewRegReq` (bit 25)
/// with `RegAddr` (21:16), then poll `VStsDone` (bit 27) and take `RegData`.
fn ulpi_read(m: &Machine, otg: u64, address: u64) -> u64 {
    wr(m, otg + 0x34, (1 << 25) | (address << 16));
    let mut value = 0;
    for _ in 0..100 {
        value = rd(m, otg + 0x34);
        if value & (1 << 27) != 0 {
            return value & 0xff;
        }
    }
    panic!("{otg:#x}: GPVNDCTL never reported VStsDone ({value:#x})");
}

/// Firmware that waits for its PHY to see a session (issue #223) reads the
/// ULPI PHY's USB Interrupt Status (`0x13`, ULPI 1.1 §4.1.13) through
/// `GPVNDCTL` and connects once `SessValid` (bit 2) is set. OTG1's PHY,
/// with the board's host on the cable, reports it; OTG2 has no ULPI port
/// and its `GPVNDCTL` stays zero.
#[test]
fn otg1_reads_its_ulpi_phys_session_through_gpvndctl() {
    for board in boards() {
        let mut m = boot(board);
        run_us(&mut m, 10);
        wr(&m, RCC_AHB1ENR, 0x0600_0000 | (1 << 27));
        wr(&m, OTG1 + 0x0c, 0x4000_1410); // GUSBCFG: FDMOD, PHYSEL clear
        // The PHY identifies itself: Vendor ID low, then Product ID low.
        assert_eq!(ulpi_read(&m, OTG1, 0x00), 0x24, "{board}: vendor");
        assert_eq!(ulpi_read(&m, OTG1, 0x02), 0x07, "{board}: product");
        let status = ulpi_read(&m, OTG1, 0x13);
        assert_ne!(status & (1 << 2), 0, "{board}: SessValid ({status:#x})");
        assert_ne!(status & (1 << 1), 0, "{board}: VbusValid ({status:#x})");
        assert_eq!(status & (1 << 3), 0, "{board}: no SessEnd ({status:#x})");
        // A write and a read of the Scratch Register round-trip.
        wr(&m, OTG1 + 0x34, (1 << 25) | (1 << 22) | (0x16 << 16) | 0x5a);
        assert_eq!(ulpi_read(&m, OTG1, 0x16), 0x5a, "{board}: scratch");

        wr(&m, OTG2 + 0x34, (1 << 25) | (0x13 << 16));
        assert_eq!(rd(&m, OTG2 + 0x34), 0, "{board}: OTG2 has no PHY");
    }
}

/// `fpd.s`, `arm-none-eabi-as -mcpu=cortex-m7 -mfpu=fpv5-d16` linked at
/// 0x08000000: the double-precision FPU the H7 data sheets name (DS12110 /
/// DS12117 §3.3), used the way firmware built `-mfpu=fpv5-d16` uses it.
///
/// ```text
///         .word   0x20020000
///         .word   reset + 1
///         .word   fault + 1       @ NMI, HardFault, MemManage, BusFault,
///         ...                     @ UsageFault
/// reset:  ldr     r0, =0xe000ed88 @ CPACR: CP10 and CP11 full access
///         ldr     r1, [r0]
///         orr     r1, r1, #(0xf << 20)
///         str     r1, [r0]
///         dsb
///         isb
///         adr     r0, vals
///         vldr    d8, [r0]
///         vldr    d7, [r0, #8]
///         vadd.f64 d8, d8, d7     @ ee38 8b07
///         vsqrt.f64 d9, d8
///         ldr     r0, =0x24000000
///         vstr    d8, [r0]
///         vstr    d9, [r0, #8]
///         vmrs    r1, fpscr
///         str     r1, [r0, #16]
///         movs    r1, #1          @ done
///         str     r1, [r0, #20]
///         b       .
/// fault:  ldr     r0, =0x24000000
///         ldr     r1, =0xe000ed28 @ CFSR, where "done" would be
///         ldr     r1, [r1]
///         str     r1, [r0, #20]
///         b       .
///         .align  3
/// vals:   .double 1.5, 2.5
/// ```
const FPD: [u8; 128] = [
    0x00, 0x00, 0x02, 0x20, 0x21, 0x00, 0x00, 0x08, 0x5d, 0x00, 0x00, 0x08, 0x5d, 0x00, 0x00, 0x08,
    0x5d, 0x00, 0x00, 0x08, 0x5d, 0x00, 0x00, 0x08, 0x5d, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00,
    0x15, 0x48, 0x01, 0x68, 0x41, 0xf4, 0x70, 0x01, 0x01, 0x60, 0xbf, 0xf3, 0x4f, 0x8f, 0xbf, 0xf3,
    0x6f, 0x8f, 0x0d, 0xa0, 0x90, 0xed, 0x00, 0x8b, 0x90, 0xed, 0x02, 0x7b, 0x38, 0xee, 0x07, 0x8b,
    0xb1, 0xee, 0xc8, 0x9b, 0x4f, 0xf0, 0x10, 0x50, 0x80, 0xed, 0x00, 0x8b, 0x80, 0xed, 0x02, 0x9b,
    0xf1, 0xee, 0x10, 0x1a, 0x01, 0x61, 0x01, 0x21, 0x41, 0x61, 0xfe, 0xe7, 0x4f, 0xf0, 0x10, 0x50,
    0x06, 0x49, 0x09, 0x68, 0x41, 0x61, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf8, 0x3f,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x40, 0x88, 0xed, 0x00, 0xe0, 0x28, 0xed, 0x00, 0xe0,
];

#[test]
fn the_m7_runs_double_precision_without_a_usage_fault() {
    for board in boards() {
        let mut m = boot_media(board, "", &[("firmware", FPD.to_vec())]);
        // The program is a few dozen cycles, but on this board the core's
        // first instruction is about a millisecond of virtual time in.
        run_us(&mut m, 2000);
        let axi = 0x2400_0000;
        assert_eq!(
            rd(&m, axi + 20),
            1,
            "{board}: finished, not faulted (a fault leaves CFSR here)"
        );
        // 1.5 + 2.5 = 4.0, and its square root 2.0, both exact.
        assert_eq!((rd(&m, axi), rd(&m, axi + 4)), (0, 0x4010_0000), "{board}");
        assert_eq!(
            (rd(&m, axi + 8), rd(&m, axi + 12)),
            (0, 0x4000_0000),
            "{board}"
        );
        assert_eq!(rd(&m, axi + 16), 0, "{board}: FPSCR, nothing raised");
    }
}

/// TIM3 (`D2_APB1PERIPH_BASE` + 0x400) and its clock gate, `RCC_APB1LENR`
/// bit 1 (`TIM3EN`).
const TIM3: u64 = 0x4000_0400;
const RCC_APB1LENR: u64 = RCC + 0xe8;

#[test]
fn a_pwm_on_an_unwired_pin_with_its_interrupts_off_ends_no_rounds() {
    // Foundation Passport's firmware leaves TIM3 running PWM on channel 4
    // at a 20-tick period, `DIER` = 0, with nothing wired to the pin: every
    // compare match and every overflow ended a scheduler round, one every
    // ten core cycles (rsemu#219). Nothing outside the registers changes at
    // either, so neither is an event, and the counter is still exact when
    // read.
    for board in boards() {
        let mut m = boot(board);
        run_us(&mut m, 10);
        set(&m, RCC_APB1LENR, 1 << 1);
        wr(&m, TIM3 + 0x2c, 19); // ARR
        wr(&m, TIM3 + 0x40, 10); // CCR4
        wr(&m, TIM3 + 0x1c, (0b110 << 12) | (1 << 11)); // CCMR2: OC4M = PWM1, OC4PE
        wr(&m, TIM3 + 0x20, 1 << 12); // CCER: CC4E
        wr(&m, TIM3 + 0x14, 1); // EGR: UG
        wr(&m, TIM3, 1); // CR1: CEN
        let until = GlobalTime::from_nanos(m.now().as_nanos() + 1_000_000);
        let mut rounds = 0;
        while m.now() < until {
            m.run_quantum().expect("it runs");
            rounds += 1;
        }
        // 64 MHz out of reset: 3 200 periods in the millisecond, two edges
        // each.
        assert!(rounds < 100, "{board}: {rounds} rounds in a millisecond");
        // UIF and CC4IF, set by the periods that went by unwatched.
        assert_eq!(rd(&m, TIM3 + 0x10) & 0x11, 0x11, "{board}: SR");
        let cnt = rd(&m, TIM3 + 0x24);
        assert!(cnt <= 19, "{board}: CNT {cnt} stays within ARR");
    }
}
