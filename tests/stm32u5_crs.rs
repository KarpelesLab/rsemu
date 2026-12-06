//! The clock recovery system on the STM32U585 boards.
//!
//! RM0456 Rev 7 §2.3 puts CRS at `0x4000_6000` (Secure alias `0x5000_6000`;
//! `CRS_BASE_NS`/`CRS_BASE_S` in `stm32u585xx.h`), clocked and reset by bit 24
//! of `RCC_APB1ENR1`/`RCC_APB1RSTR1`, and on a `TZEN = 1` part GTZC1 gates it
//! at `SECCFGR1`/`PRIVCFGR1` bit 15 (`GTZC_CFGR1_CRS_Pos`). Firmware that
//! clocks USB from HSI48 writes `CRS_CFGR` during its USB start; with
//! nothing at the address that was a precise bus fault.

#![cfg(any(feature = "machine-stm32u585", feature = "machine-stm32u585-tz"))]

use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const RCC: u64 = 0x4602_0c00;
const RCC_APB1RSTR1: u64 = RCC + 0x74;
const RCC_APB1ENR1: u64 = RCC + 0x9c;
const CRSEN: u64 = 1 << 24;
const CRS_NS: u64 = 0x4000_6000;
const CRS_S: u64 = 0x5000_6000;
const CR: u64 = 0x00;
const CFGR: u64 = 0x04;

fn boot(board: &str) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", vec![0u8; 8]);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn read(m: &Machine, addr: u64, attrs: MemAttrs) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, attrs)
        .ok()
}

fn write(m: &Machine, addr: u64, value: u64, attrs: MemAttrs) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, attrs)
        .unwrap_or_else(|e| panic!("a write to {addr:#x}: {e:?}"));
}

/// A Secure, privileged, ordinary access: what a Secure boot image makes.
#[cfg(feature = "machine-stm32u585-tz")]
const SECURE: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
/// A Non-secure, privileged one.
const NON_SECURE: MemAttrs = MemAttrs::DEFAULT.with_privileged(true);

/// The block answers at `base`, gated by `RCC_APB1ENR1.CRSEN` and reset by
/// `RCC_APB1RSTR1.CRSRST`, with the U5's 7-bit `TRIM` resetting to 64.
fn crs_is_placed(m: &Machine, base: u64, attrs: MemAttrs) {
    assert_eq!(
        read(m, base + CR, attrs),
        Some(0),
        "CRS answers at {base:#x}, reading zero while unclocked"
    );
    write(m, RCC_APB1ENR1, CRSEN, attrs);
    assert_eq!(
        read(m, base + CR, attrs),
        Some(0x0000_4000),
        "CR's reset value"
    );
    write(m, base + CFGR, 0x2022_bb7e, attrs);
    assert_eq!(read(m, base + CFGR, attrs), Some(0x2022_bb7e));
    write(m, RCC_APB1RSTR1, CRSEN, attrs);
    write(m, RCC_APB1RSTR1, 0, attrs);
    assert_eq!(
        read(m, base + CFGR, attrs),
        Some(0x2022_bb7f),
        "CRSRST puts CFGR back"
    );
}

#[cfg(feature = "machine-stm32u585")]
#[test]
fn the_u585_places_crs_on_apb1_with_its_rcc_bits() {
    let m = boot("stm32u585");
    crs_is_placed(&m, CRS_NS, NON_SECURE);
    assert_eq!(
        read(&m, CRS_S, MemAttrs::DEBUG),
        None,
        "TZEN = 0: no Secure alias"
    );
}

#[cfg(feature = "machine-stm32u585-tz")]
#[test]
fn the_u585_tz_places_crs_at_both_aliases_behind_gtzc1() {
    const GTZC1_TZSC_SECCFGR1: u64 = 0x4003_2400 + 0x10;
    const GTZC1_TZIC_SR1: u64 = 0x4003_2800 + 0x10;
    const CRS_BIT: u64 = 1 << 15;

    let m = boot("stm32u585-tz");
    // `CRS_CFGR` through the Secure alias, as the firmware in the report
    // wrote it (`BFAR = 0x50006004`).
    crs_is_placed(&m, CRS_S, SECURE);
    write(&m, CRS_S + CFGR, 0x0001_0000, SECURE);
    // One block behind two aliases; out of reset GTZC1 leaves it Non-secure.
    assert_eq!(read(&m, CRS_NS + CFGR, NON_SECURE), Some(0x0001_0000));

    // Made Secure in the TZSC, a Non-secure access reads zero, is ignored,
    // and raises the TZIC flag at the same bit.
    write(&m, GTZC1_TZSC_SECCFGR1, CRS_BIT, SECURE);
    assert_eq!(read(&m, CRS_NS + CFGR, NON_SECURE), Some(0));
    write(&m, CRS_NS + CFGR, 0x0002_0000, NON_SECURE);
    assert_eq!(read(&m, CRS_S + CFGR, SECURE), Some(0x0001_0000));
    assert_eq!(
        read(&m, GTZC1_TZIC_SR1, MemAttrs::DEBUG).map(|v| v & CRS_BIT),
        Some(CRS_BIT)
    );
}
