//! The DCMI on the `stm32h743`/`stm32h753` boards: placed, gated, on its
//! vector and fed by a spliced-in OVM7690 — Passport's camera on Passport's
//! part. A bus master (this test) enables the clock and the interface, and
//! the sensor's frames raise `VSYNC` and `LINE`; with the gate shut the block
//! reads zero.

#![cfg(all(feature = "machine-stm32h743", feature = "dev-stm32-dcmi"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const SENSOR: &str = r#"
  object cam "camera.sensor" { model = "ovm7690", port = "dvp0" }
"#;

/// `D2_AHB2PERIPH_BASE`, where `DCMI_BASE` is (`stm32h743xx.h`).
const DCMI: u64 = 0x4802_0000;
/// `RCC_AHB2ENR` (RM0433 §8.7.40), bit 0 `DCMIEN`.
const RCC_AHB2ENR: u64 = 0x5802_4400 + 0xdc;

fn boot(name: &str) -> Machine {
    let entry = catalog::machine(name).expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    let source = format!("{}{SENSOR}{}", &entry.source[..end], &entry.source[end..]);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    // An image that only spins: the test drives the bus itself.
    let mut image = vec![0u8; 0x200];
    image[0..4].copy_from_slice(&0x2000_1000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..0x102].copy_from_slice(&0xe7feu16.to_le_bytes());
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{name} with a camera does not realize: {e}"));
    m.reset(ResetKind::Cold);
    m
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .unwrap()
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap()
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .unwrap()
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap();
}

#[test]
fn the_h7_dcmi_is_gated_and_sees_frames_once_enabled() {
    // The H753 is its own feature on top of the H743's; a build with only
    // `machine-stm32h743` ships just the one board.
    let names: &[&str] = if cfg!(feature = "machine-stm32h753") {
        &["stm32h743", "stm32h753"]
    } else {
        &["stm32h743"]
    };
    for &name in names {
        let mut m = boot(name);
        wr(&m, DCMI + 0x0c, 0x18);
        assert_eq!(
            rd(&m, DCMI + 0x0c),
            0,
            "{name}: gated, the block reads zero"
        );
        wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1);
        // ENABLE, with VSPOL for an OmniVision VSYNC that is high in blanking;
        // the F7/H7's LSM bit is kept.
        wr(&m, DCMI, (1 << 14) | (1 << 7) | (1 << 19));
        assert_eq!(rd(&m, DCMI), (1 << 14) | (1 << 7) | (1 << 19), "{name}");
        m.run_for(GlobalTime::from_nanos(60_000_000)).unwrap();
        let ris = rd(&m, DCMI + 0x08);
        assert_eq!(ris & 0x18, 0x18, "{name}: VSYNC and LINE, RIS = {ris:#x}");
    }
}
