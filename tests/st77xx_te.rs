//! An ST7789's tearing-effect pin on a board, timed by the clock domain the
//! machine file gives it (issue #99; ST7789VW datasheet §8.15, §9.2.18).
//!
//! The unit tests in `src/dev/sitronix/st77xx/tests.rs` walk the frame clock
//! by hand. These check what only a machine can: that `te = true`, or a
//! `clock = …` with `te` unset, is what registers the part with the
//! scheduler, that a run then pulses `te` at the
//! `FRCTRL2` rate in virtual time with nobody advancing it by hand, and that the
//! descriptions which cannot mean anything are refused when the board is built.
//!
//! The board has no processor: the commands are written through the address
//! space the `i8080` region is mapped into, which is how a CPU's FMC reaches it.

#![cfg(feature = "dev-st77xx")]

use std::sync::{Arc, Mutex};

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::Level;
use rsemu::dev::sitronix::st77xx::{FRCTRL2, SLPOUT, St77xx, TEON};
use rsemu::machine::realize::Instance;
use rsemu::machine::{BuildOptions, Machine, catalog};

/// An ST7789 on the 8080 bus with `D/CX` on address bit 0, on a domain of its
/// own at the 10 MHz the frame-rate formula is written in, and `te` wired to
/// an edge detector as a board would wire it to an EXTI line.
const BOARD: &str = r#"
machine "tft-te" {
  osc lcdclk = 10000000 Hz
  space mem { width = 32 }
  object tft  "sitronix.st77xx" { clock = lcdclk, interface = "i8080-8", dcx-bit = 0 }
  object tear "wire.level-to-edge" { edge = "rising" }
  map mem 0 size 2 = tft.i8080
  wire tft.te -> tear.in
}
"#;

/// Build `source`, keeping a handle on the panel it constructs.
fn build(source: &str) -> Result<(Machine, Arc<St77xx>), String> {
    let captured: Arc<Mutex<Option<Arc<St77xx>>>> = Arc::new(Mutex::new(None));
    let mut options = BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    let keep = Arc::clone(&captured);
    options.bindings.replace(
        "sitronix.st77xx",
        move |props| -> rsemu::Result<Arc<dyn Instance>> {
            let tft = Arc::new(St77xx::new(props)?);
            *keep.lock().unwrap() = Some(Arc::clone(&tft));
            Ok(tft)
        },
    );
    let registry = catalog::registry().expect("this build's registry");
    let machine = rsemu::machine::build("tft-te.machine", source, &registry, &options)
        .map_err(|e| e.to_string())?;
    let tft = captured
        .lock()
        .unwrap()
        .take()
        .expect("the board has a panel");
    Ok((machine, tft))
}

/// One strobe: offset 0 is `D/CX` low, a command; offset 1 a parameter.
fn strobe(m: &Machine, dcx: bool, byte: u8) {
    m.space("mem")
        .expect("the memory space")
        .write(
            u64::from(dcx),
            Width::U8,
            u64::from(byte),
            MemAttrs::DEFAULT,
        )
        .unwrap_or_else(|e| panic!("strobe: {e:?}"));
}

/// Run a virtual second in 100 µs slices, sampling `te` after each, and
/// count the rising samples. A porch is over a millisecond wide, so no pulse
/// falls between two samples.
fn rises_in_a_second(m: &mut Machine, tft: &St77xx) -> usize {
    let mut rises = 0;
    let mut last = tft.te();
    for _ in 0..10_000 {
        m.run_for(GlobalTime::from_nanos(100_000)).expect("a run");
        let now = tft.te();
        if last == Level::Low && now == Level::High {
            rises += 1;
        }
        last = now;
    }
    rises
}

#[test]
fn a_clocked_board_pulses_te_at_the_frctrl2_rate_in_virtual_time() {
    let (mut m, tft) = build(BOARD).unwrap_or_else(|e| panic!("the board: {e}"));
    assert!(
        m.device("tft").expect("the panel").device().is_lazy(),
        "`clock = …` registers the part with the scheduler"
    );
    // Asleep from power-on: no frame clock, `te` low (§8.15.1).
    assert_eq!(rises_in_a_second(&mut m, &tft), 0);

    strobe(&m, false, SLPOUT);
    strobe(&m, false, TEON);
    strobe(&m, true, 0x00);
    strobe(&m, false, FRCTRL2);
    strobe(&m, true, 0x0f);
    let at_60 = rises_in_a_second(&mut m, &tft);
    assert!(
        (59..=61).contains(&at_60),
        "60 ± 1 a second at 0Fh, got {at_60}"
    );

    // §9.2.18: 1Fh is 39 Hz.
    strobe(&m, false, FRCTRL2);
    strobe(&m, true, 0x1f);
    let at_39 = rises_in_a_second(&mut m, &tft);
    assert!(
        (38..=40).contains(&at_39),
        "39 ± 1 a second at 1Fh, got {at_39}"
    );
}

#[test]
fn a_board_without_a_clock_keeps_the_part_it_had() {
    let unclocked = BOARD
        .replace("clock = lcdclk, ", "")
        .replace("  wire tft.te -> tear.in\n", "");
    let (mut m, tft) = build(&unclocked).unwrap_or_else(|e| panic!("the board: {e}"));
    assert!(!m.device("tft").expect("the panel").device().is_lazy());
    strobe(&m, false, SLPOUT);
    strobe(&m, false, TEON);
    strobe(&m, true, 0x00);
    assert_eq!(rises_in_a_second(&mut m, &tft), 0);
    assert_eq!(tft.registers().tearing, Some(0x00), "still recorded");
}

#[test]
fn descriptions_that_cannot_pulse_are_refused() {
    // `te` with nothing to time it.
    let no_clock = BOARD.replace("clock = lcdclk, ", "");
    let err = build(&no_clock).expect_err("refused");
    assert!(err.contains("te"), "{err}");
    // A rate for a domain that is not there.
    let rate_only = BOARD
        .replace("clock = lcdclk, ", "clock-hz = 10000000, ")
        .replace("  wire tft.te -> tear.in\n", "");
    let err = build(&rate_only).expect_err("refused");
    assert!(err.contains("clock-hz"), "{err}");
    // An ST7735 times its frames through other registers.
    let st7735 = BOARD
        .replace("interface = ", "variant = \"st7735\", interface = ")
        .replace("  wire tft.te -> tear.in\n", "");
    let err = build(&st7735).expect_err("refused");
    assert!(err.contains("ST7735"), "{err}");
}

#[test]
fn te_spelled_out_matches_the_clock_alone_and_te_false_keeps_it_dark() {
    let explicit = BOARD.replace("clock = lcdclk, ", "clock = lcdclk, te = true, ");
    let (mut m, tft) = build(&explicit).unwrap_or_else(|e| panic!("the board: {e}"));
    assert!(m.device("tft").expect("the panel").device().is_lazy());
    strobe(&m, false, SLPOUT);
    strobe(&m, false, TEON);
    strobe(&m, true, 0x00);
    let rises = rises_in_a_second(&mut m, &tft);
    assert!((59..=61).contains(&rises), "{rises}");

    // `te = false` on a clocked part: no scan, and wiring `te` is refused.
    let dark = BOARD.replace("clock = lcdclk, ", "clock = lcdclk, te = false, ");
    let err = build(&dark).expect_err("refused");
    assert!(err.contains("te"), "{err}");
    let dark = dark.replace("  wire tft.te -> tear.in\n", "");
    let (m, _) = build(&dark).unwrap_or_else(|e| panic!("the board: {e}"));
    assert!(!m.device("tft").expect("the panel").device().is_lazy());

    // `te = true` with nothing to time it.
    let unclocked = BOARD.replace("clock = lcdclk, ", "te = true, ");
    let err = build(&unclocked).expect_err("refused");
    assert!(err.contains("clock"), "{err}");
}
