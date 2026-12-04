//! An FT6x06's touches, through the record/replay seam and nowhere else
//! (`ROADMAP.md` §4.5; `CLAUDE.md`, determinism).
//!
//! The same three claims `tests/keypad_replay.rs` makes for a keypad:
//!
//! 1. **Touching changes the run.** A tap produces reports — `TD_STATUS` 1 with
//!    a press-down flag, then 0 with a lift-up — and `/INT` pulses that land in
//!    the machine's state.
//! 2. **A recorded tap replays at the same virtual instant.** Out through the
//!    file format and back, a fresh machine driven only by the recording sees
//!    the same reports on the same slices and ends on the same state hash.
//! 3. **A board whose touch port has no channel refuses to build.**
//!
//! The board has no processor: nothing here needs one to read the reports,
//! the test reads the register file through the host object, and a
//! `wire.level-to-edge` on `/INT` makes the pulses architectural state.

#![cfg(feature = "dev-ft6x06")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::hosts::HostObjects;
use rsemu::core::record::{InputLog, Recorder};
use rsemu::dev::ft6x06::{DEFAULT_TOUCH_PORT, Panel, event, reg, touch};
use rsemu::machine::{BuildOptions, Machine, catalog};

/// A touch controller on a 1 MHz domain, reporting every 16 ms.
const BOARD: &str = r#"
machine "touch" {
  osc clk = 1000000 Hz
  space mem { width = 16, unassigned = read-as-ones }
  object wram "ram" { size = 1K }
  object tp   "focaltech.ft6x06" { clock = clk, clock-hz = 1000000 }
  object irq  "wire.level-to-edge" { edge = "falling" }
  map mem 0x0000 size 1K = wram
  wire tp.int -> irq.in
}
"#;

/// Each slice of a run: shorter than a report period, so a press and its
/// report fall on different slices.
const SLICE: GlobalTime = GlobalTime::from_nanos(10_000_000);

fn build(hosts: &Arc<HostObjects>) -> Machine {
    let mut options = BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    options.realize.hosts = Arc::clone(hosts);
    let registry = catalog::registry().expect("this build's registry");
    match rsemu::machine::build("touch.machine", BOARD, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("the touch board does not realize: {e}"),
    }
}

/// The board, with its touch port registered as a record/replay channel.
fn board(recorder: &Arc<Recorder>) -> (Machine, Arc<Panel>) {
    let hosts = Arc::new(HostObjects::new());
    let panel = touch::open(&hosts, DEFAULT_TOUCH_PORT).expect("a panel before the build");
    recorder
        .register(touch::channel(DEFAULT_TOUCH_PORT), touch::sink(&panel))
        .expect("a fresh recorder takes channels");
    let mut machine = build(&hosts);
    machine
        .set_recorder(Arc::clone(recorder))
        .expect("the board runs deterministically");
    machine.reset(ResetKind::Cold);
    machine.sweep();
    (machine, panel)
}

/// What the host reads after each slice: `TD_STATUS`, `P1_XH`, `P1_XL`.
type Seen = (u8, u8, u8);

/// Run in slices, posting `taps[i]` before slice `i`.
fn drive(
    machine: &mut Machine,
    panel: &Panel,
    recorder: &Recorder,
    taps: &[Vec<u8>],
) -> (u64, Vec<Seen>) {
    let channel = touch::channel(DEFAULT_TOUCH_PORT);
    let mut seen = Vec::with_capacity(taps.len());
    for tap in taps {
        if !tap.is_empty() {
            recorder.post(&channel, tap).expect("a registered channel");
        }
        machine.run_for(SLICE).expect("a deterministic run");
        seen.push((
            panel.register(reg::TD_STATUS),
            panel.register(reg::P1_XH),
            panel.register(reg::P1_XH + 1),
        ));
    }
    (
        machine.state_hash().expect("deterministic mode hashes"),
        seen,
    )
}

/// A tap at (120, 80): down on slice 1, up on slice 4.
fn script() -> Vec<Vec<u8>> {
    let mut s = vec![Vec::new(); 8];
    s[1] = touch::movement(0, true, 120, 80).to_vec();
    s[4] = touch::movement(0, false, 120, 80).to_vec();
    s
}

#[test]
fn a_tap_reports_a_press_then_a_lift_and_changes_the_run() {
    let recorder = Arc::new(Recorder::recording());
    let (mut quiet, quiet_panel) = board(&recorder);
    let (silent, silent_seen) = drive(&mut quiet, &quiet_panel, &recorder, &vec![Vec::new(); 8]);
    assert!(
        silent_seen.iter().all(|s| s.0 == 0 && s.1 == 0xff),
        "nobody touched, so nothing was reported: {silent_seen:?}"
    );

    let recorder = Arc::new(Recorder::recording());
    let (mut machine, panel) = board(&recorder);
    let (hash, seen) = drive(&mut machine, &panel, &recorder, &script());
    let flag = |s: &Seen| s.1 >> 6;
    // Posted before slice 1 (t = 10 ms): the first scan is at 16 ms.
    assert_eq!(
        (seen[1].0, flag(&seen[1])),
        (1, event::PRESS_DOWN),
        "{seen:?}"
    );
    assert_eq!(seen[1].2, 120, "X");
    assert_eq!(seen[2], seen[1], "no scan between 20 and 30 ms");
    assert_eq!(
        (seen[3].0, flag(&seen[3])),
        (1, event::CONTACT),
        "the scan at 32 ms"
    );
    // Lifted before slice 4 (t = 40 ms): the scan at 48 ms reports it.
    assert_eq!((seen[4].0, flag(&seen[4])), (0, event::LIFT_UP), "{seen:?}");
    assert_eq!(seen[7], seen[4], "and then nothing more");
    assert_ne!(hash, silent, "the pulses are in the machine's state");
    assert_eq!(recorder.log().len(), 2);
}

#[test]
fn a_recorded_tap_replays_at_the_same_virtual_instant() {
    let recorder = Arc::new(Recorder::recording());
    let (mut machine, panel) = board(&recorder);
    let (recorded, recorded_seen) = drive(&mut machine, &panel, &recorder, &script());
    let recorded_at = machine.now();

    let bytes = recorder.log().encode().expect("a recording encodes");
    let log = InputLog::decode(&bytes).expect("and decodes");
    assert_eq!(log.events()[0].channel.to_string(), "touch:touch");
    assert_eq!(log.events()[0].payload.len(), touch::RECORD_BYTES);
    let instants: Vec<GlobalTime> = log.events().iter().map(|e| e.at).collect();

    let replay = Arc::new(Recorder::replaying(log));
    let (mut replayed, replayed_panel) = board(&replay);
    let (hash, seen) = drive(
        &mut replayed,
        &replayed_panel,
        &replay,
        &vec![Vec::new(); 8],
    );

    assert_eq!(replay.cursor(), 2, "both movements were delivered");
    assert_eq!(
        replay
            .log()
            .events()
            .iter()
            .map(|e| e.at)
            .collect::<Vec<_>>(),
        instants,
        "at the instants they were recorded at"
    );
    assert_eq!(seen, recorded_seen, "the same reports on the same slices");
    assert_eq!(replayed.now(), recorded_at);
    assert_eq!(hash, recorded, "the same machine, bit for bit");
}

#[test]
fn a_board_whose_touch_port_has_no_channel_refuses_to_build() {
    let recorder = Arc::new(Recorder::recording());
    let hosts = Arc::new(HostObjects::new());
    hosts.seal(Arc::clone(&recorder)).expect("an empty table");
    let mut options = BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    options.realize.hosts = hosts;
    let registry = catalog::registry().expect("this build's registry");
    let err = rsemu::machine::build("touch.machine", BOARD, &registry, &options)
        .expect_err("the touch port has no channel");
    let text = format!("{err}");
    assert!(text.contains("touch:touch"), "the refusal names it: {text}");
}
