use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A pad with its two input pins driven directly, which is what the wire
/// graph does on a board.
struct Port {
    pad: Arc<Pad>,
}

impl Port {
    fn new() -> Port {
        Port {
            pad: Arc::new(Pad::new()),
        }
    }

    fn load(&self, high: bool) {
        self.pad.set_load(high);
    }

    fn clock(&self, high: bool) {
        self.pad.set_clock(high);
    }

    /// Pin 6 as the machine sees it: low when the pad pulls it.
    fn fire_low(&self) -> bool {
        self.pad.state.lock().pins()[4]
    }

    /// Pin 9 as the machine sees it.
    fn data_low(&self) -> bool {
        self.pad.state.lock().pins()[5]
    }

    /// Take the bit pin 9 is presenting, then clock the register on.
    ///
    /// The line rests high — the port's pull-up has it — so a reader
    /// pulls it low and lets it rise, and the rise is the shift.
    fn shift_in(&self) -> bool {
        let bit = !self.data_low();
        self.clock(false);
        self.clock(true);
        bit
    }
}

/// Held still, the pad is a two-button joystick and nothing else.
#[test]
fn with_pin_five_high_it_is_an_ordinary_joystick() {
    let p = Port::new();
    assert!(!p.fire_low());
    assert!(!p.data_low());
    p.pad.report(buttons::RED);
    assert!(p.fire_low(), "pin 6 is the red button");
    assert!(!p.data_low());
    p.pad.report(buttons::BLUE);
    assert!(!p.fire_low());
    assert!(p.data_low(), "pin 9 is the blue button");
}

/// The four directions are switches to ground on pins 1 to 4, and they do
/// not care about pin 5 at all.
#[test]
fn the_directions_are_four_switches() {
    let p = Port::new();
    for (bit, pin) in [
        (buttons::UP, 0),
        (buttons::DOWN, 1),
        (buttons::LEFT, 2),
        (buttons::RIGHT, 3),
    ] {
        p.pad.report(bit);
        let pins = p.pad.state.lock().pins();
        for (i, low) in pins.iter().enumerate().take(4) {
            assert_eq!(*low, i == pin, "button {bit:#x}, pin {i}");
        }
    }
    p.pad.report(buttons::UP);
    p.load(false);
    assert!(p.pad.state.lock().pins()[0], "still a switch when latched");
}

/// Pin 5 low latches, the pad lets go of pin 6, and the seven buttons
/// come out of pin 9 in order, active low, followed by a one and then
/// zeros for ever.
#[test]
fn latching_clocks_the_other_seven_buttons_out_of_pin_nine() {
    let p = Port::new();
    p.pad.report(buttons::YELLOW | buttons::PLAY | buttons::RED);
    p.load(false);
    assert!(!p.fire_low(), "the pad lets the machine have the clock");

    // Blue, red, yellow, green, forward, reverse, play — a pressed button
    // reads low, which is a `false` here.
    let want = [true, false, false, true, true, true, false];
    for (i, expect) in want.iter().enumerate() {
        assert_eq!(p.shift_in(), *expect, "bit {i}");
    }
    // The marker, then the permanent low that says this is a pad.
    assert!(p.shift_in(), "the eighth bit is a one");
    for i in 0..24 {
        assert!(!p.shift_in(), "clock {} past the marker", i + 9);
    }
}

/// A button pressed after the latch does not move the bits already in the
/// register, which is what a parallel load means.
#[test]
fn the_register_holds_what_it_latched() {
    let p = Port::new();
    p.pad.report(0);
    p.load(false);
    p.pad.report(buttons::ALL);
    for i in 0..7 {
        assert!(
            p.shift_in(),
            "bit {i} is what was latched, not what is held"
        );
    }
}

/// Letting pin 5 go puts the two buttons back on the two pins.
#[test]
fn releasing_pin_five_makes_it_a_joystick_again() {
    let p = Port::new();
    p.pad.report(buttons::RED | buttons::BLUE);
    p.load(false);
    let _ = p.shift_in();
    p.load(true);
    assert!(p.fire_low());
    assert!(p.data_low());
}

/// Only a *rising* edge shifts, and only while pin 5 is low.
#[test]
fn a_clock_with_pin_five_high_shifts_nothing() {
    let p = Port::new();
    p.pad.report(0);
    p.load(false);
    let before = p.pad.shift();
    p.load(true);
    for _ in 0..4 {
        p.clock(false);
        p.clock(true);
    }
    assert_eq!(p.pad.shift(), before);
}

fn snapshot(d: &Cd32Pad) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("pad", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pad", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_and_resumes_identically() {
    let saved = Cd32Pad::with(Arc::new(Pad::new()));
    saved.pad.report(buttons::GREEN | buttons::REVERSE);
    saved.pad.set_load(false);
    for _ in 0..2 {
        saved.pad.set_clock(false);
        saved.pad.set_clock(true);
    }

    let bytes = snapshot(&saved);
    let restored = Cd32Pad::with(Arc::new(Pad::new()));
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pad", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&restored), bytes);

    // And the rest of the register comes out the same on both.
    for _ in 0..6 {
        for pad in [&saved.pad, &restored.pad] {
            pad.set_clock(false);
            pad.set_clock(true);
        }
        assert_eq!(saved.pad.shift(), restored.pad.shift());
    }
    assert_eq!(snapshot(&restored), snapshot(&saved));
}

/// A button this pad does not have cannot be true, so a snapshot carrying
/// one is refused rather than masked.
#[test]
fn a_button_this_pad_does_not_have_is_refused_on_load() {
    let mut shape = MachineShape::new();
    shape.add_device("pad", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pad", CLASS_NAME, STATE_VERSION).unwrap();
        chunk.write_u16(0xFFFF).unwrap();
        chunk.write_bool(true).unwrap();
        chunk.write_bool(true).unwrap();
        chunk.write_u16(0).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pad", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let pad = Cd32Pad::with(Arc::new(Pad::new()));
    assert!(Device::load(&pad, &mut chunk.reader()).is_err());
}

/// A report the host sends is the mask and nothing else.
#[test]
fn a_report_holds_exactly_what_it_names() {
    let pad = Pad::new();
    pad.report(0xFFFF);
    assert_eq!(pad.held(), buttons::ALL);
    pad.report(buttons::PLAY);
    assert_eq!(pad.held(), buttons::PLAY);
}

/// The recorded payload is the mask, little endian, and the sink puts it
/// back.
#[test]
fn a_recorded_report_replays() {
    let pad = Arc::new(Pad::new());
    let sink = pads::sink(&pad);
    sink.deliver(&pads::encode(buttons::RED | buttons::PLAY));
    assert_eq!(pad.held(), buttons::RED | buttons::PLAY);
}
