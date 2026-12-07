use super::*;
use crate::core::props::Props;
use crate::dev::keypad::Keypad;

fn keypad(layout: &str, cols: u64) -> Keypad {
    Keypad::new(
        &Props::new()
            .with("rows", 1u64)
            .with("cols", cols)
            .with("layout", layout),
    )
    .expect("a keypad")
}

#[test]
fn a_joystick_hat_is_played_with_the_arrows_return_and_digits() {
    let pad = keypad("up,down,left,right,press,key1,key2,key3", 8);
    let sink = KeypadSink::new(Arc::clone(pad.keys()));
    for (keysym, name) in [
        (0xff52, "up"),
        (0xff54, "down"),
        (0xff51, "left"),
        (0xff53, "right"),
        (0xff0d, "press"),
        (0x31, "key1"),
        (0xffbf, "key2"),
        (0x33, "key3"),
    ] {
        let index = pad.keys().index_of(name).expect(name);
        sink.deliver(InputEvent::Key {
            keysym: Keysym(keysym),
            down: true,
        });
        assert!(pad.keys().pressed(index), "{name} held");
        sink.deliver(InputEvent::Key {
            keysym: Keysym(keysym),
            down: false,
        });
        assert!(!pad.keys().pressed(index), "{name} released");
    }
}

#[test]
fn a_labelled_keypad_is_typed_on_and_unknown_keys_are_dropped() {
    let pad = keypad("1,#,A", 3);
    let sink = KeypadSink::new(Arc::clone(pad.keys()));
    sink.deliver(InputEvent::Key {
        keysym: Keysym(0x61), // a, which the keypad calls A
        down: true,
    });
    sink.deliver(InputEvent::Key {
        keysym: Keysym(0x23),
        down: true,
    });
    sink.deliver(InputEvent::Key {
        keysym: Keysym(0x7a), // z: no such key
        down: true,
    });
    let held: Vec<bool> = (0..3).map(|i| pad.keys().pressed(i)).collect();
    assert_eq!(held, [false, true, true]);
}
