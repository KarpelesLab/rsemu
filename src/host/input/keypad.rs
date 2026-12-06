//! A person's keyboard, as a board's own buttons receive it.
//!
//! [`KeypadSink`] presses the keys of a `keypad.matrix` by **name** — the names
//! its `layout` property gives them — so whatever buttons a board has, a host
//! key reaches the one it is labelled like. It delivers straight into the
//! keypad's host object, downstream of the frontend's own `input:` channel,
//! for the reason `input::amiga` gives: the event was recorded when the
//! frontend posted it, and posting it again on the keypad's channel would
//! record it twice.
//!
//! # Which host key is which button
//!
//! A host convention, not a hardware fact, which is why it lives in `host/`:
//!
//! | Host key | Button names tried, in order |
//! | --- | --- |
//! | the arrow keys | `up`, `down`, `left`, `right` |
//! | Return, keypad Enter, the space bar | `press`, `enter`, `ok` |
//! | F1–F4 | `key1`–`key4` |
//! | `1`–`4` | `1`–`4`, then `key1`–`key4` |
//! | any other printable key | the character itself (`5`, `#`, `A`; a letter is tried as typed, then upper case) |
//!
//! The first name the keypad has wins; a key no name matches is dropped. So a
//! membrane keypad labelled `0`–`9`, `*`, `#`, `A`–`D` is typed on directly,
//! and a joystick HAT whose layout says `up,down,left,right,press,key1,key2,key3`
//! is played with the arrows, Return and `1`–`3`.

use alloc::sync::Arc;
use alloc::vec::Vec;

use super::{InputEvent, InputSink, Keysym};
use crate::dev::keypad::Keys;

/// The button names a host key stands for, most specific first.
#[must_use]
pub fn names_for(keysym: Keysym) -> Vec<alloc::string::String> {
    use alloc::string::{String, ToString};
    let fixed: &[&str] = match keysym.0 {
        0xff52 => &["up"],
        0xff54 => &["down"],
        0xff51 => &["left"],
        0xff53 => &["right"],
        0xff0d | 0xff8d | 0x20 => &["press", "enter", "ok"],
        0xffbe => &["key1"],
        0xffbf => &["key2"],
        0xffc0 => &["key3"],
        0xffc1 => &["key4"],
        0x31 => &["1", "key1"],
        0x32 => &["2", "key2"],
        0x33 => &["3", "key3"],
        0x34 => &["4", "key4"],
        _ => &[],
    };
    if !fixed.is_empty() {
        return fixed.iter().map(|s| s.to_string()).collect();
    }
    // Printable Latin-1: the keysym is the character (X11 keysym encoding).
    match char::from_u32(keysym.0) {
        Some(c) if (0x21..=0x7e).contains(&keysym.0) => {
            let mut out = alloc::vec![String::from(c)];
            if c.is_ascii_lowercase() {
                out.push(String::from(c.to_ascii_uppercase()));
            }
            out
        }
        _ => Vec::new(),
    }
}

/// An [`InputSink`] that presses a `keypad.matrix`'s keys by name.
#[derive(Debug)]
pub struct KeypadSink {
    keys: Arc<Keys>,
}

impl KeypadSink {
    /// Press the keys of `keys`.
    #[must_use]
    pub fn new(keys: Arc<Keys>) -> KeypadSink {
        KeypadSink { keys }
    }

    /// Press the keys of the first keypad this build opened, if it has one.
    #[must_use]
    pub fn open(hosts: &crate::core::hosts::HostObjects) -> Option<KeypadSink> {
        use crate::dev::keypad::keys;
        let name = keys::names(hosts).into_iter().next()?;
        let keys = keys::get(hosts, &name).ok().flatten()?;
        Some(KeypadSink::new(keys))
    }
}

impl InputSink for KeypadSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Key { keysym, down } = event else {
            return;
        };
        for name in names_for(keysym) {
            if self.keys.press(&name, down) {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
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
}
