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
//!
//! The same names reach the keys a board lays over an STM32 touch sensing
//! controller's electrodes (`host::input::tsc`), which is why [`names_for`]
//! is here whichever of the two a build has.

#[cfg(feature = "dev-keypad-matrix")]
use alloc::sync::Arc;
use alloc::vec::Vec;

#[cfg(feature = "dev-keypad-matrix")]
use crate::dev::keypad::Keys;
use crate::host::input::Keysym;
#[cfg(feature = "dev-keypad-matrix")]
use crate::host::input::{InputEvent, InputSink};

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
#[cfg(feature = "dev-keypad-matrix")]
#[derive(Debug)]
pub struct KeypadSink {
    keys: Arc<Keys>,
}

#[cfg(feature = "dev-keypad-matrix")]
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

#[cfg(feature = "dev-keypad-matrix")]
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

/// The [`InputHook`](crate::host::input::InputHook) for a keypad matrix: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-keypad-matrix")]
pub const HOOK: crate::host::input::InputHook = crate::host::input::InputHook::new(
    "keypad.matrix",
    crate::host::input::InputHook::BUTTONS,
    open_hook,
);

/// [`HOOK`]'s `open`.
#[cfg(feature = "dev-keypad-matrix")]
fn open_hook(
    hosts: &crate::core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn crate::host::input::InputSink>> {
    KeypadSink::open(hosts)
        .map(|s| alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn crate::host::input::InputSink>)
}

#[cfg(all(test, feature = "dev-keypad-matrix"))]
mod tests;
