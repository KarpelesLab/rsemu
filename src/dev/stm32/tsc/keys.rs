//! A person's keyboard, as the keys a board lays over an STM32 touch sensing
//! controller's electrodes receive it.
//!
//! [`TscKeySink`] holds the keys of an `st.tsc`'s `keys` layout by **name**,
//! with the same host-key-to-name table a `keypad.matrix` is typed on
//! ([`keypad::names_for`](crate::dev::periph::keys::names_for)): `1`–`9`, `0`, `*`, `#`
//! and any other printable key as itself, the arrows as `up`/`down`/`left`/
//! `right`, Return as `press`/`enter`/`ok`. Holding a key puts a full finger
//! on every electrode it names, so the next acquisition counts them low.
//!
//! Like `host::input::keypad`, it delivers straight into the host object,
//! downstream of the frontend's own `input:` channel: the event was recorded
//! as a keysym when the frontend posted it, and recording it again on the
//! TSC's channel would record it twice.

use alloc::sync::Arc;

use crate::dev::periph::keys::names_for;
use crate::dev::stm32::tsc::{Electrodes, touch};
use crate::host::input::{InputEvent, InputSink};

/// An [`InputSink`] that holds an `st.tsc`'s keys by name.
#[derive(Debug)]
pub struct TscKeySink {
    electrodes: Arc<Electrodes>,
}

impl TscKeySink {
    /// Hold the keys of `electrodes`.
    #[must_use]
    pub fn new(electrodes: Arc<Electrodes>) -> TscKeySink {
        TscKeySink { electrodes }
    }

    /// Hold the keys of the first TSC port this build opened that has any,
    /// if there is one.
    #[must_use]
    pub fn open(hosts: &crate::core::hosts::HostObjects) -> Option<TscKeySink> {
        touch::names(hosts).into_iter().find_map(|name| {
            let electrodes = touch::get(hosts, &name).ok().flatten()?;
            (!electrodes.key_names().is_empty()).then(|| TscKeySink::new(electrodes))
        })
    }
}

impl InputSink for TscKeySink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Key { keysym, down } = event else {
            return;
        };
        for name in names_for(keysym) {
            if self.electrodes.press(&name, down) {
                return;
            }
        }
    }
}

/// The [`InputHook`](crate::host::input::InputHook) for the keys laid over an STM32 TSC's electrodes: how a
/// frontend finds this sink without naming the family.
pub const HOOK: crate::host::input::InputHook = crate::host::input::InputHook::new(
    "stm32.tsc",
    crate::host::input::InputHook::BUTTONS,
    open_hook,
);

/// [`HOOK`]'s `open`.
fn open_hook(
    hosts: &crate::core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn crate::host::input::InputSink>> {
    TscKeySink::open(hosts)
        .map(|s| alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn crate::host::input::InputSink>)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Props;
    use crate::dev::stm32::tsc::{FULL_TOUCH, Tsc, channel};
    use crate::host::input::Keysym;

    #[test]
    fn a_host_key_holds_the_tsc_key_it_is_labelled_like() {
        let tsc =
            Tsc::new(&Props::new().with("keys", "1=G1_IO1+G2_IO1, #=G4_IO1+G2_IO3, ok=G3_IO1"))
                .expect("a TSC");
        let sink = TscKeySink::new(Arc::clone(tsc.electrodes()));
        let e = tsc.electrodes();
        sink.deliver(InputEvent::Key {
            keysym: Keysym(0x31),
            down: true,
        });
        assert_eq!(e.level(channel(1, 1)), FULL_TOUCH);
        assert_eq!(e.level(channel(2, 1)), FULL_TOUCH);
        sink.deliver(InputEvent::Key {
            keysym: Keysym(0x23),
            down: true,
        });
        assert_eq!(e.level(channel(4, 1)), FULL_TOUCH);
        sink.deliver(InputEvent::Key {
            keysym: Keysym(0x31),
            down: false,
        });
        assert_eq!(e.level(channel(1, 1)), 0);
        // Return is `ok` when there is no `press` or `enter`.
        sink.deliver(InputEvent::Key {
            keysym: Keysym(0xff0d),
            down: true,
        });
        assert_eq!(e.level(channel(3, 1)), FULL_TOUCH);
        // A key no name matches is dropped.
        sink.deliver(InputEvent::Key {
            keysym: Keysym(0x7a),
            down: true,
        });
        assert_eq!(e.levels().iter().filter(|l| **l != 0).count(), 3);
    }
}
