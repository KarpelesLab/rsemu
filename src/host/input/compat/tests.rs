use super::super::take_pad;
use super::*;
#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
use {
    super::super::{InputEvent, InputSink, Keysym},
    alloc::sync::Arc,
};

/// Every console's hook is in the table, and the composed catalog carries it.
#[test]
fn the_catalog_carries_every_consoles_pad_hook() {
    let catalog = crate::machine::catalog::compose().expect("the full catalog");
    // Each console family registers its own, in whatever order the
    // composition runs them.
    let mut names: alloc::vec::Vec<&str> = catalog.hooks().pads().iter().map(|h| h.name).collect();
    let mut want: alloc::vec::Vec<&str> = PAD_HOOKS.iter().map(|h| h.name).collect();
    names.sort_unstable();
    want.sort_unstable();
    assert_eq!(names, want);
    // A build with no machine opened has no pads to find.
    assert!(take_pad(PAD_HOOKS, &crate::core::HostObjects::new()).is_none());
}

/// The seam's own sink, over a port found through a hook, holds what the
/// enum's does.
#[cfg(feature = "dev-nes")]
#[test]
fn a_hook_finds_the_pad_a_machine_opened() {
    use super::super::PadPortSink;
    use crate::dev::nes::input::{buttons, pads};
    let hosts = crate::core::HostObjects::new();
    let pad = pads::open(&hosts, "pad").expect("a pad port");
    let port = take_pad(PAD_HOOKS, &hosts).expect("the hook finds it");
    let sink = PadPortSink::new(port, 1);
    sink.deliver(InputEvent::Key {
        keysym: Keysym::from_ascii(b'z'),
        down: true,
    });
    assert_eq!(pad.get(1), buttons::B);
    assert_eq!(
        sink.held(),
        super::super::buttons::B,
        "the host mask is what it holds"
    );
    assert!(Pads::take(&hosts).is_some());
}

#[test]
fn the_compat_sink_is_send_and_sync() {
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<PadHook>();
    #[cfg(any(
        feature = "dev-nes",
        feature = "dev-gb",
        feature = "dev-sms",
        feature = "dev-snes"
    ))]
    assert_send_sync::<PadSink>();
    #[cfg(feature = "dev-usb-hid")]
    assert_send_sync::<MouseSink>();
}

/// The host vocabulary and the NES's are the same eight bits, and the NES
/// `PadPort` impl passes a mask through untranslated on the strength
/// of it. If they ever disagree, that arm becomes silently wrong — so this
/// is the assertion that keeps the shortcut honest.
#[cfg(feature = "dev-nes")]
#[test]
fn the_host_button_order_is_the_nes_shift_registers() {
    use super::super::buttons;
    use crate::dev::nes::input::buttons as nes;
    assert_eq!(
        [
            buttons::A,
            buttons::B,
            buttons::SELECT,
            buttons::START,
            buttons::UP,
            buttons::DOWN,
            buttons::LEFT,
            buttons::RIGHT,
            buttons::NONE
        ]
        .map(|b| b as u8),
        [
            nes::A,
            nes::B,
            nes::SELECT,
            nes::START,
            nes::UP,
            nes::DOWN,
            nes::LEFT,
            nes::RIGHT,
            nes::NONE
        ]
    );
}

#[cfg(feature = "dev-nes")]
#[test]
fn a_pad_holds_what_is_pressed_and_releases_what_is_not() {
    use crate::dev::nes::input::{Pad, buttons};
    let pad = Arc::new(Pad::new());
    let sink = PadSink::new(Pads::Nes(pad.clone()), 0);
    sink.deliver(InputEvent::Key {
        keysym: Keysym::from_ascii(b'x'),
        down: true,
    });
    sink.deliver(InputEvent::Key {
        keysym: Keysym::LEFT,
        down: true,
    });
    assert_eq!(pad.get(0), buttons::A | buttons::LEFT);
    sink.deliver(InputEvent::Key {
        keysym: Keysym::LEFT,
        down: false,
    });
    assert_eq!(pad.get(0), buttons::A);
    assert_eq!(pad.get(1), buttons::NONE, "the other port is untouched");
}

/// A SNES pad gets all twelve, in its own B-first order: the host's A is
/// the pad's A (bit 7), not its first bit out, and the four buttons only a
/// SNES has come from the high byte.
#[cfg(feature = "dev-snes")]
#[test]
fn a_snes_pad_gets_twelve_buttons_in_its_own_order() {
    use super::super::buttons;
    use crate::dev::snes::input::{Pad, buttons as snes};
    let pad = Arc::new(Pad::new());
    let sink = PadSink::new(Pads::Snes(pad.clone()), 1);
    for key in *b"xsqwaz" {
        sink.deliver(InputEvent::Key {
            keysym: Keysym::from_ascii(key),
            down: true,
        });
    }
    assert_eq!(
        pad.get(1),
        snes::A | snes::X | snes::L | snes::R | snes::Y | snes::B
    );
    assert_eq!(pad.get(0), snes::NONE, "the other port is untouched");
    Pads::Snes(pad.clone()).set(0, buttons::START | buttons::UP);
    assert_eq!(pad.get(0), snes::START | snes::UP);
}

/// The Game Boy's matrix reads its columns out in the opposite direction to
/// the NES's shift register, so a mask handed straight through would put
/// A on Right. Pan Docs, "Joypad Input".
#[cfg(feature = "dev-gb")]
#[test]
fn a_game_boy_gets_its_own_bit_order() {
    use crate::dev::gb::joypad::{Button, GbPad};
    let pad = Arc::new(GbPad::new());
    let sink = PadSink::new(Pads::Gb(pad.clone()), 0);
    sink.deliver(InputEvent::Key {
        keysym: Keysym::from_ascii(b'x'),
        down: true,
    });
    sink.deliver(InputEvent::Key {
        keysym: Keysym::LEFT,
        down: true,
    });
    assert_eq!(
        pad.buttons(),
        (1 << Button::A.bit()) | (1 << Button::Left.bit())
    );
    // The Game Boy has one pad. Pressing a second controller on it would be
    // inventing hardware, so port 1 changes nothing.
    let second = PadSink::new(Pads::Gb(pad.clone()), 1);
    second.deliver(InputEvent::Key {
        keysym: Keysym::UP,
        down: true,
    });
    assert_eq!(
        pad.buttons(),
        (1 << Button::A.bit()) | (1 << Button::Left.bit())
    );
}

/// The Master System's pad has six lines and no Select, and its Start is the
/// console's own Pause switch on `/NMI` rather than a line on the pad.
#[cfg(feature = "dev-sms")]
#[test]
fn a_master_system_start_is_the_consoles_pause_switch() {
    use crate::core::wire::{Level, Wire, WireId, WireSource};
    use crate::dev::sms::io::{Button, Nationalisation, SmsIo, SmsPads};

    let pads = Arc::new(SmsPads::new(Nationalisation::Export));
    // The Pause pin has no getter on the pad port, so the only way to see it
    // is to be the thing it drives — which is what the console's `/NMI` net
    // is, and the chip is what connects to it.
    let chip = SmsIo::with_pads(Arc::clone(&pads));
    let nmi = WireId::new(1);
    let pause = WireSource::new(Arc::new(Wire::builder().source(nmi).build()), nmi);
    chip.attach_pause(pause.clone());
    assert_eq!(pause.level(), Level::Low, "nothing held out of reset");

    let sink = PadSink::new(Pads::Sms(pads.clone()), 0);
    sink.deliver(InputEvent::Key {
        keysym: Keysym::from_ascii(b'x'),
        down: true,
    });
    assert_eq!(pads.buttons(0), 1 << Button::One.bit());
    // Select has nowhere to go on this console and is dropped rather than
    // invented onto a seventh line.
    sink.deliver(InputEvent::Key {
        keysym: Keysym::SHIFT_L,
        down: true,
    });
    assert_eq!(pads.buttons(0), 1 << Button::One.bit());
    sink.deliver(InputEvent::Key {
        keysym: Keysym::RETURN,
        down: true,
    });
    assert_eq!(pause.level(), Level::High, "Return is the Pause switch");
    assert_eq!(
        pads.buttons(0),
        1 << Button::One.bit(),
        "and it is not a line on the pad"
    );
}
