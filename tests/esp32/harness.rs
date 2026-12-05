//! Building an Espressif board around a flash image, and reading it back.

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

/// Where the app image goes in the flash: the usual first app slot.
pub(crate) const APP_OFFSET: u32 = 0x1_0000;

/// A board, its console and its display.
pub(crate) struct Board {
    pub(crate) machine: Machine,
    pub(crate) console: Arc<CharPort>,
    pub(crate) panel: PanelScanout,
    pub(crate) size: (u32, u32),
}

/// The flash contents: erased bytes, then `image` at [`APP_OFFSET`].
pub(crate) fn flash_with(image: &[u8]) -> Vec<u8> {
    let mut flash = vec![0xff; APP_OFFSET as usize];
    flash.extend_from_slice(image);
    flash
}

/// Build the catalog's `name` with `flash` in its flash.
pub(crate) fn board(name: &str, flash: &[u8], size: (u32, u32)) -> Board {
    let entry = catalog::machine(name).unwrap_or_else(|| panic!("this build ships {name}"));
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_media("flash", flash);
    capture::install(&mut options).expect("the panel capture");
    let registry = catalog::registry().expect("a registry");
    let machine = match rsemu::machine::build(entry.name, entry.source, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("{name} does not build: {e}"),
    };
    Board {
        console: ports::open(&options.realize.hosts, "console").expect("UART0 opened it"),
        panel: capture::take(&options.realize.hosts).expect("the board has a panel"),
        machine,
        size,
    }
}

impl Board {
    /// Run for `us` microseconds of virtual time, appending the console to
    /// `out`.
    pub(crate) fn run_us(&mut self, us: u64, out: &mut Vec<u8>) {
        self.machine
            .run_for(GlobalTime::from_nanos(us * 1_000))
            .expect("it runs");
        self.console.drain_into(out);
    }

    /// A word of guest memory, read as a debugger does.
    pub(crate) fn peek(&self, addr: u32) -> u32 {
        self.machine
            .space("mem")
            .expect("the memory space")
            .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
            .expect("a mapped word") as u32
    }

    /// The panel's picture.
    pub(crate) fn frame(&self) -> Surface {
        let mut surface = Surface::new(PixelFormat::RGB888, self.size.0, self.size.1);
        self.panel.capture(&mut surface);
        surface
    }

    /// The panel's picture, hashed.
    pub(crate) fn frame_hash(&self) -> u64 {
        self.frame().hash()
    }

    /// Whether row `y` of the picture has anything on it.
    pub(crate) fn row_painted(&self, y: u32) -> bool {
        self.frame()
            .row(y)
            .is_some_and(|r| r.iter().any(|b| *b != 0))
    }
}
