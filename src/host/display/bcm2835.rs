//! The BCM2835 framebuffer's side of the scanout seam.
//!
//! On a Raspberry Pi the ARM never touches a display controller: it asks the
//! VideoCore for a framebuffer through the mailbox and draws into memory, and
//! the VideoCore scans it out. That model lives in
//! [`crate::dev::bcm2835::mbox`], which composes the visible window into
//! RGB888 itself; [`Bcm2835Scanout`] holds an `Arc<Mbox>` and presents it as a
//! [`Scanout`].
//!
//! The frame period is one tick of the device's frame clock — the machine
//! file binds the mailbox to a 60 Hz oscillator — read out of the machine's
//! clock forest by [`capture::take`], the same way the R-Car DU's dot clock
//! is.

use alloc::sync::Arc;

use super::{PixelFormat, Scanout, Surface, SurfaceInfo};
use crate::dev::bcm2835::mbox::Mbox;

/// A [`Scanout`] over a BCM2835's VideoCore framebuffer.
#[derive(Debug, Clone)]
pub struct Bcm2835Scanout {
    mbox: Arc<Mbox>,
    /// The frame clock in hertz as `(numerator, denominator)`, if known.
    rate: Option<(u64, u64)>,
}

impl Bcm2835Scanout {
    /// Watch `mbox`, whose frame clock runs at `rate` hertz (`num / den`).
    #[must_use]
    pub fn new(mbox: Arc<Mbox>, rate: Option<(u64, u64)>) -> Bcm2835Scanout {
        Bcm2835Scanout { mbox, rate }
    }

    /// The mailbox being watched.
    #[must_use]
    pub fn mbox(&self) -> &Arc<Mbox> {
        &self.mbox
    }
}

impl Scanout for Bcm2835Scanout {
    fn info(&self) -> SurfaceInfo {
        let fb = self.mbox.fb_info();
        SurfaceInfo::new(fb.width, fb.height, PixelFormat::RGB888)
    }

    fn frame_counter(&self) -> u64 {
        self.mbox.frames()
    }

    fn frame_period_ns(&self) -> u64 {
        let Some((num, den)) = self.rate else {
            return 0;
        };
        if num == 0 {
            return 0;
        }
        let ns = u128::from(den) * 1_000_000_000 / u128::from(num);
        u64::try_from(ns).unwrap_or(u64::MAX)
    }

    fn capture(&self, dst: &mut Surface) -> u64 {
        // The counter before the pixels: a serial is never ahead of the
        // picture it labels.
        let serial = self.mbox.frames();
        let (width, height, pixels) = self.mbox.read_frame();
        dst.reshape(dst.format(), width, height);
        if width > 0 {
            for (y, row) in pixels.chunks(width as usize).enumerate() {
                for (x, pixel) in row.iter().enumerate() {
                    dst.put(x as u32, y as u32, *pixel);
                }
            }
        }
        dst.set_serial(serial);
        serial
    }
}

/// The interception that gets a host an `Arc<Mbox>` out of a described
/// machine.
pub mod capture {
    use alloc::sync::Arc;

    use super::Bcm2835Scanout;
    use crate::core::error::Result;
    use crate::core::hosts::{Captured, HostKind, HostObjects};
    use crate::dev::bcm2835::mbox::{CLASS_NAME, Mbox};
    use crate::machine::{BuildOptions, Machine};

    /// Replace `bcm2835.mbox`'s constructor in `options` with one that keeps
    /// a handle, leaving every other class alone.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if something else has already claimed this
    /// build's capture table.
    pub fn install(options: &mut BuildOptions) -> Result<()> {
        let seen: Arc<Captured<Mbox>> =
            options
                .realize
                .hosts
                .open(HostKind::CAPTURE, CLASS_NAME, Captured::new)?;
        options.bindings.replace(CLASS_NAME, move |props| {
            let mbox = Arc::new(Mbox::new(props)?);
            seen.push(&mbox);
            Ok(mbox)
        });
        Ok(())
    }

    /// The mailbox this build constructed (the most recent, for a machine
    /// with several), with its frame clock's rate resolved from `machine`.
    #[must_use]
    pub fn take(hosts: &HostObjects, machine: &Machine) -> Option<Bcm2835Scanout> {
        let seen = hosts
            .get::<Captured<Mbox>>(HostKind::CAPTURE, CLASS_NAME)
            .ok()
            .flatten()?;
        let mbox = seen.take()?;
        let rate = machine
            .devices()
            .iter()
            .rev()
            .find(|d| d.class().name == CLASS_NAME)
            .and_then(|d| d.domain())
            .and_then(|domain| machine.clocks().domain_frequency(domain).ok())
            .map(|f| (f.num(), f.den()));
        Some(Bcm2835Scanout::new(mbox, rate))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemAttrs;
    use crate::core::value::Width;

    #[test]
    fn a_described_board_reaches_a_host_surface_at_sixty_hertz() {
        let mut options = crate::machine::BuildOptions::new();
        options.classes.insert(crate::dev::bcm2835::mbox::schema());
        for s in crate::machine::builtin::schemas() {
            options.classes.insert(s);
        }
        crate::machine::builtin::bind(&mut options.bindings).expect("ram");
        capture::install(&mut options).expect("the interception installs");
        let mut registry = crate::core::Registry::new();
        crate::dev::bcm2835::mbox::register(&mut registry).expect("bcm2835.mbox");
        crate::machine::builtin::register(&mut registry).expect("ram");
        let text = concat!(
            "machine \"pi\" {\n",
            "  osc frame = 60 Hz\n",
            "  space mem { width = 32 }\n",
            "  object sdram \"ram\" { size = 16M }\n",
            "  object mbox \"bcm2835.mbox\" { clock = frame\n space = mem\n",
            "    ram-size = 16M\n gpu-mem = 4M }\n",
            "  map mem 0x00000000 size 16M = sdram\n",
            "  map mem 0x2000b880 size 0x40 = mbox\n",
            "}\n"
        );
        let mut machine = crate::machine::build("pi.machine", text, &registry, &options)
            .expect("the board builds");
        let scanout = capture::take(&options.realize.hosts, &machine).expect("the board has one");
        assert_eq!(scanout.frame_period_ns(), 16_666_666);
        let mem = Arc::clone(machine.space("mem").expect("mem"));
        // A property request for a 2x1 32-bit RGB framebuffer.
        let words: [u32; 25] = [
            104,
            0, //
            0x0004_8003,
            8,
            0,
            2,
            1, //
            0x0004_8004,
            8,
            0,
            2,
            1, //
            0x0004_8005,
            4,
            0,
            32, //
            0x0004_8006,
            4,
            0,
            1, //
            0x0004_0001,
            8,
            0,
            4096,
            0,
        ];
        let mut bytes: alloc::vec::Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        bytes.extend_from_slice(&[0; 4]);
        mem.write_bytes(0x1000, &bytes, MemAttrs::DEFAULT).unwrap();
        mem.write(0x2000_b8a0, Width::U32, 0x1008, MemAttrs::DEFAULT)
            .unwrap();
        let mut base = [0u8; 4];
        mem.read_bytes(0x1000 + 23 * 4, &mut base, MemAttrs::DEFAULT)
            .unwrap();
        let base = u64::from(u32::from_le_bytes(base));
        mem.write_bytes(base, &[0, 0, 0xff, 0, 0xff, 0, 0, 0], MemAttrs::DEFAULT)
            .unwrap();

        let info = scanout.info();
        assert_eq!((info.width, info.height), (2, 1));
        let before = scanout.frame_counter();
        machine
            .run_for(crate::core::clock::GlobalTime::from_nanos(100_000_000))
            .expect("runs");
        assert!(
            scanout.frame_counter() >= before + 5,
            "frames advance on the frame clock"
        );
        let mut surface = Surface::new(PixelFormat::RGB888, 1, 1);
        scanout.capture(&mut surface);
        assert_eq!(surface.get(0, 0), Some([0, 0, 0xff]));
        assert_eq!(surface.get(1, 0), Some([0xff, 0, 0]));
    }
}
