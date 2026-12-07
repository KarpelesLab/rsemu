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

use crate::dev::bcm2835::mbox::Mbox;
use crate::host::display::{PixelFormat, Scanout, Surface, SurfaceInfo};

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

/// This adapter's [`DisplayHook`](crate::host::display::DisplayHook): how a
/// frontend finds the VideoCore framebuffer without naming the family.
pub const HOOK: crate::host::display::DisplayHook = crate::host::display::DisplayHook::new(
    "bcm2835.mbox",
    crate::host::display::DisplayHook::FRAMEBUFFER,
    capture::install,
    take_hook,
);

/// [`HOOK`]'s `take`: the adapter, boxed.
fn take_hook(
    hosts: &crate::core::hosts::HostObjects,
    machine: &crate::machine::Machine,
) -> Option<alloc::boxed::Box<dyn crate::host::display::Scanout>> {
    capture::take(hosts, machine)
        .map(|s| alloc::boxed::Box::new(s) as alloc::boxed::Box<dyn crate::host::display::Scanout>)
}

#[cfg(test)]
mod tests;
