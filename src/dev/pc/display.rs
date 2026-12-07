//! The PC side of the scanout seam.
//!
//! [`crate::dev::pc::video::VideoScanout`] already does the work — the colour
//! chain from a text attribute through the attribute controller's palette and
//! the DAC is guest state, so it lives with the device. What is missing, and
//! what this module supplies, is the way a **host** gets hold of one.
//!
//! # Getting hold of the adapter
//!
//! A machine built from a description hands back `Arc<dyn Device>`, and there is
//! no route from a `dyn Device` to a concrete type — `Device` has no `Any` in
//! its supertrait chain, on purpose. So the host takes its handle at the only
//! moment the concrete type exists: device construction. [`capture::install`]
//! replaces `pc.video`'s constructor with one that keeps a clone in this
//! build's capture table before handing the device on.
//!
//! ```text
//! let mut options = catalog::build_options()?;
//! display::pc::capture::install(&mut options)?;        // intercept pc.video
//! let machine = machine::build(name, source, &registry, &options)?;
//! let scanout = display::pc::capture::take(&options.realize.hosts);
//! ```
//!
//! # Following the guest's mode
//!
//! A VGA's geometry is not a property of the board: the guest sets a mode and
//! the picture becomes 640 x 480, or 720 x 400, or whatever the registers now
//! say. So a host must not cache [`SurfaceInfo`](crate::host::display::SurfaceInfo) — every
//! [`Scanout::capture`](crate::host::display::Scanout::capture) reshapes the surface it is
//! given, and `rsemu run --screenshot`, the APNG recorder and the browser all
//! read the size back off the surface afterwards.
//!
//! The **frame period** follows the same change, and that is why
//! [`capture::take`] takes the realized machine: a frame is
//! `ticks_per_frame` ticks of the adapter's own clock domain, and the device
//! cannot reach the clock forest from `&self` (the seam
//! [`amiga`](crate::dev::amiga::display) and [`lcd`](crate::dev::lcd::display) already have). With the
//! domain's exact rational frequency the period is exact arithmetic from the
//! CRT controller's registers, and a mode set moves it the instant the guest
//! writes the last register: 70 Hz in the 720 x 400 text mode, 60 Hz in a
//! 640 x 480 one, with no wall clock anywhere near it (`CLAUDE.md`,
//! determinism).
//!
//! **This is a seam, and it is marked as one** — the same seam
//! [`nes`](crate::dev::ppu::display) uses, with the same note attached: it exists because
//! `Device` has no scanout hook yet. When it grows one (the obvious shape is a
//! defaulted `fn scanout(&self) -> Option<Arc<dyn Scanout>>` beside
//! `Device::region`), both copies delete. The table is the *build's* rather
//! than the process's, so two PCs built in one process do not swap screens.

/// The interception that gets a host a [`VideoScanout`] out of a described
/// machine.
///
/// [`VideoScanout`]: crate::dev::pc::video::VideoScanout
pub mod capture {
    use alloc::sync::Arc;

    use crate::core::error::Result;
    use crate::core::hosts::{Captured, HostKind, HostObjects};
    use crate::dev::pc::video::{CLASS_NAME, Video, VideoScanout};
    use crate::machine::{BuildOptions, Machine};

    /// Replace `pc.video`'s constructor in `options` with one that keeps a
    /// handle, leaving every other class alone.
    ///
    /// # Errors
    ///
    /// [`Error::Config`](crate::Error::Config) if something else has already
    /// claimed this build's capture table.
    pub fn install(options: &mut BuildOptions) -> Result<()> {
        let seen: Arc<Captured<Video>> =
            options
                .realize
                .hosts
                .open(HostKind::CAPTURE, CLASS_NAME, Captured::new)?;
        options.bindings.replace(CLASS_NAME, move |props| {
            let video = Arc::new(Video::new(props)?);
            seen.push(&video);
            Ok(video)
        });
        Ok(())
    }

    /// The adapter this build constructed, as a [`VideoScanout`].
    ///
    /// The most recent one, for a PC that really does have an MDA and a CGA at
    /// once. `None` if this build has no display in it.
    ///
    /// The frame period this reports comes from the device's `dot-clock`
    /// property. A host that has the realized machine should call
    /// [`take_clocked`] instead, which resolves the character clock's exact
    /// rational frequency out of the clock forest — see the module docs.
    #[must_use]
    pub fn take(hosts: &HostObjects) -> Option<VideoScanout> {
        let seen = hosts
            .get::<Captured<Video>>(HostKind::CAPTURE, CLASS_NAME)
            .ok()
            .flatten()?;
        seen.take().map(|video| video.scanout())
    }

    /// The same, with the adapter's clock domain resolved out of `machine`.
    ///
    /// What `rsemu run` and the browser use: the period then follows every
    /// mode the guest sets, exactly.
    #[must_use]
    pub fn take_clocked(hosts: &HostObjects, machine: &Machine) -> Option<VideoScanout> {
        let scanout = take(hosts)?;
        let rate = machine
            .devices()
            .iter()
            .rev()
            .find(|d| d.class().name == CLASS_NAME)
            .and_then(|d| d.domain())
            .and_then(|domain| machine.clocks().domain_frequency(domain).ok())
            .map(|f| (f.num(), f.den()));
        Some(scanout.with_rate(rate))
    }
}

/// This adapter's [`DisplayHook`](crate::host::display::DisplayHook): how a
/// frontend finds the video adapter's picture without naming the family.
pub const HOOK: crate::host::display::DisplayHook = crate::host::display::DisplayHook::new(
    "pc.video",
    crate::host::display::DisplayHook::VIDEO,
    capture::install,
    take_hook,
);

/// [`HOOK`]'s `take`: the adapter, boxed.
fn take_hook(
    hosts: &crate::core::hosts::HostObjects,
    machine: &crate::machine::Machine,
) -> Option<alloc::boxed::Box<dyn crate::host::display::Scanout>> {
    capture::take_clocked(hosts, machine)
        .map(|s| alloc::boxed::Box::new(s) as alloc::boxed::Box<dyn crate::host::display::Scanout>)
}

#[cfg(test)]
mod tests;
