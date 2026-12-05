//! The frame timeline the two Espressif camera receivers share: the ESP32's
//! I2S in camera mode ([`super::i2s`]) and the S3's LCD_CAM
//! ([`super::lcdcam`]).
//!
//! Both are DVP slaves: the sensor drives `PCLK`, `HREF` and `VSYNC`, and
//! the receiver latches a sample on each `PCLK` while `HREF` says the line is
//! valid. As with `st.dcmi`, nothing here watches edges: the receiver's clock
//! domain *is* the pixel clock (one tick a `PCLK`), and at each frame
//! boundary it asks the sensor for a [`DvpFrame`] through the named
//! [`DvpPort`](crate::dev::camera::dvp::DvpPort) and lays it on its own
//! timeline:
//!
//! ```text
//!   start                      line i's data ends at start + i·L + S
//!   │◄─ S ─►│◄ h_blank ►│       (L = S + h_blank, S = the frame's line_samples)
//!   ├───────┼───────────┼── … ──┼───────┤◄──── v_blank · L ────►│ next start
//!                                       └ VSYNC: the last line's data ends
//! ```
//!
//! A line's samples are handed to the receiver when its data phase ends —
//! the receiver moves a line at a time, not a sample — and `VSYNC` (the
//! start of the vertical blanking) falls on the same tick as the last line.
//! When a receiver starts, the sensor is taken to be at the start of its
//! vertical blanking, so the first frame begins one blanking interval later.
//! A sensor that drives nothing is asked again every [`SILENT_RETRY`]
//! `PCLK`s.
//!
//! Neither receiver checks the sync polarities against the sensor's: on the
//! ESP32 the GPIO matrix inverts the inputs, on the S3 `CAM_*_INV` does, and
//! the guest is taken to have matched the sensor it configured.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::error::{Error, Result};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::MemAttrs;
use crate::core::state::{Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::camera::dvp::{DvpFrame, DvpTiming};

/// `next_frame` while the timeline is stopped, and "no event".
pub(crate) const NO_EVENT: u64 = u64::MAX;

/// `PCLK`s between asking a silent sensor for a frame.
pub(crate) const SILENT_RETRY: u64 = 4096;

/// The frame being received.
#[derive(Debug, Clone)]
pub(crate) struct Run {
    pub start: u64,
    pub frame: Arc<DvpFrame>,
    /// The next line whose data has not ended yet.
    pub next_line: u32,
}

impl Run {
    fn lines(&self) -> u32 {
        self.frame.lines.len() as u32
    }

    fn line_end(&self, i: u32) -> u64 {
        self.start
            .saturating_add(u64::from(i) * self.frame.line_period())
            .saturating_add(u64::from(self.frame.line_samples))
    }
}

/// What fell due.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Due {
    /// A frame boundary: ask the sensor, then [`Timeline::begin`].
    Begin,
    /// Line `index` of the run has ended; `last` if it is the frame's last,
    /// whose end is also `VSYNC`.
    Line { index: u32, last: bool },
}

/// Where the receiver stands on its pixel clock.
#[derive(Debug, Clone, Default)]
pub(crate) struct Timeline {
    pub ticks: u64,
    /// The next frame boundary, or [`NO_EVENT`] while stopped.
    pub next_frame: u64,
    pub run: Option<Run>,
}

impl Timeline {
    /// A stopped timeline at tick 0.
    pub(crate) fn new() -> Timeline {
        Timeline {
            ticks: 0,
            next_frame: NO_EVENT,
            run: None,
        }
    }

    /// Whether frames are being followed.
    pub(crate) fn running(&self) -> bool {
        self.next_frame != NO_EVENT
    }

    /// Start following the sensor, whose current frame is `now` (for the
    /// blanking to wait out).
    pub(crate) fn start(&mut self, now: Option<&DvpFrame>) {
        let wait = now.map_or(SILENT_RETRY, |f| {
            u64::from(f.timing.v_blank).max(1) * f.line_period()
        });
        self.next_frame = self.ticks.saturating_add(wait);
        self.run = None;
    }

    /// Stop, dropping the frame in progress.
    pub(crate) fn stop(&mut self) {
        self.next_frame = NO_EVENT;
        self.run = None;
    }

    /// The next instant something falls due (may equal `ticks`).
    pub(crate) fn next_due(&self) -> u64 {
        let line = self
            .run
            .as_ref()
            .filter(|r| r.next_line < r.lines())
            .map_or(NO_EVENT, |r| r.line_end(r.next_line));
        line.min(self.next_frame)
    }

    /// The earliest thing due at or before `target`, with the timeline moved
    /// to its instant; `None` (and the timeline at `target`) if nothing is.
    pub(crate) fn take(&mut self, target: u64) -> Option<Due> {
        let line = self
            .run
            .as_ref()
            .filter(|r| r.next_line < r.lines())
            .map(|r| {
                (
                    r.line_end(r.next_line),
                    r.next_line,
                    r.next_line + 1 == r.lines(),
                )
            });
        if let Some((t, index, last)) = line
            && t <= target
            && t <= self.next_frame
        {
            self.ticks = self.ticks.max(t);
            if let Some(r) = self.run.as_mut() {
                r.next_line += 1;
            }
            return Some(Due::Line { index, last });
        }
        if self.next_frame <= target {
            self.ticks = self.ticks.max(self.next_frame);
            return Some(Due::Begin);
        }
        self.ticks = self.ticks.max(target);
        None
    }

    /// Lay `frame` from now (`None`: the sensor is silent, ask again later).
    /// Returns whether the frame has no lines, so that its `VSYNC` is now.
    pub(crate) fn begin(&mut self, frame: Option<Arc<DvpFrame>>) -> bool {
        match frame {
            Some(f) => {
                self.next_frame = self.ticks.saturating_add(f.frame_period());
                let empty = f.lines.is_empty();
                self.run = Some(Run {
                    start: self.ticks,
                    frame: f,
                    next_line: 0,
                });
                empty
            }
            None => {
                self.next_frame = self.ticks.saturating_add(SILENT_RETRY);
                self.run = None;
                false
            }
        }
    }

    /// The samples of line `index` of the run.
    pub(crate) fn line(&self, index: u32) -> Option<(&[u16], u8)> {
        let r = self.run.as_ref()?;
        let line = r.frame.lines.get(index as usize)?;
        Some((line.as_slice(), r.frame.bus_bits))
    }

    pub(crate) fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_u64(self.ticks)?;
        w.write_u64(self.next_frame)?;
        match &self.run {
            None => w.write_bool(false),
            Some(r) => {
                w.write_bool(true)?;
                w.write_u64(r.start)?;
                w.write_u32(r.next_line)?;
                save_frame(w, &r.frame)
            }
        }
    }

    pub(crate) fn load<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<Timeline> {
        let ticks = r.read_u64()?;
        let next_frame = r.read_u64()?;
        let run = if r.read_bool()? {
            let start = r.read_u64()?;
            let next_line = r.read_u32()?;
            let frame = Arc::new(load_frame(r)?);
            if next_line as usize > frame.lines.len() {
                return Err(Error::State(alloc::format!(
                    "a camera frame received to line {next_line} of {}",
                    frame.lines.len()
                )));
            }
            Some(Run {
                start,
                frame,
                next_line,
            })
        } else {
            None
        };
        Ok(Timeline {
            ticks,
            next_frame,
            run,
        })
    }
}

fn save_frame<S: Sink + ?Sized>(w: &mut S, f: &DvpFrame) -> Result<()> {
    let t = &f.timing;
    w.write_u32(t.h_blank)?;
    w.write_u32(t.v_blank)?;
    for b in [
        t.hsync_high_valid,
        t.vsync_high_blank,
        t.pclk_rising,
        t.embedded,
        f.jpeg,
    ] {
        w.write_bool(b)?;
    }
    w.write_u8(f.bus_bits)?;
    w.write_u32(f.line_samples)?;
    w.write_seq_len(f.lines.len() as u64)?;
    for line in &f.lines {
        w.write_seq_len(line.len() as u64)?;
        for s in line {
            w.write_u16(*s)?;
        }
    }
    Ok(())
}

fn load_frame<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<DvpFrame> {
    let h_blank = r.read_u32()?;
    let v_blank = r.read_u32()?;
    let mut flags = [false; 5];
    for f in &mut flags {
        *f = r.read_bool()?;
    }
    let bus_bits = r.read_u8()?;
    let line_samples = r.read_u32()?;
    let n = r.read_seq_len(8)?;
    let mut lines = Vec::with_capacity(n as usize);
    for _ in 0..n {
        let m = r.read_seq_len(2)?;
        let mut line = Vec::with_capacity(m as usize);
        for _ in 0..m {
            line.push(r.read_u16()?);
        }
        lines.push(line);
    }
    let timing = DvpTiming::new(h_blank, v_blank)
        .with_polarity(flags[0], flags[1])
        .with_pclk_rising(flags[2])
        .with_embedded(flags[3]);
    Ok(DvpFrame::new(timing, bus_bits, lines, flags[4]).with_line_samples(line_samples))
}

/// A sample as the eight data lines `D[7:0]` of an 8-bit receiver see it: a
/// 10-bit sensor's `D[9:2]`, which is how one is wired to an 8-bit port.
pub(crate) fn sample8(s: u16, bus_bits: u8) -> u8 {
    if bus_bits > 8 {
        (s >> (bus_bits - 8)) as u8
    } else {
        s as u8
    }
}

/// The scheduler side of a lazily advanced receiver: the handle that brings
/// it to an accessor's instant, and what it publishes for the scheduler's
/// lock-free questions.
pub(crate) struct Lazy {
    handle: Mutex<Option<LazyHandle>>,
    ticks: AtomicU64,
    next: AtomicU64,
    /// Catch-up is running on this stack.
    advancing: AtomicBool,
}

impl core::fmt::Debug for Lazy {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Lazy")
            .field("ticks", &self.ticks.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Lazy {
    pub(crate) fn new() -> Lazy {
        Lazy {
            handle: Mutex::with_rank(LockRank::WIRE, None),
            ticks: AtomicU64::new(0),
            next: AtomicU64::new(NO_EVENT),
            advancing: AtomicBool::new(false),
        }
    }

    pub(crate) fn attach(&self, handle: LazyHandle) {
        *self.handle.lock() = Some(handle);
    }

    /// Publish where the timeline stands; `next` must be after `ticks` or
    /// [`NO_EVENT`].
    pub(crate) fn publish(&self, t: &Timeline) {
        self.ticks.store(t.ticks, Ordering::Relaxed);
        let next = t.next_due();
        let next = if next <= t.ticks { t.ticks + 1 } else { next };
        self.next.store(next, Ordering::Relaxed);
    }

    pub(crate) fn ticks(&self) -> u64 {
        self.ticks.load(Ordering::Relaxed)
    }

    pub(crate) fn next_event(&self) -> Option<u64> {
        match self.next.load(Ordering::Relaxed) {
            NO_EVENT => None,
            t => Some(t),
        }
    }

    /// Mark (or unmark) a catch-up in progress; returns the previous mark.
    pub(crate) fn enter(&self, on: bool) -> bool {
        self.advancing.swap(on, Ordering::Relaxed)
    }

    /// Bring the receiver to the accessor's instant before an access. A
    /// debugger moves nothing, and an access from inside our own catch-up
    /// (a DMA write landing on our registers) lands where the catch-up is.
    pub(crate) fn sync(&self, attrs: MemAttrs) {
        if attrs.debug || self.advancing.load(Ordering::Relaxed) {
            return;
        }
        let handle = self.handle.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    /// Tell the scheduler an access moved the next event.
    pub(crate) fn moved(&self) {
        let handle = self.handle.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(lines: usize, samples: usize, h: u32, v: u32) -> Arc<DvpFrame> {
        let lines = (0..lines)
            .map(|l| (0..samples).map(|s| (l * 16 + s) as u16).collect())
            .collect();
        Arc::new(DvpFrame::new(DvpTiming::new(h, v), 8, lines, false))
    }

    #[test]
    fn lines_fall_due_at_their_data_ends_and_the_next_frame_after_the_blanking() {
        let f = frame(2, 4, 6, 3);
        let mut t = Timeline::new();
        t.start(Some(&f));
        assert_eq!(t.next_due(), 30, "one vertical blanking: 3 lines of 10");
        assert_eq!(t.take(29), None);
        assert_eq!(t.take(100), Some(Due::Begin));
        assert!(!t.begin(Some(Arc::clone(&f))));
        assert_eq!(t.ticks, 30);
        assert_eq!(t.next_due(), 34);
        assert_eq!(
            t.take(100),
            Some(Due::Line {
                index: 0,
                last: false
            })
        );
        assert_eq!(
            t.take(100),
            Some(Due::Line {
                index: 1,
                last: true
            })
        );
        assert_eq!(t.ticks, 44);
        assert_eq!(t.next_due(), 80, "(2 + 3) lines of 10 after 30");
        assert_eq!(t.line(1).unwrap().0, &[16, 17, 18, 19]);
        let mut bytes = Vec::new();
        t.save(&mut bytes).unwrap();
        let back = Timeline::load(&mut crate::core::state::SliceSource::new(&bytes)).unwrap();
        assert_eq!(back.next_due(), t.next_due());
        assert_eq!(back.run.unwrap().frame, t.run.unwrap().frame);
    }
}
